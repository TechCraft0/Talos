//! Pure-Rust 3D multi-object tracker (`lidar_tracker`).
//!
//! Subscribes to `/perception/bboxes`, runs a constant-velocity Kalman filter per track,
//! associates detections with the Hungarian algorithm (BEV centre distance, 2 m gate),
//! manages track lifecycles (`min_hits = 3`, `max_age = 5`) and publishes confirmed
//! tracks on `/perception/tracks` while preserving the input frame timestamp.
//!
//! All track/matching buffers are preallocated: the per-frame path performs no heap
//! allocation.

use std::cell::RefCell;
use std::ptr;
use std::rc::Rc;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use talos_core::imu::{self, ImuFrame};
use talos_core::{payload_type_name, Node, Publisher, Qos};
use talos_msgs::{
    BBox3D, BBox3DArray128, ImuMsg, MsgHeader, TrackedObject3D, TrackedObjectArray128,
};

const BBOXES_TOPIC: &str = "/perception/bboxes";
const TRACKS_TOPIC: &str = "/perception/tracks";
const IMU_TOPIC: &str = "/sensor/imu";

const MAX_TRACKS: usize = 128;
const MAX_DETECTIONS: usize = 128;
const MAX_NODES: usize = MAX_TRACKS + MAX_DETECTIONS;

const GATE_DISTANCE: f32 = 2.0;
const MIN_HITS: u32 = 3;
const MAX_AGE: u32 = 5;
const DT_MIN: f32 = 0.01;
const DT_MAX: f32 = 0.5;

/// Acceleration process-noise spectral density (m^2/s^4) for the CV model.
const PROCESS_NOISE: f32 = 1.0;
/// Measurement variance of a box centre (m^2).
const MEASUREMENT_VAR: f32 = 0.09;

/// Clusters that look like long static walls are excluded from dynamic tracking.
const WALL_MIN_LONG_SIDE: f32 = 4.0;
const WALL_MAX_SHORT_SIDE: f32 = 0.8;
const WALL_ABSOLUTE_LONG_SIDE: f32 = 12.0;

const BIG_COST: f32 = 1.0e6;
const INF: f32 = 1.0e9;
const GLOBAL_CAP: usize = 4096;

const ZERO_BOX: BBox3D = BBox3D {
    center: [0.0; 3],
    size: [0.0; 3],
    yaw: 0.0,
    point_count: 0,
    class_id: 0,
};

const ZERO_TRACK: TrackedObject3D = TrackedObject3D {
    track_id: 0,
    bbox: ZERO_BOX,
    velocity: [0.0; 3],
    age: 0,
    hits: 0,
};

struct Options {
    imu_frame: ImuFrame,
}

fn main() {
    let options = match parse_options(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(error) => {
            eprintln!("lidar_tracker: {error:#}");
            std::process::exit(2);
        }
    };
    if let Err(error) = run(options) {
        eprintln!("lidar_tracker: {error:#}");
        std::process::exit(1);
    }
}

fn parse_options(args: impl Iterator<Item = String>) -> Result<Options> {
    let mut imu_frame = ImuFrame::Lidar;
    let mut args = args;
    while let Some(arg) = args.next() {
        if arg == "--imu-frame" {
            let value = args
                .next()
                .ok_or_else(|| anyhow!("`--imu-frame` requires lidar or optical"))?;
            imu_frame = ImuFrame::parse(&value)
                .ok_or_else(|| anyhow!("unknown IMU frame `{value}`; use lidar or optical"))?;
        } else if let Some(value) = arg.strip_prefix("--imu-frame=") {
            imu_frame = ImuFrame::parse(value)
                .ok_or_else(|| anyhow!("unknown IMU frame `{value}`; use lidar or optical"))?;
        } else {
            bail!("unexpected argument `{arg}`");
        }
    }
    Ok(Options { imu_frame })
}

fn run(options: Options) -> Result<()> {
    let mut node =
        Node::new("lidar_tracker").map_err(|error| anyhow!("failed to create node: {error}"))?;
    let publisher = node
        .create_publisher::<TrackedObjectArray128>(TRACKS_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {TRACKS_TOPIC} publisher: {error}"))?;

    let stats = Rc::new(RefCell::new(Stats::new(monotonic_now_ns())));
    let timer_stats = Rc::clone(&stats);
    node.create_timer(Duration::from_millis(200), move || {
        timer_stats.borrow_mut().report_window(monotonic_now_ns());
    })
    .map_err(|error| anyhow!("failed to create the stats timer: {error}"))?;

    wait_for_bboxes(Duration::from_secs(10))?;

    let yaw_state = Rc::new(RefCell::new(YawState::new(options.imu_frame)));
    let imu_yaw = Rc::clone(&yaw_state);
    node.create_subscriber::<ImuMsg, _>(IMU_TOPIC, Qos::Sensor, move |msg: &ImuMsg| {
        imu_yaw.borrow_mut().update(msg);
    })
    .map_err(|error| anyhow!("failed to subscribe to {IMU_TOPIC}: {error}"))?;

    let mut tracker = Tracker::new();
    let mut sequence = 0u64;
    let callback_stats = Rc::clone(&stats);
    let lidar_yaw = Rc::clone(&yaw_state);
    node.create_subscriber::<BBox3DArray128, _>(BBOXES_TOPIC, Qos::Sensor, move |msg| {
        sequence += 1;
        let start_ns = monotonic_now_ns();
        let count = (msg.count as usize).min(MAX_DETECTIONS);
        let yaw = lidar_yaw.borrow().yaw();
        let (sin_yaw, cos_yaw) = yaw.sin_cos();
        let mut filtered = [ZERO_BOX; MAX_DETECTIONS];
        let mut filtered_count = 0usize;
        for detection in &msg.boxes[..count] {
            if is_static_wall(detection) {
                continue;
            }
            let mut detection = *detection;
            detection.center = [
                cos_yaw * detection.center[0] - sin_yaw * detection.center[1],
                sin_yaw * detection.center[0] + cos_yaw * detection.center[1],
                detection.center[2],
            ];
            detection.yaw = wrap_pi(detection.yaw + yaw);
            filtered[filtered_count] = detection;
            filtered_count += 1;
        }

        let mut output = [ZERO_TRACK; MAX_TRACKS];
        let tracked = tracker.step(
            &filtered[..filtered_count],
            msg.header.timestamp_ns,
            yaw,
            &mut output,
        );

        if let Err(error) = publish_tracks(
            &publisher,
            msg.header.timestamp_ns,
            sequence,
            &output,
            tracked,
        ) {
            eprintln!("lidar_tracker: failed to publish tracks: {error:#}");
        }

        let elapsed_us = monotonic_now_ns().saturating_sub(start_ns) / 1_000;
        callback_stats.borrow_mut().record(
            elapsed_us,
            tracker.active_tracks() as u32,
            tracker.confirmed_tracks() as u32,
            tracker.total_ids(),
        );
    })
    .map_err(|error| anyhow!("failed to subscribe to {BBOXES_TOPIC}: {error}"))?;

    println!(
        "lidar_tracker: {BBOXES_TOPIC} + {IMU_TOPIC} -> {TRACKS_TOPIC} \
         (CV-KF, Hungarian, gate={GATE_DISTANCE}m, min_hits={MIN_HITS}, max_age={MAX_AGE}, \
         wall filter + IMU yaw compensation)"
    );
    let result = node.spin();
    stats.borrow_mut().print_global();
    result.map_err(|error| anyhow!("tracker event loop failed: {error}"))
}

fn wait_for_bboxes(timeout: Duration) -> Result<()> {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        if payload_type_name(BBOXES_TOPIC).as_deref() == Some("talos_msgs/BBox3DArray128") {
            return Ok(());
        }
        if std::time::Instant::now() >= deadline {
            bail!("no active `talos_msgs/BBox3DArray128` publisher on {BBOXES_TOPIC}; start lidar_perception first");
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn publish_tracks(
    publisher: &Publisher<TrackedObjectArray128>,
    timestamp_ns: u64,
    sequence: u64,
    objects: &[TrackedObject3D; MAX_TRACKS],
    count: usize,
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan track array: {error}"))?;

    // SAFETY: header/count and all 128 object slots are initialized before `assume_init`
    // (unused slots are zeroed).
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq: sequence,
            timestamp_ns,
        });
        ptr::addr_of_mut!((*payload).count).write(count as u32);
        let destination = ptr::addr_of_mut!((*payload).objects).cast::<TrackedObject3D>();
        ptr::write_bytes(destination, 0, MAX_TRACKS);
        for (index, object) in objects.iter().enumerate().take(count) {
            destination.add(index).write(*object);
        }
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send track array: {error}"))?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Kalman filter (constant velocity, 6 state / 3 measurement)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Kalman {
    /// [x, y, z, vx, vy, vz]
    x: [f32; 6],
    /// 6x6 covariance, row-major.
    p: [f32; 36],
}

#[inline]
fn p_index(row: usize, column: usize) -> usize {
    row * 6 + column
}

impl Kalman {
    fn new(position: [f32; 3]) -> Self {
        let mut p = [0.0f32; 36];
        for axis in 0..3 {
            p[p_index(axis, axis)] = 1.0;
            p[p_index(axis + 3, axis + 3)] = 10.0;
        }
        Self {
            x: [position[0], position[1], position[2], 0.0, 0.0, 0.0],
            p,
        }
    }

    fn predict(&mut self, dt: f32) {
        for axis in 0..3 {
            self.x[axis] += dt * self.x[axis + 3];
        }

        let p = self.p;
        let mut next = [0.0f32; 36];
        for row in 0..3 {
            for column in 0..3 {
                next[p_index(row, column)] = p[p_index(row, column)]
                    + dt * (p[p_index(row, column + 3)] + p[p_index(row + 3, column)])
                    + dt * dt * p[p_index(row + 3, column + 3)];
                let cross = p[p_index(row, column + 3)] + dt * p[p_index(row + 3, column + 3)];
                next[p_index(row, column + 3)] = cross;
                next[p_index(row + 3, column)] = cross;
                next[p_index(row + 3, column + 3)] = p[p_index(row + 3, column + 3)];
            }
        }

        let q_position = PROCESS_NOISE * dt.powi(4) * 0.25;
        let q_cross = PROCESS_NOISE * dt.powi(3) * 0.5;
        let q_velocity = PROCESS_NOISE * dt * dt;
        for axis in 0..3 {
            next[p_index(axis, axis)] += q_position;
            next[p_index(axis, axis + 3)] += q_cross;
            next[p_index(axis + 3, axis)] += q_cross;
            next[p_index(axis + 3, axis + 3)] += q_velocity;
        }
        self.p = next;
    }

    fn update(&mut self, measurement: [f32; 3]) {
        let p = self.p;

        // S = H P H^T + R = P00 + R * I
        let mut s = [[0.0f32; 3]; 3];
        for row in 0..3 {
            for column in 0..3 {
                s[row][column] =
                    p[p_index(row, column)] + if row == column { MEASUREMENT_VAR } else { 0.0 };
            }
        }
        let Some(inverse) = invert3(&s) else {
            return;
        };

        // K = P H^T S^-1 (6x3)
        let mut gain = [[0.0f32; 3]; 6];
        for row in 0..6 {
            for column in 0..3 {
                let mut sum = 0.0;
                for inner in 0..3 {
                    sum += p[p_index(row, inner)] * inverse[inner][column];
                }
                gain[row][column] = sum;
            }
        }

        let innovation = [
            measurement[0] - self.x[0],
            measurement[1] - self.x[1],
            measurement[2] - self.x[2],
        ];
        for (row, gain_row) in gain.iter().enumerate() {
            self.x[row] += gain_row[0] * innovation[0]
                + gain_row[1] * innovation[1]
                + gain_row[2] * innovation[2];
        }

        // P = (I - K H) P
        let mut next = p;
        for row in 0..6 {
            for column in 0..6 {
                next[p_index(row, column)] -= gain[row][0] * p[p_index(0, column)]
                    + gain[row][1] * p[p_index(1, column)]
                    + gain[row][2] * p[p_index(2, column)];
            }
        }
        self.p = next;
    }

    fn position(&self) -> [f32; 3] {
        [self.x[0], self.x[1], self.x[2]]
    }

    fn velocity(&self) -> [f32; 3] {
        [self.x[3], self.x[4], self.x[5]]
    }
}

fn invert3(matrix: &[[f32; 3]; 3]) -> Option<[[f32; 3]; 3]> {
    let a = matrix[0][0];
    let b = matrix[0][1];
    let c = matrix[0][2];
    let d = matrix[1][0];
    let e = matrix[1][1];
    let f = matrix[1][2];
    let g = matrix[2][0];
    let h = matrix[2][1];
    let i = matrix[2][2];

    let determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    if !determinant.is_finite() || determinant.abs() < 1.0e-9 {
        return None;
    }
    let scale = 1.0 / determinant;
    Some([
        [
            (e * i - f * h) * scale,
            (c * h - b * i) * scale,
            (b * f - c * e) * scale,
        ],
        [
            (f * g - d * i) * scale,
            (a * i - c * g) * scale,
            (c * d - a * f) * scale,
        ],
        [
            (d * h - e * g) * scale,
            (b * g - a * h) * scale,
            (a * e - b * d) * scale,
        ],
    ])
}

// ---------------------------------------------------------------------------
// Hungarian matching
// ---------------------------------------------------------------------------

/// Square Hungarian solver with preallocated work arrays. The cost matrix is augmented
/// with zero-cost "unmatched" dummy rows/columns so tracks and detections may stay
/// unmatched without special-casing the solver.
fn wrap_pi(angle: f32) -> f32 {
    let mut wrapped = angle;
    while wrapped > std::f32::consts::PI {
        wrapped -= 2.0 * std::f32::consts::PI;
    }
    while wrapped < -std::f32::consts::PI {
        wrapped += 2.0 * std::f32::consts::PI;
    }
    wrapped
}

fn bev_distance(left: [f32; 3], right: [f32; 3]) -> f32 {
    let dx = left[0] - right[0];
    let dy = left[1] - right[1];
    (dx * dx + dy * dy).sqrt()
}

struct Matcher {
    stride: usize,
    cost: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    p: Vec<usize>,
    way: Vec<usize>,
    minv: Vec<f32>,
    used: Vec<bool>,
    matched_track: Vec<bool>,
    matched_detection: Vec<bool>,
    detection_of_track: Vec<usize>,
}

impl Matcher {
    fn new() -> Self {
        let stride = MAX_NODES + 1;
        Self {
            stride,
            cost: vec![0.0; stride * stride],
            u: vec![0.0; stride],
            v: vec![0.0; stride],
            p: vec![0; stride],
            way: vec![0; stride],
            minv: vec![0.0; stride],
            used: vec![false; stride],
            matched_track: vec![false; MAX_TRACKS],
            matched_detection: vec![false; MAX_DETECTIONS],
            detection_of_track: vec![usize::MAX; MAX_TRACKS],
        }
    }

    /// Associates predicted track centres with detections. Returns nothing; results are
    /// exposed through `matched_track`, `matched_detection` and `detection_of_track`.
    fn associate(&mut self, track_positions: &[[f32; 3]], detections: &[BBox3D], gate: f32) {
        let track_count = track_positions.len().min(MAX_TRACKS);
        let detection_count = detections.len().min(MAX_DETECTIONS);
        let nodes = track_count + detection_count;

        self.matched_track[..track_count].fill(false);
        self.matched_detection[..detection_count].fill(false);
        self.detection_of_track[..track_count].fill(usize::MAX);
        if nodes == 0 {
            return;
        }

        let stride = self.stride;
        self.cost[..(nodes + 1) * stride].fill(BIG_COST);

        for (track, position) in track_positions[..track_count].iter().enumerate() {
            for (detection, detection_box) in detections[..detection_count].iter().enumerate() {
                let dx = position[0] - detection_box.center[0];
                let dy = position[1] - detection_box.center[1];
                let distance = (dx * dx + dy * dy).sqrt();
                if distance <= gate {
                    self.cost[(track + 1) * stride + (detection + 1)] = distance;
                }
            }
            // Unmatched-track dummy column. The dummy costs exactly the gate so a real
            // association (distance <= gate) is never worse than leaving the track idle.
            self.cost[(track + 1) * stride + (detection_count + 1 + track)] = gate;
        }
        for detection in 0..detection_count {
            // Unmatched-detection dummy row.
            self.cost[(track_count + 1 + detection) * stride + (detection + 1)] = gate;
        }
        // Dummy rows may pair with any dummy column at zero cost so a perfect assignment
        // always exists when some tracks/detections are matched for real.
        for detection in 0..detection_count {
            for track in 0..track_count {
                self.cost[(track_count + 1 + detection) * stride + (detection_count + 1 + track)] =
                    0.0;
            }
        }

        self.u[..=nodes].fill(0.0);
        self.v[..=nodes].fill(0.0);
        self.p[..=nodes].fill(0);
        self.way[..=nodes].fill(0);

        for row in 1..=nodes {
            self.p[0] = row;
            let mut column0 = 0usize;
            self.minv[..=nodes].fill(INF);
            self.used[..=nodes].fill(false);

            loop {
                self.used[column0] = true;
                let row0 = self.p[column0];
                let mut delta = INF;
                let mut column1 = 0usize;

                for column in 1..=nodes {
                    if self.used[column] {
                        continue;
                    }
                    let current = self.cost[row0 * stride + column] - self.u[row0] - self.v[column];
                    if current < self.minv[column] {
                        self.minv[column] = current;
                        self.way[column] = column0;
                    }
                    if self.minv[column] < delta {
                        delta = self.minv[column];
                        column1 = column;
                    }
                }

                for column in 0..=nodes {
                    if self.used[column] {
                        self.u[self.p[column]] += delta;
                        self.v[column] -= delta;
                    } else {
                        self.minv[column] -= delta;
                    }
                }

                column0 = column1;
                if self.p[column0] == 0 {
                    break;
                }
            }

            loop {
                let previous = self.way[column0];
                self.p[column0] = self.p[previous];
                column0 = previous;
                if column0 == 0 {
                    break;
                }
            }
        }

        for column in 1..=detection_count {
            let row = self.p[column];
            if row >= 1 && row <= track_count && self.cost[row * stride + column] <= gate {
                self.matched_track[row - 1] = true;
                self.matched_detection[column - 1] = true;
                self.detection_of_track[row - 1] = column - 1;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Tracks and lifecycle
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Track {
    id: u32,
    kf: Kalman,
    size: [f32; 3],
    yaw: f32,
    point_count: u32,
    class_id: u32,
    age: u32,
    hits: u32,
    misses: u32,
    confirmed: bool,
}

impl Track {
    fn new(id: u32, detection: &BBox3D) -> Self {
        Self {
            id,
            kf: Kalman::new(detection.center),
            size: detection.size,
            yaw: detection.yaw,
            point_count: detection.point_count,
            class_id: detection.class_id,
            age: 1,
            hits: 1,
            misses: 0,
            confirmed: false,
        }
    }

    fn bbox(&self) -> BBox3D {
        BBox3D {
            center: self.kf.position(),
            size: self.size,
            yaw: self.yaw,
            point_count: self.point_count,
            class_id: self.class_id,
        }
    }
}

struct YawState {
    last_timestamp_ns: u64,
    frame: ImuFrame,
    orientation: [f32; 4],
}

impl YawState {
    fn new(frame: ImuFrame) -> Self {
        Self {
            last_timestamp_ns: 0,
            frame,
            orientation: [0.0, 0.0, 0.0, 1.0],
        }
    }

    fn update(&mut self, msg: &ImuMsg) {
        let q = msg.orientation;
        if imu::valid_quaternion(q) {
            self.orientation = imu::quat_to_lidar(self.frame, q);
        } else if self.last_timestamp_ns != 0 {
            let accel = imu::linear_acceleration(self.frame, msg.accel);
            let accel_valid = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2] > 1.0;
            if accel_valid {
                let dt = (msg
                    .header
                    .timestamp_ns
                    .saturating_sub(self.last_timestamp_ns) as f32
                    / 1.0e9)
                    .clamp(0.0, 0.1);
                let gyro = imu::angular_velocity(self.frame, msg.gyro);
                self.orientation = imu::integrate_right(self.orientation, gyro, dt);
            }
        }
        self.last_timestamp_ns = msg.header.timestamp_ns;
    }

    fn yaw(&self) -> f32 {
        imu::yaw(self.orientation)
    }
}

fn is_static_wall(bbox: &BBox3D) -> bool {
    let long = bbox.size[0].max(bbox.size[1]);
    let short = bbox.size[0].min(bbox.size[1]);
    // Orientation-independent: a 45-degree rotated car has a 4.45x4.45 AABB and
    // must not be removed. Only genuinely long/thin walls or extreme structures go.
    long > WALL_ABSOLUTE_LONG_SIDE || (long > WALL_MIN_LONG_SIDE && short < WALL_MAX_SHORT_SIDE)
}

struct Tracker {
    tracks: Vec<Track>,
    next_id: u32,
    last_timestamp_ns: u64,
    matcher: Matcher,
    /// Detections seen once but not promoted to a track yet.
    pending: [BBox3D; MAX_DETECTIONS],
    pending_count: usize,
}

impl Tracker {
    fn new() -> Self {
        Self {
            tracks: Vec::with_capacity(MAX_TRACKS),
            next_id: 1,
            last_timestamp_ns: 0,
            matcher: Matcher::new(),
            pending: [ZERO_BOX; MAX_DETECTIONS],
            pending_count: 0,
        }
    }

    fn active_tracks(&self) -> usize {
        self.tracks.len()
    }

    fn confirmed_tracks(&self) -> usize {
        self.tracks.iter().filter(|track| track.confirmed).count()
    }

    fn total_ids(&self) -> u32 {
        self.next_id.saturating_sub(1)
    }

    /// Runs one tracking frame and fills `output` with confirmed tracks. Returns the number
    /// of confirmed tracks written.
    fn step(
        &mut self,
        detections: &[BBox3D],
        timestamp_ns: u64,
        yaw: f32,
        output: &mut [TrackedObject3D; MAX_TRACKS],
    ) -> usize {
        let detections = &detections[..detections.len().min(MAX_DETECTIONS)];

        let dt = if self.last_timestamp_ns == 0 {
            0.0
        } else {
            let delta = timestamp_ns.saturating_sub(self.last_timestamp_ns) as f32 / 1.0e9;
            if delta > 0.0 {
                delta.clamp(DT_MIN, DT_MAX)
            } else {
                DT_MIN
            }
        };
        self.last_timestamp_ns = timestamp_ns;

        if dt > 0.0 {
            for track in &mut self.tracks {
                track.kf.predict(dt);
            }
        }

        let mut positions = [[0.0f32; 3]; MAX_TRACKS];
        let track_count = self.tracks.len();
        for (index, track) in self.tracks.iter().enumerate() {
            positions[index] = track.kf.position();
        }

        self.matcher
            .associate(&positions[..track_count], detections, GATE_DISTANCE);

        for index in 0..track_count {
            let track = &mut self.tracks[index];
            if self.matcher.matched_track[index] {
                let detection = &detections[self.matcher.detection_of_track[index]];
                track.kf.update(detection.center);
                track.size = detection.size;
                track.yaw = detection.yaw;
                track.point_count = detection.point_count;
                track.class_id = detection.class_id;
                track.hits += 1;
                track.age += 1;
                track.misses = 0;
                if track.hits >= MIN_HITS {
                    track.confirmed = true;
                }
            } else {
                track.hits = 0;
                track.age += 1;
                track.misses += 1;
            }
        }

        self.tracks.retain(|track| track.misses < MAX_AGE);

        // Require two consecutive observations before allocating a track id. This
        // suppresses single-frame clusters without delaying confirmed tracks much.
        let old_pending = self.pending;
        let old_pending_count = self.pending_count;
        self.pending_count = 0;
        for (detection_index, detection) in detections.iter().enumerate() {
            if self.matcher.matched_detection[detection_index] {
                continue;
            }
            let mut promoted = false;
            for pending in &old_pending[..old_pending_count] {
                if bev_distance(pending.center, detection.center) <= GATE_DISTANCE {
                    promoted = true;
                    break;
                }
            }
            if promoted {
                if self.tracks.len() < MAX_TRACKS {
                    self.tracks.push(Track::new(self.next_id, detection));
                    self.next_id += 1;
                }
            } else if self.pending_count < MAX_DETECTIONS {
                self.pending[self.pending_count] = *detection;
                self.pending_count += 1;
            }
        }

        let mut count = 0usize;
        let (sin_out, cos_out) = (-yaw).sin_cos();
        for track in &self.tracks {
            if !track.confirmed || count == MAX_TRACKS {
                continue;
            }
            let mut bbox = track.bbox();
            bbox.yaw = wrap_pi(bbox.yaw - yaw);
            let center = bbox.center;
            bbox.center = [
                cos_out * center[0] - sin_out * center[1],
                sin_out * center[0] + cos_out * center[1],
                center[2],
            ];
            let velocity = track.kf.velocity();
            output[count] = TrackedObject3D {
                track_id: track.id,
                bbox,
                velocity: [
                    cos_out * velocity[0] - sin_out * velocity[1],
                    sin_out * velocity[0] + cos_out * velocity[1],
                    velocity[2],
                ],
                age: track.age,
                hits: track.hits,
            };
            count += 1;
        }
        count
    }
}

// ---------------------------------------------------------------------------
// Stats
// ---------------------------------------------------------------------------

fn monotonic_now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `ts` is a valid, writable `timespec`; `CLOCK_MONOTONIC` is always supported
    // on Linux and `clock_gettime` does not retain the pointer.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    assert_eq!(rc, 0, "clock_gettime(CLOCK_MONOTONIC) failed");
    (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
}

struct Stats {
    window_start_ns: u64,
    window_frames: u64,
    window_us: u64,
    active: u32,
    confirmed: u32,
    total_ids: u32,
    global_us: [u64; GLOBAL_CAP],
    global_len: usize,
    global_frames: u64,
    global_sum_us: u64,
}

impl Stats {
    fn new(now_ns: u64) -> Self {
        Self {
            window_start_ns: now_ns,
            window_frames: 0,
            window_us: 0,
            active: 0,
            confirmed: 0,
            total_ids: 0,
            global_us: [0; GLOBAL_CAP],
            global_len: 0,
            global_frames: 0,
            global_sum_us: 0,
        }
    }

    fn record(&mut self, elapsed_us: u64, active: u32, confirmed: u32, total_ids: u32) {
        self.window_frames += 1;
        self.window_us += elapsed_us;
        self.active = active;
        self.confirmed = confirmed;
        self.total_ids = total_ids;

        if self.global_len < GLOBAL_CAP {
            self.global_us[self.global_len] = elapsed_us;
            self.global_len += 1;
        }
        self.global_frames += 1;
        self.global_sum_us += elapsed_us;
    }

    fn report_window(&mut self, now_ns: u64) {
        if self.window_frames == 0 || now_ns.saturating_sub(self.window_start_ns) < 1_000_000_000 {
            return;
        }
        println!(
            "[lidar_tracker] frames={} avg_us={:.0} active={} confirmed={} total_ids={}",
            self.window_frames,
            self.window_us as f64 / self.window_frames as f64,
            self.active,
            self.confirmed,
            self.total_ids
        );
        self.window_start_ns = now_ns;
        self.window_frames = 0;
        self.window_us = 0;
    }

    fn print_global(&mut self) {
        if self.global_frames == 0 {
            println!("[global] no frames processed");
            return;
        }
        let samples = &mut self.global_us[..self.global_len];
        samples.sort_unstable();
        let mean = self.global_sum_us as f64 / self.global_frames as f64;
        let p99 = percentile(samples, 99);
        println!(
            "[global] frames={} mean_us={:.0} p99_us={} total_ids={}",
            self.global_frames, mean, p99, self.total_ids
        );
    }
}

fn percentile(sorted: &[u64], percentile: usize) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    sorted[(sorted.len() * percentile / 100).min(sorted.len() - 1)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn imu(timestamp_ns: u64, gyro: [f32; 3]) -> ImuMsg {
        ImuMsg {
            header: MsgHeader {
                seq: 0,
                timestamp_ns,
            },
            accel: [0.0, 0.0, 9.81],
            gyro,
            orientation: [0.0, 0.0, 0.0, 0.0],
        }
    }

    fn detection(x: f32, y: f32) -> BBox3D {
        BBox3D {
            center: [x, y, 0.5],
            size: [2.0, 2.0, 1.5],
            yaw: 0.0,
            point_count: 100,
            class_id: 0,
        }
    }

    #[test]
    fn invert3_inverts_a_symmetric_matrix() {
        let matrix = [[4.0, 1.0, 0.0], [1.0, 3.0, 0.5], [0.0, 0.5, 2.0]];
        let inverse = invert3(&matrix).expect("invertible");
        for (row, matrix_row) in matrix.iter().enumerate() {
            for (column, _) in matrix[0].iter().enumerate() {
                let sum: f32 = inverse
                    .iter()
                    .enumerate()
                    .map(|(inner, inverse_row)| matrix_row[inner] * inverse_row[column])
                    .sum();
                let expected = if row == column { 1.0 } else { 0.0 };
                assert!(
                    (sum - expected).abs() < 1.0e-4,
                    "row={row} column={column} sum={sum}"
                );
            }
        }
    }

    #[test]
    fn kalman_converges_to_constant_velocity() {
        let mut filter = Kalman::new([0.0, 0.0, 0.0]);
        for step in 1..=12 {
            filter.predict(0.1);
            filter.update([step as f32, 0.0, 0.0]);
        }
        let velocity = filter.velocity();
        assert!((velocity[0] - 10.0).abs() < 2.0, "vx={}", velocity[0]);
        assert!(velocity[1].abs() < 0.5);
    }

    #[test]
    fn hungarian_matches_nearest_detections() {
        let mut matcher = Matcher::new();
        let positions = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]];
        let detections = [detection(0.4, 0.0), detection(10.6, 0.0)];
        matcher.associate(&positions, &detections, GATE_DISTANCE);
        assert!(matcher.matched_track[0] && matcher.matched_track[1]);
        assert_eq!(matcher.detection_of_track[0], 0);
        assert_eq!(matcher.detection_of_track[1], 1);
    }

    #[test]
    fn gating_rejects_distant_detections() {
        let mut matcher = Matcher::new();
        let positions = [[0.0, 0.0, 0.0]];
        let detections = [detection(5.0, 0.0)];
        matcher.associate(&positions, &detections, GATE_DISTANCE);
        assert!(!matcher.matched_track[0]);
        assert!(!matcher.matched_detection[0]);
    }

    #[test]
    fn tracker_confirms_after_three_hits_and_deletes_after_max_age() {
        let mut tracker = Tracker::new();
        let mut output = [ZERO_TRACK; MAX_TRACKS];

        for frame in 0..4u64 {
            let detections = [detection(0.0, 0.0)];
            let timestamp = (frame + 1) * 100_000_000;
            let count = tracker.step(&detections, timestamp, 0.0, &mut output);
            if frame < 3 {
                assert_eq!(count, 0, "track must not be confirmed before 3 hits");
            } else {
                assert_eq!(count, 1);
                assert_eq!(output[0].track_id, 1);
                assert_eq!(output[0].hits, 3);
                assert_eq!(output[0].age, 3);
            }
        }

        for frame in 4..9u64 {
            let timestamp = (frame + 1) * 100_000_000;
            let count = tracker.step(&[], timestamp, 0.0, &mut output);
            if frame < 8 {
                assert_eq!(
                    count, 1,
                    "confirmed track must survive up to max_age misses"
                );
            } else {
                assert_eq!(count, 0, "track must be deleted after 5 misses");
            }
        }
        assert_eq!(tracker.total_ids(), 1);
    }

    #[test]
    fn optical_gyro_yaw_integrates_left_and_right() {
        // M2DGR optical frame: lidar +Z = -imu Y. Ten 100 ms steps == 1 s.
        let mut left = YawState::new(ImuFrame::CameraOptical);
        for step in 1..=11u64 {
            left.update(&imu(
                step * 100_000_000,
                [0.0, -std::f32::consts::FRAC_PI_2, 0.0],
            ));
        }
        assert!((left.yaw() - std::f32::consts::FRAC_PI_2).abs() < 1.0e-4);

        let mut right = YawState::new(ImuFrame::CameraOptical);
        for step in 1..=11u64 {
            right.update(&imu(
                step * 100_000_000,
                [0.0, std::f32::consts::FRAC_PI_2, 0.0],
            ));
        }
        assert!((right.yaw() + std::f32::consts::FRAC_PI_2).abs() < 1.0e-4);
    }

    #[test]
    fn invalid_quaternion_does_not_reset_yaw() {
        let mut state = YawState::new(ImuFrame::Lidar);
        state.orientation = imu::integrate_right([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.2], 1.0);
        state.last_timestamp_ns = 1_000_000_000;
        let msg = ImuMsg {
            header: MsgHeader {
                seq: 0,
                timestamp_ns: 1_100_000_000,
            },
            accel: [0.0, 0.0, 9.81],
            gyro: [0.0, 0.0, 0.0],
            orientation: [f32::INFINITY, 0.0, 0.0, 1.0],
        };
        state.update(&msg);
        assert!((state.yaw() - 0.2).abs() < 1.0e-4);
    }

    #[test]
    fn static_walls_are_rejected() {
        let mut wall = detection(0.0, 8.0);
        wall.size = [9.0, 0.4, 2.0];
        assert!(is_static_wall(&wall));
        let mut car = detection(0.0, 8.0);
        car.size = [4.45, 4.45, 1.6]; // 45-degree rotated 4.5 x 1.8 vehicle
        assert!(!is_static_wall(&car));
        let mut huge = detection(0.0, 8.0);
        huge.size = [13.0, 3.0, 2.0];
        assert!(is_static_wall(&huge));
    }

    #[test]
    fn output_stays_in_current_lidar_frame_after_left_turn() {
        let mut tracker = Tracker::new();
        let mut output = [ZERO_TRACK; MAX_TRACKS];
        // World-frame static target at (10, 0); robot has turned +90 degrees.
        let world_detection = [detection(10.0, 0.0)];
        for frame in 0..4u64 {
            tracker.step(
                &world_detection,
                (frame + 1) * 100_000_000,
                std::f32::consts::FRAC_PI_2,
                &mut output,
            );
        }
        assert!(output[0].bbox.center[0].abs() < 1.0e-4);
        assert!((output[0].bbox.center[1] + 10.0).abs() < 1.0e-4);
        assert!(output[0].velocity[0].abs() < 1.0e-3);
        assert!(output[0].velocity[1].abs() < 1.0e-3);
    }

    #[test]
    fn track_ids_are_monotonic() {
        let mut tracker = Tracker::new();
        let mut output = [ZERO_TRACK; MAX_TRACKS];
        for frame in 0..3u64 {
            let detections = [detection(0.0, 0.0), detection(10.0, 0.0)];
            tracker.step(&detections, (frame + 1) * 100_000_000, 0.0, &mut output);
        }
        assert_eq!(tracker.total_ids(), 2);

        for frame in 3..8u64 {
            tracker.step(&[], (frame + 1) * 100_000_000, 0.0, &mut output);
        }
        let detections = [detection(0.0, 0.0)];
        tracker.step(&detections, 900_000_000, 0.0, &mut output);
        tracker.step(&detections, 1_000_000_000, 0.0, &mut output);
        assert_eq!(tracker.total_ids(), 3);
    }
}
