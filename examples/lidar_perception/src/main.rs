//! Pure-Rust LiDAR perception node for the Talos v0.4 M2DGR loop.
//!
//! Pipeline per frame:
//! 1. ROI crop (`|x|,|y| <= 30 m`, `-2 m <= z <= 3 m`) and ego-vehicle blind-zone removal;
//! 2. lightweight RANSAC plane fit over low-height candidates for ground segmentation;
//! 3. 2D BEV occupancy grid (0.25 m) + BFS connected components for obstacle clustering;
//! 4. axis-aligned 3D bounding boxes per valid cluster;
//! 5. zero-copy publish of the obstacle cloud and the box array with the input timestamp.
//!
//! All scratch buffers are allocated once in [`PerceptionState`]; the per-frame path performs
//! no heap allocation and does not use an async runtime.

use core::fmt::Debug;
use std::cell::RefCell;
use std::ptr;
use std::rc::Rc;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use iceoryx2::prelude::ZeroCopySend;
use talos_core::{payload_type_name, Node, Publisher, Qos};
use talos_msgs::{BBox3D, BBox3DArray128, MsgHeader, PointCloud24k, PointCloud64k, PointXYZI};

const LIDAR_TOPIC: &str = "/sensor/lidar";
const OBSTACLES_TOPIC: &str = "/perception/obstacles";
const GROUND_TOPIC: &str = "/perception/ground";
const BBOXES_TOPIC: &str = "/perception/bboxes";

const ROI_HALF_EXTENT: f32 = 30.0;
const ROI_Z_MIN: f32 = -2.0;
const ROI_Z_MAX: f32 = 3.0;
const EGO_BLIND_RADIUS_SQ: f32 = 0.8 * 0.8;

const RANSAC_ITERATIONS: usize = 40;
const RANSAC_DISTANCE: f32 = 0.20;
const RANSAC_GROUND_DEPTH: f32 = 1.5;
const RANSAC_CANDIDATE_Z_MAX: f32 = 0.3;
const RANSAC_MIN_VERTICAL_RATIO: f32 = 0.75;
const RANSAC_MIN_INLIERS: usize = 30;

/// Sectorized ground fitting: 6 angular sectors x 3 radial bands.
const GROUND_SECTORS: usize = 6;
const GROUND_BANDS: usize = 3;
const GROUND_ZONES: usize = GROUND_SECTORS * GROUND_BANDS;
const ZONE_RANSAC_ITERATIONS: usize = 24;
const ZONE_MIN_CANDIDATES: usize = 24;
const ZONE_MIN_INLIERS: usize = 18;

const GRID_RESOLUTION: f32 = 0.25;
const GRID_DIM: usize = (2.0 * ROI_HALF_EXTENT / GRID_RESOLUTION) as usize; // 240
const GRID_CELLS: usize = GRID_DIM * GRID_DIM;
const MIN_CLUSTER_POINTS: u32 = 40;
const MIN_CLUSTER_EXTENT: f32 = 0.3;
const MIN_CLUSTER_HEIGHT: f32 = 0.25;
const MAX_CLUSTER_EXTENT: f32 = 10.0;
const MAX_CLUSTER_HEIGHT: f32 = 4.0;

const MAX_POINTS: usize = PointCloud64k::MAX_POINTS;
const GLOBAL_CAP: usize = 4096;
const ZERO_BOX: BBox3D = BBox3D {
    center: [0.0; 3],
    size: [0.0; 3],
    yaw: 0.0,
    point_count: 0,
    class_id: 0,
};

/// Common accessors for the two supported input cloud payloads.
trait CloudFrame {
    fn header(&self) -> &MsgHeader;
    fn points(&self) -> &[PointXYZI];
}

impl CloudFrame for PointCloud64k {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn points(&self) -> &[PointXYZI] {
        &self.points[..(self.count as usize).min(Self::MAX_POINTS)]
    }
}

impl CloudFrame for PointCloud24k {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn points(&self) -> &[PointXYZI] {
        &self.points[..(self.count as usize).min(Self::MAX_POINTS)]
    }
}

fn main() {
    if let Err(error) = run() {
        eprintln!("lidar_perception: {error:#}");
        std::process::exit(1);
    }
}

fn run() -> Result<()> {
    let mut node =
        Node::new("lidar_perception").map_err(|error| anyhow!("failed to create node: {error}"))?;

    let obstacles = node
        .create_publisher::<PointCloud64k>(OBSTACLES_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {OBSTACLES_TOPIC} publisher: {error}"))?;
    let ground = node
        .create_publisher::<PointCloud64k>(GROUND_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {GROUND_TOPIC} publisher: {error}"))?;
    let bboxes = node
        .create_publisher::<BBox3DArray128>(BBOXES_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {BBOXES_TOPIC} publisher: {error}"))?;

    let stats = Rc::new(RefCell::new(Stats::new(monotonic_now_ns())));
    let timer_stats = Rc::clone(&stats);
    node.create_timer(Duration::from_millis(200), move || {
        timer_stats.borrow_mut().report_window(monotonic_now_ns());
    })
    .map_err(|error| anyhow!("failed to create the stats timer: {error}"))?;

    let lidar_kind = wait_for_lidar(Duration::from_secs(10))?;
    match lidar_kind.as_str() {
        "talos_msgs/PointCloud64k" => {
            subscribe::<PointCloud64k>(&mut node, obstacles, ground, bboxes, stats.clone())?
        }
        "talos_msgs/PointCloud24k" => {
            subscribe::<PointCloud24k>(&mut node, obstacles, ground, bboxes, stats.clone())?
        }
        other => bail!("unsupported payload type `{other}` on {LIDAR_TOPIC}"),
    }

    println!(
        "lidar_perception: {LIDAR_TOPIC} ({lidar_kind}) -> {GROUND_TOPIC} + {OBSTACLES_TOPIC} \
         + {BBOXES_TOPIC} (sector ground fit, Ctrl+C to stop)"
    );
    let result = node.spin();
    stats.borrow_mut().print_global();
    result.map_err(|error| anyhow!("perception event loop failed: {error}"))
}

fn subscribe<T>(
    node: &mut Node,
    obstacles: Publisher<PointCloud64k>,
    ground: Publisher<PointCloud64k>,
    bboxes: Publisher<BBox3DArray128>,
    stats: Rc<RefCell<Stats>>,
) -> Result<()>
where
    T: CloudFrame + ZeroCopySend + Debug + 'static,
{
    let mut state = PerceptionState::new();
    let mut sequence = 0u64;
    node.create_subscriber::<T, _>(LIDAR_TOPIC, Qos::Sensor, move |msg: &T| {
        sequence += 1;
        if let Err(error) = process_frame(
            &mut state, msg, sequence, &ground, &obstacles, &bboxes, &stats,
        ) {
            eprintln!("lidar_perception: frame {sequence} failed: {error:#}");
        }
    })
    .map_err(|error| anyhow!("failed to subscribe to {LIDAR_TOPIC}: {error}"))
}

fn wait_for_lidar(timeout: Duration) -> Result<String> {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        if let Some(kind) = payload_type_name(LIDAR_TOPIC) {
            return Ok(kind);
        }
        if std::time::Instant::now() >= deadline {
            bail!("no active publisher on {LIDAR_TOPIC}; start bag_player first");
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

struct PerceptionState {
    roi: Vec<bool>,
    ground: Vec<bool>,
    candidates: Vec<u32>,
    zone_candidates: [Vec<u32>; GROUND_ZONES],
    zone_planes: [[f32; 4]; GROUND_ZONES],
    zone_valid: [bool; GROUND_ZONES],
    cell_head: Vec<i32>,
    next: Vec<i32>,
    visited: Vec<u64>,
    queue: Vec<u32>,
    rng: u32,
}

impl PerceptionState {
    fn new() -> Self {
        Self {
            roi: vec![false; MAX_POINTS],
            ground: vec![false; MAX_POINTS],
            candidates: Vec::with_capacity(MAX_POINTS),
            zone_candidates: std::array::from_fn(|_| Vec::with_capacity(MAX_POINTS / GROUND_ZONES)),
            zone_planes: [[0.0; 4]; GROUND_ZONES],
            zone_valid: [false; GROUND_ZONES],
            cell_head: vec![-1; GRID_CELLS],
            next: vec![-1; MAX_POINTS],
            visited: vec![0; GRID_CELLS.div_ceil(64)],
            queue: Vec::with_capacity(GRID_CELLS),
            rng: 0x1234_5678,
        }
    }
}

fn process_frame<T: CloudFrame>(
    state: &mut PerceptionState,
    msg: &T,
    sequence: u64,
    ground: &Publisher<PointCloud64k>,
    obstacles: &Publisher<PointCloud64k>,
    bboxes: &Publisher<BBox3DArray128>,
    stats: &Rc<RefCell<Stats>>,
) -> Result<()> {
    let start_ns = monotonic_now_ns();
    let source = msg.points();
    let count = source.len().min(MAX_POINTS);
    let timestamp_ns = msg.header().timestamp_ns;

    state.roi[..count].fill(false);
    state.ground[..count].fill(false);
    state.candidates.clear();
    for zone in &mut state.zone_candidates {
        zone.clear();
    }
    state.zone_valid.fill(false);

    for (index, point) in source[..count].iter().enumerate() {
        if !point.x.is_finite() || !point.y.is_finite() || !point.z.is_finite() {
            continue;
        }
        if point.x.abs() > ROI_HALF_EXTENT
            || point.y.abs() > ROI_HALF_EXTENT
            || !(ROI_Z_MIN..=ROI_Z_MAX).contains(&point.z)
        {
            continue;
        }
        if point.x * point.x + point.y * point.y < EGO_BLIND_RADIUS_SQ {
            continue;
        }
        state.roi[index] = true;
        if point.z <= RANSAC_CANDIDATE_Z_MAX {
            state.candidates.push(index as u32);
            let zone = ground_zone(point.x, point.y);
            state.zone_candidates[zone].push(index as u32);
        }
    }

    // Fit a plane independently per angular/radial zone. This follows outdoor ramps and
    // crown changes much better than one global plane.
    for zone in 0..GROUND_ZONES {
        if state.zone_candidates[zone].len() < ZONE_MIN_CANDIDATES {
            continue;
        }
        if let Some(plane) = fit_ground_plane(
            &state.zone_candidates[zone],
            source,
            &mut state.rng,
            ZONE_RANSAC_ITERATIONS,
            0.20,
            ZONE_MIN_INLIERS,
        ) {
            state.zone_planes[zone] = plane;
            state.zone_valid[zone] = true;
        }
    }

    // Global plane is a fallback for zones with too few points (e.g. far corners).
    let global_plane = fit_ground(&state.candidates, source, &mut state.rng);

    for (index, point) in source[..count].iter().enumerate() {
        if !state.roi[index] {
            continue;
        }
        let zone = ground_zone(point.x, point.y);
        let plane = if state.zone_valid[zone] {
            Some(state.zone_planes[zone])
        } else {
            global_plane
        };
        if let Some(plane) = plane {
            if point_is_ground(plane, point) {
                state.ground[index] = true;
            }
        }
    }

    let obstacle_count = (0..count)
        .filter(|&index| state.roi[index] && !state.ground[index])
        .count();

    let mut boxes = [ZERO_BOX; BBox3DArray128::MAX_BOXES];
    let box_count = cluster_obstacles(state, source, count, &mut boxes);

    publish_ground(
        ground,
        timestamp_ns,
        sequence,
        &source[..count],
        &state.roi[..count],
        &state.ground[..count],
    )?;
    publish_obstacles(
        obstacles,
        timestamp_ns,
        sequence,
        &source[..count],
        &state.roi[..count],
        &state.ground[..count],
    )?;
    publish_bboxes(bboxes, timestamp_ns, sequence, &boxes, box_count)?;

    let elapsed_us = monotonic_now_ns().saturating_sub(start_ns) / 1_000;
    stats
        .borrow_mut()
        .record(elapsed_us, obstacle_count as u64, box_count as u64);
    Ok(())
}

/// Lightweight RANSAC plane fit over low-height candidates. Returns a normalised plane
/// `[nx, ny, nz, d]` with `n · p + d` signed distance.
fn fit_ground(candidates: &[u32], points: &[PointXYZI], rng: &mut u32) -> Option<[f32; 4]> {
    fit_ground_plane(
        candidates,
        points,
        rng,
        RANSAC_ITERATIONS,
        RANSAC_DISTANCE,
        RANSAC_MIN_INLIERS,
    )
}

fn fit_ground_plane(
    candidates: &[u32],
    points: &[PointXYZI],
    rng: &mut u32,
    iterations: usize,
    distance: f32,
    min_inliers: usize,
) -> Option<[f32; 4]> {
    if candidates.len() < ZONE_MIN_CANDIDATES {
        return None;
    }

    let mut best: Option<[f32; 4]> = None;
    let mut best_score = 0usize;

    for _ in 0..iterations {
        let first = candidates[next_random(rng) as usize % candidates.len()];
        let second = candidates[next_random(rng) as usize % candidates.len()];
        let third = candidates[next_random(rng) as usize % candidates.len()];
        if first == second || first == third || second == third {
            continue;
        }

        let a = points[first as usize];
        let b = points[second as usize];
        let c = points[third as usize];
        let ux = b.x - a.x;
        let uy = b.y - a.y;
        let uz = b.z - a.z;
        let vx = c.x - a.x;
        let vy = c.y - a.y;
        let vz = c.z - a.z;

        let nx = uy * vz - uz * vy;
        let ny = uz * vx - ux * vz;
        let nz = ux * vy - uy * vx;
        let norm = (nx * nx + ny * ny + nz * nz).sqrt();
        if norm < 1.0e-6 {
            continue;
        }
        let inverse_norm = 1.0 / norm;
        let nx = nx * inverse_norm;
        let ny = ny * inverse_norm;
        let nz = nz * inverse_norm;
        if nz.abs() < RANSAC_MIN_VERTICAL_RATIO {
            continue;
        }
        let d = -(nx * a.x + ny * a.y + nz * a.z);

        let mut score = 0usize;
        for &index in candidates {
            let point = &points[index as usize];
            if (nx * point.x + ny * point.y + nz * point.z + d).abs() <= distance {
                score += 1;
            }
        }
        if score > best_score {
            best_score = score;
            best = Some([nx, ny, nz, d]);
        }
    }

    if best_score < min_inliers.max(candidates.len() / 50) {
        None
    } else {
        best.map(normalize_plane_up)
    }
}

fn normalize_plane_up([nx, ny, nz, d]: [f32; 4]) -> [f32; 4] {
    if nz < 0.0 {
        [-nx, -ny, -nz, -d]
    } else {
        [nx, ny, nz, d]
    }
}

fn point_is_ground([nx, ny, nz, d]: [f32; 4], point: &PointXYZI) -> bool {
    let distance = nx * point.x + ny * point.y + nz * point.z + d;
    (-RANSAC_GROUND_DEPTH..=RANSAC_DISTANCE).contains(&distance)
}

fn next_random(state: &mut u32) -> u32 {
    let mut value = *state;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    *state = value;
    value
}

/// Projects non-ground points onto a 0.25 m BEV grid, runs 8-connected BFS components and
/// extracts axis-aligned 3D boxes for clusters that pass the point/size filters.
fn cluster_obstacles(
    state: &mut PerceptionState,
    points: &[PointXYZI],
    count: usize,
    boxes: &mut [BBox3D; BBox3DArray128::MAX_BOXES],
) -> usize {
    let PerceptionState {
        roi,
        ground,
        cell_head,
        next,
        visited,
        queue,
        ..
    } = state;

    cell_head.fill(-1);
    visited.fill(0);

    for index in 0..count {
        if !roi[index] || ground[index] {
            continue;
        }
        let point = &points[index];
        let cell_x = (((point.x + ROI_HALF_EXTENT) / GRID_RESOLUTION) as isize)
            .clamp(0, GRID_DIM as isize - 1) as usize;
        let cell_y = (((point.y + ROI_HALF_EXTENT) / GRID_RESOLUTION) as isize)
            .clamp(0, GRID_DIM as isize - 1) as usize;
        let cell = cell_y * GRID_DIM + cell_x;
        next[index] = cell_head[cell];
        cell_head[cell] = index as i32;
    }

    let mut box_count = 0usize;
    for cell in 0..GRID_CELLS {
        if cell_head[cell] < 0 || is_visited(visited, cell) {
            continue;
        }

        queue.clear();
        mark_visited(visited, cell);
        queue.push(cell as u32);

        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut point_count = 0u32;

        while let Some(current) = queue.pop() {
            let current = current as usize;
            let mut index = cell_head[current];
            while index >= 0 {
                let point = &points[index as usize];
                min[0] = min[0].min(point.x);
                min[1] = min[1].min(point.y);
                min[2] = min[2].min(point.z);
                max[0] = max[0].max(point.x);
                max[1] = max[1].max(point.y);
                max[2] = max[2].max(point.z);
                point_count += 1;
                index = next[index as usize];
            }

            let cell_x = (current % GRID_DIM) as i32;
            let cell_y = (current / GRID_DIM) as i32;
            for offset_y in -1i32..=1 {
                for offset_x in -1i32..=1 {
                    if offset_x == 0 && offset_y == 0 {
                        continue;
                    }
                    let neighbour_x = cell_x + offset_x;
                    let neighbour_y = cell_y + offset_y;
                    if neighbour_x < 0
                        || neighbour_y < 0
                        || neighbour_x >= GRID_DIM as i32
                        || neighbour_y >= GRID_DIM as i32
                    {
                        continue;
                    }
                    let neighbour = neighbour_y as usize * GRID_DIM + neighbour_x as usize;
                    if cell_head[neighbour] >= 0 && !is_visited(visited, neighbour) {
                        mark_visited(visited, neighbour);
                        queue.push(neighbour as u32);
                    }
                }
            }
        }

        if point_count < MIN_CLUSTER_POINTS || box_count == boxes.len() {
            continue;
        }

        let size = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
        if size[0] > MAX_CLUSTER_EXTENT
            || size[1] > MAX_CLUSTER_EXTENT
            || size[2] > MAX_CLUSTER_HEIGHT
        {
            continue;
        }
        if size[0] < MIN_CLUSTER_EXTENT
            || size[1] < MIN_CLUSTER_EXTENT
            || size[2] < MIN_CLUSTER_HEIGHT
        {
            continue;
        }

        boxes[box_count] = BBox3D {
            center: [
                (min[0] + max[0]) * 0.5,
                (min[1] + max[1]) * 0.5,
                (min[2] + max[2]) * 0.5,
            ],
            size,
            yaw: 0.0,
            point_count,
            class_id: 0,
        };
        box_count += 1;
    }

    box_count
}

fn is_visited(bits: &[u64], index: usize) -> bool {
    bits[index >> 6] & (1u64 << (index & 63)) != 0
}

fn mark_visited(bits: &mut [u64], index: usize) {
    bits[index >> 6] |= 1u64 << (index & 63);
}

fn ground_zone(x: f32, y: f32) -> usize {
    let radius_sq = x * x + y * y;
    let band = if radius_sq < 100.0 {
        0
    } else if radius_sq < 400.0 {
        1
    } else {
        2
    };
    let angle = y.atan2(x); // -pi..=pi
    let sector = (((angle + std::f32::consts::PI) / (2.0 * std::f32::consts::PI))
        * GROUND_SECTORS as f32)
        .floor()
        .clamp(0.0, (GROUND_SECTORS - 1) as f32) as usize;
    band * GROUND_SECTORS + sector
}

fn publish_ground(
    publisher: &Publisher<PointCloud64k>,
    timestamp_ns: u64,
    sequence: u64,
    points: &[PointXYZI],
    roi: &[bool],
    ground: &[bool],
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan ground cloud: {error}"))?;
    // SAFETY: header/count and every used point are initialized before `assume_init`;
    // the unused tail is zeroed.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq: sequence,
            timestamp_ns,
        });
        let destination = ptr::addr_of_mut!((*payload).points).cast::<PointXYZI>();
        ptr::write_bytes(destination, 0, PointCloud64k::MAX_POINTS);
        let mut count = 0usize;
        for (index, point) in points.iter().enumerate() {
            if !roi[index] || !ground[index] {
                continue;
            }
            if count == PointCloud64k::MAX_POINTS {
                break;
            }
            destination.add(count).write(*point);
            count += 1;
        }
        ptr::addr_of_mut!((*payload).count).write(count as u32);
    }
    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send ground cloud: {error}"))?;
    Ok(())
}

fn publish_obstacles(
    publisher: &Publisher<PointCloud64k>,
    timestamp_ns: u64,
    sequence: u64,
    points: &[PointXYZI],
    roi: &[bool],
    ground: &[bool],
) -> Result<()> {
    let obstacle_count = (0..points.len())
        .filter(|&index| roi[index] && !ground[index])
        .count();
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan obstacle cloud: {error}"))?;

    // SAFETY: header/count and every valid point are written before `assume_init`; the
    // unused tail of the fixed array is zeroed so the whole payload is initialised.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq: sequence,
            timestamp_ns,
        });
        ptr::addr_of_mut!((*payload).count).write(obstacle_count as u32);
        let destination = ptr::addr_of_mut!((*payload).points).cast::<PointXYZI>();
        ptr::write_bytes(destination, 0, MAX_POINTS);

        let mut output = 0usize;
        for index in 0..points.len() {
            if roi[index] && !ground[index] {
                destination.add(output).write(points[index]);
                output += 1;
            }
        }
        debug_assert_eq!(output, obstacle_count);
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send obstacle cloud: {error}"))?;
    Ok(())
}

fn publish_bboxes(
    publisher: &Publisher<BBox3DArray128>,
    timestamp_ns: u64,
    sequence: u64,
    boxes: &[BBox3D; BBox3DArray128::MAX_BOXES],
    box_count: usize,
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan bbox array: {error}"))?;

    // SAFETY: header/count and all 128 box slots are initialized before `assume_init`
    // (unused slots are zeroed).
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq: sequence,
            timestamp_ns,
        });
        ptr::addr_of_mut!((*payload).count).write(box_count as u32);
        let destination = ptr::addr_of_mut!((*payload).boxes).cast::<BBox3D>();
        ptr::write_bytes(destination, 0, BBox3DArray128::MAX_BOXES);
        for (index, bbox) in boxes.iter().enumerate().take(box_count) {
            destination.add(index).write(*bbox);
        }
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send bbox array: {error}"))?;
    Ok(())
}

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
    window_obstacles: u64,
    window_boxes: u64,
    global_us: [u64; GLOBAL_CAP],
    global_len: usize,
    global_frames: u64,
    global_sum_us: u64,
    global_obstacles: u64,
    global_boxes: u64,
}

impl Stats {
    fn new(now_ns: u64) -> Self {
        Self {
            window_start_ns: now_ns,
            window_frames: 0,
            window_us: 0,
            window_obstacles: 0,
            window_boxes: 0,
            global_us: [0; GLOBAL_CAP],
            global_len: 0,
            global_frames: 0,
            global_sum_us: 0,
            global_obstacles: 0,
            global_boxes: 0,
        }
    }

    fn record(&mut self, elapsed_us: u64, obstacles: u64, boxes: u64) {
        self.window_frames += 1;
        self.window_us += elapsed_us;
        self.window_obstacles += obstacles;
        self.window_boxes += boxes;

        if self.global_len < GLOBAL_CAP {
            self.global_us[self.global_len] = elapsed_us;
            self.global_len += 1;
        }
        self.global_frames += 1;
        self.global_sum_us += elapsed_us;
        self.global_obstacles += obstacles;
        self.global_boxes += boxes;
    }

    fn report_window(&mut self, now_ns: u64) {
        if self.window_frames == 0 || now_ns.saturating_sub(self.window_start_ns) < 1_000_000_000 {
            return;
        }
        let frames = self.window_frames as f64;
        println!(
            "[lidar_perception] frames={} avg_ms={:.2} obstacles_avg={:.0} boxes_avg={:.1}",
            self.window_frames,
            self.window_us as f64 / frames / 1000.0,
            self.window_obstacles as f64 / frames,
            self.window_boxes as f64 / frames
        );
        self.window_start_ns = now_ns;
        self.window_frames = 0;
        self.window_us = 0;
        self.window_obstacles = 0;
        self.window_boxes = 0;
    }

    fn print_global(&mut self) {
        if self.global_frames == 0 {
            println!("[global] no frames processed");
            return;
        }
        let samples = &mut self.global_us[..self.global_len];
        samples.sort_unstable();
        let p50 = percentile(samples, 50);
        let p99 = percentile(samples, 99);
        let max = *samples.last().unwrap_or(&0);
        let frames = self.global_frames as f64;
        println!(
            "[global] frames={} mean_ms={:.3} p50_ms={:.3} p99_ms={:.3} max_ms={:.3} \
             boxes_avg={:.2} obstacles_avg={:.0}",
            self.global_frames,
            self.global_sum_us as f64 / frames / 1000.0,
            p50 as f64 / 1000.0,
            p99 as f64 / 1000.0,
            max as f64 / 1000.0,
            self.global_boxes as f64 / frames,
            self.global_obstacles as f64 / frames
        );
    }
}

fn percentile(sorted: &[u64], percentile: usize) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let index = (sorted.len() * percentile / 100).min(sorted.len() - 1);
    sorted[index]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ransac_recovers_a_ground_plane() {
        let mut points = Vec::new();
        for x in -10..=10 {
            for y in -10..=10 {
                points.push(PointXYZI {
                    x: x as f32,
                    y: y as f32,
                    z: -1.0,
                    intensity: 0.0,
                });
            }
        }
        // A small obstacle above the plane.
        for z in 0..5 {
            points.push(PointXYZI {
                x: 0.0,
                y: 0.0,
                z: z as f32,
                intensity: 0.0,
            });
        }
        let candidates: Vec<u32> = (0..points.len() as u32)
            .filter(|&index| points[index as usize].z <= RANSAC_CANDIDATE_Z_MAX)
            .collect();
        let mut rng = 0x1234_5678;
        let plane = fit_ground(&candidates, &points, &mut rng).expect("ground plane");
        assert!((plane[2].abs() - 1.0).abs() < 1.0e-3);
        assert!((plane[3].abs() - 1.0).abs() < 1.0e-2);
    }

    #[test]
    fn roi_and_ego_filters_drop_noise() {
        let points = [
            PointXYZI {
                x: 5.0,
                y: 0.0,
                z: 0.0,
                intensity: 0.0,
            },
            PointXYZI {
                x: 40.0,
                y: 0.0,
                z: 0.0,
                intensity: 0.0,
            },
            PointXYZI {
                x: 0.2,
                y: 0.2,
                z: 0.0,
                intensity: 0.0,
            },
        ];
        let mut applied = [false; 3];
        for (index, point) in points.iter().enumerate() {
            applied[index] = point.x.abs() <= ROI_HALF_EXTENT
                && point.y.abs() <= ROI_HALF_EXTENT
                && (ROI_Z_MIN..=ROI_Z_MAX).contains(&point.z)
                && point.x * point.x + point.y * point.y >= EGO_BLIND_RADIUS_SQ;
        }
        assert!(applied[0]);
        assert!(!applied[1]);
        assert!(!applied[2]);
    }

    #[test]
    fn connected_cells_form_one_cluster() {
        let mut state = PerceptionState::new();
        let mut points = Vec::new();
        for x in 0..8 {
            for y in 0..8 {
                points.push(PointXYZI {
                    x: x as f32 * GRID_RESOLUTION,
                    y: y as f32 * GRID_RESOLUTION,
                    z: 0.5 + (x as f32) * 0.3,
                    intensity: 0.0,
                });
            }
        }
        let count = points.len();
        state.roi[..count].fill(true);
        state.ground[..count].fill(false);

        let mut boxes = [ZERO_BOX; BBox3DArray128::MAX_BOXES];
        let boxes_found = cluster_obstacles(&mut state, &points, count, &mut boxes);
        assert_eq!(boxes_found, 1);
        assert_eq!(boxes[0].point_count, count as u32);
        assert!((boxes[0].size[0] - 1.75).abs() < 1.0e-5);
    }

    #[test]
    fn ground_plane_is_forced_upward_and_band_is_sign_stable() {
        let raw = [0.0, 0.0, -1.0, -1.0]; // nz < 0: z = -1 plane
        let up = normalize_plane_up(raw);
        assert_eq!(up, [0.0, 0.0, 1.0, 1.0]);
        let obstacle = PointXYZI {
            x: 0.0,
            y: 0.0,
            z: -0.5,
            intensity: 0.0,
        };
        let below = PointXYZI {
            x: 0.0,
            y: 0.0,
            z: -1.3,
            intensity: 0.0,
        };
        // Raw downward normal misclassifies the obstacle; the normalized plane does not.
        assert!(point_is_ground(raw, &obstacle));
        assert!(!point_is_ground(up, &obstacle));
        assert!(point_is_ground(up, &below));

        // A real RANSAC fit on z = -1 must also come back with nz >= 0.
        let points: Vec<PointXYZI> = (0..40)
            .map(|index| PointXYZI {
                x: (index % 8) as f32 * 0.5,
                y: (index / 8) as f32 * 0.5,
                z: -1.0,
                intensity: 0.0,
            })
            .collect();
        let candidates: Vec<u32> = (0..points.len() as u32).collect();
        let mut rng = 0x1234_5678;
        let plane = fit_ground(&candidates, &points, &mut rng).expect("ground plane");
        assert!(plane[2] > 0.0, "ground normal must point up: {plane:?}");
    }

    #[test]
    fn percentile_uses_nearest_rank() {
        let values = [10, 20, 30, 40, 50];
        assert_eq!(percentile(&values, 99), 50);
        assert_eq!(percentile(&values, 50), 30);
        assert_eq!(percentile(&values, 0), 10);
    }
}
