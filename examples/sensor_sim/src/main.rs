//! Simulated sensor node: 100 Hz IMU plus 30 Hz 640x480 RGB camera.
//!
//! Timestamps come from the system-wide `CLOCK_MONOTONIC` clock. Every process on the
//! machine sees the same monotonic clock, so a subscriber can subtract the header timestamp
//! from its own reading without any clock-offset correction.

use core::ptr;
use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use talos_core::{Node, Publisher, Qos};
use talos_msgs::{Image640x480, ImuMsg, MsgHeader};

const IMU_TOPIC: &str = "/sensor/imu";
const CAMERA_TOPIC: &str = "/sensor/cam_front";
const IMU_PERIOD: Duration = Duration::from_millis(10);
const CAMERA_PERIOD: Duration = Duration::from_nanos(33_333_333);

/// Nanoseconds on the system-wide monotonic clock (`CLOCK_MONOTONIC`).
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

fn main() -> talos_core::Result<()> {
    let mut node = Node::new("sensor_sim")?;
    let imu_publisher = node.create_publisher::<ImuMsg>(IMU_TOPIC, Qos::Sensor)?;
    let camera_publisher = node.create_publisher::<Image640x480>(CAMERA_TOPIC, Qos::Sensor)?;

    let imu_frames = Rc::new(Cell::new(0u64));
    let camera_frames = Rc::new(Cell::new(0u64));

    let mut imu_seq = 0u64;
    let imu_counter = Rc::clone(&imu_frames);
    node.create_timer(IMU_PERIOD, move || {
        imu_seq += 1;
        imu_counter.set(imu_counter.get() + 1);
        publish_imu(&imu_publisher, imu_seq);
    })?;

    let mut camera_seq = 0u64;
    let camera_counter = Rc::clone(&camera_frames);
    node.create_timer(CAMERA_PERIOD, move || {
        camera_seq += 1;
        camera_counter.set(camera_counter.get() + 1);
        publish_image(&camera_publisher, camera_seq);
    })?;

    let imu_stats = Rc::clone(&imu_frames);
    let camera_stats = Rc::clone(&camera_frames);
    node.create_timer(Duration::from_secs(1), move || {
        println!(
            "[sensor_sim] imu={}Hz cam={}Hz",
            imu_stats.replace(0),
            camera_stats.replace(0)
        );
    })?;

    println!("sensor_sim: {IMU_TOPIC} @ 100 Hz, {CAMERA_TOPIC} @ 30 Hz (Ctrl+C to stop)");
    node.spin()
}

fn publish_imu(publisher: &Publisher<ImuMsg>, seq: u64) {
    let sample = match publisher.loan_uninit() {
        Ok(sample) => sample,
        Err(e) => {
            eprintln!("sensor_sim: failed to loan IMU sample: {e}");
            return;
        }
    };
    let msg = ImuMsg {
        header: MsgHeader {
            seq,
            // Taken immediately before the sample is handed to iceoryx2.
            timestamp_ns: monotonic_now_ns(),
        },
        accel: [0.01 * seq as f32, 0.02, 9.81],
        gyro: [0.0, 0.0, 0.01 * seq as f32],
        orientation: [0.0, 0.0, 0.0, 1.0],
    };
    if let Err(e) = sample.write_payload(msg).send() {
        eprintln!("sensor_sim: failed to send IMU sample: {e}");
    }
}

fn publish_image(publisher: &Publisher<Image640x480>, seq: u64) {
    let mut sample = match publisher.loan_uninit() {
        Ok(sample) => sample,
        Err(e) => {
            eprintln!("sensor_sim: failed to loan camera frame: {e}");
            return;
        }
    };

    // Initialize the payload directly in shared memory: no ~900 KB stack temporary and no
    // extra copy through `write_payload`.
    let payload = sample.payload_mut();
    // SAFETY: every field of `Image640x480` is initialized exactly once before
    // `assume_init`; `payload` points to a valid `MaybeUninit<Image640x480>`.
    unsafe {
        let image = payload.as_mut_ptr();
        ptr::addr_of_mut!((*image).width).write(Image640x480::WIDTH);
        ptr::addr_of_mut!((*image).height).write(Image640x480::HEIGHT);
        // Cheap, frame-unique pattern that also initializes every one of the 921_600
        // pixel bytes.
        ptr::write_bytes(
            ptr::addr_of_mut!((*image).data).cast::<u8>(),
            (seq & 0xff) as u8,
            Image640x480::DATA_LEN,
        );
        ptr::addr_of_mut!((*image).header).write(MsgHeader {
            seq,
            timestamp_ns: monotonic_now_ns(),
        });
    }
    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { sample.assume_init() };
    if let Err(e) = sample.send() {
        eprintln!("sensor_sim: failed to send camera frame: {e}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monotonic_clock_is_non_decreasing() {
        let first = monotonic_now_ns();
        let second = monotonic_now_ns();
        assert!(first > 0);
        assert!(second >= first);
    }
}
