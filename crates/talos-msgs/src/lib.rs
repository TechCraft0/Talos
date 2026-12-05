//! Zero-copy message definitions for Talos.
//!
//! Every cross-process type is `#[repr(C)]` so its ABI can later be exposed through
//! `cbindgen` / `PyO3`, and derives [`ZeroCopySend`] so it can be loaned directly from
//! iceoryx2 shared memory. The derive itself is the compile-time guard against heap
//! types: `String`, `Vec`, `Box` and `HashMap` do not implement `ZeroCopySend`, so a
//! struct containing them cannot be derived here.

use core::fmt;

use iceoryx2::prelude::ZeroCopySend;

/// Common header carried by every Talos message.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq, Eq)]
#[type_name("talos_msgs/MsgHeader")]
pub struct MsgHeader {
    /// Monotonically increasing sequence number, per publisher.
    pub seq: u64,
    /// Monotonic clock timestamp (nanoseconds) taken at the moment of send.
    pub timestamp_ns: u64,
}

/// Inertial measurement: 3-axis accelerometer and 3-axis gyroscope.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/ImuMsg")]
pub struct ImuMsg {
    pub header: MsgHeader,
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    /// Orientation quaternion `[x, y, z, w]`; all-zero means "not provided".
    pub orientation: [f32; 4],
}

/// Planar velocity command for the chassis.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/TwistCmd")]
pub struct TwistCmd {
    pub header: MsgHeader,
    pub linear_x: f32,
    pub linear_y: f32,
    pub angular_z: f32,
}

/// Raw RGB camera frame, 640x480x3 (~900KB) for high-bandwidth zero-copy verification.
#[repr(C)]
#[derive(ZeroCopySend, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/Image640x480")]
pub struct Image640x480 {
    pub header: MsgHeader,
    pub width: u32,
    pub height: u32,
    pub data: [u8; Self::DATA_LEN],
}

impl Image640x480 {
    pub const WIDTH: u32 = 640;
    pub const HEIGHT: u32 = 480;
    pub const CHANNELS: u32 = 3;
    pub const DATA_LEN: usize =
        Self::WIDTH as usize * Self::HEIGHT as usize * Self::CHANNELS as usize;
}

// iceoryx2's loan API requires `Payload: Debug`; a derived impl would dump ~900KB of pixels
// into the log, so only a summary is printed.
impl fmt::Debug for Image640x480 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Image640x480")
            .field("header", &self.header)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("data_len", &self.data.len())
            .finish()
    }
}

/// One 3D point with intensity, 16 bytes.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/PointXYZI")]
pub struct PointXYZI {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

/// Fixed-capacity LiDAR frame for the Livox bag (24,000 points max, ~384KB).
///
/// `count` is the number of valid entries at the front of `points`; the remaining
/// entries are still initialized to zero when publishing so the whole payload is valid.
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/PointCloud24k")]
pub struct PointCloud24k {
    pub header: MsgHeader,
    pub count: u32,
    pub points: [PointXYZI; Self::MAX_POINTS],
}

impl PointCloud24k {
    pub const MAX_POINTS: usize = 24_000;
    pub const POINT_BYTES: usize = 16;
}

impl fmt::Debug for PointCloud24k {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PointCloud24k")
            .field("header", &self.header)
            .field("count", &self.count)
            .field("capacity", &Self::MAX_POINTS)
            .finish()
    }
}

/// Fixed-capacity LiDAR frame for the M2DGR Velodyne bags (up to 51,730 points per frame,
/// 65,536 capacity, ~1 MiB).
///
/// This is the lossless counterpart of [`PointCloud24k`] for datasets whose scans exceed
/// 24k points. `count` is the number of valid entries at the front of `points`.
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/PointCloud64k")]
pub struct PointCloud64k {
    pub header: MsgHeader,
    pub count: u32,
    pub points: [PointXYZI; Self::MAX_POINTS],
}

impl PointCloud64k {
    pub const MAX_POINTS: usize = 65_536;
    pub const POINT_BYTES: usize = 16;
}

impl fmt::Debug for PointCloud64k {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PointCloud64k")
            .field("header", &self.header)
            .field("count", &self.count)
            .field("capacity", &Self::MAX_POINTS)
            .finish()
    }
}

/// Axis-aligned 3D bounding box produced by the LiDAR perception pipeline.
///
/// `center` and `size` are in metres in the LiDAR frame; `size` is the full extent
/// (dx, dy, dz). `yaw` is the rotation around the z axis in radians (the current
/// clustering pipeline emits axis-aligned boxes and sets it to `0.0`).
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/BBox3D")]
pub struct BBox3D {
    pub center: [f32; 3],
    pub size: [f32; 3],
    pub yaw: f32,
    pub point_count: u32,
    pub class_id: u32,
}

/// Fixed-capacity batch of 3D boxes (up to 128 per frame).
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/BBox3DArray128")]
pub struct BBox3DArray128 {
    pub header: MsgHeader,
    pub count: u32,
    pub boxes: [BBox3D; Self::MAX_BOXES],
}

impl BBox3DArray128 {
    pub const MAX_BOXES: usize = 128;
}

impl fmt::Debug for BBox3DArray128 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BBox3DArray128")
            .field("header", &self.header)
            .field("count", &self.count)
            .field("capacity", &Self::MAX_BOXES)
            .finish()
    }
}

/// One tracked object with a stable id, filtered bounding box and velocity estimate.
///
/// `velocity` is in m/s in the LiDAR/world frame (`vx, vy, vz`); `age` is the number of
/// frames the track has existed and `hits` the number of consecutive matched frames.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/TrackedObject3D")]
pub struct TrackedObject3D {
    pub track_id: u32,
    pub bbox: BBox3D,
    pub velocity: [f32; 3],
    pub age: u32,
    pub hits: u32,
}

/// Fixed-capacity batch of tracked objects (up to 128 per frame).
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/TrackedObjectArray128")]
pub struct TrackedObjectArray128 {
    pub header: MsgHeader,
    pub count: u32,
    pub objects: [TrackedObject3D; Self::MAX_OBJECTS],
}

impl TrackedObjectArray128 {
    pub const MAX_OBJECTS: usize = 128;
}

impl fmt::Debug for TrackedObjectArray128 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("TrackedObjectArray128")
            .field("header", &self.header)
            .field("count", &self.count)
            .field("capacity", &Self::MAX_OBJECTS)
            .finish()
    }
}

/// Axis-aligned 2D bounding box in original-image pixel coordinates.
#[repr(C)]
#[derive(ZeroCopySend, Debug, Clone, Copy, PartialEq)]
#[type_name("talos_msgs/BBox2D")]
pub struct BBox2D {
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
    pub score: f32,
    pub class_id: u32,
}

/// Fixed-capacity batch of 2D detections (up to 128 per frame).
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/BBox2DArray128")]
pub struct BBox2DArray128 {
    pub header: MsgHeader,
    pub img_width: u32,
    pub img_height: u32,
    pub count: u32,
    pub boxes: [BBox2D; Self::MAX_BOXES],
}

impl BBox2DArray128 {
    pub const MAX_BOXES: usize = 128;
}

impl fmt::Debug for BBox2DArray128 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BBox2DArray128")
            .field("header", &self.header)
            .field("size", &(self.img_width, self.img_height))
            .field("count", &self.count)
            .field("capacity", &Self::MAX_BOXES)
            .finish()
    }
}

/// Raw 2448x2048x3 camera frame (~15MB) from the Livox bag.
///
/// The image lives in shared memory. Never instantiate this type on the stack or pass it
/// by value: use `Publisher::loan_uninit()` and write the fields/pixels in place.
#[repr(C)]
#[derive(ZeroCopySend)]
#[type_name("talos_msgs/Image2448x2048")]
pub struct Image2448x2048 {
    pub header: MsgHeader,
    pub width: u32,
    pub height: u32,
    /// [`Self::ENCODING_BGR8`] or [`Self::ENCODING_RGB8`].
    pub encoding: u8,
    pub data: [u8; Self::DATA_LEN],
}

impl Image2448x2048 {
    pub const WIDTH: u32 = 2448;
    pub const HEIGHT: u32 = 2048;
    pub const CHANNELS: u32 = 3;
    pub const DATA_LEN: usize =
        Self::WIDTH as usize * Self::HEIGHT as usize * Self::CHANNELS as usize;
    pub const ENCODING_BGR8: u8 = 0;
    pub const ENCODING_RGB8: u8 = 1;
}

impl fmt::Debug for Image2448x2048 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let encoding = match self.encoding {
            Self::ENCODING_BGR8 => "bgr8",
            Self::ENCODING_RGB8 => "rgb8",
            _ => "unknown",
        };
        f.debug_struct("Image2448x2048")
            .field("header", &self.header)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("encoding", &encoding)
            .field("data_len", &self.data.len())
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, offset_of, size_of};
    use iceoryx2::prelude::IceoryxSend;

    // Mirrors the real `loan_uninit` bounds in iceoryx2 0.10.1 (port/publisher.rs):
    // Payload: IceoryxSend + ZeroCopySend + Debug + Sized.
    fn assert_loanable<T: IceoryxSend + ZeroCopySend + fmt::Debug + Sized>() {}

    #[test]
    fn all_msgs_satisfy_zero_copy_loan_bounds() {
        assert_loanable::<MsgHeader>();
        assert_loanable::<ImuMsg>();
        assert_loanable::<TwistCmd>();
        assert_loanable::<Image640x480>();
        assert_loanable::<PointXYZI>();
        assert_loanable::<PointCloud24k>();
        assert_loanable::<PointCloud64k>();
        assert_loanable::<BBox3D>();
        assert_loanable::<BBox3DArray128>();
        assert_loanable::<TrackedObject3D>();
        assert_loanable::<TrackedObjectArray128>();
        assert_loanable::<BBox2D>();
        assert_loanable::<BBox2DArray128>();
        assert_loanable::<Image2448x2048>();
    }

    #[test]
    fn msg_header_has_c_layout_without_padding() {
        assert_eq!(align_of::<MsgHeader>(), 8);
        assert_eq!(size_of::<MsgHeader>(), 16);
        assert_eq!(offset_of!(MsgHeader, seq), 0);
        assert_eq!(offset_of!(MsgHeader, timestamp_ns), 8);
    }

    #[test]
    fn imu_msg_has_c_layout_without_padding() {
        assert_eq!(align_of::<ImuMsg>(), 8);
        assert_eq!(size_of::<ImuMsg>(), 16 + 12 + 12 + 16);
        assert_eq!(offset_of!(ImuMsg, header), 0);
        assert_eq!(offset_of!(ImuMsg, accel), 16);
        assert_eq!(offset_of!(ImuMsg, gyro), 28);
        assert_eq!(offset_of!(ImuMsg, orientation), 40);
    }

    #[test]
    fn twist_cmd_has_c_layout_with_trailing_padding() {
        // 16 (header) + 3 * 4 (f32) = 28, rounded up to the u64 alignment of the header.
        assert_eq!(align_of::<TwistCmd>(), 8);
        assert_eq!(size_of::<TwistCmd>(), 32);
        assert_eq!(offset_of!(TwistCmd, header), 0);
        assert_eq!(offset_of!(TwistCmd, linear_x), 16);
        assert_eq!(offset_of!(TwistCmd, linear_y), 20);
        assert_eq!(offset_of!(TwistCmd, angular_z), 24);
    }

    #[test]
    fn image_has_c_layout_and_expected_bandwidth() {
        assert_eq!(Image640x480::DATA_LEN, 640 * 480 * 3);
        assert_eq!(align_of::<Image640x480>(), 8);
        // 16 (header) + 4 (width) + 4 (height) + 921_600 (pixels); already 8-byte aligned.
        assert_eq!(size_of::<Image640x480>(), 921_624);
        assert_eq!(offset_of!(Image640x480, header), 0);
        assert_eq!(offset_of!(Image640x480, width), 16);
        assert_eq!(offset_of!(Image640x480, height), 20);
        assert_eq!(offset_of!(Image640x480, data), 24);
    }

    #[test]
    fn point_xyzi_has_c_layout() {
        assert_eq!(align_of::<PointXYZI>(), 4);
        assert_eq!(size_of::<PointXYZI>(), 16);
        assert_eq!(offset_of!(PointXYZI, x), 0);
        assert_eq!(offset_of!(PointXYZI, y), 4);
        assert_eq!(offset_of!(PointXYZI, z), 8);
        assert_eq!(offset_of!(PointXYZI, intensity), 12);
    }

    #[test]
    fn point_cloud_24k_has_c_layout() {
        assert_eq!(align_of::<PointCloud24k>(), 8);
        assert_eq!(size_of::<PointCloud24k>(), 384_024);
        assert_eq!(offset_of!(PointCloud24k, header), 0);
        assert_eq!(offset_of!(PointCloud24k, count), 16);
        assert_eq!(offset_of!(PointCloud24k, points), 20);
        assert_eq!(PointCloud24k::MAX_POINTS, 24_000);
    }

    #[test]
    fn point_cloud_64k_has_c_layout() {
        assert_eq!(align_of::<PointCloud64k>(), 8);
        assert_eq!(size_of::<PointCloud64k>(), 1_048_600);
        assert_eq!(offset_of!(PointCloud64k, header), 0);
        assert_eq!(offset_of!(PointCloud64k, count), 16);
        assert_eq!(offset_of!(PointCloud64k, points), 20);
        assert_eq!(PointCloud64k::MAX_POINTS, 65_536);
    }

    #[test]
    fn bbox3d_has_c_layout_without_padding() {
        assert_eq!(align_of::<BBox3D>(), 4);
        assert_eq!(size_of::<BBox3D>(), 36);
        assert_eq!(offset_of!(BBox3D, center), 0);
        assert_eq!(offset_of!(BBox3D, size), 12);
        assert_eq!(offset_of!(BBox3D, yaw), 24);
        assert_eq!(offset_of!(BBox3D, point_count), 28);
        assert_eq!(offset_of!(BBox3D, class_id), 32);
    }

    #[test]
    fn bbox2d_has_c_layout_without_padding() {
        assert_eq!(align_of::<BBox2D>(), 4);
        assert_eq!(size_of::<BBox2D>(), 24);
        assert_eq!(offset_of!(BBox2D, x1), 0);
        assert_eq!(offset_of!(BBox2D, y1), 4);
        assert_eq!(offset_of!(BBox2D, x2), 8);
        assert_eq!(offset_of!(BBox2D, y2), 12);
        assert_eq!(offset_of!(BBox2D, score), 16);
        assert_eq!(offset_of!(BBox2D, class_id), 20);
    }

    #[test]
    fn bbox2d_array_128_has_c_layout() {
        assert_eq!(align_of::<BBox2DArray128>(), 8);
        // 16 (header) + 4 + 4 + 4 + 128 * 24 = 3100, padded to u64 alignment.
        assert_eq!(size_of::<BBox2DArray128>(), 3104);
        assert_eq!(offset_of!(BBox2DArray128, header), 0);
        assert_eq!(offset_of!(BBox2DArray128, img_width), 16);
        assert_eq!(offset_of!(BBox2DArray128, img_height), 20);
        assert_eq!(offset_of!(BBox2DArray128, count), 24);
        assert_eq!(offset_of!(BBox2DArray128, boxes), 28);
        assert_eq!(BBox2DArray128::MAX_BOXES, 128);
    }

    #[test]
    fn tracked_object_3d_has_c_layout() {
        assert_eq!(align_of::<TrackedObject3D>(), 4);
        assert_eq!(size_of::<TrackedObject3D>(), 60);
        assert_eq!(offset_of!(TrackedObject3D, track_id), 0);
        assert_eq!(offset_of!(TrackedObject3D, bbox), 4);
        assert_eq!(offset_of!(TrackedObject3D, velocity), 40);
        assert_eq!(offset_of!(TrackedObject3D, age), 52);
        assert_eq!(offset_of!(TrackedObject3D, hits), 56);
    }

    #[test]
    fn tracked_object_array_128_has_c_layout() {
        assert_eq!(align_of::<TrackedObjectArray128>(), 8);
        // 16 (header) + 4 (count) + 128 * 60 (objects) = 7700, padded to u64 alignment.
        assert_eq!(size_of::<TrackedObjectArray128>(), 7704);
        assert_eq!(offset_of!(TrackedObjectArray128, header), 0);
        assert_eq!(offset_of!(TrackedObjectArray128, count), 16);
        assert_eq!(offset_of!(TrackedObjectArray128, objects), 20);
        assert_eq!(TrackedObjectArray128::MAX_OBJECTS, 128);
    }

    #[test]
    fn bbox_array_128_has_c_layout() {
        assert_eq!(align_of::<BBox3DArray128>(), 8);
        // 16 (header) + 4 (count) + 128 * 36 (boxes) = 4628, padded to the u64 alignment.
        assert_eq!(size_of::<BBox3DArray128>(), 4632);
        assert_eq!(offset_of!(BBox3DArray128, header), 0);
        assert_eq!(offset_of!(BBox3DArray128, count), 16);
        assert_eq!(offset_of!(BBox3DArray128, boxes), 20);
        assert_eq!(BBox3DArray128::MAX_BOXES, 128);
    }

    #[test]
    fn bbox_array_debug_prints_a_summary() {
        let array = BBox3DArray128 {
            header: MsgHeader {
                seq: 7,
                timestamp_ns: 11,
            },
            count: 2,
            boxes: [BBox3D {
                center: [0.0; 3],
                size: [0.0; 3],
                yaw: 0.0,
                point_count: 0,
                class_id: 0,
            }; BBox3DArray128::MAX_BOXES],
        };
        let text = format!("{array:?}");
        assert!(text.contains("count: 2"));
        assert!(text.contains("capacity: 128"));
        assert!(text.len() < 200);
    }

    #[test]
    fn image_2448_has_c_layout_and_expected_bandwidth() {
        assert_eq!(Image2448x2048::DATA_LEN, 2448 * 2048 * 3);
        assert_eq!(align_of::<Image2448x2048>(), 8);
        // 16 (header) + 4 + 4 + 1 (encoding) + 15_040_512 pixels, rounded to 8 bytes.
        assert_eq!(size_of::<Image2448x2048>(), 15_040_544);
        assert_eq!(offset_of!(Image2448x2048, header), 0);
        assert_eq!(offset_of!(Image2448x2048, width), 16);
        assert_eq!(offset_of!(Image2448x2048, height), 20);
        assert_eq!(offset_of!(Image2448x2048, encoding), 24);
        assert_eq!(offset_of!(Image2448x2048, data), 25);
    }

    #[test]
    fn type_names_are_stable_cross_language_identifiers() {
        // SAFETY: the derive-generated `type_name` only returns a `'static` string literal.
        unsafe {
            assert_eq!(MsgHeader::type_name(), "talos_msgs/MsgHeader");
            assert_eq!(ImuMsg::type_name(), "talos_msgs/ImuMsg");
            assert_eq!(TwistCmd::type_name(), "talos_msgs/TwistCmd");
            assert_eq!(Image640x480::type_name(), "talos_msgs/Image640x480");
            assert_eq!(PointXYZI::type_name(), "talos_msgs/PointXYZI");
            assert_eq!(PointCloud24k::type_name(), "talos_msgs/PointCloud24k");
            assert_eq!(PointCloud64k::type_name(), "talos_msgs/PointCloud64k");
            assert_eq!(BBox3D::type_name(), "talos_msgs/BBox3D");
            assert_eq!(BBox3DArray128::type_name(), "talos_msgs/BBox3DArray128");
            assert_eq!(TrackedObject3D::type_name(), "talos_msgs/TrackedObject3D");
            assert_eq!(
                TrackedObjectArray128::type_name(),
                "talos_msgs/TrackedObjectArray128"
            );
            assert_eq!(BBox2D::type_name(), "talos_msgs/BBox2D");
            assert_eq!(BBox2DArray128::type_name(), "talos_msgs/BBox2DArray128");
            assert_eq!(Image2448x2048::type_name(), "talos_msgs/Image2448x2048");
        }
    }
}
