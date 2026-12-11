//! Talos L0 standard message contracts.
//!
//! This crate only depends on [`talos_abi`] and contains no runtime, transport, sensor or
//! dataset-specific logic. Types are split into the two tracks from the architecture:
//!
//! * **Track A (fixed)**: [`Imu`], [`Odometry`] and [`Detection2DArray`] are
//!   `#[repr(C, align(64))]` values beginning with a [`MsgHeader`].
//! * **Track B (dynamic)**: [`Image`], [`PointCloud`] and [`Tensor`] are the concrete
//!   64-byte metadata blocks placed at byte offset 64 of the shared-memory message; the raw
//!   payload starts at [`talos_abi::DYNAMIC_PAYLOAD_OFFSET`].
//!
//! No message hardcodes a resolution, point count or camera name. Dynamic payload sizes are
//! chosen at loan time by the core runtime.

#![cfg_attr(not(test), no_std)]
#![deny(missing_docs)]
#![forbid(unsafe_code)]
#![deny(clippy::print_stdout, clippy::print_stderr, clippy::dbg_macro)]

use core::mem::{align_of, offset_of, size_of};
use talos_abi::{
    type_hash, DynamicMsg, FixedMsg, HwBufferDescriptor, MetaKind, MsgHeader, TypeHash,
};

/// Maximum number of detections in one [`Detection2DArray`].
pub const MAX_DETECTIONS: usize = 256;

/// Inertial measurement sample (track A, 128 bytes).
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Imu {
    /// Talos message header.
    pub header: MsgHeader,
    /// Linear acceleration in m/s².
    pub accel: [f32; 3],
    /// Angular velocity in rad/s.
    pub gyro: [f32; 3],
    /// Reserved for future fields and explicit 64-byte tail alignment.
    pub reserved: [u8; 40],
}

impl Imu {
    /// Creates an IMU message around an existing header.
    pub const fn new(header: MsgHeader, accel: [f32; 3], gyro: [f32; 3]) -> Self {
        Self {
            header,
            accel,
            gyro,
            reserved: [0; 40],
        }
    }
}

impl TypeHash for Imu {
    const TYPE_NAME: &'static str = "talos.msgs.Imu";
    const TYPE_HASH: u64 = type_hash("talos.msgs.Imu");
}
impl FixedMsg for Imu {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

/// Odometry sample (track A, 192 bytes).
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Odometry {
    /// Talos message header.
    pub header: MsgHeader,
    /// Position in metres.
    pub position: [f64; 3],
    /// Orientation quaternion `[x, y, z, w]`.
    pub orientation: [f64; 4],
    /// Linear velocity in m/s.
    pub linear_velocity: [f64; 3],
    /// Angular velocity in rad/s.
    pub angular_velocity: [f64; 3],
    /// Reserved for future fields and explicit 64-byte tail alignment.
    pub reserved: [u8; 24],
}

impl Odometry {
    /// Creates an odometry message around an existing header.
    pub const fn new(
        header: MsgHeader,
        position: [f64; 3],
        orientation: [f64; 4],
        linear_velocity: [f64; 3],
        angular_velocity: [f64; 3],
    ) -> Self {
        Self {
            header,
            position,
            orientation,
            linear_velocity,
            angular_velocity,
            reserved: [0; 24],
        }
    }
}

impl TypeHash for Odometry {
    const TYPE_NAME: &'static str = "talos.msgs.Odometry";
    const TYPE_HASH: u64 = type_hash("talos.msgs.Odometry");
}
impl FixedMsg for Odometry {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

/// One 2D detection box (28 bytes).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Detection2D {
    /// Left coordinate in pixels.
    pub x: f32,
    /// Top coordinate in pixels.
    pub y: f32,
    /// Box width in pixels.
    pub width: f32,
    /// Box height in pixels.
    pub height: f32,
    /// Detection confidence in `[0, 1]`.
    pub score: f32,
    /// Application-defined class identifier.
    pub class_id: u32,
    /// Application-defined track identifier.
    pub track_id: u32,
}

/// Fixed-capacity 2D detection array (track A, 7296 bytes).
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Detection2DArray {
    /// Talos message header.
    pub header: MsgHeader,
    /// Number of valid entries at the front of [`Self::detections`].
    pub count: u32,
    /// Reserved for future fields.
    pub reserved0: u32,
    /// Fixed-size detection storage; only the first [`Self::count`] entries are valid.
    pub detections: [Detection2D; MAX_DETECTIONS],
}

impl Detection2DArray {
    /// Creates an empty detection array around an existing header.
    pub const fn new(header: MsgHeader) -> Self {
        Self {
            header,
            count: 0,
            reserved0: 0,
            detections: [Detection2D {
                x: 0.0,
                y: 0.0,
                width: 0.0,
                height: 0.0,
                score: 0.0,
                class_id: 0,
                track_id: 0,
            }; MAX_DETECTIONS],
        }
    }
}

impl TypeHash for Detection2DArray {
    const TYPE_NAME: &'static str = "talos.msgs.Detection2DArray";
    const TYPE_HASH: u64 = type_hash("talos.msgs.Detection2DArray");
}
impl FixedMsg for Detection2DArray {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

/// Pixel format code stored in [`Image::pixel_format`].
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PixelFormat {
    /// 8-bit luminance.
    #[default]
    Mono8 = 0,
    /// 8-bit packed RGB.
    Rgb8 = 1,
    /// 8-bit packed BGR.
    Bgr8 = 2,
    /// 8-bit packed RGBA.
    Rgba8 = 3,
    /// Planar YUV 4:2:0.
    Yuv420 = 4,
    /// Semi-planar NV12.
    Nv12 = 5,
    /// Application-defined format.
    Custom = 0xFFFF,
}

/// 64-byte image metadata block (track B), placed at byte offset
/// [`talos_abi::MSG_HEADER_SIZE`] of the shared-memory message.
///
/// The actual pixel payload follows at [`talos_abi::DYNAMIC_PAYLOAD_OFFSET`].
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// Row stride in bytes (may be larger than `width * channels` for DMA/RGA alignment).
    pub stride: u32,
    /// Pixel format.
    pub pixel_format: PixelFormat,
    /// Image flags; reserved for future use.
    pub flags: u16,
    /// Stable hash of the camera/frame identifier.
    pub frame_id_hash: u64,
    /// Hardware buffer descriptor; zeroed for inline shared memory.
    pub hw_desc: HwBufferDescriptor,
    /// Reserved for future metadata fields.
    pub reserved: [u8; 24],
}

impl Image {
    /// Creates image metadata with explicit dimensions and stride.
    pub const fn new(width: u32, height: u32, stride: u32, pixel_format: PixelFormat) -> Self {
        Self {
            width,
            height,
            stride,
            pixel_format,
            flags: 0,
            frame_id_hash: 0,
            hw_desc: HwBufferDescriptor {
                pool_id: 0,
                slot_index: 0,
                dma_fd: -1,
                flags: 0,
            },
            reserved: [0; 24],
        }
    }
}

impl TypeHash for Image {
    const TYPE_NAME: &'static str = "talos.msgs.Image";
    const TYPE_HASH: u64 = type_hash("talos.msgs.Image");
}
impl DynamicMsg for Image {
    const META_KIND: MetaKind = MetaKind::Image;
}

/// Point cloud point format stored in [`PointCloud::point_format`].
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PointFormat {
    /// `x, y, z` as three `f32` values.
    #[default]
    XyzF32 = 0,
    /// `x, y, z, intensity` as four `f32` values.
    XyzIntensityF32 = 1,
    /// `x, y, z` `f32` plus an 8-bit packed RGB triplet.
    XyzRgb = 2,
    /// Application-defined point layout.
    Custom = 0xFFFF,
}

/// 64-byte point cloud metadata block (track B).
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PointCloud {
    /// Number of valid points.
    pub point_count: u32,
    /// Number of bytes per point.
    pub point_stride: u32,
    /// Point layout.
    pub point_format: PointFormat,
    /// Point cloud flags; reserved for future use.
    pub flags: u16,
    /// Reserved for future metadata fields.
    pub reserved0: u32,
    /// Stable hash of the LiDAR/frame identifier.
    pub frame_id_hash: u64,
    /// Hardware buffer descriptor; zeroed for inline shared memory.
    pub hw_desc: HwBufferDescriptor,
    /// Reserved for future metadata fields.
    pub reserved: [u8; 24],
}

impl PointCloud {
    /// Creates point-cloud metadata with explicit point count and stride.
    pub const fn new(point_count: u32, point_stride: u32, point_format: PointFormat) -> Self {
        Self {
            point_count,
            point_stride,
            point_format,
            flags: 0,
            reserved0: 0,
            frame_id_hash: 0,
            hw_desc: HwBufferDescriptor {
                pool_id: 0,
                slot_index: 0,
                dma_fd: -1,
                flags: 0,
            },
            reserved: [0; 24],
        }
    }
}

impl TypeHash for PointCloud {
    const TYPE_NAME: &'static str = "talos.msgs.PointCloud";
    const TYPE_HASH: u64 = type_hash("talos.msgs.PointCloud");
}
impl DynamicMsg for PointCloud {
    const META_KIND: MetaKind = MetaKind::PointCloud;
}

/// Tensor element type stored in [`Tensor::element_type`].
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TensorElement {
    /// 32-bit IEEE-754 float.
    #[default]
    F32 = 0,
    /// 16-bit IEEE-754 float (bit pattern stored raw).
    F16 = 1,
    /// Unsigned 8-bit integer.
    U8 = 2,
    /// Signed 8-bit integer.
    I8 = 3,
    /// Signed 32-bit integer.
    I32 = 4,
    /// Unsigned 32-bit integer.
    U32 = 5,
    /// Application-defined element layout.
    Custom = 0xFFFF,
}

/// 64-byte tensor metadata block (track B).
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tensor {
    /// Tensor dimensions; unused dimensions are zero.
    pub dims: [u32; 4],
    /// Element type.
    pub element_type: TensorElement,
    /// Tensor flags; reserved for future use.
    pub flags: u16,
    /// Reserved for future metadata fields.
    pub reserved0: u32,
    /// Stable hash of the tensor/frame identifier.
    pub frame_id_hash: u64,
    /// Hardware buffer descriptor; zeroed for inline shared memory.
    pub hw_desc: HwBufferDescriptor,
    /// Reserved for future metadata fields.
    pub reserved: [u8; 16],
}

impl Tensor {
    /// Creates tensor metadata with explicit dimensions and element type.
    pub const fn new(dims: [u32; 4], element_type: TensorElement) -> Self {
        Self {
            dims,
            element_type,
            flags: 0,
            reserved0: 0,
            frame_id_hash: 0,
            hw_desc: HwBufferDescriptor {
                pool_id: 0,
                slot_index: 0,
                dma_fd: -1,
                flags: 0,
            },
            reserved: [0; 16],
        }
    }
}

impl TypeHash for Tensor {
    const TYPE_NAME: &'static str = "talos.msgs.Tensor";
    const TYPE_HASH: u64 = type_hash("talos.msgs.Tensor");
}
impl DynamicMsg for Tensor {
    const META_KIND: MetaKind = MetaKind::Tensor;
}

/// FNV-1a hash of [`Imu::TYPE_NAME`]; exported as `TALOS_MSG_IMU_TYPE_HASH`.
pub const IMU_TYPE_HASH: u64 = 0x4d15_32b0_26c8_9397;
/// FNV-1a hash of [`Odometry::TYPE_NAME`]; exported as `TALOS_MSG_ODOMETRY_TYPE_HASH`.
pub const ODOMETRY_TYPE_HASH: u64 = 0x9bc5_de84_56b4_e67d;
/// FNV-1a hash of [`Detection2DArray::TYPE_NAME`]; exported as
/// `TALOS_MSG_DETECTION2D_ARRAY_TYPE_HASH`.
pub const DETECTION2D_ARRAY_TYPE_HASH: u64 = 0x4b7f_cb55_d8fd_96fc;
/// FNV-1a hash of [`Image::TYPE_NAME`]; exported as `TALOS_MSG_IMAGE_TYPE_HASH`.
pub const IMAGE_TYPE_HASH: u64 = 0x95fa_0f2b_71fa_ca03;
/// FNV-1a hash of [`PointCloud::TYPE_NAME`]; exported as `TALOS_MSG_POINT_CLOUD_TYPE_HASH`.
pub const POINT_CLOUD_TYPE_HASH: u64 = 0x55be_6b27_f447_05b1;
/// FNV-1a hash of [`Tensor::TYPE_NAME`]; exported as `TALOS_MSG_TENSOR_TYPE_HASH`.
pub const TENSOR_TYPE_HASH: u64 = 0x6546_4c5f_f892_6a27;

// The literals above are what cbindgen can export as C macros; these assertions keep them
// in lockstep with the type names.
const _: () = {
    assert!(IMU_TYPE_HASH == Imu::TYPE_HASH);
    assert!(ODOMETRY_TYPE_HASH == Odometry::TYPE_HASH);
    assert!(DETECTION2D_ARRAY_TYPE_HASH == Detection2DArray::TYPE_HASH);
    assert!(IMAGE_TYPE_HASH == Image::TYPE_HASH);
    assert!(POINT_CLOUD_TYPE_HASH == PointCloud::TYPE_HASH);
    assert!(TENSOR_TYPE_HASH == Tensor::TYPE_HASH);
};

// Compile-time layout contract shared with the generated C headers.
const _: () = {
    assert!(size_of::<Imu>() == 128);
    assert!(align_of::<Imu>() == 64);
    assert!(offset_of!(Imu, header) == 0);
    assert!(offset_of!(Imu, accel) == 64);
    assert!(offset_of!(Imu, gyro) == 76);
    assert!(size_of::<Odometry>() == 192);
    assert!(align_of::<Odometry>() == 64);
    assert!(offset_of!(Odometry, header) == 0);
    assert!(offset_of!(Odometry, position) == 64);
    assert!(offset_of!(Odometry, orientation) == 88);
    assert!(offset_of!(Odometry, linear_velocity) == 120);
    assert!(offset_of!(Odometry, angular_velocity) == 144);
    assert!(size_of::<Detection2D>() == 28);
    assert!(align_of::<Detection2D>() == 4);
    assert!(offset_of!(Detection2D, x) == 0);
    assert!(offset_of!(Detection2D, y) == 4);
    assert!(offset_of!(Detection2D, width) == 8);
    assert!(offset_of!(Detection2D, height) == 12);
    assert!(offset_of!(Detection2D, score) == 16);
    assert!(offset_of!(Detection2D, class_id) == 20);
    assert!(offset_of!(Detection2D, track_id) == 24);
    assert!(size_of::<Detection2DArray>() == 7296);
    assert!(align_of::<Detection2DArray>() == 64);
    assert!(offset_of!(Detection2DArray, header) == 0);
    assert!(offset_of!(Detection2DArray, count) == 64);
    assert!(offset_of!(Detection2DArray, reserved0) == 68);
    assert!(offset_of!(Detection2DArray, detections) == 72);
    assert!(size_of::<Image>() == 64);
    assert!(align_of::<Image>() == 64);
    assert!(offset_of!(Image, width) == 0);
    assert!(offset_of!(Image, height) == 4);
    assert!(offset_of!(Image, stride) == 8);
    assert!(offset_of!(Image, pixel_format) == 12);
    assert!(offset_of!(Image, flags) == 14);
    assert!(offset_of!(Image, frame_id_hash) == 16);
    assert!(offset_of!(Image, hw_desc) == 24);
    assert!(offset_of!(Image, reserved) == 40);
    assert!(size_of::<PointCloud>() == 64);
    assert!(align_of::<PointCloud>() == 64);
    assert!(offset_of!(PointCloud, point_count) == 0);
    assert!(offset_of!(PointCloud, point_stride) == 4);
    assert!(offset_of!(PointCloud, point_format) == 8);
    assert!(offset_of!(PointCloud, flags) == 10);
    assert!(offset_of!(PointCloud, reserved0) == 12);
    assert!(offset_of!(PointCloud, frame_id_hash) == 16);
    assert!(offset_of!(PointCloud, hw_desc) == 24);
    assert!(offset_of!(PointCloud, reserved) == 40);
    assert!(size_of::<Tensor>() == 64);
    assert!(align_of::<Tensor>() == 64);
    assert!(offset_of!(Tensor, dims) == 0);
    assert!(offset_of!(Tensor, element_type) == 16);
    assert!(offset_of!(Tensor, flags) == 18);
    assert!(offset_of!(Tensor, reserved0) == 20);
    assert!(offset_of!(Tensor, frame_id_hash) == 24);
    assert!(offset_of!(Tensor, hw_desc) == 32);
    assert!(offset_of!(Tensor, reserved) == 48);
    assert!(size_of::<PixelFormat>() == 2);
    assert!(size_of::<PointFormat>() == 2);
    assert!(size_of::<TensorElement>() == 2);
};

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, offset_of, size_of};
    use talos_abi::{DYNAMIC_PAYLOAD_OFFSET, META_HEADER_SIZE};

    fn assert_fixed<T: FixedMsg>() {}
    fn assert_dynamic<T: DynamicMsg>() {}

    #[test]
    fn fixed_message_markers_and_layouts() {
        assert_fixed::<Imu>();
        assert_fixed::<Odometry>();
        assert_fixed::<Detection2DArray>();

        assert_eq!(size_of::<Imu>(), 128);
        assert_eq!(align_of::<Imu>(), 64);
        assert_eq!(offset_of!(Imu, header), 0);
        assert_eq!(offset_of!(Imu, accel), 64);
        assert_eq!(offset_of!(Imu, gyro), 76);

        assert_eq!(size_of::<Odometry>(), 192);
        assert_eq!(align_of::<Odometry>(), 64);
        assert_eq!(offset_of!(Odometry, header), 0);
        assert_eq!(offset_of!(Odometry, position), 64);
        assert_eq!(offset_of!(Odometry, orientation), 88);
        assert_eq!(offset_of!(Odometry, linear_velocity), 120);
        assert_eq!(offset_of!(Odometry, angular_velocity), 144);

        assert_eq!(size_of::<Detection2D>(), 28);
        assert_eq!(align_of::<Detection2D>(), 4);
        assert_eq!(size_of::<Detection2DArray>(), 7296);
        assert_eq!(align_of::<Detection2DArray>(), 64);
        assert_eq!(offset_of!(Detection2DArray, header), 0);
        assert_eq!(offset_of!(Detection2DArray, count), 64);
        assert_eq!(offset_of!(Detection2DArray, detections), 72);
    }

    #[test]
    fn dynamic_metadata_blocks_are_64_bytes() {
        assert_dynamic::<Image>();
        assert_dynamic::<PointCloud>();
        assert_dynamic::<Tensor>();

        for (size, align) in [
            (size_of::<Image>(), align_of::<Image>()),
            (size_of::<PointCloud>(), align_of::<PointCloud>()),
            (size_of::<Tensor>(), align_of::<Tensor>()),
        ] {
            assert_eq!(size, 64);
            assert_eq!(align, 64);
        }

        assert_eq!(offset_of!(Image, width), 0);
        assert_eq!(offset_of!(Image, stride), 8);
        assert_eq!(offset_of!(Image, frame_id_hash), 16);
        assert_eq!(offset_of!(Image, hw_desc), 24);

        assert_eq!(offset_of!(PointCloud, point_count), 0);
        assert_eq!(offset_of!(PointCloud, point_stride), 4);
        assert_eq!(offset_of!(PointCloud, point_format), 8);
        assert_eq!(offset_of!(PointCloud, frame_id_hash), 16);

        assert_eq!(offset_of!(Tensor, dims), 0);
        assert_eq!(offset_of!(Tensor, element_type), 16);
        assert_eq!(offset_of!(Tensor, frame_id_hash), 24);
        assert_eq!(offset_of!(Tensor, hw_desc), 32);
    }

    #[test]
    fn dynamic_layout_offsets_are_consistent_with_abi() {
        assert_eq!(META_HEADER_SIZE, 64);
        assert_eq!(DYNAMIC_PAYLOAD_OFFSET, 128);
        assert_eq!(Image::META_KIND, MetaKind::Image);
        assert_eq!(PointCloud::META_KIND, MetaKind::PointCloud);
        assert_eq!(Tensor::META_KIND, MetaKind::Tensor);
    }

    #[test]
    fn type_hashes_are_stable_and_distinct() {
        let hashes = [
            Imu::TYPE_HASH,
            Odometry::TYPE_HASH,
            Detection2DArray::TYPE_HASH,
            Image::TYPE_HASH,
            PointCloud::TYPE_HASH,
            Tensor::TYPE_HASH,
        ];
        for (index, hash) in hashes.iter().enumerate() {
            assert_ne!(*hash, 0);
            for other in &hashes[index + 1..] {
                assert_ne!(hash, other);
            }
        }
        assert_eq!(Imu::TYPE_HASH, type_hash("talos.msgs.Imu"));
        assert_eq!(
            Detection2DArray::TYPE_HASH,
            type_hash("talos.msgs.Detection2DArray")
        );
    }

    #[test]
    fn constructors_set_expected_metadata() {
        let image = Image::new(1920, 1080, 1920 * 3, PixelFormat::Bgr8);
        assert_eq!(image.width, 1920);
        assert_eq!(image.height, 1080);
        assert_eq!(image.stride, 1920 * 3);
        assert_eq!(image.pixel_format, PixelFormat::Bgr8);
        assert_eq!(image.hw_desc.dma_fd, -1);

        let cloud = PointCloud::new(24_000, 16, PointFormat::XyzIntensityF32);
        assert_eq!(cloud.point_count, 24_000);
        assert_eq!(cloud.point_stride, 16);

        let tensor = Tensor::new([1, 3, 640, 640], TensorElement::F32);
        assert_eq!(tensor.dims, [1, 3, 640, 640]);
        assert_eq!(tensor.element_type, TensorElement::F32);
    }
}
