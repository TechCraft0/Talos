//! Decoders for the ROS 1 sensor message types used by the Livox and M2DGR bags.

use std::borrow::Cow;

use anyhow::{anyhow, bail, Context, Result};
use zune_jpeg::JpegDecoder;

use talos_msgs::PointCloud64k;

const POINTCLOUD_FLOAT32: u8 = 7;

/// Pixel order of a decoded image buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelEncoding {
    Rgb8,
    Bgr8,
}

pub struct ImuSample {
    pub stamp_ns: u64,
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    pub orientation: [f32; 4],
}

/// A decoded image. JPEG frames own their RGB buffer, raw ROS images borrow the bag chunk.
pub struct ImageSample<'a> {
    pub stamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub encoding: PixelEncoding,
    pub data: Cow<'a, [u8]>,
}

pub struct PointCloudView<'a> {
    pub stamp_ns: u64,
    pub count: usize,
    pub point_step: usize,
    pub x_offset: usize,
    pub y_offset: usize,
    pub z_offset: usize,
    pub intensity_offset: Option<usize>,
    pub data: &'a [u8],
}

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn take(&mut self, len: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(len)
            .context("message field length overflow")?;
        let slice = self
            .data
            .get(self.pos..end)
            .context("truncated ROS message payload")?;
        self.pos = end;
        Ok(slice)
    }

    fn skip(&mut self, len: usize) -> Result<()> {
        self.take(len).map(|_| ())
    }

    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn u32(&mut self) -> Result<u32> {
        let bytes: [u8; 4] = self.take(4)?.try_into().expect("4 bytes");
        Ok(u32::from_le_bytes(bytes))
    }

    fn f64(&mut self) -> Result<f64> {
        let bytes: [u8; 8] = self.take(8)?.try_into().expect("8 bytes");
        Ok(f64::from_le_bytes(bytes))
    }

    fn string(&mut self) -> Result<&'a str> {
        let len = self.u32()? as usize;
        let bytes = self.take(len)?;
        std::str::from_utf8(bytes).context("ROS message string is not UTF-8")
    }

    fn header(&mut self) -> Result<u64> {
        let _seq = self.u32()?;
        let sec = self.u32()?;
        let nsec = self.u32()?;
        let _frame_id = self.string()?;
        Ok(u64::from(sec) * 1_000_000_000 + u64::from(nsec))
    }
}

pub fn decode_imu(data: &[u8]) -> Result<ImuSample> {
    let mut cursor = Cursor::new(data);
    let stamp_ns = cursor.header()?;
    // sensor_msgs/Imu: orientation, orientation_covariance, angular_velocity,
    // angular_velocity_covariance, linear_acceleration, linear_acceleration_covariance.
    let mut orientation = [0.0f32; 4];
    for value in &mut orientation {
        *value = cursor.f64()? as f32;
    }
    cursor.skip(9 * 8)?;
    let mut gyro = [0.0f32; 3];
    for value in &mut gyro {
        *value = cursor.f64()? as f32;
    }
    cursor.skip(9 * 8)?;
    let mut accel = [0.0f32; 3];
    for value in &mut accel {
        *value = cursor.f64()? as f32;
    }
    Ok(ImuSample {
        stamp_ns,
        accel,
        gyro,
        orientation,
    })
}

/// Decodes a `sensor_msgs/Image` message. The dimensions are left to the caller, which
/// selects the matching Talos payload type.
pub fn decode_image(data: &[u8]) -> Result<ImageSample<'_>> {
    let mut cursor = Cursor::new(data);
    let stamp_ns = cursor.header()?;
    let height = cursor.u32()?;
    let width = cursor.u32()?;
    let encoding = cursor.string()?;
    let is_bigendian = cursor.u8()?;
    let step = cursor.u32()? as usize;
    let data_len = cursor.u32()? as usize;
    let pixels = cursor.take(data_len)?;

    if width == 0 || height == 0 {
        bail!("image has invalid dimensions {width}x{height}");
    }
    if is_bigendian != 0 {
        bail!("big-endian camera images are not supported");
    }

    let encoding = match encoding {
        "bgr8" => PixelEncoding::Bgr8,
        "rgb8" => PixelEncoding::Rgb8,
        other => bail!("unsupported camera encoding `{other}` (expected bgr8 or rgb8)"),
    };

    let row_bytes = (width as usize)
        .checked_mul(3)
        .context("image width overflow")?;
    let frame_bytes = row_bytes
        .checked_mul(height as usize)
        .context("image height overflow")?;
    if step < row_bytes {
        bail!("image row step {step} is too small for {width} bgr8 pixels");
    }
    if pixels.len() < frame_bytes {
        bail!(
            "image payload is {} bytes, expected at least {frame_bytes}",
            pixels.len()
        );
    }

    Ok(ImageSample {
        stamp_ns,
        width,
        height,
        encoding,
        data: Cow::Borrowed(&pixels[..frame_bytes]),
    })
}

/// Decodes a `sensor_msgs/CompressedImage` whose payload is a JPEG frame.
///
/// The returned buffer is RGB8 (zune-jpeg's default 3-channel output). Frames encoded from
/// BGR8 are detected by the caller from the ROS `format` field when needed; the M2DGR color
/// stream stores RGB8 JPEGs.
pub fn decode_compressed_image(data: &[u8]) -> Result<ImageSample<'_>> {
    let mut cursor = Cursor::new(data);
    let stamp_ns = cursor.header()?;
    let _format = cursor.string()?;
    let payload_len = cursor.u32()? as usize;
    let payload = cursor.take(payload_len)?;

    let mut decoder = JpegDecoder::new(std::io::Cursor::new(payload));
    let pixels = decoder
        .decode()
        .map_err(|error| anyhow!("JPEG decode failed: {error}"))?;
    let info = decoder
        .info()
        .context("JPEG decoder returned no image information")?;
    let width = u32::from(info.width);
    let height = u32::from(info.height);
    if width == 0 || height == 0 {
        bail!("JPEG image has invalid dimensions {width}x{height}");
    }
    let expected = (width as usize)
        .checked_mul(height as usize)
        .and_then(|pixels| pixels.checked_mul(3))
        .context("JPEG dimensions overflow")?;
    if pixels.len() != expected {
        bail!(
            "JPEG decoded to {} bytes, expected {expected} for {width}x{height} RGB8",
            pixels.len()
        );
    }

    Ok(ImageSample {
        stamp_ns,
        width,
        height,
        encoding: PixelEncoding::Rgb8,
        data: Cow::Owned(pixels),
    })
}

pub fn decode_pointcloud(data: &[u8]) -> Result<PointCloudView<'_>> {
    let mut cursor = Cursor::new(data);
    let stamp_ns = cursor.header()?;
    let height = cursor.u32()? as usize;
    let width = cursor.u32()? as usize;
    let field_count = cursor.u32()? as usize;

    let mut x_offset = None;
    let mut y_offset = None;
    let mut z_offset = None;
    let mut intensity_offset = None;

    for _ in 0..field_count {
        let name = cursor.string()?;
        let offset = cursor.u32()? as usize;
        let datatype = cursor.u8()?;
        let count = cursor.u32()?;
        if datatype != POINTCLOUD_FLOAT32 || count != 1 {
            continue;
        }
        match name {
            "x" => x_offset = Some(offset),
            "y" => y_offset = Some(offset),
            "z" => z_offset = Some(offset),
            "intensity" => intensity_offset = Some(offset),
            _ => {}
        }
    }

    let is_bigendian = cursor.u8()?;
    let point_step = cursor.u32()? as usize;
    let _row_step = cursor.u32()? as usize;
    let data_len = cursor.u32()? as usize;
    let points_data = cursor.take(data_len)?;

    if is_bigendian != 0 {
        bail!("big-endian point clouds are not supported");
    }
    let count = width
        .checked_mul(height)
        .context("point cloud width * height overflow")?;
    if count > PointCloud64k::MAX_POINTS {
        bail!(
            "point cloud has {count} points, but PointCloud64k supports at most {}",
            PointCloud64k::MAX_POINTS
        );
    }
    if point_step == 0 {
        bail!("point cloud has point_step 0");
    }
    let required_bytes = count
        .checked_mul(point_step)
        .context("point cloud payload size overflow")?;
    if points_data.len() < required_bytes {
        bail!(
            "point cloud payload is {} bytes, expected at least {required_bytes}",
            points_data.len()
        );
    }

    let x_offset = x_offset.context("point cloud has no float32 x field")?;
    let y_offset = y_offset.context("point cloud has no float32 y field")?;
    let z_offset = z_offset.context("point cloud has no float32 z field")?;
    for (name, offset) in [("x", x_offset), ("y", y_offset), ("z", z_offset)] {
        if offset + 4 > point_step {
            bail!("{name} field offset {offset} exceeds point_step {point_step}");
        }
    }
    if let Some(offset) = intensity_offset {
        if offset + 4 > point_step {
            bail!("intensity field offset {offset} exceeds point_step {point_step}");
        }
    }

    Ok(PointCloudView {
        stamp_ns,
        count,
        point_step,
        x_offset,
        y_offset,
        z_offset,
        intensity_offset,
        data: points_data,
    })
}

/// Reads a little-endian f32 at `offset` from a validated point record.
pub fn read_f32(data: &[u8], offset: usize) -> f32 {
    let bytes = &data[offset..offset + 4];
    f32::from_bits(u32::from_le_bytes(bytes.try_into().expect("4 bytes")))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ros_header(seq: u32) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&seq.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes());
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(&9u32.to_le_bytes()); // frame_id "map" + NUL? no: length 9
        out.extend_from_slice(b"map\0\0\0\0\0\0");
        out
    }

    fn pointcloud_payload(count: usize) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&ros_header(0));
        out.extend_from_slice(&1u32.to_le_bytes()); // height
        out.extend_from_slice(&(count as u32).to_le_bytes()); // width
        out.extend_from_slice(&4u32.to_le_bytes()); // fields
        for (name, offset) in [("x", 0u32), ("y", 4), ("z", 8), ("intensity", 12)] {
            out.extend_from_slice(&(name.len() as u32).to_le_bytes());
            out.extend_from_slice(name.as_bytes());
            out.extend_from_slice(&offset.to_le_bytes());
            out.push(7); // FLOAT32
            out.extend_from_slice(&1u32.to_le_bytes());
        }
        out.push(0); // is_bigendian
        out.extend_from_slice(&22u32.to_le_bytes()); // point_step
        out.extend_from_slice(&(count as u32 * 22).to_le_bytes()); // row_step
        out.extend_from_slice(&(count as u32 * 22).to_le_bytes()); // data_len
        out.resize(out.len() + count * 22, 0);
        out
    }

    #[test]
    fn point_cloud_above_24k_is_accepted() {
        let data = pointcloud_payload(49_000);
        let cloud = decode_pointcloud(&data).expect("49k point cloud");
        assert_eq!(cloud.count, 49_000);
    }

    #[test]
    fn point_cloud_above_64k_is_rejected() {
        let data = pointcloud_payload(PointCloud64k::MAX_POINTS + 1);
        let error = decode_pointcloud(&data).err().expect("too many points");
        assert!(error.to_string().contains("supports at most"));
    }

    #[test]
    fn raw_image_with_bayer_encoding_is_rejected() {
        let mut data = Vec::new();
        data.extend_from_slice(&ros_header(0));
        data.extend_from_slice(&2u32.to_le_bytes()); // height
        data.extend_from_slice(&2u32.to_le_bytes()); // width
        data.extend_from_slice(&11u32.to_le_bytes()); // "bayer_rggb8"
        data.extend_from_slice(b"bayer_rggb8");
        data.push(0);
        data.extend_from_slice(&4u32.to_le_bytes()); // step
        data.extend_from_slice(&4u32.to_le_bytes()); // data_len
        data.extend_from_slice(&[0u8; 4]);
        let error = decode_image(&data).err().expect("bayer must be rejected");
        assert!(error.to_string().contains("unsupported camera encoding"));
    }

    #[test]
    fn raw_rgb_image_is_borrowed_without_copy() {
        let mut data = Vec::new();
        data.extend_from_slice(&ros_header(0));
        data.extend_from_slice(&2u32.to_le_bytes());
        data.extend_from_slice(&2u32.to_le_bytes());
        data.extend_from_slice(&4u32.to_le_bytes()); // "rgb8"
        data.extend_from_slice(b"rgb8");
        data.push(0);
        data.extend_from_slice(&6u32.to_le_bytes());
        data.extend_from_slice(&12u32.to_le_bytes());
        data.extend_from_slice(&[1u8; 12]);
        let image = decode_image(&data).expect("rgb8 image");
        assert_eq!((image.width, image.height), (2, 2));
        assert_eq!(image.encoding, PixelEncoding::Rgb8);
        assert!(matches!(image.data, Cow::Borrowed(_)));
    }
}
