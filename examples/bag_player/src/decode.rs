//! Decoders for the three ROS 1 sensor message types used by the Livox bags.

use anyhow::{bail, Context, Result};

use talos_msgs::Image2448x2048;

const POINTCLOUD_FLOAT32: u8 = 7;

pub struct ImuSample {
    pub stamp_ns: u64,
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
}

pub struct ImageSample<'a> {
    pub stamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub encoding: u8,
    pub data: &'a [u8],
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
    cursor.skip(4 * 8)?;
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
    })
}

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

    if width != Image2448x2048::WIDTH || height != Image2448x2048::HEIGHT {
        bail!(
            "expected a {}x{} image, bag contains {}x{}",
            Image2448x2048::WIDTH,
            Image2448x2048::HEIGHT,
            width,
            height
        );
    }
    if is_bigendian != 0 {
        bail!("big-endian camera images are not supported");
    }
    if step < Image2448x2048::WIDTH as usize * 3 {
        bail!("image row step {step} is too small for 2448 bgr8 pixels");
    }
    if pixels.len() < Image2448x2048::DATA_LEN {
        bail!(
            "image payload is {} bytes, expected at least {}",
            pixels.len(),
            Image2448x2048::DATA_LEN
        );
    }

    let encoding = match encoding {
        "bgr8" => Image2448x2048::ENCODING_BGR8,
        "rgb8" => Image2448x2048::ENCODING_RGB8,
        other => bail!("unsupported camera encoding `{other}`"),
    };

    Ok(ImageSample {
        stamp_ns,
        width,
        height,
        encoding,
        data: &pixels[..Image2448x2048::DATA_LEN],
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
    if count > talos_msgs::PointCloud24k::MAX_POINTS {
        bail!(
            "point cloud has {count} points, but PointCloud24k supports at most {}",
            talos_msgs::PointCloud24k::MAX_POINTS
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
            "point cloud payload is {} bytes, expected at least {}",
            points_data.len(),
            required_bytes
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
