//! Frame encoder abstraction for the bypass bridge.
//!
//! v0.1 ships a CPU nearest-neighbour scaler plus a JPEG encoder. Hardware backends
//! (Rockchip MPP / Jetson NVJPEG) plug in by implementing [`FrameEncoder`] without touching
//! the subscription, scheduling or WebSocket code.

use anyhow::Result;
use talos_msgs::PixelFormat;

/// One borrowed image frame in shared memory.
pub struct ImageFrame<'a> {
    /// Pixels per row.
    pub width: u32,
    /// Number of rows.
    pub height: u32,
    /// Row stride in bytes (may include padding).
    pub stride: u32,
    /// Pixel layout.
    pub format: PixelFormat,
    /// Raw pixel payload (borrowed, never copied by the caller).
    pub data: &'a [u8],
}

/// Pluggable frame encoder.
pub trait FrameEncoder: Send + Sync {
    /// Encodes one image to JPEG bytes, or returns `None` for unsupported formats.
    fn encode(&self, frame: &ImageFrame<'_>) -> Result<Option<Vec<u8>>>;
}

/// CPU scaler plus JPEG encoder used by default in v0.1.
pub struct CpuJpegEncoder {
    /// Maximum output width; larger frames are nearest-neighbour downscaled.
    pub max_width: u32,
    /// JPEG quality in `1..=100`.
    pub quality: u8,
}

impl CpuJpegEncoder {
    /// Creates an encoder with explicit scaling/quality settings.
    pub fn new(max_width: u32, quality: u8) -> Self {
        Self {
            max_width: max_width.max(1),
            quality: quality.clamp(1, 100),
        }
    }
}

impl FrameEncoder for CpuJpegEncoder {
    fn encode(&self, frame: &ImageFrame<'_>) -> Result<Option<Vec<u8>>> {
        let (channels, color) = match frame.format {
            PixelFormat::Mono8 => (1usize, jpeg_encoder::ColorType::Luma),
            PixelFormat::Rgb8 | PixelFormat::Bgr8 => (3, jpeg_encoder::ColorType::Rgb),
            PixelFormat::Rgba8 => (4, jpeg_encoder::ColorType::Rgb),
            _ => return Ok(None),
        };
        let width = frame.width.max(1);
        let height = frame.height.max(1);
        let stride = frame.stride.max(width * channels as u32);
        if (frame.data.len() as u64) < stride as u64 * height as u64 {
            return Ok(None);
        }

        let target_width = width.min(self.max_width);
        let target_height = ((height as u64 * target_width as u64 / width as u64) as u32).max(1);
        let out_channels = if channels == 1 { 1 } else { 3 };
        let mut pixels =
            Vec::with_capacity(target_width as usize * target_height as usize * out_channels);

        for row in 0..target_height {
            let source_y = (row as u64 * height as u64 / target_height as u64) as usize;
            let line = &frame.data[source_y * stride as usize..];
            for column in 0..target_width {
                let source_x = (column as u64 * width as u64 / target_width as u64) as usize;
                let offset = source_x * channels;
                match frame.format {
                    PixelFormat::Mono8 => pixels.push(line[offset]),
                    PixelFormat::Rgb8 => pixels.extend_from_slice(&line[offset..offset + 3]),
                    PixelFormat::Bgr8 => {
                        pixels.push(line[offset + 2]);
                        pixels.push(line[offset + 1]);
                        pixels.push(line[offset]);
                    }
                    PixelFormat::Rgba8 => pixels.extend_from_slice(&line[offset..offset + 3]),
                    _ => unreachable!("format filtered above"),
                }
            }
        }

        let mut jpeg = Vec::new();
        let encoder = jpeg_encoder::Encoder::new(&mut jpeg, self.quality);
        encoder.encode(&pixels, target_width as u16, target_height as u16, color)?;
        Ok(Some(jpeg))
    }
}
