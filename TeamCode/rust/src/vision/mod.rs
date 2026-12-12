//! Camera-independent vision algorithms and immutable pipeline snapshots.
//!
//! Image inputs are borrowed, row-strided bytes. Camera ownership, preview
//! rendering, and model execution deliberately remain in the platform adapter.

pub mod april_tags;
pub mod camera_optics;
pub mod config;
pub mod down_camera_geometry;
pub mod feature_tracking;
pub mod multi_color_ball_processor;
pub mod neural_measurements;
pub mod scene_estimation;
pub mod subsystem;

use std::error::Error;
use std::fmt;

/// Invalid dimensions, stride, or backing storage for an image view.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ImageError {
    EmptyImage,
    SizeOverflow,
    StrideTooSmall { stride: usize, minimum: usize },
    BufferTooSmall { expected: usize, actual: usize },
}

impl fmt::Display for ImageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyImage => f.write_str("image width and height must be nonzero"),
            Self::SizeOverflow => f.write_str("image dimensions exceed addressable memory"),
            Self::StrideTooSmall { stride, minimum } => {
                write!(
                    f,
                    "image stride {stride} is smaller than row size {minimum}"
                )
            }
            Self::BufferTooSmall { expected, actual } => {
                write!(f, "image needs {expected} bytes but received {actual}")
            }
        }
    }
}

impl Error for ImageError {}

pub(crate) fn validate_image(
    data: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    channels: usize,
) -> Result<(), ImageError> {
    if width == 0 || height == 0 {
        return Err(ImageError::EmptyImage);
    }
    let row_bytes = width
        .checked_mul(channels)
        .ok_or(ImageError::SizeOverflow)?;
    if stride < row_bytes {
        return Err(ImageError::StrideTooSmall {
            stride,
            minimum: row_bytes,
        });
    }
    let expected = stride
        .checked_mul(height - 1)
        .and_then(|n| n.checked_add(row_bytes))
        .ok_or(ImageError::SizeOverflow)?;
    if data.len() < expected {
        return Err(ImageError::BufferTooSmall {
            expected,
            actual: data.len(),
        });
    }
    Ok(())
}

/// Borrowed, one-channel, unsigned-byte image with explicit row stride.
#[derive(Debug, Clone, Copy)]
pub struct GrayImageView<'a> {
    pub data: &'a [u8],
    pub width: usize,
    pub height: usize,
    pub stride: usize,
}

impl<'a> GrayImageView<'a> {
    pub fn new(
        data: &'a [u8],
        width: usize,
        height: usize,
        stride: usize,
    ) -> Result<Self, ImageError> {
        validate_image(data, width, height, stride, 1)?;
        Ok(Self {
            data,
            width,
            height,
            stride,
        })
    }

    #[inline]
    pub fn get(&self, x: usize, y: usize) -> Option<u8> {
        (x < self.width && y < self.height).then(|| self.data[y * self.stride + x])
    }

    #[inline]
    pub fn row(&self, y: usize) -> Option<&'a [u8]> {
        (y < self.height).then(|| &self.data[y * self.stride..y * self.stride + self.width])
    }
}

/// Borrowed, three-channel RGB image with explicit row stride.
#[derive(Debug, Clone, Copy)]
pub struct RgbImageView<'a> {
    pub data: &'a [u8],
    pub width: usize,
    pub height: usize,
    pub stride: usize,
}

impl<'a> RgbImageView<'a> {
    pub fn new(
        data: &'a [u8],
        width: usize,
        height: usize,
        stride: usize,
    ) -> Result<Self, ImageError> {
        validate_image(data, width, height, stride, 3)?;
        Ok(Self {
            data,
            width,
            height,
            stride,
        })
    }

    #[inline]
    pub fn pixel(&self, x: usize, y: usize) -> Option<[u8; 3]> {
        if x >= self.width || y >= self.height {
            return None;
        }
        let i = y * self.stride + x * 3;
        Some([self.data[i], self.data[i + 1], self.data[i + 2]])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strided_views_validate_and_read_without_repacking() {
        let gray = [1, 2, 99, 3, 4, 99];
        let view = GrayImageView::new(&gray, 2, 2, 3).unwrap();
        assert_eq!(view.get(1, 1), Some(4));
        assert_eq!(view.row(0), Some(&[1, 2][..]));

        let rgb = [255, 0, 0, 0, 255, 0, 88, 0, 0, 255, 9, 9, 9];
        let view = RgbImageView::new(&rgb, 2, 1, 6).unwrap();
        assert_eq!(view.pixel(1, 0), Some([0, 255, 0]));
        assert!(matches!(
            GrayImageView::new(&gray, 3, 2, 2),
            Err(ImageError::StrideTooSmall { .. })
        ));
    }
}
