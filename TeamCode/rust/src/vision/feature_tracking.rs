//! Shi-Tomasi detection and pyramidal Lucas-Kanade feature tracking.
//!
//! The implementation uses only owned Rust buffers and borrowed strided images.
//! Its track lifecycle and correspondence bookkeeping match the Kotlin pipeline.

use super::config::{CameraId, PixelPoint, TrackedFeature, VisionTuning};
use super::{GrayImageView, ImageError};

/// Corner detector abstraction, allowing deterministic detectors in tests or
/// alternative implementations in a platform adapter.
pub trait FeatureDetector {
    fn detect(
        &self,
        gray: GrayImageView<'_>,
        existing: &[PixelPoint],
        max_count: usize,
    ) -> Vec<PixelPoint>;
}

/// Minimum-eigenvalue (Shi-Tomasi) corner detection with quality and distance
/// suppression. The original OpenCV call used its default 3x3 covariance block.
#[derive(Debug, Clone, Copy, Default)]
pub struct ShiTomasiDetector;

impl FeatureDetector for ShiTomasiDetector {
    fn detect(
        &self,
        gray: GrayImageView<'_>,
        existing: &[PixelPoint],
        max_count: usize,
    ) -> Vec<PixelPoint> {
        if max_count == 0 || gray.width < 5 || gray.height < 5 {
            return Vec::new();
        }

        let width = gray.width;
        let height = gray.height;
        let pixel = |x: usize, y: usize| gray.data[y * gray.stride + x] as f64;
        let mut gx = vec![0.0_f64; width * height];
        let mut gy = vec![0.0_f64; width * height];
        for y in 1..height - 1 {
            for x in 1..width - 1 {
                let i = y * width + x;
                // Sobel derivatives, normalized to keep responses resolution-independent.
                gx[i] = (-pixel(x - 1, y - 1) + pixel(x + 1, y - 1) - 2.0 * pixel(x - 1, y)
                    + 2.0 * pixel(x + 1, y)
                    - pixel(x - 1, y + 1)
                    + pixel(x + 1, y + 1))
                    / 8.0;
                gy[i] = (-pixel(x - 1, y - 1) - 2.0 * pixel(x, y - 1) - pixel(x + 1, y - 1)
                    + pixel(x - 1, y + 1)
                    + 2.0 * pixel(x, y + 1)
                    + pixel(x + 1, y + 1))
                    / 8.0;
            }
        }

        let mut candidates: Vec<(f64, usize, usize)> = Vec::new();
        let mut maximum = 0.0_f64;
        for y in 2..height - 2 {
            for x in 2..width - 2 {
                let mut xx = 0.0;
                let mut xy = 0.0;
                let mut yy = 0.0;
                for wy in y - 1..=y + 1 {
                    for wx in x - 1..=x + 1 {
                        let i = wy * width + wx;
                        xx += gx[i] * gx[i];
                        xy += gx[i] * gy[i];
                        yy += gy[i] * gy[i];
                    }
                }
                let quality = 0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt());
                if quality > maximum {
                    maximum = quality;
                }
                candidates.push((quality, x, y));
            }
        }
        if maximum <= 0.0 || !maximum.is_finite() {
            return Vec::new();
        }

        let threshold = maximum * VisionTuning::DETECTION_QUALITY;
        candidates.retain(|(quality, _, _)| *quality > threshold);
        candidates.sort_by(|a, b| {
            b.0.total_cmp(&a.0)
                .then_with(|| a.2.cmp(&b.2))
                .then_with(|| a.1.cmp(&b.1))
        });

        let minimum_squared = VisionTuning::DETECTION_MIN_DISTANCE_PX.powi(2);
        let mut selected: Vec<PixelPoint> = Vec::with_capacity(max_count);
        for (_, x, y) in candidates {
            let point = PixelPoint::new(x as f64, y as f64);
            if selected.iter().all(|other| {
                let dx = point.x - other.x;
                let dy = point.y - other.y;
                dx * dx + dy * dy >= minimum_squared
            }) {
                selected.push(point);
                if selected.len() == max_count {
                    break;
                }
            }
        }

        if existing.is_empty() {
            return selected;
        }
        // OpenCV's minDistance spaces new corners from one another, not from
        // existing tracks. Filtering after selection preserves that behavior.
        selected
            .into_iter()
            .filter(|point| {
                existing.iter().all(|other| {
                    let dx = point.x - other.x;
                    let dy = point.y - other.y;
                    dx * dx + dy * dy >= minimum_squared
                })
            })
            .collect()
    }
}

#[derive(Debug, Clone)]
struct OwnedGrayImage {
    width: usize,
    height: usize,
    pixels: Vec<u8>,
}

impl OwnedGrayImage {
    fn from_view(view: GrayImageView<'_>) -> Self {
        let mut pixels = Vec::with_capacity(view.width * view.height);
        for y in 0..view.height {
            pixels.extend_from_slice(view.row(y).expect("validated image row"));
        }
        Self {
            width: view.width,
            height: view.height,
            pixels,
        }
    }

    #[inline]
    fn get(&self, x: usize, y: usize) -> f64 {
        self.pixels[y * self.width + x] as f64
    }

    fn sample(&self, x: f64, y: f64) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let x0 = x.floor() as isize;
        let y0 = y.floor() as isize;
        let fx = x - x.floor();
        let fy = y - y.floor();
        let at =
            |x: isize, y: isize| self.get(reflect_101(x, self.width), reflect_101(y, self.height));
        let top = at(x0, y0) * (1.0 - fx) + at(x0 + 1, y0) * fx;
        let bottom = at(x0, y0 + 1) * (1.0 - fx) + at(x0 + 1, y0 + 1) * fx;
        Some(top * (1.0 - fy) + bottom * fy)
    }

    fn gradients(&self) -> (Vec<f64>, Vec<f64>) {
        let mut gx = vec![0.0; self.width * self.height];
        let mut gy = vec![0.0; self.width * self.height];
        if self.width < 3 || self.height < 3 {
            return (gx, gy);
        }
        for y in 0..self.height {
            for x in 0..self.width {
                let i = y * self.width + x;
                let left = self.get(reflect_101(x as isize - 1, self.width), y);
                let right = self.get(reflect_101(x as isize + 1, self.width), y);
                let above = self.get(x, reflect_101(y as isize - 1, self.height));
                let below = self.get(x, reflect_101(y as isize + 1, self.height));
                gx[i] = 0.5 * (right - left);
                gy[i] = 0.5 * (below - above);
            }
        }
        (gx, gy)
    }

    #[inline]
    fn sample_array(&self, values: &[f64], x: f64, y: f64) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let x0 = x.floor() as isize;
        let y0 = y.floor() as isize;
        let fx = x - x.floor();
        let fy = y - y.floor();
        let at = |x: isize, y: isize| {
            values[reflect_101(y, self.height) * self.width + reflect_101(x, self.width)]
        };
        let top = at(x0, y0) * (1.0 - fx) + at(x0 + 1, y0) * fx;
        let bottom = at(x0, y0 + 1) * (1.0 - fx) + at(x0 + 1, y0 + 1) * fx;
        Some(top * (1.0 - fy) + bottom * fy)
    }

    fn downsample(&self) -> Self {
        let width = self.width.div_ceil(2);
        let height = self.height.div_ceil(2);
        let kernel = [1.0_f64, 4.0, 6.0, 4.0, 1.0];
        let mut pixels = vec![0_u8; width * height];
        for y in 0..height {
            for x in 0..width {
                let mut value = 0.0;
                for (ky, &wy) in kernel.iter().enumerate() {
                    let sy = reflect_101(2 * y as isize + ky as isize - 2, self.height);
                    for (kx, &wx) in kernel.iter().enumerate() {
                        let sx = reflect_101(2 * x as isize + kx as isize - 2, self.width);
                        value += wx * wy * self.get(sx, sy);
                    }
                }
                pixels[y * width + x] = (value / 256.0).round().clamp(0.0, 255.0) as u8;
            }
        }
        Self {
            width,
            height,
            pixels,
        }
    }
}

fn reflect_101(index: isize, length: usize) -> usize {
    let len = length as isize;
    if len == 1 {
        return 0;
    }
    let period = 2 * len - 2;
    let reflected = index.rem_euclid(period);
    if reflected < len {
        reflected as usize
    } else {
        (period - reflected) as usize
    }
}

fn build_pyramid(image: &OwnedGrayImage) -> Vec<OwnedGrayImage> {
    let mut pyramid = Vec::with_capacity(VisionTuning::LK_PYRAMID_LEVELS + 1);
    pyramid.push(image.clone());
    // OpenCV reduces maxLevel when the smallest image cannot contain the LK window.
    let minimum_parent = 2 * (VisionTuning::LK_WINDOW_SIZE / 2 + 2);
    while pyramid.len() <= VisionTuning::LK_PYRAMID_LEVELS {
        let current = pyramid.last().expect("base pyramid image");
        if current.width < minimum_parent || current.height < minimum_parent {
            break;
        }
        pyramid.push(current.downsample());
    }
    pyramid
}

/// Tracks one point through a coarse-to-fine image pyramid using forward-
/// additive Lucas-Kanade updates. Returns subpixel position and final RMS error.
fn track_one(
    previous: &[OwnedGrayImage],
    current: &[OwnedGrayImage],
    x: f64,
    y: f64,
) -> Option<(f64, f64, f64)> {
    let levels = previous.len().min(current.len());
    if levels == 0 {
        return None;
    }
    let radius = (VisionTuning::LK_WINDOW_SIZE / 2) as isize;
    let coarse = levels - 1;
    let coarse_scale = (1_usize << coarse) as f64;
    let mut next_x = x / coarse_scale;
    let mut next_y = y / coarse_scale;

    for level in (0..levels).rev() {
        let prev = &previous[level];
        let cur = &current[level];
        if level != coarse {
            next_x *= 2.0;
            next_y *= 2.0;
        }
        let scale = (1_usize << level) as f64;
        let prev_x = x / scale;
        let prev_y = y / scale;
        let (gx, gy) = prev.gradients();

        let mut a11 = 0.0;
        let mut a12 = 0.0;
        let mut a22 = 0.0;
        let mut samples = 0_usize;
        for oy in -radius..=radius {
            for ox in -radius..=radius {
                let px = prev_x + ox as f64;
                let py = prev_y + oy as f64;
                let ix = prev.sample_array(&gx, px, py)?;
                let iy = prev.sample_array(&gy, px, py)?;
                a11 += ix * ix;
                a12 += ix * iy;
                a22 += iy * iy;
                samples += 1;
            }
        }
        let determinant = a11 * a22 - a12 * a12;
        if determinant.abs() <= f64::EPSILON || samples == 0 {
            return None;
        }
        let min_eigenvalue =
            0.5 * (a11 + a22 - ((a11 - a22).powi(2) + 4.0 * a12 * a12).sqrt()) / samples as f64;
        if min_eigenvalue < 1e-4 {
            return None;
        }

        for _ in 0..30 {
            let mut b0 = 0.0;
            let mut b1 = 0.0;
            for oy in -radius..=radius {
                for ox in -radius..=radius {
                    let old = prev.sample(prev_x + ox as f64, prev_y + oy as f64)?;
                    let new = cur.sample(next_x + ox as f64, next_y + oy as f64)?;
                    let mismatch = old - new;
                    let ix = prev.sample_array(&gx, prev_x + ox as f64, prev_y + oy as f64)?;
                    let iy = prev.sample_array(&gy, prev_x + ox as f64, prev_y + oy as f64)?;
                    b0 += ix * mismatch;
                    b1 += iy * mismatch;
                }
            }
            let delta_x = (a22 * b0 - a12 * b1) / determinant;
            let delta_y = (-a12 * b0 + a11 * b1) / determinant;
            if !delta_x.is_finite() || !delta_y.is_finite() {
                return None;
            }
            next_x += delta_x;
            next_y += delta_y;
            if delta_x * delta_x + delta_y * delta_y < 0.01 * 0.01 {
                break;
            }
        }

        if level == 0 {
            if !(0.0..=(cur.width - 1) as f64).contains(&next_x)
                || !(0.0..=(cur.height - 1) as f64).contains(&next_y)
            {
                return None;
            }
            let mut squared_error = 0.0;
            for oy in -radius..=radius {
                for ox in -radius..=radius {
                    let old = prev.sample(prev_x + ox as f64, prev_y + oy as f64)?;
                    let new = cur.sample(next_x + ox as f64, next_y + oy as f64)?;
                    squared_error += (old - new).powi(2);
                }
            }
            return Some((next_x, next_y, (squared_error / samples as f64).sqrt()));
        }
    }
    None
}

/// Per-camera optical-flow tracker with age, success, reacquisition, and RANSAC
/// consistency state. All mutation stays on the caller's vision thread.
#[derive(Debug)]
pub struct OpticalFlowTracker<D: FeatureDetector = ShiTomasiDetector> {
    pub camera_id: CameraId,
    detector: D,
    next_id: i64,
    tracks: Vec<Track>,
    previous_gray: Option<OwnedGrayImage>,
    frames_since_detect: usize,
}

impl OpticalFlowTracker<ShiTomasiDetector> {
    pub fn new(camera_id: CameraId) -> Self {
        Self::with_detector(camera_id, ShiTomasiDetector)
    }
}

impl<D: FeatureDetector> OpticalFlowTracker<D> {
    pub fn with_detector(camera_id: CameraId, detector: D) -> Self {
        Self {
            camera_id,
            detector,
            next_id: 0,
            tracks: Vec::new(),
            previous_gray: None,
            frames_since_detect: usize::MAX,
        }
    }

    /// Advances tracking with one grayscale frame. Correspondences exclude new
    /// detections so artificial zero-motion pairs cannot bias RANSAC.
    pub fn process_frame(
        &mut self,
        gray: &[u8],
        width: usize,
        height: usize,
        stride: usize,
    ) -> Result<FrameResult, ImageError> {
        let gray = GrayImageView::new(gray, width, height, stride)?;
        let dimension_changed = self
            .previous_gray
            .as_ref()
            .is_some_and(|previous| previous.width != width || previous.height != height);
        if self.previous_gray.is_none() || dimension_changed || self.tracks.is_empty() {
            let full_replace = self.previous_gray.is_none() || dimension_changed;
            self.reacquire(gray, full_replace);
            self.previous_gray = Some(OwnedGrayImage::from_view(gray));
            return Ok(FrameResult {
                detections_this_frame: self.tracks.len(),
                ..FrameResult::default()
            });
        }

        let previous_image = self.previous_gray.as_ref().expect("checked previous frame");
        let current_image = OwnedGrayImage::from_view(gray);
        let previous_pyramid = build_pyramid(previous_image);
        let current_pyramid = build_pyramid(&current_image);

        let mut error_sum = 0.0;
        let mut error_count = 0_usize;
        let mut survivors = Vec::with_capacity(self.tracks.len());
        for mut track in self.tracks.drain(..) {
            let Some((nx, ny, error)) =
                track_one(&previous_pyramid, &current_pyramid, track.x, track.y)
            else {
                continue;
            };
            if error > VisionTuning::LK_MAX_ERROR_PX || !nx.is_finite() || !ny.is_finite() {
                continue;
            }
            track.prev_x = track.x;
            track.prev_y = track.y;
            track.x = nx;
            track.y = ny;
            track.age_frames += 1;
            track.successful_frames += 1;
            track.last_error_px = error;
            track.ema_error_px = if track.ema_error_px == 0.0 {
                error
            } else {
                0.8 * track.ema_error_px + 0.2 * error
            };
            track.is_new = false;
            error_sum += track.ema_error_px;
            error_count += 1;
            survivors.push(track);
        }
        self.tracks = survivors
            .into_iter()
            .filter(|track| {
                track.age_frames < VisionTuning::LK_MAX_FEATURE_AGE_FRAMES || track.is_static_inlier
            })
            .collect();

        self.frames_since_detect = self.frames_since_detect.saturating_add(1);
        let detections = if self.tracks.len() < VisionTuning::LK_MIN_TRACKS
            || self.frames_since_detect >= VisionTuning::LK_REACQUIRE_INTERVAL_FRAMES
        {
            self.reacquire(gray, false)
        } else {
            0
        };

        let tracked_count = self.tracks.len();
        let correspondence_count = self.tracks.iter().filter(|track| !track.is_new).count();
        let mut result = FrameResult {
            prev_xy: Vec::with_capacity(correspondence_count * 2),
            cur_xy: Vec::with_capacity(correspondence_count * 2),
            tracked_count,
            mean_error_px: if error_count > 0 {
                error_sum / error_count as f64
            } else {
                0.0
            },
            detections_this_frame: detections,
            track_indices: Vec::with_capacity(correspondence_count),
        };
        for (index, track) in self.tracks.iter().enumerate() {
            if track.is_new {
                continue;
            }
            result.track_indices.push(index);
            result
                .prev_xy
                .extend_from_slice(&[track.prev_x, track.prev_y]);
            result.cur_xy.extend_from_slice(&[track.x, track.y]);
        }
        self.previous_gray = Some(current_image);
        Ok(result)
    }

    /// `inlier_indices` index correspondence arrays; `track_indices` maps them
    /// back to track-list positions from the same `FrameResult`.
    pub fn apply_ransac_result(&mut self, inlier_indices: &[usize], track_indices: &[usize]) {
        let mut inliers = vec![false; self.tracks.len()];
        for &correspondence in inlier_indices {
            if let Some(&track_index) = track_indices.get(correspondence) {
                if let Some(inlier) = inliers.get_mut(track_index) {
                    *inlier = true;
                }
            }
        }
        for (track, is_inlier) in self.tracks.iter_mut().zip(inliers) {
            track.is_static_inlier = is_inlier;
            track.static_consistency =
                0.9 * track.static_consistency + 0.1 * if is_inlier { 1.0 } else { 0.0 };
        }
    }

    pub fn snapshot_features(&self, timestamp_nanos: i64) -> Vec<TrackedFeature> {
        self.tracks
            .iter()
            .map(|track| TrackedFeature {
                id: track.id,
                camera_id: self.camera_id,
                previous_pixel: PixelPoint::new(track.prev_x, track.prev_y),
                current_pixel: PixelPoint::new(track.x, track.y),
                age_frames: track.age_frames,
                successful_frames: track.successful_frames,
                tracking_error_px: track.ema_error_px,
                static_consistency: track.static_consistency,
                is_static_inlier: track.is_static_inlier,
                is_new: track.is_new,
                last_seen_timestamp_nanos: timestamp_nanos,
            })
            .collect()
    }

    pub fn mature_static_tracks(&self) -> Vec<Track> {
        self.tracks
            .iter()
            .filter(|track| {
                track.successful_frames >= VisionTuning::LK_MIN_SUCCESS_FRAMES
                    && track.is_static_inlier
            })
            .cloned()
            .collect()
    }

    pub fn is_stable(track: &Track) -> bool {
        track.age_frames >= VisionTuning::LANDMARK_MIN_AGE_FRAMES && track.static_consistency >= 0.6
    }

    pub fn tracks(&self) -> &[Track] {
        &self.tracks
    }

    pub fn reset(&mut self) {
        self.tracks.clear();
        self.frames_since_detect = usize::MAX;
        self.previous_gray = None;
        // Track IDs deliberately remain unique across resets.
    }

    fn reacquire(&mut self, gray: GrayImageView<'_>, full_replace: bool) -> usize {
        if full_replace {
            self.tracks.clear();
        }
        let Some(available) = VisionTuning::MAX_FEATURES.checked_sub(self.tracks.len()) else {
            self.frames_since_detect = 0;
            return 0;
        };
        if available == 0 {
            self.frames_since_detect = 0;
            return 0;
        }
        let existing: Vec<_> = self
            .tracks
            .iter()
            .map(|track| PixelPoint::new(track.x, track.y))
            .collect();
        let fresh = self.detector.detect(gray, &existing, available);
        let count = fresh.len();
        self.tracks.extend(fresh.into_iter().map(|point| {
            let id = self.next_id;
            self.next_id += 1;
            Track {
                id,
                x: point.x,
                y: point.y,
                prev_x: point.x,
                prev_y: point.y,
                is_new: true,
                ..Track::default()
            }
        }));
        self.frames_since_detect = 0;
        count
    }
}

/// Mutable track state, public for landmark association and adapter snapshots.
#[derive(Debug, Clone, PartialEq)]
pub struct Track {
    pub id: i64,
    pub x: f64,
    pub y: f64,
    pub prev_x: f64,
    pub prev_y: f64,
    pub age_frames: usize,
    pub successful_frames: usize,
    pub last_error_px: f64,
    pub ema_error_px: f64,
    pub static_consistency: f64,
    pub is_new: bool,
    pub is_static_inlier: bool,
}

impl Default for Track {
    fn default() -> Self {
        Self {
            id: 0,
            x: 0.0,
            y: 0.0,
            prev_x: 0.0,
            prev_y: 0.0,
            age_frames: 0,
            successful_frames: 0,
            last_error_px: 0.0,
            ema_error_px: 0.0,
            static_consistency: 0.5,
            is_new: false,
            is_static_inlier: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct FrameResult {
    /// Interleaved previous and current coordinates for tracked (not new) features.
    pub prev_xy: Vec<f64>,
    pub cur_xy: Vec<f64>,
    pub tracked_count: usize,
    pub mean_error_px: f64,
    pub detections_this_frame: usize,
    pub track_indices: Vec<usize>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn texture(width: usize, height: usize) -> Vec<u8> {
        (0..height)
            .flat_map(|y| {
                (0..width).map(move |x| {
                    let xf = x as f64;
                    let yf = y as f64;
                    (128.0
                        + 42.0 * (xf * 0.11 + yf * 0.017).sin()
                        + 34.0 * (yf * 0.13 - xf * 0.009).cos()
                        + 18.0 * ((xf + yf) * 0.071).sin())
                    .round()
                    .clamp(0.0, 255.0) as u8
                })
            })
            .collect()
    }

    fn shifted(source: &[u8], width: usize, height: usize, dx: isize, dy: isize) -> Vec<u8> {
        let mut output = vec![0_u8; source.len()];
        for y in 0..height {
            for x in 0..width {
                let sx = x as isize - dx;
                let sy = y as isize - dy;
                if sx >= 0 && sy >= 0 && sx < width as isize && sy < height as isize {
                    output[y * width + x] = source[sy as usize * width + sx as usize];
                }
            }
        }
        output
    }

    #[test]
    fn detector_returns_spaced_corners_and_ignores_flat_images() {
        let width = 48;
        let height = 48;
        let mut image = vec![0_u8; width * height];
        for y in 8..24 {
            for x in 8..24 {
                image[y * width + x] = 255;
            }
        }
        for y in 30..42 {
            for x in 30..42 {
                image[y * width + x] = 255;
            }
        }
        let view = GrayImageView::new(&image, width, height, width).unwrap();
        let points = ShiTomasiDetector.detect(view, &[], 20);
        assert!(points.len() >= 4);
        for (i, a) in points.iter().enumerate() {
            for b in &points[..i] {
                assert!((a.x - b.x).hypot(a.y - b.y) >= VisionTuning::DETECTION_MIN_DISTANCE_PX);
            }
        }
        let flat = vec![128_u8; width * height];
        assert!(
            ShiTomasiDetector
                .detect(
                    GrayImageView::new(&flat, width, height, width).unwrap(),
                    &[],
                    20
                )
                .is_empty()
        );
    }

    #[test]
    fn pyramidal_lk_recovers_subpixel_scene_translation() {
        let width = 96;
        let height = 80;
        let first = texture(width, height);
        let second = shifted(&first, width, height, 2, 1);
        let mut tracker = OpticalFlowTracker::new(CameraId::Up);
        let initial = tracker.process_frame(&first, width, height, width).unwrap();
        assert!(initial.detections_this_frame >= 12);
        let result = tracker
            .process_frame(&second, width, height, width)
            .unwrap();
        assert!(result.prev_xy.len() >= 24, "too few LK correspondences");
        let mut dx = Vec::new();
        let mut dy = Vec::new();
        for i in 0..result.prev_xy.len() / 2 {
            dx.push(result.cur_xy[2 * i] - result.prev_xy[2 * i]);
            dy.push(result.cur_xy[2 * i + 1] - result.prev_xy[2 * i + 1]);
        }
        dx.sort_by(f64::total_cmp);
        dy.sort_by(f64::total_cmp);
        assert!(
            (dx[dx.len() / 2] - 2.0).abs() < 0.2,
            "dx median {}",
            dx[dx.len() / 2]
        );
        assert!(
            (dy[dy.len() / 2] - 1.0).abs() < 0.2,
            "dy median {}",
            dy[dy.len() / 2]
        );
        assert_eq!(result.prev_xy.len(), result.cur_xy.len());
        assert_eq!(result.track_indices.len(), result.prev_xy.len() / 2);
    }

    #[test]
    fn ransac_classification_uses_correspondence_to_track_mapping() {
        let mut tracker = OpticalFlowTracker::new(CameraId::Front);
        tracker.tracks = (0..3)
            .map(|id| Track {
                id,
                ..Track::default()
            })
            .collect();
        tracker.apply_ransac_result(&[0], &[2]);
        assert!(!tracker.tracks[0].is_static_inlier);
        assert!(!tracker.tracks[1].is_static_inlier);
        assert!(tracker.tracks[2].is_static_inlier);
        assert!((tracker.tracks[2].static_consistency - 0.55).abs() < 1e-12);
    }

    #[test]
    fn fresh_features_do_not_create_fake_correspondences() {
        let width = 64;
        let height = 64;
        let image = texture(width, height);
        let mut tracker = OpticalFlowTracker::new(CameraId::Up);
        let result = tracker.process_frame(&image, width, height, width).unwrap();
        assert_eq!(result.tracked_count, 0);
        assert!(result.prev_xy.is_empty());
        assert!(tracker.tracks().iter().all(|track| track.is_new));
    }
}
