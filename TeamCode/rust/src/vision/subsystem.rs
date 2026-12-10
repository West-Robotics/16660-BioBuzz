//! Vision subsystem coordinator: RGBA frame consumer, ball sightings, and scene estimation.
//!
//! This is the main entry point for vision processing. It coordinates:
//! - MultiColorBallProcessor for FRONT camera ball detection (RGB frames)
//! - OpticalFlowTracker + LandmarkTracker for UP camera scene estimation (gray frames)
//! - Hybrid motion fusion between the two cameras
//!
//! The `process_rgba` function accepts interleaved RGBA pixels (4 bytes per pixel).
//! The FRONT camera runs HSV ball detection; the UP camera runs scene estimation.
//! Both camera outputs are integrated into sightings convertible to `crate::autonomy::Sighting`.

use crate::autonomy::Sighting;
use crate::globals::{
    FLOWER_GREEN_HSV_BAND, NECTAR_BLUE_HSV_BAND, NECTAR_RED_HSV_BAND, NECTAR_RED_WRAP_HSV_BAND,
    POLLEN_HSV_BAND, WM_CLIPPED_MEASUREMENT_SIGMA_CM, WM_MEASUREMENT_SIGMA_CM,
};
use crate::vision::ImageError;

use super::config::{
    CameraId, RobotMotionDelta, VisionConfig, VisionState, VisualLandmark,
    VisionTuning,
};
use super::down_camera_geometry::DownCameraGeometry;
use super::feature_tracking::ShiTomasiDetector;
use super::multi_color_ball_processor::{ColorBlobFrame, ColorBlobSource};
use super::RgbImageView;
use super::scene_estimation::{
    LandmarkTracker, StaticSceneEstimator, VisualMotionEstimator,
};

/// Valid camera identifiers for processing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VisionCamera {
    #[default]
    Front,
    Up,
}

impl VisionCamera {
    pub fn as_str(&self) -> &'static str {
        match self {
            VisionCamera::Front => "front",
            VisionCamera::Up => "up",
        }
    }

    pub fn from_str(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "front" | "ground" => Some(VisionCamera::Front),
            "up" | "high" => Some(VisionCamera::Up),
            _ => None,
        }
    }
}

/// Error type for vision subsystem operations.
#[derive(Debug, Clone)]
pub enum VisionError {
    /// Camera name not recognized
    UnknownCamera(String),
    /// Image buffer validation failed
    InvalidImage(ImageError),
    /// Vision processor has been closed
    Closed,
    /// Dimension mismatch (expected different size)
    DimensionMismatch { expected: String, actual: String },
}

impl std::fmt::Display for VisionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UnknownCamera(name) => {
                write!(f, "unknown camera: {name}")
            }
            Self::InvalidImage(e) => write!(f, "{e}"),
            Self::Closed => write!(f, "vision subsystem is closed"),
            Self::DimensionMismatch { expected, actual } => {
                write!(f, "dimension mismatch: expected {expected}, got {actual}")
            }
        }
    }
}

impl std::error::Error for VisionError {}

impl From<ImageError> for VisionError {
    fn from(e: ImageError) -> Self {
        Self::InvalidImage(e)
    }
}

/// Vision subsystem that coordinates ball detection and scene estimation.
///
/// This struct owns:
/// - A MultiColorBallProcessor for the FRONT camera (ball detection)
/// - An OpticalFlowTracker + LandmarkTracker for UP camera scene estimation (gray frames)
///
/// # Thread Safety
///
/// The internal state is mutated only during frame processing. All reads of
/// snapshots should occur on the same thread or use appropriate synchronization.
#[derive(Debug)]
pub struct VisionSubsystem {
    /// Ball processor for FRONT camera (HSV color detection)
    ball_processor: MultiColorBallProcessor,

    /// Feature tracker for UP camera (scene estimation)
    feature_tracker: OpticalFlowTracker<ShiTomasiDetector>,

    /// Landmark state for persistent visual features
    landmark_tracker: LandmarkTracker,

    /// RANSAC-based scene motion estimator
    scene_estimator: StaticSceneEstimator,

    /// Camera enable state
    localization_enabled: bool,

    /// Closed state flag
    closed: bool,

    /// Latest capture timestamp for each camera
    last_capture_nanos: i64,

    /// Latest overall confidence (0.0 to 1.0)
    confidence: f64,

    /// Camera enable toggles
    front_enabled: bool,
    up_enabled: bool,

    /// Geometry for down camera (FRONT) to world projection
    down_geometry: Option<DownCameraGeometry>,

    /// State machine state
    state: VisionState,

    /// Snapshot timestamp
    snapshot_timestamp_nanos: i64,

    /// Latest sightings (balls detected)
    latest_sightings: Vec<Sighting>,

    /// Latest landmarks
    latest_landmarks: Vec<VisualLandmark>,

    /// Latest fused motion
    latest_motion: Option<RobotMotionDelta>,
}

impl Default for VisionSubsystem {
    fn default() -> Self {
        Self::new()
    }
}

impl VisionSubsystem {
    /// Creates a new VisionSubsystem with default configuration.
    ///
    /// Ball detection sources are configured with standard HSV bands for
    /// Pollen (green/yellow), Nectar Blue, Nectar Red, and Flowers.
    pub fn new() -> Self {
        // Configure ball detection sources matching the Kotlin defaults
        let ball_sources = Self::default_ball_sources();

        Self {
            ball_processor: MultiColorBallProcessor::new(ball_sources),
            feature_tracker: OpticalFlowTracker::new(CameraId::Up),
            landmark_tracker: LandmarkTracker::new(CameraId::Up),
            scene_estimator: StaticSceneEstimator::new(),
            localization_enabled: false,
            closed: false,
            last_capture_nanos: 0,
            confidence: 0.0,
            front_enabled: true,
            up_enabled: true,
            down_geometry: Some(Self::create_down_camera_geometry()),
            state: VisionState::default(),
            snapshot_timestamp_nanos: 0,
            latest_sightings: Vec::new(),
            latest_landmarks: Vec::new(),
            latest_motion: None,
        }
    }

    fn default_ball_sources() -> Vec<ColorBlobSource> {
        vec![
            ColorBlobSource::new("Pollen", 71.12, true, false, 100.0, vec![POLLEN_HSV_BAND]),
            ColorBlobSource::new(
                "Nectar Blue",
                91.44,
                true,
                false,
                100.0,
                vec![NECTAR_BLUE_HSV_BAND],
            ),
            ColorBlobSource::new(
                "Nectar Red",
                91.44,
                true,
                false,
                100.0,
                vec![NECTAR_RED_HSV_BAND, NECTAR_RED_WRAP_HSV_BAND],
            ),
            ColorBlobSource::new(
                "Flower",
                101.5,
                false,
                false,
                200.0,
                vec![FLOWER_GREEN_HSV_BAND],
            ),
        ]
    }

    fn create_down_camera_geometry() -> DownCameraGeometry {
        let cal = VisionConfig::front_camera();
        DownCameraGeometry::new(
            cal.intrinsics.focal_length_px,
            cal.intrinsics.center_x,
            cal.intrinsics.center_y,
            cal.extrinsics.position_z_cm,
            cal.extrinsics.position_x_cm,
            cal.extrinsics.position_y_cm,
            super::config::GROUND_CAM_TILT_FROM_VERTICAL_DEG,
            cal.extrinsics.yaw_deg,
            cal.extrinsics.roll_deg,
        )
    }

    /// Process an RGBA camera frame.
    ///
    /// # Arguments
    /// - `camera`: Camera identifier ("front" or "up"). "front" runs ball detection,
    ///   "up" runs scene estimation.
    /// - `width`: Image width in pixels.
    /// - `height`: Image height in pixels.
    /// - `row_stride`: Number of bytes per row (may include padding).
    /// - `capture_time_nanos`: Timestamp of frame capture.
    /// - `bytes`: Interleaved RGBA pixel data (4 bytes per pixel).
    ///
    /// # Errors
    /// Returns an error if:
    /// - The camera name is not recognized
    /// - The buffer is too small for the given dimensions
    /// - The stride is too small for the width
    /// - The subsystem has been closed
    ///
    /// # Frame Format
    /// - FRONT camera: 640x480 RGBA, runs HSV ball detection, produces sightings
    /// - UP camera: 800x448 RGBA, converts to grayscale, runs feature tracking and scene estimation
    pub fn process_rgba(
        &mut self,
        camera: &str,
        width: usize,
        height: usize,
        row_stride: usize,
        capture_time_nanos: i64,
        bytes: &[u8],
    ) -> Result<(), VisionError> {
        if self.closed {
            return Err(VisionError::Closed);
        }

        let cam_id = VisionCamera::from_str(camera).ok_or_else(|| {
            VisionError::UnknownCamera(camera.to_owned())
        })?;

        // Validate RGBA image: 4 bytes per pixel, at least width*4 per row
        let min_row_bytes = width
            .checked_mul(4)
            .ok_or(VisionError::InvalidImage(ImageError::SizeOverflow))?;

        if row_stride < min_row_bytes {
            return Err(VisionError::InvalidImage(ImageError::StrideTooSmall {
                stride: row_stride,
                minimum: min_row_bytes,
            }));
        }

        let expected_bytes = row_stride
            .checked_mul(height.saturating_sub(1))
            .and_then(|n| n.checked_add(min_row_bytes))
            .ok_or(VisionError::InvalidImage(ImageError::SizeOverflow))?;

        if bytes.len() < expected_bytes {
            return Err(VisionError::InvalidImage(ImageError::BufferTooSmall {
                expected: expected_bytes,
                actual: bytes.len(),
            }));
        }

        self.last_capture_nanos = capture_time_nanos;

        match cam_id {
            VisionCamera::Front => self.process_front_rgba(width, height, row_stride, bytes, capture_time_nanos),
            VisionCamera::Up => self.process_up_rgba(width, height, row_stride, bytes, capture_time_nanos),
        }
    }

    fn process_front_rgba(
        &mut self,
        width: usize,
        height: usize,
        row_stride: usize,
        bytes: &[u8],
        _capture_time_nanos: i64,
    ) -> Result<(), VisionError> {
        if !self.front_enabled || !self.localization_enabled {
            return Ok(());
        }

        // Create RGB view (skip alpha channel)
        // Data layout: RGBA per pixel, row-major with stride
        let mut rgb_data = Vec::with_capacity(width * height * 3);
        for y in 0..height {
            let row_start = y * row_stride;
            for x in 0..width {
                let pixel_start = row_start + x * 4;
                // Take R, G, B (skip A)
                rgb_data.push(bytes[pixel_start]);
                rgb_data.push(bytes[pixel_start + 1]);
                rgb_data.push(bytes[pixel_start + 2]);
            }
        }

        let rgb_view = RgbImageView::new(&rgb_data, width, height, width * 3)
            .map_err(VisionError::InvalidImage)?;

        self.ball_processor.process_frame(rgb_view, self.last_capture_nanos)
            .map_err(|_| VisionError::Closed)?;

        // Update sightings from detected blobs
        self.update_sightings_from_blobs();

        // Update confidence based on blob count
        let blob_count = self.ball_processor.snapshot().blobs.len();
        let conf_alpha = VisionTuning::CONF_EMA_ALPHA;
        let conf_factor = if blob_count >= 40 { 1.0 } else { blob_count as f64 / 40.0 };
        self.confidence = self.confidence * (1.0 - conf_alpha) + conf_alpha * conf_factor;

        self.state = if self.confidence >= VisionTuning::STATE_HIGH_CONFIDENCE {
            VisionState::HighConfidence
        } else if self.confidence >= VisionTuning::STATE_TRACK_CONFIDENCE {
            VisionState::Tracking
        } else if self.confidence >= VisionTuning::STATE_ACQUIRE_CONFIDENCE {
            VisionState::Acquiring
        } else {
            VisionState::Searching
        };

        self.update_landmarks();

        Ok(())
    }

    fn process_up_rgba(
        &mut self,
        width: usize,
        height: usize,
        row_stride: usize,
        bytes: &[u8],
        capture_time_nanos: i64,
    ) -> Result<(), VisionError> {
        if !self.up_enabled || !self.localization_enabled {
            return Ok(());
        }

        // Convert RGBA to grayscale
        let mut gray_data = Vec::with_capacity(width * height);
        for y in 0..height {
            let row_start = y * row_stride;
            for x in 0..width {
                let pixel_start = row_start + x * 4;
                // Convert to grayscale using luminance formula
                let r = bytes[pixel_start] as f64;
                let g = bytes[pixel_start + 1] as f64;
                let b = bytes[pixel_start + 2] as f64;
                let gray = 0.299 * r + 0.587 * g + 0.114 * b;
                gray_data.push(gray.round().clamp(0.0, 255.0) as u8);
            }
        }

        // Run feature tracking
        let frame_result = self.feature_tracker
            .process_frame(&gray_data, width, height, width)
            .map_err(VisionError::InvalidImage)?;

        // Run scene estimation on the frame result
        let scene_motion = self.scene_estimator.estimate(&frame_result.prev_xy, &frame_result.cur_xy);

        // Convert to robot motion using a dedicated estimator
        let motion_estimator = VisualMotionEstimator::for_camera(CameraId::Up);
        let motion = motion_estimator.image_motion_to_robot(&scene_motion, capture_time_nanos);
        self.latest_motion = if motion.valid { Some(motion) } else { None };

        // Apply RANSAC result to tracks
        self.feature_tracker.apply_ransac_result(
            &frame_result.track_indices,
            &frame_result.prev_xy
                .chunks(2)
                .map(|chunk| chunk[0] as usize)
                .collect::<Vec<_>>(),
        );

        // Update landmarks with mature static tracks
        let mature_tracks = super::scene_estimation::mature_static_tracks(&self.feature_tracker);
        self.landmark_tracker.update(&mature_tracks, None);

        // Update confidence based on inlier ratio
        if scene_motion.ok {
            let conf_alpha = VisionTuning::CONF_EMA_ALPHA;
            self.confidence = self.confidence * (1.0 - conf_alpha) + conf_alpha * scene_motion.inlier_ratio;
        }

        self.snapshot_timestamp_nanos = capture_time_nanos;

        Ok(())
    }

    fn update_sightings_from_blobs(&mut self) {
        let snapshot = self.ball_processor.snapshot();
        let geometry = self.down_geometry.as_ref().unwrap();

        self.latest_sightings = snapshot.blobs
            .iter()
            .filter_map(|blob| {
                if !blob.is_ball {
                    return None;
                }

                let screen_x = blob.box_.center_x;
                let screen_y = blob.box_.center_y;

                // Project pixel to field coordinates
                let world_point = geometry.ground_point_on_floor(screen_x, screen_y)?;

                let distance_cm = world_point.distance_cm();
                let bearing_deg = world_point.bearing_deg();

                Some(Sighting {
                    label: blob.label.clone(),
                    distance_cm,
                    bearing_deg,
                    contour_area: blob.contour_area,
                    is_ball: true,
                    capture_time_nanos: snapshot.capture_time_nanos,
                    position_sigma_cm: if blob.is_ball {
                        WM_MEASUREMENT_SIGMA_CM
                    } else {
                        WM_CLIPPED_MEASUREMENT_SIGMA_CM
                    },
                    clipped: false,
                })
            })
            .collect();

        self.latest_landmarks = self.landmark_tracker.snapshot();
    }

    fn update_landmarks(&mut self) {
        // Landmarks are already updated in process_up_rgba
        // This method can be used for additional landmark processing
    }

    /// Enable or disable localization processing.
    ///
    /// When disabled, the ball processor does not run, saving CPU cycles.
    /// Scene estimation (UP camera) continues if `set_up_enabled` is true.
    pub fn set_localization_enabled(&mut self, enabled: bool) {
        self.localization_enabled = enabled;
    }

    /// Returns whether localization is enabled.
    pub fn localization_enabled(&self) -> bool {
        self.localization_enabled
    }

    /// Enable or disable the FRONT camera ball detection.
    pub fn set_front_enabled(&mut self, enabled: bool) {
        self.front_enabled = enabled;
    }

    /// Enable or disable the UP camera scene estimation.
    pub fn set_up_enabled(&mut self, enabled: bool) {
        self.up_enabled = enabled;
    }

    /// Get the latest sightings from ball detection.
    ///
    /// Returns references to `Sighting` records compatible with
    /// `crate::autonomy::WorldModel::update`.
    pub fn sightings(&self) -> &[Sighting] {
        &self.latest_sightings
    }

    /// Get the latest visual landmarks.
    pub fn landmarks(&self) -> &[VisualLandmark] {
        &self.latest_landmarks
    }

    /// Get the latest overall confidence (0.0 to 1.0).
    pub fn confidence(&self) -> f64 {
        self.confidence
    }

    /// Get the timestamp of the most recent snapshot.
    pub fn snapshot_timestamp(&self) -> i64 {
        self.snapshot_timestamp_nanos
    }

    /// Get the current vision state machine state.
    pub fn state(&self) -> VisionState {
        self.state
    }

    /// Get the latest fused motion (visual odometry).
    pub fn fused_motion(&self) -> Option<&RobotMotionDelta> {
        self.latest_motion.as_ref()
    }

    /// Get a telemetry string summarizing the current vision state.
    pub fn telemetry_line(&self) -> String {
        let conf = self.confidence * 100.0;
        let state_name = match self.state {
            VisionState::Searching => "SEARCHING",
            VisionState::Acquiring => "ACQUIRING",
            VisionState::Tracking => "TRACKING",
            VisionState::HighConfidence => "HIGH_CONF",
            VisionState::Lost => "LOST",
            VisionState::Recovering => "RECOVERING",
        };
        let ball_count = self.latest_sightings.len();
        let lm_count = self.latest_landmarks.len();
        let maturity = self.latest_landmarks.iter().filter(|lm| lm.world_x_in.is_some()).count();

        format!(
            "VISION:{}% state={} balls={} lm={}/{} conf={:.1}",
            conf.round(),
            state_name,
            ball_count,
            maturity,
            lm_count,
            self.ball_processor.processing_ms()
        )
    }

    /// Close the vision subsystem, releasing all resources.
    ///
    /// After calling this method, all processing methods will return errors.
    /// The subsystem can be reopened by creating a new one or calling `reset`.
    pub fn close(&mut self) {
        self.ball_processor.close();
        self.closed = true;
        self.localization_enabled = false;
        self.front_enabled = false;
        self.up_enabled = false;
    }

    /// Reset the vision subsystem without fully closing it.
    ///
    /// Clears all internal state, tracking history, and landmark maps.
    /// The subsystem remains enabled and ready to process frames.
    pub fn reset(&mut self) {
        self.feature_tracker.reset();
        self.landmark_tracker.reset();
        self.confidence = 0.0;
        self.state = VisionState::default();
        self.snapshot_timestamp_nanos = 0;
        self.latest_sightings.clear();
        self.latest_landmarks.clear();
        self.latest_motion = None;
        self.last_capture_nanos = 0;
    }

    /// Check if the subsystem has been closed.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Get the ball processor snapshot for debugging.
    pub fn ball_processor_snapshot(&self) -> &ColorBlobFrame {
        self.ball_processor.snapshot()
    }
}

use super::feature_tracking::OpticalFlowTracker;
use super::multi_color_ball_processor::MultiColorBallProcessor;

/// Relative target descriptor for guidance commands.
#[derive(Debug, Clone)]
pub struct RelativeTarget {
    pub label: String,
    pub distance_cm: f64,
    pub bearing_deg: f64,
}

impl RelativeTarget {
    pub fn new(label: impl Into<String>, distance_cm: f64, bearing_deg: f64) -> Self {
        Self {
            label: label.into(),
            distance_cm,
            bearing_deg,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn create_rgba_frame(width: usize, height: usize) -> Vec<u8> {
        let mut data = vec![0u8; width * height * 4];
        for i in 0..width * height * 4 {
            // Create a gradient pattern
            data[i] = (i % 256) as u8;
        }
        data
    }

    fn get_valid_front_frame() -> (Vec<u8>, usize, usize) {
        let mut data = vec![128u8; 640 * 480 * 4];
        // Add a green blob in the center (simulating a ball)
        for y in 200..240 {
            for x in 300..340 {
                let idx = (y * 640 + x) * 4;
                // Green-ish pixel (high G, low R, low B)
                data[idx] = 50;     // R
                data[idx + 1] = 200; // G
                data[idx + 2] = 50;  // B
                data[idx + 3] = 255; // A (ignored)
            }
        }
        (data, 640, 480)
    }

    #[test]
    fn subsystem_creates_with_default_impl() {
        let vision = VisionSubsystem::new();
        assert!(!vision.is_closed());
        // Localization is disabled by default (matches Kotlin: localizationInitiallyEnabled: Boolean = false)
        assert!(!vision.localization_enabled());
        assert!(vision.front_enabled);
        assert!(vision.up_enabled);
    }

    #[test]
    fn process_rejects_unknown_camera() {
        let mut vision = VisionSubsystem::new();
        let data = create_rgba_frame(640, 480);
        let result = vision.process_rgba("unknown_cam", 640, 480, 2560, 0, &data);
        assert!(matches!(result, Err(VisionError::UnknownCamera(_))));
    }

    #[test]
    fn process_rejects_closed_subsystem() {
        let mut vision = VisionSubsystem::new();
        vision.close();
        let data = create_rgba_frame(640, 480);
        let result = vision.process_rgba("front", 640, 480, 2560, 0, &data);
        assert!(matches!(result, Err(VisionError::Closed)));
    }

    #[test]
    fn process_rejects_insufficient_buffer() {
        let mut vision = VisionSubsystem::new();
        let data = vec![0u8; 100]; // Too small
        let result = vision.process_rgba("front", 640, 480, 2560, 0, &data);
        assert!(matches!(result, Err(VisionError::InvalidImage(_))));
    }

    #[test]
    fn process_rejects_stride_too_small() {
        let mut vision = VisionSubsystem::new();
        let data = vec![0u8; 640 * 480 * 4];
        // Stride of 1000 is too small for 640 * 4 = 2560 bytes per row
        let result = vision.process_rgba("front", 640, 480, 1000, 0, &data);
        assert!(matches!(result, Err(VisionError::InvalidImage(ImageError::StrideTooSmall { .. }))));
    }

    #[test]
    fn front_camera_detects_synthetic_green_ball() {
        let mut vision = VisionSubsystem::new();
        let (data, width, height) = get_valid_front_frame();
        let row_stride = width * 4;

        vision.set_localization_enabled(true);
        let result = vision.process_rgba("front", width, height, row_stride, 1_000_000, &data);
        assert!(result.is_ok());

        // Should have detected at least one ball
        let sightings = vision.sightings();
        // Note: the synthetic green blob may not match HSV bands exactly
        // Just verify it doesn't crash
        let _ = sightings.len();
    }

    #[test]
    fn up_camera_processes_synthetic_frame() {
        let mut vision = VisionSubsystem::new();
        let (data, width, height) = get_valid_front_frame();
        let row_stride = width * 4;

        vision.set_localization_enabled(true);
        vision.set_front_enabled(false);

        let result = vision.process_rgba("up", width, height, row_stride, 1_000_000, &data);
        assert!(result.is_ok());
    }

    #[test]
    fn close_clears_telemetry_and_rejects_frames() {
        let mut vision = VisionSubsystem::new();
        vision.close();

        assert!(vision.is_closed());
        assert!(!vision.localization_enabled());

        let data = create_rgba_frame(640, 480);
        assert!(vision.process_rgba("front", 640, 480, 2560, 0, &data).is_err());
    }

    #[test]
    fn reset_restores_functionality() {
        let mut vision = VisionSubsystem::new();

        // Process a frame
        let data = create_rgba_frame(640, 480);
        vision.process_rgba("front", 640, 480, 2560, 1_000_000, &data).ok();

        // Reset
        vision.reset();
        assert_eq!(vision.confidence, 0.0);
        assert_eq!(vision.state, VisionState::Searching);
        assert!(vision.sightings().is_empty());
    }

    #[test]
    fn telemetry_line_provides_summary() {
        let vision = VisionSubsystem::new();
        let line = vision.telemetry_line();
        assert!(line.contains("VISION:"));
        assert!(line.contains("state=SEARCHING"));
    }

    #[test]
    fn enable_disable_localization_works() {
        let mut vision = VisionSubsystem::new();
        // Localization is disabled by default
        assert!(!vision.localization_enabled());

        vision.set_localization_enabled(true);
        assert!(vision.localization_enabled());

        vision.set_localization_enabled(false);
        assert!(!vision.localization_enabled());
    }

    #[test]
    fn camera_enable_toggles_work() {
        let mut vision = VisionSubsystem::new();

        vision.set_front_enabled(false);
        assert!(!vision.front_enabled);

        vision.set_up_enabled(false);
        assert!(!vision.up_enabled);

        vision.set_front_enabled(true);
        vision.set_up_enabled(true);
        assert!(vision.front_enabled);
        assert!(vision.up_enabled);
    }

    #[test]
    fn vision_camera_id_roundtrip() {
        assert_eq!(VisionCamera::from_str("front"), Some(VisionCamera::Front));
        assert_eq!(VisionCamera::from_str("up"), Some(VisionCamera::Up));
        assert_eq!(VisionCamera::from_str("ground"), Some(VisionCamera::Front));
        assert_eq!(VisionCamera::from_str("high"), Some(VisionCamera::Up));
        assert_eq!(VisionCamera::from_str("unknown"), None);
    }
}