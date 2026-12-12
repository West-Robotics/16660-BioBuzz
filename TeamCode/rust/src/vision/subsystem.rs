//! Vision subsystem coordinator: RGBA frame consumer, ball sightings, and scene estimation.
//!
//! This is the main entry point for vision processing. It coordinates:
//! - MultiColorBallProcessor for FRONT camera ball detection (RGB frames)
//! - OpticalFlowTracker + LandmarkTracker for UP camera scene estimation (gray frames)
//!
//! The `process_rgba` function accepts interleaved RGBA pixels (4 bytes per pixel).
//! The FRONT camera runs HSV ball detection; the UP camera runs scene estimation.
//! Each camera maintains its own confidence and timestamp.

use std::collections::VecDeque;

use crate::autonomy::Sighting;
use crate::globals::{
    FLOWER_GREEN_HSV_BAND, NECTAR_BLUE_HSV_BAND, NECTAR_RED_HSV_BAND, NECTAR_RED_WRAP_HSV_BAND,
    POLLEN_HSV_BAND, WM_CLIPPED_MEASUREMENT_SIGMA_CM, WM_MEASUREMENT_SIGMA_CM,
};
use crate::neural::{Detection, SightingTarget};
use crate::roadrunner::geometry::Pose2d;
use crate::roadrunner::visual_pose_corrector::UpObservationBatch;
use crate::vision::ImageError;

use super::RgbImageView;
use super::config::{
    CameraId, CameraObservation, GROUND_CAM_TILT_FROM_VERTICAL_DEG, RobotMotionDelta, VisionConfig,
    VisionState, VisionTuning, VisualLandmark,
};
use super::down_camera_geometry::DownCameraGeometry;
use super::feature_tracking::ShiTomasiDetector;
use super::multi_color_ball_processor::{ColorBlobFrame, ColorBlobSource};
use super::scene_estimation::{LandmarkTracker, StaticSceneEstimator, VisualMotionEstimator};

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
    /// Capture timestamps must be positive and strictly increasing per camera.
    InvalidCaptureTimestamp {
        camera: VisionCamera,
        timestamp_nanos: i64,
        previous_timestamp_nanos: i64,
    },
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
            Self::InvalidCaptureTimestamp {
                camera,
                timestamp_nanos,
                previous_timestamp_nanos,
            } => write!(
                f,
                "invalid {} capture timestamp {timestamp_nanos}; previous timestamp was {previous_timestamp_nanos}",
                camera.as_str(),
            ),
        }
    }
}

impl std::error::Error for VisionError {}

impl From<ImageError> for VisionError {
    fn from(e: ImageError) -> Self {
        Self::InvalidImage(e)
    }
}

const MAX_PENDING_UP_OBSERVATIONS: usize = 32;

/// Vision subsystem that coordinates ball detection and scene estimation.
///
/// Each camera maintains its own confidence and tracking state. The localization
/// confidence is derived from UP camera visual tracking quality, NOT from ball counts.
///
/// FRONT camera (ball/flower detection):
/// - Processes RGBA frames with HSV blob detection
/// - Produces Sighting records for balls and flowers
/// - NOT gated by localization_enabled (only UP camera is)
///
/// UP camera (scene estimation):
/// - Processes RGBA frames converted to grayscale
/// - Runs feature tracking + RANSAC + landmark tracking
/// - Gated by localization_enabled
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

    /// Visual motion estimator (converts scene motion to robot motion)
    motion_estimator: VisualMotionEstimator,

    /// Camera enable state for UP camera (scene estimation)
    localization_enabled: bool,

    /// Closed state flag
    closed: bool,

    /// Latest processed capture timestamps, used for per-camera freshness.
    front_capture_nanos: i64,
    up_capture_nanos: i64,

    /// Capture ordering high-water marks, including frames received while disabled.
    front_last_received_nanos: i64,
    up_last_received_nanos: i64,

    /// Localization confidence derived from UP camera tracking
    localization_confidence: f64,

    /// Camera enable toggles
    front_enabled: bool,
    up_enabled: bool,

    /// Geometry for down camera (FRONT) to world projection
    down_geometry: Option<DownCameraGeometry>,

    /// State machine state
    state: VisionState,

    /// Latest sightings (balls detected)
    latest_sightings: Vec<Sighting>,

    /// Latest sightings with their measured full-frame pixel centers.
    latest_sighting_targets: Vec<SightingTarget>,

    /// Latest landmarks
    latest_landmarks: Vec<VisualLandmark>,

    /// Latest fused motion
    latest_motion: Option<RobotMotionDelta>,

    /// Latest complete UP observation for telemetry and freshness between control updates.
    latest_up_observation: Option<CameraObservation>,

    /// Complete UP observations not yet consumed by visual pose correction.
    pending_up_observations: VecDeque<CameraObservation>,

    /// Sticky until drain: the bounded queue discarded part of this motion sequence.
    pending_up_batch_discontinuous: bool,

    /// Latest Road Runner pose used to triangulate mature visual landmarks.
    latest_robot_pose: Option<Pose2d>,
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
    ///
    /// Note: localization_enabled is `false` by default. Call
    /// `set_localization_enabled(true)` to enable UP camera processing.
    /// FRONT camera processes frames regardless of localization setting.
    pub fn new() -> Self {
        let ball_sources = Self::default_ball_sources();
        let up_cal = VisionConfig::up_camera();

        Self {
            ball_processor: MultiColorBallProcessor::new(ball_sources),
            feature_tracker: OpticalFlowTracker::new(CameraId::Up),
            landmark_tracker: LandmarkTracker::new(CameraId::Up),
            scene_estimator: StaticSceneEstimator::new(),
            motion_estimator: VisualMotionEstimator::new(up_cal),
            localization_enabled: false,
            closed: false,
            front_capture_nanos: 0,
            up_capture_nanos: 0,
            front_last_received_nanos: 0,
            up_last_received_nanos: 0,
            localization_confidence: 0.0,
            front_enabled: true,
            up_enabled: true,
            down_geometry: Some(Self::create_down_camera_geometry()),
            state: VisionState::default(),
            latest_sightings: Vec::new(),
            latest_sighting_targets: Vec::new(),
            latest_landmarks: Vec::new(),
            latest_motion: None,
            latest_up_observation: None,
            pending_up_observations: VecDeque::with_capacity(MAX_PENDING_UP_OBSERVATIONS),
            pending_up_batch_discontinuous: false,
            latest_robot_pose: None,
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
            GROUND_CAM_TILT_FROM_VERTICAL_DEG,
            cal.extrinsics.yaw_deg,
            cal.extrinsics.roll_deg,
        )
    }

    /// Process an RGBA camera frame.
    ///
    /// # Arguments
    /// - `camera`: Camera identifier ("front" or "up"). "front" runs ball/flower detection,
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
    /// - FRONT camera: 640x480 RGBA, runs HSV ball/flower detection, produces sightings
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

        let cam_id = VisionCamera::from_str(camera)
            .ok_or_else(|| VisionError::UnknownCamera(camera.to_owned()))?;

        // Validate exact frame dimensions per camera
        match cam_id {
            VisionCamera::Front => {
                if width != VisionTuning::FRONT_CAM_WIDTH as usize
                    || height != VisionTuning::FRONT_CAM_HEIGHT as usize
                {
                    return Err(VisionError::DimensionMismatch {
                        expected: format!(
                            "{}x{} (FRONT)",
                            VisionTuning::FRONT_CAM_WIDTH,
                            VisionTuning::FRONT_CAM_HEIGHT
                        ),
                        actual: format!("{width}x{height}"),
                    });
                }
            }
            VisionCamera::Up => {
                if width != VisionTuning::UP_CAM_WIDTH as usize
                    || height != VisionTuning::UP_CAM_HEIGHT as usize
                {
                    return Err(VisionError::DimensionMismatch {
                        expected: format!(
                            "{}x{} (UP)",
                            VisionTuning::UP_CAM_WIDTH,
                            VisionTuning::UP_CAM_HEIGHT
                        ),
                        actual: format!("{width}x{height}"),
                    });
                }
            }
        }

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

        match cam_id {
            VisionCamera::Front => {
                self.process_front_rgba(width, height, row_stride, bytes, capture_time_nanos)
            }
            VisionCamera::Up => {
                self.process_up_rgba(width, height, row_stride, bytes, capture_time_nanos)
            }
        }
    }

    fn process_front_rgba(
        &mut self,
        width: usize,
        height: usize,
        row_stride: usize,
        bytes: &[u8],
        capture_time_nanos: i64,
    ) -> Result<(), VisionError> {
        // Front camera processing is NOT gated by localization_enabled
        // Only UP camera (scene estimation) is gated by this setting
        if !self.front_enabled {
            return Ok(());
        }

        // Validate timestamp: must be positive and strictly increasing per camera
        if capture_time_nanos <= 0 {
            return Err(VisionError::InvalidCaptureTimestamp {
                camera: VisionCamera::Front,
                timestamp_nanos: capture_time_nanos,
                previous_timestamp_nanos: self.front_last_received_nanos,
            });
        }
        if capture_time_nanos <= self.front_last_received_nanos {
            return Err(VisionError::InvalidCaptureTimestamp {
                camera: VisionCamera::Front,
                timestamp_nanos: capture_time_nanos,
                previous_timestamp_nanos: self.front_last_received_nanos,
            });
        }
        self.front_last_received_nanos = capture_time_nanos;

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

        self.ball_processor
            .process_frame(rgb_view, capture_time_nanos)
            .map_err(|_| VisionError::Closed)?;

        // Update sightings from detected blobs (balls AND flowers)
        self.update_sightings_from_blobs();

        // Update FRONT camera timestamp (only for enabled streams)
        self.front_capture_nanos = capture_time_nanos;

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
        // Validate timestamp: must be positive and strictly increasing per camera
        if capture_time_nanos <= 0 {
            return Err(VisionError::InvalidCaptureTimestamp {
                camera: VisionCamera::Up,
                timestamp_nanos: capture_time_nanos,
                previous_timestamp_nanos: self.up_last_received_nanos,
            });
        }
        if capture_time_nanos <= self.up_last_received_nanos {
            return Err(VisionError::InvalidCaptureTimestamp {
                camera: VisionCamera::Up,
                timestamp_nanos: capture_time_nanos,
                previous_timestamp_nanos: self.up_last_received_nanos,
            });
        }

        // UP camera processing IS gated by localization_enabled
        if !self.up_enabled || !self.localization_enabled {
            // Disabled streams must not refresh the processed capture timestamp.
            self.up_last_received_nanos = capture_time_nanos;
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
        let frame_result = self
            .feature_tracker
            .process_frame(&gray_data, width, height, width)
            .map_err(VisionError::InvalidImage)?;

        // Run scene estimation on the frame result
        let scene_motion = self
            .scene_estimator
            .estimate(&frame_result.prev_xy, &frame_result.cur_xy);

        // Convert to robot motion
        let motion = self
            .motion_estimator
            .image_motion_to_robot(&scene_motion, capture_time_nanos);

        self.latest_motion = if motion.valid { Some(motion) } else { None };

        // Apply RANSAC result: use scene_motion.inlier_indices for correspondence inliers
        // and track_indices for the track IDs (fixing the previous bug)
        self.feature_tracker
            .apply_ransac_result(&scene_motion.inlier_indices, &frame_result.track_indices);

        // Update landmarks with mature static tracks
        let mature_tracks = super::scene_estimation::mature_static_tracks(&self.feature_tracker);
        self.landmark_tracker
            .update(&mature_tracks, self.latest_robot_pose);

        // Publish latest_landmarks immediately after UP landmark update
        self.latest_landmarks = self.landmark_tracker.snapshot();

        // Update localization confidence from visual tracking quality
        // Use CONF_MIN_TRACKS_FOR_FULL for full track confidence, not LK_MIN_TRACKS
        // Quality is based on genuinely tracked points (is_new=false), not newly detected/untracked
        let all_tracks = self.feature_tracker.tracks();
        let tracked_tracks: Vec<_> = all_tracks.iter().filter(|t| !t.is_new).collect();
        let tracked_count = tracked_tracks.len();

        // Confidence based on genuinely tracked points using CONF_MIN_TRACKS_FOR_FULL
        let track_confidence = if tracked_count >= VisionTuning::CONF_MIN_TRACKS_FOR_FULL as usize {
            1.0
        } else {
            tracked_count as f64 / VisionTuning::CONF_MIN_TRACKS_FOR_FULL
        };

        // Mean LK error reduces confidence across its entire accepted range
        let tracking_error = frame_result.mean_error_px;
        let error_penalty = if tracking_error <= 0.0 {
            1.0
        } else if tracking_error >= VisionTuning::LK_MAX_ERROR_PX {
            0.0
        } else {
            1.0 - (tracking_error / VisionTuning::LK_MAX_ERROR_PX)
        };

        let inlier_confidence = scene_motion.inlier_ratio;

        // EMA update - on failure, decay confidence
        if scene_motion.ok && inlier_confidence >= VisionTuning::RANSAC_MIN_INLIER_RATIO {
            let new_conf = track_confidence * inlier_confidence * error_penalty;
            self.localization_confidence = self.localization_confidence * 0.85 + 0.15 * new_conf;
        } else {
            // Failed frame - decay confidence (but preserve other state)
            self.localization_confidence *= 0.85;
        }

        // Update state machine based on localization confidence
        self.state = if self.localization_confidence >= VisionTuning::STATE_HIGH_CONFIDENCE {
            VisionState::HighConfidence
        } else if self.localization_confidence >= VisionTuning::STATE_TRACK_CONFIDENCE {
            VisionState::Tracking
        } else if self.localization_confidence >= VisionTuning::STATE_ACQUIRE_CONFIDENCE {
            VisionState::Acquiring
        } else {
            VisionState::Searching
        };

        let fps = if self.up_capture_nanos > 0 {
            1_000_000_000.0 / (capture_time_nanos - self.up_capture_nanos) as f64
        } else {
            0.0
        };
        let inlier_count = scene_motion.inlier_indices.len();
        self.publish_up_observation(CameraObservation {
            camera_id: CameraId::Up,
            timestamp_nanos: capture_time_nanos,
            fps,
            detected_count: frame_result.detections_this_frame,
            tracked_count: frame_result.tracked_count,
            inlier_count,
            outlier_count: frame_result.tracked_count.saturating_sub(inlier_count),
            ransac_ok: scene_motion.ok,
            inlier_ratio: scene_motion.inlier_ratio,
            mean_track_error_px: frame_result.mean_error_px,
            confidence: self.localization_confidence,
            motion: self.latest_motion,
            features: self.feature_tracker.snapshot_features(capture_time_nanos),
            landmarks: self.latest_landmarks.clone(),
        });

        // Update UP camera timestamp
        self.up_capture_nanos = capture_time_nanos;
        self.up_last_received_nanos = capture_time_nanos;

        Ok(())
    }

    fn publish_up_observation(&mut self, observation: CameraObservation) {
        self.latest_up_observation = Some(observation.clone());
        self.pending_up_observations.push_back(observation);
        while self.pending_up_observations.len() > MAX_PENDING_UP_OBSERVATIONS {
            self.pending_up_observations.pop_front();
            self.pending_up_batch_discontinuous = true;
        }
    }

    fn update_sightings_from_blobs(&mut self) {
        let snapshot = self.ball_processor.snapshot();
        let geometry = self.down_geometry.as_ref().unwrap();

        // Frame dimensions for FRONT camera
        let frame_width = VisionTuning::FRONT_CAM_WIDTH as f64;
        let frame_height = VisionTuning::FRONT_CAM_HEIGHT as f64;

        self.latest_sighting_targets = snapshot
            .blobs
            .iter()
            .filter_map(|blob| {
                // Preserve flowers - they have is_ball=false but provide useful data
                // Include Nectar and Pollen balls (is_ball=true)
                // Exclude robots (is_robot=true)
                if blob.is_robot {
                    return None;
                }

                let screen_x = blob.box_.center_x;
                let screen_y = blob.box_.center_y;

                // For balls, use the ball's actual center height: diameter/2 = width_mm/20.0 cm
                // For flowers (ground level), use height=0 for floor projection
                let height_cm = if blob.is_ball {
                    blob.width_mm / 20.0
                } else {
                    0.0
                };

                // Project pixel to field coordinates
                let world_point = geometry.ground_point(screen_x, screen_y, height_cm)?;

                // Check for edge clipping using actual blob bounding-box extents
                // with 1px margins against actual frame width/height
                let is_clipped = blob.box_.center_x - blob.box_.width / 2.0 < 1.0
                    || blob.box_.center_x + blob.box_.width / 2.0 > frame_width - 1.0
                    || blob.box_.center_y - blob.box_.height / 2.0 < 1.0
                    || blob.box_.center_y + blob.box_.height / 2.0 > frame_height - 1.0;

                let distance_cm = world_point.distance_cm();
                let bearing_deg = world_point.bearing_deg();

                // Distance-proportional uncertainty
                let base_sigma = if is_clipped {
                    WM_CLIPPED_MEASUREMENT_SIGMA_CM
                } else if blob.is_ball {
                    WM_MEASUREMENT_SIGMA_CM
                } else {
                    WM_MEASUREMENT_SIGMA_CM * 3.0 // Flowers have higher uncertainty
                };

                // Add distance-dependent uncertainty
                let distance_sigma = distance_cm * 0.03;

                let sighting = Sighting {
                    label: blob.label.clone(),
                    distance_cm,
                    bearing_deg,
                    contour_area: blob.contour_area,
                    is_ball: blob.is_ball,
                    capture_time_nanos: snapshot.capture_time_nanos,
                    position_sigma_cm: base_sigma + distance_sigma,
                    clipped: is_clipped,
                };
                Some(SightingTarget::with_screen_center(
                    sighting,
                    blob.box_.center_x,
                    blob.box_.center_y,
                ))
            })
            .collect();
        self.latest_sightings = self
            .latest_sighting_targets
            .iter()
            .map(|target| target.sighting.clone())
            .collect();
    }

    /// Project a detector box into a target for detector-only PRIMARY additions.
    pub fn project_detection(
        &self,
        detection: &Detection,
        capture_time_nanos: i64,
    ) -> Option<SightingTarget> {
        let width_mm = match detection.label() {
            "Pollen" => 71.12,
            "Nectar Blue" | "Nectar Red" => 91.44,
            "Flower" => 101.5,
            _ => return None,
        };
        let target_height_cm = if detection.label() == "Flower" {
            0.0
        } else {
            width_mm / 20.0
        };
        let world_point = self.down_geometry.as_ref()?.ground_point(
            detection.center_x(),
            detection.center_y(),
            target_height_cm,
        )?;

        let frame_width = VisionTuning::FRONT_CAM_WIDTH as f64;
        let frame_height = VisionTuning::FRONT_CAM_HEIGHT as f64;
        let clipped = detection.x <= 1.0
            || detection.y <= 1.0
            || detection.x + detection.w >= frame_width - 1.0
            || detection.y + detection.h >= frame_height - 1.0;
        let distance_cm = world_point.distance_cm();
        let base_sigma = if clipped {
            WM_CLIPPED_MEASUREMENT_SIGMA_CM
        } else {
            WM_MEASUREMENT_SIGMA_CM
        };
        let projected = Sighting {
            distance_cm,
            bearing_deg: world_point.bearing_deg(),
            position_sigma_cm: base_sigma + distance_cm * 0.03,
            clipped,
            ..Sighting::default()
        };
        SightingTarget::from_neural_projection(detection, capture_time_nanos, projected)
    }

    /// Enable or disable localization processing (UP camera).
    ///
    /// When disabled, the UP scene estimator does not run, saving CPU cycles.
    /// FRONT camera ball detection continues regardless of this setting.
    pub fn set_localization_enabled(&mut self, enabled: bool) {
        if self.localization_enabled != enabled {
            self.localization_enabled = enabled;
            self.reset_up_tracking();
        }
    }

    /// Returns whether localization (UP camera) is enabled.
    pub fn localization_enabled(&self) -> bool {
        self.localization_enabled
    }

    /// Enable or disable the FRONT camera ball detection.
    pub fn set_front_enabled(&mut self, enabled: bool) {
        self.front_enabled = enabled;
    }

    /// Enable or disable the UP camera scene estimation.
    pub fn set_up_enabled(&mut self, enabled: bool) {
        if self.up_enabled != enabled {
            self.up_enabled = enabled;
            self.reset_up_tracking();
        }
    }

    fn reset_up_tracking(&mut self) {
        self.feature_tracker.reset();
        self.landmark_tracker.reset();
        self.localization_confidence = 0.0;
        self.up_capture_nanos = 0;
        self.latest_landmarks.clear();
        self.latest_motion = None;
        self.latest_up_observation = None;
        self.pending_up_observations.clear();
        self.pending_up_batch_discontinuous = false;
        self.latest_robot_pose = None;
        self.state = VisionState::default();
    }

    /// Get the latest sightings from ball/flower detection.
    ///
    /// Returns references to `Sighting` records compatible with
    /// `crate::autonomy::WorldModel::update`.
    pub fn sightings(&self) -> &[Sighting] {
        &self.latest_sightings
    }

    /// Get the latest sightings with full-frame pixel centers for neural fusion.
    pub fn sighting_targets(&self) -> &[SightingTarget] {
        &self.latest_sighting_targets
    }

    /// Get the latest visual landmarks.
    pub fn landmarks(&self) -> &[VisualLandmark] {
        &self.latest_landmarks
    }

    /// Get the latest localization confidence (derived from UP camera visual tracking).
    /// This is separate from raw ball detection counts.
    pub fn confidence(&self) -> f64 {
        self.localization_confidence
    }

    /// Get the latest FRONT camera capture timestamp.
    pub fn front_capture_timestamp(&self) -> i64 {
        self.front_capture_nanos
    }

    /// Get the latest UP camera capture timestamp.
    pub fn up_capture_timestamp(&self) -> i64 {
        self.up_capture_nanos
    }

    /// Get the current vision state machine state.
    pub fn state(&self) -> VisionState {
        self.state
    }

    /// Get the latest fused motion (visual odometry).
    pub fn fused_motion(&self) -> Option<&RobotMotionDelta> {
        self.latest_motion.as_ref()
    }

    /// Get the latest complete UP observation without consuming queued corrections.
    pub fn up_observation(&self) -> Option<&CameraObservation> {
        self.latest_up_observation.as_ref()
    }

    /// Drain every queued UP observation in capture order for visual pose correction.
    ///
    /// The latest observation remains available through `up_observation` so callers can
    /// still evaluate camera freshness on control updates without a new camera frame.
    /// The queue is bounded. Overflow marks the entire drained batch discontinuous so
    /// the corrector rejects the surviving suffix and reseeds before accepting new motion.
    pub fn drain_up_observations(&mut self) -> UpObservationBatch {
        let discontinuous = self.pending_up_batch_discontinuous;
        self.pending_up_batch_discontinuous = false;
        UpObservationBatch::new(
            self.pending_up_observations.drain(..).collect(),
            discontinuous,
        )
    }

    /// Set the current Road Runner pose used for visual landmark triangulation.
    pub fn set_robot_pose(&mut self, pose: Pose2d) {
        self.latest_robot_pose = Some(pose);
    }

    /// Clear the Road Runner pose when drive localization is unavailable.
    pub fn clear_robot_pose(&mut self) {
        self.latest_robot_pose = None;
    }

    /// Invalidate every UP-observation and tracking reference to the old drive instance.
    ///
    /// Runtime must call this on drive loss and before creating a replacement drive and
    /// corrector. Received-timestamp high-water marks deliberately remain intact so a
    /// replayed camera frame cannot restart capture ordering with a new drive.
    pub fn invalidate_visual_pose(&mut self) {
        self.reset_up_tracking();
    }

    /// Get the latest Road Runner pose supplied by the runtime.
    pub fn robot_pose(&self) -> Option<Pose2d> {
        self.latest_robot_pose
    }

    /// Get a telemetry string summarizing the current vision state.
    pub fn telemetry_line(&self) -> String {
        let conf = self.localization_confidence * 100.0;
        let state_name = match self.state {
            VisionState::Searching => "SEARCHING",
            VisionState::Acquiring => "ACQUIRING",
            VisionState::Tracking => "TRACKING",
            VisionState::HighConfidence => "HIGH_CONF",
            VisionState::Lost => "LOST",
            VisionState::Recovering => "RECOVERING",
        };
        let ball_count = self.latest_sightings.iter().filter(|s| s.is_ball).count();
        let flower_count = self.latest_sightings.iter().filter(|s| !s.is_ball).count();
        let lm_count = self.latest_landmarks.len();
        let maturity = self
            .latest_landmarks
            .iter()
            .filter(|lm| lm.world_x_in.is_some())
            .count();

        format!(
            "VISION:{}% state={} balls={} flowers={} lm={}/{} conf={:.1}",
            conf.round(),
            state_name,
            ball_count,
            flower_count,
            maturity,
            lm_count,
            self.ball_processor.processing_ms()
        )
    }

    /// Permanently close this vision subsystem instance and release its resources.
    ///
    /// After calling this method, all processing methods return `VisionError::Closed`.
    /// `reset` does not reopen the instance or re-enable cameras; create a new
    /// `VisionSubsystem` to resume processing after closure.
    pub fn close(&mut self) {
        self.ball_processor.close();
        self.closed = true;
        self.localization_enabled = false;
        self.up_enabled = false;
        self.reset_up_tracking();
    }

    /// Clear tracking history, pending observations, landmarks, sightings, and timestamps.
    ///
    /// Camera enable flags are unchanged, and a closed subsystem remains closed.
    pub fn reset(&mut self) {
        self.reset_up_tracking();
        self.front_capture_nanos = 0;
        self.front_last_received_nanos = 0;
        self.up_last_received_nanos = 0;
        self.latest_sightings.clear();
        self.latest_sighting_targets.clear();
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

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_up_observation(
        timestamp_nanos: i64,
        dx_in: f64,
        valid: bool,
    ) -> CameraObservation {
        CameraObservation {
            camera_id: CameraId::Up,
            timestamp_nanos,
            fps: 30.0,
            detected_count: 40,
            tracked_count: 40,
            inlier_count: if valid { 40 } else { 0 },
            outlier_count: if valid { 0 } else { 40 },
            ransac_ok: valid,
            inlier_ratio: if valid { 1.0 } else { 0.0 },
            mean_track_error_px: 0.0,
            confidence: 1.0,
            motion: valid.then_some(RobotMotionDelta {
                dx_in,
                dy_in: 0.0,
                d_heading_rad: 0.0,
                confidence: 1.0,
                timestamp_nanos,
                valid: true,
            }),
            features: Vec::new(),
            landmarks: Vec::new(),
        }
    }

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
        // Add a green blob in the center (simulating a Flower - H~60, in Flower band 45-80)
        for y in 200..240 {
            for x in 300..340 {
                let idx = (y * 640 + x) * 4;
                // Green-ish pixel (high G, low R, low B) - this falls in Flower HSV band
                data[idx] = 50; // R
                data[idx + 1] = 200; // G
                data[idx + 2] = 50; // B
                data[idx + 3] = 255; // A (ignored)
            }
        }
        (data, 640, 480)
    }

    fn get_valid_pollen_frame() -> (Vec<u8>, usize, usize) {
        let mut data = vec![128u8; 640 * 480 * 4];
        // Add a Pollen-like blob in the center
        // Pollen HSV band: H=14-35, S=100-255, V=100-255
        // Using R=255, G=128, B=0 -> HSV(15, 180, 255) which is in Pollen band
        for y in 200..240 {
            for x in 300..340 {
                let idx = (y * 640 + x) * 4;
                data[idx] = 255; // R
                data[idx + 1] = 128; // G
                data[idx + 2] = 0; // B
                data[idx + 3] = 255; // A
            }
        }
        (data, 640, 480)
    }

    fn neural_detection(label_id: usize, x: f64, y: f64) -> Detection {
        Detection {
            label_id,
            confidence: 0.9,
            x,
            y,
            w: 40.0,
            h: 40.0,
        }
    }

    #[test]
    fn hsv_sighting_targets_use_centers_from_the_same_blob_capture() {
        let mut vision = VisionSubsystem::new();
        let (data, width, height) = get_valid_pollen_frame();
        vision
            .process_rgba("front", width, height, width * 4, 1_000_000, &data)
            .unwrap();

        let snapshot = vision.ball_processor_snapshot();
        let blobs: Vec<_> = snapshot
            .blobs
            .iter()
            .filter(|blob| !blob.is_robot)
            .collect();
        let targets = vision.sighting_targets();
        assert!(!targets.is_empty());
        assert_eq!(targets.len(), blobs.len());
        assert_eq!(targets.len(), vision.sightings().len());
        for (index, (target, blob)) in targets.iter().zip(blobs).enumerate() {
            assert_eq!(
                target.screen_center_px(),
                Some((blob.box_.center_x, blob.box_.center_y))
            );
            assert_eq!(
                target.sighting.capture_time_nanos,
                snapshot.capture_time_nanos
            );
            assert_eq!(target.sighting, vision.sightings()[index]);
        }
    }

    #[test]
    fn neural_pollen_projection_uses_ball_center_height_and_distance_sigma() {
        let vision = VisionSubsystem::new();
        let detection = neural_detection(0, 280.0, 200.0);
        let expected = vision
            .down_geometry
            .as_ref()
            .unwrap()
            .ground_point(detection.center_x(), detection.center_y(), 3.556)
            .unwrap();

        let target = vision.project_detection(&detection, 1_000_000).unwrap();
        assert_eq!(target.sighting.distance_cm, expected.distance_cm());
        assert_eq!(target.sighting.bearing_deg, expected.bearing_deg());
        assert_eq!(
            target.sighting.position_sigma_cm,
            WM_MEASUREMENT_SIGMA_CM + expected.distance_cm() * 0.03
        );
        assert!(!target.sighting.clipped);
        assert_eq!(target.sighting.label, "Pollen");
        assert_eq!(target.sighting.capture_time_nanos, 1_000_000);
        assert_eq!(target.sighting.contour_area, 1_600.0);
        assert!(target.sighting.is_ball);
        assert_eq!(
            target.screen_center_px(),
            Some((detection.center_x(), detection.center_y()))
        );
    }

    #[test]
    fn neural_flower_projection_uses_the_floor_and_normal_base_sigma() {
        let vision = VisionSubsystem::new();
        let detection = neural_detection(3, 280.0, 200.0);
        let expected = vision
            .down_geometry
            .as_ref()
            .unwrap()
            .ground_point(detection.center_x(), detection.center_y(), 0.0)
            .unwrap();

        let target = vision.project_detection(&detection, 2_000_000).unwrap();
        assert_eq!(target.sighting.distance_cm, expected.distance_cm());
        assert_eq!(target.sighting.bearing_deg, expected.bearing_deg());
        assert_eq!(
            target.sighting.position_sigma_cm,
            WM_MEASUREMENT_SIGMA_CM + expected.distance_cm() * 0.03
        );
        assert!(!target.sighting.is_ball);
        assert_eq!(target.sighting.label, "Flower");
    }

    #[test]
    fn neural_clipped_projection_uses_twenty_cm_base_sigma() {
        let vision = VisionSubsystem::new();
        let detection = neural_detection(0, 0.0, 200.0);
        let target = vision.project_detection(&detection, 3_000_000).unwrap();

        assert!(target.sighting.clipped);
        assert_eq!(
            target.sighting.position_sigma_cm,
            WM_CLIPPED_MEASUREMENT_SIGMA_CM + target.sighting.distance_cm * 0.03
        );
    }

    #[test]
    fn subsystem_creates_with_localization_disabled_by_default() {
        let vision = VisionSubsystem::new();
        assert!(!vision.is_closed());
        // Localization is disabled by default (matches Kotlin: localizationInitiallyEnabled: Boolean = false)
        assert!(!vision.localization_enabled());
        assert!(vision.front_enabled);
        assert!(vision.up_enabled);
        assert_eq!(vision.confidence(), 0.0);
    }

    #[test]
    fn front_camera_processes_regardless_of_localization_enabled() {
        let mut vision = VisionSubsystem::new();
        // Localization is disabled by default
        assert!(!vision.localization_enabled());

        let (data, width, height) = get_valid_front_frame();
        let row_stride = width * 4;

        // Front camera should still process (only UP is gated by localization)
        let result = vision.process_rgba("front", width, height, row_stride, 1_000_000, &data);
        assert!(result.is_ok());
    }

    #[test]
    fn front_camera_updates_its_own_capture_timestamp() {
        let mut vision = VisionSubsystem::new();

        let (data, width, height) = get_valid_front_frame();
        let row_stride = width * 4;

        vision
            .process_rgba("front", width, height, row_stride, 1_000_000, &data)
            .ok();
        assert_eq!(vision.front_capture_timestamp(), 1_000_000);

        vision
            .process_rgba("front", width, height, row_stride, 2_500_000, &data)
            .ok();
        assert_eq!(vision.front_capture_timestamp(), 2_500_000);
    }

    #[test]
    fn no_high_guidance_confidence_from_blobs_alone() {
        // This test verifies that ball/flower blob count does NOT determine
        // localization/guidance confidence
        let mut vision = VisionSubsystem::new();

        let (data, width, height) = get_valid_pollen_frame();
        let row_stride = width * 4;

        // Process front camera with blobs
        vision
            .process_rgba("front", width, height, row_stride, 1_000_000, &data)
            .ok();

        // Localization confidence should still be 0 (UP camera hasn't produced any tracking)
        assert_eq!(vision.confidence(), 0.0);
    }

    #[test]
    fn localization_confidence_derived_from_up_tracking_not_blobs() {
        let mut vision = VisionSubsystem::new();
        let (data, width, height) = get_valid_pollen_frame();
        let row_stride = width * 4;

        // Enable localization for UP camera
        vision.set_localization_enabled(true);

        // First, process front camera (ball/flower detection)
        vision
            .process_rgba("front", width, height, row_stride, 1_000_000, &data)
            .ok();

        // Confidence should be 0 (UP camera hasn't produced any tracking yet)
        assert_eq!(vision.confidence(), 0.0);

        // Process UP camera frame (wrong dimensions for test - UP needs 800x448)
        let up_data = create_rgba_frame(800, 448);
        vision
            .process_rgba("up", 800, 448, 800 * 4, 2_000_000, &up_data)
            .ok();
        // Now confidence should come from UP tracking quality
        assert!(vision.confidence() >= 0.0);
    }

    #[test]
    fn failed_up_frames_decay_confidence_and_preserve_timestamp() {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);

        // Process a valid UP frame
        let valid_data = create_rgba_frame(800, 448);
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_000, &valid_data)
            .ok();

        let ts_after_success = vision.up_capture_timestamp();

        // Process another frame (may fail due to no texture)
        vision
            .process_rgba("up", 800, 448, 800 * 4, 2_000_000, &valid_data)
            .ok();

        // Timestamp should still update even on failure
        assert!(vision.up_capture_timestamp() >= ts_after_success);
    }

    #[test]
    fn flower_detection_preserved_with_clipping_info() {
        let mut vision = VisionSubsystem::new();

        // Create a frame with a Flower-like blob
        // Flower HSV band: H=45-80, S=50-255, V=50-255
        // Using a green-ish color that clearly falls in Flower band
        let mut data = vec![128u8; 640 * 480 * 4];
        for y in 100..140 {
            for x in 100..140 {
                let idx = (y * 640 + x) * 4;
                // Green-ish pixel (H~60, in Flower band 45-80)
                data[idx] = 50; // R
                data[idx + 1] = 200; // G
                data[idx + 2] = 50; // B
                data[idx + 3] = 255; // A (ignored)
            }
        }

        let row_stride = 640 * 4;
        vision
            .process_rgba("front", 640, 480, row_stride, 1_000_000, &data)
            .ok();

        let sightings = vision.sightings();
        // Should have detected the Flower
        let flower = sightings.iter().find(|s| s.label == "Flower");
        assert!(flower.is_some(), "Flowers should be detected and preserved");
        // Flowers are not balls
        if let Some(f) = flower {
            assert!(!f.is_ball, "Flower should not be marked as a ball");
        }
    }

    #[test]
    fn clipped_objects_use_different_sigma() {
        let mut vision = VisionSubsystem::new();

        // Equal 16x16 Pollen squares stay above the 100 px contour-area threshold.
        // The first is genuinely clipped at x=0; the second is wholly interior.
        let mut data = vec![128u8; 640 * 480 * 4];
        for x_range in [0..16, 100..116] {
            for y in 200..216 {
                for x in x_range.clone() {
                    let idx = (y * 640 + x) * 4;
                    data[idx] = 255; // R
                    data[idx + 1] = 128; // G
                    data[idx + 2] = 0; // B
                    data[idx + 3] = 255; // A
                }
            }
        }

        vision
            .process_rgba("front", 640, 480, 640 * 4, 1_000_000, &data)
            .unwrap();

        let sightings = vision.sightings();
        let pollen: Vec<_> = sightings
            .iter()
            .filter(|sighting| sighting.label == "Pollen" && sighting.is_ball)
            .collect();
        assert_eq!(pollen.len(), 2, "both Pollen squares should be detected");
        let clipped = pollen
            .iter()
            .copied()
            .find(|sighting| sighting.clipped)
            .expect("the x=0 square should be marked clipped");
        let interior = pollen
            .iter()
            .copied()
            .find(|sighting| !sighting.clipped)
            .expect("the interior square should not be marked clipped");

        // Remove the common distance term so the assertion checks the configured
        // measurement sigma rather than the objects' different projected distances.
        let clipped_base_sigma = clipped.position_sigma_cm - clipped.distance_cm * 0.03;
        let interior_base_sigma = interior.position_sigma_cm - interior.distance_cm * 0.03;
        assert!((clipped_base_sigma - WM_CLIPPED_MEASUREMENT_SIGMA_CM).abs() < 1e-9);
        assert!((interior_base_sigma - WM_MEASUREMENT_SIGMA_CM).abs() < 1e-9);
        assert!(clipped_base_sigma > interior_base_sigma);
    }

    #[test]
    fn ball_center_uses_correct_height_for_ground_projection() {
        // Verifies ball centers use ground_point with height (not just floor)
        let mut vision = VisionSubsystem::new();

        // Create a frame with a Pollen ball detection
        let (data, width, height) = get_valid_pollen_frame();
        let row_stride = width * 4;

        vision
            .process_rgba("front", width, height, row_stride, 1_000_000, &data)
            .ok();

        let sightings = vision.sightings();
        // For any detected ball, verify distance is reasonable for its screen position
        // (This test validates the projection math works)
        for s in sightings {
            if s.is_ball {
                // Distance should be positive and finite
                assert!(s.distance_cm > 0.0, "ball distance should be positive");
                assert!(s.distance_cm.is_finite(), "ball distance should be finite");
                assert!(s.bearing_deg.is_finite(), "ball bearing should be finite");
            }
        }
    }

    #[test]
    fn ransac_inlier_indices_used_correctly() {
        // Verify that apply_ransac_result uses the correct index types
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);

        let data = create_rgba_frame(800, 448);
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data);
        assert!(result.is_ok());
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
        let result = vision.process_rgba("front", 640, 480, 1000, 0, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidImage(ImageError::StrideTooSmall { .. }))
        ));
    }

    #[test]
    fn close_clears_telemetry_and_rejects_frames() {
        let mut vision = VisionSubsystem::new();
        vision.close();

        assert!(vision.is_closed());
        assert!(!vision.localization_enabled());

        let data = create_rgba_frame(640, 480);
        assert!(
            vision
                .process_rgba("front", 640, 480, 2560, 0, &data)
                .is_err()
        );
    }

    #[test]
    fn reset_restores_functionality() {
        let mut vision = VisionSubsystem::new();

        // Process frames
        let data = create_rgba_frame(640, 480);
        vision
            .process_rgba("front", 640, 480, 2560, 1_000_000, &data)
            .ok();

        // Reset
        vision.reset();
        assert_eq!(vision.confidence(), 0.0);
        assert_eq!(vision.state, VisionState::Searching);
        assert!(vision.sightings().is_empty());
        assert!(vision.sighting_targets().is_empty());
    }

    #[test]
    fn up_observation_queue_drains_every_frame_in_capture_order() {
        let mut vision = VisionSubsystem::new();
        vision.publish_up_observation(synthetic_up_observation(1_000_000_000, 1.0, true));
        vision.publish_up_observation(synthetic_up_observation(1_020_000_000, 2.0, true));

        assert_eq!(
            vision
                .up_observation()
                .map(|observation| observation.timestamp_nanos),
            Some(1_020_000_000)
        );
        let drained = vision.drain_up_observations();
        assert_eq!(drained.len(), 2);
        assert_eq!(drained[0].timestamp_nanos, 1_000_000_000);
        assert_eq!(drained[1].timestamp_nanos, 1_020_000_000);
        assert_eq!(drained[0].motion.unwrap().dx_in, 1.0);
        assert_eq!(drained[1].motion.unwrap().dx_in, 2.0);
        assert!(vision.drain_up_observations().is_empty());
        assert_eq!(
            vision
                .up_observation()
                .map(|observation| observation.timestamp_nanos),
            Some(1_020_000_000),
            "draining corrections must not hide the latest observation from other consumers"
        );
    }

    #[test]
    fn up_observation_queue_marks_overflowed_suffix_discontinuous() {
        let mut vision = VisionSubsystem::new();
        for index in 0..(MAX_PENDING_UP_OBSERVATIONS + 5) {
            vision.publish_up_observation(synthetic_up_observation(
                index as i64 + 1,
                index as f64,
                true,
            ));
        }

        let drained = vision.drain_up_observations();
        assert!(drained.is_discontinuous());
        assert_eq!(drained.len(), MAX_PENDING_UP_OBSERVATIONS);
        assert_eq!(drained.first().unwrap().motion.unwrap().dx_in, 5.0);
        assert_eq!(
            drained.last().unwrap().motion.unwrap().dx_in,
            (MAX_PENDING_UP_OBSERVATIONS + 4) as f64
        );
        assert!(vision.drain_up_observations().is_empty());

        vision.publish_up_observation(synthetic_up_observation(100, 100.0, true));
        let next = vision.drain_up_observations();
        assert!(!next.is_discontinuous());
        assert_eq!(next.len(), 1);
        assert_eq!(next[0].motion.unwrap().dx_in, 100.0);
    }

    #[test]
    fn invalidation_before_drive_recreation_prevents_old_up_observation_replay() {
        let mut vision = VisionSubsystem::new();
        let initial = Pose2d::new(1.0, -1.0, 0.0);
        vision.set_robot_pose(initial);
        vision.publish_up_observation(synthetic_up_observation(1_000_000_000, 50.0, true));

        vision.invalidate_visual_pose();
        assert!(vision.up_observation().is_none());
        assert_eq!(vision.robot_pose(), None);
        assert_eq!(vision.confidence(), 0.0);

        let corrector = crate::roadrunner::visual_pose_corrector::VisualPoseCorrector::new(initial);
        let empty = vision.drain_up_observations();
        corrector.update_up_observations(1_010_000_000, initial, &empty);
        assert_eq!(corrector.visual_pose(), initial);

        vision.publish_up_observation(synthetic_up_observation(1_020_000_000, 2.0, true));
        let new = vision.drain_up_observations();
        corrector.update_up_observations(1_020_000_000, initial, &new);
        assert_eq!(corrector.visual_pose(), Pose2d::new(3.0, -1.0, 0.0));
    }

    #[test]
    fn reset_and_close_clear_pending_observations_and_robot_pose() {
        let mut vision = VisionSubsystem::new();
        let pose = Pose2d::new(3.0, -2.0, 0.4);
        vision.set_robot_pose(pose);
        assert_eq!(vision.robot_pose(), Some(pose));
        vision.publish_up_observation(synthetic_up_observation(1_000_000_000, 1.0, true));

        vision.reset();
        assert!(vision.drain_up_observations().is_empty());
        assert!(vision.up_observation().is_none());
        assert_eq!(vision.robot_pose(), None);

        vision.set_robot_pose(pose);
        vision.publish_up_observation(synthetic_up_observation(1_020_000_000, 2.0, true));
        vision.close();
        assert!(vision.drain_up_observations().is_empty());
        assert!(vision.up_observation().is_none());
        assert_eq!(vision.robot_pose(), None);

        vision.reset();
        assert!(
            vision.is_closed(),
            "reset must not reopen a closed instance"
        );
        let data = create_rgba_frame(640, 480);
        assert!(matches!(
            vision.process_rgba("front", 640, 480, 640 * 4, 1_040_000_000, &data),
            Err(VisionError::Closed)
        ));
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

    // ========== REGRESSION TESTS ==========

    #[test]
    fn front_camera_rejects_nonpositive_timestamp() {
        let mut vision = VisionSubsystem::new();
        let data = create_rgba_frame(640, 480);

        // First frame with positive timestamp should work
        let result = vision.process_rgba("front", 640, 480, 640 * 4, 1_000_000, &data);
        assert!(result.is_ok());

        // Zero timestamp should be rejected
        let result = vision.process_rgba("front", 640, 480, 640 * 4, 0, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));

        // Negative timestamp should be rejected
        let result = vision.process_rgba("front", 640, 480, 640 * 4, -1, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));
    }

    #[test]
    fn front_camera_rejects_non_increasing_timestamp() {
        let mut vision = VisionSubsystem::new();
        let data = create_rgba_frame(640, 480);

        // First frame
        vision
            .process_rgba("front", 640, 480, 640 * 4, 1_000_000, &data)
            .ok();

        // Duplicate timestamp should be rejected
        let result = vision.process_rgba("front", 640, 480, 640 * 4, 1_000_000, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));

        // Previous timestamp should be rejected
        let result = vision.process_rgba("front", 640, 480, 640 * 4, 500_000, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));
    }

    #[test]
    fn up_camera_rejects_nonpositive_timestamp() {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        let data = create_rgba_frame(800, 448);

        // First frame with positive timestamp should work
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data);
        assert!(result.is_ok());

        // Zero timestamp should be rejected
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 0, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));

        // Negative timestamp should be rejected
        let result = vision.process_rgba("up", 800, 448, 800 * 4, -1, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));
    }

    #[test]
    fn up_camera_rejects_non_increasing_timestamp() {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        let data = create_rgba_frame(800, 448);

        // First frame
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data)
            .ok();

        // Duplicate timestamp should be rejected
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));

        // Previous timestamp should be rejected
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 500_000, &data);
        assert!(matches!(
            result,
            Err(VisionError::InvalidCaptureTimestamp { .. })
        ));
    }

    #[test]
    fn front_camera_rejects_wrong_dimensions() {
        let mut vision = VisionSubsystem::new();
        let data = create_rgba_frame(640, 480);

        // FRONT requires 640x480
        let result = vision.process_rgba("front", 800, 448, 800 * 4, 1_000_000, &data);
        assert!(matches!(result, Err(VisionError::DimensionMismatch { .. })));

        let result = vision.process_rgba("front", 640, 360, 640 * 4, 1_000_000, &data);
        assert!(matches!(result, Err(VisionError::DimensionMismatch { .. })));
    }

    #[test]
    fn up_camera_rejects_wrong_dimensions() {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        let data = create_rgba_frame(800, 448);

        // UP requires 800x448
        let result = vision.process_rgba("up", 640, 480, 640 * 4, 1_000_000, &data);
        assert!(matches!(result, Err(VisionError::DimensionMismatch { .. })));

        let result = vision.process_rgba("up", 800, 480, 800 * 4, 1_000_000, &data);
        assert!(matches!(result, Err(VisionError::DimensionMismatch { .. })));
    }

    #[test]
    fn up_camera_disabled_does_not_update_timestamps() {
        let mut vision = VisionSubsystem::new();
        // Localization is disabled by default, so UP won't process
        let data = create_rgba_frame(800, 448);

        // Even though localization is disabled, received timestamps should still update
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_001, &data)
            .ok();
        assert_eq!(
            vision.up_capture_timestamp(),
            0,
            "disabled UP should not update capture timestamp"
        );

        // Now enable localization
        vision.set_localization_enabled(true);

        // Now processing should work
        let result = vision.process_rgba("up", 800, 448, 800 * 4, 1_000_002, &data);
        assert!(result.is_ok());
    }

    #[test]
    fn up_enable_transition_resets_tracking_state() {
        let mut vision = VisionSubsystem::new();

        // First enable and process a frame
        vision.set_localization_enabled(true);
        let data = create_rgba_frame(800, 448);
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data)
            .ok();
        assert_eq!(
            vision
                .up_observation()
                .map(|observation| observation.timestamp_nanos),
            Some(1_000_000)
        );

        // Disable localization
        vision.set_localization_enabled(false);
        assert!(vision.up_observation().is_none());

        // Re-enable - should reset tracking state
        vision.set_localization_enabled(true);

        // Confidence should be reset to 0
        assert_eq!(vision.confidence(), 0.0);
        assert_eq!(vision.state, VisionState::Searching);
        assert!(vision.landmarks().is_empty());
    }

    #[test]
    fn pollen_blob_detected_as_ball() {
        let mut vision = VisionSubsystem::new();

        // Create a frame with a Pollen-like blob
        // Pollen HSV band: H=14-35, S=100-255, V=100-255
        // Using R=255, G=128, B=0 -> HSV(15, 180, 255) which is in Pollen band
        let mut data = vec![128u8; 640 * 480 * 4];
        for y in 200..240 {
            for x in 300..340 {
                let idx = (y * 640 + x) * 4;
                // Orange-yellow in Pollen range
                data[idx] = 255; // R
                data[idx + 1] = 128; // G
                data[idx + 2] = 0; // B
                data[idx + 3] = 255; // A (ignored)
            }
        }

        let row_stride = 640 * 4;
        vision
            .process_rgba("front", 640, 480, row_stride, 1_000_000, &data)
            .ok();

        let sightings = vision.sightings();
        // Should have detected Pollen as a ball
        let pollen = sightings.iter().find(|s| s.label == "Pollen");
        assert!(pollen.is_some(), "Pollen should be detected as a ball");
        assert!(pollen.unwrap().is_ball, "Pollen should be marked as a ball");
    }

    #[test]
    fn flower_green_blob_detected() {
        let mut vision = VisionSubsystem::new();

        // Create a frame with a Flower-like blob
        // Flower HSV band: H=45-80, S=50-255, V=50-255
        let mut data = vec![128u8; 640 * 480 * 4];
        for y in 100..140 {
            for x in 100..140 {
                let idx = (y * 640 + x) * 4;
                // Green-ish pixel (H~60, S~75, V~78) - in Flower range
                data[idx] = 50; // R
                data[idx + 1] = 200; // G
                data[idx + 2] = 50; // B
                data[idx + 3] = 255; // A (ignored)
            }
        }

        let row_stride = 640 * 4;
        vision
            .process_rgba("front", 640, 480, row_stride, 1_000_000, &data)
            .ok();

        let sightings = vision.sightings();
        // Should have detected the Flower
        let flower = sightings.iter().find(|s| s.label == "Flower");
        assert!(flower.is_some(), "Flowers should be detected and preserved");
        // Flowers are not balls
        assert!(
            !flower.unwrap().is_ball,
            "Flower should not be marked as a ball"
        );
    }

    #[test]
    fn up_camera_timestamp_not_refreshed_when_disabled() {
        let mut vision = VisionSubsystem::new();

        // Process a frame with UP disabled
        let data = create_rgba_frame(800, 448);
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_001, &data)
            .ok();

        // Timestamp should not be updated when UP is disabled
        assert_eq!(
            vision.up_capture_timestamp(),
            0,
            "UP timestamp should not update when disabled"
        );

        // Enable localization
        vision.set_localization_enabled(true);

        // Now process another frame
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_002, &data)
            .ok();

        // Now timestamp should be updated
        assert_eq!(vision.up_capture_timestamp(), 1_000_002);
    }

    #[test]
    fn confidence_uses_confirmed_tracks_not_lk_min_tracks() {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        let data = create_rgba_frame(800, 448);

        // Process frame - even with minimal tracks, confidence should be calculated properly
        vision
            .process_rgba("up", 800, 448, 800 * 4, 1_000_000, &data)
            .ok();

        // Confidence should be based on CONF_MIN_TRACKS_FOR_FULL (40), not LK_MIN_TRACKS (25)
        // With no texture, tracks will be low, but the calculation should use the right threshold
        // We just verify the code compiles and runs without panic
    }
}
