//! Immutable vision snapshots, tuning constants, and physical camera calibration.

use std::collections::BTreeSet;

use super::camera_optics;

pub const GROUND_CAM_WIDTH: i32 = 640;
pub const GROUND_CAM_HEIGHT: i32 = 480;
pub const C270_DIAGONAL_FOV_DEGREES: f64 = 55.0;
pub const GROUND_CAM_TILT_FROM_VERTICAL_DEG: f64 = 25.0;
pub const PUSH_FUSION_MAX_GAIN: f64 = 0.35;
pub const PUSH_FUSION_MAX_STEP_IN: f64 = 6.0;
pub const PUSH_FUSION_MAX_STEP_DEG: f64 = 4.0;

pub fn c270_focal_length_pixels() -> f64 {
    camera_optics::focal_length_from_diagonal_fov(
        GROUND_CAM_WIDTH,
        GROUND_CAM_HEIGHT,
        C270_DIAGONAL_FOV_DEGREES,
    )
}

pub fn c270_horizontal_fov_degrees() -> f64 {
    camera_optics::horizontal_fov_from_diagonal(
        C270_DIAGONAL_FOV_DEGREES,
        GROUND_CAM_WIDTH as f64 / GROUND_CAM_HEIGHT as f64,
    )
}

/// Identifies the two physical cameras with intentionally different views.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CameraId {
    Up,
    Front,
}

impl CameraId {
    pub const UP: Self = Self::Up;
    pub const FRONT: Self = Self::Front;
}

/// Vision state machine states. Transitions use hysteresis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VisionState {
    #[default]
    Searching,
    Acquiring,
    Tracking,
    HighConfidence,
    Lost,
    Recovering,
}

/// Owned equivalent of an OpenCV pixel coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PixelPoint {
    pub x: f64,
    pub y: f64,
}

impl PixelPoint {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrackedFeature {
    pub id: i64,
    pub camera_id: CameraId,
    pub previous_pixel: PixelPoint,
    pub current_pixel: PixelPoint,
    pub age_frames: usize,
    pub successful_frames: usize,
    pub tracking_error_px: f64,
    /// EMA of how often this feature agreed with dominant scene motion.
    pub static_consistency: f64,
    pub is_static_inlier: bool,
    pub is_new: bool,
    pub last_seen_timestamp_nanos: i64,
}

/// Relative visual motion in the robot frame (+x forward, +y left, CCW yaw).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotMotionDelta {
    pub dx_in: f64,
    pub dy_in: f64,
    pub d_heading_rad: f64,
    pub confidence: f64,
    pub timestamp_nanos: i64,
    pub valid: bool,
}

impl RobotMotionDelta {
    pub const fn invalid(timestamp_nanos: i64) -> Self {
        Self {
            dx_in: 0.0,
            dy_in: 0.0,
            d_heading_rad: 0.0,
            confidence: 0.0,
            timestamp_nanos,
            valid: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraObservation {
    pub camera_id: CameraId,
    pub timestamp_nanos: i64,
    pub fps: f64,
    pub detected_count: usize,
    pub tracked_count: usize,
    pub inlier_count: usize,
    pub outlier_count: usize,
    pub ransac_ok: bool,
    pub inlier_ratio: f64,
    pub mean_track_error_px: f64,
    /// EMA-smoothed per-camera confidence in `0..=1`.
    pub confidence: f64,
    pub motion: Option<RobotMotionDelta>,
    pub features: Vec<TrackedFeature>,
    pub landmarks: Vec<VisualLandmark>,
}

/// A persistent cluster of static features; no semantic identity is claimed.
#[derive(Debug, Clone, PartialEq)]
pub struct VisualLandmark {
    pub id: i64,
    pub camera_id: CameraId,
    pub center_pixel: PixelPoint,
    pub feature_count: usize,
    pub age_frames: usize,
    pub observations: usize,
    pub stability_score: f64,
    pub confidence: f64,
    pub world_x_in: Option<f64>,
    pub world_y_in: Option<f64>,
    pub world_z_in: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VisionSnapshot {
    pub timestamp_nanos: i64,
    pub up: Option<CameraObservation>,
    pub front: Option<CameraObservation>,
    pub state: VisionState,
    pub overall_confidence: f64,
    pub fused_motion: Option<RobotMotionDelta>,
    pub visual_pose_x_in: f64,
    pub visual_pose_y_in: f64,
    pub visual_pose_heading_rad: f64,
    pub active_cameras: BTreeSet<CameraId>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CameraStreamFormat {
    #[default]
    Mjpeg,
}

impl CameraStreamFormat {
    pub const MJPEG: Self = Self::Mjpeg;
}

/// Algorithm parameters; values intentionally match `VisionTuning.kt`.
#[derive(Debug, Clone, Copy, Default)]
pub struct VisionTuning;

impl VisionTuning {
    // Feature detection (Shi-Tomasi).
    pub const MAX_FEATURES: usize = 60;
    pub const DETECTION_QUALITY: f64 = 0.05;
    pub const DETECTION_MIN_DISTANCE_PX: f64 = 15.0;
    /// Kept for calibration/API parity; OpenCV's original call used its default block size of 3.
    pub const DETECTION_BLOCK_SIZE: usize = 10;

    // Pyramidal Lucas-Kanade optical flow.
    pub const LK_WINDOW_SIZE: usize = 21;
    pub const LK_PYRAMID_LEVELS: usize = 3;
    pub const LK_MAX_ERROR_PX: f64 = 4.0;
    pub const LK_MIN_TRACKS: usize = 25;
    pub const LK_REACQUIRE_INTERVAL_FRAMES: usize = 15;
    pub const LK_MAX_FEATURE_AGE_FRAMES: usize = 90;
    pub const LK_MIN_SUCCESS_FRAMES: usize = 5;

    // Static-scene RANSAC.
    pub const RANSAC_ITERATIONS: usize = 40;
    pub const RANSAC_INLIER_THRESHOLD_PX: f64 = 3.0;
    pub const RANSAC_MIN_INLIERS: usize = 12;
    pub const RANSAC_MIN_INLIER_RATIO: f64 = 0.45;
    pub const RANSAC_MAX_SCALE_ERROR: f64 = 0.10;

    // Landmark persistence.
    pub const LANDMARK_CLUSTER_RADIUS_PX: f64 = 40.0;
    pub const LANDMARK_MAX: usize = 20;
    pub const LANDMARK_MIN_OBSERVATIONS: usize = 8;
    pub const LANDMARK_MIN_AGE_FRAMES: usize = 15;

    // Per-camera confidence.
    pub const CONF_EMA_ALPHA: f64 = 0.15;
    pub const CONF_MIN_TRACKS_FOR_FULL: f64 = 40.0;
    pub const CONF_STALE_AFTER_MS: f64 = 500.0;

    // State-machine hysteresis.
    pub const STATE_ACQUIRE_CONFIDENCE: f64 = 0.25;
    pub const STATE_TRACK_CONFIDENCE: f64 = 0.45;
    pub const STATE_HIGH_CONFIDENCE: f64 = 0.70;
    pub const STATE_DROP_MARGIN: f64 = 0.15;
    pub const STATE_DWELL_MS: f64 = 400.0;
    pub const STATE_LOST_AFTER_MS: f64 = 1000.0;
    pub const STATE_RECOVER_MS: f64 = 600.0;

    // Pose fusion.
    pub const FUSION_ENABLED_DEFAULT: bool = false;
    pub const FUSION_MIN_CONFIDENCE: f64 = 0.35;
    pub const FUSION_MAX_GAIN: f64 = 0.20;
    pub const FUSION_MAX_STEP_IN: f64 = 0.30;
    pub const FUSION_MAX_STEP_DEG: f64 = 2.0;
    pub const FUSION_MAX_ERR_IN: f64 = 12.0;
    pub const FUSION_MAX_ERR_DEG: f64 = 15.0;
    pub const FUSION_RESEED_MS: f64 = 2500.0;

    // Vision guidance command.
    pub const GUIDANCE_K_FORWARD: f64 = 0.10;
    pub const GUIDANCE_K_STRAFE: f64 = 0.10;
    pub const GUIDANCE_K_TURN: f64 = 0.02;
    pub const GUIDANCE_POS_TOLERANCE_IN: f64 = 0.75;
    pub const GUIDANCE_HEADING_TOLERANCE_DEG: f64 = 3.0;
    pub const GUIDANCE_SETTLE_FRAMES: usize = 5;
    pub const GUIDANCE_TIMEOUT_MS: f64 = 4000.0;
    pub const GUIDANCE_CONFIDENCE_FLOOR: f64 = 0.45;
    pub const GUIDANCE_MAX_FORWARD_POWER: f64 = 0.25;
    pub const GUIDANCE_MAX_STRAFE_POWER: f64 = 0.25;
    pub const GUIDANCE_MAX_TURN_POWER: f64 = 0.20;
    pub const GUIDANCE_RATE_LIMIT: f64 = 0.05;

    // Camera stream. MJPEG preserves the calibrated resolution without YUY2's transport cap.
    pub const CAMERA_STREAM_FORMAT: CameraStreamFormat = CameraStreamFormat::Mjpeg;
    pub const UP_CAM_WIDTH: i32 = 800;
    pub const UP_CAM_HEIGHT: i32 = 448;
    pub const FRONT_CAM_WIDTH: i32 = 640;
    pub const FRONT_CAM_HEIGHT: i32 = 480;
    pub const PROCESS_EVERY_NTH_FRAME: usize = 1;
    pub const DEBUG_OVERLAY: bool = true;

    // Start-pose-anchored reference map.
    pub const WORLD_MAP_ENABLED: bool = true;
    pub const WORLD_MAP_MIN_BASELINE_IN: f64 = 3.0;
    pub const WORLD_MAP_MAX_OBSERVATIONS: usize = 12;
}

/// Pinhole intrinsics at the configured resolution.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraIntrinsics {
    pub focal_length_px: f64,
    pub center_x: f64,
    pub center_y: f64,
    /// Radial `k1,k2,k3` and tangential `p1,p2`; empty means no correction.
    pub distortion: Vec<f64>,
}

impl CameraIntrinsics {
    pub fn new(focal_length_px: f64, center_x: f64, center_y: f64) -> Self {
        Self {
            focal_length_px,
            center_x,
            center_y,
            distortion: Vec::new(),
        }
    }
}

/// Camera mount and the planar estimator's empirically calibrated scale/trust.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraExtrinsics {
    /// Position relative to robot center in cm: +x forward, +y left, +z up.
    pub position_x_cm: f64,
    pub position_y_cm: f64,
    pub position_z_cm: f64,
    /// Optical-axis orientation in degrees; yaw is CCW, positive pitch looks up.
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub image_to_robot_yaw_deg: f64,
    /// Effective monocular plane distance in cm, not necessarily a literal depth.
    pub scene_distance_cm: f64,
    pub heading_sign: f64,
    pub translation_trust: f64,
    pub heading_trust: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraCalibration {
    pub camera_id: CameraId,
    pub intrinsics: CameraIntrinsics,
    pub extrinsics: CameraExtrinsics,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct VisionConfig;

impl VisionConfig {
    /// UP/high camera: upright, facing forward at field structures.
    pub fn up_camera() -> CameraCalibration {
        CameraCalibration {
            camera_id: CameraId::Up,
            intrinsics: CameraIntrinsics::new(
                c270_focal_length_pixels() * VisionTuning::UP_CAM_WIDTH as f64
                    / GROUND_CAM_WIDTH as f64,
                VisionTuning::UP_CAM_WIDTH as f64 / 2.0,
                VisionTuning::UP_CAM_HEIGHT as f64 / 2.0,
            ),
            extrinsics: CameraExtrinsics {
                position_x_cm: 0.0,
                position_y_cm: 0.0,
                position_z_cm: 40.0,
                yaw_deg: 0.0,
                pitch_deg: 0.0,
                roll_deg: 0.0,
                image_to_robot_yaw_deg: 0.0,
                scene_distance_cm: 150.0,
                heading_sign: -1.0,
                translation_trust: 1.0,
                heading_trust: 1.0,
            },
        }
    }

    /// FRONT/ground camera: upside down, 25 degrees from vertical toward forward.
    /// Its angled floor view contributes heading only by default.
    pub fn front_camera() -> CameraCalibration {
        CameraCalibration {
            camera_id: CameraId::Front,
            intrinsics: CameraIntrinsics::new(
                c270_focal_length_pixels(),
                VisionTuning::FRONT_CAM_WIDTH as f64 / 2.0,
                VisionTuning::FRONT_CAM_HEIGHT as f64 / 2.0,
            ),
            extrinsics: CameraExtrinsics {
                position_x_cm: 15.0,
                position_y_cm: 0.0,
                position_z_cm: 20.0,
                yaw_deg: 0.0,
                pitch_deg: -(90.0 - GROUND_CAM_TILT_FROM_VERTICAL_DEG),
                roll_deg: 180.0,
                image_to_robot_yaw_deg: 0.0,
                scene_distance_cm: 30.0,
                heading_sign: -1.0,
                translation_trust: 0.0,
                heading_trust: 1.0,
            },
        }
    }

    pub fn calibration_for(id: CameraId) -> CameraCalibration {
        match id {
            CameraId::Up => Self::up_camera(),
            CameraId::Front => Self::front_camera(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_transport_explicitly_avoids_uncompressed_default() {
        assert_eq!(
            VisionTuning::CAMERA_STREAM_FORMAT,
            CameraStreamFormat::Mjpeg
        );
    }

    #[test]
    fn configured_mounts_match_the_physical_robot() {
        let front = VisionConfig::front_camera();
        let up = VisionConfig::up_camera();
        assert_eq!(front.extrinsics.roll_deg, 180.0);
        assert!((front.extrinsics.pitch_deg + 65.0).abs() < 1e-9);
        assert_eq!(up.extrinsics.pitch_deg, 0.0);
        assert_eq!(up.extrinsics.roll_deg, 0.0);
        assert_eq!(
            up.intrinsics.focal_length_px,
            front.intrinsics.focal_length_px * 800.0 / 640.0
        );
        assert_eq!(front.extrinsics.translation_trust, 0.0);
        assert!(front.intrinsics.distortion.is_empty());
    }
}
