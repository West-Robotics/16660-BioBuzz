//! Shared robot configuration and small platform-neutral value types.
//!
//! Measurements and tunables retain the values and units of `globals.kt`.
//! Hardware operations are represented by traits so this module remains
//! std-only; Android/JNI adapters supply the actual SDK implementations.

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{PoisonError, RwLock};
use std::time::Duration;

use crate::drivetrain_spec;

pub static DEBUG_MODE: AtomicBool = AtomicBool::new(true);

pub const DRIVETRAIN_FRONT_LEFT: &str = "frontleft";
pub const DRIVETRAIN_FRONT_RIGHT: &str = "frontright";
pub const DRIVETRAIN_BACK_LEFT: &str = "backleft";
pub const DRIVETRAIN_BACK_RIGHT: &str = "backright";
pub const LOADER_SERVO_NAME: &str = "loader";

pub const FLYWHEEL_LEFT_MOTOR: &str = "flywheelleft";
pub const FLYWHEEL_RIGHT_MOTOR: &str = "flywheelright";
pub const INTAKE_MOTOR: &str = "intake";
pub const INTAKE_GEAR_RATIO: f64 = 1.0;

pub const WHEEL_DIAMETER_CM: f64 = drivetrain_spec::DRIVE_WHEEL_DIAMETER_CM;
pub const WHEEL_GEAR_RATIO: f64 = drivetrain_spec::DRIVE_GEAR_RATIO;
pub const WHEEL_BASE_CM: f64 = drivetrain_spec::WHEELBASE_CM;
pub const TRACK_WIDTH_CM: f64 = drivetrain_spec::TRACK_WIDTH_CM;

pub const DRIVE_MOTOR_MAX_RPM: f64 = drivetrain_spec::DRIVE_MOTOR_MAX_RPM;
pub const DRIVE_MOTOR_ENCODER_CPR: f64 = drivetrain_spec::DRIVE_TICKS_PER_WHEEL_REV;

pub const FLYWHEEL_LEFT_REVERSED: bool = false;
pub const FLYWHEEL_RIGHT_REVERSED: bool = true;
pub const FLYWHEEL_MOTOR_MAX_RPM: f64 = 6000.0;
pub const FLYWHEEL_OPERATING_MAX_RPM: f64 = 3000.0;
pub const FLYWHEEL_MOTOR_ENCODER_CPR: f64 = 28.0;

pub const INTAKE_MOTOR_MAX_RPM: f64 = 2500.0;
pub const INTAKE_MOTOR_ENCODER_CPR: f64 = 28.0;

pub const SHOOTER_CALIBRATION_RPM: [f64; 6] = [6000.0, 5000.0, 4000.0, 3000.0, 2000.0, 1000.0];
pub static SHOOTER_CALIBRATION_DISTANCE_CM: RwLock<[f64; 6]> = RwLock::new([0.0; 6]);

pub const SHOOTER_FLYWHEEL_RADIUS_CM: f64 = 3.8;
pub const SHOOTER_TRANSFER_EFFICIENCY: f64 = 0.55;
pub const FLYWHEEL_MIN_FIRING_RPM: f64 = 1000.0;

pub const FLYWHEEL_PRIME_ENABLED: bool = true;
pub const FLYWHEEL_PRIME_RPM: f64 = 2000.0;
pub const FLYWHEEL_SPEED_TOLERANCE_RPM: f64 = 150.0;
pub const FLYWHEEL_STALL_MIN_COMMAND_RPM: f64 = 500.0;
pub const FLYWHEEL_STALL_MAX_RPM: f64 = 150.0;
pub const FLYWHEEL_STALL_CURRENT_A: f64 = 3.5;
pub const FLYWHEEL_STALL_SUSTAIN_MS: f64 = 750.0;
pub const FLYWHEEL_STALL_TARGET_DELTA_RPM: f64 = 250.0;
pub const FLYWHEEL_FEED_TIME_MS: f64 = 1200.0;

/// Positive power strokes the loader counterclockwise from the servo perspective.
pub const LOADER_STROKE_POWER: f64 = 1.0;
pub const LOADER_STOP_POWER: f64 = 0.0;
pub const LOADER_RETRACT_POWER: f64 = -1.0;
pub const LOADER_STROKE_MS: f64 = 800.0;
pub const LOADER_RETRACT_MS: f64 = 600.0;

pub const SHOT_DIP_THRESHOLD_RPM: f64 = 250.0;
pub const SHOT_DETECT_WINDOW_MS: f64 = 900.0;
pub const SHOT_RECOVERY_TIMEOUT_MS: f64 = 2500.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NnMode {
    Off,
    Advisory,
    Referee,
    Primary,
}

pub const NN_DETECTOR_MODE: NnMode = NnMode::Advisory;
pub const NN_DETECT_HZ: f64 = 3.0;
pub const NN_DETECT_CONFIDENCE: f64 = 0.45;
pub const NN_DETECT_IOU: f64 = 0.45;
pub const NN_REF_STALE_MS: f64 = 600.0;
pub const NN_REF_MARGIN: f64 = 1.2;
pub const NN_MODEL_FILE: &str = "nn/ball_detector.tflite";
pub const NN_LABELS: [&str; 4] = ["Pollen", "Nectar Blue", "Nectar Red", "Flower"];

pub const SHOT_PREDICTOR_MODE: NnMode = NnMode::Advisory;
pub const SHOT_PREDICTOR_MIN_CONFIDENCE: f64 = 0.50;
pub const SHOT_PREDICTOR_MAX_ADJUST: f64 = 0.05;
pub const SHOT_PREDICTOR_FILE: &str = "nn/shot_predictor.json";

pub const BLACKBOX_ENABLED: bool = true;
pub const BLACKBOX_FRAME_CAPTURE_FPS: f64 = 5.0;
pub const BLACKBOX_MAX_SESSION_MB: f64 = 400.0;
pub const BLACKBOX_STATE_LOG_HZ: f64 = 10.0;

pub const WM_TRACK_MATCH_CM: f64 = 40.0;
pub const WM_BALL_MAX_AGE_SEC: f64 = 45.0;
pub const WM_ROBOT_MAX_AGE_SEC: f64 = 6.0;
pub const WM_CONFIDENCE_TAU_SEC: f64 = 10.0;

pub const WM_VISIBLE_FRESH_SEC: f64 = 0.3;
pub const DEAD_RECKON_MAX_AGE_SEC: f64 = 3.0;
pub const CHASE_MIN_CONTOUR_AREA_PX: f64 = 350.0;
pub const WM_MEASUREMENT_SIGMA_CM: f64 = 5.0;
pub const WM_CLIPPED_MEASUREMENT_SIGMA_CM: f64 = 20.0;
pub const WM_RANGE_SIGMA_FRACTION: f64 = 0.03;
pub const WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC: f64 = 75.0;
pub const WM_FILTER_ACCEL_NOISE_CM_PER_SEC2: f64 = 35.0;
pub const WM_GATE_SIGMA: f64 = 3.0;
pub const CHASE_MAX_SIGMA_CM: f64 = 35.0;

pub const BALL_ROLLING_DECELERATION_CM_PER_SEC2: f64 = 55.0;
pub const WM_OPPONENT_CONTACT_RADIUS_CM: f64 = 45.0;
pub const WM_CONTEST_LOOKAHEAD_SEC: f64 = 1.2;
pub const WM_CONTEST_POSITION_SIGMA_CM: f64 = 35.0;

pub const TERMINAL_HANDOFF_CM: f64 = 55.0;
pub const TERMINAL_BLIND_TIMEOUT_MS: f64 = 1400.0;
pub const TERMINAL_MAX_SIGMA_CM: f64 = 22.0;
pub const TERMINAL_BLIND_MAX_POWER: f64 = 0.18;
pub const TARGET_SWITCH_CONFIRM_LOOPS: i32 = 3;
pub const AVOID_ROBOT_BEARING_DEG: f64 = 15.0;
pub const AVOID_ROBOT_STRAFE: f64 = 0.15;
pub const CAPTURE_TURN_GAIN: f64 = 0.008;
pub const CAPTURE_TURN_MAX_POWER: f64 = 0.20;
pub const SEARCH_SWEEP_TURN_POWER: f64 = 0.12;
pub const AUTONOMY_PERIOD_SEC: f64 = 30.0;

pub const AUTONOMY_PARK_RESERVE_SEC: f64 = 3.0;
pub const AUTONOMY_FIRE_RESERVE_SEC: f64 = 6.0;
pub const MIN_CYCLE_REMAINING_SEC: f64 = 14.0;

pub const PICKUP_CURRENT_BUMP_A: f64 = 1.5;
pub const PICKUP_BUMP_MIN_MS: f64 = 60.0;
pub const PICKUP_BUMP_MAX_MS: f64 = 450.0;

pub const BLOCKED_GIVEUP_MS: f64 = 1500.0;

pub const NN_MODEL_VERSION: &str = "v0-untrained";
pub const NN_GHOST_RATE_LIMIT: f64 = 0.6;
pub const NN_AGREE_EMA_ALPHA: f64 = 0.2;

pub const TELEOP_FIELD_CENTRIC_DEFAULT: bool = false;
pub const TELEOP_POSE_HOLD_DEFAULT: bool = true;
pub const TELEOP_INPUT_DEADZONE: f64 = 0.08;
pub const TELEOP_HOLD_POSITION_KP: f64 = 0.06;
pub const TELEOP_HOLD_HEADING_KP: f64 = 0.02;
pub const TELEOP_HOLD_MAX_POWER: f64 = 0.25;
pub const TELEOP_HOLD_MAX_MS: f64 = 2000.0;
pub const TELEOP_HOLD_POS_TOLERANCE_IN: f64 = 0.25;
pub const TELEOP_HOLD_HEADING_TOLERANCE_DEG: f64 = 2.0;

pub const PUSH_DETECTION_ENABLED: bool = true;
pub const PUSH_VELOCITY_THRESHOLD: f64 = 0.35;
pub const PUSH_HEADING_THRESHOLD_DEG: f64 = 8.0;
pub const PUSH_DEBOUNCE_MS: f64 = 150.0;
pub const PUSH_RELEASE_MS: f64 = 800.0;
pub const ANCHOR_MAX_POWER: f64 = 0.85;
pub const ANCHOR_KP_POS: f64 = 0.15;
pub const ANCHOR_KP_HEADING: f64 = 0.08;
pub const ANCHOR_ENGAGE_GAMEPAD: bool = true;
pub const ANCHOR_MAX_MS: f64 = 1500.0;

pub const PUSH_FUSION_MAX_GAIN: f64 = 0.35;
pub const PUSH_FUSION_MAX_STEP_IN: f64 = 6.0;
pub const PUSH_FUSION_MAX_STEP_DEG: f64 = 4.0;

pub const DODGE_ENABLED: bool = true;
pub const DODGE_LOOKAHEAD_SEC: f64 = 1.2;
pub const DODGE_TRIGGER_DIST_CM: f64 = 120.0;
pub const DODGE_MIN_DIST_CM: f64 = 60.0;
pub const DODGE_STRAFE_POWER: f64 = 0.45;
pub const DODGE_TURN_POWER: f64 = 0.30;
pub const DODGE_LATCH_MS: f64 = 800.0;
pub const DODGE_COOLDOWN_MS: f64 = 2000.0;

pub const AUTONOMY_STUCK_ENABLED: bool = true;
pub const AUTONOMY_STUCK_POS_ERR_IN: f64 = 8.0;
pub const AUTONOMY_STUCK_HEADING_ERR_DEG: f64 = 15.0;
pub const AUTONOMY_STUCK_DWELL_MS: f64 = 2500.0;
pub const AUTONOMY_STUCK_MAX_REPLANS: i32 = 2;

pub const PIN_DETECTION_ENABLED: bool = true;
pub const PIN_VEL_RATIO_THRESHOLD: f64 = 0.15;
pub const PIN_DWELL_MS: f64 = 1000.0;
pub const ESCAPE_BACKUP_POWER: f64 = 0.65;
pub const ESCAPE_BACKUP_DIST_IN: f64 = 12.0;
pub const ESCAPE_ROTATE_DEG: f64 = 90.0;
pub const ESCAPE_RETRY_MAX: i32 = 3;
pub const ESCAPE_COOLDOWN_MS: f64 = 3000.0;

pub const DEAD_WHEEL_PAR0_NAME: &str = "backleftodo";
pub const DEAD_WHEEL_PAR1_NAME: &str = "backrightodo";
pub const DEAD_WHEEL_PERP_NAME: &str = "frontodo";

pub const MATCH_TELEOP_SECONDS: f64 = 120.0;
pub const PLANNER_COLLECT_HANDLE_SEC: f64 = 1.5;
pub const PLANNER_SCORE_TOTAL_SEC: f64 = 7.0;
pub const PLANNER_FLOWER_TOTAL_SEC: f64 = 10.0;
pub const PLANNER_PARK_SEC: f64 = 2.0;
pub const PLANNER_OPPONENT_DISCOUNT: f64 = 0.5;
pub const PLANNER_ENDGAME_MARGIN_SEC: f64 = 8.0;

pub const INTAKE_JAM_CURRENT_A: f64 = 3.5;
pub const INTAKE_JAM_SUSTAIN_MS: f64 = 300.0;
pub const INTAKE_COUGH_MS: f64 = 450.0;
pub const INTAKE_MAX_COUGHS_PER_JAM: i32 = 3;
pub const TILT_GUARD_ENABLED: bool = false;
pub const TILT_GUARD_DEG: f64 = 28.0;

pub const SHADOW_PLANNER_ENABLED: bool = true;

pub const NECTAR_SCORE_MULTIPLIER: f64 = 2.0;
pub const ROBOT_SPEED_CM_PER_SEC: f64 = 100.0;
pub const FLYWHEEL_SPINUP_SEC: f64 = 2.0;
pub const FLYWHEEL_PRESPIN_BALL_COUNT: i32 = 2;

pub const MAX_BALLS_HELD: i32 = 4;
pub const POLLEN_VALUE: f64 = 1.0;
pub const NECTAR_VALUE: f64 = 2.0;
pub const PRIORITY_VALUE_WEIGHT: f64 = 1.0;
pub const PRIORITY_DISTANCE_WEIGHT: f64 = 1.0;
pub const LAST_SLOT_PREFER_HIGHEST_VALUE: bool = true;

pub const AUTONOMOUS_COLLECT_TIMEOUT_MS: f64 = 9000.0;
pub const PICKUP_CONFIRM_CM: f64 = 25.0;
pub const PICKUP_SETTLE_MS: f64 = 400.0;

pub const FLOWER_PULL_ENABLED: bool = true;
pub const FLOWER_APPROACH_CM: f64 = 25.0;
pub const FLOWER_PULL_TIMEOUT_MS: f64 = 6000.0;
pub const FLOWER_SETTLE_AFTER_PULL_MS: i64 = 600;

/// SDK operations used by the default flower-pull routine.
pub trait FlowerPullDevices {
    fn spin_intake(&mut self, power: f64);
    fn stop_intake(&mut self);
    fn poll_motor_event_loop(&mut self);
}

/// Reverses the intake for one second, polling before and after the wait.
///
/// The loader is intentionally untouched, matching the Kotlin default. An
/// Android adapter can replace the routine through [`set_flower_pull_routine`].
pub fn default_flower_pull_routine(devices: &mut dyn FlowerPullDevices) {
    devices.spin_intake(-1.0);
    devices.poll_motor_event_loop();
    std::thread::sleep(Duration::from_millis(1000));
    devices.stop_intake();
    devices.poll_motor_event_loop();
}

pub type FlowerPullRoutine = fn(&mut dyn FlowerPullDevices);

pub static FLOWER_PULL_ROUTINE: RwLock<FlowerPullRoutine> =
    RwLock::new(default_flower_pull_routine);

pub fn flower_pull(devices: &mut dyn FlowerPullDevices) {
    let routine = *FLOWER_PULL_ROUTINE
        .read()
        .unwrap_or_else(PoisonError::into_inner);
    routine(devices);
}

pub fn set_flower_pull_routine(routine: FlowerPullRoutine) {
    *FLOWER_PULL_ROUTINE
        .write()
        .unwrap_or_else(PoisonError::into_inner) = routine;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallType {
    Pollen,
    Nectar,
    Unknown,
}

pub const GROUND_CAM_NAME: &str = "Webcam Ground";
pub const HIGH_CAM_NAME: &str = "Webcam High";
pub const UP_CAM_NAME: &str = HIGH_CAM_NAME;
pub const FRONT_CAM_NAME: &str = GROUND_CAM_NAME;
pub const RR_IMU_NAME: &str = "imu";

pub const CAMERA_WIDTH_PIXELS: i32 = 800;
pub const CAMERA_HEIGHT_PIXELS: i32 = 448;
pub const GROUND_CAM_WIDTH: i32 = 640;
pub const GROUND_CAM_HEIGHT: i32 = 480;
pub const C270_DIAGONAL_FOV_DEGREES: f64 = 55.0;

pub fn c270_focal_length_pixels() -> f64 {
    focal_length_from_diagonal_fov(
        GROUND_CAM_WIDTH,
        GROUND_CAM_HEIGHT,
        C270_DIAGONAL_FOV_DEGREES,
    )
}

pub fn c270_horizontal_fov_degrees() -> f64 {
    horizontal_fov_from_diagonal(
        C270_DIAGONAL_FOV_DEGREES,
        GROUND_CAM_WIDTH as f64 / GROUND_CAM_HEIGHT as f64,
    )
}

fn focal_length_from_diagonal_fov(width: i32, height: i32, diagonal_fov_deg: f64) -> f64 {
    assert!(width > 0 && height > 0 && diagonal_fov_deg > 0.0 && diagonal_fov_deg < 180.0);
    let diagonal_px = (width as f64).hypot(height as f64);
    diagonal_px / (2.0 * (diagonal_fov_deg.to_radians() / 2.0).tan())
}

fn horizontal_fov_from_diagonal(diagonal_fov_deg: f64, aspect_ratio: f64) -> f64 {
    assert!(aspect_ratio > 0.0 && diagonal_fov_deg > 0.0 && diagonal_fov_deg < 180.0);
    let half_horizontal = (diagonal_fov_deg.to_radians() / 2.0).tan() * aspect_ratio
        / (1.0 + aspect_ratio * aspect_ratio).sqrt();
    (2.0 * half_horizontal.atan()).to_degrees()
}

pub const GROUND_CAM_TILT_FROM_VERTICAL_DEG: f64 = 25.0;
pub const POLLEN_PHYSICAL_WIDTH_MM: f64 = 71.12;
pub const NECTAR_PHYSICAL_WIDTH_MM: f64 = 91.44;
pub const APRILTAG_PHYSICAL_WIDTH_MM: f64 = 82.55;
pub const FLOWER_PHYSICAL_WIDTH_MM: f64 = 101.5;
pub const ROBOT_PHYSICAL_WIDTH_MM: f64 = 450.0;

pub const RED_HIVE_TAGS: [i32; 8] = [30, 31, 32, 33, 34, 35, 36, 37];
pub const BLUE_HIVE_TAGS: [i32; 8] = [38, 39, 40, 41, 42, 43, 44, 45];

pub const HIVE_CLUSTER_RED_SCORING_NAME: &str = "RED SCORING";
pub const HIVE_CLUSTER_RED_AUDIENCE_NAME: &str = "RED AUDIENCE";
pub const HIVE_CLUSTER_BLUE_AUDIENCE_NAME: &str = "BLUE AUDIENCE";
pub const HIVE_CLUSTER_BLUE_SCORING_NAME: &str = "BLUE SCORING";
pub const HIVE_CLUSTER_NAMES: [&str; 4] = [
    HIVE_CLUSTER_RED_SCORING_NAME,
    HIVE_CLUSTER_RED_AUDIENCE_NAME,
    HIVE_CLUSTER_BLUE_AUDIENCE_NAME,
    HIVE_CLUSTER_BLUE_SCORING_NAME,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TeamColor {
    Red = 0,
    Blue = 1,
}

impl TeamColor {
    fn from_stored(value: u8) -> Self {
        match value {
            0 => Self::Red,
            1 => Self::Blue,
            _ => Self::Red,
        }
    }
}

pub static SELECTED_TEAM: AtomicU8 = AtomicU8::new(TeamColor::Red as u8);

pub fn selected_team() -> TeamColor {
    TeamColor::from_stored(SELECTED_TEAM.load(Ordering::Relaxed))
}

pub fn set_selected_team(team: TeamColor) {
    SELECTED_TEAM.store(team as u8, Ordering::Relaxed);
}

pub fn team_tag_ids(team: TeamColor) -> &'static [i32; 8] {
    match team {
        TeamColor::Red => &RED_HIVE_TAGS,
        TeamColor::Blue => &BLUE_HIVE_TAGS,
    }
}

pub fn team_cluster_names(team: TeamColor) -> BTreeSet<&'static str> {
    match team {
        TeamColor::Red => BTreeSet::from([
            HIVE_CLUSTER_RED_SCORING_NAME,
            HIVE_CLUSTER_RED_AUDIENCE_NAME,
        ]),
        TeamColor::Blue => BTreeSet::from([
            HIVE_CLUSTER_BLUE_SCORING_NAME,
            HIVE_CLUSTER_BLUE_AUDIENCE_NAME,
        ]),
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Scalar(pub [f64; 4]);

impl Scalar {
    pub const fn new(v0: f64, v1: f64, v2: f64) -> Self {
        Self([v0, v1, v2, 0.0])
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorSpace {
    Hsv,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColorRange {
    pub color_space: ColorSpace,
    pub min: Scalar,
    pub max: Scalar,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HsvBand {
    pub min: Scalar,
    pub max: Scalar,
}

impl HsvBand {
    pub const fn new(min: Scalar, max: Scalar) -> Self {
        Self { min, max }
    }

    pub const fn to_color_range(self) -> ColorRange {
        ColorRange {
            color_space: ColorSpace::Hsv,
            min: self.min,
            max: self.max,
        }
    }
}

pub const POLLEN_HSV_BAND: HsvBand = HsvBand::new(
    Scalar::new(14.0, 100.0, 100.0),
    Scalar::new(35.0, 255.0, 255.0),
);
pub const POLLEN_HSV_RANGE: ColorRange = POLLEN_HSV_BAND.to_color_range();
pub const NECTAR_BLUE_HSV_BAND: HsvBand = HsvBand::new(
    Scalar::new(100.0, 100.0, 100.0),
    Scalar::new(140.0, 255.0, 255.0),
);
pub const NECTAR_BLUE_HSV_RANGE: ColorRange = NECTAR_BLUE_HSV_BAND.to_color_range();
pub const NECTAR_RED_HSV_BAND: HsvBand = HsvBand::new(
    Scalar::new(0.0, 100.0, 100.0),
    Scalar::new(12.0, 255.0, 255.0),
);
pub const NECTAR_RED_HSV_RANGE: ColorRange = NECTAR_RED_HSV_BAND.to_color_range();
pub const NECTAR_RED_WRAP_HSV_BAND: HsvBand = HsvBand::new(
    Scalar::new(168.0, 100.0, 100.0),
    Scalar::new(180.0, 255.0, 255.0),
);
pub const NECTAR_RED_WRAP_HSV_RANGE: ColorRange = NECTAR_RED_WRAP_HSV_BAND.to_color_range();
pub const FLOWER_GREEN_HSV_BAND: HsvBand = HsvBand::new(
    Scalar::new(45.0, 50.0, 50.0),
    Scalar::new(80.0, 255.0, 255.0),
);
pub const FLOWER_GREEN_HSV_RANGE: ColorRange = FLOWER_GREEN_HSV_BAND.to_color_range();
pub const ROBOT_DARK_HSV_BAND: HsvBand =
    HsvBand::new(Scalar::new(0.0, 0.0, 0.0), Scalar::new(180.0, 120.0, 90.0));
pub const ROBOT_DARK_HSV_RANGE: ColorRange = ROBOT_DARK_HSV_BAND.to_color_range();
pub const MIN_ROBOT_CONTOUR_AREA: f64 = 4000.0;

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn nominal_c270_intrinsics_match_camera_optics() {
        close(c270_focal_length_pixels(), 768.39, 0.01);
        close(c270_horizontal_fov_degrees(), 45.22, 0.01);
    }

    #[test]
    fn alliance_selection_never_mixes_hive_ids_or_clusters() {
        assert_eq!(team_tag_ids(TeamColor::Red), &RED_HIVE_TAGS);
        assert_eq!(team_tag_ids(TeamColor::Blue), &BLUE_HIVE_TAGS);
        assert!(
            team_tag_ids(TeamColor::Red)
                .iter()
                .all(|id| !BLUE_HIVE_TAGS.contains(id))
        );
        assert_eq!(
            team_cluster_names(TeamColor::Red),
            BTreeSet::from([
                HIVE_CLUSTER_RED_AUDIENCE_NAME,
                HIVE_CLUSTER_RED_SCORING_NAME
            ])
        );
        assert_eq!(
            team_cluster_names(TeamColor::Blue),
            BTreeSet::from([
                HIVE_CLUSTER_BLUE_AUDIENCE_NAME,
                HIVE_CLUSTER_BLUE_SCORING_NAME
            ])
        );
    }

    #[test]
    fn red_hue_wrap_and_other_hsv_bands_are_preserved() {
        assert_eq!(NECTAR_RED_HSV_BAND.min.0[0], 0.0);
        assert_eq!(NECTAR_RED_HSV_BAND.max.0[0], 12.0);
        assert_eq!(NECTAR_RED_WRAP_HSV_BAND.min.0[0], 168.0);
        assert_eq!(NECTAR_RED_WRAP_HSV_BAND.max.0[0], 180.0);
        assert_eq!(POLLEN_HSV_RANGE.color_space, ColorSpace::Hsv);
        assert_eq!(ROBOT_DARK_HSV_RANGE.max.0, [180.0, 120.0, 90.0, 0.0]);
    }

    #[test]
    fn defaults_match_the_production_configuration() {
        assert!(DEBUG_MODE.load(Ordering::Relaxed));
        assert_eq!(selected_team(), TeamColor::Red);
        assert_eq!(NN_DETECTOR_MODE, NnMode::Advisory);
        assert_eq!(MAX_BALLS_HELD, 4);
        assert_eq!(SHOOTER_CALIBRATION_RPM[0], FLYWHEEL_MOTOR_MAX_RPM);
        assert_eq!(
            *SHOOTER_CALIBRATION_DISTANCE_CM
                .read()
                .unwrap_or_else(PoisonError::into_inner),
            [0.0; 6]
        );
    }
}
