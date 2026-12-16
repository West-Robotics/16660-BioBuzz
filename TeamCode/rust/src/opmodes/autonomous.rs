//! BioBuzz autonomous phase machine.
//!
//! This is a deterministic port of `BioBuzzAutonomous.kt`. Every hardware
//! interaction is represented by an input snapshot or an output command. The
//! [`AutonomyModel`], [`HiveModel`], and [`ShotModel`] traits are deliberately
//! narrow composition points for `crate::autonomy`, `crate::hive_scoring`, and
//! `crate::neural`; no FTC, NextFTC, JNI, or Android type enters the state
//! machine.

use crate::autonomy::{PlannerAction, PlannerDecision, Sighting, TrackedObject};
use crate::globals::{self, TeamColor};
use crate::hardware::HardwareProbeReport;
use crate::hive_scoring::{HiveScoringConfig, HiveTarget, ScoringZone, ShooterModel};
use crate::hopper_inventory::HopperInventory;
use crate::motors::{FlyWheel, Loader, LoaderPhase, ServoOutput, ShotState};
use crate::neural::ShotPredictor;
use crate::roadrunner::{Pose2d, PoseVelocity2d};
use crate::terminal_pickup_controller::{
    TerminalPickupController, TerminalPickupPhase, TerminalPickupTargetState,
};

pub const OPMODE_NAME: &str = "BioBuzz Autonomous";
pub const OPMODE_GROUP: &str = "Auto";
pub const PARK_BACKOFF_IN: f64 = 12.0;

const INCH_TO_CM: f64 = 2.54;
const SHOT_RECOVERY_NANOS: i64 = (globals::SHOT_RECOVERY_TIMEOUT_MS * 1e6) as i64;
const FLOWER_SETTLE_NANOS: i64 = globals::FLOWER_SETTLE_AFTER_PULL_MS * 1_000_000;
const HIVE_MEMORY_MIN_CONFIDENCE: f64 = 0.2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoPhase {
    WaitingForHardware,
    HardwareUnavailable,
    AwaitingStart,
    Collect,
    FlowerApproach,
    FlowerPull,
    FlowerSettle,
    Polish,
    Align,
    ValidateFireTarget,
    FireSpinUp,
    FireFeed,
    FireRecover,
    Park,
    Complete,
    Stopped,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotPose {
    pub x_in: f64,
    pub y_in: f64,
    pub heading_rad: f64,
}

impl RobotPose {
    pub fn x_cm(self) -> f64 {
        self.x_in * INCH_TO_CM
    }

    pub fn y_cm(self) -> f64 {
        self.y_in * INCH_TO_CM
    }
}

impl Default for RobotPose {
    fn default() -> Self {
        Pose2d::default().into()
    }
}

impl From<Pose2d> for RobotPose {
    fn from(pose: Pose2d) -> Self {
        Self {
            x_in: pose.position.x,
            y_in: pose.position.y,
            heading_rad: pose.heading.log(),
        }
    }
}

impl From<RobotPose> for Pose2d {
    fn from(pose: RobotPose) -> Self {
        Self::new(pose.x_in, pose.y_in, pose.heading_rad)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DriveVelocity {
    /// Road Runner forward inches/second-scaled power.
    pub forward: f64,
    /// Road Runner left-positive lateral power.
    pub strafe: f64,
    /// Road Runner counter-clockwise-positive angular power.
    pub turn: f64,
}

impl DriveVelocity {
    pub const ZERO: Self = Self {
        forward: 0.0,
        strafe: 0.0,
        turn: 0.0,
    };
}

impl From<DriveVelocity> for PoseVelocity2d {
    fn from(drive: DriveVelocity) -> Self {
        Self::new(drive.forward, drive.strafe, drive.turn)
    }
}

impl From<PoseVelocity2d> for DriveVelocity {
    fn from(drive: PoseVelocity2d) -> Self {
        Self {
            forward: drive.linear_vel.x,
            strafe: drive.linear_vel.y,
            turn: drive.ang_vel,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParkTrajectory {
    pub start: RobotPose,
    pub target_x_in: f64,
    pub target_y_in: f64,
    pub constant_heading_rad: f64,
}

impl ParkTrajectory {
    pub fn start_pose(self) -> Pose2d {
        self.start.into()
    }

    pub fn target_pose(self) -> Pose2d {
        Pose2d::new(
            self.target_x_in,
            self.target_y_in,
            self.constant_heading_rad,
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveCommand {
    Powers(DriveVelocity),
    /// The crate::vision guidance command owns drive powers for this tick.
    VisionGuidance,
    /// The crate::roadrunner action owns drive powers for this tick.
    RoadRunnerAction,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum IntakeCommand {
    Hold,
    /// Let crate::hardware::IntakeJamGuard own intake power and cough behavior.
    JamGuard,
    Spin(f64),
    Stop,
    /// Match collectBalls' normal cleanup: update(false), then stop.
    StopAndResetJamGuard,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoaderCommand {
    Hold,
    Home,
    Stroke,
    Retract,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoaderStage {
    Home,
    Stroking,
    Stroked,
    Retracting,
}

impl From<LoaderPhase> for LoaderStage {
    fn from(phase: LoaderPhase) -> Self {
        match phase {
            LoaderPhase::Home => Self::Home,
            LoaderPhase::Stroking => Self::Stroking,
            LoaderPhase::Stroked => Self::Stroked,
            LoaderPhase::Retracting => Self::Retracting,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShotVerdict {
    Idle,
    Armed,
    Confirmed,
    Missed,
}

impl From<ShotState> for ShotVerdict {
    fn from(state: ShotState) -> Self {
        match state {
            ShotState::Idle => Self::Idle,
            ShotState::Armed => Self::Armed,
            ShotState::Confirmed => Self::Confirmed,
            ShotState::Missed => Self::Missed,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlywheelFrame {
    pub left_present: bool,
    pub right_present: bool,
    pub stalled: bool,
    pub left_rpm: f64,
    pub right_rpm: f64,
}

impl FlywheelFrame {
    pub fn at_speed(self, target_rpm: f64) -> bool {
        if self.stalled || (!self.left_present && !self.right_present) {
            return false;
        }
        let tolerance = globals::FLYWHEEL_SPEED_TOLERANCE_RPM;
        (!self.left_present || (self.left_rpm - target_rpm).abs() <= tolerance)
            && (!self.right_present || (self.right_rpm - target_rpm).abs() <= tolerance)
    }

    pub fn average_rpm(self) -> f64 {
        match (self.left_present, self.right_present) {
            (true, true) => (self.left_rpm + self.right_rpm) / 2.0,
            (true, false) => self.left_rpm,
            (false, true) => self.right_rpm,
            (false, false) => 0.0,
        }
    }
}

impl Default for FlywheelFrame {
    fn default() -> Self {
        Self {
            left_present: true,
            right_present: true,
            stalled: false,
            left_rpm: 0.0,
            right_rpm: 0.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlywheelStatus {
    pub frame: FlywheelFrame,
    pub stall_side: String,
}

impl FlywheelStatus {
    pub fn from_flywheel(flywheel: &FlyWheel) -> Self {
        Self {
            frame: FlywheelFrame {
                left_present: flywheel.fly_wheel_left.is_some(),
                right_present: flywheel.fly_wheel_right.is_some(),
                stalled: flywheel.stalled(),
                left_rpm: flywheel
                    .fly_wheel_left
                    .as_ref()
                    .map(|motor| motor.rpm_or_zero())
                    .unwrap_or(0.0),
                right_rpm: flywheel
                    .fly_wheel_right
                    .as_ref()
                    .map(|motor| motor.rpm_or_zero())
                    .unwrap_or(0.0),
            },
            stall_side: flywheel.stall_side().to_owned(),
        }
    }
}

impl Default for FlywheelStatus {
    fn default() -> Self {
        Self {
            frame: FlywheelFrame::default(),
            stall_side: "NONE".to_owned(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoaderFrame {
    pub busy: bool,
    pub phase: LoaderStage,
}

impl LoaderFrame {
    pub fn from_loader<S: ServoOutput>(loader: &mut Loader<S>, now_nanos: i64) -> Self {
        Self {
            busy: loader.busy_at(now_nanos),
            phase: loader.phase_at(now_nanos).into(),
        }
    }
}

impl Default for LoaderFrame {
    fn default() -> Self {
        Self {
            busy: false,
            phase: LoaderStage::Home,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct RelativeTarget {
    pub label: String,
    pub distance_cm: f64,
    /// Positive means right of the robot centerline.
    pub bearing_deg: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum AutoLogValue {
    Bool(bool),
    Integer(i64),
    Float(f64),
    Text(String),
    Null,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AutoEvent {
    pub name: String,
    pub fields: Vec<(String, AutoLogValue)>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AutoTelemetry {
    pub caption: Option<String>,
    pub text: String,
}

impl AutoTelemetry {
    pub fn line(text: impl Into<String>) -> Self {
        Self {
            caption: None,
            text: text.into(),
        }
    }

    pub fn text(caption: impl Into<String>, text: impl Into<String>) -> Self {
        Self {
            caption: Some(caption.into()),
            text: text.into(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AutoBlackBoxRecord {
    pub pose_x_cm: f64,
    pub pose_y_cm: f64,
    pub heading_rad: f64,
    pub hive_cm: Option<f64>,
    pub hive_bearing_deg: Option<f64>,
    pub flywheel_left_rpm: f64,
    pub flywheel_right_rpm: f64,
    pub battery_volts: f64,
    /// Adapter must additionally call WorldModel::log_to_black_box.
    pub include_world_model: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AutoInput {
    pub now_nanos: i64,
    pub hardware: HardwareProbeReport,
    pub started: bool,
    pub stop_requested: bool,
    pub op_mode_is_active: bool,
    pub dpad_left: bool,
    pub dpad_right: bool,
    pub pose: RobotPose,
    /// BallLocator.sightings(), after NeuralReferee authority has been applied
    /// by crate::vision / crate::neural.
    pub sightings: Vec<Sighting>,
    pub visible_robots: Vec<RelativeTarget>,
    pub nearest_flower: Option<RelativeTarget>,
    /// HiveScoring.update() for the selected alliance, or None when disabled,
    /// stale, or absent. The adapter must not substitute another alliance.
    pub hive_target: Option<HiveTarget>,
    pub intake_jammed: bool,
    pub pickup_current_bump: bool,
    pub flywheel: FlywheelStatus,
    pub loader: LoaderFrame,
    /// Latest crate::motors::ShotDetector::update() result while armed.
    pub shot_verdict: ShotVerdict,
    pub guidance_done: bool,
    pub trajectory_running: bool,
    /// Set after the adapter returns from globals::flower_pull.
    pub flower_pull_complete: bool,
    pub battery_volts: f64,
    pub camera_mode: String,
    pub vision_correction_enabled: bool,
    pub roadrunner_untuned: bool,
    pub neural_telemetry: Vec<AutoTelemetry>,
    pub vision_telemetry: Vec<AutoTelemetry>,
}

impl Default for AutoInput {
    fn default() -> Self {
        Self {
            now_nanos: 0,
            hardware: HardwareProbeReport {
                drive_motors: false,
                up_camera: false,
                front_camera: false,
                imu: false,
                flywheel_left: false,
                flywheel_right: false,
                intake_motor: false,
                loader_servo: false,
            },
            started: false,
            stop_requested: false,
            op_mode_is_active: false,
            dpad_left: false,
            dpad_right: false,
            pose: RobotPose::default(),
            sightings: Vec::new(),
            visible_robots: Vec::new(),
            nearest_flower: None,
            hive_target: None,
            intake_jammed: false,
            pickup_current_bump: false,
            flywheel: FlywheelStatus::default(),
            loader: LoaderFrame::default(),
            shot_verdict: ShotVerdict::Idle,
            guidance_done: false,
            trajectory_running: false,
            flower_pull_complete: false,
            battery_volts: 0.0,
            camera_mode: String::new(),
            vision_correction_enabled: false,
            roadrunner_untuned: false,
            neural_telemetry: Vec::new(),
            vision_telemetry: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum GuidanceCommand {
    Hold,
    Start,
    Execute,
    EndNaturally,
    EndInterrupted,
}

#[derive(Debug, Clone, PartialEq)]
pub enum TrajectoryCommand {
    Hold,
    Start(ParkTrajectory),
    Run,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AutoOutput {
    pub drive: DriveCommand,
    pub intake: IntakeCommand,
    /// None holds the previous RPM setpoint; Some(0.0) is not used for stop.
    pub flywheel_rpm: Option<f64>,
    pub stop_flywheel: bool,
    pub loader: LoaderCommand,
    pub set_april_tags_enabled: Option<bool>,
    pub publish_overlay: bool,
    pub overlay_target: Option<HiveTarget>,
    pub guidance: GuidanceCommand,
    pub trajectory: TrajectoryCommand,
    pub run_flower_pull: bool,
    pub arm_shot_detector: bool,
    pub poll_motor_event_loop: bool,
    pub initialize_hardware: bool,
    pub start_blackbox: bool,
    pub stop_blackbox: bool,
    pub log_hardware_probe: bool,
    pub ensure_shot_predictor_loaded: bool,
    pub reset_neural_stats: bool,
    pub close_vision: bool,
    pub start_now: bool,
    pub sleep_ms: i64,
    pub events: Vec<AutoEvent>,
    pub telemetry: Vec<AutoTelemetry>,
    pub blackbox_record: Option<AutoBlackBoxRecord>,
    pub done: bool,
}

impl Default for AutoOutput {
    fn default() -> Self {
        Self {
            drive: DriveCommand::Powers(DriveVelocity::ZERO),
            intake: IntakeCommand::Hold,
            flywheel_rpm: None,
            stop_flywheel: false,
            loader: LoaderCommand::Hold,
            set_april_tags_enabled: None,
            publish_overlay: false,
            overlay_target: None,
            guidance: GuidanceCommand::Hold,
            trajectory: TrajectoryCommand::Hold,
            run_flower_pull: false,
            arm_shot_detector: false,
            poll_motor_event_loop: false,
            initialize_hardware: false,
            start_blackbox: false,
            stop_blackbox: false,
            log_hardware_probe: false,
            ensure_shot_predictor_loaded: false,
            reset_neural_stats: false,
            close_vision: false,
            start_now: false,
            sleep_ms: 0,
            events: Vec::new(),
            telemetry: Vec::new(),
            blackbox_record: None,
            done: false,
        }
    }
}

impl AutoOutput {
    fn running() -> Self {
        Self {
            poll_motor_event_loop: true,
            ..Self::default()
        }
    }

    /// Combines commands produced by two phase transitions in the same tick.
    /// Safety/logging commands are sticky, while the new phase owns ordinary
    /// motion and mechanism commands. In particular, collecting again must not
    /// erase fire_done/cycle_done or revive a flywheel that was just stopped.
    fn merge_transition(mut previous: Self, next: Self) -> Self {
        previous.drive = next.drive;
        previous.intake = next.intake;
        previous.stop_flywheel |= next.stop_flywheel;
        previous.flywheel_rpm = if previous.stop_flywheel {
            None
        } else {
            next.flywheel_rpm.or(previous.flywheel_rpm)
        };
        if next.loader != LoaderCommand::Hold {
            previous.loader = next.loader;
        }
        previous.set_april_tags_enabled = next
            .set_april_tags_enabled
            .or(previous.set_april_tags_enabled);
        previous.publish_overlay |= next.publish_overlay;
        previous.overlay_target = next.overlay_target.or(previous.overlay_target);
        if next.guidance != GuidanceCommand::Hold {
            previous.guidance = next.guidance;
        }
        if next.trajectory != TrajectoryCommand::Hold {
            previous.trajectory = next.trajectory;
        }
        previous.run_flower_pull |= next.run_flower_pull;
        previous.arm_shot_detector |= next.arm_shot_detector;
        previous.poll_motor_event_loop |= next.poll_motor_event_loop;
        previous.initialize_hardware |= next.initialize_hardware;
        previous.start_blackbox |= next.start_blackbox;
        previous.stop_blackbox |= next.stop_blackbox;
        previous.log_hardware_probe |= next.log_hardware_probe;
        previous.ensure_shot_predictor_loaded |= next.ensure_shot_predictor_loaded;
        previous.reset_neural_stats |= next.reset_neural_stats;
        previous.close_vision |= next.close_vision;
        previous.start_now |= next.start_now;
        previous.sleep_ms = previous.sleep_ms.max(next.sleep_ms);
        previous.events.extend(next.events);
        previous.telemetry.extend(next.telemetry);
        previous.blackbox_record = next.blackbox_record.or(previous.blackbox_record);
        previous.done |= next.done;
        previous
    }
}

/// Read-only tuning values sourced from crate::hive_scoring::HiveScoringConfig.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HiveTuning {
    pub shoot_min_range_cm: f64,
    pub shoot_max_bearing_deg: f64,
    pub range_center_cm: f64,
    pub range_gain: f64,
    pub bearing_gain: f64,
    pub assist_max_power: f64,
    pub search_turn_power: f64,
    pub align_timeout_ms: f64,
    pub capture_approach_cm: f64,
    pub capture_range_gain: f64,
    pub capture_bearing_gain: f64,
}

/// Pure known-target behavior supplied by crate::hive_scoring::HiveScoring.
pub trait HiveModel {
    fn tuning(&self) -> HiveTuning;
    fn zone_of(&self, target: Option<&HiveTarget>) -> ScoringZone;
    fn range_correction(&self, target: &HiveTarget) -> (f64, f64);
}

/// Shooter curve plus neural authority supplied by crate::hive_scoring::ShooterModel
/// and crate::neural::ShotPredictor. Mutable access lets the same composition
/// object retain the neural predictor's adjustment/throttling state.
pub trait ShotModel {
    fn effective_max_range_cm(&mut self) -> f64;
    fn summary(&mut self) -> String;
    fn rpm_for_distance(&mut self, distance_cm: f64) -> f64;
    fn adjust_rpm(&mut self, rpm: f64, distance_cm: f64, battery_volts: f64) -> f64;
}

/// Production hive implementation: all zone/range decisions remain in the
/// shared crate::hive_scoring functions.
#[derive(Debug, Default, Clone, Copy)]
pub struct CrateHiveModel;

impl HiveModel for CrateHiveModel {
    fn tuning(&self) -> HiveTuning {
        HiveTuning {
            shoot_min_range_cm: HiveScoringConfig::SHOOT_MIN_RANGE_CM,
            shoot_max_bearing_deg: HiveScoringConfig::SHOOT_MAX_BEARING_DEG,
            range_center_cm: HiveScoringConfig::RANGE_CENTER_CM,
            range_gain: HiveScoringConfig::RANGE_GAIN,
            bearing_gain: HiveScoringConfig::BEARING_GAIN,
            assist_max_power: HiveScoringConfig::ASSIST_MAX_POWER,
            search_turn_power: HiveScoringConfig::SEARCH_TURN_POWER,
            align_timeout_ms: HiveScoringConfig::ALIGN_TIMEOUT_MS,
            capture_approach_cm: HiveScoringConfig::CAPTURE_APPROACH_CM,
            capture_range_gain: HiveScoringConfig::CAPTURE_RANGE_GAIN,
            capture_bearing_gain: HiveScoringConfig::CAPTURE_BEARING_GAIN,
        }
    }

    fn zone_of(&self, target: Option<&HiveTarget>) -> ScoringZone {
        crate::hive_scoring::zone_of(target)
    }

    fn range_correction(&self, target: &HiveTarget) -> (f64, f64) {
        crate::hive_scoring::range_correction(Some(target))
    }
}

/// Production shot implementation. The adapter loads `predictor` from the
/// configured JSON asset before start; this type then applies the shared
/// neural mode, confidence threshold, and adjustment limit on every shot.
pub struct CrateShotModel {
    pub shooter: ShooterModel,
    pub predictor: ShotPredictor,
}

impl CrateShotModel {
    pub fn new(shooter: ShooterModel, predictor: ShotPredictor) -> Self {
        Self { shooter, predictor }
    }
}

impl Default for CrateShotModel {
    fn default() -> Self {
        Self::new(ShooterModel::new(), ShotPredictor::new())
    }
}

impl ShotModel for CrateShotModel {
    fn effective_max_range_cm(&mut self) -> f64 {
        self.shooter.effective_max_range_cm()
    }

    fn summary(&mut self) -> String {
        self.shooter.summary()
    }

    fn rpm_for_distance(&mut self, distance_cm: f64) -> f64 {
        self.shooter.rpm_for_distance(distance_cm)
    }

    fn adjust_rpm(&mut self, rpm: f64, distance_cm: f64, battery_volts: f64) -> f64 {
        self.predictor.adjust_rpm(
            rpm,
            distance_cm,
            battery_volts,
            globals::SHOT_PREDICTOR_MODE,
            globals::SHOT_PREDICTOR_MIN_CONFIDENCE,
            globals::SHOT_PREDICTOR_MAX_ADJUST,
        )
    }
}

/// World/planner composition API. The production adapter owns one
/// crate::autonomy::WorldModel and replaces StrategicPlanner at every
/// `reset_planner`, matching the fresh planner in each Kotlin collectBalls call.
pub trait AutonomyModel {
    fn reset_planner(&mut self);
    fn decide(
        &mut self,
        balls_held: i32,
        time_remaining_sec: f64,
        robot_x_cm: f64,
        robot_y_cm: f64,
    ) -> PlannerDecision;
    fn update(
        &mut self,
        sightings: &[Sighting],
        pose_x_cm: f64,
        pose_y_cm: f64,
        heading_rad: f64,
        now_nanos: i64,
    );
    fn update_hive(
        &mut self,
        target: Option<&HiveTarget>,
        pose_x_cm: f64,
        pose_y_cm: f64,
        heading_rad: f64,
        now_nanos: i64,
    );
    fn track_by_id(&self, id: i32) -> Option<TrackedObject>;
    fn flowers(&self) -> Vec<TrackedObject>;
    fn opponents(&self) -> Vec<TrackedObject>;
    fn remove_ball(&mut self, id: i32);
    fn invalidate_ball(&mut self, id: i32, reason: &str);
    fn hive(&self) -> Option<(f64, f64)>;
    fn hive_confidence(&self) -> f64;
    fn summary(&self) -> String;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FireResult {
    pub attempted: i32,
    pub confirmed: i32,
}

#[derive(Debug, Clone)]
struct CollectState {
    deadline_nanos: i64,
    max_to_collect: i32,
    already_held: i32,
    collected: i32,
    committed_id: Option<i32>,
    challenger_id: Option<i32>,
    challenger_wins: i32,
    dodge_sign: i32,
    dodge_until_nanos: i64,
    blocked_since_nanos: i64,
}

impl CollectState {
    fn new(deadline_nanos: i64, max_to_collect: i32, already_held: i32) -> Self {
        Self {
            deadline_nanos,
            max_to_collect,
            already_held,
            collected: 0,
            committed_id: None,
            challenger_id: None,
            challenger_wins: 0,
            dodge_sign: 0,
            dodge_until_nanos: 0,
            blocked_since_nanos: 0,
        }
    }
}

#[derive(Debug, Clone)]
struct FireState {
    requested: i32,
    rpm: f64,
    deadline_nanos: i64,
    attempted: i32,
    confirmed: i32,
    stroking: bool,
    armed: bool,
    recover_by_nanos: i64,
}

#[derive(Debug, Clone)]
pub struct BioBuzzAutonomous {
    phase: AutoPhase,
    alliance: TeamColor,
    start_nanos: i64,
    cycle: i32,
    inventory: HopperInventory,
    terminal_pickup: TerminalPickupController,
    collect: Option<CollectState>,
    phase_deadline_nanos: i64,
    phase_started_nanos: i64,
    fire: Option<FireState>,
    last_pose: RobotPose,
}

impl BioBuzzAutonomous {
    pub fn new() -> Self {
        Self {
            phase: AutoPhase::WaitingForHardware,
            alliance: globals::selected_team(),
            start_nanos: 0,
            cycle: 0,
            inventory: HopperInventory::new(),
            terminal_pickup: TerminalPickupController::new(),
            collect: None,
            phase_deadline_nanos: 0,
            phase_started_nanos: 0,
            fire: None,
            last_pose: RobotPose::default(),
        }
    }

    pub fn phase(&self) -> AutoPhase {
        self.phase
    }

    pub fn alliance(&self) -> TeamColor {
        self.alliance
    }

    pub fn cycle(&self) -> i32 {
        self.cycle
    }

    pub fn balls_held(&self) -> i32 {
        self.inventory.held()
    }

    pub fn total_scored(&self) -> i32 {
        self.inventory.total_scored()
    }

    pub fn remaining_sec(&self, now_nanos: i64) -> f64 {
        if self.start_nanos == 0 {
            return globals::AUTONOMY_PERIOD_SEC;
        }
        (globals::AUTONOMY_PERIOD_SEC - elapsed_sec(self.start_nanos, now_nanos)).max(0.0)
    }

    /// Probe gate. The adapter constructs vision, drive, and mechanisms only
    /// when `initialize_hardware` is true, just as the Kotlin boot probe does.
    pub fn initialize(&mut self, input: &AutoInput) -> AutoOutput {
        if !input.hardware.full_autonomy() {
            self.phase = AutoPhase::HardwareUnavailable;
            let mut output = AutoOutput {
                start_blackbox: true,
                log_hardware_probe: true,
                sleep_ms: 50,
                ..AutoOutput::default()
            };
            output.events.push(event("autonomy_unavailable", &[]));
            output.telemetry = unavailable_telemetry(&input.hardware);
            return output;
        }

        self.phase = AutoPhase::AwaitingStart;
        let mut output = AutoOutput {
            initialize_hardware: true,
            start_blackbox: true,
            log_hardware_probe: true,
            ensure_shot_predictor_loaded: true,
            reset_neural_stats: true,
            loader: LoaderCommand::Home,
            ..AutoOutput::default()
        };
        output.events.push(event(
            "nn_model",
            &[
                (
                    "version",
                    AutoLogValue::Text(globals::NN_MODEL_VERSION.to_owned()),
                ),
                (
                    "detectorMode",
                    AutoLogValue::Text(format!("{:?}", globals::NN_DETECTOR_MODE).to_uppercase()),
                ),
                (
                    "shotPredictorMode",
                    AutoLogValue::Text(
                        format!("{:?}", globals::SHOT_PREDICTOR_MODE).to_uppercase(),
                    ),
                ),
            ],
        ));
        output
    }

    /// INIT configuration: left has priority if both D-pad buttons are held.
    pub fn init_step<H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        hive: &H,
        shot: &mut S,
    ) -> AutoOutput {
        if self.phase == AutoPhase::WaitingForHardware {
            return self.initialize(input);
        }
        if self.phase == AutoPhase::HardwareUnavailable {
            if input.stop_requested {
                self.phase = AutoPhase::Stopped;
                return AutoOutput {
                    stop_blackbox: true,
                    done: true,
                    ..AutoOutput::default()
                };
            }
            return AutoOutput {
                sleep_ms: 50,
                telemetry: unavailable_telemetry(&input.hardware),
                ..AutoOutput::default()
            };
        }
        if input.stop_requested {
            self.phase = AutoPhase::Stopped;
            return self.safe_stop_output(false);
        }
        if self.phase != AutoPhase::AwaitingStart {
            return AutoOutput::default();
        }

        if input.dpad_left {
            self.alliance = TeamColor::Red;
            globals::set_selected_team(TeamColor::Red);
        } else if input.dpad_right {
            self.alliance = TeamColor::Blue;
            globals::set_selected_team(TeamColor::Blue);
        }
        let tuning = hive.tuning();
        let mut output = AutoOutput {
            start_now: input.started,
            ..AutoOutput::default()
        };
        output.telemetry = init_telemetry(input, self.alliance, &tuning, shot);
        output
    }

    /// Starts the 30-second clock and the first collection cycle.
    pub fn start<W: AutonomyModel>(&mut self, now_nanos: i64, world: &mut W) -> AutoOutput {
        if self.phase != AutoPhase::AwaitingStart {
            return AutoOutput::default();
        }
        self.start_nanos = now_nanos;
        self.begin_cycle(now_nanos, world)
    }

    /// Advances one control tick. The adapter should poll NextFTC, update the
    /// Road Runner pose, feed that pose to vision, update flywheel/jam/pickup
    /// sensors, and sample hive/ball detectors before calling this method.
    pub fn update<W: AutonomyModel, H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        shot: &mut S,
    ) -> AutoOutput {
        self.last_pose = input.pose;
        if !input.op_mode_is_active || input.stop_requested {
            let output = self.safe_stop_output(true);
            self.phase = AutoPhase::Stopped;
            return output;
        }

        let report_now = matches!(
            self.phase,
            AutoPhase::Collect
                | AutoPhase::FlowerApproach
                | AutoPhase::Polish
                | AutoPhase::Align
                | AutoPhase::FireFeed
                | AutoPhase::FireRecover
                | AutoPhase::Park
        );
        let mut output = AutoOutput::running();
        if report_now {
            self.report(input, world, hive, shot, &mut output);
        }

        match self.phase {
            AutoPhase::Collect => self.update_collect(input, world, hive, output),
            AutoPhase::FlowerApproach => self.update_flower(input, world, hive, output),
            AutoPhase::FlowerPull => {
                if input.flower_pull_complete {
                    self.phase = AutoPhase::FlowerSettle;
                    self.phase_started_nanos = input.now_nanos;
                    output.intake = IntakeCommand::Spin(1.0);
                }
                output
            }
            AutoPhase::FlowerSettle => {
                output.intake = IntakeCommand::Spin(1.0);
                if elapsed_nanos(self.phase_started_nanos, input.now_nanos) >= FLOWER_SETTLE_NANOS {
                    output.intake = IntakeCommand::Stop;
                    self.after_flower(true, input.now_nanos, world, output)
                } else {
                    output
                }
            }
            AutoPhase::Polish => {
                output.drive = DriveCommand::VisionGuidance;
                if input.guidance_done {
                    output.guidance = GuidanceCommand::EndNaturally;
                    self.after_polish(input, world, hive, shot, output)
                } else {
                    output.guidance = GuidanceCommand::Execute;
                    output
                }
            }
            AutoPhase::Align => self.update_align(input, world, hive, shot, output),
            AutoPhase::ValidateFireTarget => self.begin_fire(input, world, hive, shot, output),
            AutoPhase::FireSpinUp => self.update_fire_spin_up(input, world, output),
            AutoPhase::FireFeed => self.update_fire_feed(input, world, output),
            AutoPhase::FireRecover => self.update_fire_recover(input, output),
            AutoPhase::Park => {
                if input.trajectory_running {
                    output.drive = DriveCommand::RoadRunnerAction;
                    output.trajectory = TrajectoryCommand::Run;
                    output
                } else {
                    self.phase = AutoPhase::Complete;
                    self.safe_stop_output(true)
                }
            }
            AutoPhase::Complete | AutoPhase::Stopped => AutoOutput {
                done: true,
                ..AutoOutput::default()
            },
            AutoPhase::WaitingForHardware
            | AutoPhase::HardwareUnavailable
            | AutoPhase::AwaitingStart => output,
        }
    }

    fn begin_cycle<W: AutonomyModel>(&mut self, now_nanos: i64, world: &mut W) -> AutoOutput {
        self.cycle += 1;
        world.reset_planner();
        let deadline = self.deadline_nanos(
            now_nanos,
            globals::AUTONOMOUS_COLLECT_TIMEOUT_MS,
            globals::AUTONOMY_PARK_RESERVE_SEC + globals::AUTONOMY_FIRE_RESERVE_SEC,
        );
        self.collect = Some(CollectState::new(
            deadline,
            self.inventory.remaining_capacity(),
            self.inventory.held(),
        ));
        self.fire = None;
        self.phase = AutoPhase::Collect;
        let mut output = AutoOutput::running();
        output.set_april_tags_enabled = Some(false);
        output.intake = IntakeCommand::JamGuard;
        output.events.push(event(
            "cycle_start",
            &[
                ("cycle", AutoLogValue::Integer(self.cycle as i64)),
                (
                    "remainingSec",
                    AutoLogValue::Float(self.remaining_sec(now_nanos)),
                ),
            ],
        ));
        output.events.push(event(
            "phase",
            &[("name", AutoLogValue::Text("1-collect".to_owned()))],
        ));
        output
            .telemetry
            .push(AutoTelemetry::text("AUTO CYCLE", self.cycle.to_string()));
        output.telemetry.push(AutoTelemetry::text(
            "Clock",
            format!("{:.1}s left", self.remaining_sec(now_nanos)),
        ));
        output
    }

    fn update_collect<W: AutonomyModel, H: HiveModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        mut output: AutoOutput,
    ) -> AutoOutput {
        let Some(mut state) = self.collect.take() else {
            let next = self.begin_cycle(input.now_nanos, world);
            return AutoOutput::merge_transition(output, next);
        };
        output.intake = IntakeCommand::JamGuard;
        if state.collected >= state.max_to_collect || input.now_nanos >= state.deadline_nanos {
            return self.finish_collect(input.now_nanos, world, state, false, output);
        }
        if input.intake_jammed {
            output.events.push(event(
                "collect_jam_stopped",
                &[("balls", AutoLogValue::Integer(state.collected as i64))],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "COLLECT",
                format!(
                    "INTAKE JAMMED — ending collection with {} balls",
                    state.collected
                ),
            ));
            return self.finish_collect(input.now_nanos, world, state, false, output);
        }

        let decision = world.decide(
            state.already_held + state.collected,
            self.remaining_sec(input.now_nanos),
            input.pose.x_cm(),
            input.pose.y_cm(),
        );
        if matches!(
            decision.action,
            PlannerAction::GoScore | PlannerAction::UseFlower | PlannerAction::Park
        ) {
            output.events.push(event(
                "collect_exit",
                &[
                    (
                        "action",
                        AutoLogValue::Text(planner_action_name(decision.action).to_owned()),
                    ),
                    ("balls", AutoLogValue::Integer(state.collected as i64)),
                    ("why", AutoLogValue::Text(decision.rationale.clone())),
                ],
            ));
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            output.intake = IntakeCommand::Stop;
            return self.finish_collect(input.now_nanos, world, state, true, output);
        }

        if decision.action == PlannerAction::CollectBall {
            let current = state
                .committed_id
                .and_then(|committed| world.track_by_id(committed));
            if current.is_none() {
                state.committed_id = Some(decision.target_id);
                state.challenger_id = None;
                state.challenger_wins = 0;
                self.terminal_pickup.reset_approach();
            } else if Some(decision.target_id) != state.committed_id {
                if state.challenger_id == Some(decision.target_id) {
                    state.challenger_wins += 1;
                } else {
                    state.challenger_wins = 1;
                }
                state.challenger_id = Some(decision.target_id);
                if state.challenger_wins >= globals::TARGET_SWITCH_CONFIRM_LOOPS {
                    output.events.push(event(
                        "target_switch",
                        &[
                            (
                                "from",
                                state
                                    .committed_id
                                    .map(|id| AutoLogValue::Integer(id as i64))
                                    .unwrap_or(AutoLogValue::Null),
                            ),
                            ("to", AutoLogValue::Integer(decision.target_id as i64)),
                            ("why", AutoLogValue::Text(decision.rationale.clone())),
                        ],
                    ));
                    state.committed_id = Some(decision.target_id);
                    state.challenger_id = None;
                    state.challenger_wins = 0;
                    self.terminal_pickup.reset_approach();
                }
            } else {
                state.challenger_id = None;
                state.challenger_wins = 0;
            }
        }

        let mut target = state
            .committed_id
            .and_then(|committed| world.track_by_id(committed));
        if target
            .as_ref()
            .is_some_and(|track| !is_chaseable(track, input.now_nanos))
        {
            state.committed_id = None;
            target = None;
        }
        let Some(target) = target else {
            self.terminal_pickup.reset_approach();
            state.dodge_sign = 0;
            output.telemetry.push(AutoTelemetry::text(
                "COLLECT",
                format!("no target — sweep | {}", world.summary()),
            ));
            output.drive = DriveCommand::Powers(DriveVelocity {
                forward: 0.0,
                strafe: 0.0,
                turn: -globals::SEARCH_SWEEP_TURN_POWER,
            });
            self.collect = Some(state);
            return output;
        };

        let (target_distance_cm, target_bearing_deg) = relative_to_robot(
            &target,
            input.pose.x_cm(),
            input.pose.y_cm(),
            input.pose.heading_rad,
        );
        let visible_blocker = input
            .visible_robots
            .iter()
            .find(|robot| {
                (robot.bearing_deg - target_bearing_deg).abs() < globals::AVOID_ROBOT_BEARING_DEG
                    && robot.distance_cm < target_distance_cm
            })
            .cloned();
        let blocker = visible_blocker.or_else(|| {
            predicted_blocker(
                world,
                input.pose,
                target_bearing_deg,
                target_distance_cm,
                input.now_nanos,
            )
        });
        if let Some(blocker) = blocker {
            if state.dodge_sign == 0 {
                state.dodge_sign = if blocker.bearing_deg >= 0.0 { 1 } else { -1 };
                state.dodge_until_nanos = input
                    .now_nanos
                    .saturating_add((globals::DODGE_LATCH_MS * 1e6) as i64);
            }
            if state.blocked_since_nanos == 0 {
                state.blocked_since_nanos = input.now_nanos;
            }
            let giving_up = elapsed_nanos(state.blocked_since_nanos, input.now_nanos) as f64 / 1e6
                >= globals::BLOCKED_GIVEUP_MS;
            let still_latched = input.now_nanos < state.dodge_until_nanos;
            if giving_up || !still_latched {
                state.dodge_sign = 0;
                state.blocked_since_nanos = 0;
            }
            if giving_up {
                state.committed_id = None;
                output.events.push(event(
                    "dodge_giveup",
                    &[("targetId", AutoLogValue::Integer(target.id as i64))],
                ));
            }
            output.telemetry.push(AutoTelemetry::text(
                "COLLECT dodge",
                format!(
                    "robot {:.0}cm {:+.0}deg",
                    blocker.distance_cm, blocker.bearing_deg
                ),
            ));
            output.drive = DriveCommand::Powers(DriveVelocity {
                forward: 0.0,
                strafe: state.dodge_sign as f64 * globals::AVOID_ROBOT_STRAFE,
                turn: 0.0,
            });
            self.collect = Some(state);
            return output;
        }
        state.dodge_sign = 0;
        state.blocked_since_nanos = 0;

        let terminal_target = terminal_target(&target);
        let terminal = self.terminal_pickup.update_with_confirmation(
            &terminal_target,
            input.pose.x_cm(),
            input.pose.y_cm(),
            input.pose.heading_rad,
            input.pickup_current_bump,
            input.now_nanos,
        );
        if terminal.phase == TerminalPickupPhase::Aborted {
            world.invalidate_ball(target.id, &terminal.reason);
            state.committed_id = None;
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            output.events.push(event(
                "terminal_aborted",
                &[
                    ("targetId", AutoLogValue::Integer(target.id as i64)),
                    ("why", AutoLogValue::Text(terminal.reason.clone())),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "COLLECT",
                format!("prediction rejected: {}", terminal.reason),
            ));
            self.collect = Some(state);
            return output;
        }
        if terminal.pickup_confirmed {
            state.collected += 1;
            world.remove_ball(target.id);
            state.committed_id = None;
            self.terminal_pickup.reset_approach();
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            output.events.push(event(
                "pickup",
                &[
                    ("label", AutoLogValue::Text(target.label.clone())),
                    ("how", AutoLogValue::Text(terminal.reason.clone())),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "COLLECT pickup",
                format!("{} ({})", target.label, terminal.reason),
            ));
            self.collect = Some(state);
            return output;
        }

        let tuning = hive.tuning();
        let motion_cap = if terminal.phase == TerminalPickupPhase::Blind {
            globals::TERMINAL_BLIND_MAX_POWER
        } else {
            tuning.assist_max_power
        };
        let forward = (tuning.capture_range_gain
            * (terminal.distance_cm - tuning.capture_approach_cm))
            .clamp(-motion_cap, motion_cap);
        let strafe =
            (-tuning.capture_bearing_gain * terminal.bearing_deg).clamp(-motion_cap, motion_cap);
        let turn_cap = globals::CAPTURE_TURN_MAX_POWER.min(motion_cap);
        let turn = (-globals::CAPTURE_TURN_GAIN * terminal.bearing_deg).clamp(-turn_cap, turn_cap);
        output.drive = DriveCommand::Powers(DriveVelocity {
            forward,
            strafe,
            turn,
        });
        output.telemetry.push(AutoTelemetry::text(
            format!("COLLECT {}/{}", state.collected, globals::MAX_BALLS_HELD),
            format!(
                "{} {:.0}cm {:+.1}deg [{}] sigma {:.0}cm",
                target.label,
                terminal.distance_cm,
                terminal.bearing_deg,
                terminal_phase_name(terminal.phase),
                target.position_sigma_cm
            ),
        ));
        self.collect = Some(state);
        output
    }

    fn finish_collect<W: AutonomyModel>(
        &mut self,
        now_nanos: i64,
        world: &mut W,
        state: CollectState,
        planner_exit: bool,
        mut output: AutoOutput,
    ) -> AutoOutput {
        self.collect = None;
        output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
        if planner_exit {
            output.intake = IntakeCommand::Stop;
        } else {
            self.terminal_pickup.reset_approach();
            output.intake = IntakeCommand::StopAndResetJamGuard;
        }
        self.inventory.add_collected(state.collected);
        output.events.push(event(
            "collect_done",
            &[
                ("balls", AutoLogValue::Integer(state.collected as i64)),
                ("held", AutoLogValue::Integer(self.inventory.held() as i64)),
            ],
        ));
        output.telemetry.push(AutoTelemetry::text(
            "PHASE 1 done",
            format!(
                "{} / {} balls",
                self.inventory.held(),
                globals::MAX_BALLS_HELD
            ),
        ));
        self.after_collect(now_nanos, world, output)
    }

    fn after_collect<W: AutonomyModel>(
        &mut self,
        now_nanos: i64,
        world: &mut W,
        output: AutoOutput,
    ) -> AutoOutput {
        if globals::FLOWER_PULL_ENABLED
            && !self.inventory.is_full()
            && self.fits(
                now_nanos,
                globals::MIN_CYCLE_REMAINING_SEC + globals::AUTONOMY_FIRE_RESERVE_SEC,
            )
        {
            return self.begin_flower(now_nanos, output);
        }
        self.after_flower(false, now_nanos, world, output)
    }

    fn begin_flower(&mut self, now_nanos: i64, mut output: AutoOutput) -> AutoOutput {
        self.phase = AutoPhase::FlowerApproach;
        self.phase_deadline_nanos = self.deadline_nanos(
            now_nanos,
            globals::FLOWER_PULL_TIMEOUT_MS,
            globals::AUTONOMY_PARK_RESERVE_SEC + globals::AUTONOMY_FIRE_RESERVE_SEC,
        );
        output
            .telemetry
            .push(AutoTelemetry::line("PHASE 1b: flower pull"));
        output.events.push(event(
            "phase",
            &[("name", AutoLogValue::Text("1b-flower".to_owned()))],
        ));
        output
    }

    fn update_flower<W: AutonomyModel, H: HiveModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        mut output: AutoOutput,
    ) -> AutoOutput {
        if input.now_nanos >= self.phase_deadline_nanos {
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            return self.after_flower(false, input.now_nanos, world, output);
        }
        let live = input.nearest_flower.clone();
        let remembered =
            if live.is_none() {
                world
                    .flowers()
                    .into_iter()
                    .filter(|track| {
                        track_age_sec(track, input.now_nanos) <= globals::DEAD_RECKON_MAX_AGE_SEC
                    })
                    .min_by(|a, b| {
                        distance_to(a, input.pose.x_cm(), input.pose.y_cm())
                            .total_cmp(&distance_to(b, input.pose.x_cm(), input.pose.y_cm()))
                    })
            } else {
                None
            };
        let (distance_cm, bearing_deg, live_now) = if let Some(target) = live {
            (target.distance_cm, target.bearing_deg, true)
        } else if let Some(track) = remembered {
            let (distance, bearing) = relative_to_robot(
                &track,
                input.pose.x_cm(),
                input.pose.y_cm(),
                input.pose.heading_rad,
            );
            (distance, bearing, false)
        } else {
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            return self.after_flower(false, input.now_nanos, world, output);
        };
        output.telemetry.push(AutoTelemetry::text(
            "FLOWER",
            format!(
                "{:.0}cm {:+.1}deg {}",
                distance_cm,
                bearing_deg,
                if live_now { "[live]" } else { "[memory]" }
            ),
        ));
        if distance_cm <= globals::FLOWER_APPROACH_CM + 5.0 {
            self.phase = AutoPhase::FlowerPull;
            self.phase_started_nanos = input.now_nanos;
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            output.run_flower_pull = true;
            return output;
        }

        let tuning = hive.tuning();
        let forward = (tuning.capture_range_gain * (distance_cm - globals::FLOWER_APPROACH_CM))
            .clamp(-tuning.assist_max_power, tuning.assist_max_power);
        let strafe = (-tuning.capture_bearing_gain * bearing_deg)
            .clamp(-tuning.assist_max_power, tuning.assist_max_power);
        let turn = (-globals::CAPTURE_TURN_GAIN * bearing_deg).clamp(
            -globals::CAPTURE_TURN_MAX_POWER,
            globals::CAPTURE_TURN_MAX_POWER,
        );
        output.drive = DriveCommand::Powers(DriveVelocity {
            forward,
            strafe,
            turn,
        });
        output
    }

    fn after_flower<W: AutonomyModel>(
        &mut self,
        pulled: bool,
        now_nanos: i64,
        world: &mut W,
        mut output: AutoOutput,
    ) -> AutoOutput {
        if pulled && self.inventory.add_flower() {
            output.events.push(event(
                "flower_done",
                &[("held", AutoLogValue::Integer(self.inventory.held() as i64))],
            ));
        }
        if self.cycle == 1 {
            self.phase = AutoPhase::Polish;
            output
                .telemetry
                .push(AutoTelemetry::line("PHASE 2: vision-guidance polish"));
            output.events.push(event(
                "phase",
                &[("name", AutoLogValue::Text("2-polish".to_owned()))],
            ));
            output.drive = DriveCommand::VisionGuidance;
            output.guidance = GuidanceCommand::Start;
            output
        } else {
            self.after_polish_without_guidance(now_nanos, world, output)
        }
    }

    fn after_polish<W: AutonomyModel, H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        shot: &mut S,
        output: AutoOutput,
    ) -> AutoOutput {
        if self.inventory.is_empty() {
            self.after_cycle(input.now_nanos, input.pose, world, output)
        } else {
            self.begin_align(input, hive, shot, output)
        }
    }

    fn after_polish_without_guidance<W: AutonomyModel>(
        &mut self,
        now_nanos: i64,
        world: &mut W,
        output: AutoOutput,
    ) -> AutoOutput {
        // The next update has a fresh target and shot-model frame. Enter ALIGN
        // with a sentinel deadline; update_align then sets the deadline using
        // that fresh frame without spinning the flywheel.
        if self.inventory.is_empty() {
            self.after_cycle(now_nanos, self.last_pose, world, output)
        } else {
            self.phase = AutoPhase::Align;
            self.phase_deadline_nanos = 0;
            output
        }
    }

    fn begin_align<H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        hive: &H,
        _shot: &mut S,
        mut output: AutoOutput,
    ) -> AutoOutput {
        self.phase = AutoPhase::Align;
        output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
        self.phase_deadline_nanos = self.deadline_nanos(
            input.now_nanos,
            hive.tuning().align_timeout_ms,
            globals::AUTONOMY_PARK_RESERVE_SEC + globals::AUTONOMY_FIRE_RESERVE_SEC,
        );
        output.set_april_tags_enabled = Some(true);
        output
            .telemetry
            .push(AutoTelemetry::line("PHASE 3: hive alignment"));
        output.events.push(event(
            "phase",
            &[("name", AutoLogValue::Text("3-align".to_owned()))],
        ));
        output.stop_flywheel = true;
        output
    }

    fn update_align<W: AutonomyModel, H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        shot: &mut S,
        mut output: AutoOutput,
    ) -> AutoOutput {
        if self.phase_deadline_nanos == 0 {
            return self.begin_align(input, hive, shot, output);
        }
        if input.now_nanos >= self.phase_deadline_nanos {
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            output.events.push(event(
                "fire_skipped",
                &[
                    ("reason", AutoLogValue::Text("align failed".to_owned())),
                    ("held", AutoLogValue::Integer(self.inventory.held() as i64)),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "PHASE 4",
                format!(
                    "ALIGN FAILED - skipping fire (safe), {} balls held",
                    self.inventory.held()
                ),
            ));
            output.stop_flywheel = true;
            output.set_april_tags_enabled = Some(false);
            return self.after_cycle(input.now_nanos, input.pose, world, output);
        }

        let Some(target) = input.hive_target.as_ref() else {
            let remembered_hive = if world.hive_confidence() >= HIVE_MEMORY_MIN_CONFIDENCE {
                world.hive()
            } else {
                None
            };
            if let Some((hive_x, hive_y)) = remembered_hive {
                let tuning = hive.tuning();
                let dx = hive_x - input.pose.x_cm();
                let dy = hive_y - input.pose.y_cm();
                let distance_cm = dx.hypot(dy);
                let bearing =
                    wrap_deg(input.pose.heading_rad.to_degrees() - dy.atan2(dx).to_degrees());
                let forward = (tuning.range_gain * (distance_cm - tuning.range_center_cm))
                    .clamp(-tuning.assist_max_power, tuning.assist_max_power);
                let turn = (-tuning.bearing_gain * bearing)
                    .clamp(-tuning.assist_max_power, tuning.assist_max_power);
                output.telemetry.push(AutoTelemetry::text(
                    "ALIGN",
                    format!(
                        "tag lost — hive memory {:.0}cm {:+.0}deg",
                        distance_cm, bearing
                    ),
                ));
                output.drive = DriveCommand::Powers(DriveVelocity {
                    forward,
                    strafe: 0.0,
                    turn,
                });
            } else {
                output.drive = DriveCommand::Powers(DriveVelocity {
                    forward: 0.0,
                    strafe: 0.0,
                    turn: -hive.tuning().search_turn_power,
                });
            }
            return output;
        };

        if hive.zone_of(Some(target)) == ScoringZone::Aligned {
            output.drive = DriveCommand::Powers(DriveVelocity::ZERO);
            self.phase = AutoPhase::ValidateFireTarget;
            return output;
        }
        let (forward, turn) = hive.range_correction(target);
        output.drive = DriveCommand::Powers(DriveVelocity {
            forward,
            strafe: 0.0,
            turn,
        });
        output
    }

    fn begin_fire<W: AutonomyModel, H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        shot: &mut S,
        mut output: AutoOutput,
    ) -> AutoOutput {
        output.events.push(event(
            "phase",
            &[("name", AutoLogValue::Text("4-fire".to_owned()))],
        ));
        let fire_target = input.hive_target.as_ref();
        if fire_target.is_none() || hive.zone_of(fire_target) != ScoringZone::Aligned {
            output.events.push(event(
                "fire_aborted",
                &[
                    ("reason", AutoLogValue::Text("no aligned target".to_owned())),
                    (
                        "target",
                        fire_target
                            .map(|target| AutoLogValue::Text(target.label.clone()))
                            .unwrap_or_else(|| AutoLogValue::Text("null".to_owned())),
                    ),
                    (
                        "distanceCm",
                        fire_target
                            .map(|target| AutoLogValue::Float(target.distance_cm))
                            .unwrap_or(AutoLogValue::Null),
                    ),
                    (
                        "bearingDeg",
                        fire_target
                            .map(|target| AutoLogValue::Float(target.bearing_deg))
                            .unwrap_or(AutoLogValue::Null),
                    ),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "PHASE 4",
                "ABORT FIRE — no valid aligned target",
            ));
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                false,
                input,
                world,
                output,
            );
        }
        let target = fire_target.expect("checked above");
        let base_rpm = shot.rpm_for_distance(target.distance_cm);
        let rpm = shot
            .adjust_rpm(base_rpm, target.distance_cm, input.battery_volts)
            .clamp(0.0, globals::FLYWHEEL_OPERATING_MAX_RPM);
        output.flywheel_rpm = Some(rpm);
        if input.flywheel.frame.stalled {
            output.events.push(event(
                "fire_aborted",
                &[
                    ("reason", AutoLogValue::Text("flywheel stalled".to_owned())),
                    (
                        "side",
                        AutoLogValue::Text(input.flywheel.stall_side.clone()),
                    ),
                ],
            ));
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                false,
                input,
                world,
                output,
            );
        }
        output.events.push(event(
            "fire_start",
            &[
                ("rpm", AutoLogValue::Float(rpm)),
                ("hiveCm", AutoLogValue::Float(target.distance_cm)),
            ],
        ));
        let spin_deadline = input.now_nanos.saturating_add(
            (self
                .remaining_sec(input.now_nanos)
                .min(globals::AUTONOMY_FIRE_RESERVE_SEC)
                * 1e9) as i64,
        );
        self.fire = Some(FireState {
            requested: self.inventory.held(),
            rpm,
            deadline_nanos: spin_deadline,
            attempted: 0,
            confirmed: 0,
            stroking: false,
            armed: false,
            recover_by_nanos: 0,
        });
        self.phase = AutoPhase::FireSpinUp;
        output
    }

    fn update_fire_spin_up<W: AutonomyModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        mut output: AutoOutput,
    ) -> AutoOutput {
        let Some(fire) = self.fire.as_ref() else {
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                false,
                input,
                world,
                output,
            );
        };
        let rpm = fire.rpm;
        let spin_deadline = fire.deadline_nanos;
        if input.flywheel.frame.stalled {
            output.events.push(event(
                "fire_aborted",
                &[
                    ("reason", AutoLogValue::Text("flywheel stalled".to_owned())),
                    (
                        "side",
                        AutoLogValue::Text(input.flywheel.stall_side.clone()),
                    ),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "PHASE 4",
                format!(
                    "ABORT FIRE — {} flywheel stalled",
                    input.flywheel.stall_side
                ),
            ));
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                false,
                input,
                world,
                output,
            );
        }
        if !input.flywheel.frame.at_speed(rpm) && input.now_nanos < spin_deadline {
            output.telemetry.push(AutoTelemetry::text(
                "PHASE 4",
                format!("spinning up to {:.0} RPM", rpm),
            ));
            output.telemetry.push(AutoTelemetry::text(
                "Measured L/R",
                format!(
                    "{:.0} / {:.0} RPM",
                    input.flywheel.frame.left_rpm, input.flywheel.frame.right_rpm
                ),
            ));
            return output;
        }
        if !input.flywheel.frame.at_speed(rpm) {
            output.events.push(event(
                "fire_aborted",
                &[
                    ("rpm", AutoLogValue::Float(rpm)),
                    (
                        "reason",
                        AutoLogValue::Text("wheels not at speed".to_owned()),
                    ),
                ],
            ));
            output.telemetry.push(AutoTelemetry::text(
                "PHASE 4",
                format!("SKIP FIRE — wheels never reached {:.0} RPM", rpm),
            ));
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                false,
                input,
                world,
                output,
            );
        }

        output.telemetry.push(AutoTelemetry::text(
            "PHASE 4",
            format!("FIRING at {:.0} RPM", rpm),
        ));
        let fire_deadline = input.now_nanos.saturating_add(
            (self
                .remaining_sec(input.now_nanos)
                .min(globals::AUTONOMY_FIRE_RESERVE_SEC)
                * 1e9) as i64,
        );
        if let Some(fire) = self.fire.as_mut() {
            fire.deadline_nanos = fire_deadline;
            fire.stroking = false;
            fire.armed = false;
        }
        self.phase = AutoPhase::FireFeed;
        output
    }

    fn update_fire_feed<W: AutonomyModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        mut output: AutoOutput,
    ) -> AutoOutput {
        let Some(mut fire) = self.fire.take() else {
            return self.finish_fire(
                FireResult {
                    attempted: 0,
                    confirmed: 0,
                },
                true,
                input,
                world,
                output,
            );
        };
        if fire.attempted >= fire.requested
            || input.flywheel.frame.stalled
            || input.now_nanos >= fire.deadline_nanos
        {
            let result = FireResult {
                attempted: fire.attempted,
                confirmed: fire.confirmed,
            };
            self.fire = Some(fire);
            return self.finish_fire(result, true, input, world, output);
        }

        if fire.stroking && input.loader.busy {
            // report() was emitted at the start of this tick.
        } else if fire.stroking && !fire.armed {
            output.arm_shot_detector = true;
            fire.armed = true;
        } else if fire.armed {
            match input.shot_verdict {
                ShotVerdict::Confirmed | ShotVerdict::Missed => {
                    fire.attempted += 1;
                    if input.shot_verdict == ShotVerdict::Confirmed {
                        fire.confirmed += 1;
                    }
                    fire.stroking = false;
                    fire.armed = false;
                    output.loader = LoaderCommand::Retract;
                    fire.recover_by_nanos = input.now_nanos.saturating_add(SHOT_RECOVERY_NANOS);
                    self.phase = AutoPhase::FireRecover;
                }
                ShotVerdict::Idle | ShotVerdict::Armed => {}
            }
        } else if !input.loader.busy && input.loader.phase == LoaderStage::Home {
            output.loader = LoaderCommand::Stroke;
            fire.stroking = true;
        } else if !input.loader.busy {
            output.loader = LoaderCommand::Retract;
        }
        self.fire = Some(fire);
        output
    }

    fn update_fire_recover(&mut self, input: &AutoInput, output: AutoOutput) -> AutoOutput {
        let Some(fire) = self.fire.as_ref() else {
            return output;
        };
        if !input.flywheel.frame.at_speed(fire.rpm) && input.now_nanos < fire.recover_by_nanos {
            return output;
        }
        self.phase = AutoPhase::FireFeed;
        output
    }

    fn finish_fire<W: AutonomyModel>(
        &mut self,
        result: FireResult,
        emit_fire_done: bool,
        input: &AutoInput,
        world: &mut W,
        mut output: AutoOutput,
    ) -> AutoOutput {
        if emit_fire_done {
            output.events.push(event(
                "fire_done",
                &[
                    (
                        "rpm",
                        AutoLogValue::Float(self.fire.as_ref().map(|fire| fire.rpm).unwrap_or(0.0)),
                    ),
                    ("attempted", AutoLogValue::Integer(result.attempted as i64)),
                    ("confirmed", AutoLogValue::Integer(result.confirmed as i64)),
                    (
                        "requested",
                        AutoLogValue::Integer(
                            self.fire
                                .as_ref()
                                .map(|fire| fire.requested)
                                .unwrap_or(self.inventory.held())
                                as i64,
                        ),
                    ),
                ],
            ));
        }
        self.fire = None;
        self.inventory.eject(result.attempted);
        self.inventory.confirm(result.confirmed);
        let total_scored = self.inventory.total_scored();
        output.events.push(event(
            "cycle_done",
            &[
                ("cycle", AutoLogValue::Integer(self.cycle as i64)),
                ("attempted", AutoLogValue::Integer(result.attempted as i64)),
                ("confirmed", AutoLogValue::Integer(result.confirmed as i64)),
                ("totalScored", AutoLogValue::Integer(total_scored as i64)),
                ("held", AutoLogValue::Integer(self.inventory.held() as i64)),
            ],
        ));
        output.stop_flywheel = true;
        output.set_april_tags_enabled = Some(false);
        self.after_cycle(input.now_nanos, input.pose, world, output)
    }

    fn after_cycle<W: AutonomyModel>(
        &mut self,
        now_nanos: i64,
        pose: RobotPose,
        world: &mut W,
        output: AutoOutput,
    ) -> AutoOutput {
        if !self.fits(now_nanos, globals::MIN_CYCLE_REMAINING_SEC) {
            self.begin_park(now_nanos, pose, output)
        } else {
            let next = self.begin_cycle(now_nanos, world);
            AutoOutput::merge_transition(output, next)
        }
    }

    fn begin_park(
        &mut self,
        now_nanos: i64,
        pose: RobotPose,
        mut output: AutoOutput,
    ) -> AutoOutput {
        self.phase = AutoPhase::Park;
        let target = ParkTrajectory {
            start: pose,
            target_x_in: pose.x_in - PARK_BACKOFF_IN * pose.heading_rad.cos(),
            target_y_in: pose.y_in - PARK_BACKOFF_IN * pose.heading_rad.sin(),
            constant_heading_rad: pose.heading_rad,
        };
        output.telemetry.push(AutoTelemetry::text(
            "PHASE 5",
            format!("park ({:.0}s left)", self.remaining_sec(now_nanos)),
        ));
        output.events.push(event(
            "phase",
            &[("name", AutoLogValue::Text("5-park".to_owned()))],
        ));
        output.drive = DriveCommand::RoadRunnerAction;
        output.trajectory = TrajectoryCommand::Start(target);
        output
    }

    fn report<W: AutonomyModel, H: HiveModel, S: ShotModel>(
        &mut self,
        input: &AutoInput,
        world: &mut W,
        hive: &H,
        shot: &mut S,
        output: &mut AutoOutput,
    ) {
        world.update(
            &input.sightings,
            input.pose.x_cm(),
            input.pose.y_cm(),
            input.pose.heading_rad,
            input.now_nanos,
        );
        world.update_hive(
            input.hive_target.as_ref(),
            input.pose.x_cm(),
            input.pose.y_cm(),
            input.pose.heading_rad,
            input.now_nanos,
        );
        output.publish_overlay = true;
        output.overlay_target = input.hive_target.clone();
        output.blackbox_record = Some(AutoBlackBoxRecord {
            pose_x_cm: input.pose.x_cm(),
            pose_y_cm: input.pose.y_cm(),
            heading_rad: input.pose.heading_rad,
            hive_cm: input.hive_target.as_ref().map(|target| target.distance_cm),
            hive_bearing_deg: input.hive_target.as_ref().map(|target| target.bearing_deg),
            flywheel_left_rpm: input.flywheel.frame.left_rpm,
            flywheel_right_rpm: input.flywheel.frame.right_rpm,
            battery_volts: input.battery_volts,
            include_world_model: true,
        });
        output.telemetry.extend(hive_telemetry(
            self.alliance,
            input.hive_target.as_ref(),
            hive,
            shot,
        ));
        output.telemetry.push(AutoTelemetry::text(
            "RR/FUSED pose",
            format!(
                "({:.2}, {:.2}) {:.1} deg",
                input.pose.x_in,
                input.pose.y_in,
                input.pose.heading_rad.to_degrees()
            ),
        ));
        output.telemetry.extend(input.neural_telemetry.clone());
        output.telemetry.extend(input.vision_telemetry.clone());
    }

    /// Idempotent finally-path command: safe mechanisms, close vision, and
    /// stop logging. Calling this from an adapter Drop/finally is encouraged.
    pub fn stop(&mut self) -> AutoOutput {
        let output = self.safe_stop_output(true);
        self.phase = AutoPhase::Stopped;
        output
    }

    fn safe_stop_output(&self, include_auto_end: bool) -> AutoOutput {
        let interrupted_guidance = self.phase == AutoPhase::Polish;
        let mut output = AutoOutput {
            drive: DriveCommand::Powers(DriveVelocity::ZERO),
            intake: IntakeCommand::Stop,
            stop_flywheel: true,
            set_april_tags_enabled: Some(false),
            poll_motor_event_loop: true,
            stop_blackbox: true,
            close_vision: true,
            done: true,
            ..AutoOutput::default()
        };
        if interrupted_guidance {
            output.guidance = GuidanceCommand::EndInterrupted;
        }
        if include_auto_end {
            output.events.push(event("auto_end", &[]));
        }
        output
    }

    fn fits(&self, now_nanos: i64, seconds: f64) -> bool {
        self.remaining_sec(now_nanos) >= seconds
    }

    fn deadline_nanos(&self, now_nanos: i64, phase_timeout_ms: f64, reserve_sec: f64) -> i64 {
        let available_ms = (self.remaining_sec(now_nanos) - reserve_sec) * 1e3;
        if available_ms <= 0.0 {
            return now_nanos;
        }
        now_nanos.saturating_add((phase_timeout_ms.min(available_ms) * 1e6) as i64)
    }
}

impl Default for BioBuzzAutonomous {
    fn default() -> Self {
        Self::new()
    }
}

fn event(name: &str, fields: &[(&str, AutoLogValue)]) -> AutoEvent {
    AutoEvent {
        name: name.to_owned(),
        fields: fields
            .iter()
            .map(|(name, value)| ((*name).to_owned(), value.clone()))
            .collect(),
    }
}

fn unavailable_telemetry(hardware: &HardwareProbeReport) -> Vec<AutoTelemetry> {
    vec![
        AutoTelemetry::line("!! AUTONOMOUS HARDWARE NOT DETECTED !!"),
        AutoTelemetry::line("Autonomous stays PARKED — run a TeleOp instead."),
        AutoTelemetry::text("Missing", hardware.missing_list().join(", ")),
    ]
}

fn init_telemetry<S: ShotModel>(
    input: &AutoInput,
    alliance: TeamColor,
    tuning: &HiveTuning,
    shot: &mut S,
) -> Vec<AutoTelemetry> {
    let mut lines = vec![
        AutoTelemetry::line("BioBuzz autonomous: RR + hybrid vision + AprilTag scoring"),
        AutoTelemetry::text("Cameras", input.camera_mode.clone()),
        AutoTelemetry::text(
            "Vision corrections",
            if input.vision_correction_enabled {
                "ENABLED"
            } else {
                "disabled (pass vision tests first)"
            },
        ),
        AutoTelemetry::text(
            "Shoot range",
            format!(
                "{:.0}-{:.0} cm ({}), |angle| <= {:.0} deg",
                tuning.shoot_min_range_cm,
                shot.effective_max_range_cm(),
                shot.summary(),
                tuning.shoot_max_bearing_deg
            ),
        ),
        AutoTelemetry::text("ALLIANCE", team_name(alliance)),
        AutoTelemetry::line("Select with D-pad: LEFT = RED, RIGHT = BLUE"),
    ];
    if input.roadrunner_untuned {
        lines.push(AutoTelemetry::line(
            "!! RR UNTUNED (MecanumDrive.PARAMS are zeros) !!",
        ));
        lines.push(AutoTelemetry::line(
            "-> trajectory moves (e.g. PHASE 5 park) will NOT drive the robot",
        ));
    }
    lines
}

fn hive_telemetry<H: HiveModel, S: ShotModel>(
    alliance: TeamColor,
    target: Option<&HiveTarget>,
    hive: &H,
    shot: &mut S,
) -> Vec<AutoTelemetry> {
    let tuning = hive.tuning();
    let mut lines = vec![
        AutoTelemetry::text("TEAM", team_name(alliance)),
        AutoTelemetry::text(
            "HIVE window",
            format!(
                "{:.0}-{:.0} cm ({}), |angle| <= {:.0} deg",
                tuning.shoot_min_range_cm,
                shot.effective_max_range_cm(),
                shot.summary(),
                tuning.shoot_max_bearing_deg
            ),
        ),
    ];
    if let Some(target) = target {
        let quality = if target.percent_cluster_found > 0 {
            format!("{}% cluster", target.percent_cluster_found)
        } else {
            format!("{:.0} px", target.pixel_diagonal)
        };
        lines.push(AutoTelemetry::text(
            format!("HIVE {}", target.label),
            format!(
                "{:.1} cm, {:.1} deg, {}{}",
                target.distance_cm,
                target.bearing_deg,
                quality,
                if target.from_ftc_pose {
                    " [ftcPose]"
                } else {
                    " [pixel]"
                }
            ),
        ));
    } else {
        lines.push(AutoTelemetry::text("HIVE tag", "none visible"));
    }
    lines.push(AutoTelemetry::text(
        "HIVE zone",
        scoring_zone_name(hive.zone_of(target)),
    ));
    lines
}

fn team_name(team: TeamColor) -> &'static str {
    match team {
        TeamColor::Red => "RED",
        TeamColor::Blue => "BLUE",
    }
}

fn planner_action_name(action: PlannerAction) -> &'static str {
    match action {
        PlannerAction::CollectBall => "COLLECT_BALL",
        PlannerAction::GoScore => "GO_SCORE",
        PlannerAction::UseFlower => "USE_FLOWER",
        PlannerAction::Park => "PARK",
        PlannerAction::Hold => "HOLD",
    }
}

fn terminal_phase_name(phase: TerminalPickupPhase) -> &'static str {
    match phase {
        TerminalPickupPhase::Approach => "APPROACH",
        TerminalPickupPhase::Blind => "BLIND",
        TerminalPickupPhase::Confirmed => "CONFIRMED",
        TerminalPickupPhase::Aborted => "ABORTED",
    }
}

fn scoring_zone_name(zone: ScoringZone) -> &'static str {
    match zone {
        ScoringZone::NoTag => "NO_TAG",
        ScoringZone::TooClose => "TOO_CLOSE",
        ScoringZone::InRange => "IN_RANGE",
        ScoringZone::TooFar => "TOO_FAR",
        ScoringZone::Aligned => "ALIGNED",
    }
}

fn elapsed_nanos(start_nanos: i64, now_nanos: i64) -> i64 {
    now_nanos.wrapping_sub(start_nanos).max(0)
}

fn elapsed_sec(start_nanos: i64, now_nanos: i64) -> f64 {
    elapsed_nanos(start_nanos, now_nanos) as f64 / 1e9
}

fn track_age_sec(track: &TrackedObject, now_nanos: i64) -> f64 {
    now_nanos.wrapping_sub(track.last_seen_nanos) as f64 / 1e9
}

fn distance_to(track: &TrackedObject, x_cm: f64, y_cm: f64) -> f64 {
    (track.field_x_cm - x_cm).hypot(track.field_y_cm - y_cm)
}

fn relative_to_robot(
    track: &TrackedObject,
    robot_x_cm: f64,
    robot_y_cm: f64,
    heading_rad: f64,
) -> (f64, f64) {
    let dx = track.field_x_cm - robot_x_cm;
    let dy = track.field_y_cm - robot_y_cm;
    let bearing = wrap_deg(heading_rad.to_degrees() - dy.atan2(dx).to_degrees());
    (dx.hypot(dy), bearing)
}

fn is_chaseable(track: &TrackedObject, now_nanos: i64) -> bool {
    !track.contested
        && track_age_sec(track, now_nanos) <= globals::DEAD_RECKON_MAX_AGE_SEC
        && track.position_sigma_cm <= globals::CHASE_MAX_SIGMA_CM
        && track.last_area_px >= globals::CHASE_MIN_CONTOUR_AREA_PX
}

fn terminal_target(track: &TrackedObject) -> TerminalPickupTargetState {
    TerminalPickupTargetState {
        id: track.id,
        field_x_cm: track.field_x_cm,
        field_y_cm: track.field_y_cm,
        last_seen_nanos: track.last_seen_nanos,
        position_sigma_cm: track.position_sigma_cm,
        contested: track.contested,
        invalidation_reason: track.invalidation_reason.clone(),
    }
}

fn predicted_blocker<W: AutonomyModel>(
    world: &W,
    pose: RobotPose,
    target_bearing_deg: f64,
    target_distance_cm: f64,
    now_nanos: i64,
) -> Option<RelativeTarget> {
    for opponent in world.opponents() {
        if track_age_sec(&opponent, now_nanos) > globals::WM_ROBOT_MAX_AGE_SEC {
            continue;
        }
        let future_x =
            opponent.field_x_cm + opponent.vel_x_cm_per_sec * globals::DODGE_LOOKAHEAD_SEC;
        let future_y =
            opponent.field_y_cm + opponent.vel_y_cm_per_sec * globals::DODGE_LOOKAHEAD_SEC;
        let dx = future_x - pose.x_cm();
        let dy = future_y - pose.y_cm();
        let distance_cm = dx.hypot(dy);
        let bearing_deg = wrap_deg(pose.heading_rad.to_degrees() - dy.atan2(dx).to_degrees());
        if (bearing_deg - target_bearing_deg).abs() < globals::AVOID_ROBOT_BEARING_DEG
            && distance_cm < target_distance_cm
        {
            return Some(RelativeTarget {
                label: opponent.label,
                distance_cm,
                bearing_deg,
            });
        }
    }
    None
}

fn wrap_deg(angle_deg: f64) -> f64 {
    ((angle_deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0
}

#[cfg(test)]
mod tests {
    use super::*;

    struct TestWorld;

    impl AutonomyModel for TestWorld {
        fn reset_planner(&mut self) {}

        fn decide(
            &mut self,
            _balls_held: i32,
            _time_remaining_sec: f64,
            _robot_x_cm: f64,
            _robot_y_cm: f64,
        ) -> PlannerDecision {
            PlannerDecision {
                action: PlannerAction::Hold,
                target_id: -1,
                rationale: "test".to_owned(),
                ..PlannerDecision::default()
            }
        }

        fn update(
            &mut self,
            _sightings: &[Sighting],
            _pose_x_cm: f64,
            _pose_y_cm: f64,
            _heading_rad: f64,
            _now_nanos: i64,
        ) {
        }

        fn update_hive(
            &mut self,
            _target: Option<&HiveTarget>,
            _pose_x_cm: f64,
            _pose_y_cm: f64,
            _heading_rad: f64,
            _now_nanos: i64,
        ) {
        }

        fn track_by_id(&self, _id: i32) -> Option<TrackedObject> {
            None
        }

        fn flowers(&self) -> Vec<TrackedObject> {
            Vec::new()
        }

        fn opponents(&self) -> Vec<TrackedObject> {
            Vec::new()
        }

        fn remove_ball(&mut self, _id: i32) {}

        fn invalidate_ball(&mut self, _id: i32, _reason: &str) {}

        fn hive(&self) -> Option<(f64, f64)> {
            None
        }

        fn hive_confidence(&self) -> f64 {
            0.0
        }

        fn summary(&self) -> String {
            "test".to_owned()
        }
    }

    struct HighShot;

    impl ShotModel for HighShot {
        fn effective_max_range_cm(&mut self) -> f64 {
            140.0
        }

        fn summary(&mut self) -> String {
            "high test shot".to_owned()
        }

        fn rpm_for_distance(&mut self, _distance_cm: f64) -> f64 {
            5_000.0
        }

        fn adjust_rpm(&mut self, _rpm: f64, _distance_cm: f64, _battery_volts: f64) -> f64 {
            6_000.0
        }
    }

    fn aligned_shot_input() -> AutoInput {
        AutoInput {
            now_nanos: 1_000_000_000,
            hive_target: Some(HiveTarget {
                distance_cm: 100.0,
                bearing_deg: 0.0,
                ..HiveTarget::default()
            }),
            ..AutoInput::default()
        }
    }

    #[test]
    fn alignment_stops_the_flywheel_instead_of_pre_spinning() {
        let mut auto = BioBuzzAutonomous::new();
        let output = auto.begin_align(
            &aligned_shot_input(),
            &CrateHiveModel,
            &mut HighShot,
            AutoOutput::default(),
        );
        assert!(output.stop_flywheel);
        assert_eq!(output.flywheel_rpm, None);
    }

    #[test]
    fn autonomous_fire_stores_the_clamped_operational_target() {
        let mut auto = BioBuzzAutonomous::new();
        auto.inventory.add_collected(1);
        let mut world = TestWorld;
        let output = auto.begin_fire(
            &aligned_shot_input(),
            &mut world,
            &CrateHiveModel,
            &mut HighShot,
            AutoOutput::default(),
        );
        assert_eq!(output.flywheel_rpm, Some(3_000.0));
        assert_eq!(auto.fire.as_ref().map(|fire| fire.rpm), Some(3_000.0));
        assert_eq!(auto.phase(), AutoPhase::FireSpinUp);
    }

    #[test]
    fn confirmed_shot_retracts_recovers_and_carries_logging_into_next_cycle() {
        let mut auto = BioBuzzAutonomous::new();
        auto.cycle = 1;
        auto.inventory.add_collected(1);
        auto.phase = AutoPhase::FireFeed;
        auto.fire = Some(FireState {
            requested: 1,
            rpm: 4_000.0,
            deadline_nanos: 5_000_000_000,
            attempted: 0,
            confirmed: 0,
            stroking: false,
            armed: false,
            recover_by_nanos: 0,
        });
        let mut world = TestWorld;
        let mut input = AutoInput {
            now_nanos: 1_000_000_000,
            op_mode_is_active: true,
            flywheel: FlywheelStatus {
                frame: FlywheelFrame {
                    left_rpm: 4_000.0,
                    right_rpm: 4_000.0,
                    ..FlywheelFrame::default()
                },
                ..FlywheelStatus::default()
            },
            ..AutoInput::default()
        };

        let stroke = auto.update_fire_feed(&input, &mut world, AutoOutput::running());
        assert_eq!(stroke.loader, LoaderCommand::Stroke);

        input.loader = LoaderFrame {
            busy: false,
            phase: LoaderStage::Stroked,
        };
        let armed = auto.update_fire_feed(&input, &mut world, AutoOutput::running());
        assert!(armed.arm_shot_detector);

        input.shot_verdict = ShotVerdict::Confirmed;
        let confirmed = auto.update_fire_feed(&input, &mut world, AutoOutput::running());
        assert_eq!(confirmed.loader, LoaderCommand::Retract);
        assert_eq!(auto.phase(), AutoPhase::FireRecover);
        assert_eq!(auto.fire.as_ref().map(|fire| fire.attempted), Some(1));
        assert_eq!(auto.fire.as_ref().map(|fire| fire.confirmed), Some(1));

        let recovered = auto.update_fire_recover(&input, AutoOutput::running());
        assert_eq!(auto.phase(), AutoPhase::FireFeed);
        assert_eq!(recovered.loader, LoaderCommand::Hold);

        let done = auto.update_fire_feed(&input, &mut world, AutoOutput::running());
        assert_eq!(auto.phase(), AutoPhase::Collect);
        assert_eq!(auto.cycle(), 2);
        assert_eq!(auto.balls_held(), 0);
        assert_eq!(auto.total_scored(), 1);
        assert!(done.stop_flywheel);
        assert_eq!(done.flywheel_rpm, None);
        // Retract was issued on the confirmation frame above. Like the Kotlin
        // loader, the servo keeps moving without reissuing it every later tick.
        assert_eq!(done.loader, LoaderCommand::Hold);
        for expected in ["fire_done", "cycle_done", "cycle_start"] {
            assert!(done.events.iter().any(|event| event.name == expected));
        }
    }

    #[test]
    fn next_cycle_preserves_fire_logs_guidance_loader_and_safety_stop() {
        let previous = AutoOutput {
            flywheel_rpm: Some(4_000.0),
            stop_flywheel: true,
            loader: LoaderCommand::Retract,
            guidance: GuidanceCommand::EndNaturally,
            publish_overlay: true,
            events: vec![event("fire_done", &[])],
            telemetry: vec![AutoTelemetry::line("cycle complete")],
            ..AutoOutput::default()
        };
        let next = AutoOutput {
            intake: IntakeCommand::JamGuard,
            set_april_tags_enabled: Some(false),
            poll_motor_event_loop: true,
            events: vec![event("cycle_start", &[])],
            ..AutoOutput::default()
        };

        let merged = AutoOutput::merge_transition(previous, next);
        assert!(merged.stop_flywheel);
        assert_eq!(merged.flywheel_rpm, None);
        assert_eq!(merged.loader, LoaderCommand::Retract);
        assert_eq!(merged.guidance, GuidanceCommand::EndNaturally);
        assert_eq!(merged.intake, IntakeCommand::JamGuard);
        assert!(merged.publish_overlay);
        assert!(merged.poll_motor_event_loop);
        assert_eq!(merged.events[0].name, "fire_done");
        assert_eq!(merged.events[1].name, "cycle_start");
        assert_eq!(merged.telemetry[0].text, "cycle complete");
    }

    #[test]
    fn landed_motor_snapshots_map_into_the_phase_machine() {
        let mut flywheel = FlyWheel::new(false, true);
        flywheel
            .fly_wheel_right
            .as_mut()
            .expect("right test wheel")
            .encoder_velocity_rpm = Ok(4_100.0);
        let status = FlywheelStatus::from_flywheel(&flywheel);
        assert!(!status.frame.left_present);
        assert!(status.frame.right_present);
        assert_eq!(status.frame.right_rpm, 4_100.0);
        assert_eq!(status.stall_side, "NONE");

        let mut loader = Loader::new();
        assert!(loader.stroke_at(0));
        let moving = LoaderFrame::from_loader(&mut loader, 0);
        assert!(moving.busy);
        assert_eq!(moving.phase, LoaderStage::Stroking);
        let finished =
            LoaderFrame::from_loader(&mut loader, (globals::LOADER_STROKE_MS * 1e6) as i64);
        assert!(!finished.busy);
        assert_eq!(finished.phase, LoaderStage::Stroked);
        assert_eq!(ShotVerdict::from(ShotState::Missed), ShotVerdict::Missed);
    }

    #[test]
    fn park_is_twelve_inches_backward_at_the_current_heading() {
        let mut auto = BioBuzzAutonomous::new();
        let pose = RobotPose {
            x_in: 20.0,
            y_in: -8.0,
            heading_rad: std::f64::consts::FRAC_PI_2,
        };
        let output = auto.begin_park(5_000_000_000, pose, AutoOutput::default());
        let TrajectoryCommand::Start(trajectory) = output.trajectory else {
            panic!("park did not start a trajectory");
        };
        assert!((trajectory.target_x_in - 20.0).abs() < 1e-9);
        assert!((trajectory.target_y_in + 20.0).abs() < 1e-9);
        assert_eq!(trajectory.constant_heading_rad, pose.heading_rad);
        assert_eq!(
            trajectory.target_pose(),
            Pose2d::new(20.0, -20.0, pose.heading_rad)
        );
        assert_eq!(auto.phase(), AutoPhase::Park);
    }

    #[test]
    fn stopping_polish_requests_an_interrupted_guidance_end() {
        let mut auto = BioBuzzAutonomous::new();
        auto.phase = AutoPhase::Polish;
        let output = auto.stop();
        assert_eq!(output.guidance, GuidanceCommand::EndInterrupted);
        assert!(output.stop_flywheel);
        assert!(output.close_vision);
        assert!(output.stop_blackbox);
        assert_eq!(output.intake, IntakeCommand::Stop);
        assert!(output.done);
    }

    #[test]
    fn both_existing_wheels_must_reach_speed() {
        let mut frame = FlywheelFrame::default();
        frame.left_rpm = 4_000.0;
        frame.right_rpm = 3_700.0;
        assert!(!frame.at_speed(4_000.0));
        frame.right_rpm = 3_900.0;
        assert!(frame.at_speed(4_000.0));
        frame.stalled = true;
        assert!(!frame.at_speed(4_000.0));
    }

    #[test]
    fn roadrunner_conversions_preserve_pose_and_robot_centric_power() {
        let pose = RobotPose {
            x_in: 12.0,
            y_in: -4.0,
            heading_rad: -1.2,
        };
        let round_trip = RobotPose::from(Pose2d::from(pose));
        assert!((round_trip.x_in - pose.x_in).abs() < 1e-12);
        assert!((round_trip.y_in - pose.y_in).abs() < 1e-12);
        assert!((round_trip.heading_rad - pose.heading_rad).abs() < 1e-12);

        let drive = DriveVelocity {
            forward: 0.4,
            strafe: -0.2,
            turn: 0.1,
        };
        assert_eq!(DriveVelocity::from(PoseVelocity2d::from(drive)), drive);
    }
}
