//! Driver-controlled BioBuzz TeleOp with bounded vision and safety assists.
//!
//! The adapter owns FTC devices. This module owns every decision and consumes
//! immutable snapshots; commands are applied after `update` returns. Time and
//! the escape direction sample are inputs, so all transitions are host-testable.

use crate::autonomy::{PlannerAction, PlannerDecision, Sighting, TrackedObject};
use crate::control_frame::{BoundedIntervention, InterventionLockout};
use crate::cpu_profiler::{CpuSnapshot, format_cpu_percent};
use crate::drivetrain_spec::DRIVE_FREE_SPEED_IN_PER_SEC;
use crate::globals::{self, TeamColor};
use crate::hardware::HardwareProbeReport;
use crate::hive_scoring::{self, HiveScoringConfig, HiveTarget, ScoringZone, ShooterModel};
use crate::motors::{LoaderPhase, ShotState};
use crate::rate_gate::RateGate;
use crate::roadrunner::{self, Pose2d, PoseVelocity2d};
use crate::terminal_pickup_controller::{
    TerminalPickupController, TerminalPickupPhase, TerminalPickupTargetState,
};

pub const OPMODE_NAME: &str = "BioBuzz TeleOp";
pub const OPMODE_GROUP: &str = "TeleOp";
const INCH_TO_CM: f64 = 2.54;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Gamepad {
    pub left_stick_x: f64,
    pub left_stick_y: f64,
    pub right_stick_x: f64,
    pub left_trigger: f64,
    pub right_trigger: f64,
    pub a: bool,
    pub b: bool,
    pub x: bool,
    pub y: bool,
    pub back: bool,
    pub start: bool,
    pub dpad_up: bool,
    pub dpad_down: bool,
    pub dpad_left: bool,
    pub dpad_right: bool,
    pub left_bumper: bool,
    pub right_bumper: bool,
    pub left_stick_button: bool,
    pub right_stick_button: bool,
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
        Pose2d::new(pose.x_in, pose.y_in, pose.heading_rad)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveCommand {
    pub forward: f64,
    /// Positive is robot-right, matching the driver's left stick.
    pub strafe: f64,
    /// Positive is clockwise, matching the driver's right stick.
    pub turn: f64,
}

impl DriveCommand {
    pub const ZERO: Self = Self {
        forward: 0.0,
        strafe: 0.0,
        turn: 0.0,
    };

    pub fn clamped(self) -> Self {
        Self {
            forward: coerce(self.forward, -1.0, 1.0),
            strafe: coerce(self.strafe, -1.0, 1.0),
            turn: coerce(self.turn, -1.0, 1.0),
        }
    }

    pub fn roadrunner_velocity(self) -> PoseVelocity2d {
        roadrunner::teleop_command_to_velocity(self.forward, self.strafe, self.turn)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LocalizationFrame {
    pub pose: RobotPose,
    pub last_commanded_velocity: Option<PoseVelocity2d>,
    pub measured_velocity: Option<PoseVelocity2d>,
    pub is_being_pushed: bool,
    pub using_dead_wheels: bool,
}

impl Default for LocalizationFrame {
    fn default() -> Self {
        Self {
            pose: RobotPose::default(),
            last_commanded_velocity: None,
            measured_velocity: None,
            is_being_pushed: false,
            using_dead_wheels: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlywheelFrame {
    pub left_present: bool,
    pub right_present: bool,
    pub stalled: bool,
    pub stall_side: String,
    pub left_rpm: f64,
    pub right_rpm: f64,
    pub left_current_amps: Option<f64>,
    pub right_current_amps: Option<f64>,
}

impl FlywheelFrame {
    pub fn any_motor(&self) -> bool {
        self.left_present || self.right_present
    }

    pub fn at_speed(&self, target_rpm: f64) -> bool {
        if self.stalled || !self.any_motor() {
            return false;
        }
        let tolerance = globals::FLYWHEEL_SPEED_TOLERANCE_RPM;
        (!self.left_present || (self.left_rpm - target_rpm).abs() <= tolerance)
            && (!self.right_present || (self.right_rpm - target_rpm).abs() <= tolerance)
    }
}

impl Default for FlywheelFrame {
    fn default() -> Self {
        Self {
            left_present: true,
            right_present: true,
            stalled: false,
            stall_side: "NONE".to_owned(),
            left_rpm: 0.0,
            right_rpm: 0.0,
            left_current_amps: None,
            right_current_amps: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoaderFrame {
    pub available: bool,
    pub busy: bool,
    pub phase: LoaderPhase,
    pub stroke_count: i32,
}

impl Default for LoaderFrame {
    fn default() -> Self {
        Self {
            available: true,
            busy: false,
            phase: LoaderPhase::Home,
            stroke_count: 0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct RelativeTarget {
    pub label: String,
    pub distance_cm: f64,
    pub bearing_deg: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TeleOpInput {
    pub now_nanos: i64,
    pub gamepad1: Gamepad,
    pub hardware: HardwareProbeReport,
    /// None means no Road Runner localizer could be constructed.
    pub localization: Option<LocalizationFrame>,
    /// BallLocator.sightings(), after crate::vision/crate::neural processing.
    pub sightings: Vec<Sighting>,
    pub nearest_ball: Option<RelativeTarget>,
    /// HiveScoring.update() for the selected alliance and requested enable.
    pub hive_target: Option<HiveTarget>,
    pub flywheel: FlywheelFrame,
    pub loader: LoaderFrame,
    /// Latest crate::motors::ShotDetector::update() result.
    pub shot_state: ShotState,
    /// TiltGuard.isTipping(), including the global enable switch.
    pub tipping: bool,
    pub tilt_deg: f64,
    pub battery_volts: f64,
    pub build_id: String,
    pub debug_hash: Option<String>,
    pub camera_mode: String,
    pub preview_enabled: bool,
    pub cpu: Option<CpuSnapshot>,
    pub vision_telemetry: Vec<Telemetry>,
    /// Adapter's Math.random() equivalent for this tick, normally in [0, 1).
    pub escape_random_sample: f64,
    pub op_mode_is_active: bool,
    pub stop_requested: bool,
}

impl Default for TeleOpInput {
    fn default() -> Self {
        Self {
            now_nanos: 0,
            gamepad1: Gamepad::default(),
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
            localization: None,
            sightings: Vec::new(),
            nearest_ball: None,
            hive_target: None,
            flywheel: FlywheelFrame::default(),
            loader: LoaderFrame::default(),
            shot_state: ShotState::Idle,
            tipping: false,
            tilt_deg: 0.0,
            battery_volts: 0.0,
            build_id: "unknown".to_owned(),
            debug_hash: None,
            camera_mode: String::new(),
            preview_enabled: false,
            cpu: None,
            vision_telemetry: Vec::new(),
            escape_random_sample: 0.0,
            op_mode_is_active: true,
            stop_requested: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum LogValue {
    Bool(bool),
    Integer(i64),
    Float(f64),
    Text(String),
    List(Vec<LogValue>),
    Object(Vec<(String, LogValue)>),
    Null,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BlackBoxRecord {
    pub name: String,
    pub fields: Vec<(String, LogValue)>,
}

impl BlackBoxRecord {
    pub fn new(name: &str, fields: Vec<(&str, LogValue)>) -> Self {
        Self {
            name: name.to_owned(),
            fields: fields
                .into_iter()
                .map(|(key, value)| (key.to_owned(), value))
                .collect(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Telemetry {
    pub caption: Option<String>,
    pub text: String,
}

impl Telemetry {
    pub fn line(text: impl Into<String>) -> Self {
        Self {
            caption: None,
            text: text.into(),
        }
    }

    /// Literal caption/value composition; percent signs are never format strings.
    pub fn text(caption: impl Into<String>, value: impl Into<String>) -> Self {
        Self {
            caption: Some(caption.into()),
            text: value.into(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum IntakeCommand {
    Hold,
    Spin(f64),
    Stop,
    /// Let crate::hardware::IntakeJamGuard own power and cough behavior.
    JamGuard,
    /// update(spinning=false), reset a latched jam, then stop.
    StopAndResetJamGuard,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoaderCommand {
    Hold,
    Home,
    Stroke,
    Retract,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TeleOpOutput {
    pub drive: DriveCommand,
    /// Actual value to copy into Road Runner's lastCommandedVelocity.
    pub commanded_velocity: Option<PoseVelocity2d>,
    pub intake: IntakeCommand,
    /// None holds the previous setpoint; stop_flywheel handles a true stop.
    pub flywheel_rpm: Option<f64>,
    pub stop_flywheel: bool,
    pub update_flywheel: bool,
    pub reset_flywheel_stall: bool,
    pub reset_imu_yaw: bool,
    pub loader: LoaderCommand,
    pub arm_shot_detector: bool,
    pub idle_shot_detector: bool,
    pub set_anchor_manual: Option<bool>,
    pub set_april_tags_enabled: Option<bool>,
    pub set_preview_enabled: Option<bool>,
    pub publish_overlay: bool,
    pub overlay_target: Option<HiveTarget>,
    pub periodic_vision: bool,
    pub close_vision: bool,
    pub sample_cpu: bool,
    pub force_motor_poll: bool,
    pub flush_drivetrain: bool,
    pub start_blackbox: bool,
    pub stop_blackbox: bool,
    pub capture_debug_snapshot: bool,
    pub log_hardware_probe: bool,
    pub ensure_shot_predictor_loaded: bool,
    pub events: Vec<BlackBoxRecord>,
    pub logs: Vec<BlackBoxRecord>,
    pub telemetry: Vec<Telemetry>,
    pub include_world_model_log: bool,
    pub done: bool,
}

impl Default for TeleOpOutput {
    fn default() -> Self {
        Self {
            drive: DriveCommand::ZERO,
            commanded_velocity: None,
            intake: IntakeCommand::Hold,
            flywheel_rpm: None,
            stop_flywheel: false,
            update_flywheel: false,
            reset_flywheel_stall: false,
            reset_imu_yaw: false,
            loader: LoaderCommand::Hold,
            arm_shot_detector: false,
            idle_shot_detector: false,
            set_anchor_manual: None,
            set_april_tags_enabled: None,
            set_preview_enabled: None,
            publish_overlay: false,
            overlay_target: None,
            periodic_vision: false,
            close_vision: false,
            sample_cpu: false,
            force_motor_poll: false,
            flush_drivetrain: false,
            start_blackbox: false,
            stop_blackbox: false,
            capture_debug_snapshot: false,
            log_hardware_probe: false,
            ensure_shot_predictor_loaded: false,
            events: Vec::new(),
            logs: Vec::new(),
            telemetry: Vec::new(),
            include_world_model_log: false,
            done: false,
        }
    }
}

/// Neural shot adjustment supplied by crate::neural::ShotPredictor.
pub trait ShotModel {
    fn adjust_rpm(&mut self, rpm: f64, distance_cm: f64, source: &str) -> f64;
}

/// WorldModel plus StrategicPlanner composition supplied by crate::autonomy.
pub trait WorldPlanner {
    fn update(
        &mut self,
        sightings: &[Sighting],
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    );
    fn update_hive(
        &mut self,
        target: Option<&HiveTarget>,
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    );
    fn chaseable_balls(&self, now_nanos: i64) -> Vec<TrackedObject>;
    fn opponents(&self) -> Vec<TrackedObject>;
    fn invalidate_ball(&mut self, id: i32, reason: &str);
    fn chaseable_track_by_id(&self, id: i32, now_nanos: i64) -> Option<TrackedObject> {
        self.chaseable_balls(now_nanos)
            .into_iter()
            .find(|track| track.id == id)
    }
    fn remove_ball(&mut self, id: i32) {
        self.invalidate_ball(id, "collected");
    }
    fn hive(&self) -> Option<(f64, f64)> {
        None
    }
    fn summary(&self) -> String {
        String::new()
    }
    fn decide(
        &mut self,
        balls_held: i32,
        remaining_sec: f64,
        robot_x_cm: f64,
        robot_y_cm: f64,
    ) -> PlannerDecision;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadState {
    Idle,
    Stroking,
    Watching,
    Retracting,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscapePhase {
    None,
    Backup,
    Rotate,
    Retry,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TeleOpPhase {
    AwaitingStart,
    Running,
    Stopped,
}

pub struct BioBuzzTeleOp {
    phase: TeleOpPhase,
    shooter: ShooterModel,
    alliance: TeamColor,
    load_state: LoadState,
    escape_phase: EscapePhase,
    escape_attempts: i32,
    escape_start_pose: Option<RobotPose>,
    pin_timer_nanos: i64,
    last_escape_nanos: i64,
    raw_stick_drive: bool,
    field_centric: bool,
    pose_hold: bool,
    still_pose: Option<RobotPose>,
    anchor_pose: Option<RobotPose>,
    last_raw_drive_toggle: bool,
    last_stall_reset: bool,
    last_preview_toggle: bool,
    last_debug_capture: bool,
    last_intake_toggle: bool,
    last_loader_fire: bool,
    last_imu_reset: bool,
    intake_toggled: bool,
    last_left_stick_button: bool,
    last_right_stick_button: bool,
    anchor_budget: BoundedIntervention,
    pose_hold_budget: BoundedIntervention,
    intervention_lockout: InterventionLockout,
    terminal_pickup: TerminalPickupController,
    clock_start_nanos: i64,
    last_shadow_nanos: i64,
    last_log_nanos: i64,
    telemetry_gate: RateGate,
    cpu_gate: RateGate,
    cpu_snapshot: Option<CpuSnapshot>,
}

impl BioBuzzTeleOp {
    pub fn new() -> Self {
        Self {
            phase: TeleOpPhase::AwaitingStart,
            shooter: ShooterModel::new(),
            alliance: globals::selected_team(),
            load_state: LoadState::Idle,
            escape_phase: EscapePhase::None,
            escape_attempts: 0,
            escape_start_pose: None,
            pin_timer_nanos: 0,
            last_escape_nanos: 0,
            raw_stick_drive: true,
            field_centric: globals::TELEOP_FIELD_CENTRIC_DEFAULT,
            pose_hold: globals::TELEOP_POSE_HOLD_DEFAULT,
            still_pose: None,
            anchor_pose: None,
            last_raw_drive_toggle: false,
            last_stall_reset: false,
            last_preview_toggle: false,
            last_debug_capture: false,
            last_intake_toggle: false,
            last_loader_fire: false,
            last_imu_reset: false,
            intake_toggled: false,
            last_left_stick_button: false,
            last_right_stick_button: false,
            anchor_budget: BoundedIntervention::new((globals::ANCHOR_MAX_MS * 1e6) as i64),
            pose_hold_budget: BoundedIntervention::new((globals::TELEOP_HOLD_MAX_MS * 1e6) as i64),
            intervention_lockout: InterventionLockout::new(),
            terminal_pickup: TerminalPickupController::new(),
            clock_start_nanos: -1,
            last_shadow_nanos: 0,
            last_log_nanos: 0,
            telemetry_gate: RateGate::new(100_000_000),
            cpu_gate: RateGate::new(1_000_000_000),
            cpu_snapshot: None,
        }
    }

    pub fn phase(&self) -> TeleOpPhase {
        self.phase
    }

    pub fn alliance(&self) -> TeamColor {
        self.alliance
    }

    pub fn load_state(&self) -> LoadState {
        self.load_state
    }

    pub fn escape_phase(&self) -> EscapePhase {
        self.escape_phase
    }

    pub fn raw_stick_drive(&self) -> bool {
        self.raw_stick_drive
    }

    pub fn field_centric(&self) -> bool {
        self.field_centric
    }

    pub fn pose_hold(&self) -> bool {
        self.pose_hold
    }

    /// One-time initialization commands. Hardware construction remains in the adapter.
    pub fn initialize(&self) -> TeleOpOutput {
        TeleOpOutput {
            loader: LoaderCommand::Home,
            start_blackbox: true,
            log_hardware_probe: true,
            ensure_shot_predictor_loaded: true,
            ..TeleOpOutput::default()
        }
    }

    fn debug_capture_edge(&mut self, pad: Gamepad) -> bool {
        let capture = pad.dpad_down && !self.last_debug_capture;
        self.last_debug_capture = pad.dpad_down;
        capture
    }

    /// Runs one INIT-loop iteration, including alliance selection and preview edge.
    pub fn init_step(&mut self, input: &TeleOpInput) -> TeleOpOutput {
        if input.stop_requested {
            return self.stop();
        }
        let mut output = TeleOpOutput::default();
        if self.phase != TeleOpPhase::AwaitingStart {
            return output;
        }
        self.select_alliance(input.gamepad1);
        if input.gamepad1.dpad_up && !self.last_preview_toggle && input.hardware.vision() {
            output.set_preview_enabled = Some(!input.preview_enabled);
        }
        self.last_preview_toggle = input.gamepad1.dpad_up;
        output.capture_debug_snapshot = self.debug_capture_edge(input.gamepad1);
        output.telemetry = self.init_telemetry(input);
        output
    }

    /// Captures the match clock origin. Call once when the SDK start arrives.
    pub fn start(&mut self, now_nanos: i64) -> TeleOpOutput {
        self.phase = TeleOpPhase::Running;
        self.clock_start_nanos = now_nanos;
        let mut output = TeleOpOutput::default();
        output.events.push(BlackBoxRecord::new(
            "match_start",
            vec![(
                "alliance",
                LogValue::Text(team_name(self.alliance).to_owned()),
            )],
        ));
        output
    }

    /// Produces the complete deterministic loop body. The adapter has already
    /// updated localization, motor controllers and the shot detector for this tick.
    pub fn update<W: WorldPlanner, S: ShotModel>(
        &mut self,
        input: &TeleOpInput,
        world: &mut W,
        _shot: &mut S,
    ) -> TeleOpOutput {
        if input.stop_requested || !input.op_mode_is_active {
            return self.stop();
        }
        if self.phase != TeleOpPhase::Running {
            return TeleOpOutput::default();
        }
        let now = input.now_nanos;
        let pad = input.gamepad1;
        let mut output = TeleOpOutput {
            update_flywheel: true,
            periodic_vision: input.hardware.vision(),
            ..TeleOpOutput::default()
        };
        let mut notices = Vec::new();

        if pad.back && !self.last_stall_reset {
            output.reset_flywheel_stall = true;
        }
        self.last_stall_reset = pad.back;
        if pad.a && !self.last_intake_toggle {
            self.intake_toggled = !self.intake_toggled;
        }
        self.last_intake_toggle = pad.a;
        let loader_fire = pad.right_bumper && !self.last_loader_fire;
        self.last_loader_fire = pad.right_bumper;
        if pad.start && !self.last_imu_reset {
            output.reset_imu_yaw = true;
        }
        self.last_imu_reset = pad.start;
        if pad.left_stick_button && !self.last_left_stick_button {
            self.field_centric = !self.field_centric;
        }
        if pad.right_stick_button && !self.last_right_stick_button {
            self.pose_hold = !self.pose_hold;
        }
        self.last_left_stick_button = pad.left_stick_button;
        self.last_right_stick_button = pad.right_stick_button;
        if pad.y && !self.last_raw_drive_toggle {
            self.raw_stick_drive = !self.raw_stick_drive;
        }
        self.last_raw_drive_toggle = pad.y;
        if pad.dpad_up && !self.last_preview_toggle && input.hardware.vision() {
            output.set_preview_enabled = Some(!input.preview_enabled);
        }
        self.last_preview_toggle = pad.dpad_up;
        output.capture_debug_snapshot = self.debug_capture_edge(pad);
        self.select_alliance(pad);

        let raw = DriveCommand {
            forward: -pad.left_stick_y,
            strafe: pad.left_stick_x,
            turn: pad.right_stick_x,
        };
        let raw_driver_active = raw.forward.abs() >= globals::TELEOP_INPUT_DEADZONE
            || raw.strafe.abs() >= globals::TELEOP_INPUT_DEADZONE
            || raw.turn.abs() >= globals::TELEOP_INPUT_DEADZONE;
        self.intervention_lockout.update(raw_driver_active);

        let pose = input.localization.as_ref().map(|local| local.pose);
        if input.hardware.vision() {
            let (x_cm, y_cm, heading) = pose
                .map(|p| (Some(p.x_cm()), Some(p.y_cm()), p.heading_rad))
                .unwrap_or((None, None, 0.0));
            world.update(&input.sightings, x_cm, y_cm, heading, now);
            world.update_hive(input.hive_target.as_ref(), x_cm, y_cm, heading, now);
        }
        output.set_april_tags_enabled = Some(input.hardware.vision());
        output.publish_overlay = input.hardware.vision();
        output.overlay_target = input.hive_target.clone();

        let mut drive = raw;
        if !self.raw_stick_drive && self.field_centric {
            if let Some(current) = pose {
                let (sin, cos) = current.heading_rad.sin_cos();
                drive.forward = raw.forward * cos - raw.strafe * sin;
                drive.strafe = raw.forward * sin + raw.strafe * cos;
            }
        }
        let shooting_rpm = if input.flywheel.any_motor() {
            coerce(pad.right_trigger, 0.0, 1.0) * globals::FLYWHEEL_OPERATING_MAX_RPM
        } else {
            0.0
        };
        if input.flywheel.any_motor() {
            if shooting_rpm > 0.0 {
                output.flywheel_rpm = Some(shooting_rpm);
            } else {
                output.stop_flywheel = true;
            }
        }
        let ready_to_fire = shooting_rpm > 0.0 && input.flywheel.at_speed(shooting_rpm);
        output.intake = if !input.hardware.intake_motor {
            IntakeCommand::Hold
        } else if pad.x {
            IntakeCommand::Spin(-1.0)
        } else if self.intake_toggled {
            IntakeCommand::Spin(1.0)
        } else {
            IntakeCommand::Stop
        };

        let want_stroke = loader_fire
            && input.loader.available
            && !input.loader.busy
            && input.loader.phase == LoaderPhase::Home;
        if want_stroke {
            output.loader = LoaderCommand::Stroke;
            self.load_state = LoadState::Stroking;
            output.events.push(BlackBoxRecord::new(
                "fire_start",
                vec![
                    ("rpm", LogValue::Float(shooting_rpm)),
                    ("source", LogValue::Text("manual".to_owned())),
                    (
                        "hiveCm",
                        input
                            .hive_target
                            .as_ref()
                            .map(|target| LogValue::Float(target.distance_cm))
                            .unwrap_or(LogValue::Null),
                    ),
                ],
            ));
        }
        // A deferred Stroke command is not yet reflected in the immutable loader
        // snapshot. Waiting one tick mirrors Kotlin's synchronous loader.stroke(),
        // whose busy flag prevents arming the detector in the starting tick.
        if !want_stroke {
            match self.load_state {
                LoadState::Stroking if !input.loader.busy => {
                    output.arm_shot_detector = true;
                    self.load_state = LoadState::Watching;
                }
                LoadState::Watching
                    if matches!(input.shot_state, ShotState::Confirmed | ShotState::Missed) =>
                {
                    if input.loader.available {
                        output.loader = LoaderCommand::Retract;
                        self.load_state = LoadState::Retracting;
                    } else {
                        output.idle_shot_detector = true;
                        self.load_state = LoadState::Idle;
                    }
                }
                LoadState::Retracting
                    if !input.loader.busy && input.loader.phase == LoaderPhase::Home =>
                {
                    output.idle_shot_detector = true;
                    self.load_state = LoadState::Idle;
                }
                _ => {}
            }
        }

        if !self.raw_stick_drive && pad.left_bumper && input.hardware.vision() {
            let mut target_distance = None;
            let mut target_bearing = 0.0;
            let mut power_cap = HiveScoringConfig::ASSIST_MAX_POWER;
            if let Some(current) = pose {
                let nearest = world.chaseable_balls(now).into_iter().min_by(|a, b| {
                    a.distance_to(current.x_cm(), current.y_cm())
                        .total_cmp(&b.distance_to(current.x_cm(), current.y_cm()))
                });
                if let Some(track) = nearest {
                    let terminal = self.terminal_pickup.update(
                        &track_snapshot(&track),
                        current.x_cm(),
                        current.y_cm(),
                        current.heading_rad,
                        false,
                        now,
                        false,
                    );
                    if terminal.allow_motion {
                        target_distance = Some(terminal.distance_cm);
                        target_bearing = terminal.bearing_deg;
                        if terminal.phase == TerminalPickupPhase::Blind {
                            power_cap = globals::TERMINAL_BLIND_MAX_POWER;
                        }
                    } else if terminal.phase == TerminalPickupPhase::Aborted {
                        world.invalidate_ball(track.id, &terminal.reason);
                        self.terminal_pickup.reset_approach();
                    }
                } else {
                    self.terminal_pickup.reset_approach();
                }
            } else if let Some(ball) = input.nearest_ball.as_ref() {
                target_distance = Some(ball.distance_cm);
                target_bearing = ball.bearing_deg;
            }
            if let Some(distance) = target_distance {
                let strafe_assist = coerce(
                    HiveScoringConfig::CAPTURE_BEARING_GAIN * target_bearing,
                    -power_cap,
                    power_cap,
                );
                let approach = coerce(
                    HiveScoringConfig::CAPTURE_RANGE_GAIN
                        * (distance - HiveScoringConfig::CAPTURE_APPROACH_CM),
                    -power_cap,
                    power_cap,
                );
                drive.strafe = coerce(drive.strafe + strafe_assist, -1.0, 1.0);
                drive.forward = coerce(drive.forward + approach, -1.0, 1.0);
            }
        } else {
            self.terminal_pickup.reset_approach();
        }

        let tipping = input.tipping;
        let pushed = input
            .localization
            .as_ref()
            .map(|local| local.is_being_pushed)
            .unwrap_or(false);
        let manual_anchor = globals::ANCHOR_ENGAGE_GAMEPAD && pad.left_bumper && pad.right_bumper;
        let anchor_requested = !self.raw_stick_drive
            && !self.intervention_lockout.tripped
            && (pushed || manual_anchor);
        let anchor_allowed =
            !self.raw_stick_drive && self.anchor_budget.allowed(anchor_requested, now);
        let anchor_paused = !self.raw_stick_drive && (pushed || manual_anchor) && !anchor_allowed;
        if anchor_paused {
            self.intervention_lockout.trip();
        }
        output.set_anchor_manual = Some(anchor_allowed && manual_anchor);
        if anchor_allowed {
            if let Some(current) = pose {
                let anchor = *self.anchor_pose.get_or_insert(current);
                let (dx, dy, heading) = pose_error(anchor, current);
                drive.forward = coerce(
                    drive.forward
                        + coerce(
                            globals::ANCHOR_KP_POS * dx,
                            -globals::ANCHOR_MAX_POWER,
                            globals::ANCHOR_MAX_POWER,
                        ),
                    -1.0,
                    1.0,
                );
                drive.strafe = coerce(
                    drive.strafe
                        + coerce(
                            globals::ANCHOR_KP_POS * dy,
                            -globals::ANCHOR_MAX_POWER,
                            globals::ANCHOR_MAX_POWER,
                        ),
                    -1.0,
                    1.0,
                );
                drive.turn = coerce(
                    drive.turn
                        + coerce(
                            globals::ANCHOR_KP_HEADING * heading.to_degrees(),
                            -globals::ANCHOR_MAX_POWER,
                            globals::ANCHOR_MAX_POWER,
                        ),
                    -1.0,
                    1.0,
                );
            }
        } else {
            self.anchor_pose = None;
        }

        let opponents = world.opponents();
        if !self.raw_stick_drive && globals::DODGE_ENABLED && !tipping && !pushed {
            for opponent in opponents
                .iter()
                .filter(|track| track.age_sec(now) <= globals::DODGE_LOOKAHEAD_SEC)
            {
                let robot_x = pose.map(|p| p.x_cm()).unwrap_or(0.0);
                let robot_y = pose.map(|p| p.y_cm()).unwrap_or(0.0);
                let dx = opponent.field_x_cm - robot_x;
                let dy = opponent.field_y_cm - robot_y;
                let distance = dx.hypot(dy);
                let bearing = pose
                    .map(|current| {
                        wrap_degrees(current.heading_rad.to_degrees() - dy.atan2(dx).to_degrees())
                    })
                    .unwrap_or_else(|| (-dy).atan2(dx).to_degrees());
                if distance < globals::DODGE_MIN_DIST_CM {
                    drive = DriveCommand::ZERO;
                    break;
                }
                if distance < globals::DODGE_TRIGGER_DIST_CM {
                    let radial_velocity = (dx * opponent.vel_x_cm_per_sec
                        + dy * opponent.vel_y_cm_per_sec)
                        / distance.max(1.0);
                    let impact = if radial_velocity < -10.0 {
                        distance / radial_velocity.abs()
                    } else {
                        f64::INFINITY
                    };
                    if impact < globals::DODGE_LOOKAHEAD_SEC {
                        let direction = if bearing > 0.0 { -1.0 } else { 1.0 };
                        drive.strafe = coerce(
                            drive.strafe + direction * globals::DODGE_STRAFE_POWER,
                            -1.0,
                            1.0,
                        );
                        drive.turn = coerce(
                            drive.turn + direction * globals::DODGE_TURN_POWER,
                            -1.0,
                            1.0,
                        );
                        break;
                    }
                }
            }
        }

        if !self.raw_stick_drive && globals::PIN_DETECTION_ENABLED {
            if let Some(local) = input.localization.as_ref() {
                if !tipping {
                    let commanded_speed = local
                        .last_commanded_velocity
                        .map(|velocity| velocity.linear_vel.x.hypot(velocity.linear_vel.y))
                        .unwrap_or(0.0);
                    let measured_speed = local
                        .measured_velocity
                        .map(|velocity| velocity.linear_vel.x.hypot(velocity.linear_vel.y))
                        .unwrap_or(0.0);
                    let threshold = 0.2 * DRIVE_FREE_SPEED_IN_PER_SEC;
                    let ratio = if commanded_speed > threshold {
                        measured_speed / commanded_speed
                    } else {
                        1.0
                    };
                    let opponent_near = opponents
                        .iter()
                        .any(|track| track.field_x_cm.hypot(track.field_y_cm) < 80.0);
                    let pinned = commanded_speed > threshold
                        && ratio < globals::PIN_VEL_RATIO_THRESHOLD
                        && opponent_near;
                    if pinned {
                        if self.pin_timer_nanos == 0 {
                            self.pin_timer_nanos = now;
                        }
                        let dwell_ms = now.wrapping_sub(self.pin_timer_nanos) as f64 / 1e6;
                        let cooldown_ms = now.wrapping_sub(self.last_escape_nanos) as f64 / 1e6;
                        if dwell_ms > globals::PIN_DWELL_MS
                            && self.escape_attempts < globals::ESCAPE_RETRY_MAX
                            && cooldown_ms > globals::ESCAPE_COOLDOWN_MS
                            && self.escape_phase == EscapePhase::None
                        {
                            self.escape_phase = EscapePhase::Backup;
                            self.escape_start_pose = Some(local.pose);
                            self.last_escape_nanos = now;
                            notices.push("!! PIN DETECTED — ESCAPE SEQUENCE STARTED !!".to_owned());
                        }
                    } else {
                        self.pin_timer_nanos = 0;
                        self.escape_phase = EscapePhase::None;
                        self.escape_start_pose = None;
                        if now.wrapping_sub(self.last_escape_nanos) as f64 / 1e6
                            > globals::ESCAPE_COOLDOWN_MS
                        {
                            self.escape_attempts = 0;
                        }
                    }
                    self.apply_escape(input, &mut drive, &mut notices);
                }
            }
        }

        let idle_drive = drive.forward.abs() < globals::TELEOP_INPUT_DEADZONE
            && drive.strafe.abs() < globals::TELEOP_INPUT_DEADZONE
            && drive.turn.abs() < globals::TELEOP_INPUT_DEADZONE;
        let mut pose_hold_paused = false;
        if pose.is_none()
            || !self.pose_hold
            || self.raw_stick_drive
            || !idle_drive
            || self.intervention_lockout.tripped
        {
            self.pose_hold_budget.allowed(false, now);
        }
        if self.raw_stick_drive {
            drive = raw;
        } else if let (Some(current), true) = (pose, self.pose_hold) {
            if idle_drive {
                let still = *self.still_pose.get_or_insert(current);
                let (dx, dy, heading) = pose_error(still, current);
                let correction_needed = dx.hypot(dy) > globals::TELEOP_HOLD_POS_TOLERANCE_IN
                    || heading.to_degrees().abs() > globals::TELEOP_HOLD_HEADING_TOLERANCE_DEG;
                let allowed = self
                    .pose_hold_budget
                    .allowed(correction_needed && !self.intervention_lockout.tripped, now);
                if allowed {
                    drive.forward = coerce(
                        drive.forward
                            + coerce(
                                globals::TELEOP_HOLD_POSITION_KP * dx,
                                -globals::TELEOP_HOLD_MAX_POWER,
                                globals::TELEOP_HOLD_MAX_POWER,
                            ),
                        -1.0,
                        1.0,
                    );
                    drive.strafe = coerce(
                        drive.strafe
                            + coerce(
                                globals::TELEOP_HOLD_POSITION_KP * dy,
                                -globals::TELEOP_HOLD_MAX_POWER,
                                globals::TELEOP_HOLD_MAX_POWER,
                            ),
                        -1.0,
                        1.0,
                    );
                    drive.turn = coerce(
                        drive.turn
                            + coerce(
                                globals::TELEOP_HOLD_HEADING_KP * heading.to_degrees(),
                                -globals::TELEOP_HOLD_MAX_POWER,
                                globals::TELEOP_HOLD_MAX_POWER,
                            ),
                        -1.0,
                        1.0,
                    );
                }
                pose_hold_paused = correction_needed && !allowed;
                if pose_hold_paused {
                    self.intervention_lockout.trip();
                }
            } else {
                self.still_pose = None;
            }
        }
        if tipping {
            drive = DriveCommand::ZERO;
        }
        drive = drive.clamped();
        output.commanded_velocity = Some(drive.roadrunner_velocity());
        output.drive = drive;

        if self.cpu_gate.try_acquire(now) {
            output.sample_cpu = true;
            self.cpu_snapshot = input.cpu.clone();
            if let Some(cpu) = self.cpu_snapshot.as_ref() {
                output.logs.push(cpu_record(cpu));
            }
        }
        let telemetry_due = self.telemetry_gate.try_acquire(now);
        if input.hardware.vision() && now.wrapping_sub(self.last_shadow_nanos) > 1_000_000_000 {
            self.last_shadow_nanos = now;
            let remaining = (globals::MATCH_TELEOP_SECONDS
                - now.wrapping_sub(self.clock_start_nanos) as f64 / 1e9)
                .max(0.0);
            let decision = world.decide(1, remaining, 0.0, 0.0);
            output.logs.push(BlackBoxRecord::new(
                "shadow_decision",
                vec![
                    ("action", LogValue::Text(decision.action.name().to_owned())),
                    ("targetId", LogValue::Integer(decision.target_id as i64)),
                    ("target", LogValue::Text(decision.target_label)),
                    ("summary", LogValue::Text(decision.rationale)),
                    ("ballsHeld", LogValue::Integer(1)),
                    ("remainingSec", LogValue::Float(remaining)),
                ],
            ));
        }
        if now.wrapping_sub(self.last_log_nanos) > (1e9 / globals::BLACKBOX_STATE_LOG_HZ) as i64 {
            self.last_log_nanos = now;
            output
                .logs
                .push(self.state_record(input, drive, shooting_rpm, ready_to_fire));
            output.include_world_model_log = true;
        }
        if telemetry_due {
            output.telemetry = self.loop_telemetry(
                input,
                notices,
                shooting_rpm,
                ready_to_fire,
                tipping,
                anchor_paused,
                pose_hold_paused,
            );
        }
        output
    }

    pub fn stop(&mut self) -> TeleOpOutput {
        self.phase = TeleOpPhase::Stopped;
        self.terminal_pickup.reset_approach();
        TeleOpOutput {
            drive: DriveCommand::ZERO,
            commanded_velocity: Some(DriveCommand::ZERO.roadrunner_velocity()),
            intake: IntakeCommand::Stop,
            stop_flywheel: true,
            update_flywheel: true,
            loader: LoaderCommand::Hold,
            idle_shot_detector: true,
            set_anchor_manual: Some(false),
            set_april_tags_enabled: Some(false),
            force_motor_poll: true,
            flush_drivetrain: true,
            close_vision: true,
            stop_blackbox: true,
            done: true,
            ..TeleOpOutput::default()
        }
    }

    fn select_alliance(&mut self, pad: Gamepad) {
        if pad.dpad_left {
            self.alliance = TeamColor::Red;
            globals::set_selected_team(TeamColor::Red);
        } else if pad.dpad_right {
            self.alliance = TeamColor::Blue;
            globals::set_selected_team(TeamColor::Blue);
        }
    }

    fn apply_escape(
        &mut self,
        input: &TeleOpInput,
        drive: &mut DriveCommand,
        notices: &mut Vec<String>,
    ) {
        let Some(local) = input.localization.as_ref() else {
            return;
        };
        match self.escape_phase {
            EscapePhase::Backup => {
                if let Some(start) = self.escape_start_pose {
                    let distance =
                        (start.x_in - local.pose.x_in).hypot(start.y_in - local.pose.y_in);
                    if distance >= globals::ESCAPE_BACKUP_DIST_IN {
                        self.escape_phase = EscapePhase::Rotate;
                        self.escape_start_pose = Some(local.pose);
                    } else {
                        *drive = DriveCommand {
                            forward: -globals::ESCAPE_BACKUP_POWER,
                            strafe: 0.0,
                            turn: 0.0,
                        };
                    }
                } else {
                    self.escape_phase = EscapePhase::None;
                }
            }
            EscapePhase::Rotate => {
                if let Some(start) = self.escape_start_pose {
                    let rotated = (local.pose.heading_rad - start.heading_rad).abs();
                    if rotated >= globals::ESCAPE_ROTATE_DEG.to_radians() {
                        self.escape_phase = EscapePhase::Retry;
                        self.escape_start_pose = None;
                    } else {
                        *drive = DriveCommand {
                            forward: 0.0,
                            strafe: 0.0,
                            turn: if input.escape_random_sample > 0.5 {
                                0.5
                            } else {
                                -0.5
                            },
                        };
                    }
                } else {
                    self.escape_phase = EscapePhase::None;
                }
            }
            EscapePhase::Retry => {
                self.escape_phase = EscapePhase::None;
                self.escape_attempts += 1;
                notices.push(format!(
                    "Escape attempt {} complete, retrying forward",
                    self.escape_attempts
                ));
            }
            EscapePhase::None => {}
        }
    }
}

impl BioBuzzTeleOp {
    fn init_telemetry(&self, input: &TeleOpInput) -> Vec<Telemetry> {
        let mut lines = vec![
            Telemetry::text("Build", input.build_id.clone()),
            Telemetry::text(
                "Debug hash",
                input
                    .debug_hash
                    .clone()
                    .unwrap_or_else(|| "D-pad DOWN to capture".to_owned()),
            ),
            Telemetry::line("BioBuzz TeleOp: LB=capture  R1=loader cycle  RT=0-3000 RPM"),
            Telemetry::line("A=intake toggle  X=reverse intake (hold)  START=reset IMU yaw"),
            Telemetry::line("D-pad UP: toggle full camera preview (off = maximum FPS)"),
            Telemetry::text(
                "Cameras",
                if input.hardware.vision() {
                    input.camera_mode.clone()
                } else {
                    "NO CAMERAS — vision inactive".to_owned()
                },
            ),
            Telemetry::text("ALLIANCE", team_name(self.alliance)),
            Telemetry::line("Select with D-pad: LEFT = RED, RIGHT = BLUE"),
        ];
        if !input.hardware.vision() {
            lines.extend(manual_only_telemetry(input, true));
        }
        lines
    }

    #[allow(clippy::too_many_arguments)]
    fn loop_telemetry(
        &mut self,
        input: &TeleOpInput,
        notices: Vec<String>,
        shooting_rpm: f64,
        ready_to_fire: bool,
        tipping: bool,
        anchor_paused: bool,
        pose_hold_paused: bool,
    ) -> Vec<Telemetry> {
        let mut lines = vec![
            Telemetry::text("Build", input.build_id.clone()),
            Telemetry::text(
                "Debug hash",
                input
                    .debug_hash
                    .clone()
                    .unwrap_or_else(|| "D-pad DOWN to capture".to_owned()),
            ),
        ];
        if !input.hardware.vision() {
            lines.extend(manual_only_telemetry(input, false));
        }
        if input.hardware.vision() {
            let zone = hive_scoring::zone_of(input.hive_target.as_ref());
            lines.push(Telemetry::text("HIVE ZONE", format!("{zone:?}")));
            lines.push(Telemetry::text("SHOOTER", self.shooter.summary()));
            if let Some(target) = input.hive_target.as_ref() {
                lines.push(Telemetry::text(
                    target.label.clone(),
                    format!(
                        "{:.1} cm, {:.1} deg{}",
                        target.distance_cm,
                        target.bearing_deg,
                        if target.tag_id < 0 {
                            format!(" | {}% cluster", target.percent_cluster_found)
                        } else {
                            String::new()
                        }
                    ),
                ));
            } else {
                lines.push(Telemetry::text("HIVE", "no tag visible"));
            }
            lines.push(Telemetry::text(
                "Max range",
                format!("{:.0} cm", self.shooter.effective_max_range_cm()),
            ));
        }
        lines.extend(notices.into_iter().map(Telemetry::line));
        if input.flywheel.stalled {
            lines.push(Telemetry::line(format!(
                "!! FLYWHEEL {} STALLED — motors OFF; clear jam, press Back !!",
                input.flywheel.stall_side
            )));
        }
        if tipping {
            lines.push(Telemetry::line("!! TILT GUARD — drive power cut !!"));
        }
        if anchor_paused {
            lines.push(Telemetry::line(
                "ANCHOR PAUSED — release and move sticks to re-arm",
            ));
        }
        if pose_hold_paused {
            lines.push(Telemetry::line(
                "POSE HOLD PAUSED — release and move sticks to re-arm",
            ));
        }
        lines.push(Telemetry::line(
            "Controls: R1 loader | A intake | X reverse hold | RT RPM 0-3000 | START reset IMU",
        ));
        lines.push(Telemetry::text(
            "LOADER",
            format!("{} strokes fired", input.loader.stroke_count),
        ));
        lines.push(Telemetry::text(
            "FLYWHEEL",
            format!(
                "cmd {:.0}  L {:.0}  R {:.0} RPM  {}",
                shooting_rpm,
                input.flywheel.left_rpm,
                input.flywheel.right_rpm,
                if shooting_rpm <= 0.0 {
                    "OFF"
                } else if ready_to_fire {
                    "AT SPEED"
                } else {
                    "spinning up"
                }
            ),
        ));
        if let Some(ball) = input
            .nearest_ball
            .as_ref()
            .filter(|_| input.hardware.vision())
        {
            lines.push(Telemetry::text(
                format!("BALL {}", ball.label),
                format!("{:.1} cm, {:.1} deg", ball.distance_cm, ball.bearing_deg),
            ));
        } else if input.hardware.vision() {
            lines.push(Telemetry::text("BALL", "none visible"));
        }
        lines.push(Telemetry::text(
            "Assists",
            if self.raw_stick_drive {
                "OFF (Y enables assists)".to_owned()
            } else if !input.hardware.vision() {
                "OFF (manual only)".to_owned()
            } else if input.gamepad1.left_bumper {
                "CAPTURE".to_owned()
            } else {
                "off".to_owned()
            },
        ));
        if let Some(local) = input.localization.as_ref() {
            lines.push(Telemetry::text(
                "Drive mode",
                if self.raw_stick_drive {
                    "RAW STICK (default) | Y = assists".to_owned()
                } else {
                    format!(
                        "{}{} | LStkBtn toggles | RStkBtn hold {} | Y = raw",
                        if self.field_centric {
                            "FIELD-CENTRIC"
                        } else {
                            "robot-centric"
                        },
                        if self.pose_hold && self.still_pose.is_some() {
                            " [HOLDING]"
                        } else {
                            ""
                        },
                        if self.pose_hold { "ON" } else { "OFF" },
                    )
                },
            ));
            lines.push(Telemetry::text(
                "Pose",
                format!(
                    "({:.2}, {:.2}) {:.1} deg | loc: {}",
                    local.pose.x_in,
                    local.pose.y_in,
                    local.pose.heading_rad.to_degrees(),
                    if local.using_dead_wheels {
                        "dead wheels"
                    } else {
                        "drive motors"
                    }
                ),
            ));
        }
        if let Some(cpu) = self.cpu_snapshot.as_ref() {
            lines.push(Telemetry::text(
                "CPU / heap MB",
                format!(
                    "{} | J {:.0} N {}",
                    format_cpu_percent(cpu.process_cpu_percent),
                    cpu.java_heap_mb,
                    cpu.native_heap_mb
                        .map(|value| format!("{value:.0}"))
                        .unwrap_or_else(|| "?".to_owned()),
                ),
            ));
            for thread in cpu.threads.iter().take(2) {
                lines.push(Telemetry::text(
                    format!("CPU {}", thread.name),
                    format_cpu_percent(thread.cpu_percent),
                ));
            }
        }
        lines.extend(input.vision_telemetry.clone());
        lines
    }

    fn state_record(
        &self,
        input: &TeleOpInput,
        drive: DriveCommand,
        shooting_rpm: f64,
        ready_to_fire: bool,
    ) -> BlackBoxRecord {
        BlackBoxRecord::new(
            "teleop",
            vec![
                ("record", LogValue::Text("teleop".to_owned())),
                ("fwd", LogValue::Float(drive.forward)),
                ("strafe", LogValue::Float(drive.strafe)),
                ("turn", LogValue::Float(drive.turn)),
                ("a", LogValue::Bool(input.gamepad1.a)),
                ("b", LogValue::Bool(input.gamepad1.b)),
                ("rb", LogValue::Bool(input.gamepad1.right_bumper)),
                ("lb", LogValue::Bool(input.gamepad1.left_bumper)),
                ("dpadDown", LogValue::Bool(input.gamepad1.dpad_down)),
                ("trigger", LogValue::Float(input.gamepad1.right_trigger)),
                (
                    "hiveCm",
                    optional_float(input.hive_target.as_ref().map(|t| t.distance_cm)),
                ),
                (
                    "hiveBearing",
                    optional_float(input.hive_target.as_ref().map(|t| t.bearing_deg)),
                ),
                ("shootingRpm", LogValue::Float(shooting_rpm)),
                ("atSpeed", LogValue::Bool(ready_to_fire)),
                ("flyL", LogValue::Float(input.flywheel.left_rpm)),
                ("flyR", LogValue::Float(input.flywheel.right_rpm)),
                ("flyLA", optional_float(input.flywheel.left_current_amps)),
                ("flyRA", optional_float(input.flywheel.right_current_amps)),
                ("flyStalled", LogValue::Bool(input.flywheel.stalled)),
                ("batteryV", LogValue::Float(input.battery_volts)),
                ("tiltDeg", LogValue::Float(input.tilt_deg)),
                ("shots", LogValue::Integer(input.loader.stroke_count as i64)),
            ],
        )
    }
}

impl Default for BioBuzzTeleOp {
    fn default() -> Self {
        Self::new()
    }
}

fn coerce(value: f64, minimum: f64, maximum: f64) -> f64 {
    if value < minimum {
        minimum
    } else if value > maximum {
        maximum
    } else {
        value
    }
}

fn pose_error(target: RobotPose, current: RobotPose) -> (f64, f64, f64) {
    let dx = target.x_in - current.x_in;
    let dy = target.y_in - current.y_in;
    let heading = wrap_radians(target.heading_rad - current.heading_rad);
    (dx, dy, heading)
}

fn track_snapshot(track: &TrackedObject) -> TerminalPickupTargetState {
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

fn team_name(team: TeamColor) -> &'static str {
    match team {
        TeamColor::Red => "RED",
        TeamColor::Blue => "BLUE",
    }
}

fn optional_float(value: Option<f64>) -> LogValue {
    value.map(LogValue::Float).unwrap_or(LogValue::Null)
}

fn wrap_degrees(angle: f64) -> f64 {
    (angle + 180.0).rem_euclid(360.0) - 180.0
}

fn wrap_radians(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

fn manual_only_telemetry(input: &TeleOpInput, initializing: bool) -> Vec<Telemetry> {
    let mut lines = Vec::new();
    if initializing {
        lines.push(Telemetry::line(""));
    }
    lines.push(Telemetry::line("!! AUTONOMOUS HARDWARE NOT DETECTED !!"));
    lines.push(Telemetry::line(if initializing {
        "-> falling back to MANUAL ONLY mode"
    } else {
        "-> MANUAL ONLY mode"
    }));
    lines.push(Telemetry::text(
        "Missing",
        input.hardware.missing_list().join(", "),
    ));
    lines
}

fn cpu_record(cpu: &CpuSnapshot) -> BlackBoxRecord {
    BlackBoxRecord::new(
        "cpu",
        vec![
            ("record", LogValue::Text("cpu".to_owned())),
            ("processPercent", optional_float(cpu.process_cpu_percent)),
            ("javaHeapMb", LogValue::Float(cpu.java_heap_mb)),
            ("nativeHeapMb", optional_float(cpu.native_heap_mb)),
            (
                "threads",
                LogValue::List(
                    cpu.threads
                        .iter()
                        .take(8)
                        .map(|thread| {
                            LogValue::Object(vec![
                                ("tid".to_owned(), LogValue::Integer(thread.thread_id as i64)),
                                ("name".to_owned(), LogValue::Text(thread.name.clone())),
                                ("percent".to_owned(), optional_float(thread.cpu_percent)),
                            ])
                        })
                        .collect(),
                ),
            ),
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct TestWorld {
        tracks: Vec<TrackedObject>,
        opponents: Vec<TrackedObject>,
        invalidated: Vec<(i32, String)>,
        decisions: usize,
    }

    impl WorldPlanner for TestWorld {
        fn update(
            &mut self,
            _sightings: &[Sighting],
            _pose_x_cm: Option<f64>,
            _pose_y_cm: Option<f64>,
            _heading_rad: f64,
            _now_nanos: i64,
        ) {
        }

        fn update_hive(
            &mut self,
            _target: Option<&HiveTarget>,
            _pose_x_cm: Option<f64>,
            _pose_y_cm: Option<f64>,
            _heading_rad: f64,
            _now_nanos: i64,
        ) {
        }

        fn chaseable_balls(&self, _now_nanos: i64) -> Vec<TrackedObject> {
            self.tracks.clone()
        }

        fn opponents(&self) -> Vec<TrackedObject> {
            self.opponents.clone()
        }

        fn invalidate_ball(&mut self, id: i32, reason: &str) {
            self.invalidated.push((id, reason.to_owned()));
        }

        fn decide(
            &mut self,
            _balls_held: i32,
            _remaining_sec: f64,
            _robot_x_cm: f64,
            _robot_y_cm: f64,
        ) -> PlannerDecision {
            self.decisions += 1;
            PlannerDecision {
                action: PlannerAction::CollectBall,
                target_label: "pollen".to_owned(),
                rationale: "shadow".to_owned(),
                ..PlannerDecision::default()
            }
        }
    }

    struct TestShot(f64);

    impl ShotModel for TestShot {
        fn adjust_rpm(&mut self, _rpm: f64, _distance_cm: f64, _source: &str) -> f64 {
            self.0
        }
    }

    fn full_input() -> TeleOpInput {
        TeleOpInput {
            now_nanos: 1_000_000_000,
            hardware: HardwareProbeReport {
                drive_motors: true,
                up_camera: true,
                front_camera: true,
                imu: true,
                flywheel_left: true,
                flywheel_right: true,
                intake_motor: true,
                loader_servo: true,
            },
            localization: Some(LocalizationFrame::default()),
            ..TeleOpInput::default()
        }
    }

    fn started() -> BioBuzzTeleOp {
        let mut op = BioBuzzTeleOp::new();
        op.start(1_000_000_000);
        op
    }

    #[test]
    fn init_edges_toggle_preview_once_and_select_alliance() {
        let mut op = BioBuzzTeleOp::new();
        let mut input = full_input();
        input.gamepad1.dpad_up = true;
        input.gamepad1.dpad_right = true;
        let first = op.init_step(&input);
        assert_eq!(first.set_preview_enabled, Some(true));
        assert_eq!(op.alliance(), TeamColor::Blue);
        assert!(op.init_step(&input).set_preview_enabled.is_none());
        input.gamepad1.dpad_up = false;
        op.init_step(&input);
        input.gamepad1.dpad_up = true;
        input.preview_enabled = true;
        assert_eq!(op.init_step(&input).set_preview_enabled, Some(false));
    }

    #[test]
    fn debug_capture_is_rising_edge_triggered_in_init_and_run() {
        let mut op = BioBuzzTeleOp::new();
        let mut input = full_input();
        input.gamepad1.dpad_down = true;
        assert!(op.init_step(&input).capture_debug_snapshot);
        assert!(!op.init_step(&input).capture_debug_snapshot);
        input.gamepad1.dpad_down = false;
        op.init_step(&input);
        input.gamepad1.dpad_down = true;
        let start = combine_for_test(op.init_step(&input), op.start(input.now_nanos));
        assert!(start.capture_debug_snapshot);
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        assert!(
            !op.update(&input, &mut world, &mut shot)
                .capture_debug_snapshot
        );
        input.gamepad1.dpad_down = false;
        op.update(&input, &mut world, &mut shot);
        input.gamepad1.dpad_down = true;
        assert!(
            op.update(&input, &mut world, &mut shot)
                .capture_debug_snapshot
        );
    }

    fn combine_for_test(mut first: TeleOpOutput, second: TeleOpOutput) -> TeleOpOutput {
        first.capture_debug_snapshot |= second.capture_debug_snapshot;
        first.events.extend(second.events);
        first
    }

    #[test]
    fn telemetry_exposes_build_and_retained_debug_hash() {
        let mut op = BioBuzzTeleOp::new();
        let mut input = full_input();
        input.build_id = "0.1.0+0123456-dirty".to_owned();
        input.debug_hash = Some("ABCDEFGHIJ".to_owned());
        let telemetry = op.init_step(&input).telemetry;
        assert!(telemetry.iter().any(|line| {
            line.caption.as_deref() == Some("Build") && line.text == input.build_id
        }));
        assert!(telemetry.iter().any(|line| {
            line.caption.as_deref() == Some("Debug hash") && line.text == "ABCDEFGHIJ"
        }));
    }

    #[test]
    fn loader_cycle_arms_only_after_stroke_and_recovers_home() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.right_trigger = 1.0;
        input.gamepad1.right_bumper = true;
        input.flywheel.left_rpm = 3_000.0;
        input.flywheel.right_rpm = 3_000.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Stroke);
        assert_eq!(op.load_state(), LoadState::Stroking);

        input.now_nanos += 20_000_000;
        input.loader.busy = true;
        input.loader.phase = LoaderPhase::Stroking;
        assert!(!op.update(&input, &mut world, &mut shot).arm_shot_detector);
        input.now_nanos += 20_000_000;
        input.loader.busy = false;
        input.loader.phase = LoaderPhase::Stroked;
        assert!(op.update(&input, &mut world, &mut shot).arm_shot_detector);
        assert_eq!(op.load_state(), LoadState::Watching);

        input.now_nanos += 20_000_000;
        input.shot_state = ShotState::Confirmed;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Retract);
        assert_eq!(op.load_state(), LoadState::Retracting);
        input.now_nanos += 20_000_000;
        input.loader.phase = LoaderPhase::Home;
        input.gamepad1.right_trigger = 0.0;
        input.gamepad1.right_bumper = false;
        let output = op.update(&input, &mut world, &mut shot);
        assert!(output.idle_shot_detector);
        assert_eq!(op.load_state(), LoadState::Idle);
    }

    #[test]
    fn trigger_is_analog_and_clamped_to_teleop_rpm_limit() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(5_000.0);
        let mut input = full_input();
        input.hive_target = Some(HiveTarget {
            distance_cm: 25.0,
            ..HiveTarget::default()
        });
        input.gamepad1.right_trigger = 0.5;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.flywheel_rpm, Some(1_500.0));
        assert!(!output.stop_flywheel);

        input.now_nanos += 20_000_000;
        input.gamepad1.right_trigger = 1.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.flywheel_rpm, Some(3_000.0));

        input.now_nanos += 20_000_000;
        input.gamepad1.right_trigger = 1.5;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.flywheel_rpm, Some(3_000.0));

        input.now_nanos += 20_000_000;
        input.gamepad1.right_trigger = 0.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.flywheel_rpm, None);
        assert!(output.stop_flywheel);

        input.now_nanos += 20_000_000;
        input.gamepad1.right_trigger = 1.0;
        input.flywheel.left_present = false;
        input.flywheel.right_present = false;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.flywheel_rpm, None);
    }

    #[test]
    fn released_trigger_reports_flywheel_off_instead_of_ready() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let output = op.update(&full_input(), &mut world, &mut shot);
        let flywheel = output
            .telemetry
            .iter()
            .find(|line| line.caption.as_deref() == Some("FLYWHEEL"))
            .expect("flywheel telemetry");
        assert!(flywheel.text.ends_with("OFF"), "{}", flywheel.text);
    }

    #[test]
    fn cross_toggles_intake_and_square_reverse_is_momentary() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.b = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Stop);
        assert_eq!(output.set_april_tags_enabled, Some(true));

        input.now_nanos += 20_000_000;
        input.gamepad1.b = false;
        input.gamepad1.a = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Spin(1.0));

        input.now_nanos += 20_000_000;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Spin(1.0));

        input.now_nanos += 20_000_000;
        input.gamepad1.x = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Spin(-1.0));
        assert_eq!(output.loader, LoaderCommand::Hold);

        input.now_nanos += 20_000_000;
        input.gamepad1.a = false;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Spin(-1.0));

        input.now_nanos += 20_000_000;
        input.gamepad1.x = false;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Spin(1.0));

        input.now_nanos += 20_000_000;
        input.gamepad1.a = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Stop);

        input.now_nanos += 20_000_000;
        input.hardware.intake_motor = false;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.intake, IntakeCommand::Hold);
    }

    #[test]
    fn right_bumper_fires_below_flywheel_speed_and_held_bumper_does_not_retrigger() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.right_trigger = 1.0;
        input.gamepad1.right_bumper = true;
        assert!(!input.flywheel.at_speed(3_000.0));
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Stroke);
        assert_eq!(op.load_state(), LoadState::Stroking);

        input.now_nanos += 20_000_000;
        input.loader.busy = true;
        input.loader.phase = LoaderPhase::Stroking;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Hold);

        input.now_nanos += 20_000_000;
        input.loader.busy = false;
        input.loader.phase = LoaderPhase::Stroked;
        assert!(op.update(&input, &mut world, &mut shot).arm_shot_detector);

        input.now_nanos += 20_000_000;
        input.shot_state = ShotState::Confirmed;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Retract);
        assert_eq!(op.load_state(), LoadState::Retracting);

        input.now_nanos += 20_000_000;
        input.loader.busy = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Hold);

        input.now_nanos += 20_000_000;
        input.loader.busy = false;
        input.loader.phase = LoaderPhase::Home;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Hold);
        assert!(output.idle_shot_detector);
        assert_eq!(op.load_state(), LoadState::Idle);

        input.now_nanos += 20_000_000;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Hold);
        assert_eq!(op.load_state(), LoadState::Idle);

        input.now_nanos += 20_000_000;
        input.gamepad1.right_bumper = false;
        op.update(&input, &mut world, &mut shot);
        input.now_nanos += 20_000_000;
        input.gamepad1.right_bumper = true;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(output.loader, LoaderCommand::Stroke);
    }

    #[test]
    fn start_resets_imu_yaw_only_on_rising_edges() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.start = true;
        assert!(op.update(&input, &mut world, &mut shot).reset_imu_yaw);

        input.now_nanos += 20_000_000;
        assert!(!op.update(&input, &mut world, &mut shot).reset_imu_yaw);

        input.now_nanos += 20_000_000;
        input.gamepad1.start = false;
        assert!(!op.update(&input, &mut world, &mut shot).reset_imu_yaw);

        input.now_nanos += 20_000_000;
        input.gamepad1.start = true;
        assert!(op.update(&input, &mut world, &mut shot).reset_imu_yaw);
    }

    #[test]
    fn normal_drive_uses_left_stick_translation_and_right_stick_rotation() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.left_stick_y = -0.8;
        input.gamepad1.left_stick_x = 0.3;
        input.gamepad1.right_stick_x = -0.2;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(
            output.drive,
            DriveCommand {
                forward: 0.8,
                strafe: 0.3,
                turn: -0.2,
            }
        );
    }

    #[test]
    fn default_raw_drive_uses_sticks_but_tilt_is_the_final_gate() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.left_stick_y = -0.8;
        input.gamepad1.left_stick_x = 0.3;
        input.gamepad1.right_stick_x = -0.2;
        input.tipping = true;
        input.tilt_deg = 40.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert!(op.raw_stick_drive());
        assert_eq!(output.drive, DriveCommand::ZERO);
        input.now_nanos += 20_000_000;
        input.tipping = false;
        input.tilt_deg = 0.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert_eq!(
            output.drive,
            DriveCommand {
                forward: 0.8,
                strafe: 0.3,
                turn: -0.2,
            }
        );
    }

    #[test]
    fn raw_drive_is_default_and_y_enables_close_opponent_protection() {
        let mut op = started();
        let mut world = TestWorld::default();
        world.opponents.push(TrackedObject {
            id: 9,
            label: "opponent".to_owned(),
            field_x_cm: 50.0,
            field_y_cm: 0.0,
            vel_x_cm_per_sec: 0.0,
            vel_y_cm_per_sec: 0.0,
            last_seen_nanos: 1_000_000_000,
            position_sigma_cm: 1.0,
            contested: false,
            invalidation_reason: None,
            ..TrackedObject::default()
        });
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.gamepad1.left_stick_y = -1.0;
        let output = op.update(&input, &mut world, &mut shot);
        assert!(op.raw_stick_drive());
        assert_eq!(output.drive.forward, 1.0);

        input.now_nanos += 20_000_000;
        input.gamepad1.y = true;
        let assisted = op.update(&input, &mut world, &mut shot);
        assert!(!op.raw_stick_drive());
        assert_eq!(assisted.drive, DriveCommand::ZERO);
    }

    #[test]
    fn telemetry_percent_caption_stays_literal() {
        let mut op = started();
        let mut world = TestWorld::default();
        let mut shot = TestShot(3_000.0);
        let mut input = full_input();
        input.hive_target = Some(HiveTarget {
            label: "HIVE 100% aligned".to_owned(),
            distance_cm: 100.0,
            bearing_deg: 0.0,
            ..HiveTarget::default()
        });
        let output = op.update(&input, &mut world, &mut shot);
        let line = output
            .telemetry
            .iter()
            .find(|line| line.caption.as_deref() == Some("HIVE 100% aligned"))
            .expect("literal target caption");
        assert!(line.text.contains("100.0 cm"));
    }

    #[test]
    fn stop_flushes_and_disables_every_actuator() {
        let mut op = started();
        let output = op.stop();
        assert_eq!(op.phase(), TeleOpPhase::Stopped);
        assert_eq!(output.drive, DriveCommand::ZERO);
        assert_eq!(output.intake, IntakeCommand::Stop);
        assert!(output.stop_flywheel);
        assert!(output.flush_drivetrain);
        assert!(output.force_motor_poll);
        assert!(output.close_vision);
        assert!(output.stop_blackbox);
        assert!(output.done);
    }
}

/// SelfPlay shares only the platform-neutral vision, mechanism and telemetry
/// boundaries above. It is re-exported as `opmodes::self_play` by the module
/// adapter while this work is confined to the TeleOp-owned source file.
pub mod self_play {
    use super::*;
    use crate::self_play_behaviors::{FlowerPullEvent, SelfPlayFlowerPull};

    pub const OPMODE_NAME: &str = "BioBuzz SelfPlay TeleOp";
    pub const OPMODE_GROUP: &str = "TeleOp";
    const PLANNER_INTERVAL_NANOS: i64 = 500_000_000;
    const RECOVERY_TIMEOUT_NANOS: i64 = (globals::SHOT_RECOVERY_TIMEOUT_MS * 1e6) as i64;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum SelfPlayPhase {
        HardwareUnavailable,
        AwaitingStart,
        Running,
        Stopped,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum FireState {
        Idle,
        Stroking,
        Watching,
        Recovering,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Default)]
    pub struct DriveVelocity {
        pub forward: f64,
        /// Road Runner left-positive lateral power.
        pub strafe_left: f64,
        /// Road Runner counter-clockwise-positive angular power.
        pub turn_ccw: f64,
    }

    impl DriveVelocity {
        pub const ZERO: Self = Self {
            forward: 0.0,
            strafe_left: 0.0,
            turn_ccw: 0.0,
        };

        pub fn pose_velocity(self) -> PoseVelocity2d {
            PoseVelocity2d::new(self.forward, self.strafe_left, self.turn_ccw)
        }
    }

    #[derive(Debug, Clone, PartialEq)]
    pub struct SelfPlayInput {
        pub now_nanos: i64,
        pub gamepad1: Gamepad,
        pub hardware: HardwareProbeReport,
        pub pose: RobotPose,
        pub sightings: Vec<Sighting>,
        pub hive_target: Option<HiveTarget>,
        pub nearest_flower: Option<RelativeTarget>,
        pub flywheel: FlywheelFrame,
        pub loader: LoaderFrame,
        pub shot_state: ShotState,
        /// PickupCurrentSensor.update(spinning=true), supplied by the adapter.
        pub pickup_current_bump: bool,
        /// Latest IntakeJamGuard state, used only for decision logging.
        pub intake_jammed: bool,
        /// TiltGuard.isTipping(), including the global enable switch.
        pub tipping: bool,
        pub tilt_deg: f64,
        pub battery_volts: f64,
        pub op_mode_is_active: bool,
        pub stop_requested: bool,
    }

    impl Default for SelfPlayInput {
        fn default() -> Self {
            let teleop = TeleOpInput::default();
            Self {
                now_nanos: 0,
                gamepad1: Gamepad::default(),
                hardware: teleop.hardware,
                pose: RobotPose::default(),
                sightings: Vec::new(),
                hive_target: None,
                nearest_flower: None,
                flywheel: FlywheelFrame::default(),
                loader: LoaderFrame::default(),
                shot_state: ShotState::Idle,
                pickup_current_bump: false,
                intake_jammed: false,
                tipping: false,
                tilt_deg: 0.0,
                battery_volts: 0.0,
                op_mode_is_active: true,
                stop_requested: false,
            }
        }
    }

    #[derive(Debug, Clone, PartialEq)]
    pub struct SelfPlayOutput {
        pub drive: DriveVelocity,
        pub intake: IntakeCommand,
        pub flywheel_rpm: Option<f64>,
        pub stop_flywheel: bool,
        pub update_flywheel: bool,
        pub reset_flywheel_stall: bool,
        pub loader: LoaderCommand,
        pub arm_shot_detector: bool,
        pub idle_shot_detector: bool,
        pub set_april_tags_enabled: Option<bool>,
        pub publish_overlay: bool,
        pub overlay_target: Option<HiveTarget>,
        pub attach_vision_to_roadrunner: bool,
        pub force_motor_poll: bool,
        pub close_vision: bool,
        pub sleep_millis: Option<u64>,
        pub start_blackbox: bool,
        pub stop_blackbox: bool,
        pub log_hardware_probe: bool,
        pub ensure_shot_predictor_loaded: bool,
        pub events: Vec<BlackBoxRecord>,
        pub logs: Vec<BlackBoxRecord>,
        pub telemetry: Vec<Telemetry>,
        pub include_world_model_log: bool,
        pub done: bool,
    }

    impl Default for SelfPlayOutput {
        fn default() -> Self {
            Self {
                drive: DriveVelocity::ZERO,
                intake: IntakeCommand::Hold,
                flywheel_rpm: None,
                stop_flywheel: false,
                update_flywheel: false,
                reset_flywheel_stall: false,
                loader: LoaderCommand::Hold,
                arm_shot_detector: false,
                idle_shot_detector: false,
                set_april_tags_enabled: None,
                publish_overlay: false,
                overlay_target: None,
                attach_vision_to_roadrunner: false,
                force_motor_poll: false,
                close_vision: false,
                sleep_millis: None,
                start_blackbox: false,
                stop_blackbox: false,
                log_hardware_probe: false,
                ensure_shot_predictor_loaded: false,
                events: Vec::new(),
                logs: Vec::new(),
                telemetry: Vec::new(),
                include_world_model_log: false,
                done: false,
            }
        }
    }

    pub struct BioBuzzSelfPlay {
        phase: SelfPlayPhase,
        alliance: TeamColor,
        shooter: ShooterModel,
        balls_held: i32,
        terminal_pickup: TerminalPickupController,
        flower_pull: SelfPlayFlowerPull,
        fire_state: FireState,
        commanded_rpm: f64,
        recovery_since_nanos: i64,
        clock_start_nanos: i64,
        last_decision: Option<PlannerDecision>,
        last_logged_decision: Option<(PlannerAction, i32)>,
        last_decision_nanos: i64,
        last_state_log_nanos: i64,
        last_stall_reset: bool,
    }

    impl BioBuzzSelfPlay {
        pub fn new() -> Self {
            Self {
                phase: SelfPlayPhase::AwaitingStart,
                alliance: globals::selected_team(),
                shooter: ShooterModel::new(),
                balls_held: 0,
                terminal_pickup: TerminalPickupController::new(),
                flower_pull: SelfPlayFlowerPull::new(1_000_000_000),
                fire_state: FireState::Idle,
                commanded_rpm: 0.0,
                recovery_since_nanos: 0,
                clock_start_nanos: -1,
                last_decision: None,
                last_logged_decision: None,
                last_decision_nanos: 0,
                last_state_log_nanos: 0,
                last_stall_reset: false,
            }
        }

        pub fn phase(&self) -> SelfPlayPhase {
            self.phase
        }

        pub fn alliance(&self) -> TeamColor {
            self.alliance
        }

        pub fn balls_held(&self) -> i32 {
            self.balls_held
        }

        pub fn fire_state(&self) -> FireState {
            self.fire_state
        }

        /// Full autonomy hardware is a hard gate. The degraded path starts only
        /// logging and never constructs or commands moving hardware or vision.
        pub fn initialize(&mut self, input: &SelfPlayInput) -> SelfPlayOutput {
            let mut output = SelfPlayOutput {
                start_blackbox: true,
                log_hardware_probe: true,
                ..SelfPlayOutput::default()
            };
            if !input.hardware.full_autonomy() {
                self.phase = SelfPlayPhase::HardwareUnavailable;
                output
                    .events
                    .push(BlackBoxRecord::new("autonomy_unavailable", vec![]));
            } else {
                self.phase = SelfPlayPhase::AwaitingStart;
                output.loader = LoaderCommand::Home;
                output.ensure_shot_predictor_loaded = true;
                output.attach_vision_to_roadrunner = true;
            }
            output
        }

        pub fn init_step<W: WorldPlanner>(
            &mut self,
            input: &SelfPlayInput,
            world: &W,
        ) -> SelfPlayOutput {
            if input.stop_requested {
                return self.stop();
            }
            let mut output = SelfPlayOutput::default();
            if self.phase == SelfPlayPhase::HardwareUnavailable {
                output.telemetry = unavailable_telemetry(input);
                output.sleep_millis = Some(50);
                return output;
            }
            if self.phase != SelfPlayPhase::AwaitingStart {
                return output;
            }
            self.select_alliance(input.gamepad1);
            output.telemetry = vec![
                Telemetry::line("SELF-PLAY: the robot drives itself."),
                Telemetry::line("HOLD LEFT TRIGGER = deadman (release = STOP)"),
                Telemetry::line("Y during the match = force a score run"),
                Telemetry::text("ALLIANCE", team_name(self.alliance)),
                Telemetry::line("D-pad LEFT/RIGHT selects alliance"),
                Telemetry::text("Planner", world.summary()),
            ];
            output
        }

        pub fn start(&mut self, input: &SelfPlayInput) -> SelfPlayOutput {
            if self.phase == SelfPlayPhase::HardwareUnavailable {
                let mut output = SelfPlayOutput::default();
                output.telemetry = unavailable_telemetry(input);
                output.sleep_millis = Some(50);
                return output;
            }
            self.phase = SelfPlayPhase::Running;
            self.clock_start_nanos = input.now_nanos;
            let mut output = SelfPlayOutput::default();
            output.events.push(BlackBoxRecord::new(
                "match_start",
                vec![
                    (
                        "alliance",
                        LogValue::Text(team_name(self.alliance).to_owned()),
                    ),
                    ("batteryV", LogValue::Float(input.battery_volts)),
                ],
            ));
            output
        }

        pub fn update<W: WorldPlanner, S: ShotModel>(
            &mut self,
            input: &SelfPlayInput,
            world: &mut W,
            shot: &mut S,
        ) -> SelfPlayOutput {
            if self.phase == SelfPlayPhase::HardwareUnavailable {
                if input.stop_requested {
                    return self.stop();
                }
                let mut output = SelfPlayOutput::default();
                output.telemetry = unavailable_telemetry(input);
                output.sleep_millis = Some(50);
                return output;
            }
            if input.stop_requested || !input.op_mode_is_active {
                return self.stop();
            }
            if self.phase != SelfPlayPhase::Running {
                return SelfPlayOutput::default();
            }
            let now = input.now_nanos;
            let remaining = (globals::MATCH_TELEOP_SECONDS
                - now.wrapping_sub(self.clock_start_nanos) as f64 / 1e9)
                .max(0.0);
            let px = input.pose.x_cm();
            let py = input.pose.y_cm();
            let heading = input.pose.heading_rad;
            let mut output = SelfPlayOutput {
                update_flywheel: true,
                stop_flywheel: true,
                publish_overlay: true,
                overlay_target: input.hive_target.clone(),
                ..SelfPlayOutput::default()
            };
            if input.gamepad1.back && !self.last_stall_reset {
                output.reset_flywheel_stall = true;
            }
            self.last_stall_reset = input.gamepad1.back;
            world.update(&input.sightings, Some(px), Some(py), heading, now);
            world.update_hive(input.hive_target.as_ref(), Some(px), Some(py), heading, now);

            if now.wrapping_sub(self.last_decision_nanos) > PLANNER_INTERVAL_NANOS {
                let mut decision = world.decide(self.balls_held, remaining, px, py);
                if input.gamepad1.y {
                    decision.action = PlannerAction::GoScore;
                    decision.target_id = -1;
                    decision.target_label = "Hive".to_owned();
                    decision.rationale = "HUMAN HINT (Y): force score".to_owned();
                }
                let key = (decision.action, decision.target_id);
                if self.last_logged_decision != Some(key) {
                    output
                        .logs
                        .push(decision_record(&decision, self.balls_held, remaining));
                    self.last_logged_decision = Some(key);
                }
                self.last_decision = Some(decision);
                self.last_decision_nanos = now;
            }
            let decision = self.last_decision.clone().unwrap_or_default();

            let deadman = input.gamepad1.left_trigger > 0.5;
            let tipping = input.tipping;
            if !deadman || tipping {
                output.set_april_tags_enabled = Some(false);
                self.terminal_pickup.reset_approach();
                self.flower_pull.reset();
                output.drive = DriveVelocity::ZERO;
                output.intake = IntakeCommand::Stop;
                output.stop_flywheel = true;
                if input.loader.available {
                    output.loader = LoaderCommand::Home;
                }
                output.idle_shot_detector = true;
                self.fire_state = FireState::Idle;
                self.recovery_since_nanos = 0;
                output.logs.push(BlackBoxRecord::new(
                    "guard",
                    vec![
                        ("record", LogValue::Text("guard".to_owned())),
                        ("deadman", LogValue::Bool(deadman)),
                        ("tipping", LogValue::Bool(tipping)),
                        ("tiltDeg", LogValue::Float(input.tilt_deg)),
                    ],
                ));
                output.telemetry.push(Telemetry::text(
                    "SUPERVISOR",
                    if !deadman {
                        "DEADMAN RELEASED — stopped"
                    } else {
                        "TILT GUARD — stopped"
                    },
                ));
                return output;
            }

            output.set_april_tags_enabled = Some(decision.action == PlannerAction::GoScore);
            let started_stroke = self.execute(input, world, shot, &decision, &mut output);
            if !started_stroke {
                self.advance_fire(input, &mut output);
            }
            if self.fire_state != FireState::Idle {
                output.stop_flywheel = false;
                output.flywheel_rpm = Some(self.commanded_rpm);
            }
            if now.wrapping_sub(self.last_state_log_nanos)
                > (1e9 / globals::BLACKBOX_STATE_LOG_HZ) as i64
            {
                self.last_state_log_nanos = now;
                output
                    .logs
                    .push(self.state_record(input, &decision, remaining, px, py));
                output.include_world_model_log = true;
            }
            if input.flywheel.stalled {
                output.telemetry.push(Telemetry::line(format!(
                    "!! FLYWHEEL {} STALLED — motors OFF; clear jam, press Back !!",
                    input.flywheel.stall_side
                )));
            }
            output.telemetry.extend([
                Telemetry::text("CLOCK", format!("{remaining:.0}s left")),
                Telemetry::text(
                    "PLAN",
                    format!("{} — {}", decision.action.name(), decision.rationale),
                ),
                Telemetry::text(
                    "BALLS HELD",
                    format!("{} / {}", self.balls_held, globals::MAX_BALLS_HELD),
                ),
                Telemetry::text("WORLD", world.summary()),
                Telemetry::text(
                    "FLYWHEEL",
                    format!(
                        "{:.0} / {:.0} RPM",
                        input.flywheel.left_rpm, input.flywheel.right_rpm
                    ),
                ),
            ]);
            output
        }

        pub fn stop(&mut self) -> SelfPlayOutput {
            let unavailable = self.phase == SelfPlayPhase::HardwareUnavailable;
            self.phase = SelfPlayPhase::Stopped;
            if unavailable {
                return SelfPlayOutput {
                    stop_blackbox: true,
                    done: true,
                    ..SelfPlayOutput::default()
                };
            }
            self.terminal_pickup.reset_approach();
            self.flower_pull.reset();
            self.fire_state = FireState::Idle;
            SelfPlayOutput {
                drive: DriveVelocity::ZERO,
                intake: IntakeCommand::Stop,
                stop_flywheel: true,
                update_flywheel: true,
                idle_shot_detector: true,
                set_april_tags_enabled: Some(false),
                force_motor_poll: true,
                close_vision: true,
                stop_blackbox: true,
                done: true,
                ..SelfPlayOutput::default()
            }
        }

        fn select_alliance(&mut self, pad: Gamepad) {
            if pad.dpad_left {
                self.alliance = TeamColor::Red;
                globals::set_selected_team(TeamColor::Red);
            } else if pad.dpad_right {
                self.alliance = TeamColor::Blue;
                globals::set_selected_team(TeamColor::Blue);
            }
        }

        fn execute<W: WorldPlanner, S: ShotModel>(
            &mut self,
            input: &SelfPlayInput,
            world: &mut W,
            shot: &mut S,
            decision: &PlannerDecision,
            output: &mut SelfPlayOutput,
        ) -> bool {
            let now = input.now_nanos;
            let px = input.pose.x_cm();
            let py = input.pose.y_cm();
            let heading = input.pose.heading_rad;
            if decision.action != PlannerAction::CollectBall {
                self.terminal_pickup.reset_approach();
            }
            if decision.action != PlannerAction::UseFlower {
                self.flower_pull.reset();
            }
            let mut started_stroke = false;
            match decision.action {
                PlannerAction::CollectBall => {
                    let track = world.chaseable_track_by_id(decision.target_id, now);
                    if let Some(track) = track {
                        output.intake = IntakeCommand::JamGuard;
                        if input.intake_jammed {
                            output.logs.push(BlackBoxRecord::new(
                                "jam",
                                vec![
                                    ("record", LogValue::Text("jam".to_owned())),
                                    ("state", LogValue::Text("JAMMED".to_owned())),
                                ],
                            ));
                        }
                        let terminal = self.terminal_pickup.update(
                            &track_snapshot(&track),
                            px,
                            py,
                            heading,
                            input.pickup_current_bump,
                            now,
                            true,
                        );
                        if terminal.phase == TerminalPickupPhase::Aborted {
                            world.invalidate_ball(track.id, &terminal.reason);
                            output.drive = DriveVelocity::ZERO;
                            self.terminal_pickup.reset_approach();
                            output.events.push(BlackBoxRecord::new(
                                "terminal_aborted",
                                vec![
                                    ("targetId", LogValue::Integer(track.id as i64)),
                                    ("why", LogValue::Text(terminal.reason.clone())),
                                ],
                            ));
                        } else if terminal.pickup_confirmed {
                            self.balls_held = (self.balls_held + 1).min(globals::MAX_BALLS_HELD);
                            world.remove_ball(track.id);
                            output.drive = DriveVelocity::ZERO;
                            self.terminal_pickup.reset_approach();
                            output.events.push(BlackBoxRecord::new(
                                "ball_collected",
                                vec![
                                    ("targetId", LogValue::Integer(track.id as i64)),
                                    ("label", LogValue::Text(track.label.clone())),
                                    ("how", LogValue::Text(terminal.reason.clone())),
                                    ("ballsHeld", LogValue::Integer(self.balls_held as i64)),
                                ],
                            ));
                        } else {
                            let max_power = if terminal.phase == TerminalPickupPhase::Blind {
                                globals::TERMINAL_BLIND_MAX_POWER
                            } else {
                                0.6
                            };
                            output.drive = steer_to(
                                track.field_x_cm,
                                track.field_y_cm,
                                px,
                                py,
                                heading,
                                max_power,
                            );
                        }
                        output.telemetry.push(Telemetry::text(
                            format!("PICKUP {}", track.id),
                            format!(
                                "{:?} | {:.0}cm | sigma {:.0}cm",
                                terminal.phase, terminal.distance_cm, track.position_sigma_cm
                            ),
                        ));
                    } else {
                        output.drive = DriveVelocity::ZERO;
                        output.intake = IntakeCommand::StopAndResetJamGuard;
                        self.terminal_pickup.reset_approach();
                    }
                }
                PlannerAction::GoScore => {
                    output.intake = IntakeCommand::StopAndResetJamGuard;
                    let target = input.hive_target.as_ref();
                    if let Some(target) = target {
                        let (forward, turn) = hive_scoring::range_correction(Some(target));
                        output.drive = DriveVelocity {
                            forward,
                            strafe_left: 0.0,
                            turn_ccw: turn,
                        };
                        let aligned = hive_scoring::zone_of(Some(target)) == ScoringZone::Aligned;
                        if aligned {
                            let base_rpm = self.shooter.rpm_for_distance(target.distance_cm);
                            let rpm = shot
                                .adjust_rpm(base_rpm, target.distance_cm, "selfplay")
                                .clamp(0.0, globals::FLYWHEEL_OPERATING_MAX_RPM);
                            self.commanded_rpm = rpm;
                            if self.balls_held > 0 {
                                output.stop_flywheel = false;
                                output.flywheel_rpm = Some(rpm);
                            }
                            if input.flywheel.at_speed(rpm)
                                && self.fire_state == FireState::Idle
                                && self.balls_held > 0
                                && input.loader.phase == LoaderPhase::Home
                                && !input.loader.busy
                            {
                                output.loader = LoaderCommand::Stroke;
                                self.fire_state = FireState::Stroking;
                                started_stroke = true;
                                output.events.push(BlackBoxRecord::new(
                                    "fire_start",
                                    vec![
                                        ("rpm", LogValue::Float(rpm)),
                                        ("distanceCm", LogValue::Float(target.distance_cm)),
                                        ("ballsHeld", LogValue::Integer(self.balls_held as i64)),
                                    ],
                                ));
                            }
                        }
                    } else if let Some((hive_x, hive_y)) = world.hive() {
                        output.drive = steer_to(hive_x, hive_y, px, py, heading, 0.6);
                    } else {
                        output.drive = DriveVelocity {
                            forward: 0.0,
                            strafe_left: 0.0,
                            turn_ccw: -HiveScoringConfig::SEARCH_TURN_POWER,
                        };
                    }
                }
                PlannerAction::UseFlower => {
                    let live = input.nearest_flower.as_ref();
                    let in_range = live
                        .map(|flower| flower.distance_cm <= globals::FLOWER_APPROACH_CM + 5.0)
                        .unwrap_or(false);
                    let pull = self.flower_pull.update(decision.target_id, in_range, now);
                    output.drive = if in_range || self.flower_pull.reversing() {
                        DriveVelocity::ZERO
                    } else {
                        steer_to(
                            decision.target_field_x_cm,
                            decision.target_field_y_cm,
                            px,
                            py,
                            heading,
                            0.6,
                        )
                    };
                    output.intake = if self.flower_pull.reversing() {
                        IntakeCommand::Hold
                    } else {
                        IntakeCommand::JamGuard
                    };
                    match pull {
                        FlowerPullEvent::StartReverse => {
                            output.intake = IntakeCommand::Spin(-1.0);
                            output.force_motor_poll = true;
                        }
                        FlowerPullEvent::Complete => {
                            output.intake = IntakeCommand::Spin(1.0);
                            self.balls_held = (self.balls_held + 1).min(globals::MAX_BALLS_HELD);
                            output.events.push(BlackBoxRecord::new(
                                "flower_pull",
                                vec![
                                    (
                                        "distanceCm",
                                        live.map(|flower| LogValue::Float(flower.distance_cm))
                                            .unwrap_or(LogValue::Null),
                                    ),
                                    ("ballsHeld", LogValue::Integer(self.balls_held as i64)),
                                ],
                            ));
                        }
                        FlowerPullEvent::None => {}
                    }
                }
                PlannerAction::Park | PlannerAction::Hold => {
                    output.drive = DriveVelocity::ZERO;
                    output.intake = IntakeCommand::StopAndResetJamGuard;
                }
            }
            started_stroke
        }

        fn advance_fire(&mut self, input: &SelfPlayInput, output: &mut SelfPlayOutput) {
            match self.fire_state {
                FireState::Stroking if !input.loader.busy => {
                    output.arm_shot_detector = true;
                    self.fire_state = FireState::Watching;
                }
                FireState::Watching
                    if matches!(input.shot_state, ShotState::Confirmed | ShotState::Missed) =>
                {
                    self.balls_held = (self.balls_held - 1).max(0);
                    output.loader = LoaderCommand::Retract;
                    self.fire_state = FireState::Recovering;
                    self.recovery_since_nanos = input.now_nanos;
                    output.events.push(BlackBoxRecord::new(
                        "fire_ball_done",
                        vec![("ballsHeld", LogValue::Integer(self.balls_held as i64))],
                    ));
                }
                FireState::Recovering => {
                    let recovered = !input.loader.busy
                        && input.loader.phase == LoaderPhase::Home
                        && input.flywheel.at_speed(self.commanded_rpm);
                    let timed_out = self.recovery_since_nanos != 0
                        && input.now_nanos.wrapping_sub(self.recovery_since_nanos)
                            > RECOVERY_TIMEOUT_NANOS;
                    if recovered || timed_out {
                        output.idle_shot_detector = true;
                        self.fire_state = FireState::Idle;
                        self.recovery_since_nanos = 0;
                    }
                }
                _ => {}
            }
        }

        fn state_record(
            &self,
            input: &SelfPlayInput,
            decision: &PlannerDecision,
            remaining: f64,
            px: f64,
            py: f64,
        ) -> BlackBoxRecord {
            BlackBoxRecord::new(
                "state",
                vec![
                    ("record", LogValue::Text("state".to_owned())),
                    ("remainingSec", LogValue::Float(remaining)),
                    ("poseXcm", LogValue::Float(px)),
                    ("poseYcm", LogValue::Float(py)),
                    ("headingRad", LogValue::Float(input.pose.heading_rad)),
                    ("ballsHeld", LogValue::Integer(self.balls_held as i64)),
                    ("action", LogValue::Text(decision.action.name().to_owned())),
                    ("targetId", LogValue::Integer(decision.target_id as i64)),
                    ("flyL", LogValue::Float(input.flywheel.left_rpm)),
                    ("flyR", LogValue::Float(input.flywheel.right_rpm)),
                    ("flyLA", optional_float(input.flywheel.left_current_amps)),
                    ("flyRA", optional_float(input.flywheel.right_current_amps)),
                    ("flyStalled", LogValue::Bool(input.flywheel.stalled)),
                    ("batteryV", LogValue::Float(input.battery_volts)),
                    ("tiltDeg", LogValue::Float(input.tilt_deg)),
                ],
            )
        }
    }

    impl Default for BioBuzzSelfPlay {
        fn default() -> Self {
            Self::new()
        }
    }

    fn steer_to(
        field_x_cm: f64,
        field_y_cm: f64,
        pose_x_cm: f64,
        pose_y_cm: f64,
        heading_rad: f64,
        max_power: f64,
    ) -> DriveVelocity {
        let dx = field_x_cm - pose_x_cm;
        let dy = field_y_cm - pose_y_cm;
        let heading_error = wrap_radians(dy.atan2(dx) - heading_rad);
        let distance = dx.hypot(dy);
        DriveVelocity {
            forward: coerce(
                0.012 * distance * heading_error.cos(),
                -max_power,
                max_power,
            ),
            strafe_left: coerce(
                0.012 * distance * heading_error.sin() * 0.5,
                -max_power / 2.0,
                max_power / 2.0,
            ),
            turn_ccw: coerce(0.04 * heading_error, -0.35, 0.35),
        }
    }

    fn decision_record(
        decision: &PlannerDecision,
        balls_held: i32,
        remaining_sec: f64,
    ) -> BlackBoxRecord {
        BlackBoxRecord::new(
            "selfplay_decision",
            vec![
                ("record", LogValue::Text("decision".to_owned())),
                ("source", LogValue::Text("selfplay".to_owned())),
                ("action", LogValue::Text(decision.action.name().to_owned())),
                ("targetId", LogValue::Integer(decision.target_id as i64)),
                ("target", LogValue::Text(decision.target_label.clone())),
                ("rationale", LogValue::Text(decision.rationale.clone())),
                ("expectedValue", LogValue::Float(decision.expected_value)),
                ("estCostSec", LogValue::Float(decision.estimated_cost_sec)),
                ("ballsHeld", LogValue::Integer(balls_held as i64)),
                ("remainingSec", LogValue::Float(remaining_sec)),
            ],
        )
    }

    fn unavailable_telemetry(input: &SelfPlayInput) -> Vec<Telemetry> {
        vec![
            Telemetry::line("!! AUTONOMOUS HARDWARE NOT DETECTED !!"),
            Telemetry::line("SelfPlay stays PARKED — run BioBuzz TeleOp (manual) instead."),
            Telemetry::text("Missing", input.hardware.missing_list().join(", ")),
        ]
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        struct World {
            decision: PlannerDecision,
            tracks: Vec<TrackedObject>,
            removed: Vec<i32>,
            invalidated: Vec<i32>,
            hive: Option<(f64, f64)>,
        }

        impl Default for World {
            fn default() -> Self {
                Self {
                    decision: PlannerDecision::default(),
                    tracks: Vec::new(),
                    removed: Vec::new(),
                    invalidated: Vec::new(),
                    hive: None,
                }
            }
        }

        impl WorldPlanner for World {
            fn update(
                &mut self,
                _sightings: &[Sighting],
                _pose_x_cm: Option<f64>,
                _pose_y_cm: Option<f64>,
                _heading_rad: f64,
                _now_nanos: i64,
            ) {
            }

            fn update_hive(
                &mut self,
                _target: Option<&HiveTarget>,
                _pose_x_cm: Option<f64>,
                _pose_y_cm: Option<f64>,
                _heading_rad: f64,
                _now_nanos: i64,
            ) {
            }

            fn chaseable_balls(&self, _now_nanos: i64) -> Vec<TrackedObject> {
                self.tracks.clone()
            }

            fn opponents(&self) -> Vec<TrackedObject> {
                Vec::new()
            }

            fn invalidate_ball(&mut self, id: i32, _reason: &str) {
                self.invalidated.push(id);
            }

            fn remove_ball(&mut self, id: i32) {
                self.removed.push(id);
            }

            fn hive(&self) -> Option<(f64, f64)> {
                self.hive
            }

            fn summary(&self) -> String {
                "test world".to_owned()
            }

            fn decide(
                &mut self,
                _balls_held: i32,
                _remaining_sec: f64,
                _robot_x_cm: f64,
                _robot_y_cm: f64,
            ) -> PlannerDecision {
                self.decision.clone()
            }
        }

        struct Shot;
        impl ShotModel for Shot {
            fn adjust_rpm(&mut self, _rpm: f64, _distance_cm: f64, _source: &str) -> f64 {
                3_000.0
            }
        }

        struct HighShot;
        impl ShotModel for HighShot {
            fn adjust_rpm(&mut self, _rpm: f64, _distance_cm: f64, _source: &str) -> f64 {
                6_000.0
            }
        }

        fn input() -> SelfPlayInput {
            SelfPlayInput {
                now_nanos: 1_000_000_000,
                gamepad1: Gamepad {
                    left_trigger: 0.75,
                    ..Gamepad::default()
                },
                hardware: HardwareProbeReport {
                    drive_motors: true,
                    up_camera: true,
                    front_camera: true,
                    imu: true,
                    flywheel_left: true,
                    flywheel_right: true,
                    intake_motor: true,
                    loader_servo: true,
                },
                ..SelfPlayInput::default()
            }
        }

        fn running(input: &SelfPlayInput) -> BioBuzzSelfPlay {
            let mut op = BioBuzzSelfPlay::new();
            op.initialize(input);
            op.start(input);
            op
        }

        fn track(id: i32, distance_cm: f64) -> TrackedObject {
            TrackedObject {
                id,
                label: "Pollen".to_owned(),
                field_x_cm: distance_cm,
                field_y_cm: 0.0,
                vel_x_cm_per_sec: 0.0,
                vel_y_cm_per_sec: 0.0,
                last_seen_nanos: 1_000_000_000,
                position_sigma_cm: 1.0,
                contested: false,
                invalidation_reason: None,
                ..TrackedObject::default()
            }
        }

        #[test]
        fn missing_hardware_stays_parked_without_actuator_commands() {
            let mut op = BioBuzzSelfPlay::new();
            let input = SelfPlayInput::default();
            let initialized = op.initialize(&input);
            assert_eq!(op.phase(), SelfPlayPhase::HardwareUnavailable);
            assert_eq!(initialized.loader, LoaderCommand::Hold);
            assert!(!initialized.attach_vision_to_roadrunner);
            assert!(
                initialized
                    .events
                    .iter()
                    .any(|event| event.name == "autonomy_unavailable")
            );
            let output = op.init_step(&input, &World::default());
            assert_eq!(output.sleep_millis, Some(50));
            assert!(
                output
                    .telemetry
                    .iter()
                    .any(|line| line.text.contains("PARKED"))
            );
            let stopped = op.stop();
            assert!(!stopped.stop_flywheel);
            assert!(!stopped.close_vision);
            assert!(stopped.stop_blackbox);
        }

        #[test]
        fn confirmed_pickup_counts_and_removes_exactly_one_track() {
            let input = input();
            let mut op = running(&input);
            let mut world = World::default();
            world.decision = PlannerDecision {
                action: PlannerAction::CollectBall,
                target_id: 7,
                ..PlannerDecision::default()
            };
            world.tracks.push(track(7, 3.0));
            let mut shot = Shot;
            let mut frame = input.clone();
            frame.pickup_current_bump = true;
            let output = op.update(&frame, &mut world, &mut shot);
            assert_eq!(op.balls_held(), 1);
            assert_eq!(world.removed, vec![7]);
            assert_eq!(output.drive, DriveVelocity::ZERO);
            assert!(
                output
                    .events
                    .iter()
                    .any(|event| event.name == "ball_collected")
            );
        }

        #[test]
        fn selfplay_stays_off_while_travelling_and_holding() {
            let input = input();
            let mut op = running(&input);
            op.balls_held = 1;
            let mut world = World {
                decision: PlannerDecision {
                    action: PlannerAction::GoScore,
                    ..PlannerDecision::default()
                },
                hive: Some((100.0, 0.0)),
                ..World::default()
            };
            let mut shot = Shot;
            let travelling = op.update(&input, &mut world, &mut shot);
            assert!(travelling.stop_flywheel);
            assert_eq!(travelling.flywheel_rpm, None);

            let mut frame = input.clone();
            frame.now_nanos += 600_000_000;
            world.decision.action = PlannerAction::Hold;
            let holding = op.update(&frame, &mut world, &mut shot);
            assert!(holding.stop_flywheel);
            assert_eq!(holding.flywheel_rpm, None);
        }

        #[test]
        fn aligned_selfplay_shot_spins_at_the_operational_cap() {
            let input = input();
            let mut op = running(&input);
            op.balls_held = 1;
            let mut world = World {
                decision: PlannerDecision {
                    action: PlannerAction::GoScore,
                    ..PlannerDecision::default()
                },
                ..World::default()
            };
            let mut frame = input.clone();
            frame.hive_target = Some(HiveTarget {
                distance_cm: 100.0,
                bearing_deg: 0.0,
                ..HiveTarget::default()
            });
            let mut shot = HighShot;
            let spinning = op.update(&frame, &mut world, &mut shot);
            assert!(!spinning.stop_flywheel);
            assert_eq!(spinning.flywheel_rpm, Some(3_000.0));
            assert_eq!(op.commanded_rpm, 3_000.0);
            assert_eq!(spinning.loader, LoaderCommand::Hold);

            frame.now_nanos += 600_000_000;
            frame.flywheel.left_rpm = 3_000.0;
            frame.flywheel.right_rpm = 3_000.0;
            let firing = op.update(&frame, &mut world, &mut shot);
            assert_eq!(firing.loader, LoaderCommand::Stroke);
            assert_eq!(firing.flywheel_rpm, Some(3_000.0));
        }

        #[test]
        fn deadman_release_cancels_mid_stroke_and_homes_loader() {
            let input = input();
            let mut op = running(&input);
            let mut world = World::default();
            world.decision = PlannerDecision {
                action: PlannerAction::CollectBall,
                target_id: 7,
                ..PlannerDecision::default()
            };
            world.tracks.push(track(7, 3.0));
            let mut shot = Shot;
            let mut frame = input.clone();
            frame.pickup_current_bump = true;
            op.update(&frame, &mut world, &mut shot);

            frame.now_nanos += 600_000_000;
            frame.pickup_current_bump = false;
            frame.hive_target = Some(HiveTarget {
                distance_cm: 100.0,
                bearing_deg: 0.0,
                ..HiveTarget::default()
            });
            frame.flywheel.left_rpm = 3_000.0;
            frame.flywheel.right_rpm = 3_000.0;
            world.decision = PlannerDecision {
                action: PlannerAction::GoScore,
                ..PlannerDecision::default()
            };
            let firing = op.update(&frame, &mut world, &mut shot);
            assert_eq!(firing.loader, LoaderCommand::Stroke);
            assert_eq!(op.fire_state(), FireState::Stroking);

            frame.now_nanos += 20_000_000;
            frame.gamepad1.left_trigger = 0.0;
            frame.loader.busy = true;
            frame.loader.phase = LoaderPhase::Stroking;
            let stopped = op.update(&frame, &mut world, &mut shot);
            assert_eq!(stopped.drive, DriveVelocity::ZERO);
            assert_eq!(stopped.intake, IntakeCommand::Stop);
            assert!(stopped.stop_flywheel);
            assert_eq!(stopped.loader, LoaderCommand::Home);
            assert!(stopped.idle_shot_detector);
            assert_eq!(op.fire_state(), FireState::Idle);
        }

        #[test]
        fn missed_shot_recovers_on_timeout_without_deadlock() {
            let input = input();
            let mut op = running(&input);
            let mut world = World::default();
            world.decision = PlannerDecision {
                action: PlannerAction::CollectBall,
                target_id: 7,
                ..PlannerDecision::default()
            };
            world.tracks.push(track(7, 3.0));
            let mut shot = Shot;
            let mut frame = input.clone();
            frame.pickup_current_bump = true;
            op.update(&frame, &mut world, &mut shot);

            frame.now_nanos += 600_000_000;
            frame.pickup_current_bump = false;
            frame.hive_target = Some(HiveTarget {
                distance_cm: 100.0,
                ..HiveTarget::default()
            });
            frame.flywheel.left_rpm = 3_000.0;
            frame.flywheel.right_rpm = 3_000.0;
            world.decision = PlannerDecision {
                action: PlannerAction::GoScore,
                ..PlannerDecision::default()
            };
            op.update(&frame, &mut world, &mut shot);
            frame.now_nanos += 20_000_000;
            frame.loader.phase = LoaderPhase::Stroked;
            assert!(op.update(&frame, &mut world, &mut shot).arm_shot_detector);
            frame.now_nanos += 20_000_000;
            frame.shot_state = ShotState::Missed;
            let missed = op.update(&frame, &mut world, &mut shot);
            assert_eq!(missed.loader, LoaderCommand::Retract);
            assert_eq!(op.balls_held(), 0);
            assert_eq!(op.fire_state(), FireState::Recovering);

            frame.now_nanos += RECOVERY_TIMEOUT_NANOS + 1;
            frame.loader.phase = LoaderPhase::Home;
            frame.flywheel.left_rpm = 0.0;
            frame.flywheel.right_rpm = 0.0;
            world.decision = PlannerDecision::default();
            let recovered = op.update(&frame, &mut world, &mut shot);
            assert!(recovered.idle_shot_detector);
            assert_eq!(op.fire_state(), FireState::Idle);
        }

        #[test]
        fn flower_pull_is_nonblocking_and_completes_once() {
            let input = input();
            let mut op = running(&input);
            let mut world = World::default();
            world.decision = PlannerDecision {
                action: PlannerAction::UseFlower,
                target_id: 4,
                ..PlannerDecision::default()
            };
            let mut shot = Shot;
            let mut frame = input.clone();
            frame.nearest_flower = Some(RelativeTarget {
                label: "Flower".to_owned(),
                distance_cm: 25.0,
                bearing_deg: 0.0,
            });
            let start = op.update(&frame, &mut world, &mut shot);
            assert_eq!(start.intake, IntakeCommand::Spin(-1.0));
            assert!(start.force_motor_poll);
            assert_eq!(op.balls_held(), 0);
            frame.now_nanos += 1_000_000_000;
            frame.nearest_flower = None;
            let complete = op.update(&frame, &mut world, &mut shot);
            assert_eq!(complete.intake, IntakeCommand::Spin(1.0));
            assert_eq!(op.balls_held(), 1);
            frame.now_nanos += 20_000_000;
            op.update(&frame, &mut world, &mut shot);
            assert_eq!(op.balls_held(), 1);
        }

        #[test]
        fn steering_left_target_has_left_positive_strafe() {
            let drive = steer_to(0.0, 100.0, 0.0, 0.0, 0.0, 0.6);
            assert!(drive.strafe_left > 0.0);
            assert!(drive.turn_ccw > 0.0);
        }
    }
}
