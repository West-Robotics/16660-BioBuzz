//! Production batch adapter for the hardware-only diagnostic OpModes.
//!
//! Camera/AprilTag/TFLite diagnostics are deliberately rejected by the factory
//! until their measurements are transported. Nothing in this adapter invents
//! vision data. All actuator frames include explicit safe values, including on
//! initialization and stop.

use std::collections::VecDeque;
use std::path::PathBuf;

use crate::batch::{Batch, BatchBuilder};
use crate::blackbox::JsonValue;
use crate::driveconfig;
use crate::engine::Engine;
use crate::globals;
use crate::hardware::{HardwareProbeReport, PerDeviceProbeReport};
use crate::motors::{
    Drivetrain, FlyWheel, Loader, LoaderPhase, MotorCommand, MotorReadError, MotorState,
    ShotDetector, ShotState, ZeroPowerBehavior,
};
use crate::opmodes::drive_direction_tests::{
    DirectionButtons, DriveDirectionCheck, DriveDirectionCommand,
    FlywheelDirectionTest as FlywheelDirectionState, FlywheelTestMode,
};
use crate::opmodes::reenter_starting_area::{
    OPMODE_NAME as REENTRY_NAME, ReenterStartingAreaAuto, ReentryDriveCommand, ReentryInput,
};
use crate::opmodes::teleop::Telemetry;
use crate::opmodes::test_opmodes::{
    CalibrationButtons, FlywheelCalibration, FlywheelCalibrationOutput, FlywheelFirePhase,
};
use crate::pre_flight_check::{
    self, OPMODE_METADATA as PREFLIGHT_METADATA, PreflightCheck, PreflightFlywheelCommand,
    PreflightFlywheelReading, PreflightImuReading, PreflightInput, PreflightLoaderCommand,
    PreflightLoaderReading, PreflightPhase,
};
use crate::roadrunner::mecanum_drive::MecanumDrive;
use crate::roadrunner::{
    DeadWheelLocalizerSample, DriveLocalizerSample, ImuSample, LocalizerInput, Pose2d,
    RawEncoderSample,
};

pub const WHEEL_DIRECTION_NAME: &str = "Wheel Direction Test";
pub const FLYWHEEL_DIRECTION_NAME: &str = "Flywheel Direction Test";
pub const DRIVE_DIRECTION_NAME: &str = "Drive Direction Check";
pub const FLYWHEEL_CALIBRATION_NAME: &str = "Flywheel Calibration";
pub const CAMERA_CALIBRATION_NAME: &str = "Camera Calibration (C270)";
pub const VISUAL_LOCALIZATION_NAME: &str = "Visual Localization Test";
pub const NEURAL_NET_NAME: &str = "Neural Net Test";

/// Creates only diagnostic OpModes owned by this module.
///
/// `None` lets the main runtime handle production TeleOp/Autonomous names (or
/// reject an unknown name). Vision-dependent modes return `Some(Err(..))` so
/// they cannot accidentally run with empty, fabricated detections.
pub fn try_create_diagnostic_op_mode(name: &str) -> Option<Result<Box<dyn Engine>, String>> {
    let mode = match name {
        REENTRY_NAME => Mode::Reentry(ReentryRuntime::new()),
        WHEEL_DIRECTION_NAME => Mode::WheelDirection,
        FLYWHEEL_DIRECTION_NAME => Mode::FlywheelDirection(FlywheelDirectionRuntime::new()),
        DRIVE_DIRECTION_NAME => Mode::DriveDirection(DriveDirectionRuntime::new()),
        FLYWHEEL_CALIBRATION_NAME => Mode::FlywheelCalibration(FlywheelCalibrationRuntime::new()),
        name if name == PREFLIGHT_METADATA.name => Mode::Preflight(PreflightRuntime::new()),
        VISUAL_LOCALIZATION_NAME => {
            return Some(Err(format!(
                "unsupported Rust OpMode {name:?}: visual-localization measurements are not transported"
            )));
        }
        CAMERA_CALIBRATION_NAME => {
            return Some(Err(format!(
                "unsupported Rust OpMode {name:?}: AprilTag corners and floor-target observations are not transported"
            )));
        }
        NEURAL_NET_NAME => {
            return Some(Err(format!(
                "unsupported Rust OpMode {name:?}: TFLite detections and vision telemetry are not transported"
            )));
        }
        _ => return None,
    };
    Some(Ok(Box::new(DiagnosticRuntime::new(mode))))
}

#[derive(Clone, Copy, Debug)]
struct Buttons {
    a: bool,
    b: bool,
    x: bool,
    y: bool,
    back: bool,
    dpad_up: bool,
    dpad_down: bool,
    dpad_left: bool,
    dpad_right: bool,
}

impl Buttons {
    fn parse(batch: &Batch) -> Result<Self, String> {
        Ok(Self {
            a: boolean(batch, "g1.a", false)?,
            b: boolean(batch, "g1.b", false)?,
            x: boolean(batch, "g1.x", false)?,
            y: boolean(batch, "g1.y", false)?,
            back: boolean(batch, "g1.back", false)?,
            dpad_up: boolean(batch, "g1.dpadUp", false)?,
            dpad_down: boolean(batch, "g1.dpadDown", false)?,
            dpad_left: boolean(batch, "g1.dpadLeft", false)?,
            dpad_right: boolean(batch, "g1.dpadRight", false)?,
        })
    }

    fn direction(self) -> DirectionButtons {
        DirectionButtons {
            a: self.a,
            b: self.b,
            x: self.x,
            y: self.y,
            back: self.back,
            dpad_up: self.dpad_up,
            dpad_down: self.dpad_down,
        }
    }

    fn calibration(self) -> CalibrationButtons {
        CalibrationButtons {
            a: self.a,
            b: self.b,
            x: self.x,
            y: self.y,
            back: self.back,
            dpad_up: self.dpad_up,
            dpad_down: self.dpad_down,
            dpad_left: self.dpad_left,
            dpad_right: self.dpad_right,
        }
    }
}

#[derive(Clone, Copy)]
struct Lifecycle {
    now_nanos: i64,
    started: bool,
    active: bool,
    stop: bool,
}

impl Lifecycle {
    fn parse(batch: &Batch) -> Result<Self, String> {
        Ok(Self {
            now_nanos: integer(batch, "now", 0)?,
            started: boolean(batch, "started", false)?,
            active: boolean(batch, "active", true)?,
            stop: boolean(batch, "stop", false)?,
        })
    }
}

struct Tick<'a> {
    batch: &'a Batch,
    now_nanos: i64,
    started: bool,
    buttons: Buttons,
    hardware: HardwareProbeReport,
}

enum Mode {
    Reentry(ReentryRuntime),
    WheelDirection,
    FlywheelDirection(FlywheelDirectionRuntime),
    DriveDirection(DriveDirectionRuntime),
    FlywheelCalibration(FlywheelCalibrationRuntime),
    Preflight(PreflightRuntime),
}

struct DiagnosticRuntime {
    mode: Mode,
    initialized: bool,
    started: bool,
    stopped: bool,
    terminal_telemetry: Vec<Telemetry>,
    blackbox_dir: PathBuf,
    blackbox_started: bool,
}

impl DiagnosticRuntime {
    fn new(mode: Mode) -> Self {
        Self {
            mode,
            initialized: false,
            started: false,
            stopped: false,
            terminal_telemetry: Vec::new(),
            blackbox_dir: PathBuf::new(),
            blackbox_started: false,
        }
    }

    fn run(&mut self, batch: &Batch) -> Result<Vec<u8>, String> {
        let lifecycle = Lifecycle::parse(batch)?;
        if let Some(directory) = batch.get("blackbox.dir").filter(|path| !path.is_empty()) {
            self.blackbox_dir = PathBuf::from(directory);
        }
        let stop_requested = lifecycle.stop || self.started && !lifecycle.active;
        if stop_requested || self.stopped {
            self.stopped = true;
            self.stop_blackbox();
            let mut stopped = Commands::stopped();
            // RustLinearOpMode performs one final stop exchange and clears the
            // Driver Station telemetry before applying that exchange. Preserve
            // a completed diagnostic report across that final exchange.
            stopped.telemetry = self.terminal_telemetry.clone();
            return stopped.encode();
        }

        let hardware = hardware(batch)?;
        let buttons = Buttons::parse(batch)?;
        if lifecycle.started && lifecycle.active {
            self.started = true;
        }
        let tick = Tick {
            batch,
            now_nanos: lifecycle.now_nanos,
            started: self.started,
            buttons,
            hardware,
        };
        let first = !self.initialized;
        if first && !self.blackbox_dir.as_os_str().is_empty() {
            let label = match &self.mode {
                Mode::FlywheelCalibration(_) => Some("flywheel-calibration"),
                Mode::Preflight(_) => Some("preflight"),
                _ => None,
            };
            if let Some(label) = label {
                self.blackbox_started = crate::blackbox::global().start(&self.blackbox_dir, label);
            }
        }
        let mut commands = match &mut self.mode {
            Mode::Reentry(runtime) => runtime.run(&tick, first)?,
            Mode::WheelDirection => wheel_direction(&tick),
            Mode::FlywheelDirection(runtime) => runtime.run(&tick)?,
            Mode::DriveDirection(runtime) => runtime.run(&tick)?,
            Mode::FlywheelCalibration(runtime) => runtime.run(&tick)?,
            Mode::Preflight(runtime) => runtime.run(&tick)?,
        };
        self.initialized = true;
        if commands.done {
            commands.make_safe_terminal();
            self.terminal_telemetry = commands.telemetry.clone();
            self.stopped = true;
            self.stop_blackbox();
        }
        commands.encode()
    }

    fn stop_blackbox(&mut self) {
        if self.blackbox_started {
            crate::blackbox::global().stop();
            self.blackbox_started = false;
        }
    }
}

impl Engine for DiagnosticRuntime {
    fn update(&mut self, input: &[u8]) -> Result<Vec<u8>, String> {
        self.run(&Batch::parse(input)?)
    }
}

struct Commands {
    /// FL, BL, BR, FR, in the Java adapter's wire order.
    drive: [f64; 4],
    drive_zero_power: Option<&'static str>,
    fly_left_rpm: f64,
    fly_right_rpm: f64,
    fly_left_brake: bool,
    fly_right_brake: bool,
    intake_power: f64,
    loader_position: Option<f64>,
    reset_imu_yaw: bool,
    telemetry: Vec<Telemetry>,
    done: bool,
    sleep_ms: i64,
    event_count: usize,
}

impl Default for Commands {
    fn default() -> Self {
        Self {
            drive: [0.0; 4],
            drive_zero_power: None,
            fly_left_rpm: 0.0,
            fly_right_rpm: 0.0,
            fly_left_brake: true,
            fly_right_brake: true,
            intake_power: 0.0,
            loader_position: Some(globals::LOADER_HOME_POSITION),
            reset_imu_yaw: false,
            telemetry: Vec::new(),
            done: false,
            sleep_ms: 0,
            event_count: 0,
        }
    }
}

impl Commands {
    fn stopped() -> Self {
        Self {
            drive_zero_power: Some("BRAKE"),
            done: true,
            ..Self::default()
        }
    }

    fn line(&mut self, text: impl Into<String>) {
        self.telemetry.push(Telemetry::line(text));
    }

    fn data(&mut self, caption: impl Into<String>, text: impl Into<String>) {
        self.telemetry.push(Telemetry::text(caption, text));
    }

    fn set_flywheel(&mut self, flywheel: &FlyWheel) {
        if !flywheel.stalled() {
            self.fly_left_rpm = flywheel.left_target_rpm();
            self.fly_right_rpm = flywheel.right_target_rpm();
        }
        self.fly_left_brake = motor_brake(flywheel.fly_wheel_left.as_ref());
        self.fly_right_brake = motor_brake(flywheel.fly_wheel_right.as_ref());
    }

    fn make_safe_terminal(&mut self) {
        self.drive = [0.0; 4];
        self.drive_zero_power = Some("BRAKE");
        self.fly_left_rpm = 0.0;
        self.fly_right_rpm = 0.0;
        self.fly_left_brake = true;
        self.fly_right_brake = true;
        self.intake_power = 0.0;
        self.loader_position = Some(globals::LOADER_HOME_POSITION);
        self.sleep_ms = 0;
    }

    fn encode(self) -> Result<Vec<u8>, String> {
        let mut output = BatchBuilder::new();
        for (key, value) in [
            ("drive.fl", self.drive[0]),
            ("drive.bl", self.drive[1]),
            ("drive.br", self.drive[2]),
            ("drive.fr", self.drive[3]),
            ("fly.leftRpm", self.fly_left_rpm),
            ("fly.rightRpm", self.fly_right_rpm),
            ("intake.power", self.intake_power),
        ] {
            output.add_f64(key, value)?;
        }
        output.add_bool("fly.leftBrake", self.fly_left_brake);
        output.add_bool("fly.rightBrake", self.fly_right_brake);
        if let Some(behavior) = self.drive_zero_power {
            output.add("drive.zeroPower", behavior);
        }
        if let Some(position) = self.loader_position {
            output.add_f64("loader.position", position)?;
        }
        output.add_bool("resetImuYaw", self.reset_imu_yaw);
        output.add_bool("done", self.done);
        output.add_i64("sleepMs", self.sleep_ms.max(0));
        output.add_i64("eventCount", self.event_count as i64);
        for line in self.telemetry {
            output.add(
                "telemetry",
                &format!("{}\u{1f}{}", line.caption.unwrap_or_default(), line.text),
            );
        }
        Ok(output.finish())
    }
}

fn motor_brake(motor: Option<&MotorState>) -> bool {
    motor.is_none_or(|motor| motor.zero_power_behavior == ZeroPowerBehavior::Brake)
}

fn missing_drive() -> Commands {
    let mut commands = Commands::default();
    commands.line("!! DRIVE MOTORS NOT DETECTED !!");
    commands.line("Check the Driver Station configuration.");
    commands.sleep_ms = 50;
    commands
}

fn wheel_direction(tick: &Tick<'_>) -> Commands {
    if !tick.hardware.drive_motors {
        return missing_drive();
    }
    let mut commands = Commands::default();
    commands.line("WHEEL DIRECTION TEST");
    commands.line("A=frontleft  B=frontright  X=backleft  Y=backright");
    commands.line("D-pad UP = all four forward");
    if tick.started {
        // Pure helper order is FL, FR, BL, BR; Java wire order is FL, BL, BR, FR.
        let [fl, fr, bl, br] =
            crate::opmodes::drive_direction_tests::wheel_direction_powers(tick.buttons.direction());
        commands.drive = [fl, bl, br, fr];
    }
    for (caption, key, reversed) in [
        ("frontleft", "enc.fl", driveconfig::FL_REVERSED),
        ("frontright", "enc.fr", driveconfig::FR_REVERSED),
        ("backleft", "enc.bl", driveconfig::BL_REVERSED),
        ("backright", "enc.br", driveconfig::BR_REVERSED),
    ] {
        let encoder = tick.batch.get(key).unwrap_or("unavailable");
        commands.data(caption, format!("reversed={reversed} enc={encoder}"));
    }
    commands.line("TRUE/FALSE = REVERSED flag. Enc frozen while spinning = dead encoder.");
    commands
}

struct ReentryRuntime {
    auto: ReenterStartingAreaAuto,
    drive: PositionDrive,
}

impl ReentryRuntime {
    fn new() -> Self {
        Self {
            auto: ReenterStartingAreaAuto::new(),
            drive: PositionDrive::new(),
        }
    }

    fn run(&mut self, tick: &Tick<'_>, first: bool) -> Result<Commands, String> {
        let encoders_ready = self.drive.ingest(tick.batch)?;
        let input = ReentryInput {
            now_nanos: tick.now_nanos,
            drive_motors_detected: tick.hardware.drive_motors && encoders_ready,
            started: tick.started,
            stop_requested: false,
        };
        let output = if first {
            self.auto.initialize(input)
        } else {
            self.auto.update(input)
        };
        self.drive.apply(output.drive);
        let mut commands = Commands::default();
        commands.drive = self.drive.powers();
        commands.sleep_ms = output.sleep_ms;
        commands.done = output.done;
        if tick.hardware.drive_motors && !encoders_ready {
            commands.line("!! DRIVE ENCODERS UNAVAILABLE — POSITION MOVE DISABLED !!");
        }
        for line in output.telemetry {
            commands.telemetry.push(Telemetry {
                caption: line.caption.map(str::to_owned),
                text: line.text,
            });
        }
        // Java polls hardware on every exchange; sleepMs retains the pure
        // state machine's cooperative 20 ms motor-event-loop cadence.
        Ok(commands)
    }
}

/// Retains the shared drivetrain's position targets and translates them to the
/// raw-power-only Java motor boundary. NextFTC uses the same position kP in the
/// shared model; encoder signs and Java motor directions cancel exactly once.
struct PositionDrive {
    drivetrain: Drivetrain,
    encoders_ready: bool,
}

impl PositionDrive {
    fn new() -> Self {
        Self {
            drivetrain: Drivetrain::new(),
            encoders_ready: false,
        }
    }

    fn ingest(&mut self, batch: &Batch) -> Result<bool, String> {
        let samples = [
            optional_i32(batch, "enc.fl")?,
            optional_i32(batch, "enc.fr")?,
            optional_i32(batch, "enc.bl")?,
            optional_i32(batch, "enc.br")?,
        ];
        self.encoders_ready = samples.iter().all(Option::is_some);
        if !self.encoders_ready {
            self.drivetrain.flush_motors_default();
            return Ok(false);
        }
        let values = samples.map(Option::unwrap);
        for (motor, raw) in [
            (&mut self.drivetrain.front_left, values[0]),
            (&mut self.drivetrain.front_right, values[1]),
            (&mut self.drivetrain.back_left, values[2]),
            (&mut self.drivetrain.back_right, values[3]),
        ] {
            motor.encoder_position_rad = f64::from(raw) * motor.angle_per_count_rad;
        }
        Ok(true)
    }

    fn apply(&mut self, command: ReentryDriveCommand) {
        if !self.encoders_ready {
            self.drivetrain.flush_motors_default();
            return;
        }
        match command {
            ReentryDriveCommand::Hold => {}
            ReentryDriveCommand::Move { distance_cm, speed } => {
                if distance_cm >= 0.0 {
                    self.drivetrain.drive_forward(distance_cm, speed);
                } else {
                    self.drivetrain.drive_backward(-distance_cm, speed);
                }
            }
            ReentryDriveCommand::Flush => self.drivetrain.flush_motors_default(),
        }
    }

    fn move_by(&mut self, distance_cm: f64, speed: f64) {
        self.apply(ReentryDriveCommand::Move { distance_cm, speed });
    }

    fn flush(&mut self) {
        self.drivetrain.flush_motors_default();
    }

    fn powers(&self) -> [f64; 4] {
        if !self.encoders_ready {
            return [0.0; 4];
        }
        [
            position_power(&self.drivetrain.front_left),
            position_power(&self.drivetrain.back_left),
            position_power(&self.drivetrain.back_right),
            position_power(&self.drivetrain.front_right),
        ]
    }
}

fn position_power(motor: &MotorState) -> f64 {
    match motor.command {
        MotorCommand::PositionRad(target) => {
            ((target - motor.encoder_position_rad) * motor.position_constants.k_p).clamp(-1.0, 1.0)
        }
        MotorCommand::VelocityRpm(rpm) => (rpm / globals::DRIVE_MOTOR_MAX_RPM).clamp(-1.0, 1.0),
        MotorCommand::None => 0.0,
    }
}

struct FlywheelDirectionRuntime {
    state: FlywheelDirectionState,
    flywheel: FlyWheel,
    profile: Option<(bool, bool)>,
}

impl FlywheelDirectionRuntime {
    fn new() -> Self {
        Self {
            state: FlywheelDirectionState::new(),
            flywheel: FlyWheel::new(false, false),
            profile: None,
        }
    }

    fn run(&mut self, tick: &Tick<'_>) -> Result<Commands, String> {
        let profile = (tick.hardware.flywheel_left, tick.hardware.flywheel_right);
        if self.profile != Some(profile) {
            self.profile = Some(profile);
            self.flywheel = FlyWheel::new(profile.0, profile.1);
        }
        ingest_flywheel(&mut self.flywheel, tick.batch, tick.now_nanos)?;
        let mut commands = Commands::default();
        if !tick.hardware.any_flywheel() {
            commands.line("!! NO FLYWHEEL MOTORS DETECTED !!");
            commands.line("Configure flywheelleft and/or flywheelright.");
            commands.sleep_ms = 50;
            return Ok(commands);
        }

        commands.line("FLYWHEEL DIRECTION TEST");
        commands.line("A=left only  B=right only  X=both  Y=stop");
        commands.line("DPAD UP=6000 RPM  DPAD DOWN=2000 RPM");
        commands.line("The two wheels MUST counter-rotate.");
        if tick.started {
            let output = self.state.update(tick.buttons.direction());
            if output.reset_stall {
                self.flywheel.reset_stall();
            }
            match output.mode {
                FlywheelTestMode::Left => {
                    self.flywheel.spin_one_wheel_to_rpm(true, output.target_rpm)
                }
                FlywheelTestMode::Right => self
                    .flywheel
                    .spin_one_wheel_to_rpm(false, output.target_rpm),
                FlywheelTestMode::Both => self.flywheel.spin_to_rpm(output.target_rpm),
                FlywheelTestMode::Stop => self.flywheel.stop(false),
            }
            commands.data("Commanded", format!("{:.0} RPM", output.target_rpm));
        } else {
            self.flywheel.stop(false);
        }
        add_flywheel_telemetry(&mut commands, &self.flywheel);
        commands.set_flywheel(&self.flywheel);
        Ok(commands)
    }
}

struct DriveDirectionRuntime {
    state: DriveDirectionCheck,
    drive: PositionDrive,
    localizer: Option<MecanumDrive>,
    imu_reset_requested: bool,
    pending: VecDeque<DriveDirectionCommand>,
    move_ends_nanos: Option<i64>,
    move_label: &'static str,
}

impl DriveDirectionRuntime {
    fn new() -> Self {
        Self {
            state: DriveDirectionCheck::new(),
            drive: PositionDrive::new(),
            localizer: None,
            imu_reset_requested: false,
            pending: VecDeque::new(),
            move_ends_nanos: None,
            move_label: "idle",
        }
    }

    fn run(&mut self, tick: &Tick<'_>) -> Result<Commands, String> {
        let encoders_ready = self.drive.ingest(tick.batch)?;
        let mut commands = Commands::default();
        if !tick.hardware.drive_motors {
            return Ok(missing_drive());
        }
        commands.line("DRIVE DIRECTION CHECK");
        commands.line("A = forward 50cm | B = backward 50cm | X(hold) = live pose");
        if !tick.started {
            self.drive.flush();
            return Ok(commands);
        }
        if !encoders_ready {
            self.pending.clear();
            self.move_ends_nanos = None;
            self.drive.flush();
            commands.line("!! DRIVE ENCODERS UNAVAILABLE — POSITION MOVE DISABLED !!");
            return Ok(commands);
        }

        if tick.hardware.imu && !self.imu_reset_requested {
            // Reset first, then construct the localizer from the next batch so
            // a pre-reset yaw cannot become a fabricated heading delta.
            self.imu_reset_requested = true;
            commands.reset_imu_yaw = true;
            commands.line("IMU yaw reset requested; localizer starts next tick.");
            commands.sleep_ms = 5;
            return Ok(commands);
        }
        if let Some(sample) = localizer_input(tick.batch, &tick.hardware, tick.now_nanos)? {
            if self.localizer.is_none() {
                self.localizer = Some(
                    MecanumDrive::new(Pose2d::default(), &sample, tick.hardware.imu)
                        .map_err(|error| error.to_string())?,
                );
            }
            if let Some(localizer) = self.localizer.as_mut() {
                localizer
                    .update_pose_estimate(&sample)
                    .map_err(|error| error.to_string())?;
            }
        }

        self.pending
            .extend(self.state.update(tick.buttons.direction()));
        if self
            .move_ends_nanos
            .is_some_and(|deadline| tick.now_nanos >= deadline)
        {
            self.drive.flush();
            self.move_ends_nanos = None;
            self.move_label = "idle";
        }
        if self.move_ends_nanos.is_none() {
            if let Some(command) = self.pending.pop_front() {
                let (distance, power, settle_ms, label) = match command {
                    DriveDirectionCommand::Forward {
                        distance_cm,
                        power,
                        settle_ms,
                    } => (distance_cm, power, settle_ms, "forward"),
                    DriveDirectionCommand::Backward {
                        distance_cm,
                        power,
                        settle_ms,
                    } => (-distance_cm, power, settle_ms, "backward"),
                };
                self.drive.move_by(distance, power);
                self.move_ends_nanos = Some(
                    tick.now_nanos
                        .wrapping_add((settle_ms as i64).wrapping_mul(1_000_000)),
                );
                self.move_label = label;
            }
        }
        commands.drive = self.drive.powers();
        commands.data("Move", self.move_label);
        if self.move_ends_nanos.is_some() {
            commands.sleep_ms = 20;
        }
        if tick.buttons.x {
            if let Some(localizer) = self.localizer.as_ref() {
                let pose = localizer.pose();
                commands.data(
                    "Pose (in)",
                    format!(
                        "x={:.2} y={:.2} hdg={:.1} deg",
                        pose.position.x,
                        pose.position.y,
                        pose.heading.to_double().to_degrees()
                    ),
                );
                commands.data("Expect after A", "x=+19.69 y=0 hdg=0");
                commands.data(
                    "Localizer",
                    if localizer.using_dead_wheels {
                        "dead wheels"
                    } else {
                        "drive motors"
                    },
                );
            } else {
                commands.data("Localizer", "unavailable (encoder sample missing)");
            }
        } else {
            for (caption, text) in driveconfig::summary() {
                commands.data(caption, text);
            }
        }
        Ok(commands)
    }
}

struct FlywheelCalibrationRuntime {
    calibration: FlywheelCalibration,
    flywheel: FlyWheel,
    loader: Loader,
    shot_detector: ShotDetector,
    fire_phase: FlywheelFirePhase,
    shot_commanded_rpm: f64,
    last_fire: bool,
    last_reset: bool,
    profile: Option<(bool, bool, bool)>,
}

impl FlywheelCalibrationRuntime {
    fn new() -> Self {
        Self {
            calibration: FlywheelCalibration::new(),
            flywheel: FlyWheel::new(false, false),
            loader: Loader::new(),
            shot_detector: ShotDetector::new(),
            fire_phase: FlywheelFirePhase::Ready,
            shot_commanded_rpm: 0.0,
            last_fire: false,
            last_reset: false,
            profile: None,
        }
    }

    fn run(&mut self, tick: &Tick<'_>) -> Result<Commands, String> {
        let profile = (
            tick.hardware.flywheel_left,
            tick.hardware.flywheel_right,
            tick.hardware.loader_servo,
        );
        if self.profile != Some(profile) {
            self.profile = Some(profile);
            self.calibration.initialize(profile.0, profile.1, profile.2);
            self.flywheel = FlyWheel::new(profile.0, profile.1);
            self.loader = Loader::new();
            self.shot_detector = ShotDetector::new();
            self.fire_phase = FlywheelFirePhase::Ready;
            self.last_fire = false;
            self.last_reset = false;
        }
        ingest_flywheel(&mut self.flywheel, tick.batch, tick.now_nanos)?;
        let mut commands = Commands::default();
        if !tick.hardware.any_flywheel() || !tick.hardware.loader_servo {
            self.flywheel.stop(true);
            commands.set_flywheel(&self.flywheel);
            commands.line("!! SHOOTER HARDWARE NOT DETECTED !!");
            commands.line("Calibration needs at least one flywheel motor + the loader servo.");
            commands.sleep_ms = 50;
            return Ok(commands);
        }

        commands.line("FLYWHEEL CALIBRATION (6 RPM steps)");
        commands.line("DPAD UP/DOWN: pick RPM step   DPAD LEFT/RIGHT: fine +/-25");
        commands.line("A: toggle spin   B: stop   X: FIRE one ball (loader)");
        if !tick.started {
            self.flywheel.stop(false);
            commands.set_flywheel(&self.flywheel);
            commands.data("RPM now", format!("{:.0}", 6000.0));
            return Ok(commands);
        }

        let buttons = tick.buttons;
        let reset_edge = buttons.back && !self.last_reset;
        let fire_edge = buttons.x && !self.last_fire;
        self.last_reset = buttons.back;
        self.last_fire = buttons.x;
        if reset_edge {
            self.flywheel.reset_stall();
        }

        // The pure calibration API has no sensor-ingestion methods. Reuse its
        // RPM/step/button state, but keep firing in the public hardware models
        // where real RPM and loader timing are available. Hiding X prevents the
        // sensorless internal shot watcher from consuming the fire sequence.
        let mut calibration_buttons = buttons.calibration();
        calibration_buttons.x = false;
        calibration_buttons.back = false;
        let output = self.calibration.update(calibration_buttons, tick.now_nanos);
        self.apply_fire(fire_edge, &output, tick.now_nanos);
        if output.spinning {
            self.flywheel.spin_to_rpm(output.commanded_rpm);
        } else {
            self.flywheel.stop(false);
        }
        self.flywheel.update_at(tick.now_nanos);
        self.advance_fire(tick.now_nanos, &mut commands);

        commands.set_flywheel(&self.flywheel);
        commands.loader_position = Some(self.loader.servo().position);
        add_flywheel_telemetry(&mut commands, &self.flywheel);
        commands.data("Commanded", format!("{:.0} RPM", output.commanded_rpm));
        commands.data(
            "Step",
            format!(
                "{}/{} (fine {:+.0})",
                output.step_idx + 1,
                output.step_count,
                output.fine_rpm
            ),
        );
        commands.data(
            "AT SPEED",
            self.flywheel
                .is_at_speed_default(output.commanded_rpm)
                .to_string(),
        );
        commands.data("Fire phase", format!("{:?}", self.fire_phase));
        commands.data("Shot", shot_state_name(self.shot_detector.state()));
        commands.data(
            "Last dip",
            format!("{:.0} RPM", self.shot_detector.last_dip_rpm()),
        );
        commands.data(
            "Loader",
            format!("{:?}", self.loader.phase_at(tick.now_nanos)),
        );
        commands.data(
            "FILM THIS SHOT",
            format!("{:.0} RPM -> ? cm", output.commanded_rpm),
        );
        Ok(commands)
    }

    fn apply_fire(&mut self, fire_edge: bool, output: &FlywheelCalibrationOutput, now_nanos: i64) {
        if self.fire_phase == FlywheelFirePhase::Ready
            && fire_edge
            && output.spinning
            && !self.loader.busy_at(now_nanos)
            && self.loader.phase_at(now_nanos) == LoaderPhase::Home
            && self.loader.stroke_at(now_nanos)
        {
            self.shot_commanded_rpm = output.commanded_rpm;
            self.fire_phase = FlywheelFirePhase::Stroking;
            self.shot_detector.idle();
        }
    }

    fn advance_fire(&mut self, now_nanos: i64, commands: &mut Commands) {
        if self.fire_phase == FlywheelFirePhase::Stroking && !self.loader.busy_at(now_nanos) {
            self.shot_detector.arm_at(&self.flywheel, now_nanos);
            self.fire_phase = FlywheelFirePhase::Watching;
        }
        if self.fire_phase != FlywheelFirePhase::Watching {
            return;
        }
        let shot = self.shot_detector.update_at(&self.flywheel, now_nanos);
        if shot == ShotState::Armed {
            return;
        }
        self.loader.retract_at(now_nanos);
        crate::blackbox::global().event(
            "calibration_shot",
            &[
                ("commandedRpm", JsonValue::F64(self.shot_commanded_rpm)),
                ("dipRpm", JsonValue::F64(self.shot_detector.last_dip_rpm())),
                (
                    "result",
                    JsonValue::String(shot_state_name(shot).to_owned()),
                ),
            ],
        );
        commands.event_count += 1;
        self.fire_phase = FlywheelFirePhase::Ready;
    }
}

fn shot_state_name(state: ShotState) -> &'static str {
    match state {
        ShotState::Idle => "IDLE",
        ShotState::Armed => "ARMED",
        ShotState::Confirmed => "CONFIRMED",
        ShotState::Missed => "MISSED",
    }
}

fn add_flywheel_telemetry(commands: &mut Commands, flywheel: &FlyWheel) {
    if flywheel.stalled() {
        commands.line(format!(
            "!! {} STALLED — motors OFF; clear jam, press Back !!",
            flywheel.stall_side()
        ));
    }
    commands.data(
        "Current L/R (A)",
        format!(
            "{:.1} / {:.1}",
            flywheel.left_current_amps().unwrap_or(-1.0),
            flywheel.right_current_amps().unwrap_or(-1.0)
        ),
    );
    commands.data(
        "Measured L/R",
        format!(
            "{:.0} / {:.0} RPM",
            flywheel.measured_left_rpm(),
            flywheel.measured_right_rpm()
        ),
    );
}

fn ingest_flywheel(flywheel: &mut FlyWheel, batch: &Batch, now_nanos: i64) -> Result<(), String> {
    if let Some(motor) = flywheel.fly_wheel_left.as_mut() {
        motor.encoder_velocity_rpm = optional_number(batch, "fly.leftRpm")?
            .map_or_else(|| Err(MotorReadError::new("left RPM unavailable")), Ok);
        motor.current_amps = optional_number(batch, "fly.leftCurrent")?
            .ok_or_else(|| MotorReadError::new("left current unavailable"));
    }
    if let Some(motor) = flywheel.fly_wheel_right.as_mut() {
        motor.encoder_velocity_rpm = optional_number(batch, "fly.rightRpm")?
            .map_or_else(|| Err(MotorReadError::new("right RPM unavailable")), Ok);
        motor.current_amps = optional_number(batch, "fly.rightCurrent")?
            .ok_or_else(|| MotorReadError::new("right current unavailable"));
    }
    flywheel.update_at(now_nanos);
    Ok(())
}

struct PreflightRuntime {
    check: PreflightCheck,
    flywheel: FlyWheel,
    flywheel_profile: Option<(bool, bool)>,
    loader_home_attempted: bool,
    imu_reset_requested: bool,
    encoder_motion_started_nanos: Option<i64>,
    encoder_motion_start: [i32; 4],
    encoder_motion_moved: [bool; 4],
    encoder_skip_requested: bool,
}

impl PreflightRuntime {
    fn new() -> Self {
        Self {
            check: PreflightCheck::new(),
            flywheel: FlyWheel::new(false, false),
            flywheel_profile: None,
            loader_home_attempted: false,
            imu_reset_requested: false,
            encoder_motion_started_nanos: None,
            encoder_motion_start: [0; 4],
            encoder_motion_moved: [false; 4],
            encoder_skip_requested: false,
        }
    }

    fn run(&mut self, tick: &Tick<'_>) -> Result<Commands, String> {
        let profile = (tick.hardware.flywheel_left, tick.hardware.flywheel_right);
        if self.flywheel_profile != Some(profile) {
            self.flywheel_profile = Some(profile);
            self.flywheel = FlyWheel::new(profile.0, profile.1);
        }
        ingest_flywheel(&mut self.flywheel, tick.batch, tick.now_nanos)?;
        let encoders = preflight_encoders(tick.batch)?;
        let mut commands = Commands::default();
        let float_drive = matches!(
            self.check.phase(),
            PreflightPhase::CheckingDriveMotors | PreflightPhase::CheckingDriveEncoders
        );
        commands.drive_zero_power = Some(if float_drive { "FLOAT" } else { "BRAKE" });
        if self.check.phase() == PreflightPhase::WaitingForUser {
            self.encoder_motion_start = encoders.map(|value| value.unwrap_or(0));
            if !tick.started {
                commands.line("PRE-FLIGHT CHECK — hold START to begin");
                return Ok(commands);
            }
        }

        if self.check.phase() == PreflightPhase::CheckingDriveEncoders {
            let started = *self
                .encoder_motion_started_nanos
                .get_or_insert(tick.now_nanos);
            for index in 0..4 {
                self.encoder_motion_moved[index] |= encoders[index].is_some_and(|after| {
                    pre_flight_check::encoder_moved(
                        self.encoder_motion_start[index],
                        after,
                        pre_flight_check::ENCODER_MOTION_MIN_TICKS as i32,
                    )
                });
            }
            self.encoder_skip_requested |= tick.buttons.a;
            // The ported pure state machine currently has no expired-deadline
            // exit. Fail closed instead of spinning forever when no wheel moves.
            if tick.now_nanos.wrapping_sub(started)
                >= pre_flight_check::ENCODER_MOTION_TIMEOUT_MS * 1_000_000
            {
                commands.line("===== PRE-FLIGHT ENCODER FAILURE =====");
                for (index, name) in ["frontleft", "frontright", "backleft", "backright"]
                    .iter()
                    .enumerate()
                {
                    let moved = self.encoder_motion_moved[index];
                    commands.line(if moved {
                        format!("PASS Encoder: {name} manual movement detected")
                    } else {
                        format!(
                            "FAIL Encoder: {name} no movement in {}s — check encoder/wiring",
                            pre_flight_check::ENCODER_MOTION_TIMEOUT_MS / 1000
                        )
                    });
                }
                commands.line("*** NOT READY — encoder motion check timed out ***");
                commands.done = true;
                return Ok(commands);
            }
        } else {
            self.encoder_motion_started_nanos = None;
        }

        if self.check.phase() == PreflightPhase::CheckingImu
            && tick.hardware.imu
            && !self.imu_reset_requested
        {
            // Do not claim a post-reset measurement from the pre-reset batch.
            self.imu_reset_requested = true;
            commands.reset_imu_yaw = true;
            commands.line("IMU yaw reset requested; sampling next tick.");
            commands.sleep_ms = 5;
            commands.set_flywheel(&self.flywheel);
            return Ok(commands);
        }

        let hardware_devices = per_device_presence(tick.batch, &tick.hardware)?;
        let adapter_errors = tick.batch.get_all("adapterError");
        let flywheel_error = adapter_errors.iter().find_map(|error| {
            (error.starts_with("fly.left") || error.starts_with("fly.right"))
                .then_some((*error).to_owned())
        });
        let loader_error = adapter_errors
            .iter()
            .find(|error| error.starts_with("loader.position:"))
            .map(|error| (*error).to_owned());
        let imu = preflight_imu(tick.batch, &tick.hardware, &adapter_errors)?;
        let mut input = PreflightInput {
            opmode_id: 1,
            now_nanos: tick.now_nanos,
            started: tick.started,
            stop_requested: false,
            gamepad_a: tick.buttons.a,
            battery_volts: number(tick.batch, "battery.volts", 0.0)?,
            hardware: tick.hardware.clone(),
            hardware_devices,
            flywheel: PreflightFlywheelReading {
                left_rpm: self.flywheel.measured_left_rpm(),
                right_rpm: self.flywheel.measured_right_rpm(),
                stalled: self.flywheel.stalled(),
                stall_side: self.flywheel.stall_side().to_owned(),
                error: flywheel_error,
            },
            imu,
            loader: PreflightLoaderReading {
                home_attempted: self.loader_home_attempted,
                error: loader_error,
            },
            drive_encoder_positions: encoders,
            drive_motor_modes: [Some("RUN_WITHOUT_ENCODER"); 4],
            drive_motor_powers: [0.0; 4],
            drive_motor_zero_power: [Some(if float_drive { "FLOAT" } else { "BRAKE" }); 4],
        };
        let mut output = self.check.update(&mut input);
        self.correct_skipped_encoder_results(&mut output);
        commands.event_count = output.events.len();
        for event in &output.events {
            let fields = event
                .fields
                .iter()
                .map(|(key, value)| {
                    let value = match value {
                        pre_flight_check::PreflightValue::Bool(value) => JsonValue::Bool(*value),
                        pre_flight_check::PreflightValue::Int(value) => JsonValue::I64(*value),
                        pre_flight_check::PreflightValue::Float(value) => JsonValue::F64(*value),
                        pre_flight_check::PreflightValue::Text(value) => {
                            JsonValue::String(value.clone())
                        }
                    };
                    (*key, value)
                })
                .collect::<Vec<_>>();
            crate::blackbox::global().event(&event.name, &fields);
        }
        commands.telemetry = output.telemetry.into_iter().map(Telemetry::line).collect();
        commands.done = output.done;
        commands.sleep_ms = output.sleep_ms;
        match output.flywheel_command {
            Some(PreflightFlywheelCommand::SpinToRpmAndUpdate { rpm }) => {
                self.flywheel.spin_to_rpm(rpm);
                self.flywheel.update_at(tick.now_nanos);
            }
            Some(PreflightFlywheelCommand::PollAndUpdate) => {
                self.flywheel.update_at(tick.now_nanos);
            }
            Some(PreflightFlywheelCommand::StopAndPoll { break_motor }) => {
                self.flywheel.stop(break_motor);
                self.flywheel.update_at(tick.now_nanos);
            }
            None => {}
        }
        if let Some(PreflightLoaderCommand::Home { position }) = output.loader_command {
            commands.loader_position = Some(position);
            self.loader_home_attempted = true;
        }
        commands.set_flywheel(&self.flywheel);
        Ok(commands)
    }

    fn correct_skipped_encoder_results(&self, output: &mut pre_flight_check::PreflightOutput) {
        if !output.done || !self.encoder_skip_requested {
            return;
        }
        let skipped = [
            ("frontleft", !self.encoder_motion_moved[0]),
            ("frontright", !self.encoder_motion_moved[1]),
            ("backleft", !self.encoder_motion_moved[2]),
            ("backright", !self.encoder_motion_moved[3]),
        ];
        let skipped_count = skipped.iter().filter(|(_, skipped)| *skipped).count();
        if skipped_count == 0 {
            return;
        }
        output.warn_count += skipped_count;
        for line in &mut output.telemetry {
            for (name, was_skipped) in skipped {
                if was_skipped && line == &format!("PASS Encoder: {name} manual movement detected")
                {
                    *line = format!("WARN Encoder: {name} motion check skipped — unverified");
                }
            }
            if line.starts_with("FAIL=") {
                *line = format!("FAIL={}  WARN={}", output.fail_count, output.warn_count);
            }
        }
        for event in &mut output.events {
            if event.name == "preflight_report" {
                for (key, value) in &mut event.fields {
                    if *key == "warns" {
                        *value = pre_flight_check::PreflightValue::Int(output.warn_count as i64);
                    }
                }
                continue;
            }
            let is_encoder = event.fields.iter().any(|(key, value)| {
                *key == "name"
                    && matches!(
                        value,
                        pre_flight_check::PreflightValue::Text(text) if text == "Encoder"
                    )
            });
            if !is_encoder {
                continue;
            }
            for (name, was_skipped) in skipped {
                if !was_skipped {
                    continue;
                }
                let old_detail = format!("{name} manual movement detected");
                let matches_skip = event.fields.iter().any(|(key, value)| {
                    *key == "detail"
                        && matches!(
                            value,
                            pre_flight_check::PreflightValue::Text(text) if *text == old_detail
                        )
                });
                if matches_skip {
                    for (key, value) in &mut event.fields {
                        match *key {
                            "status" => {
                                *value = pre_flight_check::PreflightValue::Text("WARN".to_owned());
                            }
                            "detail" => {
                                *value = pre_flight_check::PreflightValue::Text(format!(
                                    "{name} motion check skipped — unverified"
                                ));
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
    }
}

fn preflight_imu(
    batch: &Batch,
    hardware: &HardwareProbeReport,
    adapter_errors: &[&str],
) -> Result<PreflightImuReading, String> {
    if !hardware.imu {
        return Ok(PreflightImuReading::NotAttempted);
    }
    if let Some(error) = adapter_errors
        .iter()
        .find(|error| error.starts_with("imu orientation:") || error.starts_with("imu.resetYaw:"))
    {
        return Ok(PreflightImuReading::OrientationUnavailable(
            (*error).to_owned(),
        ));
    }
    Ok(match optional_number(batch, "imu.yaw")? {
        Some(yaw) => PreflightImuReading::Initialized {
            yaw_degrees: yaw.to_degrees(),
        },
        None => PreflightImuReading::OrientationUnavailable(
            "native adapter did not provide imu.yaw".to_owned(),
        ),
    })
}

fn preflight_encoders(batch: &Batch) -> Result<[Option<i32>; 4], String> {
    // Preflight's documented order is FL, FR, BL, BR.
    Ok([
        optional_i32(batch, "enc.fl")?,
        optional_i32(batch, "enc.fr")?,
        optional_i32(batch, "enc.bl")?,
        optional_i32(batch, "enc.br")?,
    ])
}

fn per_device_presence(
    batch: &Batch,
    hardware: &HardwareProbeReport,
) -> Result<PerDeviceProbeReport, String> {
    let drive_keys = ["hw.drive.fl", "hw.drive.fr", "hw.drive.bl", "hw.drive.br"];
    let encoder_keys = ["enc.fl", "enc.fr", "enc.bl", "enc.br"];
    let mut drive_motors = [false; 4];
    for index in 0..4 {
        drive_motors[index] = match batch.get_bool(drive_keys[index])? {
            Some(present) => present,
            None if hardware.drive_motors => true,
            // The current Java adapter exposes aggregate presence plus one
            // encoder record per discovered motor. Optional explicit hw keys
            // above remove this fallback's read-error ambiguity for adapters
            // that can provide per-device presence.
            None => batch.get(encoder_keys[index]).is_some(),
        };
    }
    let dead_keys = [
        "hw.deadWheel.par0",
        "hw.deadWheel.par1",
        "hw.deadWheel.perp",
    ];
    let dead_encoder_keys = ["dw.par0", "dw.par1", "dw.perp"];
    let all_dead = boolean(batch, "hw.deadWheels", false)?;
    let mut dead_wheels = [false; 3];
    for index in 0..3 {
        dead_wheels[index] = match batch.get_bool(dead_keys[index])? {
            Some(present) => present,
            None if all_dead => true,
            None => batch.get(dead_encoder_keys[index]).is_some(),
        };
    }
    Ok(PerDeviceProbeReport {
        drive_motors,
        dead_wheels,
    })
}

fn localizer_input(
    batch: &Batch,
    hardware: &HardwareProbeReport,
    now_nanos: i64,
) -> Result<Option<LocalizerInput>, String> {
    let imu = if hardware.imu {
        match (
            optional_number(batch, "imu.yaw")?,
            optional_number(batch, "imu.pitch")?,
            optional_number(batch, "imu.roll")?,
        ) {
            (Some(yaw), Some(pitch), Some(roll)) => Some(ImuSample::new(yaw, pitch, roll)),
            _ => None,
        }
    } else {
        None
    };
    let timestamp_seconds = now_nanos as f64 / 1e9;
    if boolean(batch, "hw.deadWheels", false)? {
        let positions = [
            optional_i32(batch, "dw.par0")?,
            optional_i32(batch, "dw.par1")?,
            optional_i32(batch, "dw.perp")?,
        ];
        if positions.iter().any(Option::is_none) {
            return Ok(None);
        }
        Ok(Some(LocalizerInput::DeadWheel(DeadWheelLocalizerSample {
            timestamp_seconds,
            timestamp_nanos: now_nanos,
            encoders: [
                RawEncoderSample::new(positions[0].unwrap(), optional_i32(batch, "dwv.par0")?),
                RawEncoderSample::new(positions[1].unwrap(), optional_i32(batch, "dwv.par1")?),
                RawEncoderSample::new(positions[2].unwrap(), optional_i32(batch, "dwv.perp")?),
            ],
            imu,
        })))
    } else {
        let positions = [
            optional_i32(batch, "enc.fl")?,
            optional_i32(batch, "enc.bl")?,
            optional_i32(batch, "enc.br")?,
            optional_i32(batch, "enc.fr")?,
        ];
        if positions.iter().any(Option::is_none) {
            return Ok(None);
        }
        Ok(Some(LocalizerInput::Drive(DriveLocalizerSample {
            timestamp_seconds,
            timestamp_nanos: now_nanos,
            encoders: [
                RawEncoderSample::new(positions[0].unwrap(), optional_i32(batch, "ev.fl")?),
                RawEncoderSample::new(positions[1].unwrap(), optional_i32(batch, "ev.bl")?),
                RawEncoderSample::new(positions[2].unwrap(), optional_i32(batch, "ev.br")?),
                RawEncoderSample::new(positions[3].unwrap(), optional_i32(batch, "ev.fr")?),
            ],
            imu,
        })))
    }
}

fn hardware(batch: &Batch) -> Result<HardwareProbeReport, String> {
    Ok(HardwareProbeReport {
        drive_motors: boolean(batch, "hw.drive", false)?,
        up_camera: boolean(batch, "hw.upCamera", false)?,
        front_camera: boolean(batch, "hw.frontCamera", false)?,
        imu: boolean(batch, "hw.imu", false)?,
        flywheel_left: boolean(batch, "hw.flyLeft", false)?,
        flywheel_right: boolean(batch, "hw.flyRight", false)?,
        intake_motor: boolean(batch, "hw.intake", false)?,
        loader_servo: boolean(batch, "hw.loader", false)?,
    })
}

fn boolean(batch: &Batch, key: &str, default: bool) -> Result<bool, String> {
    Ok(batch.get_bool(key)?.unwrap_or(default))
}

fn integer(batch: &Batch, key: &str, default: i64) -> Result<i64, String> {
    Ok(batch.get_i64(key)?.unwrap_or(default))
}

fn optional_i32(batch: &Batch, key: &str) -> Result<Option<i32>, String> {
    batch
        .get_i64(key)?
        .map(|value| {
            i32::try_from(value)
                .map_err(|_| format!("value for key {key:?} is outside the i32 range"))
        })
        .transpose()
}

fn number(batch: &Batch, key: &str, default: f64) -> Result<f64, String> {
    Ok(batch.get_f64(key)?.unwrap_or(default))
}

fn optional_number(batch: &Batch, key: &str) -> Result<Option<f64>, String> {
    batch.get_f64(key)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;

    fn new_engine(name: &str) -> Box<dyn Engine> {
        try_create_diagnostic_op_mode(name)
            .unwrap_or_else(|| panic!("factory does not own {name}"))
            .unwrap_or_else(|error| panic!("could not create {name}: {error}"))
    }

    fn input(now_nanos: i64, started: bool, active: bool) -> BatchBuilder {
        let mut input = BatchBuilder::new();
        input.add_i64("now", now_nanos);
        input.add_bool("started", started);
        input.add_bool("active", active);
        input
    }

    fn exchange(engine: &mut dyn Engine, input: BatchBuilder) -> Batch {
        let bytes = engine.update(&input.finish()).expect("native update");
        Batch::parse(&bytes).expect("valid output batch")
    }

    fn value(batch: &Batch, key: &str) -> f64 {
        batch
            .get_f64(key)
            .unwrap()
            .unwrap_or_else(|| panic!("missing {key}"))
    }

    fn flag(batch: &Batch, key: &str) -> bool {
        batch
            .get_bool(key)
            .unwrap()
            .unwrap_or_else(|| panic!("missing {key}"))
    }

    fn telemetry(batch: &Batch) -> Vec<String> {
        batch
            .get_all("telemetry")
            .into_iter()
            .map(|record| {
                let (caption, text) = record
                    .split_once('\u{1f}')
                    .expect("telemetry caption separator");
                if caption.is_empty() {
                    text.to_owned()
                } else {
                    format!("{caption}: {text}")
                }
            })
            .collect()
    }

    fn assert_safe(batch: &Batch, done: bool) {
        for key in ["drive.fl", "drive.bl", "drive.br", "drive.fr"] {
            assert_eq!(value(batch, key), 0.0, "{key}");
        }
        assert_eq!(value(batch, "fly.leftRpm"), 0.0);
        assert_eq!(value(batch, "fly.rightRpm"), 0.0);
        if done {
            assert!(flag(batch, "fly.leftBrake"), "{batch:?}");
            assert!(flag(batch, "fly.rightBrake"), "{batch:?}");
        }
        assert_eq!(value(batch, "intake.power"), 0.0);
        assert_eq!(value(batch, "loader.position"), 0.0);
        assert_eq!(flag(batch, "done"), done);
        assert!(batch.get_i64("sleepMs").unwrap().is_some());
        assert!(batch.get_i64("eventCount").unwrap().is_some());
    }

    fn add_drive_encoders(input: &mut BatchBuilder, positions: [i64; 4]) {
        for (key, position) in ["enc.fl", "enc.fr", "enc.bl", "enc.br"]
            .into_iter()
            .zip(positions)
        {
            input.add_i64(key, position);
        }
    }

    fn add_flywheel_readings(input: &mut BatchBuilder, left: f64, right: f64) {
        input.add_f64("fly.leftRpm", left).unwrap();
        input.add_f64("fly.rightRpm", right).unwrap();
        input.add_f64("fly.leftCurrent", 2.0).unwrap();
        input.add_f64("fly.rightCurrent", 2.5).unwrap();
    }

    fn full_preflight_input(now_nanos: i64, started: bool) -> BatchBuilder {
        full_preflight_input_with_encoders(now_nanos, started, [0; 4])
    }

    fn full_preflight_input_with_encoders(
        now_nanos: i64,
        started: bool,
        encoders: [i64; 4],
    ) -> BatchBuilder {
        let mut input = input(now_nanos, started, true);
        for key in [
            "hw.drive",
            "hw.upCamera",
            "hw.frontCamera",
            "hw.imu",
            "hw.flyLeft",
            "hw.flyRight",
            "hw.intake",
            "hw.loader",
            "hw.deadWheels",
        ] {
            input.add_bool(key, true);
        }
        add_drive_encoders(&mut input, encoders);
        for key in ["dw.par0", "dw.par1", "dw.perp"] {
            input.add_i64(key, 0);
        }
        for key in ["imu.yaw", "imu.pitch", "imu.roll"] {
            input.add_f64(key, 0.0).unwrap();
        }
        input.add_f64("battery.volts", 13.0).unwrap();
        add_flywheel_readings(&mut input, 600.0, 600.0);
        input
    }

    #[test]
    fn factory_owns_hardware_modes_and_rejects_unavailable_vision() {
        for name in [
            REENTRY_NAME,
            WHEEL_DIRECTION_NAME,
            FLYWHEEL_DIRECTION_NAME,
            DRIVE_DIRECTION_NAME,
            FLYWHEEL_CALIBRATION_NAME,
            PREFLIGHT_METADATA.name,
        ] {
            assert!(
                try_create_diagnostic_op_mode(name).expect("owned").is_ok(),
                "{name}"
            );
        }
        for name in [
            VISUAL_LOCALIZATION_NAME,
            CAMERA_CALIBRATION_NAME,
            NEURAL_NET_NAME,
        ] {
            let error = match try_create_diagnostic_op_mode(name).expect("owned unsupported mode") {
                Ok(_) => panic!("vision mode must not run without measurements"),
                Err(error) => error,
            };
            assert!(error.contains("unsupported Rust OpMode"), "{error}");
            assert!(error.contains("not transported"), "{error}");
        }
        for name in [
            "BioBuzz TeleOp",
            "BioBuzz SelfPlay TeleOp",
            "BioBuzz Autonomous",
            "not an OpMode",
        ] {
            assert!(try_create_diagnostic_op_mode(name).is_none(), "{name}");
        }
    }

    #[test]
    fn wheel_direction_maps_roadrunner_wire_order_and_stops() {
        let mut engine = new_engine(WHEEL_DIRECTION_NAME);
        let mut init = input(0, false, false);
        init.add_bool("hw.drive", true);
        add_drive_encoders(&mut init, [11, 22, 33, 44]);
        let output = exchange(engine.as_mut(), init);
        assert_safe(&output, false);
        assert!(!flag(&output, "fly.leftBrake") || value(&output, "fly.leftRpm") == 0.0);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line.contains("enc=11"))
        );

        let mut left = input(MS, true, true);
        left.add_bool("hw.drive", true);
        left.add_bool("g1.a", true);
        let output = exchange(engine.as_mut(), left);
        assert_eq!(value(&output, "drive.fl"), 0.4);
        assert_eq!(value(&output, "drive.bl"), 0.0);
        assert_eq!(value(&output, "drive.br"), 0.0);
        assert_eq!(value(&output, "drive.fr"), 0.0);

        let mut all = input(2 * MS, true, true);
        all.add_bool("hw.drive", true);
        all.add_bool("g1.a", true);
        all.add_bool("g1.dpadUp", true);
        let output = exchange(engine.as_mut(), all);
        for key in ["drive.fl", "drive.bl", "drive.br", "drive.fr"] {
            assert_eq!(value(&output, key), 0.4, "{key}");
        }

        let stopped = exchange(engine.as_mut(), input(3 * MS, true, false));
        assert_safe(&stopped, true);
        let stopped_again = exchange(engine.as_mut(), input(4 * MS, true, false));
        assert_safe(&stopped_again, true);
    }

    #[test]
    fn missing_wheel_hardware_never_drives() {
        let mut engine = new_engine(WHEEL_DIRECTION_NAME);
        let mut input = input(0, true, true);
        input.add_bool("g1.dpadUp", true);
        let output = exchange(engine.as_mut(), input);
        assert_safe(&output, false);
        assert_eq!(output.get_i64("sleepMs").unwrap(), Some(50));
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line.contains("NOT DETECTED"))
        );
    }

    #[test]
    fn reentry_runs_forward_settle_backward_and_preserves_done_report() {
        let mut engine = new_engine(REENTRY_NAME);
        let mut start = input(0, true, true);
        start.add_bool("hw.drive", true);
        add_drive_encoders(&mut start, [0; 4]);
        let output = exchange(engine.as_mut(), start);
        assert!(!flag(&output, "done"));
        assert!(value(&output, "drive.fl") > 0.0);
        assert_eq!(output.get_i64("sleepMs").unwrap(), Some(20));

        let mut settling = input(3_000 * MS, true, true);
        settling.add_bool("hw.drive", true);
        add_drive_encoders(&mut settling, [100; 4]);
        let output = exchange(engine.as_mut(), settling);
        assert!(!flag(&output, "done"));
        assert!(value(&output, "drive.fr") > 0.0);

        let mut backward = input(3_400 * MS, true, true);
        backward.add_bool("hw.drive", true);
        add_drive_encoders(&mut backward, [100; 4]);
        let output = exchange(engine.as_mut(), backward);
        assert!(value(&output, "drive.fl") < 0.0);
        assert!(value(&output, "drive.fr") < 0.0);

        let mut complete = input(6_400 * MS, true, true);
        complete.add_bool("hw.drive", true);
        add_drive_encoders(&mut complete, [100; 4]);
        let output = exchange(engine.as_mut(), complete);
        assert_safe(&output, true);
        assert!(telemetry(&output).iter().any(|line| line.contains("Done")));

        let final_stop = exchange(engine.as_mut(), input(6_401 * MS, true, false));
        assert_safe(&final_stop, true);
        assert!(
            telemetry(&final_stop)
                .iter()
                .any(|line| line.contains("Done"))
        );
    }

    #[test]
    fn reentry_missing_hardware_or_encoders_never_moves() {
        let mut missing = new_engine(REENTRY_NAME);
        let output = exchange(missing.as_mut(), input(0, true, true));
        assert_safe(&output, false);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line.contains("MOTORS"))
        );

        let mut no_encoders = new_engine(REENTRY_NAME);
        let mut input = input(0, true, true);
        input.add_bool("hw.drive", true);
        let output = exchange(no_encoders.as_mut(), input);
        assert_safe(&output, false);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line.contains("ENCODERS"))
        );
    }

    #[test]
    fn drive_direction_queues_simultaneous_commands_and_flushes() {
        let mut engine = new_engine(DRIVE_DIRECTION_NAME);
        let mut start = input(0, true, true);
        start.add_bool("hw.drive", true);
        start.add_bool("g1.a", true);
        start.add_bool("g1.b", true);
        add_drive_encoders(&mut start, [0; 4]);
        let output = exchange(engine.as_mut(), start);
        assert!(value(&output, "drive.fl") > 0.0);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line == "Move: forward")
        );

        let mut backward = input(3_000 * MS, true, true);
        backward.add_bool("hw.drive", true);
        add_drive_encoders(&mut backward, [0; 4]);
        let output = exchange(engine.as_mut(), backward);
        assert!(value(&output, "drive.fl") < 0.0);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line == "Move: backward")
        );

        let mut idle = input(6_000 * MS, true, true);
        idle.add_bool("hw.drive", true);
        add_drive_encoders(&mut idle, [0; 4]);
        let output = exchange(engine.as_mut(), idle);
        assert_eq!(value(&output, "drive.fl"), 0.0);
        assert!(telemetry(&output).iter().any(|line| line == "Move: idle"));
    }

    #[test]
    fn drive_direction_localizer_uses_radians_and_resets_imu_once() {
        let mut engine = new_engine(DRIVE_DIRECTION_NAME);
        for tick in 0..2 {
            let mut input = input(tick * 20 * MS, true, true);
            input.add_bool("hw.drive", true);
            input.add_bool("hw.imu", true);
            add_drive_encoders(&mut input, [0; 4]);
            for key in ["ev.fl", "ev.fr", "ev.bl", "ev.br"] {
                input.add_i64(key, 0);
            }
            input.add_f64("imu.yaw", 0.0).unwrap();
            input.add_f64("imu.pitch", 0.0).unwrap();
            input.add_f64("imu.roll", 0.0).unwrap();
            if tick == 1 {
                input.add_bool("g1.x", true);
            }
            let output = exchange(engine.as_mut(), input);
            assert_eq!(flag(&output, "resetImuYaw"), tick == 0);
            if tick == 1 {
                let lines = telemetry(&output);
                assert!(
                    lines.iter().any(|line| line.starts_with("Pose (in):")),
                    "{lines:?}"
                );
                assert!(lines.iter().any(|line| line.contains("drive motors")));
            }
        }
    }

    #[test]
    fn flywheel_direction_selects_mode_rpm_and_safe_stop() {
        let mut engine = new_engine(FLYWHEEL_DIRECTION_NAME);
        let mut init = input(0, false, false);
        init.add_bool("hw.flyLeft", true);
        init.add_bool("hw.flyRight", true);
        add_flywheel_readings(&mut init, 0.0, 0.0);
        assert_safe(&exchange(engine.as_mut(), init), false);

        let mut left = input(MS, true, true);
        left.add_bool("hw.flyLeft", true);
        left.add_bool("hw.flyRight", true);
        left.add_bool("g1.a", true);
        left.add_bool("g1.dpadDown", true);
        add_flywheel_readings(&mut left, 0.0, 0.0);
        let output = exchange(engine.as_mut(), left);
        assert_eq!(value(&output, "fly.leftRpm"), 2000.0);
        assert_eq!(value(&output, "fly.rightRpm"), 0.0);

        let mut both = input(2 * MS, true, true);
        both.add_bool("hw.flyLeft", true);
        both.add_bool("hw.flyRight", true);
        both.add_bool("g1.x", true);
        both.add_bool("g1.dpadUp", true);
        add_flywheel_readings(&mut both, 2000.0, 0.0);
        let output = exchange(engine.as_mut(), both);
        assert_eq!(value(&output, "fly.leftRpm"), 6000.0);
        assert_eq!(value(&output, "fly.rightRpm"), 6000.0);

        let stopped = exchange(engine.as_mut(), input(3 * MS, true, false));
        assert_safe(&stopped, true);
    }

    #[test]
    fn flywheel_calibration_fires_with_real_rpm_dip_and_retracts() {
        let mut engine = new_engine(FLYWHEEL_CALIBRATION_NAME);
        let mut spin = input(0, true, true);
        spin.add_bool("hw.flyLeft", true);
        spin.add_bool("hw.flyRight", true);
        spin.add_bool("hw.loader", true);
        spin.add_bool("g1.a", true);
        add_flywheel_readings(&mut spin, 6000.0, 6000.0);
        let output = exchange(engine.as_mut(), spin);
        assert_eq!(value(&output, "fly.leftRpm"), 6000.0);
        assert_eq!(value(&output, "fly.rightRpm"), 6000.0);

        let mut fire = input(10 * MS, true, true);
        fire.add_bool("hw.flyLeft", true);
        fire.add_bool("hw.flyRight", true);
        fire.add_bool("hw.loader", true);
        fire.add_bool("g1.x", true);
        add_flywheel_readings(&mut fire, 6000.0, 6000.0);
        let output = exchange(engine.as_mut(), fire);
        assert_eq!(value(&output, "loader.position"), 1.0);
        assert_eq!(output.get_i64("eventCount").unwrap(), Some(0));

        let mut arm = input(810 * MS, true, true);
        arm.add_bool("hw.flyLeft", true);
        arm.add_bool("hw.flyRight", true);
        arm.add_bool("hw.loader", true);
        add_flywheel_readings(&mut arm, 6000.0, 6000.0);
        let output = exchange(engine.as_mut(), arm);
        assert!(telemetry(&output).iter().any(|line| line == "Shot: ARMED"));

        let mut dip = input(900 * MS, true, true);
        dip.add_bool("hw.flyLeft", true);
        dip.add_bool("hw.flyRight", true);
        dip.add_bool("hw.loader", true);
        add_flywheel_readings(&mut dip, 5500.0, 5500.0);
        let output = exchange(engine.as_mut(), dip);
        assert_eq!(value(&output, "loader.position"), 0.0);
        assert_eq!(output.get_i64("eventCount").unwrap(), Some(1));
        let lines = telemetry(&output);
        assert!(
            lines.iter().any(|line| line == "Shot: CONFIRMED"),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|line| line.contains("500 RPM")),
            "{lines:?}"
        );

        let stopped = exchange(engine.as_mut(), input(901 * MS, true, false));
        assert_safe(&stopped, true);
    }

    #[test]
    fn flywheel_calibration_missing_hardware_is_honest_and_safe() {
        let mut engine = new_engine(FLYWHEEL_CALIBRATION_NAME);
        let mut input = input(0, true, true);
        input.add_bool("hw.flyLeft", true);
        input.add_bool("g1.a", true);
        input.add_f64("fly.leftRpm", 0.0).unwrap();
        input.add_f64("fly.leftCurrent", 0.0).unwrap();
        let output = exchange(engine.as_mut(), input);
        assert_eq!(value(&output, "fly.leftRpm"), 0.0);
        assert_eq!(value(&output, "loader.position"), 0.0);
        assert!(
            telemetry(&output)
                .iter()
                .any(|line| line.contains("NOT DETECTED"))
        );
    }

    fn run_preflight(skip: bool) -> (Box<dyn Engine>, Batch, bool, bool) {
        let mut engine = new_engine(PREFLIGHT_METADATA.name);
        let mut final_output = None;
        let mut saw_reset = false;
        let mut saw_flywheel = false;
        for tick in 0..30 {
            let now = tick * 50 * MS;
            let encoders = if tick >= 2 && !skip { [100; 4] } else { [0; 4] };
            let mut input = full_preflight_input_with_encoders(now, tick > 0, encoders);
            if tick >= 2 && skip {
                input.add_bool("g1.a", true);
            }
            let output = exchange(engine.as_mut(), input);
            saw_reset |= flag(&output, "resetImuYaw");
            saw_flywheel |= value(&output, "fly.leftRpm") > 0.0;
            let done = flag(&output, "done");
            final_output = Some(output);
            if done {
                break;
            }
        }
        (
            engine,
            final_output.expect("at least one preflight tick"),
            saw_reset,
            saw_flywheel,
        )
    }

    #[test]
    fn preflight_completes_full_staged_report_and_stops_safely() {
        let (mut engine, output, saw_reset, saw_flywheel) = run_preflight(false);
        assert!(saw_reset);
        assert!(saw_flywheel);
        assert_safe(&output, true);
        assert!(output.get_i64("eventCount").unwrap().unwrap() > 0);
        let lines = telemetry(&output);
        assert!(
            lines.iter().any(|line| line.contains("FAIL=0  WARN=0")),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|line| line.contains("*** READY ***")),
            "{lines:?}"
        );

        let repeated = exchange(engine.as_mut(), full_preflight_input(9_999 * MS, true));
        assert_safe(&repeated, true);
        assert!(
            telemetry(&repeated)
                .iter()
                .any(|line| line.contains("PRE-FLIGHT REPORT"))
        );
        let stopped = exchange(engine.as_mut(), input(10_000 * MS, true, false));
        assert_safe(&stopped, true);
        assert!(
            telemetry(&stopped)
                .iter()
                .any(|line| line.contains("PRE-FLIGHT REPORT"))
        );
    }

    #[test]
    fn preflight_skip_is_warn_not_false_pass() {
        let (_engine, output, _, _) = run_preflight(true);
        assert_safe(&output, true);
        let lines = telemetry(&output);
        assert!(
            lines.iter().any(|line| line.contains("FAIL=0  WARN=4")),
            "{lines:?}"
        );
        assert!(
            !lines.iter().any(|line| line.starts_with("PASS Encoder:")),
            "{lines:?}"
        );
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.starts_with("WARN Encoder:") && line.contains("skipped"))
                .count(),
            4,
            "{lines:?}"
        );
    }

    #[test]
    fn preflight_unmoved_encoders_fail_instead_of_waiting_forever() {
        let mut engine = new_engine(PREFLIGHT_METADATA.name);
        exchange(engine.as_mut(), full_preflight_input(0, false));
        exchange(engine.as_mut(), full_preflight_input(50 * MS, true));
        exchange(engine.as_mut(), full_preflight_input(100 * MS, true));
        exchange(engine.as_mut(), full_preflight_input(150 * MS, true));
        let output = exchange(
            engine.as_mut(),
            full_preflight_input(
                150 * MS + pre_flight_check::ENCODER_MOTION_TIMEOUT_MS * MS,
                true,
            ),
        );
        assert_safe(&output, true);
        let lines = telemetry(&output);
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.starts_with("FAIL Encoder:"))
                .count(),
            4,
            "{lines:?}"
        );
        assert!(lines.iter().any(|line| line.contains("NOT READY")));
    }

    #[test]
    fn stop_during_preflight_flywheel_test_is_zero_and_idempotent() {
        let mut engine = new_engine(PREFLIGHT_METADATA.name);
        let mut saw_spin = false;
        for tick in 0..20 {
            let now = tick * 50 * MS;
            let encoders = if tick >= 2 { [100; 4] } else { [0; 4] };
            let frame = full_preflight_input_with_encoders(now, tick > 0, encoders);
            let output = exchange(engine.as_mut(), frame);
            if value(&output, "fly.leftRpm") > 0.0 {
                saw_spin = true;
                let stopped = exchange(engine.as_mut(), input(now + MS, true, false));
                assert_safe(&stopped, true);
                let stopped = exchange(engine.as_mut(), input(now + 2 * MS, true, false));
                assert_safe(&stopped, true);
                break;
            }
        }
        assert!(saw_spin);
    }

    #[test]
    fn malformed_and_out_of_range_inputs_are_rejected() {
        let mut engine = new_engine(WHEEL_DIRECTION_NAME);
        assert!(engine.update(b"not a batch").is_err());
        let mut invalid_bool = input(0, false, false);
        invalid_bool.add("g1.a", "yes");
        let error = engine.update(&invalid_bool.finish()).unwrap_err();
        assert!(error.contains("invalid boolean"), "{error}");

        let mut invalid_integer = BatchBuilder::new();
        invalid_integer.add("now", "1.5");
        invalid_integer.add_bool("started", false);
        invalid_integer.add_bool("active", false);
        assert!(engine.update(&invalid_integer.finish()).is_err());

        let mut engine = new_engine(REENTRY_NAME);
        let mut invalid_encoder = input(0, true, true);
        invalid_encoder.add_bool("hw.drive", true);
        invalid_encoder.add("enc.fl", "2147483648");
        add_drive_encoders(&mut invalid_encoder, [0, 0, 0, 0]);
        // Batch lookup intentionally uses the first repeated key.
        let error = engine.update(&invalid_encoder.finish()).unwrap_err();
        assert!(error.contains("outside the i32 range"), "{error}");

        let mut engine = new_engine(FLYWHEEL_DIRECTION_NAME);
        let mut non_finite = input(0, true, true);
        non_finite.add_bool("hw.flyLeft", true);
        non_finite.add("fly.leftRpm", "NaN");
        let error = engine.update(&non_finite.finish()).unwrap_err();
        assert!(error.contains("finite"), "{error}");
    }
}
