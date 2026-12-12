//! Production batch adapter for the diagnostic OpModes.
//!
//! Camera-calibration/AprilTag/TFLite diagnostics consume only transported
//! measurements. Nothing in this adapter invents vision data. All actuator
//! frames include explicit safe values, including on initialization and stop.

use std::collections::VecDeque;
use std::path::PathBuf;

use crate::batch::{Batch, BatchBuilder};
use crate::blackbox::{FrameGrabProcessor, JpegFrameEncoder, JsonValue};
use crate::cpu_profiler::{ProcfsCpuProfiler, format_cpu_percent};
use crate::driveconfig;
use crate::engine::Engine;
use crate::globals;
use crate::hardware::{HardwareProbeReport, PerDeviceProbeReport};
use crate::hive_scoring::ShooterModel;
use crate::motors::{
    Drivetrain, FlyWheel, Loader, LoaderPhase, MotorCommand, MotorReadError, MotorState,
    ShotDetector, ShotState, ZeroPowerBehavior,
};
use crate::neural::ShotPredictor;
use crate::opmodes::drive_direction_tests::{
    DirectionButtons, DriveDirectionCheck, DriveDirectionCommand,
    FlywheelDirectionTest as FlywheelDirectionState, FlywheelTestMode,
};
use crate::opmodes::reenter_starting_area::{
    OPMODE_NAME as REENTRY_NAME, ReenterStartingAreaAuto, ReentryDriveCommand, ReentryInput,
};
use crate::opmodes::teleop::Telemetry;
use crate::opmodes::test_opmodes::{
    CalibrationButtons, CalibrationPoint, CalibrationTagDetection, CameraCalibrationFrame,
    CameraCalibrationOutput, CameraCalibrationState, FloorTargetObservation, FlywheelCalibration,
    FlywheelCalibrationOutput, FlywheelFirePhase, NnTestOpMode, TagMeasurement,
};
use crate::pre_flight_check::{
    self, OPMODE_METADATA as PREFLIGHT_METADATA, PreflightCheck, PreflightFlywheelCommand,
    PreflightFlywheelReading, PreflightImuReading, PreflightInput, PreflightLoaderCommand,
    PreflightLoaderReading, PreflightPhase,
};
use crate::rate_gate::RateGate;
use crate::roadrunner::mecanum_drive::MecanumDrive;
use crate::roadrunner::{
    DeadWheelLocalizerSample, DriveLocalizerSample, ImuSample, LocalizerInput, Pose2d,
    RawEncoderSample,
};
use crate::vision::april_tags::{
    AprilTagKind, AprilTagMeasurement, capture_is_fresh as april_tag_capture_is_fresh,
};
use crate::vision::config::{CameraId, VisionConfig, VisionState, VisionTuning};
use crate::vision::neural_measurements::{NeuralMeasurementStream, NeuralSnapshot};
use crate::vision::subsystem::VisionSubsystem;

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
/// reject an unknown name). Vision modes remain inert until real measurements
/// arrive and never manufacture detections to fill missing transport.
pub fn try_create_diagnostic_op_mode(name: &str) -> Option<Result<Box<dyn Engine>, String>> {
    let mode = match name {
        REENTRY_NAME => Mode::Reentry(ReentryRuntime::new()),
        WHEEL_DIRECTION_NAME => Mode::WheelDirection,
        FLYWHEEL_DIRECTION_NAME => Mode::FlywheelDirection(FlywheelDirectionRuntime::new()),
        DRIVE_DIRECTION_NAME => Mode::DriveDirection(DriveDirectionRuntime::new()),
        FLYWHEEL_CALIBRATION_NAME => Mode::FlywheelCalibration(FlywheelCalibrationRuntime::new()),
        name if name == PREFLIGHT_METADATA.name => Mode::Preflight(PreflightRuntime::new()),
        VISUAL_LOCALIZATION_NAME => Mode::VisualLocalization(VisualLocalizationRuntime::new()),
        CAMERA_CALIBRATION_NAME => Mode::CameraCalibration(CameraCalibrationRuntime::new()),
        NEURAL_NET_NAME => Mode::NeuralNet(NeuralNetRuntime::new()),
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
    VisualLocalization(VisualLocalizationRuntime),
    CameraCalibration(CameraCalibrationRuntime),
    NeuralNet(NeuralNetRuntime),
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
            let close_vision = self.close_vision();
            self.stop_blackbox();
            let mut stopped = Commands::stopped();
            if close_vision {
                stopped.preview_enabled = Some(false);
                stopped.apriltags_enabled = Some(false);
                stopped.close_vision = true;
            }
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
                Mode::VisualLocalization(_) => Some("vision_test"),
                Mode::NeuralNet(_) => Some("nn_test"),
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
            Mode::VisualLocalization(runtime) => runtime.run(&tick, first),
            Mode::CameraCalibration(runtime) => runtime.run(&tick, first)?,
            Mode::NeuralNet(runtime) => runtime.run(&tick, first)?,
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

    fn close_vision(&mut self) -> bool {
        match &mut self.mode {
            Mode::VisualLocalization(runtime) => {
                runtime.close();
                true
            }
            Mode::CameraCalibration(runtime) => {
                runtime.close();
                true
            }
            Mode::NeuralNet(runtime) => {
                runtime.close();
                true
            }
            _ => false,
        }
    }

    fn stop_blackbox(&mut self) {
        if self.blackbox_started {
            crate::blackbox::global().stop();
            self.blackbox_started = false;
        }
    }
}

impl Drop for DiagnosticRuntime {
    fn drop(&mut self) {
        self.close_vision();
        self.stop_blackbox();
    }
}

impl Engine for DiagnosticRuntime {
    fn update(&mut self, input: &[u8]) -> Result<Vec<u8>, String> {
        self.run(&Batch::parse(input)?)
    }

    fn frame(
        &mut self,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        match &mut self.mode {
            Mode::VisualLocalization(runtime) => {
                runtime.frame(camera, width, height, row_stride, capture_nanos, rgba)
            }
            Mode::CameraCalibration(runtime) => {
                runtime.frame(camera, width, height, row_stride, capture_nanos, rgba)
            }
            Mode::NeuralNet(runtime) => {
                runtime.frame(camera, width, height, row_stride, capture_nanos, rgba)
            }
            _ => Err("camera frames unsupported".to_owned()),
        }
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
    loader_power: Option<f64>,
    reset_imu_yaw: bool,
    preview_enabled: Option<bool>,
    apriltags_enabled: Option<bool>,
    overlay: Option<String>,
    close_vision: bool,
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
            loader_power: Some(globals::LOADER_STOP_POWER),
            reset_imu_yaw: false,
            preview_enabled: None,
            apriltags_enabled: None,
            overlay: None,
            close_vision: false,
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
        self.loader_power = Some(globals::LOADER_STOP_POWER);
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
        if let Some(power) = self.loader_power {
            output.add_f64("loader.power", power)?;
        }
        output.add_bool("resetImuYaw", self.reset_imu_yaw);
        if let Some(enabled) = self.preview_enabled {
            output.add_bool("preview.enabled", enabled);
        }
        if let Some(enabled) = self.apriltags_enabled {
            output.add_bool("apriltags.enabled", enabled);
        }
        if let Some(overlay) = self.overlay {
            output.add("overlay", &overlay);
        }
        output.add_bool("closeVision", self.close_vision);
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

struct VisualLocalizationRuntime {
    vision: VisionSubsystem,
    front_frame_grabber: FrameGrabProcessor,
    up_frame_grabber: FrameGrabProcessor,
    closed: bool,
}

impl VisualLocalizationRuntime {
    fn new() -> Self {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        Self {
            vision,
            front_frame_grabber: FrameGrabProcessor::new(
                "FRONT",
                Box::new(JpegFrameEncoder::new()),
            ),
            up_frame_grabber: FrameGrabProcessor::new("UP", Box::new(JpegFrameEncoder::new())),
            closed: false,
        }
    }

    fn run(&self, tick: &Tick<'_>, first: bool) -> Commands {
        let mut commands = Commands::default();
        commands.preview_enabled = Some(true);
        commands.sleep_ms = 50;
        if first {
            commands.line("Vision test initialized. Watch the camera previews:");
            commands.line("GREEN = static inlier, RED = outlier/moving,");
            commands.line("BLUE = new feature, YELLOW = persistent landmark.");
        }
        commands.data("VISION preview", "ON");
        commands.data("VISION localization", "ON");
        commands.data("VISION state", vision_state_name(self.vision.state()));
        commands.data(
            "VISION confidence",
            format!("{:.2}", self.vision.confidence()),
        );
        commands.data(
            "VISION",
            if self.vision.up_capture_timestamp() > 0 {
                self.vision.telemetry_line()
            } else {
                "no snapshot yet".to_owned()
            },
        );
        commands.data(
            "Snapshot age ms",
            snapshot_age_ms(self.vision.up_capture_timestamp(), tick.now_nanos),
        );
        commands.data(
            "UP CAM age ms",
            camera_age_ms(self.vision.up_capture_timestamp(), tick.now_nanos),
        );
        commands.data(
            "FRONT CAM age ms",
            camera_age_ms(self.vision.front_capture_timestamp(), tick.now_nanos),
        );
        commands.data(
            "UP CAM landmarks",
            self.vision.landmarks().len().to_string(),
        );
        if let Some(motion) = self
            .vision
            .fused_motion()
            .filter(|motion| motion.valid && camera_fresh(motion.timestamp_nanos, tick.now_nanos))
        {
            commands.data("VISUAL dx", format!("{:.2}", motion.dx_in));
            commands.data("VISUAL dy", format!("{:.2}", motion.dy_in));
            commands.data(
                "VISUAL dHeading",
                format!("{:.1} deg", motion.d_heading_rad.to_degrees()),
            );
        }
        commands
    }

    fn frame(
        &mut self,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        let width = usize::try_from(width).map_err(|_| "negative frame width".to_owned())?;
        let height = usize::try_from(height).map_err(|_| "negative frame height".to_owned())?;
        let row_stride =
            usize::try_from(row_stride).map_err(|_| "negative frame stride".to_owned())?;
        self.vision
            .process_rgba(camera, width, height, row_stride, capture_nanos, rgba)
            .map_err(|error| error.to_string())?;
        self.record_blackbox_frame(camera, width, height, row_stride, capture_nanos, rgba)
    }

    fn record_blackbox_frame(
        &mut self,
        camera: &str,
        width: usize,
        height: usize,
        row_stride: usize,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        if !crate::blackbox::global().active() {
            return Ok(());
        }
        let processor =
            if camera.eq_ignore_ascii_case("front") || camera.eq_ignore_ascii_case("ground") {
                &mut self.front_frame_grabber
            } else if camera.eq_ignore_ascii_case("up") || camera.eq_ignore_ascii_case("high") {
                &mut self.up_frame_grabber
            } else {
                return Ok(());
            };
        processor
            .init()
            .map_err(|error| format!("failed to start {camera} BlackBox worker: {error}"))?;
        processor
            .process_rgba(width, height, row_stride, capture_nanos, rgba)
            .map(|_| ())
    }

    fn close(&mut self) {
        if self.closed {
            return;
        }
        self.closed = true;
        self.front_frame_grabber.close();
        self.up_frame_grabber.close();
        self.vision.close();
    }
}

fn vision_state_name(state: VisionState) -> &'static str {
    match state {
        VisionState::Searching => "SEARCHING",
        VisionState::Acquiring => "ACQUIRING",
        VisionState::Tracking => "TRACKING",
        VisionState::HighConfidence => "HIGH_CONFIDENCE",
        VisionState::Lost => "LOST",
        VisionState::Recovering => "RECOVERING",
    }
}

fn camera_fresh(capture_nanos: i64, now_nanos: i64) -> bool {
    capture_nanos > 0 && now_nanos >= capture_nanos && now_nanos - capture_nanos <= 500_000_000
}

fn snapshot_age_ms(capture_nanos: i64, now_nanos: i64) -> String {
    if capture_nanos <= 0 {
        return "0.0".to_owned();
    }
    let age_ms = now_nanos.saturating_sub(capture_nanos).max(0) as f64 / 1e6;
    format!("{age_ms:.1}")
}

fn camera_age_ms(capture_nanos: i64, now_nanos: i64) -> String {
    if capture_nanos <= 0 {
        return "no frame".to_owned();
    }
    let age_ms = now_nanos.saturating_sub(capture_nanos).max(0) as f64 / 1e6;
    if camera_fresh(capture_nanos, now_nanos) {
        format!("{age_ms:.1} (fresh)")
    } else {
        format!("{age_ms:.1} (stale)")
    }
}

#[derive(Default)]
struct CameraTagBuffer {
    capture_time_nanos: i64,
    measurements: Vec<AprilTagMeasurement>,
}

impl CameraTagBuffer {
    fn observe_frame(&mut self, capture_time_nanos: i64) -> Result<(), String> {
        if capture_time_nanos <= 0 {
            return Err("camera capture timestamp must be positive".to_owned());
        }
        if capture_time_nanos < self.capture_time_nanos {
            return Err("camera capture timestamp moved backward".to_owned());
        }
        if capture_time_nanos == self.capture_time_nanos {
            return Ok(());
        }
        self.capture_time_nanos = capture_time_nanos;
        // NativeAprilTags emits no record for a real empty detection list. The
        // frame callback is therefore the only way to invalidate the prior list.
        self.measurements.clear();
        Ok(())
    }

    fn absorb(&mut self, measurements: &[AprilTagMeasurement], camera: CameraId) {
        let Some(newest_capture) = measurements
            .iter()
            .filter(|measurement| measurement.camera == camera)
            .map(|measurement| measurement.capture_time_nanos)
            .max()
        else {
            return;
        };
        if newest_capture < self.capture_time_nanos {
            return;
        }
        self.capture_time_nanos = newest_capture;
        self.measurements = measurements
            .iter()
            .filter(|measurement| {
                measurement.camera == camera && measurement.capture_time_nanos == newest_capture
            })
            .cloned()
            .collect();
    }

    fn fresh_detections(&self, now_nanos: i64) -> Vec<CalibrationTagDetection> {
        if !april_tag_capture_is_fresh(self.capture_time_nanos, now_nanos) {
            return Vec::new();
        }
        self.measurements
            .iter()
            .filter_map(calibration_detection)
            .collect()
    }

    fn selected_measurement(
        &self,
        selected: Option<TagMeasurement>,
        now_nanos: i64,
    ) -> Option<&AprilTagMeasurement> {
        let selected = selected?;
        if !april_tag_capture_is_fresh(self.capture_time_nanos, now_nanos) {
            return None;
        }
        self.measurements
            .iter()
            .filter(|measurement| {
                measurement.kind == AprilTagKind::Single && measurement.id == selected.id
            })
            .filter(|measurement| {
                quad_dimensions(&measurement.corners).is_some_and(|(width, height)| {
                    width == selected.width_px && height == selected.height_px
                })
            })
            .max_by(|left, right| {
                let left_area =
                    quad_dimensions(&left.corners).map_or(0.0, |(width, height)| width * height);
                let right_area =
                    quad_dimensions(&right.corners).map_or(0.0, |(width, height)| width * height);
                left_area.total_cmp(&right_area)
            })
    }
}

fn calibration_detection(measurement: &AprilTagMeasurement) -> Option<CalibrationTagDetection> {
    (measurement.kind == AprilTagKind::Single).then(|| CalibrationTagDetection {
        id: measurement.id,
        single: true,
        corners: measurement
            .corners
            .iter()
            .map(|point| CalibrationPoint {
                x: point.x,
                y: point.y,
            })
            .collect(),
        center: measurement.center.map(|point| CalibrationPoint {
            x: point.x,
            y: point.y,
        }),
    })
}

fn quad_dimensions(corners: &[crate::vision::config::PixelPoint]) -> Option<(f64, f64)> {
    if corners.len() < 4 {
        return None;
    }
    let min_x = corners
        .iter()
        .map(|point| point.x)
        .fold(f64::INFINITY, f64::min);
    let max_x = corners
        .iter()
        .map(|point| point.x)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_y = corners
        .iter()
        .map(|point| point.y)
        .fold(f64::INFINITY, f64::min);
    let max_y = corners
        .iter()
        .map(|point| point.y)
        .fold(f64::NEG_INFINITY, f64::max);
    let width = max_x - min_x;
    let height = max_y - min_y;
    (width > 1.0 && height > 1.0).then_some((width, height))
}

struct CameraCalibrationRuntime {
    state: CameraCalibrationState,
    vision: VisionSubsystem,
    up: CameraTagBuffer,
    front: CameraTagBuffer,
    adapter_errors: Vec<String>,
    front_enabled: bool,
    closed: bool,
}

impl CameraCalibrationRuntime {
    fn new() -> Self {
        Self {
            state: CameraCalibrationState::new(),
            vision: VisionSubsystem::new(),
            up: CameraTagBuffer::default(),
            front: CameraTagBuffer::default(),
            adapter_errors: Vec::new(),
            front_enabled: true,
            closed: false,
        }
    }

    fn run(&mut self, tick: &Tick<'_>, first: bool) -> Result<Commands, String> {
        self.set_front_enabled(tick.started);
        let measurements = tick
            .batch
            .get_all("aprilTag")
            .into_iter()
            .map(AprilTagMeasurement::parse)
            .collect::<Result<Vec<_>, _>>()?;
        self.up.absorb(&measurements, CameraId::Up);
        self.front.absorb(&measurements, CameraId::Front);
        remember_adapter_errors(&mut self.adapter_errors, tick.batch);

        let up_tags = self.up.fresh_detections(tick.now_nanos);
        let front_tags = self.front.fresh_detections(tick.now_nanos);
        let floor_targets = self.fresh_floor_targets(tick.now_nanos);
        let buttons = if tick.started {
            tick.buttons.calibration()
        } else {
            CalibrationButtons::default()
        };
        let output = self.state.update(
            buttons,
            CameraCalibrationFrame {
                up_tags: &up_tags,
                front_tags: &front_tags,
                floor_targets: &floor_targets,
            },
            tick.now_nanos,
        );

        let mut commands = Commands::default();
        commands.preview_enabled = Some(true);
        commands.apriltags_enabled = Some(true);
        commands.sleep_ms = if tick.started
            && (buttons.dpad_up || buttons.dpad_down || buttons.dpad_left || buttons.dpad_right)
        {
            120
        } else {
            50
        };
        if first {
            commands.line("C270 calibration: show ONE printed (non-hive) AprilTag");
            commands.line("squarely at one camera; enter distance & tag size.");
            commands.line("Floor check: use measured tape marks; rolling B=start/stop, Y=clear.");
        }
        if !tick.hardware.up_camera || !tick.hardware.front_camera {
            commands.line("!! CAMERA HARDWARE NOT DETECTED !!");
            commands.line("Camera calibration needs Webcam High and Webcam Ground.");
        }
        commands.line("DPAD UP/DOWN: distance | DPAD L/R: tag width | X: 10x | A: hold");
        commands.data(
            "Known distance",
            format!("{:.0} cm", output.known_distance_cm),
        );
        commands.data(
            "Printed tag width",
            format!("{:.1} mm", output.tag_width_mm),
        );
        commands.line("----------------------------------------");
        add_camera_calibration_telemetry(
            &mut commands,
            "UP / high cam",
            "UP",
            output.up_tag,
            self.up.selected_measurement(output.up_tag, tick.now_nanos),
            self.up.capture_time_nanos,
            VisionTuning::UP_CAM_WIDTH,
            VisionConfig::up_camera().intrinsics.focal_length_px,
            "VisionConfig.kt: UP_CAMERA.focalLengthPx",
            &output,
            tick.now_nanos,
        );
        commands.line("----------------------------------------");
        add_camera_calibration_telemetry(
            &mut commands,
            "FRONT / ground cam",
            "FRONT",
            output.front_tag,
            self.front
                .selected_measurement(output.front_tag, tick.now_nanos),
            self.front.capture_time_nanos,
            VisionTuning::FRONT_CAM_WIDTH,
            VisionConfig::front_camera().intrinsics.focal_length_px,
            "VisionConfig.kt: FRONT_CAMERA.focalLengthPx",
            &output,
            tick.now_nanos,
        );
        commands.line("----------------------------------------");
        commands.data(
            "FLOOR MODEL",
            format!("native HSV | {} fresh target(s)", floor_targets.len()),
        );
        for target in floor_targets.iter().take(3) {
            commands.data(
                format!("FLOOR {}", target.label),
                format!(
                    "{:.1}cm {:+.1}deg | capture {} ns",
                    target.distance_cm, target.bearing_deg, target.capture_time_nanos
                ),
            );
        }
        add_rolling_telemetry(&mut commands, &output);
        add_held_telemetry(&mut commands, &output);
        add_latched_adapter_errors(&mut commands, &self.adapter_errors);
        commands.overlay = Some(format!(
            "{}\n{}",
            calibration_overlay_text(
                "UP (high cam)",
                output.up_tag,
                VisionConfig::up_camera().intrinsics.focal_length_px
            ),
            calibration_overlay_text(
                "FRONT (ground cam)",
                output.front_tag,
                VisionConfig::front_camera().intrinsics.focal_length_px,
            ),
        ));
        Ok(commands)
    }

    fn frame(
        &mut self,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_time_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        if self.closed {
            return Err("camera calibration is closed".to_owned());
        }
        if camera.eq_ignore_ascii_case("up") || camera.eq_ignore_ascii_case("high") {
            return self.up.observe_frame(capture_time_nanos);
        }
        if !camera.eq_ignore_ascii_case("front") && !camera.eq_ignore_ascii_case("ground") {
            return Err(format!("unknown camera {camera:?}"));
        }

        // AprilTag bookkeeping observes every FRONT frame, including an empty
        // detection list. Native HSV processing remains capture-idempotent.
        self.front.observe_frame(capture_time_nanos)?;
        if self.vision.front_capture_timestamp() == capture_time_nanos {
            return Ok(());
        }
        let width = usize::try_from(width).map_err(|_| "negative frame width".to_owned())?;
        let height = usize::try_from(height).map_err(|_| "negative frame height".to_owned())?;
        let row_stride =
            usize::try_from(row_stride).map_err(|_| "negative frame stride".to_owned())?;
        self.vision
            .process_rgba(camera, width, height, row_stride, capture_time_nanos, rgba)
            .map_err(|error| error.to_string())
    }

    fn set_front_enabled(&mut self, enabled: bool) {
        let enabled = enabled && !self.closed;
        if self.front_enabled == enabled {
            return;
        }
        self.front_enabled = enabled;
        self.vision.set_front_enabled(enabled);
        if !enabled {
            // VisionSubsystem deliberately retains its latest snapshot when a
            // camera is disabled. Do not let that snapshot enter calibration.
            self.vision.reset();
        }
    }

    fn fresh_floor_targets(&self, now_nanos: i64) -> Vec<FloorTargetObservation> {
        let capture_time_nanos = self.vision.front_capture_timestamp();
        if self.closed || !self.front_enabled || !camera_fresh(capture_time_nanos, now_nanos) {
            return Vec::new();
        }
        self.vision
            .sightings()
            .iter()
            .filter(|sighting| sighting.capture_time_nanos == capture_time_nanos)
            .map(|sighting| FloorTargetObservation {
                label: sighting.label.clone(),
                distance_cm: sighting.distance_cm,
                bearing_deg: sighting.bearing_deg,
                capture_time_nanos: sighting.capture_time_nanos,
            })
            .collect()
    }

    fn close(&mut self) {
        if self.closed {
            return;
        }
        self.set_front_enabled(false);
        self.closed = true;
        self.vision.close();
        self.up.measurements.clear();
        self.front.measurements.clear();
    }
}

#[allow(clippy::too_many_arguments)]
fn add_camera_calibration_telemetry(
    commands: &mut Commands,
    name: &str,
    short_name: &str,
    measurement: Option<TagMeasurement>,
    original: Option<&AprilTagMeasurement>,
    capture_time_nanos: i64,
    camera_width: i32,
    configured_focal: f64,
    write_target: &str,
    output: &CameraCalibrationOutput,
    now_nanos: i64,
) {
    commands.data(
        format!("{short_name} capture"),
        if capture_time_nanos > 0 {
            format!(
                "{capture_time_nanos} ns | {}",
                camera_age_ms(capture_time_nanos, now_nanos)
            )
        } else {
            "no frame".to_owned()
        },
    );
    let Some(measurement) = measurement else {
        commands.data(name, "no fresh single tag in view");
        return;
    };
    let distance_with_configured =
        configured_focal * output.tag_width_mm / measurement.width_px / 10.0;
    let horizontal_fov = 2.0
        * (camera_width as f64 / 2.0 / measurement.focal_px)
            .atan()
            .to_degrees();
    commands.data(
        format!("{name} tag {}", measurement.id),
        format!(
            "{:.0}x{:.0} px, center ({:.0}, {:.0})",
            measurement.width_px,
            measurement.height_px,
            measurement.center_px.x,
            measurement.center_px.y
        ),
    );
    commands.data(
        format!("{name} LIVE focal"),
        format!(
            "{:.0} px (configured {:.0}, {:+.1}%)",
            measurement.focal_px,
            configured_focal,
            (measurement.focal_px / configured_focal - 1.0) * 100.0
        ),
    );
    commands.data(
        format!("{name} check"),
        format!(
            "dist w/ cfg = {:.0} cm (actual {:.0}), hFOV {:.1} deg",
            distance_with_configured, output.known_distance_cm, horizontal_fov
        ),
    );
    commands.data(format!("{name} write to"), write_target);
    if let Some(original) = original {
        if let Some(pose) = original.ftc_pose.as_ref() {
            commands.data(
                format!("{short_name} FTC pose"),
                format!(
                    "range {:.2}cm bearing {:+.2}deg yaw {:+.2} pitch {:+.2} roll {:+.2} xyz {:.2},{:.2},{:.2}cm",
                    pose.range_cm,
                    pose.bearing_deg,
                    pose.yaw_deg,
                    pose.pitch_deg,
                    pose.roll_deg,
                    pose.x_cm,
                    pose.y_cm,
                    pose.z_cm
                ),
            );
        } else {
            commands.data(format!("{short_name} FTC pose"), "unavailable");
        }
        commands.data(
            format!("{short_name} AprilTag pixels"),
            format!(
                "center ({:.2},{:.2}) corners {}",
                original.center.map_or(0.0, |point| point.x),
                original.center.map_or(0.0, |point| point.y),
                original
                    .corners
                    .iter()
                    .map(|point| format!("({:.2},{:.2})", point.x, point.y))
                    .collect::<Vec<_>>()
                    .join(";")
            ),
        );
    }
}

fn calibration_overlay_text(
    name: &str,
    measurement: Option<TagMeasurement>,
    configured_focal: f64,
) -> String {
    measurement.map_or_else(
        || format!("{name}\nno fresh tag in view"),
        |measurement| {
            format!(
                "{name}\nfocal ~{:.0} px (cfg {:.0})\ntag w={:.0}px",
                measurement.focal_px, configured_focal, measurement.width_px
            )
        },
    )
}

fn add_rolling_telemetry(commands: &mut Commands, output: &CameraCalibrationOutput) {
    let status = if output.rolling.capturing {
        format!(
            "recording {} samples — B to finish",
            output.rolling.sample_count
        )
    } else if let Some(result) = output.rolling.last_result.as_ref() {
        format!(
            "a {:.1} cm/s² | R² {:.3} | {:.0}cm | {} samples",
            result.deceleration_cm_per_sec2, result.fit_r2, result.distance_cm, result.sample_count
        )
    } else {
        output.rolling.status.clone()
    };
    commands.data("ROLLING FIT", status);
    if let Some(median) = output.rolling.median_deceleration {
        commands.data(
            "ROLLING MEDIAN",
            format!(
                "{median:.1} cm/s² across {} runs -> BALL_ROLLING_DECELERATION_CM_PER_SEC2",
                output.rolling.valid_run_count
            ),
        );
    }
}

fn add_held_telemetry(commands: &mut Commands, output: &CameraCalibrationOutput) {
    if output.holding {
        commands.data(
            "HOLD",
            format!("averaging... {} samples", output.held.sample_count),
        );
    } else if let Some(mean) = output.held.mean_px {
        commands.data(
            "HELD AVERAGE",
            format!(
                "{mean:.0} px ({} samples, +/- {:.1})",
                output.held.sample_count,
                output.held.standard_deviation_px.unwrap_or(0.0)
            ),
        );
        commands.line("^^ write this number into VisionConfig.kt");
    } else {
        commands.data("HOLD", "press A to start averaging");
    }
}

struct NeuralNetRuntime {
    state: NnTestOpMode,
    profiler: ProcfsCpuProfiler,
    cpu_log_gate: RateGate,
    measurements: NeuralMeasurementStream,
    vision: VisionSubsystem,
    shooter: ShooterModel,
    shot_predictor: ShotPredictor,
    up_capture_nanos: i64,
    adapter_errors: Vec<String>,
    closed: bool,
}

impl NeuralNetRuntime {
    fn new() -> Self {
        Self {
            state: NnTestOpMode::new(),
            profiler: ProcfsCpuProfiler::host(),
            cpu_log_gate: RateGate::new(1_000_000_000),
            measurements: NeuralMeasurementStream::default(),
            vision: VisionSubsystem::new(),
            shooter: ShooterModel::new(),
            shot_predictor: ShotPredictor::new(),
            up_capture_nanos: 0,
            adapter_errors: Vec::new(),
            closed: false,
        }
    }

    fn run(&mut self, tick: &Tick<'_>, first: bool) -> Result<Commands, String> {
        self.shot_predictor.init_from_batch(tick.batch)?;
        let detections = tick.batch.get_all("nnDetection");
        let timings = tick.batch.get_all("nnTiming");
        let snapshot = NeuralSnapshot::from_records(&detections, &timings)?;
        self.measurements.ingest(snapshot)?;
        self.state.update_cpu(tick.now_nanos, &mut self.profiler);
        if self.cpu_log_gate.try_acquire(tick.now_nanos) {
            if let Some(cpu) = self.state.cpu_snapshot() {
                log_neural_cpu_sample(cpu);
            }
        }
        remember_adapter_errors(&mut self.adapter_errors, tick.batch);

        let mut commands = Commands::default();
        commands.preview_enabled = Some(true);
        commands.apriltags_enabled = Some(false);
        commands.sleep_ms = 50;
        if first {
            commands.line("NEURAL NET TEST — live detector, no robot motion");
            commands.line("Cyan boxes come from the native TFLite worker.");
        }
        if !tick.hardware.up_camera || !tick.hardware.front_camera {
            commands.line("!! AUTONOMOUS HARDWARE NOT DETECTED !!");
            commands.line("Neural Net Test needs both cameras — nothing to test.");
        }
        if let Some(cpu) = self.state.cpu_snapshot() {
            commands.data("CPU process", format_cpu_percent(cpu.process_cpu_percent));
            for thread in cpu.threads.iter().take(3) {
                commands.data(
                    format!("CPU {}", thread.name),
                    format_cpu_percent(thread.cpu_percent),
                );
            }
            // HostCpuRuntime does not measure Android's Java heap, and procfs
            // does not expose a native-heap total. Do not present its zero or
            // missing placeholders as real memory measurements.
            commands.data("Heap MB", "unavailable from native host profiler");
        } else {
            commands.data("CPU process", "procfs sample unavailable");
            commands.data("Heap MB", "unavailable from native host profiler");
        }
        commands.data(
            "NN mode",
            format!("{:?}", globals::NN_DETECTOR_MODE).to_uppercase(),
        );
        commands.data(
            "UP CAM age ms",
            camera_age_ms(self.up_capture_nanos, tick.now_nanos),
        );
        commands.data(
            "FRONT CAM age ms",
            camera_age_ms(self.vision.front_capture_timestamp(), tick.now_nanos),
        );
        if let Some(snapshot) = self.measurements.latest() {
            let timing = snapshot.timing;
            commands.data("NN inference", "last native inference completed");
            commands.data(
                "NN timing",
                format!(
                    "{:.2} ms | input {}x{}",
                    timing.inference_ms, timing.input_width, timing.input_height
                ),
            );
            commands.data(
                "NN capture",
                format!(
                    "{} ns | {}",
                    timing.capture_time_nanos,
                    neural_capture_age_ms(snapshot, tick.now_nanos)
                ),
            );
            commands.data(
                "NN detections",
                format!(
                    "{} ({})",
                    snapshot.detections.len(),
                    if snapshot.is_fresh(tick.now_nanos) {
                        "fresh"
                    } else {
                        "stale"
                    }
                ),
            );
            for detection in &snapshot.detections {
                commands.data(
                    format!("  NN {}", detection.label),
                    format!(
                        "{:.0}% @ ({:.0},{:.0})",
                        detection.confidence * 100.0,
                        detection.center_x_px(),
                        detection.center_y_px()
                    ),
                );
                commands.data(
                    format!("  NN {} box", detection.label),
                    format!(
                        "left {:.1} top {:.1} size {:.1}x{:.1} px",
                        detection.left_px,
                        detection.top_px,
                        detection.width_px,
                        detection.height_px
                    ),
                );
            }
        } else {
            commands.data("NN inference", "no successful inference");
            commands.data("NN timing", "unavailable");
            commands.data("NN detections", "unavailable (no successful inference)");
        }
        self.add_hsv_telemetry(&mut commands, tick.now_nanos);
        self.add_shot_predictor_telemetry(
            &mut commands,
            tick.now_nanos,
            optional_number(tick.batch, "battery.volts")?,
        );
        add_latched_adapter_errors(&mut commands, &self.adapter_errors);
        Ok(commands)
    }

    fn add_hsv_telemetry(&self, commands: &mut Commands, now_nanos: i64) {
        let capture_time_nanos = self.vision.front_capture_timestamp();
        commands.data(
            "HSV capture",
            if capture_time_nanos > 0 {
                format!(
                    "{capture_time_nanos} ns | {}",
                    camera_age_ms(capture_time_nanos, now_nanos)
                )
            } else {
                "no frame".to_owned()
            },
        );
        let Some(sightings) = self.fresh_hsv_sightings(now_nanos) else {
            commands.data("HSV targets", "unavailable (no fresh FRONT frame)");
            return;
        };
        commands.data("HSV targets", format!("{} (fresh)", sightings.len()));
        for sighting in sightings.into_iter().take(4) {
            commands.data(
                format!("  HSV {}", sighting.label),
                format!(
                    "{:.0}cm {:+.1}deg",
                    sighting.distance_cm, sighting.bearing_deg
                ),
            );
        }
    }

    fn fresh_hsv_sightings(&self, now_nanos: i64) -> Option<Vec<&crate::autonomy::Sighting>> {
        let capture_time_nanos = self.fresh_front_capture(now_nanos)?;
        Some(
            self.vision
                .sightings()
                .iter()
                .filter(|sighting| sighting.capture_time_nanos == capture_time_nanos)
                .collect(),
        )
    }

    fn fresh_front_capture(&self, now_nanos: i64) -> Option<i64> {
        let capture_time_nanos = self.vision.front_capture_timestamp();
        (!self.closed && camera_fresh(capture_time_nanos, now_nanos)).then_some(capture_time_nanos)
    }

    fn add_shot_predictor_telemetry(
        &self,
        commands: &mut Commands,
        now_nanos: i64,
        battery_volts: Option<f64>,
    ) {
        commands.data(
            "Shot predictor",
            if self.shot_predictor.is_available() {
                "loaded"
            } else {
                "not loaded"
            },
        );
        if !self.shot_predictor.is_available() {
            commands.data("Shot evaluation", "unavailable (model not loaded)");
            return;
        }
        let Some(capture_time_nanos) = self.fresh_front_capture(now_nanos) else {
            commands.data("Shot evaluation", "unavailable (no fresh FRONT capture)");
            return;
        };
        let Some(battery_volts) = battery_volts.filter(|volts| *volts > 0.0) else {
            commands.data(
                "Shot evaluation",
                "unavailable (battery.volts missing or nonpositive)",
            );
            return;
        };
        let predictions = [90.0, 110.0, 130.0, 150.0]
            .into_iter()
            .map(|distance_cm| {
                let rpm = self.shooter.rpm_for_distance(distance_cm);
                let probability = self
                    .shot_predictor
                    .p_hit(distance_cm, rpm, battery_volts)
                    .filter(|probability| {
                        probability.is_finite() && (0.0..=1.0).contains(probability)
                    });
                Some((distance_cm, rpm, probability?))
            })
            .collect::<Option<Vec<_>>>();
        let Some(predictions) = predictions else {
            commands.data("Shot evaluation", "unavailable (invalid model output)");
            return;
        };
        commands.data("Battery", format!("{battery_volts:.2}V"));
        commands.data(
            "Shot evaluation",
            format!(
                "{} results | FRONT {}",
                predictions.len(),
                camera_age_ms(capture_time_nanos, now_nanos)
            ),
        );
        for (distance_cm, rpm, probability) in predictions {
            commands.data(
                format!("P(hit) {distance_cm:.0}cm"),
                format!("rpm {rpm:.0} -> {:.0}%", probability * 100.0),
            );
        }
    }

    fn frame(
        &mut self,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_time_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        if self.closed {
            return Err("neural net test is closed".to_owned());
        }
        if camera.eq_ignore_ascii_case("up") || camera.eq_ignore_ascii_case("high") {
            return observe_capture(&mut self.up_capture_nanos, capture_time_nanos);
        }
        if !camera.eq_ignore_ascii_case("front") && !camera.eq_ignore_ascii_case("ground") {
            return Err(format!("unknown camera {camera:?}"));
        }
        if capture_time_nanos > 0 && self.vision.front_capture_timestamp() == capture_time_nanos {
            return Ok(());
        }
        let width = usize::try_from(width).map_err(|_| "negative frame width".to_owned())?;
        let height = usize::try_from(height).map_err(|_| "negative frame height".to_owned())?;
        let row_stride =
            usize::try_from(row_stride).map_err(|_| "negative frame stride".to_owned())?;
        self.vision
            .process_rgba(camera, width, height, row_stride, capture_time_nanos, rgba)
            .map_err(|error| error.to_string())
    }

    fn close(&mut self) {
        if self.closed {
            return;
        }
        self.closed = true;
        self.vision.close();
    }
}

fn log_neural_cpu_sample(cpu: &crate::cpu_profiler::CpuSnapshot) {
    let threads = cpu
        .threads
        .iter()
        .take(8)
        .map(|thread| {
            JsonValue::Object(vec![
                ("tid".to_owned(), JsonValue::from(thread.thread_id)),
                ("name".to_owned(), JsonValue::from(thread.name.clone())),
                ("percent".to_owned(), JsonValue::from(thread.cpu_percent)),
            ])
        })
        .collect();
    crate::blackbox::global().log(&[
        ("record", JsonValue::from("cpu")),
        ("processPercent", JsonValue::from(cpu.process_cpu_percent)),
        // HostCpuRuntime's zero Java heap and absent native heap are
        // placeholders, not measurements. JSON null preserves that distinction.
        ("javaHeapMb", JsonValue::Null),
        ("nativeHeapMb", JsonValue::Null),
        ("threads", JsonValue::Array(threads)),
    ]);
}

fn observe_capture(current: &mut i64, capture_time_nanos: i64) -> Result<(), String> {
    if capture_time_nanos <= 0 {
        return Err("camera capture timestamp must be positive".to_owned());
    }
    if capture_time_nanos < *current {
        return Err("camera capture timestamp moved backward".to_owned());
    }
    *current = capture_time_nanos;
    Ok(())
}

fn neural_capture_age_ms(snapshot: &NeuralSnapshot, now_nanos: i64) -> String {
    let age_ms = now_nanos
        .saturating_sub(snapshot.timing.capture_time_nanos)
        .max(0) as f64
        / 1e6;
    format!(
        "{age_ms:.1} ms ({})",
        if snapshot.is_fresh(now_nanos) {
            "fresh"
        } else {
            "stale"
        }
    )
}

fn remember_adapter_errors(errors: &mut Vec<String>, batch: &Batch) {
    const MAX_REMEMBERED_ERRORS: usize = 32;
    for error in batch.get_all("adapterError") {
        if !errors.iter().any(|existing| existing == error) {
            errors.push(error.to_owned());
        }
    }
    if errors.len() > MAX_REMEMBERED_ERRORS {
        errors.drain(..errors.len() - MAX_REMEMBERED_ERRORS);
    }
}

fn add_latched_adapter_errors(commands: &mut Commands, errors: &[String]) {
    for error in errors {
        commands.line(format!("adapterError: {error}"));
    }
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
        // Poll the deadline before transporting power so expiry emits an actual stop.
        let loader_phase = self.loader.phase_at(tick.now_nanos);

        commands.set_flywheel(&self.flywheel);
        commands.loader_power = Some(self.loader.servo().power);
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
        commands.data("Loader", format!("{:?}", loader_phase));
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
    encoder_motion_timed_out: bool,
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
            encoder_motion_timed_out: false,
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

        let mut force_encoder_motion_exit = false;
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
            if tick.now_nanos.wrapping_sub(started)
                >= pre_flight_check::ENCODER_MOTION_TIMEOUT_MS * 1_000_000
            {
                // The pure state machine has no deadline-only exit. Use its
                // existing skip transition to advance, but remember that this
                // was a timeout so the final report records unmoved wheels as
                // failures rather than skipped checks. No actuator command is
                // derived from this synthetic transition.
                force_encoder_motion_exit = true;
                self.encoder_motion_timed_out = !self.encoder_skip_requested;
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
            .find(|error| error.starts_with("loader.power:"))
            .map(|error| (*error).to_owned());
        let imu = preflight_imu(tick.batch, &tick.hardware, &adapter_errors)?;
        let mut input = PreflightInput {
            opmode_id: 1,
            now_nanos: tick.now_nanos,
            started: tick.started,
            stop_requested: false,
            gamepad_a: tick.buttons.a || force_encoder_motion_exit,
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
        self.correct_forced_encoder_results(&mut output);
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
        if let Some(PreflightLoaderCommand::Home { power }) = output.loader_command {
            commands.loader_power = Some(power);
            self.loader_home_attempted = true;
        }
        commands.set_flywheel(&self.flywheel);
        Ok(commands)
    }

    fn correct_forced_encoder_results(&self, output: &mut pre_flight_check::PreflightOutput) {
        let timed_out = self.encoder_motion_timed_out;
        if !output.done || !self.encoder_skip_requested && !timed_out {
            return;
        }
        let unverified = [
            ("frontleft", !self.encoder_motion_moved[0]),
            ("frontright", !self.encoder_motion_moved[1]),
            ("backleft", !self.encoder_motion_moved[2]),
            ("backright", !self.encoder_motion_moved[3]),
        ];
        let unverified_count = unverified
            .iter()
            .filter(|(_, unverified)| *unverified)
            .count();
        if unverified_count == 0 {
            return;
        }
        let status = if timed_out { "FAIL" } else { "WARN" };
        let detail = |name: &str| {
            if timed_out {
                format!(
                    "{name} no movement in {}s — check encoder/wiring",
                    pre_flight_check::ENCODER_MOTION_TIMEOUT_MS / 1000
                )
            } else {
                format!("{name} motion check skipped — unverified")
            }
        };
        if timed_out {
            output.fail_count += unverified_count;
        } else {
            output.warn_count += unverified_count;
        }
        output.ready = output.fail_count == 0;
        for line in &mut output.telemetry {
            for (name, was_unverified) in unverified {
                if was_unverified
                    && line == &format!("PASS Encoder: {name} manual movement detected")
                {
                    *line = format!("{status} Encoder: {}", detail(name));
                }
            }
            if line.starts_with("FAIL=") {
                *line = format!("FAIL={}  WARN={}", output.fail_count, output.warn_count);
            }
            if timed_out && line == "*** READY ***" {
                *line = "*** NOT READY — see FAIL lines above ***".to_owned();
            }
        }
        for event in &mut output.events {
            if event.name == "preflight_report" {
                for (key, value) in &mut event.fields {
                    match *key {
                        "fails" => {
                            *value =
                                pre_flight_check::PreflightValue::Int(output.fail_count as i64);
                        }
                        "warns" => {
                            *value =
                                pre_flight_check::PreflightValue::Int(output.warn_count as i64);
                        }
                        _ => {}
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
            for (name, was_unverified) in unverified {
                if !was_unverified {
                    continue;
                }
                let old_detail = format!("{name} manual movement detected");
                let matches_forced_advance = event.fields.iter().any(|(key, value)| {
                    *key == "detail"
                        && matches!(
                            value,
                            pre_flight_check::PreflightValue::Text(text) if *text == old_detail
                        )
                });
                if matches_forced_advance {
                    for (key, value) in &mut event.fields {
                        match *key {
                            "status" => {
                                *value = pre_flight_check::PreflightValue::Text(status.to_owned());
                            }
                            "detail" => {
                                *value = pre_flight_check::PreflightValue::Text(detail(name));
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
        assert_eq!(value(batch, "loader.power"), 0.0);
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

    fn april_tag_record(camera: &str, capture_time_nanos: i64) -> String {
        let mut fields = vec![String::new(); 18];
        fields[0] = camera.to_owned();
        fields[1] = "7".to_owned();
        fields[2] = "single".to_owned();
        fields[3] = capture_time_nanos.to_string();
        fields[4] = "20".to_owned();
        fields[5] = "15".to_owned();
        fields[6] = "0,0;40,0;40,30;0,30".to_owned();
        fields[7] = "true".to_owned();
        for (index, value) in [123.4, -5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0]
            .into_iter()
            .enumerate()
        {
            fields[8 + index] = value.to_string();
        }
        fields.join("\u{1f}")
    }

    fn pollen_rgba_frame() -> Vec<u8> {
        let mut rgba = vec![0_u8; 640 * 480 * 4];
        for pixel in rgba.chunks_exact_mut(4) {
            pixel[3] = 255;
        }
        // Real native HSV fixture: RGB(255,128,0) lies in the Pollen band.
        for y in 200..240 {
            for x in 300..340 {
                let offset = (y * 640 + x) * 4;
                rgba[offset] = 255;
                rgba[offset + 1] = 128;
                rgba[offset + 2] = 0;
            }
        }
        rgba
    }

    fn add_neural_snapshot(input: &mut BatchBuilder, capture_time_nanos: i64, detection: bool) {
        input.add(
            "nnTiming",
            &format!("{capture_time_nanos}\u{1f}12.5\u{1f}320\u{1f}320"),
        );
        if detection {
            input.add(
                "nnDetection",
                &format!(
                    "Pollen\u{1f}0.75\u{1f}10\u{1f}20\u{1f}30\u{1f}40\u{1f}{capture_time_nanos}"
                ),
            );
        }
    }

    fn neural_runtime_exchange(
        runtime: &mut NeuralNetRuntime,
        now_nanos: i64,
        battery_volts: Option<f64>,
    ) -> Batch {
        let mut input = input(now_nanos, true, true);
        if let Some(volts) = battery_volts {
            input.add_f64("battery.volts", volts).unwrap();
        }
        let encoded = input.finish();
        let batch = Batch::parse(&encoded).expect("valid neural test input");
        let tick = Tick {
            batch: &batch,
            now_nanos,
            started: true,
            buttons: Buttons::parse(&batch).expect("valid buttons"),
            hardware: hardware(&batch).expect("valid hardware"),
        };
        let commands = runtime.run(&tick, false).expect("neural runtime update");
        Batch::parse(&commands.encode().expect("encode neural output"))
            .expect("valid neural output")
    }

    fn initialize_test_shot_predictor(predictor: &mut ShotPredictor) {
        assert!(predictor.init(
            [110.0, 4_000.0, 12.0],
            [50.0, 1_000.0, 1.0],
            vec![[0.0, 0.0, 0.0]],
            vec![0.0],
            vec![0.0],
            0.0,
        ));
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
    fn factory_owns_all_diagnostic_modes_including_vision() {
        for name in [
            REENTRY_NAME,
            WHEEL_DIRECTION_NAME,
            FLYWHEEL_DIRECTION_NAME,
            DRIVE_DIRECTION_NAME,
            FLYWHEEL_CALIBRATION_NAME,
            PREFLIGHT_METADATA.name,
            VISUAL_LOCALIZATION_NAME,
            CAMERA_CALIBRATION_NAME,
            NEURAL_NET_NAME,
        ] {
            assert!(
                try_create_diagnostic_op_mode(name).expect("owned").is_ok(),
                "{name}"
            );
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
    fn visual_localization_routes_both_cameras_and_reports_telemetry() {
        let mut engine = new_engine(VISUAL_LOCALIZATION_NAME);
        let front = vec![0_u8; 640 * 480 * 4];
        let up = vec![0_u8; 800 * 448 * 4];
        engine
            .frame("front", 640, 480, 640 * 4, MS, &front)
            .expect("front frame");
        engine
            .frame("up", 800, 448, 800 * 4, 2 * MS, &up)
            .expect("up frame");

        let output = exchange(engine.as_mut(), input(102 * MS, true, true));
        assert_safe(&output, false);
        assert_eq!(output.get_i64("sleepMs").unwrap(), Some(50));
        assert!(flag(&output, "preview.enabled"));
        assert!(!flag(&output, "closeVision"));
        let lines = telemetry(&output);
        for expected in [
            "Vision test initialized. Watch the camera previews:",
            "VISION state: SEARCHING",
            "VISION confidence: 0.00",
            "Snapshot age ms: 100.0",
            "UP CAM age ms: 100.0 (fresh)",
            "FRONT CAM age ms: 101.0 (fresh)",
        ] {
            assert!(
                lines.iter().any(|line| line == expected),
                "{expected:?} missing from {lines:?}"
            );
        }

        let stale = exchange(engine.as_mut(), input(602 * MS, true, true));
        let lines = telemetry(&stale);
        assert!(lines.iter().any(|line| line == "Snapshot age ms: 600.0"));
        assert!(
            lines
                .iter()
                .any(|line| line == "UP CAM age ms: 600.0 (stale)")
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "FRONT CAM age ms: 601.0 (stale)")
        );
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.starts_with("Vision test initialized"))
                .count(),
            0
        );
    }

    #[test]
    fn visual_localization_rejects_invalid_frames_without_poisoning_routing() {
        let mut engine = new_engine(VISUAL_LOCALIZATION_NAME);
        assert_eq!(
            engine.frame("front", -1, 480, 2560, MS, &[]).unwrap_err(),
            "negative frame width"
        );
        assert_eq!(
            engine.frame("front", 640, -1, 2560, MS, &[]).unwrap_err(),
            "negative frame height"
        );
        assert_eq!(
            engine.frame("front", 640, 480, -1, MS, &[]).unwrap_err(),
            "negative frame stride"
        );
        assert!(
            engine
                .frame("sideways", 0, 0, 0, MS, &[])
                .unwrap_err()
                .contains("unknown camera")
        );
        assert!(
            engine
                .frame("front", 1, 1, 4, MS, &[0; 4])
                .unwrap_err()
                .contains("dimension mismatch")
        );
        assert_eq!(
            engine.frame("front", 640, 480, 2560, MS, &[]).unwrap_err(),
            "image needs 1228800 bytes but received 0"
        );

        let front = vec![0_u8; 640 * 480 * 4];
        engine
            .frame("front", 640, 480, 2560, MS, &front)
            .expect("valid frame after rejected buffers");
        assert!(
            engine
                .frame("front", 640, 480, 2560, MS, &front)
                .unwrap_err()
                .contains("timestamp")
        );

        let mut hardware_only = new_engine(WHEEL_DIRECTION_NAME);
        assert_eq!(
            hardware_only
                .frame("front", 640, 480, 2560, MS, &front)
                .unwrap_err(),
            "camera frames unsupported"
        );
    }

    #[test]
    fn visual_localization_stop_closes_vision_and_is_idempotent() {
        let mut engine = new_engine(VISUAL_LOCALIZATION_NAME);
        let running = exchange(engine.as_mut(), input(0, true, true));
        assert_safe(&running, false);
        assert!(flag(&running, "preview.enabled"));
        assert!(!flag(&running, "closeVision"));

        let stopped = exchange(engine.as_mut(), input(MS, true, false));
        assert_safe(&stopped, true);
        assert!(!flag(&stopped, "preview.enabled"));
        assert!(flag(&stopped, "closeVision"));
        let stopped_again = exchange(engine.as_mut(), input(2 * MS, true, false));
        assert_safe(&stopped_again, true);
        assert!(!flag(&stopped_again, "preview.enabled"));
        assert!(flag(&stopped_again, "closeVision"));
        assert!(
            engine
                .frame("front", 640, 480, 2560, 3 * MS, &[])
                .unwrap_err()
                .contains("closed")
        );
    }

    #[test]
    fn camera_calibration_uses_real_single_tag_pose_pixels_and_controls() {
        let mut engine = new_engine(CAMERA_CALIBRATION_NAME);
        engine
            .frame("up", 800, 448, 3_200, 100 * MS, &[])
            .expect("UP frame");
        let mut update = input(110 * MS, true, true);
        update.add_bool("hw.upCamera", true);
        update.add_bool("hw.frontCamera", true);
        update.add_bool("g1.a", true);
        update.add_bool("g1.b", true);
        update.add_bool("g1.dpadUp", true);
        update.add_bool("g1.x", true);
        update.add("aprilTag", &april_tag_record("up", 100 * MS));
        let output = exchange(engine.as_mut(), update);
        assert_safe(&output, false);
        assert!(flag(&output, "preview.enabled"));
        assert!(flag(&output, "apriltags.enabled"));
        assert_eq!(output.get_i64("sleepMs").unwrap(), Some(120));
        assert!(output.get("overlay").unwrap().contains("focal ~"));
        let lines = telemetry(&output);
        let expected_focal = 40.0 * 1_100.0 / globals::APRILTAG_PHYSICAL_WIDTH_MM;
        for expected in [
            "Known distance: 110 cm".to_owned(),
            "HOLD: averaging... 1 samples".to_owned(),
            "UP / high cam tag 7: 40x30 px, center (20, 15)".to_owned(),
            format!("UP capture: {} ns | 10.0 (fresh)", 100 * MS),
            format!("UP / high cam LIVE focal: {expected_focal:.0} px"),
        ] {
            assert!(
                lines.iter().any(|line| {
                    if expected.ends_with(" px") && expected.contains("LIVE focal") {
                        line.starts_with(&expected)
                    } else {
                        line == &expected
                    }
                }),
                "{expected:?} missing from {lines:?}"
            );
        }
        assert!(
            lines
                .iter()
                .any(|line| line.starts_with("UP FTC pose: range 123.40cm bearing -5.00deg")),
            "{lines:?}"
        );
        assert!(
            lines
                .iter()
                .any(|line| line
                    .contains("corners (0.00,0.00);(40.00,0.00);(40.00,30.00);(0.00,30.00)")),
            "{lines:?}"
        );
        assert!(
            lines
                .iter()
                .any(|line| line.starts_with("ROLLING FIT: recording 0 samples")),
            "{lines:?}"
        );
    }

    #[test]
    fn camera_calibration_native_hsv_sighting_reaches_rolling_calibration() {
        let mut engine = new_engine(CAMERA_CALIBRATION_NAME);
        let rgba = pollen_rgba_frame();
        engine
            .frame("front", 640, 480, 640 * 4, 100 * MS, &rgba)
            .expect("native FRONT HSV frame");
        let mut update = input(110 * MS, true, true);
        update.add_bool("g1.b", true);
        let first = exchange(engine.as_mut(), update);
        let lines = telemetry(&first);
        assert!(
            lines
                .iter()
                .any(|line| line == "FLOOR MODEL: native HSV | 1 fresh target(s)"),
            "{lines:?}"
        );
        assert!(
            lines.iter().any(|line| {
                line.starts_with("FLOOR Pollen: ")
                    && line.contains(&format!("capture {} ns", 100 * MS))
            }),
            "{lines:?}"
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "ROLLING FIT: recording 1 samples — B to finish"),
            "{lines:?}"
        );
        assert!(
            !lines
                .iter()
                .any(|line| line.contains("observations unavailable"))
        );

        engine
            .frame("front", 640, 480, 640 * 4, 100 * MS, &rgba)
            .expect("duplicate native capture is idempotent");
        let repeated = exchange(engine.as_mut(), input(120 * MS, true, true));
        assert!(
            telemetry(&repeated)
                .iter()
                .any(|line| line == "ROLLING FIT: recording 1 samples — B to finish")
        );

        engine
            .frame("front", 640, 480, 640 * 4, 200 * MS, &rgba)
            .expect("next native FRONT HSV frame");
        let next = exchange(engine.as_mut(), input(210 * MS, true, true));
        assert!(
            telemetry(&next)
                .iter()
                .any(|line| line == "ROLLING FIT: recording 2 samples — B to finish")
        );
    }

    #[test]
    fn camera_calibration_floor_targets_reject_stale_disabled_and_closed_vision() {
        let mut runtime = CameraCalibrationRuntime::new();
        let rgba = pollen_rgba_frame();
        runtime
            .frame("front", 640, 480, 640 * 4, 100 * MS, &rgba)
            .expect("native FRONT HSV frame");

        let native_pollen = runtime
            .vision
            .sightings()
            .iter()
            .find(|sighting| sighting.label == "Pollen")
            .map(|sighting| FloorTargetObservation {
                label: sighting.label.clone(),
                distance_cm: sighting.distance_cm,
                bearing_deg: sighting.bearing_deg,
                capture_time_nanos: sighting.capture_time_nanos,
            })
            .expect("real native Pollen sighting");
        assert!(native_pollen.distance_cm.is_finite() && native_pollen.distance_cm > 0.0);
        assert!(native_pollen.bearing_deg.is_finite());
        assert_eq!(native_pollen.capture_time_nanos, 100 * MS);
        let mapped = runtime.fresh_floor_targets(110 * MS);
        assert_eq!(mapped.len(), runtime.vision.sightings().len());
        assert!(mapped.contains(&native_pollen), "{mapped:?}");
        assert!(runtime.fresh_floor_targets(601 * MS).is_empty());

        runtime.set_front_enabled(false);
        assert!(runtime.vision.sightings().is_empty());
        runtime
            .frame("front", 640, 480, 640 * 4, 700 * MS, &rgba)
            .expect("disabled frames remain valid camera callbacks");
        assert!(runtime.fresh_floor_targets(710 * MS).is_empty());
        assert_eq!(runtime.vision.front_capture_timestamp(), 0);

        runtime.set_front_enabled(true);
        assert!(runtime.fresh_floor_targets(710 * MS).is_empty());
        runtime
            .frame("front", 640, 480, 640 * 4, 800 * MS, &rgba)
            .expect("re-enabled native FRONT HSV frame");
        assert!(!runtime.fresh_floor_targets(810 * MS).is_empty());
        runtime.close();
        assert!(runtime.fresh_floor_targets(810 * MS).is_empty());
        assert!(
            runtime
                .frame("front", 640, 480, 640 * 4, 900 * MS, &rgba)
                .unwrap_err()
                .contains("closed")
        );
    }

    #[test]
    fn camera_calibration_duplicate_capture_is_idempotent_and_empty_frame_clears_tags() {
        let mut engine = new_engine(CAMERA_CALIBRATION_NAME);
        engine
            .frame("up", 800, 448, 3_200, 100 * MS, &[])
            .expect("UP frame");
        let mut update = input(110 * MS, true, true);
        update.add("aprilTag", &april_tag_record("up", 100 * MS));
        let first = exchange(engine.as_mut(), update);
        assert!(telemetry(&first).iter().any(|line| line.contains("tag 7")));

        engine
            .frame("up", 800, 448, 3_200, 100 * MS, &[])
            .expect("duplicate frame is harmless");
        let duplicate = exchange(engine.as_mut(), input(120 * MS, true, true));
        let lines = telemetry(&duplicate);
        assert!(lines.iter().any(|line| line.contains("tag 7")), "{lines:?}");
        assert!(
            lines
                .iter()
                .any(|line| line == &format!("UP capture: {} ns | 20.0 (fresh)", 100 * MS)),
            "{lines:?}"
        );

        engine
            .frame("up", 800, 448, 3_200, 200 * MS, &[])
            .expect("new empty frame");
        let empty = exchange(engine.as_mut(), input(210 * MS, true, true));
        let lines = telemetry(&empty);
        assert!(
            !lines.iter().any(|line| line.contains("tag 7")),
            "{lines:?}"
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "UP / high cam: no fresh single tag in view"),
            "{lines:?}"
        );
        assert!(
            lines
                .iter()
                .any(|line| line == &format!("UP capture: {} ns | 10.0 (fresh)", 200 * MS)),
            "{lines:?}"
        );
    }

    #[test]
    fn camera_calibration_stale_capture_does_not_feed_measurements() {
        let mut engine = new_engine(CAMERA_CALIBRATION_NAME);
        let mut update = input(100 * MS, true, true);
        update.add("aprilTag", &april_tag_record("up", 100 * MS));
        let first = exchange(engine.as_mut(), update);
        assert!(telemetry(&first).iter().any(|line| line.contains("tag 7")));

        let stale = exchange(engine.as_mut(), input(601 * MS, true, true));
        let lines = telemetry(&stale);
        assert!(
            lines
                .iter()
                .any(|line| line.contains("no fresh single tag"))
        );
        assert!(lines.iter().any(|line| line.contains("501.0 (stale)")));
        assert!(
            lines
                .iter()
                .any(|line| line.contains(&format!("{} ns", 100 * MS)))
        );
    }

    #[test]
    fn neural_test_displays_real_inference_and_repeated_snapshot_does_not_refresh_it() {
        let mut engine = new_engine(NEURAL_NET_NAME);
        let front = vec![0_u8; 640 * 480 * 4];
        engine
            .frame("front", 640, 480, 2_560, 900 * MS, &front)
            .expect("front frame");
        let mut update = input(1_000 * MS, true, true);
        update.add_bool("hw.upCamera", true);
        update.add_bool("hw.frontCamera", true);
        add_neural_snapshot(&mut update, 900 * MS, true);
        let first = exchange(engine.as_mut(), update);
        assert_safe(&first, false);
        assert!(flag(&first, "preview.enabled"));
        assert!(!flag(&first, "apriltags.enabled"));
        let lines = telemetry(&first);
        for expected in [
            "NN inference: last native inference completed",
            "NN timing: 12.50 ms | input 320x320",
            "NN detections: 1 (fresh)",
            "  NN Pollen: 75% @ (25,40)",
            "  NN Pollen box: left 10.0 top 20.0 size 30.0x40.0 px",
        ] {
            assert!(
                lines.iter().any(|line| line == expected),
                "{expected:?} missing from {lines:?}"
            );
        }
        assert!(
            lines
                .iter()
                .any(|line| { line == &format!("NN capture: {} ns | 100.0 ms (fresh)", 900 * MS) }),
            "{lines:?}"
        );
        assert!(lines.iter().any(|line| line.starts_with("CPU process:")));
        assert!(
            lines
                .iter()
                .any(|line| { line == "Heap MB: unavailable from native host profiler" })
        );
        assert!(!lines.iter().any(|line| line.contains("J 0")));

        let mut repeated = input(1_100 * MS, true, true);
        add_neural_snapshot(&mut repeated, 900 * MS, true);
        let repeated = exchange(engine.as_mut(), repeated);
        let lines = telemetry(&repeated);
        assert_eq!(
            lines
                .iter()
                .filter(|line| *line == "  NN Pollen: 75% @ (25,40)")
                .count(),
            1
        );
        assert!(
            lines
                .iter()
                .any(|line| { line == &format!("NN capture: {} ns | 200.0 ms (fresh)", 900 * MS) }),
            "{lines:?}"
        );

        let stale = exchange(engine.as_mut(), input(1_501 * MS, true, true));
        let lines = telemetry(&stale);
        assert!(lines.iter().any(|line| line == "NN detections: 1 (stale)"));
        assert!(lines.iter().any(|line| line.contains("601.0 ms (stale)")));

        let mut empty = input(1_600 * MS, true, true);
        add_neural_snapshot(&mut empty, 1_600 * MS, false);
        let empty = exchange(engine.as_mut(), empty);
        let lines = telemetry(&empty);
        assert!(lines.iter().any(|line| line == "NN detections: 0 (fresh)"));
        assert!(!lines.iter().any(|line| line.starts_with("  NN Pollen:")));

        let mut older = input(1_610 * MS, true, true);
        add_neural_snapshot(&mut older, 900 * MS, true);
        let older = exchange(engine.as_mut(), older);
        let lines = telemetry(&older);
        assert!(lines.iter().any(|line| line == "NN detections: 0 (fresh)"));
        assert!(!lines.iter().any(|line| line.starts_with("  NN Pollen:")));
    }

    #[test]
    fn neural_test_displays_real_native_hsv_only_while_capture_is_fresh() {
        let mut engine = new_engine(NEURAL_NET_NAME);
        let rgba = pollen_rgba_frame();
        assert!(
            engine
                .frame("front", 640, 480, 2_560, 900 * MS, &[])
                .unwrap_err()
                .contains("image needs")
        );
        engine
            .frame("front", 640, 480, 2_560, 900 * MS, &rgba)
            .expect("valid frame after malformed buffer");
        engine
            .frame("front", 640, 480, 2_560, 900 * MS, &rgba)
            .expect("duplicate native capture is idempotent");

        let output = exchange(engine.as_mut(), input(1_000 * MS, true, true));
        let lines = telemetry(&output);
        for expected in [
            format!("HSV capture: {} ns | 100.0 (fresh)", 900 * MS),
            "HSV targets: 1 (fresh)".to_owned(),
        ] {
            assert!(
                lines.iter().any(|line| line == &expected),
                "{expected:?} missing from {lines:?}"
            );
        }
        assert!(
            lines.iter().any(|line| line.starts_with("  HSV Pollen: ")),
            "{lines:?}"
        );

        let stale = exchange(engine.as_mut(), input(1_501 * MS, true, true));
        let lines = telemetry(&stale);
        assert!(
            lines
                .iter()
                .any(|line| line == "HSV targets: unavailable (no fresh FRONT frame)"),
            "{lines:?}"
        );
        assert!(lines.iter().any(|line| line.contains("601.0 (stale)")));
        assert!(!lines.iter().any(|line| line.starts_with("  HSV ")));
    }

    #[test]
    fn neural_test_shot_predictor_evaluates_valid_fresh_inputs() {
        let mut runtime = NeuralNetRuntime::new();
        initialize_test_shot_predictor(&mut runtime.shot_predictor);
        let rgba = vec![0_u8; 640 * 480 * 4];
        runtime
            .frame("front", 640, 480, 2_560, 900 * MS, &rgba)
            .expect("fresh FRONT input");

        let output = neural_runtime_exchange(&mut runtime, 1_000 * MS, Some(12.5));
        let lines = telemetry(&output);
        for expected in [
            "Shot predictor: loaded",
            "Battery: 12.50V",
            "Shot evaluation: 4 results | FRONT 100.0 (fresh)",
        ] {
            assert!(
                lines.iter().any(|line| line == expected),
                "{expected:?} missing from {lines:?}"
            );
        }
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.starts_with("P(hit) "))
                .count(),
            4,
            "{lines:?}"
        );
        for distance in [90, 110, 130, 150] {
            assert!(
                lines.iter().any(|line| {
                    line.starts_with(&format!("P(hit) {distance}cm: rpm "))
                        && line.ends_with("-> 50%")
                }),
                "missing 50% prediction for {distance}cm in {lines:?}"
            );
        }
    }

    #[test]
    fn neural_test_missing_or_stale_inputs_do_not_fabricate_hsv_or_shot_results() {
        let mut runtime = NeuralNetRuntime::new();
        initialize_test_shot_predictor(&mut runtime.shot_predictor);
        let missing_frame = neural_runtime_exchange(&mut runtime, 1_000 * MS, Some(12.5));
        let lines = telemetry(&missing_frame);
        assert!(lines.iter().any(|line| line == "HSV capture: no frame"));
        assert!(
            lines
                .iter()
                .any(|line| line == "HSV targets: unavailable (no fresh FRONT frame)")
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "Shot evaluation: unavailable (no fresh FRONT capture)")
        );
        assert!(!lines.iter().any(|line| line.starts_with("P(hit) ")));

        let rgba = pollen_rgba_frame();
        runtime
            .frame("front", 640, 480, 2_560, 900 * MS, &rgba)
            .expect("fresh FRONT input");
        let missing_battery = neural_runtime_exchange(&mut runtime, 1_000 * MS, None);
        let lines = telemetry(&missing_battery);
        assert!(lines.iter().any(|line| line == "HSV targets: 1 (fresh)"));
        assert!(lines.iter().any(|line| {
            line == "Shot evaluation: unavailable (battery.volts missing or nonpositive)"
        }));
        assert!(!lines.iter().any(|line| line.starts_with("P(hit) ")));

        let stale = neural_runtime_exchange(&mut runtime, 1_501 * MS, Some(12.5));
        let lines = telemetry(&stale);
        assert!(
            lines
                .iter()
                .any(|line| line == "HSV targets: unavailable (no fresh FRONT frame)")
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "Shot evaluation: unavailable (no fresh FRONT capture)")
        );
        assert!(!lines.iter().any(|line| line.starts_with("  HSV ")));
        assert!(!lines.iter().any(|line| line.starts_with("P(hit) ")));

        let mut missing_model = NeuralNetRuntime::new();
        missing_model
            .frame("front", 640, 480, 2_560, 900 * MS, &rgba)
            .expect("fresh FRONT input");
        let missing_model = neural_runtime_exchange(&mut missing_model, 1_000 * MS, Some(12.5));
        let lines = telemetry(&missing_model);
        assert!(
            lines
                .iter()
                .any(|line| line == "Shot predictor: not loaded")
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "Shot evaluation: unavailable (model not loaded)")
        );
        assert!(lines.iter().any(|line| line == "HSV targets: 1 (fresh)"));
        assert!(!lines.iter().any(|line| line.starts_with("P(hit) ")));
    }

    #[test]
    fn neural_test_latches_missing_model_errors_without_claiming_inference() {
        let mut engine = new_engine(NEURAL_NET_NAME);
        let mut missing = input(1_000 * MS, false, false);
        missing.add(
            "adapterError",
            "neural model: no model file: /tmp/ball_detector.tflite",
        );
        let output = exchange(engine.as_mut(), missing);
        assert_safe(&output, false);
        let lines = telemetry(&output);
        assert!(
            lines
                .iter()
                .any(|line| line == "NN inference: no successful inference")
        );
        assert!(
            lines
                .iter()
                .any(|line| line == "NN detections: unavailable (no successful inference)")
        );
        assert!(
            lines
                .iter()
                .any(|line| line.contains("neural model: no model file"))
        );

        let later = exchange(engine.as_mut(), input(1_050 * MS, false, false));
        let lines = telemetry(&later);
        assert!(
            lines
                .iter()
                .any(|line| line.contains("neural model: no model file"))
        );
        assert!(
            !lines
                .iter()
                .any(|line| line.contains("last native inference completed"))
        );
    }

    #[test]
    fn neural_test_rejects_mixed_capture_and_nonfinite_measurements() {
        let mut engine = new_engine(NEURAL_NET_NAME);
        let mut mixed = input(1_000 * MS, true, true);
        add_neural_snapshot(&mut mixed, 900 * MS, true);
        mixed.add(
            "nnDetection",
            &format!(
                "Nectar Blue\u{1f}0.8\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}{}",
                901 * MS
            ),
        );
        let error = engine.update(&mixed.finish()).unwrap_err();
        assert!(error.contains("capture timestamps differ"), "{error}");

        let mut nonfinite = input(1_001 * MS, true, true);
        nonfinite.add(
            "nnTiming",
            &format!("{}\u{1f}12.5\u{1f}320\u{1f}320", 900 * MS),
        );
        nonfinite.add(
            "nnDetection",
            &format!(
                "Pollen\u{1f}NaN\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}{}",
                900 * MS
            ),
        );
        let error = engine.update(&nonfinite.finish()).unwrap_err();
        assert!(error.contains("must be finite"), "{error}");
    }

    #[test]
    fn camera_and_neural_safe_stop_closes_vision_idempotently() {
        for name in [CAMERA_CALIBRATION_NAME, NEURAL_NET_NAME] {
            let mut engine = new_engine(name);
            let running = exchange(engine.as_mut(), input(MS, true, true));
            assert_safe(&running, false);
            assert!(flag(&running, "preview.enabled"));
            assert!(!flag(&running, "closeVision"));

            let stopped = exchange(engine.as_mut(), input(2 * MS, true, false));
            assert_safe(&stopped, true);
            assert!(!flag(&stopped, "preview.enabled"));
            assert!(!flag(&stopped, "apriltags.enabled"));
            assert!(flag(&stopped, "closeVision"));
            let stopped_again = exchange(engine.as_mut(), input(3 * MS, true, false));
            assert_safe(&stopped_again, true);
            assert!(flag(&stopped_again, "closeVision"));
            assert!(engine.frame("up", 0, 0, 0, 4 * MS, &[]).is_err(), "{name}");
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
        assert_eq!(value(&output, "loader.power"), 1.0);
        assert_eq!(output.get_i64("eventCount").unwrap(), Some(0));

        let mut arm = input(810 * MS, true, true);
        arm.add_bool("hw.flyLeft", true);
        arm.add_bool("hw.flyRight", true);
        arm.add_bool("hw.loader", true);
        add_flywheel_readings(&mut arm, 6000.0, 6000.0);
        let output = exchange(engine.as_mut(), arm);
        assert_eq!(value(&output, "loader.power"), 0.0);
        assert!(telemetry(&output).iter().any(|line| line == "Shot: ARMED"));

        let mut dip = input(900 * MS, true, true);
        dip.add_bool("hw.flyLeft", true);
        dip.add_bool("hw.flyRight", true);
        dip.add_bool("hw.loader", true);
        add_flywheel_readings(&mut dip, 5500.0, 5500.0);
        let output = exchange(engine.as_mut(), dip);
        assert_eq!(value(&output, "loader.power"), -1.0);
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

        let mut retracted = input(1_500 * MS, true, true);
        retracted.add_bool("hw.flyLeft", true);
        retracted.add_bool("hw.flyRight", true);
        retracted.add_bool("hw.loader", true);
        add_flywheel_readings(&mut retracted, 6000.0, 6000.0);
        let output = exchange(engine.as_mut(), retracted);
        assert_eq!(value(&output, "loader.power"), 0.0);
        assert!(telemetry(&output).iter().any(|line| line == "Loader: Home"));

        let stopped = exchange(engine.as_mut(), input(1_501 * MS, true, false));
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
        assert_eq!(value(&output, "loader.power"), 0.0);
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
        let timeout_nanos = 150 * MS + pre_flight_check::ENCODER_MOTION_TIMEOUT_MS * MS;
        let output = exchange(engine.as_mut(), full_preflight_input(timeout_nanos, true));
        assert_safe(&output, false);
        assert!(
            !telemetry(&output)
                .iter()
                .any(|line| line.contains("PRE-FLIGHT REPORT"))
        );

        let mut final_output = None;
        let mut saw_reset = false;
        let mut saw_flywheel = false;
        let mut saw_loader_retract = false;
        let mut saw_loader_stop_after_retract = false;
        for tick in 1..=40 {
            let output = exchange(
                engine.as_mut(),
                full_preflight_input(timeout_nanos + tick * 50 * MS, true),
            );
            for key in ["drive.fl", "drive.bl", "drive.br", "drive.fr"] {
                assert_eq!(value(&output, key), 0.0, "{key}");
            }
            assert_eq!(value(&output, "intake.power"), 0.0);
            saw_reset |= flag(&output, "resetImuYaw");
            saw_flywheel |= value(&output, "fly.leftRpm") > 0.0;
            let loader_power = value(&output, "loader.power");
            assert!(
                loader_power == 0.0 || loader_power == globals::LOADER_RETRACT_POWER,
                "unexpected loader power {loader_power}"
            );
            saw_loader_retract |= loader_power == globals::LOADER_RETRACT_POWER;
            saw_loader_stop_after_retract |= saw_loader_retract && loader_power == 0.0;
            if flag(&output, "done") {
                final_output = Some(output);
                break;
            }
        }

        let output = final_output.expect("preflight did not finish after encoder timeout");
        assert!(saw_reset, "IMU stage was skipped");
        assert!(saw_flywheel, "flywheel stage was skipped");
        assert!(saw_loader_retract, "loader retract was skipped");
        assert!(
            saw_loader_stop_after_retract,
            "loader stop was not emitted after retract"
        );
        assert_safe(&output, true);
        assert!(output.get_i64("eventCount").unwrap().unwrap() > 0);
        let lines = telemetry(&output);
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.starts_with("FAIL Encoder:"))
                .count(),
            4,
            "{lines:?}"
        );
        for expected in [
            "PASS IMU:",
            "PASS Dead wheels:",
            "PASS Flywheels:",
            "PASS Intake:",
            "PASS Loader: configured, retracted for 600 ms and stopped",
            "PASS Cameras:",
            "PASS Battery: 13.0 V",
        ] {
            assert!(
                lines.iter().any(|line| line.starts_with(expected)),
                "{expected:?} missing from {lines:?}"
            );
        }
        assert!(
            lines.iter().any(|line| line == "FAIL=4  WARN=0"),
            "{lines:?}"
        );
        assert!(lines.iter().any(|line| line.contains("NOT READY")));
        assert!(!lines.iter().any(|line| line == "*** READY ***"));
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
