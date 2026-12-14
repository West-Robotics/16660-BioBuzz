//! Hardware self-test suite before match play.
//!
//! Answers one question: **can this robot compete right now, and if not,
//! what exactly is wrong?** Checks drive motors, IMU, dead wheels, flywheels,
//! intake/loader, cameras, and battery voltage. Reports PASS/WARN/FAIL at
//! each subsystem with human-readable details.
//!
//! Integration: instantiate `PreflightCheck::new()`, feed it `PreflightInput`
//! each tick, and apply the resulting `PreflightOutput` to hardware/telemetry.

use crate::globals::{LOADER_RETRACT_MS, LOADER_RETRACT_POWER, LOADER_STOP_POWER};
use crate::hardware::{BlackBoxEvent, BlackBoxValue, HardwareProbeReport, PerDeviceProbeReport};

/// Drive motor name constants (must match hardware config).
pub const DRIVETRAIN_FRONT_LEFT_NAME: &str = "frontleft";
pub const DRIVETRAIN_FRONT_RIGHT_NAME: &str = "frontright";
pub const DRIVETRAIN_BACK_LEFT_NAME: &str = "backleft";
pub const DRIVETRAIN_BACK_RIGHT_NAME: &str = "backright";
pub const FLYWHEEL_LEFT_MOTOR_NAME: &str = "flywheelleft";
pub const FLYWHEEL_RIGHT_MOTOR_NAME: &str = "flywheelright";
pub const INTAKE_MOTOR_NAME: &str = "intake";
pub const LOADER_SERVO_NAME: &str = "loader";
pub const DEAD_WHEEL_PAR0_NAME: &str = "backleftodo";
pub const DEAD_WHEEL_PAR1_NAME: &str = "backrightodo";
pub const DEAD_WHEEL_PERP_NAME: &str = "frontodo";
pub const UP_CAMERA_NAME: &str = "Webcam High";
pub const FRONT_CAMERA_NAME: &str = "Webcam Ground";

/// Polarity flag constants (from DriveConfig).
pub const FL_REVERSED: bool = false;
pub const FR_REVERSED: bool = true;
pub const BL_REVERSED: bool = true;
pub const BR_REVERSED: bool = false;

/// Pre-flight check constants.
pub const FLYWHEEL_TEST_RPM: f64 = 600.0;
pub const FLYWHEEL_TEST_TIMEOUT_MS: i64 = 2_500;
pub const FLYWHEEL_TEST_MIN_RPM: f64 = 100.0;
pub const FLYWHEEL_TEST_POLL_MS: i64 = 30;
pub const BATTERY_MIN_VOLTS: f64 = 12.0;
pub const ENCODER_MOTION_TIMEOUT_MS: i64 = 12_000;
pub const ENCODER_MOTION_MIN_TICKS: i64 = 30;

/// Single check result with pass/warn/fail status.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CheckStatus {
    Pass,
    Warn,
    Fail,
}

impl CheckStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            CheckStatus::Pass => "PASS",
            CheckStatus::Warn => "WARN",
            CheckStatus::Fail => "FAIL",
        }
    }

    pub fn is_fail(&self) -> bool {
        matches!(self, CheckStatus::Fail)
    }

    pub fn is_warn(&self) -> bool {
        matches!(self, CheckStatus::Warn)
    }
}

/// A single check result with name, status, and detail.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckResult {
    pub name: &'static str,
    pub status: CheckStatus,
    pub detail: String,
}

impl CheckResult {
    pub fn pass(name: &'static str, detail: impl Into<String>) -> Self {
        Self {
            name,
            status: CheckStatus::Pass,
            detail: detail.into(),
        }
    }

    pub fn warn(name: &'static str, detail: impl Into<String>) -> Self {
        Self {
            name,
            status: CheckStatus::Warn,
            detail: detail.into(),
        }
    }

    pub fn fail(name: &'static str, detail: impl Into<String>) -> Self {
        Self {
            name,
            status: CheckStatus::Fail,
            detail: detail.into(),
        }
    }
}

/// Display metadata for an opmode.
#[derive(Debug, Clone)]
pub struct PreflightMetadata {
    pub name: &'static str,
    pub group: &'static str,
    pub description: &'static str,
}

/// Latest flywheel mechanism state, sampled after the preceding command.
///
/// RPM read failures should be represented as zero, matching `FlyWheel` in the
/// Kotlin implementation. `error` reports an exception from construction,
/// spin-up, polling, or update instead of converting that failure into a PASS.
#[derive(Debug, Clone, PartialEq)]
pub struct PreflightFlywheelReading {
    pub left_rpm: f64,
    pub right_rpm: f64,
    pub stalled: bool,
    pub stall_side: String,
    pub error: Option<String>,
}

impl Default for PreflightFlywheelReading {
    fn default() -> Self {
        Self {
            left_rpm: 0.0,
            right_rpm: 0.0,
            stalled: false,
            stall_side: "NONE".to_owned(),
            error: None,
        }
    }
}

/// Hardware operation requested by the staged flywheel check.
///
/// The adapter retains one `FlyWheel` instance for the whole test and performs
/// these operations after each state-machine tick. Both update variants include
/// the motor event-loop poll; the stop variant also polls after stopping. The
/// next input must contain measurements sampled after that operation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PreflightFlywheelCommand {
    SpinToRpmAndUpdate { rpm: f64 },
    PollAndUpdate,
    StopAndPoll { break_motor: bool },
}

#[derive(Debug, Clone, PartialEq)]
pub enum PreflightImuReading {
    NotAttempted,
    Initialized { yaw_degrees: f64 },
    InitializationFailed(String),
    OrientationUnavailable(String),
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PreflightLoaderReading {
    pub home_attempted: bool,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PreflightLoaderCommand {
    Home { power: f64 },
}

/// Input state for one pre-flight check tick.
#[derive(Debug, Clone)]
pub struct PreflightInput {
    /// Unique identifier for the Opmode display.
    pub opmode_id: u64,
    /// Current time in nanoseconds.
    pub now_nanos: i64,
    /// Whether the start button has been pressed.
    pub started: bool,
    /// Whether stop has been requested.
    pub stop_requested: bool,
    /// Whether the gamepad A button is pressed (for skipping encoder checks).
    pub gamepad_a: bool,
    /// Battery voltage in volts (0.0 if unreadable).
    pub battery_volts: f64,
    /// Hardware probe summary used by the subsystem checks.
    pub hardware: HardwareProbeReport,
    /// Device-level results from the same `HardwareProbe::probe_with_devices`
    /// snapshot. Drive order is FL, FR, BL, BR; pods are PAR0, PAR1, PERP.
    pub hardware_devices: PerDeviceProbeReport,
    /// Latest measured flywheel state while `CheckingFlywheels` is active.
    pub flywheel: PreflightFlywheelReading,
    /// Result of constructing the shared drive, resetting heading, and reading yaw.
    pub imu: PreflightImuReading,
    /// Result of the adapter's requested loader-home operation.
    pub loader: PreflightLoaderReading,
    /// Encoder positions for the four drive motors (None if not found).
    pub drive_encoder_positions: [Option<i32>; 4],
    /// Current drive motor modes (for manual motion test).
    pub drive_motor_modes: [Option<&'static str>; 4],
    /// Current drive motor powers (for manual motion test).
    pub drive_motor_powers: [f64; 4],
    /// Current drive motor zero power behaviors.
    pub drive_motor_zero_power: [Option<&'static str>; 4],
}

/// Event logged to BlackBox during pre-flight check.
#[derive(Debug, Clone, PartialEq)]
pub struct PreflightEvent {
    /// Event name/type.
    pub name: String,
    /// Event fields as key-value pairs.
    pub fields: Vec<(&'static str, PreflightValue)>,
}

/// Value type for pre-flight event fields.
#[derive(Debug, Clone, PartialEq)]
pub enum PreflightValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    Text(String),
}

impl From<PreflightValue> for BlackBoxValue {
    fn from(v: PreflightValue) -> Self {
        match v {
            PreflightValue::Bool(b) => BlackBoxValue::Bool(b),
            PreflightValue::Int(i) => BlackBoxValue::Integer(i),
            PreflightValue::Float(f) => BlackBoxValue::Float(f),
            PreflightValue::Text(s) => BlackBoxValue::Text(s),
        }
    }
}

impl PreflightEvent {
    /// Converts to BlackBoxEvent for direct use with BlackBoxEventSink.
    pub fn to_blackbox_event(&self) -> BlackBoxEvent {
        BlackBoxEvent {
            name: self.name.clone(),
            fields: self
                .fields
                .iter()
                .map(|(k, v)| (k.to_string(), v.clone().into()))
                .collect(),
        }
    }
}

/// Output from one pre-flight check tick.
#[derive(Debug, Clone, PartialEq)]
pub struct PreflightOutput {
    /// Line-by-line telemetry output for the Driver Station.
    pub telemetry: Vec<String>,
    /// Event logs to write to BlackBox.
    pub events: Vec<PreflightEvent>,
    /// Flywheel operation to perform before sampling the next input.
    pub flywheel_command: Option<PreflightFlywheelCommand>,
    /// Loader-home operation to perform before sampling the next input.
    pub loader_command: Option<PreflightLoaderCommand>,
    /// Whether the check is complete.
    pub done: bool,
    /// Whether the robot is ready to compete (no FAILs).
    pub ready: bool,
    /// Number of failed checks.
    pub fail_count: usize,
    /// Number of warned checks.
    pub warn_count: usize,
    /// Milliseconds to sleep before next tick (0 = done).
    pub sleep_ms: i64,
}

impl Default for PreflightOutput {
    fn default() -> Self {
        Self {
            telemetry: Vec::new(),
            events: Vec::new(),
            flywheel_command: None,
            loader_command: None,
            done: false,
            ready: true,
            fail_count: 0,
            warn_count: 0,
            sleep_ms: 0,
        }
    }
}

/// Opmode display metadata.
pub const OPMODE_METADATA: PreflightMetadata = PreflightMetadata {
    name: "PRE-FLIGHT CHECK",
    group: "Test",
    description: "Hardware self-test suite before match play. Answers: can this robot compete right now?",
};

/// Pre-flight check state machine.
#[derive(Debug, Clone)]
pub struct PreflightCheck {
    phase: PreflightPhase,
    results: Vec<CheckResult>,
    encoder_motion_deadline_nanos: i64,
    encoder_motion_done: [bool; 4],
    encoder_motion_skipped: [bool; 4],
    encoder_motion_start_positions: [i32; 4],
    flywheel_test_deadline_nanos: Option<i64>,
    loader_home_commanded: bool,
    loader_home_deadline_nanos: Option<i64>,
    loader_stop_confirmation_pending: bool,
}

/// Current state of the pre-flight check state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreflightPhase {
    WaitingForUser,
    CheckingDriveMotors,
    CheckingDriveEncoders,
    CheckingImu,
    CheckingDeadWheels,
    CheckingFlywheels,
    CheckingIntakeAndLoader,
    CheckingCameras,
    CheckingBattery,
    Reporting,
    Complete,
}

impl PreflightCheck {
    pub fn new() -> Self {
        Self {
            phase: PreflightPhase::WaitingForUser,
            results: Vec::new(),
            encoder_motion_deadline_nanos: 0,
            encoder_motion_done: [false; 4],
            encoder_motion_skipped: [false; 4],
            encoder_motion_start_positions: [0; 4],
            flywheel_test_deadline_nanos: None,
            loader_home_commanded: false,
            loader_home_deadline_nanos: None,
            loader_stop_confirmation_pending: false,
        }
    }

    pub fn phase(&self) -> PreflightPhase {
        self.phase
    }

    /// Returns pass/fail/warn counts.
    pub fn counts(&self) -> (usize, usize, usize) {
        let fails = self.results.iter().filter(|r| r.status.is_fail()).count();
        let warns = self.results.iter().filter(|r| r.status.is_warn()).count();
        let passes = self.results.len() - fails - warns;
        (passes, fails, warns)
    }

    /// Returns a reference to all check results.
    pub fn results(&self) -> &[CheckResult] {
        &self.results
    }

    pub fn update(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        if input.stop_requested {
            let stop_flywheel = self.phase == PreflightPhase::CheckingFlywheels
                && self.flywheel_test_deadline_nanos.is_some();
            let stop_loader =
                self.loader_home_deadline_nanos.is_some() || self.loader_stop_confirmation_pending;
            self.phase = PreflightPhase::Complete;
            self.flywheel_test_deadline_nanos = None;
            self.loader_home_deadline_nanos = None;
            self.loader_stop_confirmation_pending = false;
            return PreflightOutput {
                flywheel_command: stop_flywheel
                    .then_some(PreflightFlywheelCommand::StopAndPoll { break_motor: true }),
                loader_command: stop_loader.then_some(PreflightLoaderCommand::Home {
                    power: LOADER_STOP_POWER,
                }),
                done: true,
                ready: false,
                ..Default::default()
            };
        }
        match self.phase {
            PreflightPhase::WaitingForUser => self.handle_waiting_for_user(input),
            PreflightPhase::CheckingDriveMotors => self.handle_checking_drive_motors(input),
            PreflightPhase::CheckingDriveEncoders => self.handle_checking_drive_encoders(input),
            PreflightPhase::CheckingImu => self.handle_checking_imu(input),
            PreflightPhase::CheckingDeadWheels => self.handle_checking_dead_wheels(input),
            PreflightPhase::CheckingFlywheels => self.handle_checking_flywheels(input),
            PreflightPhase::CheckingIntakeAndLoader => {
                self.handle_checking_intake_and_loader(input)
            }
            PreflightPhase::CheckingCameras => self.handle_checking_cameras(input),
            PreflightPhase::CheckingBattery => self.handle_checking_battery(input),
            PreflightPhase::Reporting => self.handle_reporting(),
            PreflightPhase::Complete => PreflightOutput::default(),
        }
    }

    fn handle_waiting_for_user(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        if input.started {
            self.phase = PreflightPhase::CheckingDriveMotors;
            // Store initial encoder positions for motion check
            for i in 0..4 {
                self.encoder_motion_start_positions[i] =
                    input.drive_encoder_positions[i].unwrap_or(0);
            }
        }
        PreflightOutput::default()
    }

    fn handle_checking_drive_motors(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();

        let motor_names = [
            DRIVETRAIN_FRONT_LEFT_NAME,
            DRIVETRAIN_FRONT_RIGHT_NAME,
            DRIVETRAIN_BACK_LEFT_NAME,
            DRIVETRAIN_BACK_RIGHT_NAME,
        ];

        let mut missing: Vec<&str> = Vec::new();
        for (index, display) in motor_names.iter().enumerate() {
            if !input.hardware_devices.drive_motors[index] {
                missing.push(display);
            }
        }

        if missing.len() == 4 {
            self.results.push(CheckResult::fail(
                "Drive motors",
                "NONE of the four drive motors are configured",
            ));
            self.phase = PreflightPhase::CheckingImu;
            output.sleep_ms = 5;
            return output;
        }

        if !missing.is_empty() {
            self.results.push(CheckResult::fail(
                "Drive motors",
                format!(
                    "missing: {} — check the Robot Configuration",
                    missing.join(", ")
                ),
            ));
            self.phase = PreflightPhase::CheckingImu;
            output.sleep_ms = 5;
            return output;
        }

        // Check encoder readability
        let mut unreadable: Vec<&str> = Vec::new();
        for (i, display) in motor_names.iter().enumerate() {
            if input.drive_encoder_positions[i].is_none() {
                unreadable.push(*display);
            }
        }

        if !unreadable.is_empty() {
            self.results.push(CheckResult::fail(
                "Drive encoders",
                format!("cannot read: {}", unreadable.join(", ")),
            ));
            self.phase = PreflightPhase::CheckingImu;
            output.sleep_ms = 5;
            return output;
        }

        self.results.push(CheckResult::pass(
            "Drive motors",
            "all 4 configured; manual encoder check follows",
        ));

        // Print polarity table
        let polarities = [
            ("FL", if FL_REVERSED { "REV" } else { "FWD" }),
            ("FR", if FR_REVERSED { "REV" } else { "FWD" }),
            ("BL", if BL_REVERSED { "REV" } else { "FWD" }),
            ("BR", if BR_REVERSED { "REV" } else { "FWD" }),
        ];
        self.results.push(CheckResult::pass(
            "Drive polarity",
            format!(
                "{}  (verify against the physical drivetrain)",
                polarities
                    .iter()
                    .map(|(k, v)| (*k).to_string() + "=" + *v)
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
        ));

        // Set deadline for encoder motion test
        self.encoder_motion_deadline_nanos =
            input.now_nanos + ENCODER_MOTION_TIMEOUT_MS * 1_000_000;
        self.phase = PreflightPhase::CheckingDriveEncoders;

        output.telemetry = vec![
            "Twist EACH drive wheel by hand — motors are OFF".to_string(),
            "A = skip remaining motion checks".to_string(),
        ];
        output.sleep_ms = 50;
        output
    }

    fn handle_checking_drive_encoders(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();
        let now = input.now_nanos;
        let deadline = self.encoder_motion_deadline_nanos;

        let time_left_ms = if now < deadline {
            (deadline - now) as f64 / 1_000_000.0
        } else {
            0.0
        };

        let motor_names = ["frontleft", "frontright", "backleft", "backright"];

        for i in 0..4 {
            if input.gamepad_a {
                self.encoder_motion_skipped[i] = true;
            }

            if !self.encoder_motion_done[i] && input.gamepad_a {
                self.encoder_motion_done[i] = true;
            }

            if !self.encoder_motion_done[i] && now < deadline {
                // Check if encoder moved
                let before = self.encoder_motion_start_positions[i];
                let after = input.drive_encoder_positions[i].unwrap_or(0);
                if encoder_moved(before, after, ENCODER_MOTION_MIN_TICKS as i32) {
                    self.encoder_motion_done[i] = true;
                }
            }
        }

        let all_done = self.encoder_motion_done.iter().all(|&done| done);
        let _any_working = self.encoder_motion_done.iter().any(|&done| done);

        if input.gamepad_a || all_done {
            self.phase = PreflightPhase::CheckingImu;
        } else {
            output.sleep_ms = 50;
            output.telemetry = vec![
                "Twist EACH drive wheel by hand — motors are OFF".to_string(),
                "A = skip remaining motion checks".to_string(),
                format!("Time left: {:.1} s", time_left_ms),
            ];
            for (i, name) in motor_names.iter().enumerate() {
                let text = if self.encoder_motion_done[i] {
                    format!("{}: MOVED", name)
                } else {
                    format!("{}: twist now…", name)
                };
                output.telemetry.push(text);
            }
            return output;
        }

        // Report encoder motion results
        for (i, name) in motor_names.iter().enumerate() {
            if self.encoder_motion_done[i] {
                self.results.push(CheckResult::pass(
                    "Encoder",
                    &format!("{} manual movement detected", name),
                ));
            } else if self.encoder_motion_skipped[i] {
                self.results.push(CheckResult::warn(
                    "Encoder",
                    &format!("{} motion check skipped — unverified", name),
                ));
            } else {
                self.results.push(CheckResult::fail(
                    "Encoder",
                    &format!(
                        "{} no movement in {}s — check encoder/wiring",
                        name,
                        ENCODER_MOTION_TIMEOUT_MS / 1000
                    ),
                ));
            }
        }

        self.phase = PreflightPhase::CheckingImu;
        output
    }

    fn handle_checking_imu(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();

        if !input.hardware.imu {
            self.results.push(CheckResult::warn(
                "IMU",
                "not configured — heading comes from encoders only (worse, but the robot drives)",
            ));
            self.phase = PreflightPhase::CheckingDeadWheels;
        } else {
            let result = match &input.imu {
                PreflightImuReading::Initialized { yaw_degrees } => CheckResult::pass(
                    "IMU",
                    format!("initialized, yaw zeroed (now {yaw_degrees:.1} deg)"),
                ),
                PreflightImuReading::InitializationFailed(problem) => CheckResult::warn(
                    "IMU",
                    format!(
                        "present but FAILED to initialize ({problem}) — falling back to encoder heading"
                    ),
                ),
                PreflightImuReading::OrientationUnavailable(problem) => CheckResult::warn(
                    "IMU",
                    format!("orientation unavailable: {problem} — using encoder heading"),
                ),
                PreflightImuReading::NotAttempted => CheckResult::warn(
                    "IMU",
                    "initialization not attempted — using encoder heading",
                ),
            };
            self.results.push(result);
            self.phase = PreflightPhase::CheckingDeadWheels;
        }

        output.sleep_ms = 5;
        output
    }

    fn handle_checking_dead_wheels(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();
        let present = input.hardware_devices.dead_wheels;
        let present_count = present.iter().filter(|present| **present).count();

        if present_count == 0 {
            self.results.push(CheckResult::warn(
                "Dead wheels",
                "none configured — using drive-motor odometry (works, but it slips)",
            ));
        } else if present_count < 3 {
            let names = [
                DEAD_WHEEL_PAR0_NAME,
                DEAD_WHEEL_PAR1_NAME,
                DEAD_WHEEL_PERP_NAME,
            ];
            let missing: Vec<_> = names
                .into_iter()
                .zip(present)
                .filter_map(|(name, present)| (!present).then_some(name))
                .collect();
            self.results.push(CheckResult::warn(
                "Dead wheels",
                format!(
                    "only {}/3 configured (missing {}) — using drive-motor odometry",
                    present_count,
                    missing.join(", ")
                ),
            ));
        } else {
            self.results.push(CheckResult::pass(
                "Dead wheels",
                "all 3 pods configured (backleftodo, backrightodo, frontodo)",
            ));
        }

        self.phase = PreflightPhase::CheckingFlywheels;
        output.sleep_ms = 5;
        output
    }

    fn handle_checking_flywheels(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();

        if !input.hardware.any_flywheel() {
            self.results.push(CheckResult::fail(
                "Flywheels",
                "neither flywheel motor is configured",
            ));
            self.phase = PreflightPhase::CheckingIntakeAndLoader;
            output.sleep_ms = 5;
            return output;
        }
        if !input.hardware.flywheel_left || !input.hardware.flywheel_right {
            self.results.push(CheckResult::warn(
                "Flywheels",
                "only one flywheel configured — it will spin, but the ball cannot be launched straight",
            ));
            self.phase = PreflightPhase::CheckingIntakeAndLoader;
            output.sleep_ms = 5;
            return output;
        }

        if let Some(error) = input.flywheel.error.take() {
            self.results
                .push(CheckResult::fail("Flywheels", format!("error: {error}")));
            return self.finish_flywheel_test(output);
        }
        let Some(deadline) = self.flywheel_test_deadline_nanos else {
            self.flywheel_test_deadline_nanos =
                Some(input.now_nanos + FLYWHEEL_TEST_TIMEOUT_MS * 1_000_000);
            output.flywheel_command = Some(PreflightFlywheelCommand::SpinToRpmAndUpdate {
                rpm: FLYWHEEL_TEST_RPM,
            });
            output.sleep_ms = FLYWHEEL_TEST_POLL_MS;
            return output;
        };

        if input.flywheel.stalled {
            self.results.push(CheckResult::fail(
                "Flywheels",
                format!(
                    "{} stalled — protection stopped both motors",
                    input.flywheel.stall_side
                ),
            ));
        } else if input.flywheel.left_rpm > FLYWHEEL_TEST_MIN_RPM
            && input.flywheel.right_rpm > FLYWHEEL_TEST_MIN_RPM
        {
            self.results.push(CheckResult::pass(
                "Flywheels",
                format!(
                    "both spin (L={:.0} R={:.0} RPM)",
                    input.flywheel.left_rpm, input.flywheel.right_rpm
                ),
            ));
        } else if input.now_nanos >= deadline {
            self.results.push(CheckResult::fail(
                "Flywheels",
                format!(
                    "did not reach {:.0} RPM (L={:.0} R={:.0})",
                    FLYWHEEL_TEST_RPM, input.flywheel.left_rpm, input.flywheel.right_rpm
                ),
            ));
        } else {
            output.flywheel_command = Some(PreflightFlywheelCommand::PollAndUpdate);
            output.sleep_ms = FLYWHEEL_TEST_POLL_MS;
            return output;
        }
        self.finish_flywheel_test(output)
    }

    fn finish_flywheel_test(&mut self, mut output: PreflightOutput) -> PreflightOutput {
        self.flywheel_test_deadline_nanos = None;
        self.phase = PreflightPhase::CheckingIntakeAndLoader;
        output.flywheel_command = Some(PreflightFlywheelCommand::StopAndPoll { break_motor: true });
        output.sleep_ms = 5;
        output
    }

    fn handle_checking_intake_and_loader(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();

        if !self.loader_home_commanded {
            if !input.hardware.intake_motor {
                self.results.push(CheckResult::warn(
                    "Intake",
                    "not configured — the robot cannot collect balls",
                ));
            } else {
                self.results.push(CheckResult::pass("Intake", "configured"));
            }
        }

        // A write fault also clears hardware presence in the Java adapter, so
        // consume the explicit error before classifying the loader as missing.
        if let Some(error) = input.loader.error.take() {
            self.loader_home_deadline_nanos = None;
            self.loader_stop_confirmation_pending = false;
            output.loader_command = Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER,
            });
            self.results
                .push(CheckResult::fail("Loader", format!("error: {error}")));
        } else if !input.hardware.loader_servo {
            let stop_needed = self.loader_home_deadline_nanos.take().is_some()
                || self.loader_stop_confirmation_pending;
            self.loader_stop_confirmation_pending = false;
            if stop_needed {
                output.loader_command = Some(PreflightLoaderCommand::Home {
                    power: LOADER_STOP_POWER,
                });
            }
            self.results.push(CheckResult::warn(
                "Loader",
                "not configured — the robot can spin up but cannot feed balls",
            ));
        } else if !self.loader_home_commanded {
            self.loader_home_commanded = true;
            self.loader_home_deadline_nanos =
                Some(input.now_nanos + (LOADER_RETRACT_MS * 1e6) as i64);
            output.loader_command = Some(PreflightLoaderCommand::Home {
                power: LOADER_RETRACT_POWER,
            });
            output.sleep_ms = 5;
            return output;
        } else if !input.loader.home_attempted {
            self.loader_home_deadline_nanos = None;
            self.loader_stop_confirmation_pending = false;
            output.loader_command = Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER,
            });
            self.results.push(CheckResult::warn(
                "Loader",
                "retract command not confirmed — loader motion unverified",
            ));
        } else if self.loader_stop_confirmation_pending {
            self.loader_stop_confirmation_pending = false;
            self.results.push(CheckResult::pass(
                "Loader",
                format!("configured, retracted for {LOADER_RETRACT_MS} ms and stopped"),
            ));
        } else if let Some(deadline) = self.loader_home_deadline_nanos {
            if input.now_nanos < deadline {
                output.loader_command = Some(PreflightLoaderCommand::Home {
                    power: LOADER_RETRACT_POWER,
                });
                output.sleep_ms = 5;
                return output;
            }
            self.loader_home_deadline_nanos = None;
            self.loader_stop_confirmation_pending = true;
            output.loader_command = Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER,
            });
            output.sleep_ms = 5;
            return output;
        } else {
            self.results.push(CheckResult::warn(
                "Loader",
                "stop not confirmed — loader motion unverified",
            ));
        }

        self.phase = PreflightPhase::CheckingCameras;
        output.sleep_ms = 5;
        output
    }

    fn handle_checking_cameras(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let mut output = PreflightOutput::default();

        if input.hardware.vision() {
            self.results
                .push(CheckResult::pass("Cameras", "both configured (UP + FRONT)"));
        } else {
            let mut missing = Vec::new();
            if !input.hardware.up_camera {
                missing.push("UP");
            }
            if !input.hardware.front_camera {
                missing.push("FRONT");
            }
            self.results.push(CheckResult::warn(
                "Cameras",
                format!(
                    "missing {} — driving and shooting still work, aiming does not",
                    missing.join(" and ")
                ),
            ));
        }

        self.phase = PreflightPhase::CheckingBattery;
        output.sleep_ms = 5;
        output
    }

    fn handle_checking_battery(&mut self, input: &mut PreflightInput) -> PreflightOutput {
        let output = PreflightOutput::default();

        let volts = input.battery_volts;

        if volts > 0.0 {
            if volts < BATTERY_MIN_VOLTS {
                self.results.push(CheckResult::fail(
                    "Battery",
                    format!(
                        "{:.1} V — below {:.1} V, do not compete",
                        volts, BATTERY_MIN_VOLTS
                    ),
                ));
            } else {
                self.results
                    .push(CheckResult::pass("Battery", format!("{:.1} V", volts)));
            }
        } else {
            self.results.push(CheckResult::warn(
                "Battery",
                "could not read the voltage sensor",
            ));
        }

        self.phase = PreflightPhase::Reporting;
        output
    }

    fn handle_reporting(&mut self) -> PreflightOutput {
        let fail_count = self.results.iter().filter(|r| r.status.is_fail()).count();
        let warn_count = self.results.iter().filter(|r| r.status.is_warn()).count();

        let mut telemetry = vec!["===== PRE-FLIGHT REPORT =====".to_string()];
        for r in &self.results {
            let status_padded = format!("{:<4}", r.status.as_str());
            telemetry.push(format!("{} {}: {}", status_padded, r.name, r.detail));
        }
        telemetry.push("================================".to_string());
        telemetry.push(format!("FAIL={}  WARN={}", fail_count, warn_count));

        let ready = fail_count == 0;
        telemetry.push(if ready {
            "*** READY ***".to_string()
        } else {
            "*** NOT READY — see FAIL lines above ***".to_string()
        });

        if warn_count > 0 {
            telemetry.push(
                "WARN items are survivable — the robot still works without them.".to_string(),
            );
        }

        // Build events
        let mut events = Vec::new();

        // Add check results
        for r in &self.results {
            events.push(PreflightEvent {
                name: format!("preflight_item"),
                fields: vec![
                    ("name", PreflightValue::Text(r.name.to_owned())),
                    ("status", PreflightValue::Text(r.status.as_str().to_owned())),
                    ("detail", PreflightValue::Text(r.detail.clone())),
                ],
            });
        }

        events.insert(
            0,
            PreflightEvent {
                name: "preflight_report".to_string(),
                fields: vec![
                    ("fails", PreflightValue::Int(fail_count as i64)),
                    ("warns", PreflightValue::Int(warn_count as i64)),
                ],
            },
        );

        self.phase = PreflightPhase::Complete;
        PreflightOutput {
            telemetry,
            events,
            flywheel_command: None,
            loader_command: None,
            done: true,
            ready,
            fail_count,
            warn_count,
            sleep_ms: 0,
        }
    }

    pub fn reset(&mut self) {
        self.phase = PreflightPhase::WaitingForUser;
        self.results.clear();
        self.encoder_motion_deadline_nanos = 0;
        self.encoder_motion_done = [false; 4];
        self.encoder_motion_skipped = [false; 4];
        self.encoder_motion_start_positions = [0; 4];
        self.flywheel_test_deadline_nanos = None;
        self.loader_home_commanded = false;
        self.loader_home_deadline_nanos = None;
        self.loader_stop_confirmation_pending = false;
    }
}

impl Default for PreflightCheck {
    fn default() -> Self {
        Self::new()
    }
}

/// Checks if an encoder moved at least the minimum delta.
pub fn encoder_moved(before: i32, after: i32, minimum_delta_ticks: i32) -> bool {
    let delta = (after as i64 - before as i64).abs();
    delta >= minimum_delta_ticks as i64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn complete_hardware() -> HardwareProbeReport {
        HardwareProbeReport {
            drive_motors: true,
            up_camera: true,
            front_camera: true,
            imu: true,
            flywheel_left: true,
            flywheel_right: true,
            intake_motor: true,
            loader_servo: true,
        }
    }

    fn basic_input(now_nanos: i64, started: bool) -> PreflightInput {
        PreflightInput {
            opmode_id: 1,
            now_nanos,
            started,
            stop_requested: false,
            gamepad_a: false,
            battery_volts: 14.0,
            hardware: complete_hardware(),
            hardware_devices: PerDeviceProbeReport {
                drive_motors: [true; 4],
                dead_wheels: [true; 3],
            },
            flywheel: PreflightFlywheelReading {
                left_rpm: FLYWHEEL_TEST_RPM,
                right_rpm: FLYWHEEL_TEST_RPM,
                ..Default::default()
            },
            imu: PreflightImuReading::Initialized { yaw_degrees: 0.0 },
            loader: PreflightLoaderReading {
                home_attempted: true,
                error: None,
            },
            drive_encoder_positions: [Some(100), Some(100), Some(100), Some(100)],
            drive_motor_modes: [None, None, None, None],
            drive_motor_powers: [0.0, 0.0, 0.0, 0.0],
            drive_motor_zero_power: [None; 4],
        }
    }

    #[test]
    fn encoder_moved_detects_sufficient_delta() {
        assert!(encoder_moved(0, 50, 30));
        assert!(!encoder_moved(0, 10, 30));
        assert!(encoder_moved(-100, 100, 30));
    }

    #[test]
    fn check_status_as_str() {
        assert_eq!(CheckStatus::Pass.as_str(), "PASS");
        assert_eq!(CheckStatus::Warn.as_str(), "WARN");
        assert_eq!(CheckStatus::Fail.as_str(), "FAIL");
    }

    #[test]
    fn check_result_factories() {
        let pass = CheckResult::pass("Test", "detail");
        assert_eq!(pass.status, CheckStatus::Pass);
        assert_eq!(pass.name, "Test");
        assert_eq!(pass.detail, "detail");

        let warn = CheckResult::warn("Test", "detail");
        assert!(warn.status.is_warn());

        let fail = CheckResult::fail("Test", "detail");
        assert!(fail.status.is_fail());
    }

    #[test]
    fn blackbox_events_preserve_human_readable_check_details() {
        let event = PreflightEvent {
            name: "preflight_item".to_owned(),
            fields: vec![
                ("name", PreflightValue::Text("Battery".to_owned())),
                ("status", PreflightValue::Text("FAIL".to_owned())),
                ("detail", PreflightValue::Text("10.2 V".to_owned())),
            ],
        };
        assert_eq!(
            event.to_blackbox_event().fields,
            vec![
                ("name".to_owned(), BlackBoxValue::Text("Battery".to_owned())),
                ("status".to_owned(), BlackBoxValue::Text("FAIL".to_owned())),
                (
                    "detail".to_owned(),
                    BlackBoxValue::Text("10.2 V".to_owned())
                ),
            ]
        );
    }

    #[test]
    fn preflight_check_waits_for_start() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);
        let output = check.update(&mut input);
        assert_eq!(output, PreflightOutput::default());
        assert_eq!(check.phase(), PreflightPhase::WaitingForUser);
    }

    #[test]
    fn preflight_check_detects_missing_drive_motors() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);
        input.hardware.drive_motors = false;
        input.hardware_devices.drive_motors = [false; 4];
        input.started = true;

        // Run through the full cycle
        let mut done = false;
        for _ in 0..100 {
            let output = check.update(&mut input);
            if output.done {
                done = true;
                assert!(!output.ready);
                assert!(output.fail_count > 0);
                // Check that drive motors failure is recorded
                assert!(
                    check
                        .results()
                        .iter()
                        .any(|r| r.name == "Drive motors" && r.status.is_fail())
                );
                break;
            }
            input.now_nanos += 10_000_000; // 10ms
        }
        assert!(done, "State machine should complete");
    }

    #[test]
    fn preflight_check_completes_on_ready_input() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);

        // First: wait for start
        let _ = check.update(&mut input);

        // Second: set started and advance through all phases
        input.started = true;
        input.now_nanos = 0;

        // Run through phases
        for iteration in 0..100 {
            let output = check.update(&mut input);
            if output.done {
                assert!(output.ready, "Should be ready with all hardware present");
                assert_eq!(output.fail_count, 0);
                assert_eq!(output.warn_count, 0);
                break;
            }
            // Advance time - use larger increments to progress through phases
            if iteration % 2 == 0 {
                // Simulate gamepad A press to skip encoder motion check on next iteration
                input.gamepad_a = true;
            } else {
                input.gamepad_a = false;
            }
            input.now_nanos += 12_000_000; // 12ms (slightly above poll interval)
        }

        assert_eq!(
            check.phase(),
            PreflightPhase::Complete,
            "State machine should be complete"
        );
    }

    #[test]
    fn preflight_check_detects_missing_battery() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);
        input.battery_volts = 0.0; // Unreadable
        input.started = true;

        for _ in 0..100 {
            let output = check.update(&mut input);
            if output.done {
                // Should have a warning for battery
                let has_battery_warn = output.events.iter().any(|e| e.name == "preflight_item");
                assert!(
                    has_battery_warn
                        || check
                            .results()
                            .iter()
                            .any(|r| r.name == "Battery" && r.status.is_warn())
                );
                break;
            }
            input.now_nanos += 10_000_000;
        }
    }

    #[test]
    fn telemetry_includes_ready_message() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);
        input.started = true;

        for _ in 0..100 {
            let output = check.update(&mut input);
            if output.done {
                assert!(
                    output
                        .telemetry
                        .iter()
                        .any(|t| t.contains("READY") || t.contains("NOT READY"))
                );
                break;
            }
            input.now_nanos += 10_000_000;
        }
    }

    #[test]
    fn lower_battery_triggers_fail() {
        let mut check = PreflightCheck::new();
        let mut input = basic_input(0, false);
        input.battery_volts = 10.0; // Below minimum 12.0V
        input.started = true;

        for _ in 0..100 {
            let output = check.update(&mut input);
            if output.done {
                assert!(!output.ready);
                assert!(output.fail_count > 0);
                break;
            }
            input.now_nanos += 10_000_000;
        }
    }

    #[test]
    fn flywheel_check_waits_for_real_rpm_then_stops() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingFlywheels;
        let mut input = basic_input(1_000, true);
        input.flywheel = PreflightFlywheelReading::default();

        let output = check.update(&mut input);
        assert_eq!(
            output.flywheel_command,
            Some(PreflightFlywheelCommand::SpinToRpmAndUpdate {
                rpm: FLYWHEEL_TEST_RPM
            })
        );
        assert!(check.results().is_empty());

        input.now_nanos += FLYWHEEL_TEST_POLL_MS * 1_000_000;
        let output = check.update(&mut input);
        assert_eq!(
            output.flywheel_command,
            Some(PreflightFlywheelCommand::PollAndUpdate)
        );
        assert!(check.results().is_empty());

        input.flywheel.left_rpm = 150.0;
        input.flywheel.right_rpm = 120.0;
        let output = check.update(&mut input);
        assert_eq!(
            output.flywheel_command,
            Some(PreflightFlywheelCommand::StopAndPoll { break_motor: true })
        );
        assert_eq!(check.phase(), PreflightPhase::CheckingIntakeAndLoader);
        assert_eq!(check.results()[0].status, CheckStatus::Pass);
        assert!(check.results()[0].detail.contains("L=150 R=120"));
    }

    #[test]
    fn flywheel_check_times_out_instead_of_fabricating_pass() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingFlywheels;
        let mut input = basic_input(0, true);
        input.flywheel = PreflightFlywheelReading::default();
        check.update(&mut input);

        input.now_nanos = FLYWHEEL_TEST_TIMEOUT_MS * 1_000_000;
        let output = check.update(&mut input);
        assert_eq!(check.results()[0].status, CheckStatus::Fail);
        assert!(check.results()[0].detail.contains("did not reach 600 RPM"));
        assert_eq!(
            output.flywheel_command,
            Some(PreflightFlywheelCommand::StopAndPoll { break_motor: true })
        );
    }

    #[test]
    fn flywheel_check_reports_hardware_errors_and_stalls() {
        for stalled in [false, true] {
            let mut check = PreflightCheck::new();
            check.phase = PreflightPhase::CheckingFlywheels;
            let mut input = basic_input(0, true);
            check.update(&mut input);
            if stalled {
                input.flywheel.stalled = true;
                input.flywheel.stall_side = "LEFT".to_owned();
            } else {
                input.flywheel.error = Some("motor disconnected".to_owned());
            }
            let output = check.update(&mut input);
            assert_eq!(check.results()[0].status, CheckStatus::Fail);
            assert_eq!(
                output.flywheel_command,
                Some(PreflightFlywheelCommand::StopAndPoll { break_motor: true })
            );
        }
    }

    #[test]
    fn stop_request_brakes_active_flywheel_test() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingFlywheels;
        let mut input = basic_input(0, true);
        check.update(&mut input);
        input.stop_requested = true;
        let output = check.update(&mut input);
        assert!(output.done);
        assert!(!output.ready);
        assert_eq!(
            output.flywheel_command,
            Some(PreflightFlywheelCommand::StopAndPoll { break_motor: true })
        );
        assert_eq!(check.phase(), PreflightPhase::Complete);
    }

    #[test]
    fn imu_requires_an_actual_initialization_and_orientation_result() {
        for (reading, expected) in [
            (PreflightImuReading::NotAttempted, "not attempted"),
            (
                PreflightImuReading::InitializationFailed("timeout".to_owned()),
                "FAILED to initialize (timeout)",
            ),
            (
                PreflightImuReading::OrientationUnavailable("read failed".to_owned()),
                "orientation unavailable: read failed",
            ),
        ] {
            let mut check = PreflightCheck::new();
            check.phase = PreflightPhase::CheckingImu;
            let mut input = basic_input(0, true);
            input.imu = reading;
            check.update(&mut input);
            assert_eq!(check.results()[0].status, CheckStatus::Warn);
            assert!(check.results()[0].detail.contains(expected));
        }
    }

    #[test]
    fn loader_pass_requires_the_requested_home_operation() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingIntakeAndLoader;
        let mut input = basic_input(0, true);
        input.loader.home_attempted = false;

        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_RETRACT_POWER
            })
        );
        assert!(check.results().iter().all(|r| r.name != "Loader"));

        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER
            })
        );
        assert_eq!(check.results().last().unwrap().name, "Loader");
        assert_eq!(check.results().last().unwrap().status, CheckStatus::Warn);
        assert_eq!(
            check
                .results()
                .iter()
                .filter(|r| r.name == "Intake")
                .count(),
            1
        );

        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingIntakeAndLoader;
        check.loader_home_commanded = true;
        input.loader.error = Some("servo disconnected".to_owned());
        check.update(&mut input);
        assert_eq!(check.results().last().unwrap().status, CheckStatus::Fail);
        assert!(
            check
                .results()
                .last()
                .unwrap()
                .detail
                .contains("servo disconnected")
        );
    }

    #[test]
    fn loader_home_retracts_for_the_full_duration_then_stops() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingIntakeAndLoader;
        let mut input = basic_input(0, true);
        input.loader.home_attempted = false;

        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_RETRACT_POWER
            })
        );
        input.loader.home_attempted = true;
        let deadline = (LOADER_RETRACT_MS * 1e6) as i64;

        input.now_nanos = deadline - 1;
        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_RETRACT_POWER
            })
        );
        assert_eq!(check.phase(), PreflightPhase::CheckingIntakeAndLoader);

        input.now_nanos = deadline;
        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER
            })
        );
        assert_eq!(check.phase(), PreflightPhase::CheckingIntakeAndLoader);
        assert!(check.results().iter().all(|r| r.name != "Loader"));

        input.now_nanos = deadline + 1;
        let output = check.update(&mut input);
        assert_eq!(output.loader_command, None);
        assert_eq!(check.phase(), PreflightPhase::CheckingCameras);
        let result = check.results().last().unwrap();
        assert_eq!(result.name, "Loader");
        assert_eq!(result.status, CheckStatus::Pass);
        assert!(result.detail.contains("600 ms"));
    }

    #[test]
    fn loader_stop_error_arriving_next_tick_fails_instead_of_passing() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingIntakeAndLoader;
        let mut input = basic_input(0, true);
        check.update(&mut input);

        let deadline = (LOADER_RETRACT_MS * 1e6) as i64;
        input.now_nanos = deadline;
        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER
            })
        );
        assert!(check.results().iter().all(|r| r.name != "Loader"));

        input.now_nanos = deadline + 1;
        input.hardware.loader_servo = false;
        input.loader.error = Some("loader.power: stop write failed".to_owned());
        let output = check.update(&mut input);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER
            })
        );
        assert_eq!(check.phase(), PreflightPhase::CheckingCameras);
        let result = check.results().last().unwrap();
        assert_eq!(result.name, "Loader");
        assert_eq!(result.status, CheckStatus::Fail);
        assert!(result.detail.contains("stop write failed"));
    }

    #[test]
    fn stop_request_stops_an_active_loader_home() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingIntakeAndLoader;
        let mut input = basic_input(0, true);
        check.update(&mut input);

        input.stop_requested = true;
        let output = check.update(&mut input);
        assert!(output.done);
        assert_eq!(
            output.loader_command,
            Some(PreflightLoaderCommand::Home {
                power: LOADER_STOP_POWER
            })
        );
    }

    #[test]
    fn dead_wheel_check_uses_individual_presence_flags() {
        let mut check = PreflightCheck::new();
        check.phase = PreflightPhase::CheckingDeadWheels;
        let mut input = basic_input(0, true);
        input.hardware_devices.dead_wheels = [true, false, true];
        check.update(&mut input);
        assert_eq!(check.results()[0].status, CheckStatus::Warn);
        assert!(check.results()[0].detail.contains("only 2/3"));
        assert!(check.results()[0].detail.contains(DEAD_WHEEL_PAR1_NAME));
    }
}
