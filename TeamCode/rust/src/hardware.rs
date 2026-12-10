//! Boot-time hardware probing and planner-independent intake/tilt reflexes.

use std::collections::BTreeSet;
use std::sync::OnceLock;
use std::time::Instant;

pub use crate::globals::{
    DEAD_WHEEL_PAR0_NAME, DEAD_WHEEL_PAR1_NAME, DEAD_WHEEL_PERP_NAME,
    DRIVETRAIN_BACK_LEFT as DRIVETRAIN_BACK_LEFT_NAME,
    DRIVETRAIN_BACK_RIGHT as DRIVETRAIN_BACK_RIGHT_NAME,
    DRIVETRAIN_FRONT_LEFT as DRIVETRAIN_FRONT_LEFT_NAME,
    DRIVETRAIN_FRONT_RIGHT as DRIVETRAIN_FRONT_RIGHT_NAME,
    FLYWHEEL_LEFT_MOTOR as FLYWHEEL_LEFT_MOTOR_NAME,
    FLYWHEEL_RIGHT_MOTOR as FLYWHEEL_RIGHT_MOTOR_NAME, FRONT_CAM_NAME as FRONT_CAMERA_NAME,
    INTAKE_JAM_CURRENT_A, INTAKE_JAM_SUSTAIN_MS, INTAKE_MAX_COUGHS_PER_JAM,
    INTAKE_MOTOR as INTAKE_MOTOR_NAME, LOADER_SERVO_NAME, RR_IMU_NAME as IMU_NAME, TILT_GUARD_DEG,
    TILT_GUARD_ENABLED, UP_CAM_NAME as UP_CAMERA_NAME,
};

pub const INTAKE_COUGH_NANOS: i64 = (crate::globals::INTAKE_COUGH_MS * 1e6) as i64;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HardwareAccessError {
    pub message: String,
}

impl HardwareAccessError {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

/// Configuration-only device lookup. Implementations must not open devices.
pub trait HardwareConfiguration {
    fn try_get_dc_motor(&mut self, name: &str) -> Result<bool, HardwareAccessError>;
    fn try_get_webcam(&mut self, name: &str) -> Result<bool, HardwareAccessError>;
    fn try_get_imu(&mut self, name: &str) -> Result<bool, HardwareAccessError>;
    fn try_get_servo(&mut self, name: &str) -> Result<bool, HardwareAccessError>;
}

/// Host-testable configuration state; empty sets represent missing hardware.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HardwareConfigurationState {
    pub dc_motors: BTreeSet<String>,
    pub webcams: BTreeSet<String>,
    pub imus: BTreeSet<String>,
    pub servos: BTreeSet<String>,
}

impl HardwareConfiguration for HardwareConfigurationState {
    fn try_get_dc_motor(&mut self, name: &str) -> Result<bool, HardwareAccessError> {
        Ok(self.dc_motors.contains(name))
    }

    fn try_get_webcam(&mut self, name: &str) -> Result<bool, HardwareAccessError> {
        Ok(self.webcams.contains(name))
    }

    fn try_get_imu(&mut self, name: &str) -> Result<bool, HardwareAccessError> {
        Ok(self.imus.contains(name))
    }

    fn try_get_servo(&mut self, name: &str) -> Result<bool, HardwareAccessError> {
        Ok(self.servos.contains(name))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum BlackBoxValue {
    Bool(bool),
    Float(f64),
    Integer(i64),
    Text(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct BlackBoxEvent {
    pub name: String,
    pub fields: Vec<(String, BlackBoxValue)>,
}

impl BlackBoxEvent {
    fn new(name: &str, fields: Vec<(&str, BlackBoxValue)>) -> Self {
        Self {
            name: name.to_owned(),
            fields: fields
                .into_iter()
                .map(|(name, value)| (name.to_owned(), value))
                .collect(),
        }
    }
}

pub trait BlackBoxEventSink {
    fn event(&mut self, event: BlackBoxEvent);
}

impl BlackBoxEventSink for Vec<BlackBoxEvent> {
    fn event(&mut self, event: BlackBoxEvent) {
        self.push(event);
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct NoopBlackBox;

impl BlackBoxEventSink for NoopBlackBox {
    fn event(&mut self, _event: BlackBoxEvent) {}
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HardwareProbeReport {
    pub drive_motors: bool,
    pub up_camera: bool,
    pub front_camera: bool,
    pub imu: bool,
    pub flywheel_left: bool,
    pub flywheel_right: bool,
    pub intake_motor: bool,
    pub loader_servo: bool,
}

impl HardwareProbeReport {
    pub fn vision(&self) -> bool {
        self.up_camera && self.front_camera
    }

    pub fn shooter(&self) -> bool {
        self.flywheel_left && self.flywheel_right
    }

    pub fn any_flywheel(&self) -> bool {
        self.flywheel_left || self.flywheel_right
    }

    pub fn full_autonomy(&self) -> bool {
        self.drive_motors
            && self.vision()
            && self.imu
            && self.shooter()
            && self.intake_motor
            && self.loader_servo
    }

    pub fn missing_list(&self) -> Vec<String> {
        let mut missing = Vec::new();
        if !self.drive_motors {
            missing.push("drive motors".to_owned());
        }
        if !self.up_camera {
            missing.push("UP camera".to_owned());
        }
        if !self.front_camera {
            missing.push("FRONT camera".to_owned());
        }
        if !self.imu {
            missing.push("imu".to_owned());
        }
        if !self.flywheel_left {
            missing.push("flywheelleft motor".to_owned());
        }
        if !self.flywheel_right {
            missing.push("flywheelright motor".to_owned());
        }
        if !self.intake_motor {
            missing.push("intake motor".to_owned());
        }
        if !self.loader_servo {
            missing.push("loader servo".to_owned());
        }
        missing
    }

    pub fn log_to_black_box<S: BlackBoxEventSink + ?Sized>(&self, black_box: &mut S) {
        black_box.event(BlackBoxEvent::new(
            "hardware_probe",
            vec![
                ("driveMotors", BlackBoxValue::Bool(self.drive_motors)),
                ("upCamera", BlackBoxValue::Bool(self.up_camera)),
                ("frontCamera", BlackBoxValue::Bool(self.front_camera)),
                ("imu", BlackBoxValue::Bool(self.imu)),
                ("flywheelLeft", BlackBoxValue::Bool(self.flywheel_left)),
                ("flywheelRight", BlackBoxValue::Bool(self.flywheel_right)),
                ("intakeMotor", BlackBoxValue::Bool(self.intake_motor)),
                ("loaderServo", BlackBoxValue::Bool(self.loader_servo)),
                ("fullAutonomy", BlackBoxValue::Bool(self.full_autonomy())),
            ],
        ));
    }
}

/// Device-level presence needed by pre-flight. The summary report intentionally
/// remains unchanged for TeleOp and Autonomous, which only need an all-drive
/// motor flag. Array order is FL, FR, BL, BR and PAR0, PAR1, PERP.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PerDeviceProbeReport {
    pub drive_motors: [bool; 4],
    pub dead_wheels: [bool; 3],
}

impl PerDeviceProbeReport {
    pub fn all_drive_motors(&self) -> bool {
        self.drive_motors.iter().all(|present| *present)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct HardwareProbe;

impl HardwareProbe {
    /// Probes via fallible `try_get` operations and converts every lookup
    /// failure to an absent device, just as the Kotlin probe does.
    pub fn probe<H: HardwareConfiguration + ?Sized>(hardware: &mut H) -> HardwareProbeReport {
        Self::probe_with_devices(hardware).0
    }

    /// Probes the summary and each pre-flight motor from one configuration
    /// snapshot, so the aggregate drive flag cannot disagree with its devices.
    pub fn probe_with_devices<H: HardwareConfiguration + ?Sized>(
        hardware: &mut H,
    ) -> (HardwareProbeReport, PerDeviceProbeReport) {
        let devices = PerDeviceProbeReport {
            drive_motors: [
                has(hardware.try_get_dc_motor(DRIVETRAIN_FRONT_LEFT_NAME)),
                has(hardware.try_get_dc_motor(DRIVETRAIN_FRONT_RIGHT_NAME)),
                has(hardware.try_get_dc_motor(DRIVETRAIN_BACK_LEFT_NAME)),
                has(hardware.try_get_dc_motor(DRIVETRAIN_BACK_RIGHT_NAME)),
            ],
            dead_wheels: [
                has(hardware.try_get_dc_motor(DEAD_WHEEL_PAR0_NAME)),
                has(hardware.try_get_dc_motor(DEAD_WHEEL_PAR1_NAME)),
                has(hardware.try_get_dc_motor(DEAD_WHEEL_PERP_NAME)),
            ],
        };
        let report = HardwareProbeReport {
            drive_motors: devices.all_drive_motors(),
            up_camera: has(hardware.try_get_webcam(UP_CAMERA_NAME)),
            front_camera: has(hardware.try_get_webcam(FRONT_CAMERA_NAME)),
            imu: has(hardware.try_get_imu(IMU_NAME)),
            flywheel_left: has(hardware.try_get_dc_motor(FLYWHEEL_LEFT_MOTOR_NAME)),
            flywheel_right: has(hardware.try_get_dc_motor(FLYWHEEL_RIGHT_MOTOR_NAME)),
            intake_motor: has(hardware.try_get_dc_motor(INTAKE_MOTOR_NAME)),
            loader_servo: has(hardware.try_get_servo(LOADER_SERVO_NAME)),
        };
        (report, devices)
    }
}

fn has(result: Result<bool, HardwareAccessError>) -> bool {
    result.unwrap_or(false)
}

/// Motor operations owned by [`IntakeJamGuard`]. `None` current represents a
/// missing motor or a failed SDK current read and is interpreted as zero amps.
pub trait Intake {
    fn current_amps(&mut self) -> Option<f64>;
    fn spin_up(&mut self, speed: f64);
    fn stop(&mut self, break_motor: bool);
}

#[derive(Debug, Clone, PartialEq)]
pub struct IntakeState {
    pub current_amps: Option<f64>,
    pub commanded_power: f64,
    pub break_motor: bool,
    pub spin_up_calls: Vec<f64>,
    pub stop_calls: usize,
}

impl Default for IntakeState {
    fn default() -> Self {
        Self {
            current_amps: None,
            commanded_power: 0.0,
            break_motor: false,
            spin_up_calls: Vec::new(),
            stop_calls: 0,
        }
    }
}

impl Intake for IntakeState {
    fn current_amps(&mut self) -> Option<f64> {
        self.current_amps
    }

    fn spin_up(&mut self, speed: f64) {
        self.commanded_power = speed;
        self.spin_up_calls.push(speed);
    }

    fn stop(&mut self, break_motor: bool) {
        self.commanded_power = 0.0;
        self.break_motor = break_motor;
        self.stop_calls += 1;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntakeJamState {
    Normal,
    Coughing,
    Jammed,
}

#[derive(Debug, Clone)]
pub struct IntakeJamGuard<I: Intake, S: BlackBoxEventSink = NoopBlackBox> {
    intake: I,
    black_box: S,
    state: IntakeJamState,
    jam_since_nanos: i64,
    cough_until_nanos: i64,
    coughs_this_jam: i32,
}

impl<I: Intake> IntakeJamGuard<I, NoopBlackBox> {
    pub fn new(intake: I) -> Self {
        Self::with_black_box(intake, NoopBlackBox)
    }
}

impl<I: Intake, S: BlackBoxEventSink> IntakeJamGuard<I, S> {
    pub fn with_black_box(intake: I, black_box: S) -> Self {
        Self {
            intake,
            black_box,
            state: IntakeJamState::Normal,
            jam_since_nanos: 0,
            cough_until_nanos: 0,
            coughs_this_jam: 0,
        }
    }

    pub fn state(&self) -> IntakeJamState {
        self.state
    }

    pub fn intake(&self) -> &I {
        &self.intake
    }

    pub fn intake_mut(&mut self) -> &mut I {
        &mut self.intake
    }

    pub fn black_box(&self) -> &S {
        &self.black_box
    }

    pub fn update(&mut self, spinning: bool) -> IntakeJamState {
        self.update_at(spinning, monotonic_nanos())
    }

    pub fn update_at(&mut self, spinning: bool, now_nanos: i64) -> IntakeJamState {
        let current_a = self.intake.current_amps().unwrap_or(0.0);
        match self.state {
            IntakeJamState::Normal => {
                if !spinning {
                    self.jam_since_nanos = 0;
                    self.coughs_this_jam = 0;
                    self.intake.spin_up(0.0);
                    return IntakeJamState::Normal;
                }
                self.intake.spin_up(1.0);
                if current_a >= INTAKE_JAM_CURRENT_A {
                    if self.jam_since_nanos == 0 {
                        self.jam_since_nanos = now_nanos;
                    }
                    if (now_nanos.wrapping_sub(self.jam_since_nanos) / 1_000_000) as f64
                        >= INTAKE_JAM_SUSTAIN_MS
                    {
                        self.coughs_this_jam += 1;
                        self.black_box.event(BlackBoxEvent::new(
                            "intake_jam_cough",
                            vec![
                                ("currentA", BlackBoxValue::Float(current_a)),
                                ("cough", BlackBoxValue::Integer(self.coughs_this_jam as i64)),
                            ],
                        ));
                        if self.coughs_this_jam >= INTAKE_MAX_COUGHS_PER_JAM {
                            self.state = IntakeJamState::Jammed;
                            self.intake.stop(true);
                        } else {
                            self.state = IntakeJamState::Coughing;
                            self.cough_until_nanos = now_nanos.wrapping_add(INTAKE_COUGH_NANOS);
                            self.intake.spin_up(-0.6);
                        }
                    }
                } else {
                    self.jam_since_nanos = 0;
                }
            }
            IntakeJamState::Coughing => {
                if now_nanos >= self.cough_until_nanos {
                    self.state = IntakeJamState::Normal;
                    self.jam_since_nanos = 0;
                    self.intake.spin_up(1.0);
                }
            }
            IntakeJamState::Jammed => {
                self.intake.stop(true);
                if !spinning {
                    self.state = IntakeJamState::Normal;
                    self.jam_since_nanos = 0;
                    self.coughs_this_jam = 0;
                }
            }
        }
        self.state
    }
}

fn monotonic_nanos() -> i64 {
    static START: OnceLock<Instant> = OnceLock::new();
    let nanos = START.get_or_init(Instant::now).elapsed().as_nanos();
    i64::try_from(nanos).unwrap_or(i64::MAX)
}

/// Fallible IMU input. `None` covers both absent hardware and read failures.
pub trait TiltInput {
    fn pitch_roll_degrees(&mut self) -> Option<(f64, f64)>;
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TiltState {
    pub pitch_roll_degrees: Option<(f64, f64)>,
}

impl TiltInput for TiltState {
    fn pitch_roll_degrees(&mut self) -> Option<(f64, f64)> {
        self.pitch_roll_degrees
    }
}

#[derive(Debug, Clone)]
pub struct TiltGuard<I: TiltInput> {
    imu: Option<I>,
}

impl<I: TiltInput> TiltGuard<I> {
    pub fn new(imu: Option<I>) -> Self {
        Self { imu }
    }

    pub fn tilt_deg(&mut self) -> f64 {
        let Some(imu) = self.imu.as_mut() else {
            return 0.0;
        };
        let Some((pitch, roll)) = imu.pitch_roll_degrees() else {
            return 0.0;
        };
        kotlin_max(pitch.abs(), roll.abs())
    }

    pub fn is_tipping(&mut self) -> bool {
        TILT_GUARD_ENABLED && self.tilt_deg() > TILT_GUARD_DEG
    }
}

fn kotlin_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(names: &[&str]) -> BTreeSet<String> {
        names.iter().map(|name| (*name).to_owned()).collect()
    }

    fn complete_hardware() -> HardwareConfigurationState {
        HardwareConfigurationState {
            dc_motors: names(&[
                DRIVETRAIN_FRONT_LEFT_NAME,
                DRIVETRAIN_FRONT_RIGHT_NAME,
                DRIVETRAIN_BACK_LEFT_NAME,
                DRIVETRAIN_BACK_RIGHT_NAME,
                FLYWHEEL_LEFT_MOTOR_NAME,
                FLYWHEEL_RIGHT_MOTOR_NAME,
                INTAKE_MOTOR_NAME,
            ]),
            webcams: names(&[UP_CAMERA_NAME, FRONT_CAMERA_NAME]),
            imus: names(&[IMU_NAME]),
            servos: names(&[LOADER_SERVO_NAME]),
        }
    }

    #[test]
    fn hardware_probe_reports_full_autonomy_and_logs_the_same_fields() {
        let mut hardware = complete_hardware();
        let report = HardwareProbe::probe(&mut hardware);
        assert!(report.drive_motors);
        assert!(report.vision());
        assert!(report.shooter());
        assert!(report.any_flywheel());
        assert!(report.full_autonomy());
        assert!(report.missing_list().is_empty());

        let mut events = Vec::new();
        report.log_to_black_box(&mut events);
        assert_eq!(events.len(), 1);
        assert_eq!(events[0].name, "hardware_probe");
        assert_eq!(events[0].fields.len(), 9);
        assert_eq!(
            events[0].fields[8],
            ("fullAutonomy".to_owned(), BlackBoxValue::Bool(true))
        );
    }

    #[test]
    fn per_device_probe_distinguishes_partial_drive_and_dead_wheel_configs() {
        let mut hardware = complete_hardware();
        hardware.dc_motors.extend(names(&[
            DEAD_WHEEL_PAR0_NAME,
            DEAD_WHEEL_PAR1_NAME,
            DEAD_WHEEL_PERP_NAME,
        ]));
        hardware.dc_motors.remove(DRIVETRAIN_FRONT_RIGHT_NAME);
        hardware.dc_motors.remove(DEAD_WHEEL_PAR1_NAME);

        let (summary, devices) = HardwareProbe::probe_with_devices(&mut hardware);
        assert_eq!(devices.drive_motors, [true, false, true, true]);
        assert_eq!(devices.dead_wheels, [true, false, true]);
        assert!(!summary.drive_motors);
        assert!(summary.flywheel_left);
        assert!(summary.flywheel_right);
        assert!(summary.intake_motor);
    }

    #[test]
    fn missing_devices_degrade_gracefully_and_are_listed_in_order() {
        let mut hardware = complete_hardware();
        hardware.webcams.remove(FRONT_CAMERA_NAME);
        hardware.dc_motors.remove(FLYWHEEL_RIGHT_MOTOR_NAME);
        hardware.servos.clear();
        let report = HardwareProbe::probe(&mut hardware);
        assert!(!report.vision());
        assert!(!report.shooter());
        assert!(report.any_flywheel());
        assert!(!report.full_autonomy());
        assert_eq!(
            report.missing_list(),
            vec!["FRONT camera", "flywheelright motor", "loader servo"]
        );
    }

    #[test]
    fn sustained_current_coughs_then_gives_up_after_three_attempts() {
        let intake = IntakeState {
            current_amps: Some(4.0),
            ..IntakeState::default()
        };
        let mut guard = IntakeJamGuard::with_black_box(intake, Vec::new());
        let start = 1_000_000_000;
        assert_eq!(guard.update_at(true, start), IntakeJamState::Normal);
        assert_eq!(
            guard.update_at(true, start + 299_000_000),
            IntakeJamState::Normal
        );
        assert_eq!(
            guard.update_at(true, start + 300_000_000),
            IntakeJamState::Coughing
        );
        assert_eq!(guard.intake().commanded_power, -0.6);
        assert_eq!(guard.black_box().len(), 1);
        assert_eq!(guard.black_box()[0].name, "intake_jam_cough");

        let mut now = start + 300_000_000;
        for expected_cough in 2..=3 {
            now += INTAKE_COUGH_NANOS;
            assert_eq!(guard.update_at(true, now), IntakeJamState::Normal);
            assert_eq!(guard.intake().commanded_power, 1.0);
            now += 1;
            assert_eq!(guard.update_at(true, now), IntakeJamState::Normal);
            now += 300_000_000;
            let expected_state = if expected_cough == 3 {
                IntakeJamState::Jammed
            } else {
                IntakeJamState::Coughing
            };
            assert_eq!(guard.update_at(true, now), expected_state);
        }
        assert_eq!(guard.black_box().len(), 3);
        assert_eq!(guard.intake().commanded_power, 0.0);
        assert!(guard.intake().break_motor);

        assert_eq!(guard.update_at(false, now + 1), IntakeJamState::Normal);
        assert_eq!(guard.update_at(false, now + 2), IntakeJamState::Normal);
        assert_eq!(guard.intake().commanded_power, 0.0);
    }

    #[test]
    fn low_or_unavailable_current_resets_the_sustain_interval() {
        let intake = IntakeState {
            current_amps: Some(4.0),
            ..IntakeState::default()
        };
        let mut guard = IntakeJamGuard::new(intake);
        let start = 1_000_000_000;
        guard.update_at(true, start);
        guard.intake_mut().current_amps = None;
        guard.update_at(true, start + 299_000_000);
        guard.intake_mut().current_amps = Some(4.0);
        assert_eq!(
            guard.update_at(true, start + 300_000_000),
            IntakeJamState::Normal
        );
        assert_eq!(
            guard.update_at(true, start + 600_000_000),
            IntakeJamState::Coughing
        );
    }

    #[test]
    fn cough_ownership_is_preserved_even_when_request_clears() {
        let intake = IntakeState {
            current_amps: Some(4.0),
            ..IntakeState::default()
        };
        let mut guard = IntakeJamGuard::new(intake);
        let start = 1_000_000_000;
        guard.update_at(true, start);
        guard.update_at(true, start + 300_000_000);
        assert_eq!(
            guard.update_at(false, start + 301_000_000),
            IntakeJamState::Coughing
        );
        assert_eq!(guard.intake().commanded_power, -0.6);
        assert_eq!(
            guard.update_at(false, start + 750_000_000),
            IntakeJamState::Normal
        );
        assert_eq!(guard.intake().commanded_power, 1.0);
        assert_eq!(
            guard.update_at(false, start + 751_000_000),
            IntakeJamState::Normal
        );
        assert_eq!(guard.intake().commanded_power, 0.0);
    }

    #[test]
    fn tilt_is_available_while_cutoff_is_disabled() {
        let mut guard = TiltGuard::new(Some(TiltState {
            pitch_roll_degrees: Some((-35.0, 10.0)),
        }));
        assert_eq!(guard.tilt_deg(), 35.0);
        assert!(!guard.is_tipping());

        let mut missing = TiltGuard::<TiltState>::new(None);
        assert_eq!(missing.tilt_deg(), 0.0);
        let mut failed = TiltGuard::new(Some(TiltState::default()));
        assert_eq!(failed.tilt_deg(), 0.0);
    }
}
