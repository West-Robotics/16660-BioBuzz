//! Platform-neutral drivetrain, intake, flywheel, loader, and shot detection.
//!
//! [`MotorState`] is the hardware boundary: adapters apply its command to a
//! `DcMotorEx` and refresh encoder/current readings. No control law is left to
//! the adapter. All time-dependent algorithms also accept explicit timestamps.

use std::f64::consts::PI;

use crate::blackbox::{self, BlackBox, JsonValue};
use crate::driveconfig;
use crate::drivetrain_spec;
use crate::globals::{
    DRIVE_MOTOR_ENCODER_CPR, DRIVE_MOTOR_MAX_RPM, DRIVETRAIN_BACK_LEFT, DRIVETRAIN_BACK_RIGHT,
    DRIVETRAIN_FRONT_LEFT, DRIVETRAIN_FRONT_RIGHT, FLYWHEEL_LEFT_MOTOR, FLYWHEEL_LEFT_REVERSED,
    FLYWHEEL_MOTOR_ENCODER_CPR, FLYWHEEL_MOTOR_MAX_RPM, FLYWHEEL_PRIME_RPM, FLYWHEEL_RIGHT_MOTOR,
    FLYWHEEL_RIGHT_REVERSED, FLYWHEEL_SPEED_TOLERANCE_RPM, FLYWHEEL_SPINUP_SEC,
    FLYWHEEL_STALL_CURRENT_A, FLYWHEEL_STALL_MAX_RPM, FLYWHEEL_STALL_MIN_COMMAND_RPM,
    FLYWHEEL_STALL_SUSTAIN_MS, FLYWHEEL_STALL_TARGET_DELTA_RPM, INTAKE_MOTOR,
    INTAKE_MOTOR_ENCODER_CPR, INTAKE_MOTOR_MAX_RPM, LOADER_RETRACT_MS, LOADER_RETRACT_POWER,
    LOADER_STOP_POWER, LOADER_STROKE_MS, LOADER_STROKE_POWER, PICKUP_BUMP_MAX_MS,
    PICKUP_BUMP_MIN_MS, PICKUP_CURRENT_BUMP_A, SHOT_DETECT_WINDOW_MS, SHOT_DIP_THRESHOLD_RPM,
};

pub const POSITION_KP: f64 = 8.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorDirection {
    Forward,
    Reverse,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZeroPowerBehavior {
    Brake,
    Float,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocityConstants {
    pub k_v: f64,
    pub k_p: f64,
    pub k_i: f64,
    pub k_s: f64,
}

impl VelocityConstants {
    pub fn yellow_jacket(max_rpm: f64) -> Self {
        let k_v = 1.0 / max_rpm;
        Self {
            k_v,
            k_p: k_v,
            k_i: 0.0,
            k_s: 0.03,
        }
    }

    pub fn power(&self, setpoint_rpm: f64, measured_rpm: f64) -> f64 {
        let static_sign = if setpoint_rpm == 0.0 {
            0.0
        } else {
            setpoint_rpm.signum()
        };
        coerce_in(
            self.k_v * setpoint_rpm
                + self.k_p * (setpoint_rpm - measured_rpm)
                + self.k_s * static_sign,
            -1.0,
            1.0,
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionConstants {
    pub k_p: f64,
    pub k_d: f64,
    pub k_v: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MotorCommand {
    None,
    VelocityRpm(f64),
    PositionRad(f64),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MotorReadError {
    pub message: String,
}

impl MotorReadError {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

/// Complete SDK-independent motor configuration, command, and latest sensors.
/// `Err` readings model SDK exceptions without requiring a Java exception type.
#[derive(Debug, Clone, PartialEq)]
pub struct MotorState {
    pub name: String,
    pub angle_per_count_rad: f64,
    pub max_rpm: f64,
    pub direction: MotorDirection,
    pub zero_power_behavior: ZeroPowerBehavior,
    pub velocity_constants: VelocityConstants,
    pub position_constants: PositionConstants,
    pub encoder_position_rad: f64,
    pub encoder_velocity_rpm: Result<f64, MotorReadError>,
    pub current_amps: Result<f64, MotorReadError>,
    pub command: MotorCommand,
}

impl MotorState {
    pub fn yellow_jacket(
        name: impl Into<String>,
        max_rpm: f64,
        encoder_cpr: f64,
        direction: MotorDirection,
        zero_power_behavior: ZeroPowerBehavior,
    ) -> Self {
        let velocity_k_v = 1.0 / max_rpm;
        Self {
            name: name.into(),
            angle_per_count_rad: 2.0 * PI / encoder_cpr,
            max_rpm,
            direction,
            zero_power_behavior,
            velocity_constants: VelocityConstants::yellow_jacket(max_rpm),
            position_constants: PositionConstants {
                k_p: POSITION_KP,
                k_d: 0.0,
                k_v: velocity_k_v,
            },
            encoder_position_rad: 0.0,
            encoder_velocity_rpm: Ok(0.0),
            current_amps: Ok(0.0),
            command: MotorCommand::None,
        }
    }

    pub fn set_velocity_setpoint(&mut self, rpm: f64) {
        self.command = MotorCommand::VelocityRpm(rpm);
    }

    pub fn set_position_setpoint(&mut self, radians: f64) {
        self.command = MotorCommand::PositionRad(radians);
    }

    pub fn rpm_or_zero(&self) -> f64 {
        self.encoder_velocity_rpm.as_ref().copied().unwrap_or(0.0)
    }

    pub fn current_or_zero(&self) -> f64 {
        self.current_amps.as_ref().copied().unwrap_or(0.0)
    }

    pub fn current_or_none(&self) -> Option<f64> {
        self.current_amps.as_ref().copied().ok()
    }
}

/// Kotlin `coerceIn` propagates NaN, unlike Rust's `clamp`.
fn coerce_in(value: f64, minimum: f64, maximum: f64) -> f64 {
    if value < minimum {
        minimum
    } else if value > maximum {
        maximum
    } else {
        value
    }
}

fn monotonic_nanos() -> i64 {
    blackbox::monotonic_nanos()
}

#[derive(Debug, Clone, PartialEq)]
pub struct Drivetrain {
    pub front_left: MotorState,
    pub front_right: MotorState,
    pub back_left: MotorState,
    pub back_right: MotorState,
}

impl Default for Drivetrain {
    fn default() -> Self {
        Self::new()
    }
}

impl Drivetrain {
    pub fn new() -> Self {
        Self {
            front_left: drive_motor(DRIVETRAIN_FRONT_LEFT, driveconfig::FL_REVERSED),
            front_right: drive_motor(DRIVETRAIN_FRONT_RIGHT, driveconfig::FR_REVERSED),
            back_left: drive_motor(DRIVETRAIN_BACK_LEFT, driveconfig::BL_REVERSED),
            back_right: drive_motor(DRIVETRAIN_BACK_RIGHT, driveconfig::BR_REVERSED),
        }
    }

    pub fn cm_to_ticks(cm: f64) -> i32 {
        drivetrain_spec::cm_to_wheel_ticks(cm)
    }

    pub fn cm_to_rad(cm: f64) -> f64 {
        drivetrain_spec::cm_to_wheel_rad(cm)
    }

    fn move_by(&mut self, d_fl: f64, d_fr: f64, d_bl: f64, d_br: f64) {
        self.front_left
            .set_position_setpoint(self.front_left.encoder_position_rad + d_fl);
        self.front_right
            .set_position_setpoint(self.front_right.encoder_position_rad + d_fr);
        self.back_left
            .set_position_setpoint(self.back_left.encoder_position_rad + d_bl);
        self.back_right
            .set_position_setpoint(self.back_right.encoder_position_rad + d_br);
    }

    pub fn drive_forward(&mut self, cm: f64, speed: f64) {
        let radians = Self::cm_to_rad(cm);
        self.set_speed(speed);
        self.move_by(radians, radians, radians, radians);
    }

    pub fn drive_forward_default(&mut self, cm: f64) {
        self.drive_forward(cm, 1.0);
    }

    pub fn drive_backward(&mut self, cm: f64, speed: f64) {
        self.drive_forward(-cm, speed);
    }

    pub fn drive_backward_default(&mut self, cm: f64) {
        self.drive_backward(cm, 1.0);
    }

    pub fn drive_right(&mut self, cm: f64, speed: f64) {
        let radians = Self::cm_to_rad(cm * 2.0_f64.sqrt());
        self.set_speed(speed);
        self.move_by(radians, -radians, -radians, radians);
    }

    pub fn drive_right_default(&mut self, cm: f64) {
        self.drive_right(cm, 1.0);
    }

    pub fn drive_left(&mut self, cm: f64, speed: f64) {
        let radians = Self::cm_to_rad(cm * 2.0_f64.sqrt());
        self.set_speed(speed);
        self.move_by(-radians, radians, radians, -radians);
    }

    pub fn drive_left_default(&mut self, cm: f64) {
        self.drive_left(cm, 1.0);
    }

    pub fn turn(&mut self, degrees: f64, speed: f64) {
        let wheel_radians = drivetrain_spec::turn_to_wheel_rad(degrees);
        self.set_speed(speed);
        self.move_by(wheel_radians, -wheel_radians, wheel_radians, -wheel_radians);
    }

    pub fn turn_default(&mut self, degrees: f64) {
        self.turn(degrees, 1.0);
    }

    pub fn drive_at_angle(&mut self, cm: f64, degrees: f64, speed: f64) {
        let angle = degrees * PI / 180.0;
        let forward = cm * angle.cos();
        let strafe = cm * angle.sin();
        let strafe_multiplier = 2.0_f64.sqrt();
        let fl = forward + strafe * strafe_multiplier;
        let fr = forward - strafe * strafe_multiplier;
        let bl = forward - strafe * strafe_multiplier;
        let br = forward + strafe * strafe_multiplier;
        self.set_speed(speed);
        self.move_by(
            Self::cm_to_rad(fl),
            Self::cm_to_rad(fr),
            Self::cm_to_rad(bl),
            Self::cm_to_rad(br),
        );
    }

    pub fn drive_at_angle_default(&mut self, cm: f64, degrees: f64) {
        self.drive_at_angle(cm, degrees, 1.0);
    }

    pub fn drive_tele_op(&mut self, forward: f64, strafe: f64, turn: f64) {
        let wheels = driveconfig::mix(forward, strafe, turn);
        self.front_left
            .set_velocity_setpoint(wheels[0] * DRIVE_MOTOR_MAX_RPM);
        self.front_right
            .set_velocity_setpoint(wheels[1] * DRIVE_MOTOR_MAX_RPM);
        self.back_left
            .set_velocity_setpoint(wheels[2] * DRIVE_MOTOR_MAX_RPM);
        self.back_right
            .set_velocity_setpoint(wheels[3] * DRIVE_MOTOR_MAX_RPM);
    }

    pub fn set_speed(&mut self, speed: f64) {
        let k_p = POSITION_KP * coerce_in(speed, 0.0, 1.0);
        self.front_left.position_constants.k_p = k_p;
        self.front_right.position_constants.k_p = k_p;
        self.back_left.position_constants.k_p = k_p;
        self.back_right.position_constants.k_p = k_p;
    }

    pub fn set_speed_default(&mut self) {
        self.set_speed(1.0);
    }

    pub fn flush_motors(&mut self, no_cap_speed: bool) {
        if no_cap_speed {
            self.front_left.set_velocity_setpoint(0.0);
            self.front_right.set_velocity_setpoint(0.0);
            self.back_left.set_velocity_setpoint(0.0);
            self.back_right.set_velocity_setpoint(0.0);
        }
    }

    pub fn flush_motors_default(&mut self) {
        self.flush_motors(true);
    }
}

fn drive_motor(name: &str, reversed: bool) -> MotorState {
    MotorState::yellow_jacket(
        name,
        DRIVE_MOTOR_MAX_RPM,
        DRIVE_MOTOR_ENCODER_CPR,
        if reversed {
            MotorDirection::Reverse
        } else {
            MotorDirection::Forward
        },
        ZeroPowerBehavior::Brake,
    )
}

#[derive(Debug, Clone, PartialEq)]
pub struct Intake {
    pub intake_motor: Option<MotorState>,
    has_motor: bool,
}

impl Intake {
    pub fn new(has_motor: bool) -> Self {
        Self {
            intake_motor: has_motor.then(|| {
                MotorState::yellow_jacket(
                    INTAKE_MOTOR,
                    INTAKE_MOTOR_MAX_RPM,
                    INTAKE_MOTOR_ENCODER_CPR,
                    MotorDirection::Forward,
                    ZeroPowerBehavior::Float,
                )
            }),
            has_motor,
        }
    }

    pub fn available(&self) -> bool {
        self.has_motor
    }

    pub fn spin_up(&mut self, speed: f64) {
        let velocity = coerce_in(speed, -1.0, 1.0) * INTAKE_MOTOR_MAX_RPM;
        if let Some(motor) = self.intake_motor.as_mut() {
            motor.set_velocity_setpoint(velocity);
        }
    }

    pub fn spin_up_default(&mut self) {
        self.spin_up(1.0);
    }

    pub fn stop(&mut self, break_motor: bool) {
        if let Some(motor) = self.intake_motor.as_mut() {
            motor.zero_power_behavior = if break_motor {
                ZeroPowerBehavior::Brake
            } else {
                ZeroPowerBehavior::Float
            };
            motor.set_velocity_setpoint(0.0);
        }
    }

    pub fn stop_default(&mut self) {
        self.stop(false);
    }

    /// Missing and unreadable current both produce zero, as in the Kotlin getter.
    pub fn current_amps(&self) -> f64 {
        self.intake_motor
            .as_ref()
            .map(MotorState::current_or_zero)
            .unwrap_or(0.0)
    }
}

impl Default for Intake {
    fn default() -> Self {
        Self::new(true)
    }
}

impl crate::hardware::Intake for Intake {
    fn current_amps(&mut self) -> Option<f64> {
        Some(Intake::current_amps(self))
    }

    fn spin_up(&mut self, speed: f64) {
        Intake::spin_up(self, speed);
    }

    fn stop(&mut self, break_motor: bool) {
        Intake::stop(self, break_motor);
    }
}

/// Current-bump pickup confirmation; sustained high current is left to the jam guard.
#[derive(Debug, Clone, PartialEq)]
pub struct PickupCurrentSensor {
    baseline_amps: f64,
    high_since_nanos: i64,
}

impl PickupCurrentSensor {
    pub fn new() -> Self {
        Self {
            baseline_amps: 0.5,
            high_since_nanos: 0,
        }
    }

    pub fn baseline_amps(&self) -> f64 {
        self.baseline_amps
    }

    pub fn update(&mut self, spinning: bool, intake: &Intake) -> bool {
        self.update_at(spinning, intake, monotonic_nanos())
    }

    pub fn update_at(&mut self, spinning: bool, intake: &Intake, now_nanos: i64) -> bool {
        self.update_reading_at(
            spinning,
            intake.available(),
            intake.current_amps(),
            now_nanos,
        )
    }

    pub fn update_reading_at(
        &mut self,
        spinning: bool,
        available: bool,
        current_amps: f64,
        now_nanos: i64,
    ) -> bool {
        if !spinning || !available {
            self.high_since_nanos = 0;
            return false;
        }
        if current_amps >= self.baseline_amps + PICKUP_CURRENT_BUMP_A {
            if self.high_since_nanos == 0 {
                self.high_since_nanos = now_nanos;
            }
            false
        } else {
            self.baseline_amps += 0.05 * (current_amps - self.baseline_amps);
            if self.high_since_nanos == 0 {
                return false;
            }
            let bump_ms = now_nanos.wrapping_sub(self.high_since_nanos) as f64 / 1e6;
            self.high_since_nanos = 0;
            (PICKUP_BUMP_MIN_MS..=PICKUP_BUMP_MAX_MS).contains(&bump_ms)
        }
    }
}

impl Default for PickupCurrentSensor {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlywheelStallState {
    Idle,
    SpinningUp,
    Running,
    Stalled,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlywheelStallGuard {
    spinup_grace_nanos: i64,
    stall_sustain_nanos: i64,
    state: FlywheelStallState,
    target_rpm: f64,
    command_started_nanos: Option<i64>,
    stall_since_nanos: Option<i64>,
}

impl FlywheelStallGuard {
    pub fn new() -> Self {
        Self::with_timing(
            (FLYWHEEL_SPINUP_SEC * 1e9) as i64,
            (FLYWHEEL_STALL_SUSTAIN_MS * 1e6) as i64,
        )
    }

    pub fn with_timing(spinup_grace_nanos: i64, stall_sustain_nanos: i64) -> Self {
        Self {
            spinup_grace_nanos,
            stall_sustain_nanos,
            state: FlywheelStallState::Idle,
            target_rpm: 0.0,
            command_started_nanos: None,
            stall_since_nanos: None,
        }
    }

    pub fn state(&self) -> FlywheelStallState {
        self.state
    }

    pub fn reset(&mut self) {
        self.state = FlywheelStallState::Idle;
        self.target_rpm = 0.0;
        self.command_started_nanos = None;
        self.stall_since_nanos = None;
    }

    pub fn update(
        &mut self,
        commanded_rpm: f64,
        measured_rpm: f64,
        current_amps: Option<f64>,
        now_nanos: i64,
    ) -> FlywheelStallState {
        if self.state == FlywheelStallState::Stalled {
            return self.state;
        }
        if commanded_rpm < FLYWHEEL_STALL_MIN_COMMAND_RPM {
            self.reset();
            return self.state;
        }
        let stalled_now = measured_rpm.abs() <= FLYWHEEL_STALL_MAX_RPM
            && current_amps.is_none_or(|current| current >= FLYWHEEL_STALL_CURRENT_A);
        if self.state == FlywheelStallState::Idle
            || ((commanded_rpm - self.target_rpm).abs() >= FLYWHEEL_STALL_TARGET_DELTA_RPM
                && !stalled_now)
        {
            self.state = FlywheelStallState::SpinningUp;
            self.target_rpm = commanded_rpm;
            self.command_started_nanos = Some(now_nanos);
            self.stall_since_nanos = None;
        }

        if !stalled_now {
            self.stall_since_nanos = None;
            if self.state == FlywheelStallState::SpinningUp
                && now_nanos.wrapping_sub(
                    self.command_started_nanos
                        .expect("spinning command has a start timestamp"),
                ) >= self.spinup_grace_nanos
            {
                self.state = FlywheelStallState::Running;
            }
            return self.state;
        }

        let command_started = self
            .command_started_nanos
            .expect("active command has a start timestamp");
        if self.state == FlywheelStallState::SpinningUp
            && now_nanos.wrapping_sub(command_started) < self.spinup_grace_nanos
        {
            return self.state;
        }
        self.state = FlywheelStallState::Running;
        if let Some(stall_since) = self.stall_since_nanos {
            if now_nanos.wrapping_sub(stall_since) >= self.stall_sustain_nanos {
                self.state = FlywheelStallState::Stalled;
            }
        } else {
            self.stall_since_nanos = Some(now_nanos);
        }
        self.state
    }
}

impl Default for FlywheelStallGuard {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlyWheel {
    pub fly_wheel_left: Option<MotorState>,
    pub fly_wheel_right: Option<MotorState>,
    left_stall_guard: FlywheelStallGuard,
    right_stall_guard: FlywheelStallGuard,
    left_target_rpm: f64,
    right_target_rpm: f64,
}

impl FlyWheel {
    pub fn new(has_left: bool, has_right: bool) -> Self {
        Self::with_guards(
            has_left,
            has_right,
            FlywheelStallGuard::new(),
            FlywheelStallGuard::new(),
        )
    }

    pub fn with_guards(
        has_left: bool,
        has_right: bool,
        left_stall_guard: FlywheelStallGuard,
        right_stall_guard: FlywheelStallGuard,
    ) -> Self {
        Self {
            fly_wheel_left: has_left
                .then(|| flywheel_motor(FLYWHEEL_LEFT_MOTOR, FLYWHEEL_LEFT_REVERSED)),
            fly_wheel_right: has_right
                .then(|| flywheel_motor(FLYWHEEL_RIGHT_MOTOR, FLYWHEEL_RIGHT_REVERSED)),
            left_stall_guard,
            right_stall_guard,
            left_target_rpm: 0.0,
            right_target_rpm: 0.0,
        }
    }

    pub fn any_motor(&self) -> bool {
        self.fly_wheel_left.is_some() || self.fly_wheel_right.is_some()
    }

    pub fn left_target_rpm(&self) -> f64 {
        self.left_target_rpm
    }

    pub fn right_target_rpm(&self) -> f64 {
        self.right_target_rpm
    }

    pub fn stalled(&self) -> bool {
        self.left_stall_guard.state() == FlywheelStallState::Stalled
            || self.right_stall_guard.state() == FlywheelStallState::Stalled
    }

    pub fn stall_side(&self) -> &'static str {
        match (
            self.left_stall_guard.state() == FlywheelStallState::Stalled,
            self.right_stall_guard.state() == FlywheelStallState::Stalled,
        ) {
            (true, true) => "LEFT+RIGHT",
            (true, false) => "LEFT",
            (false, true) => "RIGHT",
            (false, false) => "NONE",
        }
    }

    pub fn spin_to_rpm(&mut self, rpm: f64) {
        if self.stalled() {
            self.stop_hardware(false);
            return;
        }
        let target = coerce_in(rpm, 0.0, FLYWHEEL_MOTOR_MAX_RPM);
        self.left_target_rpm = if self.fly_wheel_left.is_some() {
            target
        } else {
            0.0
        };
        self.right_target_rpm = if self.fly_wheel_right.is_some() {
            target
        } else {
            0.0
        };
        if let Some(motor) = self.fly_wheel_left.as_mut() {
            motor.set_velocity_setpoint(target);
        }
        if let Some(motor) = self.fly_wheel_right.as_mut() {
            motor.set_velocity_setpoint(target);
        }
    }

    pub fn spin_one_wheel_to_rpm(&mut self, left: bool, rpm: f64) {
        if self.stalled() {
            self.stop_hardware(false);
            return;
        }
        let target = coerce_in(rpm, 0.0, FLYWHEEL_MOTOR_MAX_RPM);
        self.left_target_rpm = if left && self.fly_wheel_left.is_some() {
            target
        } else {
            0.0
        };
        self.right_target_rpm = if !left && self.fly_wheel_right.is_some() {
            target
        } else {
            0.0
        };
        if left {
            if let Some(motor) = self.fly_wheel_left.as_mut() {
                motor.set_velocity_setpoint(target);
            }
            if let Some(motor) = self.fly_wheel_right.as_mut() {
                motor.set_velocity_setpoint(0.0);
            }
        } else {
            if let Some(motor) = self.fly_wheel_left.as_mut() {
                motor.set_velocity_setpoint(0.0);
            }
            if let Some(motor) = self.fly_wheel_right.as_mut() {
                motor.set_velocity_setpoint(target);
            }
        }
    }

    pub fn spin_up(&mut self, speed: f64) {
        self.spin_to_rpm(coerce_in(speed, -1.0, 1.0) * FLYWHEEL_MOTOR_MAX_RPM);
    }

    pub fn spin_up_default(&mut self) {
        self.spin_up(1.0);
    }

    pub fn prime(&mut self) {
        self.spin_to_rpm(FLYWHEEL_PRIME_RPM);
    }

    pub fn stop(&mut self, break_motor: bool) {
        if !self.stalled() {
            self.left_target_rpm = 0.0;
            self.right_target_rpm = 0.0;
            self.left_stall_guard.reset();
            self.right_stall_guard.reset();
        }
        self.stop_hardware(break_motor);
    }

    pub fn stop_default(&mut self) {
        self.stop(false);
    }

    fn stop_hardware(&mut self, break_motor: bool) {
        let behavior = if break_motor {
            ZeroPowerBehavior::Brake
        } else {
            ZeroPowerBehavior::Float
        };
        if let Some(motor) = self.fly_wheel_left.as_mut() {
            motor.zero_power_behavior = behavior;
            motor.set_velocity_setpoint(0.0);
        }
        if let Some(motor) = self.fly_wheel_right.as_mut() {
            motor.zero_power_behavior = behavior;
            motor.set_velocity_setpoint(0.0);
        }
    }

    fn rpm_of(motor: Option<&MotorState>) -> f64 {
        motor.map(MotorState::rpm_or_zero).unwrap_or(0.0)
    }

    fn current_of(motor: Option<&MotorState>) -> Option<f64> {
        motor.and_then(MotorState::current_or_none)
    }

    pub fn left_current_amps(&self) -> Option<f64> {
        Self::current_of(self.fly_wheel_left.as_ref())
    }

    pub fn right_current_amps(&self) -> Option<f64> {
        Self::current_of(self.fly_wheel_right.as_ref())
    }

    pub fn update(&mut self) {
        self.update_at_with_black_box(blackbox::global(), monotonic_nanos());
    }

    pub fn update_at(&mut self, now_nanos: i64) {
        self.update_at_with_black_box(blackbox::global(), now_nanos);
    }

    pub fn update_at_with_black_box(&mut self, black_box: &BlackBox, now_nanos: i64) {
        if self.stalled() {
            self.stop_hardware(false);
            return;
        }
        let left_was_stalled = self.left_stall_guard.state() == FlywheelStallState::Stalled;
        let right_was_stalled = self.right_stall_guard.state() == FlywheelStallState::Stalled;
        let left_state = self.left_stall_guard.update(
            self.left_target_rpm,
            Self::rpm_of(self.fly_wheel_left.as_ref()),
            Self::current_of(self.fly_wheel_left.as_ref()),
            now_nanos,
        );
        let right_state = self.right_stall_guard.update(
            self.right_target_rpm,
            Self::rpm_of(self.fly_wheel_right.as_ref()),
            Self::current_of(self.fly_wheel_right.as_ref()),
            now_nanos,
        );
        if left_state == FlywheelStallState::Stalled && !left_was_stalled {
            Self::log_stall(
                black_box,
                "LEFT",
                self.left_target_rpm,
                &self.fly_wheel_left,
            );
        }
        if right_state == FlywheelStallState::Stalled && !right_was_stalled {
            Self::log_stall(
                black_box,
                "RIGHT",
                self.right_target_rpm,
                &self.fly_wheel_right,
            );
        }
        if self.stalled() {
            self.stop_hardware(true);
        }
    }

    fn log_stall(black_box: &BlackBox, side: &str, target: f64, motor: &Option<MotorState>) {
        black_box.event(
            "flywheel_stalled",
            &[
                ("side", JsonValue::from(side)),
                ("targetRpm", JsonValue::F64(target)),
                ("measuredRpm", JsonValue::F64(Self::rpm_of(motor.as_ref()))),
                (
                    "currentA",
                    Self::current_of(motor.as_ref())
                        .map(JsonValue::F64)
                        .unwrap_or(JsonValue::Null),
                ),
            ],
        );
    }

    pub fn reset_stall(&mut self) {
        self.reset_stall_with_black_box(blackbox::global());
    }

    pub fn reset_stall_with_black_box(&mut self, black_box: &BlackBox) {
        self.left_target_rpm = 0.0;
        self.right_target_rpm = 0.0;
        self.left_stall_guard.reset();
        self.right_stall_guard.reset();
        self.stop_hardware(true);
        black_box.event("flywheel_stall_reset", &[]);
    }

    pub fn measured_left_rpm(&self) -> f64 {
        Self::rpm_of(self.fly_wheel_left.as_ref())
    }

    pub fn measured_right_rpm(&self) -> f64 {
        Self::rpm_of(self.fly_wheel_right.as_ref())
    }

    /// Averages only existing motors. An SDK read error is propagated so the
    /// shot detector can apply its original whole-reading fallback to zero.
    pub fn measured_average_rpm(&self) -> Result<f64, MotorReadError> {
        let mut sum = 0.0;
        let mut count = 0_usize;
        if let Some(motor) = self.fly_wheel_left.as_ref() {
            sum += motor.encoder_velocity_rpm.clone()?;
            count += 1;
        }
        if let Some(motor) = self.fly_wheel_right.as_ref() {
            sum += motor.encoder_velocity_rpm.clone()?;
            count += 1;
        }
        if count == 0 {
            Ok(0.0)
        } else {
            Ok(sum / count as f64)
        }
    }

    pub fn is_at_speed(&self, target_rpm: f64, tolerance_rpm: f64) -> bool {
        if !self.any_motor() || self.stalled() {
            return false;
        }
        if self.fly_wheel_left.is_some()
            && (self.measured_left_rpm() - target_rpm).abs() > tolerance_rpm
        {
            return false;
        }
        if self.fly_wheel_right.is_some()
            && (self.measured_right_rpm() - target_rpm).abs() > tolerance_rpm
        {
            return false;
        }
        true
    }

    pub fn is_at_speed_default(&self, target_rpm: f64) -> bool {
        self.is_at_speed(target_rpm, FLYWHEEL_SPEED_TOLERANCE_RPM)
    }
}

impl Default for FlyWheel {
    fn default() -> Self {
        Self::new(true, true)
    }
}

fn flywheel_motor(name: &str, reversed: bool) -> MotorState {
    MotorState::yellow_jacket(
        name,
        FLYWHEEL_MOTOR_MAX_RPM,
        FLYWHEEL_MOTOR_ENCODER_CPR,
        if reversed {
            MotorDirection::Reverse
        } else {
            MotorDirection::Forward
        },
        ZeroPowerBehavior::Float,
    )
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ServoError {
    pub message: String,
}

impl ServoError {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

/// Continuous-rotation servo writes are fallible because lazy hardware-map lookup may fail.
pub trait ServoOutput {
    fn set_power(&mut self, power: f64) -> Result<(), ServoError>;
}

#[derive(Debug, Clone, PartialEq)]
pub struct ServoState {
    pub power: f64,
    pub write_error: Option<ServoError>,
}

impl ServoState {
    pub fn new() -> Self {
        Self {
            power: LOADER_STOP_POWER,
            write_error: None,
        }
    }
}

impl Default for ServoState {
    fn default() -> Self {
        Self::new()
    }
}

impl ServoOutput for ServoState {
    fn set_power(&mut self, power: f64) -> Result<(), ServoError> {
        // Preserve the attempted safe command even when the hardware write fails.
        self.power = power;
        if let Some(error) = self.write_error.clone() {
            return Err(error);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoaderPhase {
    Home,
    Stroking,
    Stroked,
    Retracting,
}

#[derive(Debug, Clone)]
pub struct Loader<S: ServoOutput = ServoState> {
    servo: S,
    live_phase: LoaderPhase,
    motion_end_nanos: i64,
    home_completed: bool,
    missing: bool,
    stroke_count: i32,
}

impl Loader<ServoState> {
    pub fn new() -> Self {
        Self::with_servo(ServoState::new())
    }
}

impl Default for Loader<ServoState> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: ServoOutput> Loader<S> {
    pub fn with_servo(servo: S) -> Self {
        Self {
            servo,
            live_phase: LoaderPhase::Home,
            motion_end_nanos: 0,
            home_completed: false,
            missing: false,
            stroke_count: 0,
        }
    }

    pub fn servo(&self) -> &S {
        &self.servo
    }

    pub fn servo_mut(&mut self) -> &mut S {
        &mut self.servo
    }

    pub fn missing(&self) -> bool {
        self.missing
    }

    pub fn available(&self) -> bool {
        !self.missing
    }

    pub fn stroke_count(&self) -> i32 {
        self.stroke_count
    }

    fn touch(&mut self, black_box: &BlackBox, power: f64) -> bool {
        if self.missing {
            return false;
        }
        match self.servo.set_power(power) {
            Ok(()) => true,
            Err(error) => {
                self.missing = true;
                black_box.event(
                    "loader_missing",
                    &[("msg", JsonValue::String(error.message))],
                );
                false
            }
        }
    }

    pub fn phase(&mut self) -> LoaderPhase {
        self.phase_at(monotonic_nanos())
    }

    pub fn phase_at(&mut self, now_nanos: i64) -> LoaderPhase {
        self.phase_at_with_black_box(blackbox::global(), now_nanos)
    }

    pub fn phase_at_with_black_box(&mut self, black_box: &BlackBox, now_nanos: i64) -> LoaderPhase {
        if now_nanos >= self.motion_end_nanos {
            let completed_phase = match self.live_phase {
                LoaderPhase::Stroking => Some(LoaderPhase::Stroked),
                LoaderPhase::Retracting => Some(LoaderPhase::Home),
                LoaderPhase::Home | LoaderPhase::Stroked => None,
            };
            if let Some(completed_phase) = completed_phase {
                // A CRServo keeps moving until it receives an explicit stop.
                if self.touch(black_box, LOADER_STOP_POWER) {
                    self.live_phase = completed_phase;
                    if completed_phase == LoaderPhase::Home {
                        self.home_completed = true;
                    }
                }
            }
        }
        self.live_phase
    }

    pub fn busy(&self) -> bool {
        self.busy_at(monotonic_nanos())
    }

    pub fn busy_at(&self, now_nanos: i64) -> bool {
        now_nanos < self.motion_end_nanos
    }

    pub fn home(&mut self) {
        self.home_at(monotonic_nanos());
    }

    pub fn home_at(&mut self, now_nanos: i64) {
        self.home_at_with_black_box(blackbox::global(), now_nanos);
    }

    pub fn home_at_with_black_box(&mut self, black_box: &BlackBox, now_nanos: i64) {
        let phase = self.phase_at_with_black_box(black_box, now_nanos);
        if phase == LoaderPhase::Stroking
            || phase == LoaderPhase::Retracting
            || (phase == LoaderPhase::Home && self.home_completed)
        {
            // Home neither cancels motion nor restarts after a completed retract.
            return;
        }
        if !self.touch(black_box, LOADER_RETRACT_POWER) {
            return;
        }
        self.live_phase = LoaderPhase::Retracting;
        self.motion_end_nanos = now_nanos.wrapping_add((LOADER_RETRACT_MS * 1e6) as i64);
    }

    pub fn stroke(&mut self) -> bool {
        self.stroke_at(monotonic_nanos())
    }

    pub fn stroke_at(&mut self, now_nanos: i64) -> bool {
        self.stroke_at_with_black_box(blackbox::global(), now_nanos)
    }

    pub fn stroke_at_with_black_box(&mut self, black_box: &BlackBox, now_nanos: i64) -> bool {
        if self.busy_at(now_nanos)
            || self.phase_at_with_black_box(black_box, now_nanos) != LoaderPhase::Home
        {
            return false;
        }
        if !self.touch(black_box, LOADER_STROKE_POWER) {
            return false;
        }
        self.home_completed = false;
        self.live_phase = LoaderPhase::Stroking;
        self.motion_end_nanos = now_nanos.wrapping_add((LOADER_STROKE_MS * 1e6) as i64);
        self.stroke_count = self.stroke_count.wrapping_add(1);
        black_box.event(
            "loader_stroke",
            &[("stroke", JsonValue::I64(self.stroke_count as i64))],
        );
        true
    }

    pub fn retract(&mut self) -> bool {
        self.retract_at(monotonic_nanos())
    }

    pub fn retract_at(&mut self, now_nanos: i64) -> bool {
        self.retract_at_with_black_box(blackbox::global(), now_nanos)
    }

    pub fn retract_at_with_black_box(&mut self, black_box: &BlackBox, now_nanos: i64) -> bool {
        if self.busy_at(now_nanos)
            || self.phase_at_with_black_box(black_box, now_nanos) != LoaderPhase::Stroked
        {
            return false;
        }
        if !self.touch(black_box, LOADER_RETRACT_POWER) {
            return false;
        }
        self.live_phase = LoaderPhase::Retracting;
        self.motion_end_nanos = now_nanos.wrapping_add((LOADER_RETRACT_MS * 1e6) as i64);
        true
    }

    pub fn reset_count(&mut self) {
        self.stroke_count = 0;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShotState {
    Idle,
    Armed,
    Confirmed,
    Missed,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShotDetector {
    state: ShotState,
    last_dip_rpm: f64,
    baseline_rpm: f64,
    min_rpm: f64,
    window_end_nanos: i64,
    confirmed_count: i32,
}

impl ShotDetector {
    pub fn new() -> Self {
        Self {
            state: ShotState::Idle,
            last_dip_rpm: 0.0,
            baseline_rpm: 0.0,
            min_rpm: f64::MAX,
            window_end_nanos: 0,
            confirmed_count: 0,
        }
    }

    pub fn state(&self) -> ShotState {
        self.state
    }

    pub fn last_dip_rpm(&self) -> f64 {
        self.last_dip_rpm
    }

    pub fn total_confirmed(&self) -> i32 {
        self.confirmed_count
    }

    pub fn measured_rpm(flywheel: &FlyWheel) -> f64 {
        flywheel.measured_average_rpm().unwrap_or(0.0)
    }

    pub fn arm(&mut self, flywheel: &FlyWheel) {
        self.arm_at(flywheel, monotonic_nanos());
    }

    pub fn arm_at(&mut self, flywheel: &FlyWheel, now_nanos: i64) {
        self.arm_reading_at(Self::measured_rpm(flywheel), now_nanos);
    }

    pub fn arm_reading_at(&mut self, measured_rpm: f64, now_nanos: i64) {
        self.baseline_rpm = measured_rpm;
        self.min_rpm = f64::MAX;
        self.window_end_nanos = now_nanos.wrapping_add((SHOT_DETECT_WINDOW_MS * 1e6) as i64);
        self.state = ShotState::Armed;
    }

    pub fn update(&mut self, flywheel: &FlyWheel) -> ShotState {
        self.update_at(flywheel, monotonic_nanos())
    }

    pub fn update_at(&mut self, flywheel: &FlyWheel, now_nanos: i64) -> ShotState {
        self.update_reading_at_with_black_box(
            blackbox::global(),
            Self::measured_rpm(flywheel),
            now_nanos,
        )
    }

    pub fn update_reading_at(&mut self, measured_rpm: f64, now_nanos: i64) -> ShotState {
        self.update_reading_at_with_black_box(blackbox::global(), measured_rpm, now_nanos)
    }

    pub fn update_reading_at_with_black_box(
        &mut self,
        black_box: &BlackBox,
        measured_rpm: f64,
        now_nanos: i64,
    ) -> ShotState {
        if self.state != ShotState::Armed {
            return self.state;
        }
        if measured_rpm < self.min_rpm {
            self.min_rpm = measured_rpm;
        }
        if self.min_rpm < self.baseline_rpm - SHOT_DIP_THRESHOLD_RPM {
            self.state = ShotState::Confirmed;
            self.last_dip_rpm = self.baseline_rpm - self.min_rpm;
            self.confirmed_count = self.confirmed_count.wrapping_add(1);
            black_box.event(
                "shot_confirmed",
                &[
                    ("dipRpm", JsonValue::F64(self.last_dip_rpm)),
                    ("baselineRpm", JsonValue::F64(self.baseline_rpm)),
                    ("minRpm", JsonValue::F64(self.min_rpm)),
                ],
            );
        } else if now_nanos >= self.window_end_nanos {
            self.state = ShotState::Missed;
            black_box.event(
                "shot_missed",
                &[
                    ("baselineRpm", JsonValue::F64(self.baseline_rpm)),
                    ("minRpm", JsonValue::F64(self.min_rpm)),
                ],
            );
        }
        self.state
    }

    pub fn idle(&mut self) {
        self.state = ShotState::Idle;
    }
}

impl Default for ShotDetector {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn guard() -> FlywheelStallGuard {
        FlywheelStallGuard::with_timing(1_000, 500)
    }

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn normal_spin_up_does_not_trip_during_grace() {
        let mut guard = guard();
        assert_eq!(
            FlywheelStallState::SpinningUp,
            guard.update(3000.0, 0.0, Some(4.0), 0)
        );
        assert_eq!(
            FlywheelStallState::SpinningUp,
            guard.update(3000.0, 50.0, Some(4.0), 900)
        );
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 2800.0, Some(1.0), 1_000)
        );
    }

    #[test]
    fn sustained_loaded_stall_trips_and_remains_latched() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 50.0, Some(4.0), 1_100)
        );
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 50.0, Some(4.0), 1_599)
        );
        assert_eq!(
            FlywheelStallState::Stalled,
            guard.update(3000.0, 50.0, Some(4.0), 1_600)
        );
        assert_eq!(
            FlywheelStallState::Stalled,
            guard.update(0.0, 0.0, Some(0.0), 2_000)
        );
    }

    #[test]
    fn brief_ball_load_dip_resets_stall_timer() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        guard.update(3000.0, 50.0, Some(4.0), 1_100);
        guard.update(3000.0, 2700.0, Some(1.0), 1_400);
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 50.0, Some(4.0), 1_500)
        );
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 50.0, Some(4.0), 1_999)
        );
    }

    #[test]
    fn low_rpm_without_current_does_not_indicate_overheating_stall() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 0.0, Some(0.2), 5_000)
        );
    }

    #[test]
    fn missing_current_sensor_has_rpm_only_fallback() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        guard.update(3000.0, 0.0, None, 1_100);
        assert_eq!(
            FlywheelStallState::Stalled,
            guard.update(3000.0, 0.0, None, 1_600)
        );
    }

    #[test]
    fn new_speed_target_receives_fresh_spin_up_grace() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        assert_eq!(
            FlywheelStallState::SpinningUp,
            guard.update(5000.0, 1000.0, Some(4.0), 1_100)
        );
        assert_eq!(
            FlywheelStallState::SpinningUp,
            guard.update(5000.0, 1000.0, Some(4.0), 2_000)
        );
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(5000.0, 1000.0, Some(4.0), 2_100)
        );
    }

    #[test]
    fn oscillating_targets_cannot_postpone_real_stall_forever() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        guard.update(3000.0, 50.0, Some(4.0), 1_100);
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(5000.0, 50.0, Some(4.0), 1_200)
        );
        assert_eq!(
            FlywheelStallState::Running,
            guard.update(3000.0, 50.0, Some(4.0), 1_300)
        );
        assert_eq!(
            FlywheelStallState::Stalled,
            guard.update(5000.0, 50.0, Some(4.0), 1_600)
        );
    }

    #[test]
    fn explicit_reset_permits_fresh_spin_up() {
        let mut guard = guard();
        guard.update(3000.0, 2800.0, Some(1.0), 0);
        guard.update(3000.0, 2800.0, Some(1.0), 1_000);
        guard.update(3000.0, 0.0, Some(4.0), 1_100);
        guard.update(3000.0, 0.0, Some(4.0), 1_600);
        guard.reset();
        assert_eq!(
            FlywheelStallState::SpinningUp,
            guard.update(3000.0, 0.0, Some(4.0), 2_000)
        );
    }

    #[test]
    fn drivetrain_position_moves_are_relative_and_speed_scales_kp() {
        let mut drive = Drivetrain::new();
        drive.drive_forward(10.0, 0.25);
        let first = Drivetrain::cm_to_rad(10.0);
        assert_eq!(drive.front_left.command, MotorCommand::PositionRad(first));
        assert_eq!(drive.front_right.command, MotorCommand::PositionRad(first));
        for motor in [
            &drive.front_left,
            &drive.front_right,
            &drive.back_left,
            &drive.back_right,
        ] {
            close(motor.position_constants.k_p, 2.0, 1e-12);
            close(motor.velocity_constants.k_v, 1.0 / 312.0, 1e-12);
            close(motor.velocity_constants.k_s, 0.03, 1e-12);
        }
        drive.front_left.encoder_position_rad = first;
        drive.front_right.encoder_position_rad = first;
        drive.back_left.encoder_position_rad = first;
        drive.back_right.encoder_position_rad = first;
        drive.drive_forward(10.0, 2.0);
        assert_eq!(
            drive.front_left.command,
            MotorCommand::PositionRad(2.0 * first)
        );
        close(drive.front_left.position_constants.k_p, POSITION_KP, 1e-12);
        drive.set_speed(-1.0);
        assert_eq!(drive.front_left.position_constants.k_p, 0.0);
        drive.set_speed(f64::NAN);
        assert!(drive.front_left.position_constants.k_p.is_nan());
    }

    #[test]
    fn velocity_power_matches_legacy_feedforward_error_and_static_terms() {
        let constants = VelocityConstants::yellow_jacket(DRIVE_MOTOR_MAX_RPM);
        close(constants.power(156.0, 156.0), 0.53, 1e-12);
        close(constants.power(156.0, 100.0), 0.7094871794871795, 1e-12);
        close(constants.power(-156.0, -156.0), -0.53, 1e-12);
        close(constants.power(0.0, 100.0), -100.0 / 312.0, 1e-12);
        assert_eq!(constants.power(312.0, 0.0), 1.0);
        assert_eq!(constants.power(-312.0, 0.0), -1.0);
        assert!(constants.power(f64::NAN, 0.0).is_nan());
    }

    #[test]
    fn mecanum_moves_and_teleop_keep_original_signs() {
        let mut drive = Drivetrain::new();
        drive.drive_right(10.0, 1.0);
        let radians = Drivetrain::cm_to_rad(10.0 * 2.0_f64.sqrt());
        assert_eq!(drive.front_left.command, MotorCommand::PositionRad(radians));
        assert_eq!(
            drive.front_right.command,
            MotorCommand::PositionRad(-radians)
        );
        assert_eq!(drive.back_left.command, MotorCommand::PositionRad(-radians));
        assert_eq!(drive.back_right.command, MotorCommand::PositionRad(radians));

        drive.drive_tele_op(1.0, 1.0, 1.0);
        assert_eq!(
            drive.front_left.command,
            MotorCommand::VelocityRpm(DRIVE_MOTOR_MAX_RPM)
        );
        assert_eq!(
            drive.front_right.command,
            MotorCommand::VelocityRpm(-DRIVE_MOTOR_MAX_RPM / 3.0)
        );
        drive.flush_motors(false);
        assert_eq!(
            drive.front_left.command,
            MotorCommand::VelocityRpm(DRIVE_MOTOR_MAX_RPM)
        );
        drive.flush_motors(true);
        assert_eq!(drive.front_left.command, MotorCommand::VelocityRpm(0.0));
    }

    #[test]
    fn intake_supports_reverse_missing_hardware_and_read_failures() {
        let mut intake = Intake::new(true);
        intake.spin_up(-2.0);
        assert_eq!(
            intake.intake_motor.as_ref().expect("motor").command,
            MotorCommand::VelocityRpm(-INTAKE_MOTOR_MAX_RPM)
        );
        intake.stop(true);
        let motor = intake.intake_motor.as_mut().expect("motor");
        assert_eq!(motor.zero_power_behavior, ZeroPowerBehavior::Brake);
        motor.current_amps = Err(MotorReadError::new("unavailable"));
        assert_eq!(intake.current_amps(), 0.0);

        let mut missing = Intake::new(false);
        missing.spin_up(1.0);
        missing.stop(false);
        assert!(!missing.available());
        assert_eq!(missing.current_amps(), 0.0);
    }

    #[test]
    fn pickup_current_bump_is_debounced_and_reported_once() {
        let mut sensor = PickupCurrentSensor::new();
        assert!(!sensor.update_reading_at(true, true, 0.5, 1));
        assert!(!sensor.update_reading_at(true, true, 3.0, 2));
        assert!(!sensor.update_reading_at(true, true, 3.0, 60_000_002));
        assert!(sensor.update_reading_at(true, true, 0.5, 60_000_003));
        assert!(!sensor.update_reading_at(true, true, 0.5, 70_000_000));
        assert!(!sensor.update_reading_at(true, true, 3.0, 80_000_000));
        assert!(sensor.update_reading_at(true, true, 0.5, 530_000_000));
        assert!(!sensor.update_reading_at(true, true, 3.0, 80_000_000));
        assert!(!sensor.update_reading_at(true, true, 0.5, 530_000_001));
        sensor.update_reading_at(true, true, 3.0, 600_000_000);
        assert!(!sensor.update_reading_at(false, true, 3.0, 700_000_000));
        assert!(!sensor.update_reading_at(true, true, 0.5, 800_000_000));
    }

    #[test]
    fn flywheel_partial_hardware_average_and_at_speed_match_kotlin() {
        let mut flywheel = FlyWheel::new(true, false);
        flywheel.spin_to_rpm(7000.0);
        assert_eq!(flywheel.left_target_rpm(), 6000.0);
        assert_eq!(flywheel.right_target_rpm(), 0.0);
        flywheel
            .fly_wheel_left
            .as_mut()
            .expect("left")
            .encoder_velocity_rpm = Ok(4000.0);
        assert_eq!(flywheel.measured_average_rpm(), Ok(4000.0));
        assert!(flywheel.is_at_speed(4000.0, 150.0));
        assert!(!flywheel.is_at_speed(4200.0, 150.0));
        assert!(!FlyWheel::new(false, false).is_at_speed(0.0, 150.0));
        flywheel
            .fly_wheel_left
            .as_mut()
            .expect("left")
            .encoder_velocity_rpm = Err(MotorReadError::new("read"));
        assert_eq!(ShotDetector::measured_rpm(&flywheel), 0.0);
        assert_eq!(flywheel.measured_left_rpm(), 0.0);
    }

    #[test]
    fn flywheel_stall_shutdown_latches_and_reset_is_explicit() {
        let mut flywheel = FlyWheel::with_guards(true, true, guard(), guard());
        flywheel.spin_to_rpm(3000.0);
        for motor in [
            flywheel.fly_wheel_left.as_mut().expect("left"),
            flywheel.fly_wheel_right.as_mut().expect("right"),
        ] {
            motor.encoder_velocity_rpm = Ok(2800.0);
            motor.current_amps = Ok(1.0);
        }
        flywheel.update_at(0);
        flywheel.update_at(1_000);
        let left = flywheel.fly_wheel_left.as_mut().expect("left");
        left.encoder_velocity_rpm = Ok(50.0);
        left.current_amps = Ok(4.0);
        flywheel.update_at(1_100);
        assert!(!flywheel.stalled());
        flywheel.update_at(1_600);
        assert!(flywheel.stalled());
        assert_eq!(flywheel.stall_side(), "LEFT");
        assert_eq!(left_command(&flywheel), MotorCommand::VelocityRpm(0.0));
        assert_eq!(
            flywheel
                .fly_wheel_left
                .as_ref()
                .expect("left")
                .zero_power_behavior,
            ZeroPowerBehavior::Brake
        );
        flywheel.spin_to_rpm(5000.0);
        assert_eq!(flywheel.left_target_rpm(), 3000.0);
        flywheel.reset_stall();
        assert!(!flywheel.stalled());
        assert_eq!(flywheel.left_target_rpm(), 0.0);
    }

    fn left_command(flywheel: &FlyWheel) -> MotorCommand {
        flywheel.fly_wheel_left.as_ref().expect("left").command
    }

    #[derive(Debug, Default)]
    struct RecordingServo {
        writes: Vec<f64>,
    }

    impl ServoOutput for RecordingServo {
        fn set_power(&mut self, power: f64) -> Result<(), ServoError> {
            self.writes.push(power);
            Ok(())
        }
    }

    #[test]
    fn loader_writes_power_and_stops_at_both_deadlines() {
        let mut loader = Loader::with_servo(RecordingServo::default());
        assert!(loader.stroke_at(0));
        assert_eq!(loader.stroke_count(), 1);
        assert_eq!(loader.servo().writes, [LOADER_STROKE_POWER]);
        assert!(!loader.stroke_at(1));
        assert!(loader.busy_at((LOADER_STROKE_MS * 1e6) as i64 - 1));
        assert!(!loader.retract_at((LOADER_STROKE_MS * 1e6) as i64 - 1));

        let stroked_at = (LOADER_STROKE_MS * 1e6) as i64;
        assert_eq!(loader.phase_at(stroked_at), LoaderPhase::Stroked);
        assert_eq!(
            loader.servo().writes,
            [LOADER_STROKE_POWER, LOADER_STOP_POWER]
        );
        assert!(loader.retract_at(stroked_at));
        assert_eq!(
            loader.servo().writes,
            [LOADER_STROKE_POWER, LOADER_STOP_POWER, LOADER_RETRACT_POWER]
        );
        assert!(!loader.retract_at(stroked_at + 1));

        let home_at = stroked_at + (LOADER_RETRACT_MS * 1e6) as i64;
        assert_eq!(loader.phase_at(home_at), LoaderPhase::Home);
        assert_eq!(
            loader.servo().writes,
            [
                LOADER_STROKE_POWER,
                LOADER_STOP_POWER,
                LOADER_RETRACT_POWER,
                LOADER_STOP_POWER
            ]
        );
        assert!(loader.stroke_at(home_at));
        assert_eq!(loader.stroke_count(), 2);
        loader.reset_count();
        assert_eq!(loader.stroke_count(), 0);
    }

    #[test]
    fn loader_home_retracts_for_the_configured_duration_then_stops() {
        let mut loader = Loader::with_servo(RecordingServo::default());
        loader.home_at(0);
        assert_eq!(loader.phase_at(0), LoaderPhase::Retracting);
        assert_eq!(loader.servo().writes, [LOADER_RETRACT_POWER]);

        let home_at = (LOADER_RETRACT_MS * 1e6) as i64;
        loader.home_at(home_at / 2);
        assert_eq!(loader.phase_at(home_at - 1), LoaderPhase::Retracting);
        assert_eq!(loader.servo().writes, [LOADER_RETRACT_POWER]);

        // Match Runtime's phase poll followed by a sustained Home command.
        assert_eq!(loader.phase_at(home_at), LoaderPhase::Home);
        loader.home_at(home_at);
        assert_eq!(loader.phase_at(home_at), LoaderPhase::Home);
        assert_eq!(
            loader.servo().writes,
            [LOADER_RETRACT_POWER, LOADER_STOP_POWER]
        );

        let later = home_at + 1_000_000;
        assert_eq!(loader.phase_at(later), LoaderPhase::Home);
        loader.home_at(later);
        assert_eq!(loader.phase_at(later), LoaderPhase::Home);
        assert_eq!(
            loader.servo().writes,
            [LOADER_RETRACT_POWER, LOADER_STOP_POWER]
        );
    }

    #[test]
    fn loader_home_cannot_cancel_an_active_stroke() {
        let mut loader = Loader::with_servo(RecordingServo::default());
        assert!(loader.stroke_at(0));
        let stroked_at = (LOADER_STROKE_MS * 1e6) as i64;

        loader.home_at(1);
        loader.home_at(stroked_at - 1);
        assert_eq!(loader.phase_at(stroked_at - 1), LoaderPhase::Stroking);
        assert_eq!(loader.servo().writes, [LOADER_STROKE_POWER]);

        assert_eq!(loader.phase_at(stroked_at), LoaderPhase::Stroked);
        assert_eq!(
            loader.servo().writes,
            [LOADER_STROKE_POWER, LOADER_STOP_POWER]
        );
    }

    #[test]
    fn loader_hardware_failure_latches_missing_without_advancing() {
        let mut loader = Loader::new();
        loader.servo_mut().write_error = Some(ServoError::new("not configured"));
        assert!(!loader.stroke_at(0));
        assert!(loader.missing());
        assert!(!loader.available());
        assert_eq!(loader.stroke_count(), 0);
        assert_eq!(loader.live_phase, LoaderPhase::Home);
        loader.servo_mut().write_error = None;
        assert!(!loader.stroke_at(1_000_000_000));
    }

    #[test]
    fn failed_deadline_stops_cache_zero_and_latch_safe_behavior() {
        for phase in [LoaderPhase::Stroking, LoaderPhase::Retracting] {
            let mut loader = Loader::new();
            let deadline = match phase {
                LoaderPhase::Stroking => {
                    assert!(loader.stroke_at(0));
                    (LOADER_STROKE_MS * 1e6) as i64
                }
                LoaderPhase::Retracting => {
                    loader.home_at(0);
                    (LOADER_RETRACT_MS * 1e6) as i64
                }
                LoaderPhase::Home | LoaderPhase::Stroked => unreachable!(),
            };
            loader.servo_mut().write_error = Some(ServoError::new("stop write failed"));

            assert_eq!(loader.phase_at(deadline), phase);
            assert_eq!(loader.servo().power, LOADER_STOP_POWER);
            assert!(loader.missing());
            assert!(!loader.available());

            // Clearing the mock error must not permit another motion command.
            loader.servo_mut().write_error = None;
            loader.home_at(deadline + 1);
            assert!(!loader.stroke_at(deadline + 2));
            assert!(!loader.retract_at(deadline + 3));
            assert_eq!(loader.servo().power, LOADER_STOP_POWER);
        }
    }

    #[test]
    fn shot_detector_confirms_strict_dip_or_times_out() {
        let mut detector = ShotDetector::new();
        detector.arm_reading_at(4000.0, 100);
        assert_eq!(detector.update_reading_at(3750.0, 101), ShotState::Armed);
        assert_eq!(
            detector.update_reading_at(3749.0, 102),
            ShotState::Confirmed
        );
        close(detector.last_dip_rpm(), 251.0, 1e-12);
        assert_eq!(detector.total_confirmed(), 1);
        assert_eq!(detector.update_reading_at(0.0, 103), ShotState::Confirmed);
        detector.idle();
        assert_eq!(detector.state(), ShotState::Idle);

        detector.arm_reading_at(4000.0, 1_000);
        let timeout = 1_000 + (SHOT_DETECT_WINDOW_MS * 1e6) as i64;
        assert_eq!(
            detector.update_reading_at(4000.0, timeout - 1),
            ShotState::Armed
        );
        assert_eq!(
            detector.update_reading_at(4000.0, timeout),
            ShotState::Missed
        );
        detector.arm_reading_at(4000.0, 2_000);
        assert_eq!(
            detector.update_reading_at(100.0, 2_000 + (SHOT_DETECT_WINDOW_MS * 1e6) as i64),
            ShotState::Confirmed
        );
    }
}
