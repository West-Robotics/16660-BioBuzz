//! Pure-Rust mecanum drive, motion profiles, and cooperative actions.
//!
//! Sensor samples, monotonic time, and battery voltage arrive in input structs.
//! Motor commands, telemetry, drawing, and recorder messages are returned as
//! output structs for a later JNI/FTC SDK adapter.

use std::collections::VecDeque;

use crate::driveconfig;
use crate::drivetrain_spec;
use crate::globals;

use super::drawing::{Canvas, TelemetryPacket, draw_robot};
use super::geometry::{
    DualNum, Pose2d, Pose2dDual, PoseVelocity2d, PoseVelocity2dDual, Rotation2d, Rotation2dDual,
    Vector2d, Vector2dDual,
};
use super::kinematics::{HolonomicController, MecanumKinematics, MotorFeedforward};
use super::localizer::{
    DeadWheelLocalizer, DriveLocalizer, DriveModel, EncoderDirection, Localizer, LocalizerError,
    LocalizerInput, PoseCorrector, drive_encoder_direction,
};
use super::messages::{
    DriveCommandMessage, MecanumCommandMessage, Message, PoseMessage, RecorderMessage,
};

pub const IMU_INIT_TIMEOUT_MS: u64 = 1500;
pub const RECORDER_DOWNSAMPLE_NANOS: i64 = 50_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogoFacingDirection {
    Up,
    Down,
    Left,
    Right,
    Forward,
    Backward,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbFacingDirection {
    Up,
    Down,
    Left,
    Right,
    Forward,
    Backward,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    pub logo_facing_direction: LogoFacingDirection,
    pub usb_facing_direction: UsbFacingDirection,
    pub in_per_tick: f64,
    pub lateral_in_per_tick: f64,
    pub track_width_ticks: f64,
    pub ks: f64,
    pub kv: f64,
    pub ka: f64,
    pub max_wheel_vel: f64,
    pub min_profile_accel: f64,
    pub max_profile_accel: f64,
    pub max_ang_vel: f64,
    pub max_ang_accel: f64,
    pub axial_gain: f64,
    pub lateral_gain: f64,
    pub heading_gain: f64,
    pub axial_vel_gain: f64,
    pub lateral_vel_gain: f64,
    pub heading_vel_gain: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            logo_facing_direction: LogoFacingDirection::Right,
            usb_facing_direction: UsbFacingDirection::Up,
            in_per_tick: drivetrain_spec::RR_IN_PER_TICK,
            lateral_in_per_tick: drivetrain_spec::RR_LATERAL_IN_PER_TICK,
            track_width_ticks: drivetrain_spec::RR_TRACK_WIDTH_TICKS,
            ks: drivetrain_spec::RR_KS,
            kv: drivetrain_spec::RR_KV,
            ka: drivetrain_spec::RR_KA,
            max_wheel_vel: 50.0,
            min_profile_accel: -30.0,
            max_profile_accel: 50.0,
            max_ang_vel: std::f64::consts::PI,
            max_ang_accel: std::f64::consts::PI,
            axial_gain: 2.0,
            lateral_gain: 2.0,
            heading_gain: 2.0,
            axial_vel_gain: 0.5,
            lateral_vel_gain: 0.5,
            heading_vel_gain: 0.5,
        }
    }
}

impl Params {
    pub fn model(&self) -> DriveModel {
        DriveModel {
            in_per_tick: self.in_per_tick,
            lateral_in_per_tick: self.lateral_in_per_tick,
            track_width_ticks: self.track_width_ticks,
        }
    }

    pub fn kinematics(&self) -> MecanumKinematics {
        self.model().kinematics()
    }

    pub fn turn_constraints(&self) -> TurnConstraints {
        TurnConstraints {
            max_ang_vel: self.max_ang_vel,
            min_ang_accel: -self.max_ang_accel,
            max_ang_accel: self.max_ang_accel,
        }
    }

    fn controller(&self) -> HolonomicController {
        HolonomicController::new(
            self.axial_gain,
            self.lateral_gain,
            self.heading_gain,
            self.axial_vel_gain,
            self.lateral_vel_gain,
            self.heading_vel_gain,
        )
    }
}

/// Adapter-facing hardware setup; motor and encoder arrays use FL, BL, BR, FR.
#[derive(Debug, Clone, PartialEq)]
pub struct DriveInitialization {
    pub motor_reversed: [bool; 4],
    pub encoder_direction: [EncoderDirection; 4],
    pub zero_power_brake: bool,
    pub imu_logo_facing: LogoFacingDirection,
    pub imu_usb_facing: UsbFacingDirection,
    pub imu_init_timeout_ms: u64,
    pub reset_imu_yaw: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardwareRequest {
    ResetImuYaw,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct MotorPower {
    pub left_front: f64,
    pub left_back: f64,
    pub right_back: f64,
    pub right_front: f64,
}

impl MotorPower {
    pub const fn new(left_front: f64, left_back: f64, right_back: f64, right_front: f64) -> Self {
        Self {
            left_front,
            left_back,
            right_back,
            right_front,
        }
    }

    pub const fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0, 0.0)
    }

    pub const fn all(self) -> [f64; 4] {
        [
            self.left_front,
            self.left_back,
            self.right_back,
            self.right_front,
        ]
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PushDetectionConfig {
    pub enabled: bool,
    pub velocity_threshold: f64,
    pub heading_threshold_deg: f64,
    pub debounce_ms: f64,
    pub release_ms: f64,
}

impl Default for PushDetectionConfig {
    fn default() -> Self {
        Self {
            enabled: globals::PUSH_DETECTION_ENABLED,
            velocity_threshold: globals::PUSH_VELOCITY_THRESHOLD,
            heading_threshold_deg: globals::PUSH_HEADING_THRESHOLD_DEG,
            debounce_ms: globals::PUSH_DEBOUNCE_MS,
            release_ms: globals::PUSH_RELEASE_MS,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DriveUpdate {
    pub velocity: Option<PoseVelocity2d>,
    pub pose: Pose2d,
    pub messages: Vec<RecorderMessage>,
}

pub struct MecanumDrive {
    pub params: Params,
    pub push_config: PushDetectionConfig,
    pub using_dead_wheels: bool,
    pub imu_problem: Option<String>,
    pub vision_correction_enabled: bool,
    pub last_commanded_velocity: Option<PoseVelocity2d>,
    pub last_measured_velocity: Option<PoseVelocity2d>,
    pub is_being_pushed: bool,
    pub push_detected_nanos: i64,
    pub push_released_nanos: i64,
    pub anchor_manual_engage: bool,
    localizer: Box<dyn Localizer>,
    pose_corrector: Option<Box<dyn PoseCorrector>>,
    pose_history: VecDeque<Pose2d>,
    estimated_pose_writer: DownsampledWriter,
    target_pose_writer: DownsampledWriter,
    drive_command_writer: DownsampledWriter,
    mecanum_command_writer: DownsampledWriter,
}

impl MecanumDrive {
    pub fn new(
        initial_pose: Pose2d,
        initial_input: &LocalizerInput,
        imu_available: bool,
    ) -> Result<Self, LocalizerError> {
        Self::with_params(
            initial_pose,
            Params::default(),
            initial_input,
            imu_available,
            None,
        )
    }

    pub fn with_params(
        initial_pose: Pose2d,
        params: Params,
        initial_input: &LocalizerInput,
        imu_available: bool,
        imu_problem: Option<String>,
    ) -> Result<Self, LocalizerError> {
        let (localizer, using_dead_wheels): (Box<dyn Localizer>, bool) = match initial_input {
            LocalizerInput::Drive(sample) => (
                Box::new(DriveLocalizer::new(initial_pose, sample, imu_available)),
                false,
            ),
            LocalizerInput::DeadWheel(sample) => (
                Box::new(DeadWheelLocalizer::new(initial_pose, sample, imu_available)),
                true,
            ),
        };
        Ok(Self::from_localizer(
            params,
            localizer,
            using_dead_wheels,
            imu_problem,
        ))
    }

    pub fn from_localizer(
        params: Params,
        localizer: Box<dyn Localizer>,
        using_dead_wheels: bool,
        imu_problem: Option<String>,
    ) -> Self {
        Self {
            params,
            push_config: PushDetectionConfig::default(),
            using_dead_wheels,
            imu_problem,
            vision_correction_enabled: false,
            last_commanded_velocity: None,
            last_measured_velocity: None,
            is_being_pushed: false,
            push_detected_nanos: 0,
            push_released_nanos: 0,
            anchor_manual_engage: false,
            localizer,
            pose_corrector: None,
            pose_history: VecDeque::new(),
            estimated_pose_writer: DownsampledWriter::new("ESTIMATED_POSE"),
            target_pose_writer: DownsampledWriter::new("TARGET_POSE"),
            drive_command_writer: DownsampledWriter::new("DRIVE_COMMAND"),
            mecanum_command_writer: DownsampledWriter::new("MECANUM_COMMAND"),
        }
    }

    pub fn initialization(&self) -> DriveInitialization {
        let motor_reversed = [
            driveconfig::FL_REVERSED,
            driveconfig::BL_REVERSED,
            driveconfig::BR_REVERSED,
            driveconfig::FR_REVERSED,
        ];
        DriveInitialization {
            motor_reversed,
            encoder_direction: motor_reversed.map(drive_encoder_direction),
            zero_power_brake: true,
            imu_logo_facing: self.params.logo_facing_direction,
            imu_usb_facing: self.params.usb_facing_direction,
            imu_init_timeout_ms: IMU_INIT_TIMEOUT_MS,
            reset_imu_yaw: true,
        }
    }

    /// Returns the hardware operation for the adapter; pose integration itself
    /// is unchanged, exactly as with the SDK's `imu.resetYaw()` call.
    pub fn reset_heading(&self) -> HardwareRequest {
        HardwareRequest::ResetImuYaw
    }

    pub fn pose(&self) -> Pose2d {
        self.localizer.get_pose()
    }

    pub fn set_pose(&mut self, pose: Pose2d) {
        self.localizer.set_pose(pose);
    }

    pub fn pose_history(&self) -> &VecDeque<Pose2d> {
        &self.pose_history
    }

    pub fn set_pose_corrector(&mut self, corrector: Box<dyn PoseCorrector>) {
        self.pose_corrector = Some(corrector);
    }

    pub fn clear_pose_corrector(&mut self) {
        self.pose_corrector = None;
    }

    pub fn velocity_error(&self) -> Option<PoseVelocity2d> {
        Some(self.last_measured_velocity? - self.last_commanded_velocity?)
    }

    pub fn update_push_state(&mut self, timestamp_nanos: i64) {
        if !self.push_config.enabled {
            self.is_being_pushed = false;
            self.anchor_manual_engage = false;
            return;
        }

        let mut push_now = false;
        if let Some(error) = self.velocity_error() {
            let linear_error = error.linear_vel.x.hypot(error.linear_vel.y);
            let heading_error_deg = error.ang_vel.to_degrees().abs();
            push_now = linear_error > self.push_config.velocity_threshold
                || heading_error_deg > self.push_config.heading_threshold_deg;
        }

        if push_now {
            if self.push_detected_nanos == 0 {
                self.push_detected_nanos = timestamp_nanos;
            }
            let debounced = (timestamp_nanos - self.push_detected_nanos) as f64 / 1e6
                >= self.push_config.debounce_ms;
            self.is_being_pushed = debounced || self.anchor_manual_engage;
            self.push_released_nanos = 0;
        } else {
            self.push_detected_nanos = 0;
            if self.is_being_pushed && !self.anchor_manual_engage {
                if self.push_released_nanos == 0 {
                    self.push_released_nanos = timestamp_nanos;
                }
                let released = (timestamp_nanos - self.push_released_nanos) as f64 / 1e6
                    >= self.push_config.release_ms;
                if released {
                    self.is_being_pushed = false;
                }
            } else if !self.anchor_manual_engage {
                self.is_being_pushed = false;
                self.push_released_nanos = 0;
            }
        }
    }

    pub fn set_anchor_manual(&mut self, engage: bool) {
        self.anchor_manual_engage = engage;
        if engage {
            self.is_being_pushed = true;
        }
    }

    pub fn update_pose_estimate(
        &mut self,
        input: &LocalizerInput,
    ) -> Result<DriveUpdate, LocalizerError> {
        let update = self.localizer.update(input, self.params.model())?;
        if self.vision_correction_enabled {
            if let Some(corrector) = self.pose_corrector.as_mut() {
                let corrected = corrector.correct(
                    self.localizer.get_pose(),
                    update.velocity,
                    input.timestamp_nanos(),
                );
                self.localizer.set_pose(corrected);
            }
        }

        let pose = self.localizer.get_pose();
        self.pose_history.push_back(pose);
        while self.pose_history.len() > 100 {
            self.pose_history.pop_front();
        }

        let mut messages = Vec::with_capacity(2);
        if let Some(message) = update.message {
            messages.push(message);
        }
        if let Some(message) = self.estimated_pose_writer.write(
            PoseMessage::new(input.timestamp_nanos(), pose),
            input.timestamp_nanos(),
        ) {
            messages.push(message);
        }

        self.last_measured_velocity = update.velocity;
        self.update_push_state(input.timestamp_nanos());
        Ok(DriveUpdate {
            velocity: update.velocity,
            pose,
            messages,
        })
    }

    /// Computes direct normalized motor powers and records the physical command
    /// used by push detection. The adapter applies the returned powers.
    pub fn set_drive_powers(&mut self, powers: PoseVelocity2d) -> MotorPower {
        self.last_commanded_velocity = Some(powers);
        let wheel_velocities = MecanumKinematics::unit()
            .inverse(PoseVelocity2dDual::constant(powers, 1))
            .all();
        let mut max_power_magnitude = 1.0_f64;
        for power in wheel_velocities {
            max_power_magnitude = kotlin_max(max_power_magnitude, power.value().abs());
        }
        MotorPower::new(
            wheel_velocities[0].value() / max_power_magnitude,
            wheel_velocities[1].value() / max_power_magnitude,
            wheel_velocities[2].value() / max_power_magnitude,
            wheel_velocities[3].value() / max_power_magnitude,
        )
    }

    pub fn action_builder(&self, begin_pose: Pose2d) -> TrajectoryActionBuilder {
        TrajectoryActionBuilder::new(begin_pose, self.params)
    }

    fn draw_pose_history(&self, canvas: &mut Canvas) {
        let x_points: Vec<f64> = self
            .pose_history
            .iter()
            .map(|pose| pose.position.x)
            .collect();
        let y_points: Vec<f64> = self
            .pose_history
            .iter()
            .map(|pose| pose.position.y)
            .collect();
        canvas.set_stroke_width(1.0);
        canvas.stroke_polyline(&x_points, &y_points);
    }

    pub fn teleop_command_to_velocity(forward: f64, strafe: f64, turn: f64) -> PoseVelocity2d {
        teleop_command_to_velocity(forward, strafe, turn)
    }
}

fn kotlin_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

pub fn teleop_command_to_velocity(forward: f64, strafe: f64, turn: f64) -> PoseVelocity2d {
    let max_speed = drivetrain_spec::DRIVE_FREE_SPEED_IN_PER_SEC;
    let turn_radius_in = drivetrain_spec::turn_radius_cm() / 2.54;
    let max_omega = if turn_radius_in > 0.0 {
        max_speed / turn_radius_in
    } else {
        0.0
    };
    PoseVelocity2d::new(forward * max_speed, -strafe * max_speed, -turn * max_omega)
}

#[derive(Debug, Clone)]
struct DownsampledWriter {
    channel: &'static str,
    period_nanos: i64,
    last_timestamp_nanos: Option<i64>,
}

impl DownsampledWriter {
    fn new(channel: &'static str) -> Self {
        Self {
            channel,
            period_nanos: RECORDER_DOWNSAMPLE_NANOS,
            last_timestamp_nanos: None,
        }
    }

    fn write(&mut self, pose: PoseMessage, timestamp_nanos: i64) -> Option<RecorderMessage> {
        self.write_message(Message::Pose(pose), timestamp_nanos)
    }

    fn write_drive_command(
        &mut self,
        command: DriveCommandMessage,
        timestamp_nanos: i64,
    ) -> Option<RecorderMessage> {
        self.write_message(Message::DriveCommand(command), timestamp_nanos)
    }

    fn write_mecanum_command(
        &mut self,
        command: MecanumCommandMessage,
        timestamp_nanos: i64,
    ) -> Option<RecorderMessage> {
        self.write_message(Message::MecanumCommand(command), timestamp_nanos)
    }

    fn write_message(&mut self, message: Message, timestamp_nanos: i64) -> Option<RecorderMessage> {
        let should_write = self
            .last_timestamp_nanos
            .is_none_or(|last| timestamp_nanos.wrapping_sub(last) >= self.period_nanos);
        if should_write {
            self.last_timestamp_nanos = Some(timestamp_nanos);
            Some(RecorderMessage::new(self.channel, message))
        } else {
            None
        }
    }
}

/// Displacement profile samples and constant acceleration on each interval.
#[derive(Debug, Clone, PartialEq)]
pub struct DisplacementProfile {
    pub disps: Vec<f64>,
    pub vels: Vec<f64>,
    pub accels: Vec<f64>,
    pub length: f64,
}

impl DisplacementProfile {
    pub fn new(disps: Vec<f64>, vels: Vec<f64>, accels: Vec<f64>) -> Self {
        assert_eq!(
            disps.len(),
            vels.len(),
            "displacement/velocity count mismatch"
        );
        assert_eq!(
            disps.len(),
            accels.len() + 1,
            "displacement/acceleration count mismatch"
        );
        assert!(!disps.is_empty(), "profile requires at least one sample");
        let length = *disps.last().expect("nonempty");
        Self {
            disps,
            vels,
            accels,
            length,
        }
    }

    pub fn get(&self, displacement: f64) -> DualNum {
        match search(&self.disps, displacement) {
            Ok(index) if index >= self.disps.len() - 1 => {
                DualNum::new([displacement, self.vels[index], 0.0])
            }
            Ok(index) => DualNum::new([displacement, self.vels[index], self.accels[index]]),
            Err(0) => DualNum::new([displacement, self.vels[0], 0.0]),
            Err(index) if index >= self.disps.len() => {
                DualNum::new([displacement, *self.vels.last().expect("nonempty"), 0.0])
            }
            Err(index) => {
                let dx = displacement - self.disps[index - 1];
                let v0 = self.vels[index - 1];
                let acceleration = self.accels[index - 1];
                DualNum::new([
                    displacement,
                    (v0 * v0 + 2.0 * acceleration * dx).sqrt(),
                    acceleration,
                ])
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct TimeProfile {
    pub disp_profile: DisplacementProfile,
    pub times: Vec<f64>,
    pub duration: f64,
}

impl TimeProfile {
    pub fn new(disp_profile: DisplacementProfile) -> Self {
        let mut times = vec![0.0];
        for index in 0..disp_profile.accels.len() {
            let next = times.last().copied().expect("nonempty")
                + if disp_profile.accels[index] == 0.0 {
                    (disp_profile.disps[index + 1] - disp_profile.disps[index])
                        / disp_profile.vels[index]
                } else {
                    (disp_profile.vels[index + 1] - disp_profile.vels[index])
                        / disp_profile.accels[index]
                };
            times.push(next);
        }
        let duration = *times.last().expect("nonempty");
        Self {
            disp_profile,
            times,
            duration,
        }
    }

    pub fn get(&self, time: f64) -> DualNum {
        match search(&self.times, time) {
            Ok(index) if index >= self.times.len() - 1 => DualNum::new([
                self.disp_profile.disps[index],
                self.disp_profile.vels[index],
                0.0,
            ]),
            Ok(index) => DualNum::new([
                self.disp_profile.disps[index],
                self.disp_profile.vels[index],
                self.disp_profile.accels[index],
            ]),
            Err(0) => {
                let velocity = self.disp_profile.vels[0];
                DualNum::new([velocity * time, velocity, 0.0])
            }
            Err(index) if index >= self.times.len() => {
                let velocity = *self.disp_profile.vels.last().expect("nonempty");
                DualNum::new([
                    self.disp_profile.length + velocity * (time - self.duration),
                    velocity,
                    0.0,
                ])
            }
            Err(index) => {
                let dt = time - self.times[index - 1];
                let x0 = self.disp_profile.disps[index - 1];
                let v0 = self.disp_profile.vels[index - 1];
                let acceleration = self.disp_profile.accels[index - 1];
                DualNum::new([
                    (0.5 * acceleration * dt + v0) * dt + x0,
                    acceleration * dt + v0,
                    acceleration,
                ])
            }
        }
    }

    pub fn inverse(&self, displacement: f64) -> f64 {
        match search(&self.disp_profile.disps, displacement) {
            Ok(index) => self.times[index],
            Err(0) => 0.0,
            Err(index) if index >= self.times.len() => self.duration,
            Err(index) => {
                let dx = displacement - self.disp_profile.disps[index - 1];
                let t0 = self.times[index - 1];
                let v0 = self.disp_profile.vels[index - 1];
                let acceleration = self.disp_profile.accels[index - 1];
                if acceleration == 0.0 {
                    t0 + dx / v0
                } else {
                    let root = ((v0 * v0 / acceleration + 2.0 * dx) / acceleration)
                        .sqrt()
                        .copysign(acceleration);
                    t0 + root - v0 / acceleration
                }
            }
        }
    }
}

fn search(values: &[f64], query: f64) -> Result<usize, usize> {
    values.binary_search_by(|value| value.total_cmp(&query))
}

fn range(begin: f64, end: f64, samples: usize) -> Vec<f64> {
    assert!(samples >= 2, "at least two samples are required");
    let dx = (end - begin) / (samples - 1) as f64;
    (0..samples)
        .map(|index| begin + dx * index as f64)
        .collect()
}

fn forward_profile(
    disps: &[f64],
    begin_vel: f64,
    max_vels: &[f64],
    max_accels: &[f64],
) -> DisplacementProfile {
    assert!(begin_vel >= 0.0, "beginning velocity must be non-negative");
    assert!(max_vels.iter().all(|velocity| *velocity > 0.0));
    assert!(max_accels.iter().all(|acceleration| *acceleration > 0.0));
    assert_eq!(max_vels.len(), max_accels.len());
    assert_eq!(disps.len(), max_vels.len() + 1);

    let mut new_disps = vec![0.0];
    let mut vels = vec![begin_vel];
    let mut accels = Vec::new();
    let mut begin_disp = disps[0];

    for ((&max_vel, &max_accel), &end_disp) in
        max_vels.iter().zip(max_accels).zip(disps.iter().skip(1))
    {
        let begin_vel = *vels.last().expect("nonempty");
        if begin_vel >= max_vel {
            new_disps.push(end_disp);
            vels.push(max_vel);
            accels.push(0.0);
        } else {
            let end_vel =
                (begin_vel * begin_vel + 2.0 * max_accel * (end_disp - begin_disp)).sqrt();
            if end_vel <= max_vel {
                new_disps.push(end_disp);
                vels.push(end_vel);
                accels.push(max_accel);
            } else {
                let accel_dx = (max_vel * max_vel - begin_vel * begin_vel) / (2.0 * max_accel);
                new_disps.push(begin_disp + accel_dx);
                vels.push(max_vel);
                accels.push(max_accel);
                new_disps.push(end_disp);
                vels.push(max_vel);
                accels.push(0.0);
            }
        }
        begin_disp = end_disp;
    }
    DisplacementProfile::new(new_disps, vels, accels)
}

fn backward_profile(
    disps: &[f64],
    max_vels: &[f64],
    end_vel: f64,
    min_accels: &[f64],
) -> DisplacementProfile {
    assert!(end_vel >= 0.0, "ending velocity must be non-negative");
    let length = *disps.last().expect("nonempty");
    let reversed_disps: Vec<f64> = disps.iter().rev().map(|disp| length - disp).collect();
    let reversed_vels: Vec<f64> = max_vels.iter().rev().copied().collect();
    let reversed_accels: Vec<f64> = min_accels.iter().rev().map(|accel| -accel).collect();
    let forward = forward_profile(&reversed_disps, end_vel, &reversed_vels, &reversed_accels);
    DisplacementProfile::new(
        forward
            .disps
            .iter()
            .map(|disp| forward.length - disp)
            .rev()
            .collect(),
        forward.vels.iter().rev().copied().collect(),
        forward.accels.iter().rev().map(|accel| -accel).collect(),
    )
}

fn merge_profiles(first: DisplacementProfile, second: DisplacementProfile) -> DisplacementProfile {
    let mut disps = vec![0.0];
    let mut vels = vec![first.vels[0].min(second.vels[0])];
    let mut accels = Vec::new();
    let mut last_min_first = first.vels[0] < second.vels[0];
    let (mut i, mut j) = (1, 1);

    while i < first.disps.len() && j < second.disps.len() {
        let end_disp = first.disps[i].min(second.disps[j]);
        let accel1 = first.accels[i - 1];
        let accel2 = second.accels[j - 1];
        let (end_vel1, end_vel2) = if first.disps[i] == second.disps[j] {
            let velocities = (first.vels[i], second.vels[j]);
            i += 1;
            j += 1;
            velocities
        } else if first.disps[i] < second.disps[j] {
            let velocities = (
                first.vels[i],
                (second.vels[j] * second.vels[j]
                    - 2.0 * accel2 * (second.disps[j] - first.disps[i]))
                    .max(0.0)
                    .sqrt(),
            );
            i += 1;
            velocities
        } else {
            let velocities = (
                (first.vels[i] * first.vels[i] - 2.0 * accel1 * (first.disps[i] - second.disps[j]))
                    .max(0.0)
                    .sqrt(),
                second.vels[j],
            );
            j += 1;
            velocities
        };

        let min_first = end_vel1 < end_vel2;
        if min_first == last_min_first {
            disps.push(end_disp);
            if min_first {
                vels.push(end_vel1);
                accels.push(accel1);
            } else {
                vels.push(end_vel2);
                accels.push(accel2);
            }
        } else if accel1 == accel2 {
            disps.push(end_disp);
            vels.push(end_vel1.min(end_vel2));
            accels.push(accel1);
        } else {
            let dx = (end_vel2 * end_vel2 - end_vel1 * end_vel1) / (2.0 * (accel2 - accel1));
            disps.push(end_disp - dx);
            vels.push((end_vel1 * end_vel1 - 2.0 * accel1 * dx).sqrt());
            accels.push(accel1.max(accel2));
            disps.push(end_disp);
            vels.push(end_vel1.min(end_vel2));
            accels.push(accel1.min(accel2));
        }
        last_min_first = min_first;
    }
    DisplacementProfile::new(disps, vels, accels)
}

/// Exact acceleration-limited profile used by both straight paths and turns.
pub fn constant_profile(
    length: f64,
    begin_end_vel: f64,
    max_vel: f64,
    min_accel: f64,
    max_accel: f64,
) -> DisplacementProfile {
    assert!(length > 0.0, "profile length must be positive");
    assert!(
        begin_end_vel >= 0.0,
        "begin/end velocity must be non-negative"
    );
    let disps = range(0.0, length, 2);
    let forward = forward_profile(&disps, begin_end_vel, &[max_vel], &[max_accel]);
    let backward = backward_profile(&disps, &[max_vel], begin_end_vel, &[min_accel]);
    merge_profiles(forward, backward)
}

/// A straight position line with a constant robot heading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StraightPath {
    pub begin_pose: Pose2d,
    pub end_position: Vector2d,
    pub direction: Vector2d,
    pub length: f64,
}

impl StraightPath {
    pub fn new(begin_pose: Pose2d, end_position: Vector2d) -> Self {
        let difference = end_position - begin_pose.position;
        let length = difference.norm();
        assert!(length > 0.0, "straight path length must be positive");
        Self {
            begin_pose,
            end_position,
            direction: difference / length,
            length,
        }
    }

    pub fn get(&self, displacement: f64, size: usize) -> Pose2dDual {
        let parameter = DualNum::variable(displacement, size);
        Pose2dDual::new(
            Vector2dDual::new(
                parameter * self.direction.x + self.begin_pose.position.x,
                parameter * self.direction.y + self.begin_pose.position.y,
            ),
            Rotation2dDual::constant(self.begin_pose.heading, size),
        )
    }

    pub fn time_trajectory(&self, params: &Params) -> TimeTrajectory {
        let sample = self.get(self.length / 2.0, 2);
        let wheel_limit = params
            .kinematics()
            .wheel_velocity_limit(sample, params.max_wheel_vel);
        let angular_velocity = sample.heading.velocity().value();
        let angular_limit = (params.max_ang_vel / angular_velocity).abs();
        let max_velocity = wheel_limit.min(angular_limit);
        let profile = constant_profile(
            self.length,
            0.0,
            max_velocity,
            params.min_profile_accel,
            params.max_profile_accel,
        );
        TimeTrajectory::new(*self, TimeProfile::new(profile))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct TimeTrajectory {
    pub path: StraightPath,
    pub profile: TimeProfile,
    pub duration: f64,
}

impl TimeTrajectory {
    pub fn new(path: StraightPath, profile: TimeProfile) -> Self {
        let duration = profile.duration;
        Self {
            path,
            profile,
            duration,
        }
    }

    pub fn get(&self, time: f64) -> Pose2dDual {
        let displacement = self.profile.get(time);
        self.path.get(displacement.value(), 3).reparam(displacement)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnConstraints {
    pub max_ang_vel: f64,
    pub min_ang_accel: f64,
    pub max_ang_accel: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TimeTurn {
    pub begin_pose: Pose2d,
    pub angle: f64,
    pub constraints: TurnConstraints,
    pub profile: TimeProfile,
    pub duration: f64,
    pub reversed: bool,
}

impl TimeTurn {
    pub fn new(begin_pose: Pose2d, angle: f64, constraints: TurnConstraints) -> Self {
        let profile = TimeProfile::new(constant_profile(
            angle.abs(),
            0.0,
            constraints.max_ang_vel,
            constraints.min_ang_accel,
            constraints.max_ang_accel,
        ));
        let duration = profile.duration;
        Self {
            begin_pose,
            angle,
            constraints,
            profile,
            duration,
            reversed: angle < 0.0,
        }
    }

    pub fn get(&self, time: f64) -> Pose2dDual {
        let displacement = self.profile.get(time);
        let angle = if self.reversed {
            -displacement
        } else {
            displacement
        };
        Pose2dDual::new(
            Vector2dDual::constant(self.begin_pose.position, displacement.len()),
            Rotation2dDual::exp(angle) * self.begin_pose.heading,
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActionFrame {
    pub localizer_input: LocalizerInput,
    pub voltage_volts: f64,
}

impl ActionFrame {
    pub const fn new(localizer_input: LocalizerInput, voltage_volts: f64) -> Self {
        Self {
            localizer_input,
            voltage_volts,
        }
    }
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct ActionOutput {
    pub run_again: bool,
    pub motor_powers: MotorPower,
    pub telemetry: TelemetryPacket,
    pub messages: Vec<RecorderMessage>,
}

impl ActionOutput {
    fn running() -> Self {
        Self {
            run_again: true,
            ..Self::default()
        }
    }

    fn completed() -> Self {
        Self::default()
    }

    fn append(&mut self, mut other: Self) {
        self.run_again = other.run_again;
        self.motor_powers = other.motor_powers;
        self.telemetry.append(&mut other.telemetry);
        self.messages.append(&mut other.messages);
    }
}

pub trait Action: Send {
    /// Returns `run_again = true` when this action should run on the next loop.
    fn run(
        &mut self,
        drive: &mut MecanumDrive,
        frame: &ActionFrame,
    ) -> Result<ActionOutput, LocalizerError>;

    fn preview(&self) -> Canvas {
        Canvas::default()
    }
}

pub struct SequentialAction {
    initial_actions: Vec<Box<dyn Action>>,
    next_action: usize,
}

impl SequentialAction {
    pub fn new(actions: Vec<Box<dyn Action>>) -> Self {
        Self {
            initial_actions: actions,
            next_action: 0,
        }
    }

    pub fn empty() -> Self {
        Self::new(Vec::new())
    }

    pub fn len(&self) -> usize {
        self.initial_actions.len()
    }

    pub fn is_empty(&self) -> bool {
        self.initial_actions.is_empty()
    }
}

impl Action for SequentialAction {
    fn run(
        &mut self,
        drive: &mut MecanumDrive,
        frame: &ActionFrame,
    ) -> Result<ActionOutput, LocalizerError> {
        let mut combined = ActionOutput::completed();
        while self.next_action < self.initial_actions.len() {
            let output = self.initial_actions[self.next_action].run(drive, frame)?;
            let run_again = output.run_again;
            combined.append(output);
            if run_again {
                combined.run_again = true;
                return Ok(combined);
            }
            self.next_action += 1;
        }
        combined.run_again = false;
        Ok(combined)
    }

    fn preview(&self) -> Canvas {
        let mut canvas = Canvas::default();
        for action in &self.initial_actions {
            canvas.append(&mut action.preview());
        }
        canvas
    }
}

pub struct FollowTrajectoryAction {
    pub time_trajectory: TimeTrajectory,
    begin_seconds: Option<f64>,
    x_points: Vec<f64>,
    y_points: Vec<f64>,
}

impl FollowTrajectoryAction {
    pub fn new(time_trajectory: TimeTrajectory) -> Self {
        let samples = ((time_trajectory.path.length / 2.0).ceil() as usize).max(2);
        let displacements = range(0.0, time_trajectory.path.length, samples);
        let mut x_points = Vec::with_capacity(samples);
        let mut y_points = Vec::with_capacity(samples);
        for displacement in displacements {
            let pose = time_trajectory.path.get(displacement, 1).value();
            x_points.push(pose.position.x);
            y_points.push(pose.position.y);
        }
        Self {
            time_trajectory,
            begin_seconds: None,
            x_points,
            y_points,
        }
    }
}

impl Action for FollowTrajectoryAction {
    fn run(
        &mut self,
        drive: &mut MecanumDrive,
        frame: &ActionFrame,
    ) -> Result<ActionOutput, LocalizerError> {
        let now = frame.localizer_input.timestamp_seconds();
        let begin = *self.begin_seconds.get_or_insert(now);
        let time = now - begin;
        if time >= self.time_trajectory.duration {
            return Ok(ActionOutput::completed());
        }

        let target = self.time_trajectory.get(time);
        let mut output = run_target(drive, target, frame)?;
        output.telemetry.put("x", drive.pose().position.x);
        output.telemetry.put("y", drive.pose().position.y);
        output.telemetry.put(
            "heading (deg)",
            drive.pose().heading.to_double().to_degrees(),
        );
        let error = target.value().minus_exp(drive.pose());
        output.telemetry.put("xError", error.position.x);
        output.telemetry.put("yError", error.position.y);
        output
            .telemetry
            .put("headingError (deg)", error.heading.to_double().to_degrees());

        drive.draw_pose_history(&mut output.telemetry.canvas);
        output.telemetry.canvas.set_stroke("#4CAF50");
        draw_robot(&mut output.telemetry.canvas, target.value());
        output.telemetry.canvas.set_stroke("#3F51B5");
        draw_robot(&mut output.telemetry.canvas, drive.pose());
        output.telemetry.canvas.set_stroke("#4CAF50FF");
        output.telemetry.canvas.set_stroke_width(1.0);
        output
            .telemetry
            .canvas
            .stroke_polyline(&self.x_points, &self.y_points);
        Ok(output)
    }

    fn preview(&self) -> Canvas {
        let mut canvas = Canvas::default();
        canvas.set_stroke("#4CAF507A");
        canvas.set_stroke_width(1.0);
        canvas.stroke_polyline(&self.x_points, &self.y_points);
        canvas
    }
}

pub struct TurnAction {
    pub turn: TimeTurn,
    begin_seconds: Option<f64>,
}

impl TurnAction {
    pub fn new(turn: TimeTurn) -> Self {
        Self {
            turn,
            begin_seconds: None,
        }
    }
}

impl Action for TurnAction {
    fn run(
        &mut self,
        drive: &mut MecanumDrive,
        frame: &ActionFrame,
    ) -> Result<ActionOutput, LocalizerError> {
        let now = frame.localizer_input.timestamp_seconds();
        let begin = *self.begin_seconds.get_or_insert(now);
        let time = now - begin;
        if time >= self.turn.duration {
            return Ok(ActionOutput::completed());
        }

        let target = self.turn.get(time);
        let mut output = run_target(drive, target, frame)?;
        drive.draw_pose_history(&mut output.telemetry.canvas);
        output.telemetry.canvas.set_stroke("#4CAF50");
        draw_robot(&mut output.telemetry.canvas, target.value());
        output.telemetry.canvas.set_stroke("#3F51B5");
        draw_robot(&mut output.telemetry.canvas, drive.pose());
        output.telemetry.canvas.set_stroke("#7C4DFFFF");
        output.telemetry.canvas.fill_circle(
            self.turn.begin_pose.position.x,
            self.turn.begin_pose.position.y,
            2.0,
        );
        Ok(output)
    }

    fn preview(&self) -> Canvas {
        let mut canvas = Canvas::default();
        canvas.set_stroke("#7C4DFF7A");
        canvas.fill_circle(
            self.turn.begin_pose.position.x,
            self.turn.begin_pose.position.y,
            2.0,
        );
        canvas
    }
}

fn run_target(
    drive: &mut MecanumDrive,
    target: Pose2dDual,
    frame: &ActionFrame,
) -> Result<ActionOutput, LocalizerError> {
    let timestamp_nanos = frame.localizer_input.timestamp_nanos();
    let mut output = ActionOutput::running();
    if let Some(message) = drive.target_pose_writer.write(
        PoseMessage::new(timestamp_nanos, target.value()),
        timestamp_nanos,
    ) {
        output.messages.push(message);
    }

    let update = drive.update_pose_estimate(&frame.localizer_input)?;
    output.messages.extend(update.messages);
    let robot_velocity = update.velocity.unwrap_or_else(PoseVelocity2d::zero);
    let command = drive
        .params
        .controller()
        .compute(target, drive.pose(), robot_velocity);
    if let Some(message) = drive.drive_command_writer.write_drive_command(
        DriveCommandMessage::new(timestamp_nanos, command),
        timestamp_nanos,
    ) {
        output.messages.push(message);
    }

    let wheel_velocities = drive.params.kinematics().inverse(command);
    let feedforward = MotorFeedforward::new(
        drive.params.ks,
        drive.params.kv / drive.params.in_per_tick,
        drive.params.ka / drive.params.in_per_tick,
    );
    let powers = MotorPower::new(
        feedforward.compute_dual(wheel_velocities.left_front) / frame.voltage_volts,
        feedforward.compute_dual(wheel_velocities.left_back) / frame.voltage_volts,
        feedforward.compute_dual(wheel_velocities.right_back) / frame.voltage_volts,
        feedforward.compute_dual(wheel_velocities.right_front) / frame.voltage_volts,
    );
    output.motor_powers = powers;
    if let Some(message) = drive.mecanum_command_writer.write_mecanum_command(
        MecanumCommandMessage::new(
            timestamp_nanos,
            frame.voltage_volts,
            powers.left_front,
            powers.left_back,
            powers.right_back,
            powers.right_front,
        ),
        timestamp_nanos,
    ) {
        output.messages.push(message);
    }
    Ok(output)
}

/// Builder for the trajectory surface used by this project's OpModes: straight
/// constant-heading strafes and time-profiled turns, composed sequentially.
pub struct TrajectoryActionBuilder {
    last_pose: Pose2d,
    params: Params,
    actions: Vec<Box<dyn Action>>,
}

impl TrajectoryActionBuilder {
    pub fn new(begin_pose: Pose2d, params: Params) -> Self {
        Self {
            last_pose: begin_pose,
            params,
            actions: Vec::new(),
        }
    }

    pub fn strafe_to_constant_heading(mut self, position: Vector2d) -> Self {
        let path = StraightPath::new(self.last_pose, position);
        let trajectory = path.time_trajectory(&self.params);
        self.last_pose = Pose2d::from_parts(position, self.last_pose.heading);
        self.actions
            .push(Box::new(FollowTrajectoryAction::new(trajectory)));
        self
    }

    pub fn turn(mut self, angle: f64) -> Self {
        let turn = TimeTurn::new(self.last_pose, angle, self.params.turn_constraints());
        self.last_pose =
            Pose2d::from_parts(self.last_pose.position, self.last_pose.heading + angle);
        self.actions.push(Box::new(TurnAction::new(turn)));
        self
    }

    pub fn turn_to(self, heading: f64) -> Self {
        let angle = Rotation2d::exp(heading) - self.last_pose.heading;
        self.turn(angle)
    }

    pub fn build(self) -> SequentialAction {
        SequentialAction::new(self.actions)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::roadrunner::localizer::{DriveLocalizerSample, LocalizerUpdate, RawEncoderSample};

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-8, "{actual} != {expected}");
    }

    fn sample(seconds: f64) -> LocalizerInput {
        LocalizerInput::drive(DriveLocalizerSample {
            timestamp_seconds: seconds,
            timestamp_nanos: (seconds * 1e9) as i64,
            encoders: [RawEncoderSample::new(0, Some(0)); 4],
            imu: None,
        })
    }

    fn drive() -> MecanumDrive {
        MecanumDrive::new(Pose2d::default(), &sample(0.0), false).unwrap()
    }

    #[test]
    fn teleop_conversion_preserves_units_signs_and_scaling() {
        let speed = drivetrain_spec::DRIVE_FREE_SPEED_IN_PER_SEC;
        let forward = teleop_command_to_velocity(1.0, 0.0, 0.0);
        close(forward.linear_vel.x, speed);
        close(forward.linear_vel.y, 0.0);
        close(forward.ang_vel, 0.0);

        let strafe = teleop_command_to_velocity(0.0, 1.0, 0.0);
        close(strafe.linear_vel.y, -speed);
        let turn = teleop_command_to_velocity(0.0, 0.0, 1.0);
        close(
            turn.ang_vel,
            -speed / (drivetrain_spec::turn_radius_cm() / 2.54),
        );
        close(
            teleop_command_to_velocity(0.5, 0.0, 0.0).linear_vel.x,
            forward.linear_vel.x / 2.0,
        );
        assert_eq!(
            teleop_command_to_velocity(0.0, 0.0, 0.0),
            PoseVelocity2d::zero()
        );
    }

    #[test]
    fn direct_power_normalization_preserves_mixed_sign_ratios() {
        let mut drive = drive();
        let powers = drive.set_drive_powers(PoseVelocity2d::new(1.0, 3.0, 0.0));
        assert!(powers.all().iter().all(|power| power.abs() <= 1.0 + 1e-12));
        assert!(powers.left_front < 0.0 && powers.right_back < 0.0);
        assert!(powers.left_back > 0.0 && powers.right_front > 0.0);
        close(powers.left_front / powers.left_back, (-2.0) / 4.0);
        assert_eq!(
            drive.last_commanded_velocity,
            Some(PoseVelocity2d::new(1.0, 3.0, 0.0))
        );
    }

    #[test]
    fn hardware_initialization_reuses_drive_polarity() {
        let initialization = drive().initialization();
        assert_eq!(
            initialization.motor_reversed,
            [
                driveconfig::FL_REVERSED,
                driveconfig::BL_REVERSED,
                driveconfig::BR_REVERSED,
                driveconfig::FR_REVERSED,
            ]
        );
        assert!(initialization.zero_power_brake);
        assert!(initialization.reset_imu_yaw);
        assert_eq!(initialization.imu_init_timeout_ms, 1500);
    }

    #[test]
    fn constant_profiles_start_and_end_at_rest_and_hit_velocity_limit() {
        let profile = constant_profile(100.0, 0.0, 20.0, -30.0, 40.0);
        close(profile.vels[0], 0.0);
        close(*profile.vels.last().unwrap(), 0.0);
        close(profile.disps.last().copied().unwrap(), 100.0);
        assert!(
            profile
                .vels
                .iter()
                .any(|velocity| (*velocity - 20.0).abs() < 1e-9)
        );
        let time_profile = TimeProfile::new(profile);
        assert!(time_profile.duration > 5.0);
        close(time_profile.get(0.0)[1], 0.0);
        close(time_profile.get(time_profile.duration)[1], 0.0);
        close(time_profile.inverse(100.0), time_profile.duration);
    }

    #[test]
    fn short_constant_profiles_are_triangular() {
        let profile = constant_profile(1.0, 0.0, 20.0, -30.0, 40.0);
        let peak = profile.vels.iter().copied().fold(0.0_f64, f64::max);
        assert!(peak < 20.0);
        close(profile.disps.last().copied().unwrap(), 1.0);
    }

    #[test]
    fn straight_constant_heading_trajectory_reaches_requested_pose() {
        let begin = Pose2d::new(2.0, 3.0, 0.4);
        let end = Vector2d::new(-4.0, 8.0);
        let path = StraightPath::new(begin, end);
        let trajectory = path.time_trajectory(&Params::default());
        close(trajectory.duration, trajectory.profile.duration);
        let start = trajectory.get(0.0).value();
        close(start.position.x, begin.position.x);
        close(start.position.y, begin.position.y);
        close(start.heading.log(), begin.heading.log());
        let finish = trajectory.get(trajectory.duration).value();
        close(finish.position.x, end.x);
        close(finish.position.y, end.y);
        close(finish.heading.log(), begin.heading.log());
    }

    #[test]
    fn negative_turn_reverses_profile_derivatives() {
        let turn = TimeTurn::new(
            Pose2d::default(),
            -1.0,
            Params::default().turn_constraints(),
        );
        let beginning = turn.get(0.0);
        assert!(beginning.velocity().value().ang_vel <= 0.0);
        let finish = turn.get(turn.duration).value();
        close(finish.heading.log(), -1.0);
        assert!(turn.reversed);
    }

    #[test]
    fn action_builder_composes_strafes_and_turns() {
        let action = drive()
            .action_builder(Pose2d::default())
            .strafe_to_constant_heading(Vector2d::new(5.0, 0.0))
            .turn_to(1.0)
            .build();
        assert_eq!(action.len(), 2);
        assert!(!action.preview().commands.is_empty());
    }

    #[test]
    fn follow_action_runs_then_stops_all_motors() {
        let mut drive = drive();
        let mut action = drive
            .action_builder(Pose2d::default())
            .strafe_to_constant_heading(Vector2d::new(12.0, 0.0))
            .build();
        let first = action
            .run(&mut drive, &ActionFrame::new(sample(1.0), 12.6))
            .unwrap();
        assert!(first.run_again);
        assert!(
            first
                .motor_powers
                .all()
                .iter()
                .any(|power| power.abs() > 0.0)
        );
        assert!(!first.telemetry.values.is_empty());

        let duration = 10.0;
        let last = action
            .run(&mut drive, &ActionFrame::new(sample(1.0 + duration), 12.6))
            .unwrap();
        assert!(!last.run_again);
        assert_eq!(last.motor_powers, MotorPower::zero());
    }

    #[test]
    fn push_detection_debounces_releases_and_honors_manual_anchor() {
        let mut drive = drive();
        drive.last_commanded_velocity = Some(PoseVelocity2d::zero());
        drive.last_measured_velocity = Some(PoseVelocity2d::new(1.0, 0.0, 0.0));
        drive.update_push_state(1_000_000_000);
        assert!(!drive.is_being_pushed);
        drive.update_push_state(1_150_000_000);
        assert!(drive.is_being_pushed);

        drive.last_measured_velocity = Some(PoseVelocity2d::zero());
        drive.update_push_state(1_200_000_000);
        assert!(drive.is_being_pushed);
        drive.update_push_state(2_000_000_000);
        assert!(!drive.is_being_pushed);

        drive.set_anchor_manual(true);
        assert!(drive.is_being_pushed);
        drive.update_push_state(2_100_000_000);
        assert!(drive.is_being_pushed);
    }

    struct AddOneCorrector;
    impl PoseCorrector for AddOneCorrector {
        fn correct(
            &mut self,
            rr_pose: Pose2d,
            _rr_velocity: Option<PoseVelocity2d>,
            _timestamp_nanos: i64,
        ) -> Pose2d {
            Pose2d::new(
                rr_pose.position.x + 1.0,
                rr_pose.position.y,
                rr_pose.heading.log(),
            )
        }
    }

    #[test]
    fn vision_correction_is_master_gated_and_pose_history_is_bounded() {
        let mut drive = drive();
        drive.set_pose_corrector(Box::new(AddOneCorrector));
        drive.update_pose_estimate(&sample(1.0)).unwrap();
        close(drive.pose().position.x, 0.0);
        drive.vision_correction_enabled = true;
        for index in 0..105 {
            drive
                .update_pose_estimate(&sample(2.0 + index as f64 * 0.001))
                .unwrap();
        }
        assert_eq!(drive.pose_history().len(), 100);
        assert!(drive.pose().position.x > 0.0);
    }

    /// Ensures custom localizers retain the nullable-velocity interface.
    struct NullVelocityLocalizer(Pose2d);
    impl Localizer for NullVelocityLocalizer {
        fn set_pose(&mut self, pose: Pose2d) {
            self.0 = pose;
        }
        fn get_pose(&self) -> Pose2d {
            self.0
        }
        fn update(
            &mut self,
            _input: &LocalizerInput,
            _model: DriveModel,
        ) -> Result<LocalizerUpdate, LocalizerError> {
            Ok(LocalizerUpdate::new(None, None))
        }
    }

    #[test]
    fn custom_localizer_may_report_no_velocity() {
        let mut drive = MecanumDrive::from_localizer(
            Params::default(),
            Box::new(NullVelocityLocalizer(Pose2d::default())),
            false,
            None,
        );
        let update = drive.update_pose_estimate(&sample(1.0)).unwrap();
        assert_eq!(update.velocity, None);
    }
}
