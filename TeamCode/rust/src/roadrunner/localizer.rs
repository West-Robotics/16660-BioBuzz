//! Hardware-neutral localizers and FTC encoder overflow recovery.
//!
//! Raw samples are supplied by the platform adapter. The localizers return all
//! recorder messages as data and never access Android clocks or hardware.

use std::error::Error;
use std::fmt;

use crate::driveconfig;
use crate::drivetrain_spec;

use super::geometry::{DualNum, Pose2d, PoseVelocity2d, Rotation2d, Twist2d, Vector2d};
use super::kinematics::{
    DeadWheelKinematics, MecanumKinematics, WheelIncrements, WheelSpec, signed,
};
use super::messages::{
    DeadWheelLocalizerInputsMessage, MecanumLocalizerInputsMessage, Message, RecorderMessage,
};

pub const CPS_STEP: i32 = 0x10000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncoderDirection {
    Forward,
    Reverse,
}

/// The extra encoder reversal that cancels Road Runner's raw-encoder reversal
/// for a reversed motor, leaving SDK-adjusted drive counts positive forward.
pub const fn drive_encoder_direction(motor_reversed: bool) -> EncoderDirection {
    if motor_reversed {
        EncoderDirection::Reverse
    } else {
        EncoderDirection::Forward
    }
}

/// Values read directly from an FTC motor before `RawEncoder` direction logic.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RawEncoderSample {
    pub position: i32,
    pub velocity: Option<i32>,
}

impl RawEncoderSample {
    pub const fn new(position: i32, velocity: Option<i32>) -> Self {
        Self { position, velocity }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PositionVelocityPair {
    pub position: i32,
    pub velocity: Option<i32>,
    pub raw_position: i32,
    pub raw_velocity: Option<i32>,
}

impl PositionVelocityPair {
    pub const fn new(
        position: i32,
        velocity: Option<i32>,
        raw_position: i32,
        raw_velocity: Option<i32>,
    ) -> Self {
        Self {
            position,
            velocity,
            raw_position,
            raw_velocity,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawEncoder {
    pub motor_reversed: bool,
    pub direction: EncoderDirection,
}

impl RawEncoder {
    pub const fn new(motor_reversed: bool, direction: EncoderDirection) -> Self {
        Self {
            motor_reversed,
            direction,
        }
    }

    fn apply_direction(&self, value: i32) -> i32 {
        let mut value = value;
        if self.motor_reversed {
            value = value.wrapping_neg();
        }
        if self.direction == EncoderDirection::Reverse {
            value = value.wrapping_neg();
        }
        value
    }

    pub fn read(&self, sample: RawEncoderSample) -> PositionVelocityPair {
        PositionVelocityPair::new(
            self.apply_direction(sample.position),
            sample
                .velocity
                .map(|velocity| self.apply_direction(velocity)),
            sample.position,
            sample.velocity,
        )
    }
}

#[derive(Debug, Clone)]
struct RollingThreeMedian {
    history: [f64; 3],
    index: usize,
}

impl RollingThreeMedian {
    fn new() -> Self {
        Self {
            history: [0.0; 3],
            index: 0,
        }
    }

    fn update(&mut self, value: f64) -> f64 {
        self.history[self.index] = value;
        self.index = (self.index + 1) % 3;
        kotlin_max(
            kotlin_min(self.history[0], self.history[1]),
            kotlin_min(
                kotlin_max(self.history[0], self.history[1]),
                self.history[2],
            ),
        )
    }
}

fn kotlin_min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.min(b)
    }
}

fn kotlin_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

/// Recovers upper velocity bits transmitted as a 16-bit Expansion Hub value.
pub fn inverse_overflow(input: i32, estimate: f64) -> i32 {
    let mut real = input & 0xffff;
    real = real.wrapping_add((real % 20 / 4).wrapping_mul(CPS_STEP));
    let correction = ((estimate - real as f64) / (5.0 * CPS_STEP as f64)).round_ties_even() as i32;
    real.wrapping_add(correction.wrapping_mul(5).wrapping_mul(CPS_STEP))
}

#[derive(Debug, Clone)]
pub struct OverflowEncoder {
    pub encoder: RawEncoder,
    last_position: i32,
    last_update_seconds: f64,
    velocity_estimate: RollingThreeMedian,
}

impl OverflowEncoder {
    /// Reads the initial position immediately, matching the FTC support class.
    pub fn new(encoder: RawEncoder, initial: RawEncoderSample, timestamp_seconds: f64) -> Self {
        let initial = encoder.read(initial);
        Self {
            encoder,
            last_position: initial.position,
            last_update_seconds: timestamp_seconds,
            velocity_estimate: RollingThreeMedian::new(),
        }
    }

    pub fn read(
        &mut self,
        sample: RawEncoderSample,
        timestamp_seconds: f64,
    ) -> PositionVelocityPair {
        let pair = self.encoder.read(sample);
        let dt = timestamp_seconds - self.last_update_seconds;
        let position_delta = pair.position.wrapping_sub(self.last_position);
        let estimate = self.velocity_estimate.update(position_delta as f64 / dt);

        self.last_position = pair.position;
        self.last_update_seconds = timestamp_seconds;

        PositionVelocityPair::new(
            pair.position,
            pair.velocity
                .map(|velocity| inverse_overflow(velocity, estimate)),
            pair.raw_position,
            pair.raw_velocity,
        )
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl ImuSample {
    pub const fn new(yaw: f64, pitch: f64, roll: f64) -> Self {
        Self { yaw, pitch, roll }
    }
}

/// Drive sample order is FL, BL, BR, FR, matching mecanum kinematics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveLocalizerSample {
    pub timestamp_seconds: f64,
    pub timestamp_nanos: i64,
    pub encoders: [RawEncoderSample; 4],
    pub imu: Option<ImuSample>,
}

/// Dead-wheel sample order is par0, par1, perp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadWheelLocalizerSample {
    pub timestamp_seconds: f64,
    pub timestamp_nanos: i64,
    pub encoders: [RawEncoderSample; 3],
    pub imu: Option<ImuSample>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LocalizerInput {
    Drive(DriveLocalizerSample),
    DeadWheel(DeadWheelLocalizerSample),
}

impl LocalizerInput {
    pub const fn drive(sample: DriveLocalizerSample) -> Self {
        Self::Drive(sample)
    }

    pub const fn dead_wheel(sample: DeadWheelLocalizerSample) -> Self {
        Self::DeadWheel(sample)
    }

    pub fn timestamp_seconds(&self) -> f64 {
        match self {
            Self::Drive(sample) => sample.timestamp_seconds,
            Self::DeadWheel(sample) => sample.timestamp_seconds,
        }
    }

    pub fn timestamp_nanos(&self) -> i64 {
        match self {
            Self::Drive(sample) => sample.timestamp_nanos,
            Self::DeadWheel(sample) => sample.timestamp_nanos,
        }
    }

    fn name(&self) -> &'static str {
        match self {
            Self::Drive(_) => "drive",
            Self::DeadWheel(_) => "dead-wheel",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveModel {
    pub in_per_tick: f64,
    pub lateral_in_per_tick: f64,
    pub track_width_ticks: f64,
}

impl DriveModel {
    pub fn kinematics(&self) -> MecanumKinematics {
        MecanumKinematics::new(
            self.in_per_tick * self.track_width_ticks,
            self.in_per_tick / self.lateral_in_per_tick,
        )
    }
}

impl Default for DriveModel {
    fn default() -> Self {
        Self {
            in_per_tick: drivetrain_spec::RR_IN_PER_TICK,
            lateral_in_per_tick: drivetrain_spec::RR_LATERAL_IN_PER_TICK,
            track_width_ticks: drivetrain_spec::RR_TRACK_WIDTH_TICKS,
        }
    }
}

/// Deliberately reproduces the current Kotlin three-argument degraded-model
/// call. With RR 1.0.1 this is `(trackWidth, wheelbase, lateralMultiplier)`, so
/// its effective track width is `(inPerTick + lateralInPerTick) / 2` and its
/// lateral multiplier is `trackWidthTicks`. This unusual model is not silently
/// replaced with the normal drive kinematics.
pub fn degraded_drive_kinematics(model: DriveModel) -> MecanumKinematics {
    MecanumKinematics::with_wheelbase(
        model.in_per_tick,
        model.lateral_in_per_tick,
        model.track_width_ticks,
    )
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalizerUpdate {
    pub velocity: Option<PoseVelocity2d>,
    pub message: Option<RecorderMessage>,
}

impl LocalizerUpdate {
    pub const fn new(velocity: Option<PoseVelocity2d>, message: Option<RecorderMessage>) -> Self {
        Self { velocity, message }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalizerError {
    pub expected: &'static str,
    pub actual: &'static str,
}

impl fmt::Display for LocalizerError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "wrong localizer input: expected {}, received {}",
            self.expected, self.actual
        )
    }
}

impl Error for LocalizerError {}

pub trait Localizer: Send {
    fn set_pose(&mut self, pose: Pose2d);
    fn get_pose(&self) -> Pose2d;
    fn update(
        &mut self,
        input: &LocalizerInput,
        model: DriveModel,
    ) -> Result<LocalizerUpdate, LocalizerError>;
}

/// Integration point for bounded, confidence-gated visual pose corrections.
pub trait PoseCorrector: Send {
    fn correct(
        &mut self,
        rr_pose: Pose2d,
        rr_velocity: Option<PoseVelocity2d>,
        timestamp_nanos: i64,
    ) -> Pose2d;
}

#[derive(Debug)]
pub struct DriveLocalizer {
    encoders: [OverflowEncoder; 4],
    imu_available: bool,
    last_positions: [i32; 4],
    last_heading: Rotation2d,
    last_update_seconds: f64,
    initialized: bool,
    pose: Pose2d,
}

impl DriveLocalizer {
    pub fn new(initial_pose: Pose2d, initial: &DriveLocalizerSample, imu_available: bool) -> Self {
        let reversed = [
            driveconfig::FL_REVERSED,
            driveconfig::BL_REVERSED,
            driveconfig::BR_REVERSED,
            driveconfig::FR_REVERSED,
        ];
        let make_encoder = |index: usize| {
            OverflowEncoder::new(
                RawEncoder::new(reversed[index], drive_encoder_direction(reversed[index])),
                initial.encoders[index],
                initial.timestamp_seconds,
            )
        };
        Self {
            encoders: [
                make_encoder(0),
                make_encoder(1),
                make_encoder(2),
                make_encoder(3),
            ],
            imu_available,
            last_positions: [0; 4],
            last_heading: Rotation2d::exp(0.0),
            last_update_seconds: -1.0,
            initialized: false,
            pose: initial_pose,
        }
    }

    fn wrong_input(input: &LocalizerInput) -> LocalizerError {
        LocalizerError {
            expected: "drive",
            actual: input.name(),
        }
    }
}

impl Localizer for DriveLocalizer {
    fn set_pose(&mut self, pose: Pose2d) {
        self.pose = pose;
    }

    fn get_pose(&self) -> Pose2d {
        self.pose
    }

    fn update(
        &mut self,
        input: &LocalizerInput,
        model: DriveModel,
    ) -> Result<LocalizerUpdate, LocalizerError> {
        let LocalizerInput::Drive(sample) = input else {
            return Err(Self::wrong_input(input));
        };
        let positions = [
            self.encoders[0].read(sample.encoders[0], sample.timestamp_seconds),
            self.encoders[1].read(sample.encoders[1], sample.timestamp_seconds),
            self.encoders[2].read(sample.encoders[2], sample.timestamp_seconds),
            self.encoders[3].read(sample.encoders[3], sample.timestamp_seconds),
        ];

        let use_imu = self.imu_available && sample.imu.is_some();
        let message = RecorderMessage::new(
            if use_imu {
                "MECANUM_LOCALIZER_INPUTS"
            } else {
                "MECANUM_LOCALIZER_INPUTS_DEGRADED"
            },
            Message::MecanumLocalizerInputs(MecanumLocalizerInputsMessage::new(
                sample.timestamp_nanos,
                positions[0],
                positions[1],
                positions[2],
                positions[3],
                if use_imu { sample.imu } else { None },
            )),
        );

        let heading;
        let heading_delta;
        if use_imu {
            heading = Rotation2d::exp(sample.imu.expect("checked above").yaw);
            if !self.initialized {
                self.initialized = true;
                self.last_positions = positions.map(|pair| pair.position);
                self.last_heading = heading;
                return Ok(LocalizerUpdate::new(
                    Some(PoseVelocity2d::zero()),
                    Some(message),
                ));
            }
            heading_delta = heading - self.last_heading;
            self.last_heading = heading;
        } else {
            heading = self.last_heading;
            let dt = if self.last_update_seconds < 0.0 {
                0.0
            } else {
                sample.timestamp_seconds - self.last_update_seconds
            };
            self.last_update_seconds = sample.timestamp_seconds;

            let velocity_increments = WheelIncrements::new(
                DualNum::new([
                    0.0,
                    positions[0].velocity.unwrap_or(0) as f64 * model.in_per_tick,
                ]),
                DualNum::new([
                    0.0,
                    positions[1].velocity.unwrap_or(0) as f64 * model.in_per_tick,
                ]),
                DualNum::new([
                    0.0,
                    positions[2].velocity.unwrap_or(0) as f64 * model.in_per_tick,
                ]),
                DualNum::new([
                    0.0,
                    positions[3].velocity.unwrap_or(0) as f64 * model.in_per_tick,
                ]),
            );
            let omega = degraded_drive_kinematics(model)
                .forward(velocity_increments)
                .velocity()
                .value()
                .ang_vel;

            if !self.initialized {
                self.initialized = true;
                self.last_positions = positions.map(|pair| pair.position);
                return Ok(LocalizerUpdate::new(
                    Some(PoseVelocity2d::zero()),
                    Some(message),
                ));
            }
            heading_delta = if dt > 0.0 { omega * dt } else { 0.0 };
        }

        let wheel_increments = WheelIncrements::new(
            DualNum::new([
                positions[0].position.wrapping_sub(self.last_positions[0]) as f64,
                positions[0].velocity.unwrap_or(0) as f64,
            ]) * model.in_per_tick,
            DualNum::new([
                positions[1].position.wrapping_sub(self.last_positions[1]) as f64,
                positions[1].velocity.unwrap_or(0) as f64,
            ]) * model.in_per_tick,
            DualNum::new([
                positions[2].position.wrapping_sub(self.last_positions[2]) as f64,
                positions[2].velocity.unwrap_or(0) as f64,
            ]) * model.in_per_tick,
            DualNum::new([
                positions[3].position.wrapping_sub(self.last_positions[3]) as f64,
                positions[3].velocity.unwrap_or(0) as f64,
            ]) * model.in_per_tick,
        );
        let twist = model.kinematics().forward(wheel_increments);

        self.last_positions = positions.map(|pair| pair.position);
        self.last_heading = heading;
        self.pose = self
            .pose
            .plus(Twist2d::new(twist.line.value(), heading_delta));

        Ok(LocalizerUpdate::new(
            Some(twist.velocity().value()),
            Some(message),
        ))
    }
}

#[derive(Debug)]
pub struct DeadWheelLocalizer {
    encoders: [OverflowEncoder; 3],
    imu_available: bool,
    in_per_tick: f64,
    reversed: [bool; 3],
    wheel_kinematics: DeadWheelKinematics,
    last_positions: [i32; 3],
    last_heading: Rotation2d,
    last_update_seconds: f64,
    initialized: bool,
    pose: Pose2d,
}

impl DeadWheelLocalizer {
    pub fn new(
        initial_pose: Pose2d,
        initial: &DeadWheelLocalizerSample,
        imu_available: bool,
    ) -> Self {
        Self::with_geometry(
            initial_pose,
            initial,
            imu_available,
            drivetrain_spec::DEAD_WHEEL_IN_PER_TICK,
            drivetrain_spec::dead_wheels_in(),
            drivetrain_spec::dead_wheel_reversed(),
        )
    }

    pub fn with_geometry(
        initial_pose: Pose2d,
        initial: &DeadWheelLocalizerSample,
        imu_available: bool,
        in_per_tick: f64,
        wheels: [WheelSpec; 3],
        reversed: [bool; 3],
    ) -> Self {
        let make_encoder = |index: usize| {
            OverflowEncoder::new(
                RawEncoder::new(false, EncoderDirection::Forward),
                initial.encoders[index],
                initial.timestamp_seconds,
            )
        };
        Self {
            encoders: [make_encoder(0), make_encoder(1), make_encoder(2)],
            imu_available,
            in_per_tick,
            reversed,
            wheel_kinematics: DeadWheelKinematics::new(&wheels),
            last_positions: [0; 3],
            last_heading: Rotation2d::exp(0.0),
            last_update_seconds: -1.0,
            initialized: false,
            pose: initial_pose,
        }
    }

    fn wrong_input(input: &LocalizerInput) -> LocalizerError {
        LocalizerError {
            expected: "dead-wheel",
            actual: input.name(),
        }
    }
}

impl Localizer for DeadWheelLocalizer {
    fn set_pose(&mut self, pose: Pose2d) {
        self.pose = pose;
    }

    fn get_pose(&self) -> Pose2d {
        self.pose
    }

    fn update(
        &mut self,
        input: &LocalizerInput,
        _model: DriveModel,
    ) -> Result<LocalizerUpdate, LocalizerError> {
        let LocalizerInput::DeadWheel(sample) = input else {
            return Err(Self::wrong_input(input));
        };
        let positions = [
            self.encoders[0].read(sample.encoders[0], sample.timestamp_seconds),
            self.encoders[1].read(sample.encoders[1], sample.timestamp_seconds),
            self.encoders[2].read(sample.encoders[2], sample.timestamp_seconds),
        ];
        let measured_velocity = [
            signed(
                positions[0].velocity.unwrap_or(0) as f64 * self.in_per_tick,
                self.reversed[0],
            ),
            signed(
                positions[1].velocity.unwrap_or(0) as f64 * self.in_per_tick,
                self.reversed[1],
            ),
            signed(
                positions[2].velocity.unwrap_or(0) as f64 * self.in_per_tick,
                self.reversed[2],
            ),
        ];
        let velocity = self.wheel_kinematics.velocity(&measured_velocity);

        let use_imu = self.imu_available && sample.imu.is_some();
        let message = RecorderMessage::new(
            if use_imu {
                "DEADWHEEL_LOCALIZER_INPUTS"
            } else {
                "DEADWHEEL_LOCALIZER_INPUTS_DEGRADED"
            },
            Message::DeadWheelLocalizerInputs(DeadWheelLocalizerInputsMessage::new(
                sample.timestamp_nanos,
                positions[0],
                positions[1],
                positions[2],
                if use_imu { sample.imu } else { None },
            )),
        );

        let heading;
        let heading_delta;
        if use_imu {
            heading = Rotation2d::exp(sample.imu.expect("checked above").yaw);
            if !self.initialized {
                self.initialized = true;
                self.last_positions = positions.map(|pair| pair.position);
                self.last_heading = heading;
                return Ok(LocalizerUpdate::new(
                    Some(PoseVelocity2d::zero()),
                    Some(message),
                ));
            }
            heading_delta = heading - self.last_heading;
            self.last_heading = heading;
        } else {
            heading = self.last_heading;
            let dt = if self.last_update_seconds < 0.0 {
                0.0
            } else {
                sample.timestamp_seconds - self.last_update_seconds
            };
            self.last_update_seconds = sample.timestamp_seconds;
            if !self.initialized {
                self.initialized = true;
                self.last_positions = positions.map(|pair| pair.position);
                return Ok(LocalizerUpdate::new(
                    Some(PoseVelocity2d::zero()),
                    Some(message),
                ));
            }
            heading_delta = if dt > 0.0 { velocity.ang_vel * dt } else { 0.0 };
        }

        let measured_position = [
            signed(
                positions[0].position.wrapping_sub(self.last_positions[0]) as f64
                    * self.in_per_tick,
                self.reversed[0],
            ),
            signed(
                positions[1].position.wrapping_sub(self.last_positions[1]) as f64
                    * self.in_per_tick,
                self.reversed[1],
            ),
            signed(
                positions[2].position.wrapping_sub(self.last_positions[2]) as f64
                    * self.in_per_tick,
                self.reversed[2],
            ),
        ];
        let (dx, dy) = self
            .wheel_kinematics
            .position_delta(&measured_position, heading_delta);

        self.last_positions = positions.map(|pair| pair.position);
        self.last_heading = heading;
        self.pose = self
            .pose
            .plus(Twist2d::new(Vector2d::new(dx, dy), heading_delta));
        Ok(LocalizerUpdate::new(Some(velocity), Some(message)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-8, "{actual} != {expected}");
    }

    fn drive_sample(
        seconds: f64,
        positions: [i32; 4],
        velocities: [i32; 4],
        imu: Option<ImuSample>,
    ) -> DriveLocalizerSample {
        DriveLocalizerSample {
            timestamp_seconds: seconds,
            timestamp_nanos: (seconds * 1e9) as i64,
            encoders: [
                RawEncoderSample::new(positions[0], Some(velocities[0])),
                RawEncoderSample::new(positions[1], Some(velocities[1])),
                RawEncoderSample::new(positions[2], Some(velocities[2])),
                RawEncoderSample::new(positions[3], Some(velocities[3])),
            ],
            imu,
        }
    }

    #[test]
    fn raw_drive_encoder_direction_cancels_the_second_motor_flip() {
        for reversed in [false, true] {
            let encoder = RawEncoder::new(reversed, drive_encoder_direction(reversed));
            let pair = encoder.read(RawEncoderSample::new(123, Some(-45)));
            assert_eq!(pair.position, 123);
            assert_eq!(pair.velocity, Some(-45));
            assert_eq!(pair.raw_position, 123);
        }
    }

    #[test]
    fn overflow_recovery_uses_remainder_and_estimate_upper_bits() {
        assert_eq!(inverse_overflow(100, 0.0), 100);
        assert_eq!(inverse_overflow(-100, 0.0), -100);
        let large = 20 * CPS_STEP + 1200;
        assert_eq!(inverse_overflow(large & 0xffff, large as f64), large);
    }

    #[test]
    fn rolling_median_filters_a_single_velocity_spike() {
        let mut median = RollingThreeMedian::new();
        assert_eq!(median.update(10.0), 0.0);
        assert_eq!(median.update(10.0), 10.0);
        assert_eq!(median.update(1000.0), 10.0);
        assert_eq!(median.update(10.0), 10.0);
    }

    #[test]
    fn first_localizer_sample_initializes_without_moving_pose() {
        let initial = drive_sample(0.0, [0; 4], [0; 4], None);
        let mut localizer = DriveLocalizer::new(Pose2d::new(1.0, 2.0, 0.3), &initial, false);
        let input = LocalizerInput::drive(drive_sample(0.01, [10; 4], [50; 4], None));
        let update = localizer.update(&input, DriveModel::default()).unwrap();
        assert_eq!(update.velocity, Some(PoseVelocity2d::zero()));
        assert_eq!(localizer.get_pose(), Pose2d::new(1.0, 2.0, 0.3));
    }

    #[test]
    fn degraded_drive_localizer_integrates_derivative_omega_with_measured_dt() {
        let initial = drive_sample(0.0, [0; 4], [0; 4], None);
        let model = DriveModel::default();
        let mut localizer = DriveLocalizer::new(Pose2d::default(), &initial, false);
        localizer
            .update(
                &LocalizerInput::drive(drive_sample(0.01, [0; 4], [0; 4], None)),
                model,
            )
            .unwrap();
        let update = localizer
            .update(
                &LocalizerInput::drive(drive_sample(0.02, [0; 4], [100, 100, -100, -100], None)),
                model,
            )
            .unwrap();

        // For equal in/lateral tick scales, the preserved three-argument model
        // gives omega = negative left-wheel tick rate for this wheel pattern.
        close(localizer.get_pose().heading.log(), -100.0 * 0.01);
        let normal_expected =
            -100.0 * model.in_per_tick / (model.in_per_tick * model.track_width_ticks);
        close(update.velocity.unwrap().ang_vel, normal_expected);
    }

    #[test]
    fn nonpositive_degraded_dt_does_not_integrate_heading() {
        let initial = drive_sample(1.0, [0; 4], [0; 4], None);
        let mut localizer = DriveLocalizer::new(Pose2d::default(), &initial, false);
        localizer
            .update(
                &LocalizerInput::drive(drive_sample(1.01, [0; 4], [0; 4], None)),
                DriveModel::default(),
            )
            .unwrap();
        localizer
            .update(
                &LocalizerInput::drive(drive_sample(1.01, [0; 4], [100, 100, -100, -100], None)),
                DriveModel::default(),
            )
            .unwrap();
        close(localizer.get_pose().heading.log(), 0.0);
    }

    #[test]
    fn imu_heading_delta_is_used_when_available() {
        let initial = drive_sample(0.0, [0; 4], [0; 4], Some(ImuSample::default()));
        let mut localizer = DriveLocalizer::new(Pose2d::default(), &initial, true);
        localizer
            .update(
                &LocalizerInput::drive(drive_sample(
                    0.01,
                    [0; 4],
                    [0; 4],
                    Some(ImuSample::new(0.4, 0.0, 0.0)),
                )),
                DriveModel::default(),
            )
            .unwrap();
        localizer
            .update(
                &LocalizerInput::drive(drive_sample(
                    0.02,
                    [0; 4],
                    [0; 4],
                    Some(ImuSample::new(0.5, 0.0, 0.0)),
                )),
                DriveModel::default(),
            )
            .unwrap();
        close(localizer.get_pose().heading.log(), 0.1);
    }

    #[test]
    fn dead_wheel_localizer_computes_velocity_even_on_imu_initialization() {
        let sample =
            |seconds, positions: [i32; 3], velocities: [i32; 3], yaw| DeadWheelLocalizerSample {
                timestamp_seconds: seconds,
                timestamp_nanos: (seconds * 1e9) as i64,
                encoders: [
                    RawEncoderSample::new(positions[0], Some(velocities[0])),
                    RawEncoderSample::new(positions[1], Some(velocities[1])),
                    RawEncoderSample::new(positions[2], Some(velocities[2])),
                ],
                imu: Some(ImuSample::new(yaw, 0.0, 0.0)),
            };
        let initial = sample(0.0, [0; 3], [0; 3], 0.0);
        let wheels = [
            WheelSpec::new(0.0, 6.0, 0.0),
            WheelSpec::new(0.0, -6.0, 0.0),
            WheelSpec::new(-6.0, 0.0, std::f64::consts::FRAC_PI_2),
        ];
        let mut localizer = DeadWheelLocalizer::with_geometry(
            Pose2d::default(),
            &initial,
            true,
            1.0,
            wheels,
            [false; 3],
        );
        localizer
            .update(
                &LocalizerInput::dead_wheel(sample(0.01, [0; 3], [20, 20, 0], 0.0)),
                DriveModel::default(),
            )
            .unwrap();
        let update = localizer
            .update(
                &LocalizerInput::dead_wheel(sample(0.02, [2, 2, 0], [20, 20, 0], 0.1)),
                DriveModel::default(),
            )
            .unwrap();
        close(update.velocity.unwrap().linear_vel.x, 20.0);
        close(update.velocity.unwrap().ang_vel, 0.0);
        close(localizer.get_pose().heading.log(), 0.1);
    }
}
