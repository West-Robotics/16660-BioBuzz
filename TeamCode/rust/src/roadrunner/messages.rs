//! Flight Recorder payloads with caller-supplied nanosecond timestamps.
//!
//! Supplying time explicitly keeps message creation deterministic and lets the
//! JNI adapter use the same clock as the control loop.

use super::geometry::{Pose2d, PoseVelocity2dDual};
use super::localizer::{ImuSample, PositionVelocityPair};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseMessage {
    pub timestamp: i64,
    pub x: f64,
    pub y: f64,
    pub heading: f64,
}

impl PoseMessage {
    pub fn new(timestamp: i64, pose: Pose2d) -> Self {
        Self {
            timestamp,
            x: pose.position.x,
            y: pose.position.y,
            heading: pose.heading.to_double(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveCommandMessage {
    pub timestamp: i64,
    pub forward_velocity: f64,
    pub forward_acceleration: f64,
    pub lateral_velocity: f64,
    pub lateral_acceleration: f64,
    pub angular_velocity: f64,
    pub angular_acceleration: f64,
}

impl DriveCommandMessage {
    pub fn new(timestamp: i64, velocity: PoseVelocity2dDual) -> Self {
        Self {
            timestamp,
            forward_velocity: velocity.linear_vel.x[0],
            forward_acceleration: velocity.linear_vel.x[1],
            lateral_velocity: velocity.linear_vel.y[0],
            lateral_acceleration: velocity.linear_vel.y[1],
            angular_velocity: velocity.ang_vel[0],
            angular_acceleration: velocity.ang_vel[1],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MecanumCommandMessage {
    pub timestamp: i64,
    pub voltage: f64,
    pub left_front_power: f64,
    pub left_back_power: f64,
    pub right_back_power: f64,
    pub right_front_power: f64,
}

impl MecanumCommandMessage {
    pub fn new(
        timestamp: i64,
        voltage: f64,
        left_front_power: f64,
        left_back_power: f64,
        right_back_power: f64,
        right_front_power: f64,
    ) -> Self {
        Self {
            timestamp,
            voltage,
            left_front_power,
            left_back_power,
            right_back_power,
            right_front_power,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MecanumLocalizerInputsMessage {
    pub timestamp: i64,
    pub left_front: PositionVelocityPair,
    pub left_back: PositionVelocityPair,
    pub right_back: PositionVelocityPair,
    pub right_front: PositionVelocityPair,
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl MecanumLocalizerInputsMessage {
    pub fn new(
        timestamp: i64,
        left_front: PositionVelocityPair,
        left_back: PositionVelocityPair,
        right_back: PositionVelocityPair,
        right_front: PositionVelocityPair,
        angles: Option<ImuSample>,
    ) -> Self {
        let angles = angles.unwrap_or_default();
        Self {
            timestamp,
            left_front,
            left_back,
            right_back,
            right_front,
            yaw: angles.yaw,
            pitch: angles.pitch,
            roll: angles.roll,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadWheelLocalizerInputsMessage {
    pub timestamp: i64,
    pub par0: PositionVelocityPair,
    pub par1: PositionVelocityPair,
    pub perp: PositionVelocityPair,
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

impl DeadWheelLocalizerInputsMessage {
    pub fn new(
        timestamp: i64,
        par0: PositionVelocityPair,
        par1: PositionVelocityPair,
        perp: PositionVelocityPair,
        angles: Option<ImuSample>,
    ) -> Self {
        let angles = angles.unwrap_or_default();
        Self {
            timestamp,
            par0,
            par1,
            perp,
            yaw: angles.yaw,
            pitch: angles.pitch,
            roll: angles.roll,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Message {
    Pose(PoseMessage),
    DriveCommand(DriveCommandMessage),
    MecanumCommand(MecanumCommandMessage),
    MecanumLocalizerInputs(MecanumLocalizerInputsMessage),
    DeadWheelLocalizerInputs(DeadWheelLocalizerInputsMessage),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecorderMessage {
    pub channel: &'static str,
    pub payload: Message,
}

impl RecorderMessage {
    pub const fn new(channel: &'static str, payload: Message) -> Self {
        Self { channel, payload }
    }

    pub fn timestamp(&self) -> i64 {
        match self.payload {
            Message::Pose(message) => message.timestamp,
            Message::DriveCommand(message) => message.timestamp,
            Message::MecanumCommand(message) => message.timestamp,
            Message::MecanumLocalizerInputs(message) => message.timestamp,
            Message::DeadWheelLocalizerInputs(message) => message.timestamp,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::roadrunner::geometry::DualNum;

    #[test]
    fn messages_capture_supplied_time_and_values() {
        let message = PoseMessage::new(123, Pose2d::new(1.0, 2.0, 0.3));
        assert_eq!(message.timestamp, 123);
        assert_eq!((message.x, message.y), (1.0, 2.0));
        assert!((message.heading - 0.3).abs() < 1e-12);

        let command = DriveCommandMessage::new(
            456,
            PoseVelocity2dDual::new(
                super::super::geometry::Vector2dDual::new(
                    DualNum::new([1.0, 2.0]),
                    DualNum::new([3.0, 4.0]),
                ),
                DualNum::new([5.0, 6.0]),
            ),
        );
        assert_eq!(command.forward_acceleration, 2.0);
        assert_eq!(command.lateral_acceleration, 4.0);
        assert_eq!(command.angular_acceleration, 6.0);
    }

    #[test]
    fn missing_imu_angles_are_zeroed() {
        let pair = PositionVelocityPair::new(1, Some(2), 3, Some(4));
        let message = MecanumLocalizerInputsMessage::new(1, pair, pair, pair, pair, None);
        assert_eq!((message.yaw, message.pitch, message.roll), (0.0, 0.0, 0.0));
        let message = DeadWheelLocalizerInputsMessage::new(1, pair, pair, pair, None);
        assert_eq!((message.yaw, message.pitch, message.roll), (0.0, 0.0, 0.0));
    }
}
