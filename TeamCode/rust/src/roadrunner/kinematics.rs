//! Mecanum and three-dead-wheel kinematics, feedforward, and feedback control.

use std::f64::consts::PI;

pub use crate::drivetrain_spec::WheelSpec;

use super::geometry::{
    DualNum, Pose2d, Pose2dDual, PoseVelocity2d, PoseVelocity2dDual, Twist2dDual, Vector2dDual,
};

/// Road Runner mecanum kinematics. Wheels are always ordered FL, BL, BR, FR.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MecanumKinematics {
    pub track_width: f64,
    pub lateral_multiplier: f64,
}

impl MecanumKinematics {
    pub const fn new(track_width: f64, lateral_multiplier: f64) -> Self {
        Self {
            track_width,
            lateral_multiplier,
        }
    }

    /// Matches Road Runner's three-argument constructor, whose effective track
    /// width is `(track_width + wheelbase) / 2`.
    pub fn with_wheelbase(track_width: f64, wheelbase: f64, lateral_multiplier: f64) -> Self {
        Self::new((track_width + wheelbase) / 2.0, lateral_multiplier)
    }

    pub const fn unit() -> Self {
        Self::new(1.0, 1.0)
    }

    pub fn forward(&self, wheels: WheelIncrements) -> Twist2dDual {
        Twist2dDual::new(
            Vector2dDual::new(
                (wheels.left_front + wheels.left_back + wheels.right_back + wheels.right_front)
                    * 0.25,
                (-wheels.left_front + wheels.left_back - wheels.right_back + wheels.right_front)
                    * (0.25 / self.lateral_multiplier),
            ),
            (-wheels.left_front - wheels.left_back + wheels.right_back + wheels.right_front)
                * (0.25 / self.track_width),
        )
    }

    pub fn inverse(&self, velocity: PoseVelocity2dDual) -> WheelVelocities {
        WheelVelocities {
            left_front: velocity.linear_vel.x
                - velocity.linear_vel.y * self.lateral_multiplier
                - velocity.ang_vel * self.track_width,
            left_back: velocity.linear_vel.x + velocity.linear_vel.y * self.lateral_multiplier
                - velocity.ang_vel * self.track_width,
            right_back: velocity.linear_vel.x - velocity.linear_vel.y * self.lateral_multiplier
                + velocity.ang_vel * self.track_width,
            right_front: velocity.linear_vel.x
                + velocity.linear_vel.y * self.lateral_multiplier
                + velocity.ang_vel * self.track_width,
        }
    }

    /// Maximum path velocity allowed by all four wheels for a sampled path
    /// pose parameterized by arc length.
    pub fn wheel_velocity_limit(&self, robot_pose: Pose2dDual, max_wheel_vel: f64) -> f64 {
        let tx_robot_world = robot_pose.value().inverse();
        let robot_vel_world = robot_pose.velocity().value();
        let robot_vel_robot = tx_robot_world * robot_vel_world;
        self.inverse(PoseVelocity2dDual::constant(robot_vel_robot, 1))
            .all()
            .into_iter()
            .map(|wheel| (max_wheel_vel / wheel.value()).abs())
            .fold(f64::INFINITY, f64::min)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelIncrements {
    pub left_front: DualNum,
    pub left_back: DualNum,
    pub right_back: DualNum,
    pub right_front: DualNum,
}

impl WheelIncrements {
    pub const fn new(
        left_front: DualNum,
        left_back: DualNum,
        right_back: DualNum,
        right_front: DualNum,
    ) -> Self {
        Self {
            left_front,
            left_back,
            right_back,
            right_front,
        }
    }

    pub fn all(self) -> [DualNum; 4] {
        [
            self.left_front,
            self.left_back,
            self.right_back,
            self.right_front,
        ]
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelVelocities {
    pub left_front: DualNum,
    pub left_back: DualNum,
    pub right_back: DualNum,
    pub right_front: DualNum,
}

impl WheelVelocities {
    pub fn all(self) -> [DualNum; 4] {
        [
            self.left_front,
            self.left_back,
            self.right_back,
            self.right_front,
        ]
    }
}

/// Precomputed position least-squares and exact velocity inverses for three
/// omni pods. This is the same math as `DeadWheelMath` in the Kotlin codebase.
#[derive(Debug, Clone)]
pub struct DeadWheelKinematics {
    cos: [f64; 3],
    sin: [f64; 3],
    rotation: [f64; 3],
    position_inverse: [f64; 4],
    velocity_inverse: [f64; 9],
    velocity_valid: bool,
}

impl DeadWheelKinematics {
    pub fn new(wheels: &[WheelSpec]) -> Self {
        assert_eq!(wheels.len(), 3, "three wheels are required");
        let mut cos = [0.0; 3];
        let mut sin = [0.0; 3];
        let mut rotation = [0.0; 3];
        let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
        for (index, wheel) in wheels.iter().enumerate() {
            cos[index] = wheel.angle_rad.cos();
            sin[index] = wheel.angle_rad.sin();
            rotation[index] = wheel.x * sin[index] - wheel.y * cos[index];
            sxx += cos[index] * cos[index];
            sxy += cos[index] * sin[index];
            syy += sin[index] * sin[index];
        }

        let position_det = sxx * syy - sxy * sxy;
        let position_inverse = if position_det.abs() >= 1e-9 {
            [
                syy / position_det,
                -sxy / position_det,
                -sxy / position_det,
                sxx / position_det,
            ]
        } else {
            [0.0; 4]
        };

        let a = cos;
        let b = sin;
        let c = rotation;
        let det = a[0] * (b[1] * c[2] - c[1] * b[2]) - b[0] * (a[1] * c[2] - c[1] * a[2])
            + c[0] * (a[1] * b[2] - b[1] * a[2]);
        let mut velocity_inverse = [0.0; 9];
        let velocity_valid = det.abs() >= 1e-9;
        if velocity_valid {
            velocity_inverse[0] = (b[1] * c[2] - c[1] * b[2]) / det;
            velocity_inverse[1] = (c[0] * b[2] - b[0] * c[2]) / det;
            velocity_inverse[2] = (b[0] * c[1] - c[0] * b[1]) / det;
            velocity_inverse[3] = (c[1] * a[2] - a[1] * c[2]) / det;
            velocity_inverse[4] = (a[0] * c[2] - c[0] * a[2]) / det;
            velocity_inverse[5] = (c[0] * a[1] - a[0] * c[1]) / det;
            velocity_inverse[6] = (a[1] * b[2] - b[1] * a[2]) / det;
            velocity_inverse[7] = (a[2] * b[0] - a[0] * b[2]) / det;
            velocity_inverse[8] = (a[0] * b[1] - b[0] * a[1]) / det;
        }

        Self {
            cos,
            sin,
            rotation,
            position_inverse,
            velocity_inverse,
            velocity_valid,
        }
    }

    pub fn position_delta(&self, measured_in: &[f64], heading_delta: f64) -> (f64, f64) {
        assert_eq!(measured_in.len(), 3, "three measurements are required");
        let (mut bx, mut by) = (0.0, 0.0);
        for index in 0..3 {
            let measured = measured_in[index] - self.rotation[index] * heading_delta;
            bx += self.cos[index] * measured;
            by += self.sin[index] * measured;
        }
        let p = self.position_inverse;
        (p[0] * bx + p[1] * by, p[2] * bx + p[3] * by)
    }

    pub fn velocity(&self, measured_in_per_sec: &[f64]) -> PoseVelocity2d {
        assert_eq!(
            measured_in_per_sec.len(),
            3,
            "three measurements are required"
        );
        if !self.velocity_valid {
            return PoseVelocity2d::zero();
        }
        let m = self.velocity_inverse;
        let r = measured_in_per_sec;
        PoseVelocity2d::new(
            m[0] * r[0] + m[1] * r[1] + m[2] * r[2],
            m[3] * r[0] + m[4] * r[1] + m[5] * r[2],
            m[6] * r[0] + m[7] * r[1] + m[8] * r[2],
        )
    }
}

pub fn dead_wheel_position_delta(
    wheels: &[WheelSpec],
    measured_in: &[f64],
    heading_delta: f64,
) -> (f64, f64) {
    DeadWheelKinematics::new(wheels).position_delta(measured_in, heading_delta)
}

pub fn dead_wheel_velocity(wheels: &[WheelSpec], measured_in_per_sec: &[f64]) -> PoseVelocity2d {
    DeadWheelKinematics::new(wheels).velocity(measured_in_per_sec)
}

pub fn inches_per_tick(ticks_per_rev: f64, diameter_in: f64) -> f64 {
    PI * diameter_in / ticks_per_rev
}

pub fn signed(measured: f64, reversed: bool) -> f64 {
    if reversed { -measured } else { measured }
}

/// Wraps degrees into `[-180, 180)`, including both negative boundary cases.
pub fn wrap_degrees(angle: f64) -> f64 {
    ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0
}

/// Kinematic motor feedforward in volts. The static term takes the sign of
/// velocity itself, including the distinction between `+0.0` and `-0.0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorFeedforward {
    pub ks: f64,
    pub kv: f64,
    pub ka: f64,
}

impl MotorFeedforward {
    pub const fn new(ks: f64, kv: f64, ka: f64) -> Self {
        Self { ks, kv, ka }
    }

    pub fn compute(&self, velocity: f64, acceleration: f64) -> f64 {
        self.ks.abs().copysign(velocity) + self.kv * velocity + self.ka * acceleration
    }

    pub fn compute_dual(&self, velocity: DualNum) -> f64 {
        self.compute(velocity[0], velocity[1])
    }
}

/// Proportional position/velocity controller in the target robot frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HolonomicController {
    pub axial_pos_gain: f64,
    pub lateral_pos_gain: f64,
    pub heading_gain: f64,
    pub axial_vel_gain: f64,
    pub lateral_vel_gain: f64,
    pub heading_vel_gain: f64,
}

impl HolonomicController {
    pub const fn new(
        axial_pos_gain: f64,
        lateral_pos_gain: f64,
        heading_gain: f64,
        axial_vel_gain: f64,
        lateral_vel_gain: f64,
        heading_vel_gain: f64,
    ) -> Self {
        Self {
            axial_pos_gain,
            lateral_pos_gain,
            heading_gain,
            axial_vel_gain,
            lateral_vel_gain,
            heading_vel_gain,
        }
    }

    pub fn compute(
        &self,
        target_pose: Pose2dDual,
        actual_pose: Pose2d,
        actual_vel_actual: PoseVelocity2d,
    ) -> PoseVelocity2dDual {
        let target_vel_world = target_pose.velocity();
        let tx_target_world = Pose2dDual::constant(target_pose.value().inverse(), 2);
        let target_vel_target = tx_target_world * target_vel_world;
        let vel_error_actual = target_vel_target.value() - actual_vel_actual;
        let error = target_pose.value().minus_exp(actual_pose);

        target_vel_target
            + PoseVelocity2d::new(
                self.axial_pos_gain * error.position.x,
                self.lateral_pos_gain * error.position.y,
                self.heading_gain * error.heading.log(),
            )
            + PoseVelocity2d::new(
                self.axial_vel_gain * vel_error_actual.linear_vel.x,
                self.lateral_vel_gain * vel_error_actual.linear_vel.y,
                self.heading_vel_gain * vel_error_actual.ang_vel,
            )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivetrain_spec;
    use std::f64::consts::FRAC_PI_2;

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    fn canonical_wheels() -> [WheelSpec; 3] {
        [
            WheelSpec::new(0.0, 6.0, 0.0),
            WheelSpec::new(0.0, -6.0, 0.0),
            WheelSpec::new(-6.0, 0.0, FRAC_PI_2),
        ]
    }

    #[test]
    fn mecanum_omega_comes_from_wheel_velocity_derivatives() {
        let kinematics = MecanumKinematics::unit();
        let no_derivative = WheelIncrements::new(
            DualNum::new([1.0, 0.0]),
            DualNum::new([1.0, 0.0]),
            DualNum::new([1.0, 0.0]),
            DualNum::new([1.0, 0.0]),
        );
        close(
            kinematics.forward(no_derivative).velocity().value().ang_vel,
            0.0,
        );

        let turn = WheelIncrements::new(
            DualNum::new([0.0, 1.0]),
            DualNum::new([0.0, 1.0]),
            DualNum::new([0.0, -1.0]),
            DualNum::new([0.0, -1.0]),
        );
        close(kinematics.forward(turn).velocity().value().ang_vel, -1.0);

        let straight = WheelIncrements::new(
            DualNum::new([0.0, 2.0]),
            DualNum::new([0.0, 2.0]),
            DualNum::new([0.0, 2.0]),
            DualNum::new([0.0, 2.0]),
        );
        close(kinematics.forward(straight).velocity().value().ang_vel, 0.0);
    }

    #[test]
    fn mecanum_inverse_matches_forward_for_translation_and_rotation() {
        let kinematics = MecanumKinematics::new(14.0, 1.2);
        let expected = PoseVelocity2d::new(10.0, -3.0, 0.4);
        let wheels = kinematics.inverse(PoseVelocity2dDual::constant(expected, 2));
        let increments = WheelIncrements::new(
            DualNum::new([0.0, wheels.left_front[0], wheels.left_front[1]]),
            DualNum::new([0.0, wheels.left_back[0], wheels.left_back[1]]),
            DualNum::new([0.0, wheels.right_back[0], wheels.right_back[1]]),
            DualNum::new([0.0, wheels.right_front[0], wheels.right_front[1]]),
        );
        let actual = kinematics.forward(increments).velocity().value();
        close(actual.linear_vel.x, expected.linear_vel.x);
        close(actual.linear_vel.y, expected.linear_vel.y);
        close(actual.ang_vel, expected.ang_vel);
    }

    #[test]
    fn dead_wheel_position_recovers_translation_and_removes_rotation() {
        let wheels = canonical_wheels();
        let kinematics = DeadWheelKinematics::new(&wheels);
        let (dx, dy) = kinematics.position_delta(&[10.0, 10.0, 0.0], 0.0);
        close(dx, 10.0);
        close(dy, 0.0);
        let (dx, dy) = kinematics.position_delta(&[0.0, 0.0, 5.0], 0.0);
        close(dx, 0.0);
        close(dy, 5.0);

        let delta = 0.1;
        let arc: Vec<f64> = wheels
            .iter()
            .map(|wheel| {
                (wheel.x * wheel.angle_rad.sin() - wheel.y * wheel.angle_rad.cos()) * delta
            })
            .collect();
        let (dx, dy) = kinematics.position_delta(&arc, delta);
        close(dx, 0.0);
        close(dy, 0.0);

        let (dx, dy) = kinematics.position_delta(&[10.0 + arc[0], 10.0 + arc[1], arc[2]], delta);
        close(dx, 10.0);
        close(dy, 0.0);
    }

    #[test]
    fn dead_wheel_velocity_solves_translation_and_rotation() {
        let wheels = canonical_wheels();
        let kinematics = DeadWheelKinematics::new(&wheels);
        let forward = kinematics.velocity(&[20.0, 20.0, 0.0]);
        close(forward.linear_vel.x, 20.0);
        close(forward.linear_vel.y, 0.0);
        close(forward.ang_vel, 0.0);

        let combined = kinematics.velocity(&[-6.0, 6.0, -1.0]);
        close(combined.linear_vel.x, 0.0);
        close(combined.linear_vel.y, 5.0);
        close(combined.ang_vel, 1.0);
        assert_eq!(combined, dead_wheel_velocity(&wheels, &[-6.0, 6.0, -1.0]));
    }

    #[test]
    fn degenerate_dead_wheel_layout_returns_zero() {
        let wheels = [WheelSpec::new(0.0, 0.0, 0.0); 3];
        let kinematics = DeadWheelKinematics::new(&wheels);
        assert_eq!(kinematics.position_delta(&[1.0; 3], 0.0), (0.0, 0.0));
        assert_eq!(kinematics.velocity(&[1.0; 3]), PoseVelocity2d::zero());
    }

    #[test]
    fn conversions_wrapping_and_signs_match_dead_wheel_contract() {
        close(inches_per_tick(2000.0, 1.37795), PI * 1.37795 / 2000.0);
        close(signed(5.0, true), -5.0);
        close(signed(5.0, false), 5.0);
        close(wrap_degrees(190.0), -170.0);
        close(wrap_degrees(-190.0), 170.0);
        close(wrap_degrees(180.0), -180.0);
        close(wrap_degrees(-180.0), -180.0);
        close(wrap_degrees(360.0), 0.0);
    }

    #[test]
    fn feedforward_calibration_reaches_full_battery_at_free_speed() {
        let feedforward = MotorFeedforward::new(
            drivetrain_spec::RR_KS,
            drivetrain_spec::RR_KV / drivetrain_spec::RR_IN_PER_TICK,
            0.0,
        );
        close(
            feedforward.compute(drivetrain_spec::DRIVE_FREE_SPEED_IN_PER_SEC, 0.0),
            drivetrain_spec::RR_BATTERY_VOLTS,
        );
        close(feedforward.compute(0.0, 0.0), drivetrain_spec::RR_KS);
        close(feedforward.compute(-0.0, 0.0), -drivetrain_spec::RR_KS);
    }

    #[test]
    fn holonomic_feedback_is_computed_in_target_frame() {
        let controller = HolonomicController::new(2.0, 3.0, 4.0, 0.5, 0.6, 0.7);
        let target = Pose2dDual::constant(Pose2d::new(2.0, 0.0, PI / 2.0), 2);
        let actual = Pose2d::new(0.0, 0.0, 0.0);
        let command = controller
            .compute(target, actual, PoseVelocity2d::zero())
            .value();
        close(command.linear_vel.x, 4.0);
        close(command.linear_vel.y, 0.0);
        close(command.ang_vel, 4.0 * PI / 2.0);
    }
}
