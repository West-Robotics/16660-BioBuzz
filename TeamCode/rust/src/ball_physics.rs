//! Field-frame planar ball motion with exact constant deceleration.

use crate::globals::BALL_ROLLING_DECELERATION_CM_PER_SEC2;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallMotionState {
    pub x_cm: f64,
    pub y_cm: f64,
    pub velocity_x_cm_per_sec: f64,
    pub velocity_y_cm_per_sec: f64,
}

impl BallMotionState {
    pub const fn new(
        x_cm: f64,
        y_cm: f64,
        velocity_x_cm_per_sec: f64,
        velocity_y_cm_per_sec: f64,
    ) -> Self {
        Self {
            x_cm,
            y_cm,
            velocity_x_cm_per_sec,
            velocity_y_cm_per_sec,
        }
    }

    pub fn speed_cm_per_sec(&self) -> f64 {
        self.velocity_x_cm_per_sec.hypot(self.velocity_y_cm_per_sec)
    }
}

/// Rolls using the shared calibrated rolling-deceleration constant.
pub fn roll_with_default_deceleration(
    x_cm: f64,
    y_cm: f64,
    velocity_x_cm_per_sec: f64,
    velocity_y_cm_per_sec: f64,
    dt_sec: f64,
) -> BallMotionState {
    roll(
        x_cm,
        y_cm,
        velocity_x_cm_per_sec,
        velocity_y_cm_per_sec,
        dt_sec,
        BALL_ROLLING_DECELERATION_CM_PER_SEC2,
    )
}

/// Exact rollout, including stopping before `dt_sec` elapses. Non-positive
/// time leaves the complete original state untouched; non-positive
/// deceleration gives constant-velocity motion.
pub fn roll(
    x_cm: f64,
    y_cm: f64,
    velocity_x_cm_per_sec: f64,
    velocity_y_cm_per_sec: f64,
    dt_sec: f64,
    deceleration_cm_per_sec2: f64,
) -> BallMotionState {
    if dt_sec <= 0.0 {
        return BallMotionState::new(x_cm, y_cm, velocity_x_cm_per_sec, velocity_y_cm_per_sec);
    }
    let speed = velocity_x_cm_per_sec.hypot(velocity_y_cm_per_sec);
    if speed < 1e-9 {
        return BallMotionState::new(x_cm, y_cm, 0.0, 0.0);
    }
    if deceleration_cm_per_sec2 <= 0.0 {
        return BallMotionState::new(
            x_cm + velocity_x_cm_per_sec * dt_sec,
            y_cm + velocity_y_cm_per_sec * dt_sec,
            velocity_x_cm_per_sec,
            velocity_y_cm_per_sec,
        );
    }

    let stop_after_sec = speed / deceleration_cm_per_sec2;
    let moving_sec = kotlin_min(dt_sec, stop_after_sec);
    let final_speed = coerce_at_least_zero(speed - deceleration_cm_per_sec2 * dt_sec);
    let average_moving_speed = (speed + (speed - deceleration_cm_per_sec2 * moving_sec)) / 2.0;
    let distance = average_moving_speed * moving_sec;
    let ux = velocity_x_cm_per_sec / speed;
    let uy = velocity_y_cm_per_sec / speed;
    BallMotionState::new(
        x_cm + ux * distance,
        y_cm + uy * distance,
        ux * final_speed,
        uy * final_speed,
    )
}

fn kotlin_min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a < b {
        a
    } else {
        b
    }
}

fn coerce_at_least_zero(value: f64) -> f64 {
    if value < 0.0 { 0.0 } else { value }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() <= 1e-9,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn rolling_ball_follows_exact_stopping_distance() {
        let speed = 100.0;
        let deceleration = 40.0;
        let state = roll(10.0, 20.0, speed, 0.0, 10.0, deceleration);
        close(state.x_cm, 10.0 + speed * speed / (2.0 * deceleration));
        close(state.y_cm, 20.0);
        close(state.speed_cm_per_sec(), 0.0);
    }

    #[test]
    fn partial_rollout_preserves_direction_and_reduces_speed() {
        let state = roll(0.0, 0.0, 60.0, 80.0, 0.5, 40.0);
        close(state.x_cm, 27.0);
        close(state.y_cm, 36.0);
        close(state.velocity_x_cm_per_sec, 48.0);
        close(state.velocity_y_cm_per_sec, 64.0);
    }

    #[test]
    fn stationary_ball_and_negative_time_do_not_move() {
        let state = roll_with_default_deceleration(3.0, 4.0, 0.0, 0.0, 5.0);
        close(state.x_cm, 3.0);
        close(state.y_cm, 4.0);
        close(roll(3.0, 4.0, 10.0, 0.0, -1.0, 55.0).x_cm, 3.0);
    }

    #[test]
    fn zero_deceleration_preserves_constant_velocity() {
        let state = roll(3.0, 4.0, 10.0, -5.0, 2.0, 0.0);
        close(state.x_cm, 23.0);
        close(state.y_cm, -6.0);
        close(state.velocity_x_cm_per_sec, 10.0);
        close(state.velocity_y_cm_per_sec, -5.0);
    }

    #[test]
    fn near_zero_velocity_is_explicitly_zeroed() {
        let state = roll(3.0, 4.0, 1e-10, 0.0, 1.0, 55.0);
        assert_eq!(state, BallMotionState::new(3.0, 4.0, 0.0, 0.0));
    }
}
