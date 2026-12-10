//! Two-axis constant-velocity Kalman filter with rolling-ball prediction.

pub use crate::globals::{
    BALL_ROLLING_DECELERATION_CM_PER_SEC2, WM_FILTER_ACCEL_NOISE_CM_PER_SEC2,
    WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC, WM_MEASUREMENT_SIGMA_CM,
};

#[derive(Debug, Clone)]
struct Axis {
    value: f64,
    velocity: f64,
    position_variance: f64,
    cross_variance: f64,
    velocity_variance: f64,
}

impl Axis {
    fn new(value: f64, velocity: f64, position_sigma: f64) -> Self {
        Self {
            value,
            velocity,
            position_variance: position_sigma * position_sigma,
            cross_variance: 0.0,
            velocity_variance: WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC
                * WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC,
        }
    }

    fn predict(&mut self, new_value: f64, new_velocity: f64, dt_sec: f64) {
        let dt2 = dt_sec * dt_sec;
        let acceleration_variance =
            WM_FILTER_ACCEL_NOISE_CM_PER_SEC2 * WM_FILTER_ACCEL_NOISE_CM_PER_SEC2;
        self.position_variance += 2.0 * dt_sec * self.cross_variance
            + dt2 * self.velocity_variance
            + 0.25 * acceleration_variance * dt2 * dt2;
        self.cross_variance +=
            dt_sec * self.velocity_variance + 0.5 * acceleration_variance * dt2 * dt_sec;
        self.velocity_variance += acceleration_variance * dt2;
        self.value = new_value;
        self.velocity = new_velocity;
    }

    fn update(&mut self, measurement: f64, measurement_variance: f64) {
        let old_position_variance = self.position_variance;
        let old_cross_variance = self.cross_variance;
        let innovation_variance = old_position_variance + measurement_variance;
        let position_gain = old_position_variance / innovation_variance;
        let velocity_gain = old_cross_variance / innovation_variance;
        let innovation = measurement - self.value;
        self.value += position_gain * innovation;
        self.velocity += velocity_gain * innovation;
        self.position_variance =
            coerce_at_least((1.0 - position_gain) * old_position_variance, 1e-6);
        self.cross_variance = (1.0 - position_gain) * old_cross_variance;
        self.velocity_variance = coerce_at_least(
            self.velocity_variance - velocity_gain * old_cross_variance,
            1e-6,
        );
    }

    fn inflate_position(&mut self, additional_sigma_cm: f64) {
        self.position_variance += additional_sigma_cm * additional_sigma_cm;
    }
}

fn coerce_at_least(value: f64, minimum: f64) -> f64 {
    if value < minimum { minimum } else { value }
}

#[derive(Debug, Clone, Copy)]
struct Prediction {
    x_cm: f64,
    y_cm: f64,
    velocity_x_cm_per_sec: f64,
    velocity_y_cm_per_sec: f64,
}

#[derive(Debug, Clone)]
pub struct BallTrackFilter {
    x_axis: Axis,
    y_axis: Axis,
}

impl BallTrackFilter {
    /// Creates a filter with explicit initial state and position uncertainty.
    pub fn new(
        x_cm: f64,
        y_cm: f64,
        velocity_x_cm_per_sec: f64,
        velocity_y_cm_per_sec: f64,
        initial_position_sigma_cm: f64,
    ) -> Self {
        Self {
            x_axis: Axis::new(x_cm, velocity_x_cm_per_sec, initial_position_sigma_cm),
            y_axis: Axis::new(y_cm, velocity_y_cm_per_sec, initial_position_sigma_cm),
        }
    }

    /// Kotlin-default constructor: zero velocity and 5 cm position sigma.
    pub fn at_rest(x_cm: f64, y_cm: f64) -> Self {
        Self::new(x_cm, y_cm, 0.0, 0.0, WM_MEASUREMENT_SIGMA_CM)
    }

    pub fn with_position_sigma(x_cm: f64, y_cm: f64, initial_position_sigma_cm: f64) -> Self {
        Self::new(x_cm, y_cm, 0.0, 0.0, initial_position_sigma_cm)
    }

    pub fn x_cm(&self) -> f64 {
        self.x_axis.value
    }

    pub fn y_cm(&self) -> f64 {
        self.y_axis.value
    }

    pub fn velocity_x_cm_per_sec(&self) -> f64 {
        self.x_axis.velocity
    }

    pub fn velocity_y_cm_per_sec(&self) -> f64 {
        self.y_axis.velocity
    }

    pub fn x_position_variance(&self) -> f64 {
        self.x_axis.position_variance
    }

    pub fn y_position_variance(&self) -> f64 {
        self.y_axis.position_variance
    }

    pub fn position_sigma_cm(&self) -> f64 {
        ((self.x_position_variance() + self.y_position_variance()) / 2.0).sqrt()
    }

    pub fn predict(&mut self, dt_sec: f64, rolling_ball: bool) {
        if dt_sec <= 0.0 {
            return;
        }
        let prediction = if rolling_ball {
            roll_prediction(
                self.x_cm(),
                self.y_cm(),
                self.velocity_x_cm_per_sec(),
                self.velocity_y_cm_per_sec(),
                dt_sec,
                BALL_ROLLING_DECELERATION_CM_PER_SEC2,
            )
        } else {
            Prediction {
                x_cm: self.x_cm() + self.velocity_x_cm_per_sec() * dt_sec,
                y_cm: self.y_cm() + self.velocity_y_cm_per_sec() * dt_sec,
                velocity_x_cm_per_sec: self.velocity_x_cm_per_sec(),
                velocity_y_cm_per_sec: self.velocity_y_cm_per_sec(),
            }
        };
        self.x_axis
            .predict(prediction.x_cm, prediction.velocity_x_cm_per_sec, dt_sec);
        self.y_axis
            .predict(prediction.y_cm, prediction.velocity_y_cm_per_sec, dt_sec);
    }

    pub fn update(&mut self, x_cm: f64, y_cm: f64, measurement_sigma_cm: f64) {
        let variance = measurement_sigma_cm * measurement_sigma_cm;
        self.x_axis.update(x_cm, variance);
        self.y_axis.update(y_cm, variance);
    }

    pub fn inflate_position(&mut self, additional_sigma_cm: f64) {
        self.x_axis.inflate_position(additional_sigma_cm);
        self.y_axis.inflate_position(additional_sigma_cm);
    }
}

/// Exact constant-deceleration rollout, including stopping inside the step.
fn roll_prediction(
    x_cm: f64,
    y_cm: f64,
    velocity_x_cm_per_sec: f64,
    velocity_y_cm_per_sec: f64,
    dt_sec: f64,
    deceleration_cm_per_sec2: f64,
) -> Prediction {
    if dt_sec <= 0.0 {
        return Prediction {
            x_cm,
            y_cm,
            velocity_x_cm_per_sec,
            velocity_y_cm_per_sec,
        };
    }
    let speed = velocity_x_cm_per_sec.hypot(velocity_y_cm_per_sec);
    if speed < 1e-9 {
        return Prediction {
            x_cm,
            y_cm,
            velocity_x_cm_per_sec: 0.0,
            velocity_y_cm_per_sec: 0.0,
        };
    }
    if deceleration_cm_per_sec2 <= 0.0 {
        return Prediction {
            x_cm: x_cm + velocity_x_cm_per_sec * dt_sec,
            y_cm: y_cm + velocity_y_cm_per_sec * dt_sec,
            velocity_x_cm_per_sec,
            velocity_y_cm_per_sec,
        };
    }

    let stop_after_sec = speed / deceleration_cm_per_sec2;
    let moving_sec = dt_sec.min(stop_after_sec);
    let final_speed = coerce_at_least(speed - deceleration_cm_per_sec2 * dt_sec, 0.0);
    let average_moving_speed = (speed + (speed - deceleration_cm_per_sec2 * moving_sec)) / 2.0;
    let distance = average_moving_speed * moving_sec;
    let ux = velocity_x_cm_per_sec / speed;
    let uy = velocity_y_cm_per_sec / speed;
    Prediction {
        x_cm: x_cm + ux * distance,
        y_cm: y_cm + uy * distance,
        velocity_x_cm_per_sec: ux * final_speed,
        velocity_y_cm_per_sec: uy * final_speed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nonrolling_prediction_is_constant_velocity_and_inflates_covariance() {
        let mut filter = BallTrackFilter::new(0.0, 0.0, 60.0, 80.0, 5.0);
        filter.predict(0.5, false);
        assert!((filter.x_cm() - 30.0).abs() < 1e-9);
        assert!((filter.y_cm() - 40.0).abs() < 1e-9);
        assert_eq!(filter.velocity_x_cm_per_sec(), 60.0);
        assert_eq!(filter.velocity_y_cm_per_sec(), 80.0);
        let expected_variance =
            25.0 + 0.25 * 75.0_f64.powi(2) + 0.25 * 35.0_f64.powi(2) * 0.5_f64.powi(4);
        assert!((filter.x_position_variance() - expected_variance).abs() < 1e-9);
    }

    #[test]
    fn rolling_prediction_stops_at_the_exact_stopping_distance() {
        let mut filter = BallTrackFilter::new(10.0, 20.0, 100.0, 0.0, 0.0);
        filter.predict(10.0, true);
        assert!((filter.x_cm() - (10.0 + 100.0_f64.powi(2) / 110.0)).abs() < 1e-9);
        assert!((filter.y_cm() - 20.0).abs() < 1e-9);
        assert_eq!(filter.velocity_x_cm_per_sec(), 0.0);
        assert_eq!(filter.velocity_y_cm_per_sec(), 0.0);
    }

    #[test]
    fn partial_rollout_preserves_direction_and_reduces_speed() {
        let mut filter = BallTrackFilter::new(0.0, 0.0, 60.0, 80.0, 0.0);
        filter.predict(0.5, true);
        assert!((filter.x_cm() - 25.875).abs() < 1e-9);
        assert!((filter.y_cm() - 34.5).abs() < 1e-9);
        assert!((filter.velocity_x_cm_per_sec() - 43.5).abs() < 1e-9);
        assert!((filter.velocity_y_cm_per_sec() - 58.0).abs() < 1e-9);
    }

    #[test]
    fn update_uses_the_same_measurement_variance_on_both_axes() {
        let mut filter = BallTrackFilter::new(0.0, 10.0, 0.0, 0.0, 5.0);
        filter.update(10.0, 30.0, 5.0);
        assert!((filter.x_cm() - 5.0).abs() < 1e-9);
        assert!((filter.y_cm() - 20.0).abs() < 1e-9);
        assert!((filter.x_position_variance() - 12.5).abs() < 1e-9);
        assert!((filter.y_position_variance() - 12.5).abs() < 1e-9);
    }

    #[test]
    fn stationary_ball_negative_time_and_inflation_match_original_behavior() {
        let mut filter = BallTrackFilter::new(3.0, 4.0, 10.0, 0.0, 5.0);
        filter.predict(-1.0, true);
        assert_eq!(filter.x_cm(), 3.0);
        assert_eq!(filter.position_sigma_cm(), 5.0);
        filter.inflate_position(12.0);
        assert!((filter.position_sigma_cm() - 13.0).abs() < 1e-9);

        let mut stopped = BallTrackFilter::at_rest(3.0, 4.0);
        stopped.predict(5.0, true);
        assert_eq!(stopped.x_cm(), 3.0);
        assert_eq!(stopped.y_cm(), 4.0);
    }
}
