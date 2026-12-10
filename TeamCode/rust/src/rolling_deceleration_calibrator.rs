//! Rolling-ball deceleration calibration from down-camera observations.

const INITIAL_STATUS: &str = "press B, then roll one ball straight through the down camera";
const RECORDING_STATUS: &str = "recording — keep the robot still and roll ONE ball straight";
const VALID_STATUS: &str = "valid fit; repeat in another direction or press Y to clear";

#[derive(Debug, Clone, PartialEq)]
pub struct RollingBallObservation {
    pub label: String,
    pub forward_cm: f64,
    pub left_cm: f64,
    pub capture_time_nanos: i64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RollingDecelerationResult {
    pub deceleration_cm_per_sec2: f64,
    pub fit_r2: f64,
    pub distance_cm: f64,
    pub duration_sec: f64,
    pub sample_count: usize,
}

#[derive(Debug, Clone)]
struct Sample {
    time_nanos: i64,
    label: String,
    forward_cm: f64,
    left_cm: f64,
}

#[derive(Debug, Clone, Copy)]
struct RegressionPoint {
    distance_cm: f64,
    speed_squared: f64,
}

/// Fits `v² = v0² - 2*a*distance` across a free-rolling observation.
#[derive(Debug, Clone)]
pub struct RollingDecelerationCalibrator {
    samples: Vec<Sample>,
    completed_results: Vec<RollingDecelerationResult>,
    capturing: bool,
    last_result: Option<RollingDecelerationResult>,
    status: String,
}

impl RollingDecelerationCalibrator {
    pub fn new() -> Self {
        Self {
            samples: Vec::new(),
            completed_results: Vec::new(),
            capturing: false,
            last_result: None,
            status: INITIAL_STATUS.to_owned(),
        }
    }

    pub fn capturing(&self) -> bool {
        self.capturing
    }

    pub fn last_result(&self) -> Option<&RollingDecelerationResult> {
        self.last_result.as_ref()
    }

    pub fn status(&self) -> &str {
        &self.status
    }

    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    pub fn valid_run_count(&self) -> usize {
        self.completed_results.len()
    }

    pub fn start(&mut self) {
        self.samples.clear();
        self.last_result = None;
        self.capturing = true;
        self.status = RECORDING_STATUS.to_owned();
    }

    pub fn stop(&mut self) -> Option<RollingDecelerationResult> {
        self.capturing = false;
        let result = self.estimate();
        self.last_result = result.clone();
        if let Some(ref result) = result {
            self.completed_results.push(result.clone());
            self.status = VALID_STATUS.to_owned();
        }
        self.samples.clear();
        result
    }

    pub fn clear_runs(&mut self) {
        if self.capturing {
            return;
        }
        self.completed_results.clear();
        self.last_result = None;
        self.status = INITIAL_STATUS.to_owned();
    }

    pub fn update(&mut self, observations: &[RollingBallObservation], now_nanos: i64) {
        if !self.capturing || observations.is_empty() {
            return;
        }
        let previous = self.samples.last().cloned();
        let observation = match previous.as_ref() {
            None => observations.iter().min_by(|a, b| {
                compare_f64(a.forward_cm.hypot(a.left_cm), b.forward_cm.hypot(b.left_cm))
            }),
            Some(previous) => observations
                .iter()
                .filter(|it| it.label == previous.label)
                .min_by(|a, b| {
                    compare_f64(
                        (a.forward_cm - previous.forward_cm).hypot(a.left_cm - previous.left_cm),
                        (b.forward_cm - previous.forward_cm).hypot(b.left_cm - previous.left_cm),
                    )
                }),
        };
        let Some(observation) = observation else {
            return;
        };
        let timestamp = if observation.capture_time_nanos > 0 {
            observation.capture_time_nanos
        } else {
            now_nanos
        };
        if let Some(ref previous) = previous {
            if timestamp <= previous.time_nanos {
                return;
            }
            let jump = (observation.forward_cm - previous.forward_cm)
                .hypot(observation.left_cm - previous.left_cm);
            if timestamp.wrapping_sub(previous.time_nanos) > 250_000_000 || jump > 40.0 {
                self.samples.clear();
            }
        }
        self.samples.push(Sample {
            time_nanos: timestamp,
            label: observation.label.clone(),
            forward_cm: observation.forward_cm,
            left_cm: observation.left_cm,
        });
    }

    pub fn median_deceleration(&self) -> Option<f64> {
        if self.completed_results.is_empty() {
            return None;
        }
        let mut sorted: Vec<f64> = self
            .completed_results
            .iter()
            .map(|result| result.deceleration_cm_per_sec2)
            .collect();
        sorted.sort_by(|a, b| compare_f64(*a, *b));
        let middle = sorted.len() / 2;
        if sorted.len() % 2 == 0 {
            Some((sorted[middle - 1] + sorted[middle]) / 2.0)
        } else {
            Some(sorted[middle])
        }
    }

    fn estimate(&mut self) -> Option<RollingDecelerationResult> {
        let duration_sec = if self.samples.len() >= 2 {
            self.samples
                .last()
                .expect("length checked")
                .time_nanos
                .wrapping_sub(self.samples.first().expect("length checked").time_nanos)
                as f64
                / 1e9
        } else {
            0.0
        };
        if self.samples.len() < 6 || duration_sec < 0.35 {
            self.status =
                "need at least 6 samples over 0.35 s; roll more slowly through the view".to_owned();
            return None;
        }

        let mut regression = Vec::new();
        let mut path_distance = 0.0;
        for index in 1..self.samples.len() {
            let before = &self.samples[index - 1];
            let after = &self.samples[index];
            let dt = after.time_nanos.wrapping_sub(before.time_nanos) as f64 / 1e9;
            if dt < 0.008 {
                continue;
            }
            let distance =
                (after.forward_cm - before.forward_cm).hypot(after.left_cm - before.left_cm);
            let speed = distance / dt;
            if speed > 500.0 {
                self.status =
                    "implausible speed jump; keep only the rolling ball in view".to_owned();
                return None;
            }
            path_distance += distance;
            regression.push(RegressionPoint {
                distance_cm: path_distance - distance / 2.0,
                speed_squared: speed * speed,
            });
        }
        let first = self.samples.first().expect("length checked");
        let last = self.samples.last().expect("length checked");
        let direct_distance =
            (last.forward_cm - first.forward_cm).hypot(last.left_cm - first.left_cm);
        if path_distance < 30.0 || regression.len() < 5 {
            self.status = "need at least 30 cm of continuous rolling travel".to_owned();
            return None;
        }
        if direct_distance / path_distance < 0.85 {
            self.status = "path was not straight enough; roll without collisions or sideways turns"
                .to_owned();
            return None;
        }

        let mean_x = regression
            .iter()
            .fold(0.0, |sum, point| sum + point.distance_cm)
            / regression.len() as f64;
        let mean_y = regression
            .iter()
            .fold(0.0, |sum, point| sum + point.speed_squared)
            / regression.len() as f64;
        let variance_x = regression.iter().fold(0.0, |sum, point| {
            sum + (point.distance_cm - mean_x) * (point.distance_cm - mean_x)
        });
        if variance_x < 1e-6 {
            self.status = "not enough distance variation for a fit".to_owned();
            return None;
        }
        let slope = regression.iter().fold(0.0, |sum, point| {
            sum + (point.distance_cm - mean_x) * (point.speed_squared - mean_y)
        }) / variance_x;
        let intercept = mean_y - slope * mean_x;
        let deceleration = -slope / 2.0;
        let mean_squared = regression.iter().fold(0.0, |sum, point| {
            sum + (point.speed_squared - mean_y) * (point.speed_squared - mean_y)
        });
        let residual = regression.iter().fold(0.0, |sum, point| {
            let error = point.speed_squared - (intercept + slope * point.distance_cm);
            sum + error * error
        });
        let r2 = if mean_squared > 1e-6 {
            1.0 - residual / mean_squared
        } else {
            0.0
        };
        if !(5.0..=300.0).contains(&deceleration)
            || r2 < 0.70
            || intercept <= 0.0
            || intercept + slope * path_distance < 0.0
        {
            self.status = format!(
                "poor deceleration fit (R²={}); use a smooth straight roll with no intake/robot contact",
                format_fixed_half_up(r2, 2)
            );
            return None;
        }
        Some(RollingDecelerationResult {
            deceleration_cm_per_sec2: deceleration,
            fit_r2: r2,
            distance_cm: path_distance,
            duration_sec,
            sample_count: self.samples.len(),
        })
    }
}

impl Default for RollingDecelerationCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

fn compare_f64(a: f64, b: f64) -> std::cmp::Ordering {
    use std::cmp::Ordering;
    if a < b {
        Ordering::Less
    } else if a > b {
        Ordering::Greater
    } else if a.is_nan() {
        if b.is_nan() {
            Ordering::Equal
        } else {
            Ordering::Greater
        }
    } else if b.is_nan() {
        Ordering::Less
    } else if a == 0.0 && b == 0.0 {
        match (a.is_sign_negative(), b.is_sign_negative()) {
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            _ => Ordering::Equal,
        }
    } else {
        Ordering::Equal
    }
}

/// Java Formatter uses half-up decimal rounding and these non-finite spellings.
fn format_fixed_half_up(value: f64, digits: usize) -> String {
    if value.is_nan() {
        return "NaN".to_owned();
    }
    if value == f64::INFINITY {
        return "Infinity".to_owned();
    }
    if value == f64::NEG_INFINITY {
        return "-Infinity".to_owned();
    }
    let factor = 10_f64.powi(digits as i32);
    let scaled = value.abs() * factor;
    let rounded = if scaled.is_finite() {
        (scaled + 0.5).floor() / factor
    } else {
        value.abs()
    };
    let body = format!("{rounded:.digits$}");
    if value.is_sign_negative() {
        format!("-{body}")
    } else {
        body
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn roll(
        calibrator: &mut RollingDecelerationCalibrator,
        deceleration: f64,
        curved: bool,
        duration_sec: f64,
    ) -> Option<RollingDecelerationResult> {
        calibrator.start();
        let dt = 0.05;
        let mut speed = 120.0;
        let mut forward = 0.0;
        let steps = (duration_sec / dt) as i32;
        for index in 0..=steps {
            let observation = RollingBallObservation {
                label: "Pollen".to_owned(),
                forward_cm: forward,
                left_cm: if curved {
                    20.0 * (index as f64 * 0.8).sin()
                } else {
                    0.0
                },
                capture_time_nanos: 1_000_000_000 + (index as f64 * dt * 1e9) as i64,
            };
            calibrator.update(
                std::slice::from_ref(&observation),
                observation.capture_time_nanos,
            );
            let next_speed = (speed - deceleration * dt).max(0.0);
            forward += (speed + next_speed) / 2.0 * dt;
            speed = next_speed;
        }
        calibrator.stop()
    }

    #[test]
    fn constant_deceleration_is_recovered_from_the_complete_path() {
        let result = roll(&mut RollingDecelerationCalibrator::new(), 40.0, false, 1.2)
            .expect("valid rolling fit");
        assert!((result.deceleration_cm_per_sec2 - 40.0).abs() < 0.2);
        assert!(result.fit_r2 > 0.999);
        assert!(result.distance_cm > 100.0);
        assert_eq!(result.sample_count, 24);
    }

    #[test]
    fn curved_contact_path_is_rejected() {
        assert!(roll(&mut RollingDecelerationCalibrator::new(), 40.0, true, 1.2,).is_none());
    }

    #[test]
    fn short_observation_is_rejected() {
        assert!(roll(&mut RollingDecelerationCalibrator::new(), 100.0, false, 0.1,).is_none());
    }

    #[test]
    fn valid_repeated_runs_report_median_deceleration() {
        let mut calibrator = RollingDecelerationCalibrator::new();
        assert!(roll(&mut calibrator, 30.0, false, 1.2).is_some());
        assert!(roll(&mut calibrator, 50.0, false, 1.2).is_some());
        assert_eq!(calibrator.valid_run_count(), 2);
        assert!((calibrator.median_deceleration().expect("median") - 40.0).abs() < 0.3);
        calibrator.clear_runs();
        assert_eq!(calibrator.valid_run_count(), 0);
        assert_eq!(calibrator.status(), INITIAL_STATUS);
    }

    #[test]
    fn capture_gap_or_jump_starts_a_new_sample_sequence() {
        let mut calibrator = RollingDecelerationCalibrator::new();
        calibrator.start();
        for (time, forward) in [(1_000_000_000, 0.0), (1_050_000_000, 5.0)] {
            calibrator.update(
                &[RollingBallObservation {
                    label: "Pollen".to_owned(),
                    forward_cm: forward,
                    left_cm: 0.0,
                    capture_time_nanos: time,
                }],
                time,
            );
        }
        calibrator.update(
            &[RollingBallObservation {
                label: "Pollen".to_owned(),
                forward_cm: 100.0,
                left_cm: 0.0,
                capture_time_nanos: 1_100_000_000,
            }],
            1_100_000_000,
        );
        assert_eq!(calibrator.sample_count(), 1);
    }
}
