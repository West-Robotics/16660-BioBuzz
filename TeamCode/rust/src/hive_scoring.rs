//! Hive scoring assist (known-target pathway) and shooter model.
//!
//! Port of `hivescoring.kt` and `autonomy.kt` ShooterModel. Pure std-only
//! logic for distance/bearing estimation, shooting zone classification,
//! and flywheel RPM calculations. No Android/FTC SDK dependencies.
//!
//! Hardware adapters supply AprilTag detections and flywheel state; this
//! module computes the motion planning and shot optimization.

use std::f64::consts::PI;

use crate::globals::{
    FLYWHEEL_MIN_FIRING_RPM, FLYWHEEL_MOTOR_MAX_RPM, LAST_SLOT_PREFER_HIGHEST_VALUE, NECTAR_VALUE,
    POLLEN_VALUE, PRIORITY_DISTANCE_WEIGHT, PRIORITY_VALUE_WEIGHT, SHOOTER_CALIBRATION_DISTANCE_CM,
    SHOOTER_CALIBRATION_RPM, SHOOTER_FLYWHEEL_RADIUS_CM, SHOOTER_TRANSFER_EFFICIENCY,
};

/// Configuration constants for hive scoring window and alignment gains.
pub struct HiveScoringConfig;

impl HiveScoringConfig {
    /// Minimum shooting range (cm) - closer than this = TOO_CLOSE (no fire).
    pub const SHOOT_MIN_RANGE_CM: f64 = 60.0;

    /// Maximum shooting range (cm) - fallback until calibration curve is measured.
    pub const SHOOT_MAX_RANGE_CM: f64 = 140.0;

    /// Maximum bearing error (degrees) to be considered aligned.
    pub const SHOOT_MAX_BEARING_DEG: f64 = 10.0;

    /// Target center distance for alignment controller.
    pub const RANGE_CENTER_CM: f64 = (Self::SHOOT_MIN_RANGE_CM + Self::SHOOT_MAX_RANGE_CM) / 2.0;

    /// Forward power per cm of range error.
    pub const RANGE_GAIN: f64 = 0.004;

    /// Turn power per degree of bearing error.
    pub const BEARING_GAIN: f64 = 0.02;

    /// Maximum assist/auto-align drive power.
    pub const ASSIST_MAX_POWER: f64 = 0.30;

    /// Spin-in-place sweep power when no tag visible.
    pub const SEARCH_TURN_POWER: f64 = 0.15;

    /// Search timeout in milliseconds.
    pub const SEARCH_TIMEOUT_MS: f64 = 5000.0;

    /// Alignment timeout in milliseconds.
    pub const ALIGN_TIMEOUT_MS: f64 = 8000.0;

    /// Flywheel run time to launch held balls (milliseconds).
    pub const FIRE_TIME_MS: f64 = 2500.0;

    /// Standoff distance for capture assist (cm).
    pub const CAPTURE_APPROACH_CM: f64 = 18.0;

    /// Forward power per cm for capture assist.
    pub const CAPTURE_RANGE_GAIN: f64 = 0.02;

    /// Strafe power per degree for capture assist.
    pub const CAPTURE_BEARING_GAIN: f64 = 0.02;

    /// Minimum blob area to filter noise (px^2 at 640x480).
    pub const MIN_BLOB_AREA_PX: f64 = 150.0;
}

/// Where the robot currently sits relative to the shooting window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ScoringZone {
    #[default]
    NoTag,
    TooClose,
    InRange,
    TooFar,
    Aligned,
}

/// One hive target measurement (immutable snapshot).
///
/// Official BioBuzz hives are AprilTag CLUSTERS (SDK 12.0), so a target
/// is usually a cluster; the legacy single-tag path remains as a fallback.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct HiveTarget {
    /// Single-tag ID, or -1 when this target is a hive CLUSTER.
    pub tag_id: i32,
    /// "RED SCORING" etc. for clusters, "Tag 34" for the single-tag fallback.
    pub label: String,
    /// Straight-line distance to the aim point (tag or cluster origin), cm.
    pub distance_cm: f64,
    /// Positive = target is right of the camera center, degrees.
    pub bearing_deg: f64,
    pub screen_x: f64,
    pub screen_y: f64,
    /// Single tags only: tag diagonal in pixels — bigger = closer/cleaner.
    pub pixel_diagonal: f64,
    /// Clusters only: percent of the cluster's tags currently visible.
    pub percent_cluster_found: i32,
    /// True when the full 6-DOF pose was available (tag library + calibration).
    pub from_ftc_pose: bool,
    pub timestamp_nanos: i64,
}

impl HiveTarget {
    pub fn new(
        tag_id: i32,
        label: impl Into<String>,
        distance_cm: f64,
        bearing_deg: f64,
        screen_x: f64,
        screen_y: f64,
        pixel_diagonal: f64,
        percent_cluster_found: i32,
        from_ftc_pose: bool,
        timestamp_nanos: i64,
    ) -> Self {
        Self {
            tag_id,
            label: label.into(),
            distance_cm,
            bearing_deg,
            screen_x,
            screen_y,
            pixel_diagonal,
            percent_cluster_found,
            from_ftc_pose,
            timestamp_nanos,
        }
    }
}

/// One ball detection from the FRONT camera blob locators (immutable).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct BallTarget {
    pub label: String,
    /// Horizontal floor-plane distance from robot center, cm.
    pub distance_cm: f64,
    /// Positive = ball is right of the robot centerline, degrees.
    pub bearing_deg: f64,
    pub screen_x: f64,
    pub screen_y: f64,
    pub contour_area: f64,
    pub capture_time_nanos: i64,
    pub position_sigma_cm: f64,
    pub clipped: bool,
}

impl BallTarget {
    pub fn new(
        label: impl Into<String>,
        distance_cm: f64,
        bearing_deg: f64,
        screen_x: f64,
        screen_y: f64,
        contour_area: f64,
        capture_time_nanos: i64,
        position_sigma_cm: f64,
        clipped: bool,
    ) -> Self {
        Self {
            label: label.into(),
            distance_cm,
            bearing_deg,
            screen_x,
            screen_y,
            contour_area,
            capture_time_nanos,
            position_sigma_cm,
            clipped,
        }
    }
}

/// Checks if an AprilTag capture is fresh (within validity window).
///
/// A capture is valid when:
/// - It occurred after the vision system was enabled
/// - It hasn't reached the current frame's timestamp yet
/// - It's not older than the maximum age
pub fn april_tag_capture_is_fresh(
    captured_nanos: i64,
    enabled_since_nanos: i64,
    now_nanos: i64,
    maximum_age_nanos: i64,
) -> bool {
    captured_nanos >= enabled_since_nanos
        && captured_nanos <= now_nanos
        && now_nanos - captured_nanos <= maximum_age_nanos
}

/// Shooter model for RPM-vs-distance calibration and physics estimation.
///
/// The calibration curve lives in globals: `SHOOTER_CALIBRATION_RPM` paired with
/// `SHOOTER_CALIBRATION_DISTANCE_CM`. This object interpolates that curve so
/// the robot can ask "what flywheel RPM lands the ball at X cm?"
pub struct ShooterModel {
    cached_samples: Vec<(f64, f64)>,
}

impl Default for ShooterModel {
    fn default() -> Self {
        Self::new()
    }
}

impl ShooterModel {
    pub fn new() -> Self {
        Self {
            cached_samples: Self::load_calibration(),
        }
    }

    /// Load and cache calibration samples from globals.
    fn load_calibration() -> Vec<(f64, f64)> {
        let rpm = SHOOTER_CALIBRATION_RPM;
        let dist_read = SHOOTER_CALIBRATION_DISTANCE_CM.read().unwrap().clone();
        let mut samples: Vec<(f64, f64)> = rpm
            .iter()
            .zip(dist_read.iter())
            .filter(|(_, dist)| **dist > 0.0)
            .map(|(rpm, dist)| (*rpm, *dist))
            .collect();
        samples.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        samples
    }

    /// Returns true once at least two real calibration points exist.
    pub fn is_calibrated(&self) -> bool {
        self.cached_samples.len() >= 2
    }

    /// Shortest distance the curve covers (closest useful shooting distance).
    pub fn min_range_cm(&self) -> f64 {
        self.cached_samples
            .iter()
            .map(|(_, d)| *d)
            .fold(f64::INFINITY, f64::min)
    }

    /// Longest distance the curve covers (the flywheel's physical reach).
    pub fn max_range_cm(&self) -> f64 {
        self.cached_samples
            .iter()
            .map(|(_, d)| *d)
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Farthest distance we can shoot: calibrated curve's reach, or fallback window.
    ///
    /// Until the curve is measured, the robot should only claim it can hit a hive
    /// it plausibly can.
    pub fn effective_max_range_cm(&self) -> f64 {
        if self.is_calibrated() {
            self.max_range_cm()
        } else {
            HiveScoringConfig::SHOOT_MAX_RANGE_CM
        }
    }

    /// Farthest distance the physics estimate can address.
    ///
    /// This is the ceiling of the estimate's usefulness — beyond it the estimate
    /// would ask for more RPM than the motor can make.
    pub fn estimated_max_range_cm(&self) -> f64 {
        let g = 980.0; // cm/s^2
        let launch_speed = FLYWHEEL_MOTOR_MAX_RPM * 2.0 * PI / 60.0
            * SHOOTER_FLYWHEEL_RADIUS_CM
            * SHOOTER_TRANSFER_EFFICIENCY;
        launch_speed * launch_speed / g
    }

    /// Flywheel RPM needed to land the ball at a given distance.
    ///
    /// Linear interpolation between calibrated samples; distances outside
    /// clamp to the nearest end. Falls back to physics estimate if not calibrated.
    pub fn rpm_for_distance(&self, distance_cm: f64) -> f64 {
        if self.cached_samples.len() < 2 {
            Self::estimated_rpm_for_distance(distance_cm)
        } else {
            Self::interpolate_calibrated(&self.cached_samples, distance_cm)
        }
    }

    /// Linear interpolation of RPM from calibrated (rpm, distance) samples.
    fn interpolate_calibrated(samples: &[(f64, f64)], distance_cm: f64) -> f64 {
        assert!(
            samples.len() >= 2,
            "at least two calibration samples are required"
        );

        let (mut lo, mut hi) = (samples[0], samples[samples.len() - 1]);
        for i in 0..samples.len() - 1 {
            if (distance_cm >= samples[i].1 && distance_cm <= samples[i + 1].1)
                || (distance_cm <= samples[i].1 && distance_cm >= samples[i + 1].1)
            {
                lo = samples[i];
                hi = samples[i + 1];
                break;
            }
        }

        if distance_cm <= lo.1 {
            return lo.0;
        }
        if distance_cm >= hi.1 {
            return hi.0;
        }

        let t = (distance_cm - lo.1) / (hi.1 - lo.1);
        lo.0 + t * (hi.0 - lo.0)
    }

    /// Physics-based estimate of RPM needed for a given distance.
    ///
    /// Used until a real calibration curve exists. Based on projectile physics:
    /// a flywheel of radius r spinning at omega imparts surface speed v = omega * r,
    /// and the ball leaves at roughly that speed. Launched at 45 degrees, a
    /// projectile travels d = v^2 / g, so v = sqrt(d * g).
    pub fn estimated_rpm_for_distance(distance_cm: f64) -> f64 {
        if distance_cm <= 0.0 {
            return FLYWHEEL_MIN_FIRING_RPM;
        }
        let g = 980.0; // cm/s^2
        let launch_speed_cm_per_sec = (distance_cm * g).sqrt();
        let omega_rad_per_sec =
            launch_speed_cm_per_sec / (SHOOTER_FLYWHEEL_RADIUS_CM * SHOOTER_TRANSFER_EFFICIENCY);
        let rpm = omega_rad_per_sec * 60.0 / (2.0 * PI);
        rpm.clamp(FLYWHEEL_MIN_FIRING_RPM, FLYWHEEL_MOTOR_MAX_RPM)
    }

    /// Live summary for telemetry.
    pub fn summary(&self) -> String {
        if self.is_calibrated() {
            format!(
                "calibrated {:.0}-{:.0}cm",
                self.min_range_cm(),
                self.max_range_cm()
            )
        } else {
            "UNCALIBRATED (physics estimate)".to_string()
        }
    }
}

/// Classifies a target against the shooting window (calibration-aware).
pub fn zone_of(t: Option<&HiveTarget>) -> ScoringZone {
    let t = match t {
        Some(t) => t,
        None => return ScoringZone::NoTag,
    };

    let bearing_ok = t.bearing_deg.abs() <= HiveScoringConfig::SHOOT_MAX_BEARING_DEG;
    let shooter_model = ShooterModel::new();
    let effective_max = shooter_model.effective_max_range_cm();

    if t.distance_cm < HiveScoringConfig::SHOOT_MIN_RANGE_CM {
        ScoringZone::TooClose
    } else if t.distance_cm > effective_max {
        ScoringZone::TooFar
    } else if !bearing_ok {
        ScoringZone::InRange // distance OK, still turning to aim
    } else {
        ScoringZone::Aligned
    }
}

/// Computes range correction (forward, turn) powers for alignment.
///
/// Returns (0, 0) with no target. Uses Road Runner convention (CCW positive turn).
pub fn range_correction(t: Option<&HiveTarget>) -> (f64, f64) {
    let t = match t {
        Some(t) => t,
        None => return (0.0, 0.0),
    };

    let range_err = t.distance_cm - HiveScoringConfig::RANGE_CENTER_CM; // + = too far -> drive forward

    // Don't charge toward a tag that's far off-axis; aim first.
    let forward = (HiveScoringConfig::RANGE_GAIN * range_err * t.bearing_deg.to_radians().cos())
        .clamp(
            -HiveScoringConfig::ASSIST_MAX_POWER,
            HiveScoringConfig::ASSIST_MAX_POWER,
        );
    let turn = (-HiveScoringConfig::BEARING_GAIN * t.bearing_deg).clamp(
        -HiveScoringConfig::ASSIST_MAX_POWER,
        HiveScoringConfig::ASSIST_MAX_POWER,
    );

    (forward, turn)
}

/// BallLocator provides ball detection and selection for capture assist and autonomous.
pub struct BallLocator;

impl BallLocator {
    /// Nearest ball for teleop capture assist.
    pub fn nearest_ball(balls: &[BallTarget]) -> Option<&BallTarget> {
        balls
            .iter()
            .min_by(|a, b| a.distance_cm.partial_cmp(&b.distance_cm).unwrap())
    }

    /// Nearest flower for pull-out phase.
    pub fn nearest_flower(candidates: &[BallTarget]) -> Option<&BallTarget> {
        candidates
            .iter()
            .filter(|b| b.label == "Flower")
            .min_by(|a, b| a.distance_cm.partial_cmp(&b.distance_cm).unwrap())
    }

    /// Point value of a target.
    pub fn ball_value_of(t: &BallTarget) -> f64 {
        match t.label.as_str() {
            "Nectar Blue" | "Nectar Red" => NECTAR_VALUE,
            _ => POLLEN_VALUE,
        }
    }

    /// Normal-slot utility: value density balancing worth against travel.
    pub fn utility_of(t: &BallTarget) -> f64 {
        Self::ball_value_of(t) * PRIORITY_VALUE_WEIGHT
            / (1.0 + (t.distance_cm / 100.0) * PRIORITY_DISTANCE_WEIGHT)
    }

    /// Capacity-aware priority choice for autonomous.
    /// - remainingSlots <= 0 -> null (full, stop collecting)
    /// - exactly one slot left -> highest-value ball outright
    /// - otherwise -> highest utility
    pub fn best_ball(balls: &[BallTarget], remaining_slots: i32) -> Option<&BallTarget> {
        if remaining_slots <= 0 {
            return None;
        }
        let candidates: Vec<&BallTarget> = balls.iter().filter(|b| b.label != "Flower").collect();
        if candidates.is_empty() {
            return None;
        }

        if remaining_slots == 1 && LAST_SLOT_PREFER_HIGHEST_VALUE {
            candidates
                .iter()
                .max_by(|a, b| {
                    Self::ball_value_of(*a)
                        .partial_cmp(&Self::ball_value_of(*b))
                        .unwrap()
                        .then_with(|| (*a).distance_cm.partial_cmp(&(*b).distance_cm).unwrap())
                })
                .copied()
        } else {
            candidates
                .iter()
                .max_by(|a, b| {
                    Self::utility_of(*a)
                        .partial_cmp(&Self::utility_of(*b))
                        .unwrap()
                })
                .copied()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_april_tag_capture_is_fresh_pre_enable_rejected() {
        assert!(!april_tag_capture_is_fresh(900, 1_000, 1_050, 500));
        assert!(april_tag_capture_is_fresh(1_000, 1_000, 1_050, 500));
        assert!(april_tag_capture_is_fresh(1_025, 1_000, 1_050, 500));
    }

    #[test]
    fn test_april_tag_capture_is_fresh_age_limit_inclusive() {
        assert!(april_tag_capture_is_fresh(1_000, 0, 1_500, 500));
        assert!(!april_tag_capture_is_fresh(999, 0, 1_500, 500));
        assert!(!april_tag_capture_is_fresh(1_501, 0, 1_500, 500));
    }

    #[test]
    fn test_shooter_model_estimated_rpm_increases_with_distance() {
        let near = ShooterModel::estimated_rpm_for_distance(80.0);
        let mid = ShooterModel::estimated_rpm_for_distance(150.0);
        let far = ShooterModel::estimated_rpm_for_distance(250.0);
        assert!(near < mid, "closer needs less RPM");
        assert!(mid < far, "farther needs more RPM");
    }

    #[test]
    fn test_shooter_model_estimate_stays_in_range() {
        for d in [1.0, 50.0, 100.0, 200.0, 400.0, 1000.0] {
            let rpm = ShooterModel::estimated_rpm_for_distance(d);
            assert!(rpm >= FLYWHEEL_MIN_FIRING_RPM, "rpm {rpm} at {d}cm too low");
            assert!(rpm <= FLYWHEEL_MOTOR_MAX_RPM, "rpm {rpm} at {d}cm too high");
        }
    }

    #[test]
    fn test_shooter_model_uncalibrated_does_not_fire_flat_out() {
        let model = ShooterModel::new();
        // The old behavior (full speed at every distance) is replaced
        let rpm = model.rpm_for_distance(100.0);
        assert!(
            rpm < FLYWHEEL_MOTOR_MAX_RPM,
            "short shot should not fire at max RPM: {rpm}"
        );
    }

    #[test]
    fn test_shooter_model_effective_range_is_realistic_window() {
        let model = ShooterModel::new();
        let expected = HiveScoringConfig::SHOOT_MAX_RANGE_CM;
        let actual = model.effective_max_range_cm();
        assert!(
            (actual - expected).abs() < 1e-9,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn test_zone_of_no_tag() {
        assert_eq!(zone_of(None), ScoringZone::NoTag);
    }

    #[test]
    fn test_zone_of_too_close() {
        let target = HiveTarget::new(
            -1, "TEST", 30.0, // distance < SHOOT_MIN_RANGE_CM
            0.0, 400.0, 240.0, 0.0, 0, true, 0,
        );
        assert_eq!(zone_of(Some(&target)), ScoringZone::TooClose);
    }

    #[test]
    fn test_zone_of_aligned() {
        let target = HiveTarget::new(
            -1, "TEST", 100.0, // in range
            0.0,   // bearing within limit
            400.0, 240.0, 0.0, 0, true, 0,
        );
        assert_eq!(zone_of(Some(&target)), ScoringZone::Aligned);
    }

    #[test]
    fn test_zone_of_in_range_turning() {
        let target = HiveTarget::new(
            -1, "TEST", 100.0, // in range
            15.0,  // bearing exceeds limit
            400.0, 240.0, 0.0, 0, true, 0,
        );
        assert_eq!(zone_of(Some(&target)), ScoringZone::InRange);
    }

    #[test]
    fn test_range_correction_zero_target() {
        assert_eq!(range_correction(None), (0.0, 0.0));
    }

    #[test]
    fn test_range_correction_center() {
        let target = HiveTarget::new(
            -1,
            "TEST",
            HiveScoringConfig::RANGE_CENTER_CM,
            0.0,
            400.0,
            240.0,
            0.0,
            0,
            true,
            0,
        );
        let (forward, turn) = range_correction(Some(&target));
        assert!(forward.abs() < 1e-9, "forward should be near zero");
        assert!(turn.abs() < 1e-9, "turn should be near zero");
    }

    #[test]
    fn test_ball_locator_selection() {
        let balls = vec![
            BallTarget::new("Pollen", 100.0, 5.0, 400.0, 240.0, 500.0, 0, 5.0, false),
            BallTarget::new(
                "Nectar Blue",
                80.0,
                -3.0,
                400.0,
                240.0,
                600.0,
                0,
                5.0,
                false,
            ),
            BallTarget::new("Flower", 50.0, 2.0, 400.0, 240.0, 300.0, 0, 5.0, false),
        ];

        // Nearest ball (by distance)
        let nearest = BallLocator::nearest_ball(&balls);
        assert!(nearest.is_some());
        assert_eq!(nearest.unwrap().label, "Flower");

        // Nearest flower
        let nearest_flower = BallLocator::nearest_flower(&balls);
        assert!(nearest_flower.is_some());
        assert_eq!(nearest_flower.unwrap().label, "Flower");

        // Ball value
        let pollen = balls.iter().find(|b| b.label == "Pollen").unwrap();
        let nectar = balls.iter().find(|b| b.label == "Nectar Blue").unwrap();
        assert_eq!(BallLocator::ball_value_of(pollen), 1.0);
        assert_eq!(BallLocator::ball_value_of(nectar), 2.0);
    }

    #[test]
    fn test_shooter_model_interpolation() {
        let samples = vec![(1000.0, 100.0), (2000.0, 200.0), (3000.0, 400.0)];
        let rpm = ShooterModel::interpolate_calibrated(&samples, 300.0);
        assert!((rpm - 2500.0).abs() < 1e-9, "expected 2500, got {rpm}");
    }

    #[test]
    fn test_shooter_model_zero_distance() {
        let rpm = ShooterModel::estimated_rpm_for_distance(0.0);
        assert!(rpm.is_finite(), "RPM should be finite");
        assert!(
            rpm >= FLYWHEEL_MIN_FIRING_RPM,
            "RPM should be at least min firing RPM"
        );
    }

    #[test]
    fn test_shooter_model_physics_estimate_range() {
        let model = ShooterModel::default();
        let ceiling = model.estimated_max_range_cm();
        assert!(
            ceiling > 300.0,
            "ceiling should be far above the shooting window"
        );

        let window = model.effective_max_range_cm();
        assert!(
            window < ceiling,
            "shooting window must be inside estimate's reach"
        );

        let rpm_at_window = ShooterModel::estimated_rpm_for_distance(window);
        assert!(
            rpm_at_window <= FLYWHEEL_MOTOR_MAX_RPM,
            "RPM at window must be achievable"
        );
    }
}
