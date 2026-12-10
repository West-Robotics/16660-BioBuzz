//! Physical drivetrain measurements and all derived geometry/conversions.

use std::f64::consts::PI;

pub use crate::odometry::WheelSpec;

pub const DRIVE_WHEEL_DIAMETER_CM: f64 = 10.4;
pub const DRIVE_MOTOR_CPR: f64 = 28.0;
pub const DRIVE_GEAR_RATIO: f64 = 19.2;
pub const TRACK_WIDTH_CM: f64 = 42.0;
pub const WHEELBASE_CM: f64 = 32.0;
pub const MECANUM_LATERAL_SLIP: f64 = 1.0;

pub const DEAD_WHEEL_DIAMETER_CM: f64 = 3.8;
pub const DEAD_WHEEL_TICKS_PER_REV: f64 = 4096.0;
pub const PAR0_X_CM: f64 = -16.0;
pub const PAR0_Y_CM: f64 = 8.5;
pub const PAR1_X_CM: f64 = -16.0;
pub const PAR1_Y_CM: f64 = -8.5;
pub const PERP_X_CM: f64 = -1.0;
pub const PERP_Y_CM: f64 = 21.0;
pub const PAR0_REVERSED: bool = false;
pub const PAR1_REVERSED: bool = false;
pub const PERP_REVERSED: bool = false;

/// Motor encoder counts per wheel revolution; no additional gear factor is
/// applied by wheel-radian conversions.
pub const DRIVE_TICKS_PER_WHEEL_REV: f64 = DRIVE_MOTOR_CPR * DRIVE_GEAR_RATIO;
pub const DRIVE_CM_PER_TICK: f64 = PI * DRIVE_WHEEL_DIAMETER_CM / DRIVE_TICKS_PER_WHEEL_REV;
pub const DRIVE_MOTOR_MAX_RPM: f64 = 312.0;
pub const DRIVE_FREE_SPEED_IN_PER_SEC: f64 =
    DRIVE_MOTOR_MAX_RPM * PI * DRIVE_WHEEL_DIAMETER_CM / 60.0 / 2.54;

pub const RR_KS: f64 = 0.6;
pub const RR_BATTERY_VOLTS: f64 = 12.6;
pub const RR_KA: f64 = 0.0;
pub const RR_KV: f64 =
    DRIVE_CM_PER_TICK / 2.54 * (RR_BATTERY_VOLTS - RR_KS) / DRIVE_FREE_SPEED_IN_PER_SEC;
pub const RR_IN_PER_TICK: f64 = DRIVE_CM_PER_TICK / 2.54;
pub const RR_LATERAL_IN_PER_TICK: f64 = RR_IN_PER_TICK * MECANUM_LATERAL_SLIP;
pub const RR_TRACK_WIDTH_TICKS: f64 = (TRACK_WIDTH_CM / 2.54) / RR_IN_PER_TICK;
pub const DEAD_WHEEL_IN_PER_TICK: f64 =
    PI * DEAD_WHEEL_DIAMETER_CM / DEAD_WHEEL_TICKS_PER_REV / 2.54;

/// Centimeters of robot travel to wheel radians (NextFTC position units).
pub fn cm_to_wheel_rad(cm: f64) -> f64 {
    2.0 * cm / DRIVE_WHEEL_DIAMETER_CM
}

/// Centimeters of robot travel to nearest encoder ticks.
///
/// Kotlin rounds exact half-ticks toward positive infinity, saturates values
/// outside the `Int` range, and rejects NaN.
pub fn cm_to_wheel_ticks(cm: f64) -> i32 {
    round_to_i32(cm / (PI * DRIVE_WHEEL_DIAMETER_CM) * DRIVE_TICKS_PER_WHEEL_REV)
}

fn round_to_i32(value: f64) -> i32 {
    assert!(!value.is_nan(), "Cannot round NaN value");
    if value >= i32::MAX as f64 {
        i32::MAX
    } else if value <= i32::MIN as f64 {
        i32::MIN
    } else {
        (value + 0.5).floor() as i32
    }
}

pub fn turn_radius_cm() -> f64 {
    (WHEELBASE_CM * WHEELBASE_CM + TRACK_WIDTH_CM * TRACK_WIDTH_CM).sqrt() / 2.0
}

pub fn turn_to_wheel_rad(degrees: f64) -> f64 {
    cm_to_wheel_rad(turn_radius_cm() * degrees * PI / 180.0)
}

pub fn dead_wheels_in() -> [WheelSpec; 3] {
    [
        WheelSpec::new(PAR0_X_CM / 2.54, PAR0_Y_CM / 2.54, 0.0),
        WheelSpec::new(PAR1_X_CM / 2.54, PAR1_Y_CM / 2.54, 0.0),
        WheelSpec::new(PERP_X_CM / 2.54, PERP_Y_CM / 2.54, PI / 2.0),
    ]
}

pub const fn dead_wheel_reversed() -> [bool; 3] {
    [PAR0_REVERSED, PAR1_REVERSED, PERP_REVERSED]
}

/// Telemetry-ready setup values in the same order as the Kotlin summary.
pub fn summary() -> Vec<(&'static str, String)> {
    vec![
        (
            "ticks / wheel rev",
            format!(
                "{:.1} (spec: CPR {:.0} x ratio {:.2})",
                DRIVE_TICKS_PER_WHEEL_REV, DRIVE_MOTOR_CPR, DRIVE_GEAR_RATIO
            ),
        ),
        (
            "travel / tick",
            format!("{:.5} cm ({:.5} in)", DRIVE_CM_PER_TICK, RR_IN_PER_TICK),
        ),
        ("RR inPerTick", format!("{:.6}", RR_IN_PER_TICK)),
        (
            "RR lateralInPerTick",
            format!("{:.6}", RR_LATERAL_IN_PER_TICK),
        ),
        (
            "RR trackWidthTicks",
            format!(
                "{:.1} (track {:.1} cm)",
                RR_TRACK_WIDTH_TICKS, TRACK_WIDTH_CM
            ),
        ),
        (
            "turn radius",
            format!(
                "{:.1} cm (wheelbase {:.1}, track {:.1})",
                turn_radius_cm(),
                WHEELBASE_CM,
                TRACK_WIDTH_CM
            ),
        ),
        (
            "dead wheel in/tick",
            format!(
                "{:.6} (d={:.2}cm, {:.0} ticks/rev)",
                DEAD_WHEEL_IN_PER_TICK, DEAD_WHEEL_DIAMETER_CM, DEAD_WHEEL_TICKS_PER_REV
            ),
        ),
        (
            "par0",
            format!(
                "({:.1}, {:.1}) cm{}",
                PAR0_X_CM,
                PAR0_Y_CM,
                if PAR0_REVERSED { " [REV]" } else { "" }
            ),
        ),
        (
            "par1",
            format!(
                "({:.1}, {:.1}) cm{}",
                PAR1_X_CM,
                PAR1_Y_CM,
                if PAR1_REVERSED { " [REV]" } else { "" }
            ),
        ),
        (
            "perp",
            format!(
                "({:.1}, {:.1}) cm{}",
                PERP_X_CM,
                PERP_Y_CM,
                if PERP_REVERSED { " [REV]" } else { "" }
            ),
        ),
        (
            "50 cm straight-line",
            format!("= {} ticks (tape-measure this!)", cm_to_wheel_ticks(50.0)),
        ),
        (
            "90 deg spin",
            format!("= {:.1} wheel rad/side", turn_to_wheel_rad(90.0)),
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn ticks_per_wheel_rev_is_cpr_times_gear_ratio() {
        close(DRIVE_TICKS_PER_WHEEL_REV, 28.0 * 19.2, 1e-9);
    }

    #[test]
    fn one_wheel_revolution_travels_pi_times_diameter() {
        close(
            DRIVE_CM_PER_TICK * DRIVE_TICKS_PER_WHEEL_REV,
            PI * DRIVE_WHEEL_DIAMETER_CM,
            1e-9,
        );
    }

    #[test]
    fn cm_to_ticks_and_back_round_trips() {
        let ticks = cm_to_wheel_ticks(100.0);
        close(ticks as f64 * DRIVE_CM_PER_TICK, 100.0, 0.5);
    }

    #[test]
    fn half_ticks_round_toward_positive_infinity() {
        let half_tick_cm = DRIVE_CM_PER_TICK / 2.0;
        assert_eq!(cm_to_wheel_ticks(half_tick_cm), 1);
        assert_eq!(cm_to_wheel_ticks(-half_tick_cm), 0);
        assert_eq!(cm_to_wheel_ticks(-1.5 * DRIVE_CM_PER_TICK), -1);
    }

    #[test]
    #[should_panic(expected = "Cannot round NaN value")]
    fn nan_ticks_are_rejected_like_kotlin() {
        cm_to_wheel_ticks(f64::NAN);
    }

    #[test]
    fn wheel_radians_never_include_the_gear_ratio() {
        close(
            cm_to_wheel_rad(PI * DRIVE_WHEEL_DIAMETER_CM),
            2.0 * PI,
            1e-9,
        );
    }

    #[test]
    fn road_runner_defaults_are_consistent_with_geometry() {
        close(
            RR_IN_PER_TICK * RR_TRACK_WIDTH_TICKS,
            TRACK_WIDTH_CM / 2.54,
            1e-9,
        );
        close(
            RR_LATERAL_IN_PER_TICK,
            RR_IN_PER_TICK * MECANUM_LATERAL_SLIP,
            1e-12,
        );
    }

    #[test]
    fn dead_wheel_geometry_converts_cm_to_inches_with_right_angles() {
        let wheels = dead_wheels_in();
        close(wheels[0].x, PAR0_X_CM / 2.54, 1e-12);
        close(wheels[0].y, PAR0_Y_CM / 2.54, 1e-12);
        close(wheels[0].angle_rad, 0.0, 1e-12);
        close(wheels[1].angle_rad, 0.0, 1e-12);
        close(wheels[1].y, PAR1_Y_CM / 2.54, 1e-12);
        close(wheels[2].x, PERP_X_CM / 2.54, 1e-12);
        close(wheels[2].angle_rad, PI / 2.0, 1e-12);
    }

    #[test]
    fn dead_wheel_inches_per_tick_derives_from_pod_diameter() {
        close(
            DEAD_WHEEL_IN_PER_TICK,
            PI * DEAD_WHEEL_DIAMETER_CM / 2.54 / DEAD_WHEEL_TICKS_PER_REV,
            1e-12,
        );
    }

    #[test]
    fn turn_radius_follows_wheelbase_and_track_width() {
        close(
            turn_radius_cm(),
            (WHEELBASE_CM * WHEELBASE_CM + TRACK_WIDTH_CM * TRACK_WIDTH_CM).sqrt() / 2.0,
            1e-9,
        );
    }

    #[test]
    fn feedforward_requests_full_battery_at_free_speed() {
        assert!((10.0..=120.0).contains(&DRIVE_FREE_SPEED_IN_PER_SEC));
        close(
            RR_KS + (RR_KV / RR_IN_PER_TICK) * DRIVE_FREE_SPEED_IN_PER_SEC,
            RR_BATTERY_VOLTS,
            1e-9,
        );
        let half = DRIVE_FREE_SPEED_IN_PER_SEC / 2.0;
        let volts = RR_KS + (RR_KV / RR_IN_PER_TICK) * half;
        assert!(volts < 8.0 && volts > 4.0);
    }

    #[test]
    fn free_speed_and_static_friction_match_hardware_specs() {
        close(
            DRIVE_FREE_SPEED_IN_PER_SEC,
            DRIVE_MOTOR_MAX_RPM * PI * DRIVE_WHEEL_DIAMETER_CM / 60.0 / 2.54,
            1e-9,
        );
        assert!((0.2..=1.5).contains(&RR_KS));
        assert!(RR_KS / RR_BATTERY_VOLTS < 0.15);
    }
}
