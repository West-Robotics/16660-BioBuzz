//! Single source of truth for mecanum motor polarity and command mixing.

use crate::globals;

pub const FL_REVERSED: bool = false;
pub const FR_REVERSED: bool = true;
pub const BL_REVERSED: bool = true;
pub const BR_REVERSED: bool = false;

/// Mixes forward, right-strafe, and clockwise-turn intent into FL, FR, BL, BR.
///
/// The normalizer is `max(|forward| + |strafe| + |turn|, 1)`, exactly as in
/// the hardware-tested Macaroni `DrivetrainFreshies` scheme. Inputs outside the
/// documented `[-1, 1]` range
/// are normalized rather than clamped individually.
pub fn mix(forward: f64, strafe: f64, turn: f64) -> [f64; 4] {
    let magnitude = forward.abs() + strafe.abs() + turn.abs();
    // kotlin.math.max propagates NaN; f64::max does not.
    let denominator = if magnitude.is_nan() {
        f64::NAN
    } else {
        magnitude.max(1.0)
    };
    [
        (forward + strafe + turn) / denominator,
        (forward - strafe - turn) / denominator,
        (forward - strafe + turn) / denominator,
        (forward + strafe - turn) / denominator,
    ]
}

pub fn summary() -> Vec<(&'static str, String)> {
    vec![
        (
            "frontleft",
            format!(
                "{} ({})",
                globals::DRIVETRAIN_FRONT_LEFT,
                if FL_REVERSED { "REVERSE" } else { "FORWARD" }
            ),
        ),
        (
            "frontright",
            format!(
                "{} ({})",
                globals::DRIVETRAIN_FRONT_RIGHT,
                if FR_REVERSED { "REVERSE" } else { "FORWARD" }
            ),
        ),
        (
            "backleft",
            format!(
                "{} ({})",
                globals::DRIVETRAIN_BACK_LEFT,
                if BL_REVERSED { "REVERSE" } else { "FORWARD" }
            ),
        ),
        (
            "backright",
            format!(
                "{} ({})",
                globals::DRIVETRAIN_BACK_RIGHT,
                if BR_REVERSED { "REVERSE" } else { "FORWARD" }
            ),
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn macaroni_mix(forward: f64, strafe: f64, turn: f64) -> [f64; 4] {
        let denominator = (forward.abs() + strafe.abs() + turn.abs()).max(1.0);
        [
            (forward + strafe + turn) / denominator,
            (forward - strafe - turn) / denominator,
            (forward - strafe + turn) / denominator,
            (forward + strafe - turn) / denominator,
        ]
    }

    #[test]
    fn mixing_reproduces_the_proven_macaroni_scheme_exactly() {
        for forward in [-1.0, -0.3, 0.0, 0.7, 1.0] {
            for strafe in [-1.0, -0.3, 0.0, 0.7, 1.0] {
                for turn in [-1.0, -0.3, 0.0, 0.7, 1.0] {
                    let actual = mix(forward, strafe, turn);
                    let expected = macaroni_mix(forward, strafe, turn);
                    for wheel in 0..4 {
                        assert!(
                            (actual[wheel] - expected[wheel]).abs() <= 1e-9,
                            "mismatch at ({forward},{strafe},{turn}) wheel {wheel}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn polarity_flags_match_the_configured_motor_directions() {
        assert!(!FL_REVERSED);
        assert!(BL_REVERSED);
        assert!(FR_REVERSED);
        assert!(!BR_REVERSED);
    }

    #[test]
    fn forward_and_backward_drive_every_wheel_together() {
        assert!(mix(1.0, 0.0, 0.0).iter().all(|wheel| *wheel > 0.0));
        assert!(mix(-1.0, 0.0, 0.0).iter().all(|wheel| *wheel < 0.0));
    }

    #[test]
    fn strafe_and_turn_use_opposite_wheel_pairs() {
        let strafe = mix(0.0, 1.0, 0.0);
        assert!(strafe[0] * strafe[3] > 0.0);
        assert!(strafe[1] * strafe[2] > 0.0);
        assert!(strafe[0] * strafe[1] < 0.0);

        let turn = mix(0.0, 0.0, 1.0);
        assert!(turn[0] * turn[2] > 0.0);
        assert!(turn[1] * turn[3] > 0.0);
        assert!(turn[0] * turn[1] < 0.0);
    }

    #[test]
    fn no_wheel_is_commanded_beyond_full_power() {
        for forward in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            for strafe in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                for turn in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                    for wheel in mix(forward, strafe, turn) {
                        assert!(wheel.abs() <= 1.0 + 1e-9);
                    }
                }
            }
        }
    }

    #[test]
    fn mixing_is_linear_and_opposites_cancel() {
        assert_eq!(mix(0.0, 0.0, 0.0), [0.0; 4]);
        let one = mix(0.5, 0.0, 0.0);
        let two = mix(1.0, 0.0, 0.0);
        let back = mix(-1.0, 0.0, 0.0);
        for wheel in 0..4 {
            assert!((two[wheel] - one[wheel] * 2.0).abs() <= 1e-9);
            assert!((two[wheel] + back[wheel]).abs() <= 1e-9);
        }
    }

    #[test]
    fn summary_exposes_names_and_configured_directions() {
        let summary = summary();
        assert_eq!(summary[0], ("frontleft", "frontleft (FORWARD)".to_owned()));
        assert_eq!(
            summary[1],
            ("frontright", "frontright (REVERSE)".to_owned())
        );
        assert_eq!(summary[2], ("backleft", "backleft (REVERSE)".to_owned()));
        assert_eq!(summary[3], ("backright", "backright (FORWARD)".to_owned()));
    }
}
