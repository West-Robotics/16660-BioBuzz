use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelSpec {
    pub x: f64,
    pub y: f64,
    pub angle_rad: f64,
}

impl WheelSpec {
    pub const fn new(x: f64, y: f64, angle_rad: f64) -> Self {
        Self { x, y, angle_rad }
    }
}

#[derive(Debug, Clone)]
pub struct Kinematics {
    cos: [f64; 3],
    sin: [f64; 3],
    rotation: [f64; 3],
    p00: f64,
    p01: f64,
    p10: f64,
    p11: f64,
    inverse: [f64; 9],
    velocity_valid: bool,
}

impl Kinematics {
    pub fn new(wheels: &[WheelSpec]) -> Self {
        assert_eq!(wheels.len(), 3, "three wheels are required");
        let mut cos = [0.0; 3];
        let mut sin = [0.0; 3];
        let mut rotation = [0.0; 3];
        let mut sxx = 0.0;
        let mut sxy = 0.0;
        let mut syy = 0.0;
        for (i, wheel) in wheels.iter().enumerate() {
            cos[i] = wheel.angle_rad.cos();
            sin[i] = wheel.angle_rad.sin();
            rotation[i] = wheel.x * sin[i] - wheel.y * cos[i];
            sxx += cos[i] * cos[i];
            sxy += cos[i] * sin[i];
            syy += sin[i] * sin[i];
        }
        let position_det = sxx * syy - sxy * sxy;
        let (p00, p01, p10, p11) = if position_det.abs() >= 1e-9 {
            (
                syy / position_det,
                -sxy / position_det,
                -sxy / position_det,
                sxx / position_det,
            )
        } else {
            (0.0, 0.0, 0.0, 0.0)
        };

        let a = cos;
        let b = sin;
        let c = rotation;
        let det = a[0] * (b[1] * c[2] - c[1] * b[2]) - b[0] * (a[1] * c[2] - c[1] * a[2])
            + c[0] * (a[1] * b[2] - b[1] * a[2]);
        let mut inverse = [0.0; 9];
        let velocity_valid = det.abs() >= 1e-9;
        if velocity_valid {
            inverse[0] = (b[1] * c[2] - c[1] * b[2]) / det;
            inverse[1] = (c[0] * b[2] - b[0] * c[2]) / det;
            inverse[2] = (b[0] * c[1] - c[0] * b[1]) / det;
            inverse[3] = (c[1] * a[2] - a[1] * c[2]) / det;
            inverse[4] = (a[0] * c[2] - c[0] * a[2]) / det;
            inverse[5] = (c[0] * a[1] - a[0] * c[1]) / det;
            inverse[6] = (a[1] * b[2] - b[1] * a[2]) / det;
            inverse[7] = (a[2] * b[0] - a[0] * b[2]) / det;
            inverse[8] = (a[0] * b[1] - b[0] * a[1]) / det;
        }
        Self {
            cos,
            sin,
            rotation,
            p00,
            p01,
            p10,
            p11,
            inverse,
            velocity_valid,
        }
    }

    pub fn position_delta(&self, measured_in: &[f64], heading_delta: f64) -> (f64, f64) {
        assert_eq!(measured_in.len(), 3, "wheel/measurement count mismatch");
        let mut bx = 0.0;
        let mut by = 0.0;
        for i in 0..3 {
            let measured = measured_in[i] - self.rotation[i] * heading_delta;
            bx += self.cos[i] * measured;
            by += self.sin[i] * measured;
        }
        (self.p00 * bx + self.p01 * by, self.p10 * bx + self.p11 * by)
    }

    pub fn velocity(&self, measured_in_per_sec: &[f64]) -> (f64, f64, f64) {
        assert_eq!(
            measured_in_per_sec.len(),
            3,
            "wheel/measurement count mismatch"
        );
        if !self.velocity_valid {
            return (0.0, 0.0, 0.0);
        }
        let m = &self.inverse;
        let r = measured_in_per_sec;
        (
            m[0] * r[0] + m[1] * r[1] + m[2] * r[2],
            m[3] * r[0] + m[4] * r[1] + m[5] * r[2],
            m[6] * r[0] + m[7] * r[1] + m[8] * r[2],
        )
    }
}

pub fn inches_per_tick(ticks_per_rev: f64, diameter_in: f64) -> f64 {
    PI * diameter_in / ticks_per_rev
}

pub fn signed(measured: f64, reversed: bool) -> f64 {
    if reversed { -measured } else { measured }
}

pub fn position_delta(wheels: &[WheelSpec], measured_in: &[f64], heading_delta: f64) -> (f64, f64) {
    assert_eq!(
        wheels.len(),
        measured_in.len(),
        "wheel/measurement count mismatch"
    );
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    let mut syy = 0.0;
    let mut bx = 0.0;
    let mut by = 0.0;
    for (wheel, measured) in wheels.iter().zip(measured_in) {
        let cos = wheel.angle_rad.cos();
        let sin = wheel.angle_rad.sin();
        let value = measured - (wheel.x * sin - wheel.y * cos) * heading_delta;
        sxx += cos * cos;
        sxy += cos * sin;
        syy += sin * sin;
        bx += cos * value;
        by += sin * value;
    }
    let det = sxx * syy - sxy * sxy;
    if det.abs() < 1e-9 {
        return (0.0, 0.0);
    }
    ((syy * bx - sxy * by) / det, (sxx * by - sxy * bx) / det)
}

pub fn velocity(wheels: &[WheelSpec], measured_in_per_sec: &[f64]) -> (f64, f64, f64) {
    assert_eq!(
        wheels.len(),
        measured_in_per_sec.len(),
        "wheel/measurement count mismatch"
    );
    assert_eq!(wheels.len(), 3, "three wheels are required");
    let mut a = [0.0; 3];
    let mut b = [0.0; 3];
    let mut c = [0.0; 3];
    for (i, wheel) in wheels.iter().enumerate() {
        a[i] = wheel.angle_rad.cos();
        b[i] = wheel.angle_rad.sin();
        c[i] = wheel.x * b[i] - wheel.y * a[i];
    }
    let r = measured_in_per_sec;
    let det3 = |m0: f64, m1: f64, m2: f64| {
        m0 * (b[1] * c[2] - c[1] * b[2]) - m1 * (b[0] * c[2] - c[0] * b[2])
            + m2 * (b[0] * c[1] - c[0] * b[1])
    };
    let d = det3(a[0], a[1], a[2]);
    if d.abs() < 1e-9 {
        return (0.0, 0.0, 0.0);
    }
    let vx = det3(r[0], r[1], r[2]) / d;
    let vy = (a[0] * (r[1] * c[2] - c[1] * r[2]) - r[0] * (a[1] * c[2] - c[1] * a[2])
        + c[0] * (a[1] * r[2] - r[1] * a[2]))
        / d;
    let omega = (a[0] * (b[1] * r[2] - r[1] * b[2]) - b[0] * (a[1] * r[2] - r[1] * a[2])
        + r[0] * (a[1] * b[2] - b[1] * a[2]))
        / d;
    (vx, vy, omega)
}

pub fn wrap_degrees(angle: f64) -> f64 {
    ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wheels() -> [WheelSpec; 3] {
        [
            WheelSpec::new(0.0, 6.0, 0.0),
            WheelSpec::new(0.0, -6.0, 0.0),
            WheelSpec::new(-6.0, 0.0, PI / 2.0),
        ]
    }

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    #[test]
    fn forward_and_strafe_position() {
        let wheels = wheels();
        let (dx, dy) = position_delta(&wheels, &[10.0, 10.0, 0.0], 0.0);
        close(dx, 10.0);
        close(dy, 0.0);
        let (dx, dy) = position_delta(&wheels, &[0.0, 0.0, 5.0], 0.0);
        close(dx, 0.0);
        close(dy, 5.0);
    }

    #[test]
    fn rotation_is_removed_from_translation() {
        let wheels = wheels();
        let delta = 0.1;
        let arc = |wheel: WheelSpec| {
            (wheel.x * wheel.angle_rad.sin() - wheel.y * wheel.angle_rad.cos()) * delta
        };
        let (dx, dy) = position_delta(
            &wheels,
            &[arc(wheels[0]), arc(wheels[1]), arc(wheels[2])],
            delta,
        );
        close(dx, 0.0);
        close(dy, 0.0);
        let (dx, dy) = position_delta(
            &wheels,
            &[10.0 + arc(wheels[0]), 10.0 + arc(wheels[1]), arc(wheels[2])],
            delta,
        );
        close(dx, 10.0);
        close(dy, 0.0);
    }

    #[test]
    fn velocity_solves_translation_and_rotation() {
        let wheels = wheels();
        let (vx, vy, omega) = velocity(&wheels, &[20.0, 20.0, 0.0]);
        close(vx, 20.0);
        close(vy, 0.0);
        close(omega, 0.0);
        let (vx, vy, omega) = velocity(&wheels, &[-6.0, 6.0, -1.0]);
        close(vx, 0.0);
        close(vy, 5.0);
        close(omega, 1.0);
    }

    #[test]
    fn precomputed_matches_direct() {
        let wheels = wheels();
        let kinematics = Kinematics::new(&wheels);
        let positions = [10.2, 9.8, 3.1];
        let velocities = [-6.0, 6.0, -1.0];
        let expected_position = position_delta(&wheels, &positions, 0.08);
        let actual_position = kinematics.position_delta(&positions, 0.08);
        close(actual_position.0, expected_position.0);
        close(actual_position.1, expected_position.1);
        let expected_velocity = velocity(&wheels, &velocities);
        let actual_velocity = kinematics.velocity(&velocities);
        close(actual_velocity.0, expected_velocity.0);
        close(actual_velocity.1, expected_velocity.1);
        close(actual_velocity.2, expected_velocity.2);
    }

    #[test]
    fn degenerate_layout_returns_zero() {
        let wheels = [WheelSpec::new(0.0, 0.0, 0.0); 3];
        assert_eq!(position_delta(&wheels, &[1.0; 3], 0.0), (0.0, 0.0));
        assert_eq!(velocity(&wheels, &[1.0; 3]), (0.0, 0.0, 0.0));
        let kinematics = Kinematics::new(&wheels);
        assert_eq!(kinematics.position_delta(&[1.0; 3], 0.0), (0.0, 0.0));
        assert_eq!(kinematics.velocity(&[1.0; 3]), (0.0, 0.0, 0.0));
    }

    #[test]
    fn conversions_and_wrapping_match_contract() {
        close(inches_per_tick(2000.0, 1.37795), PI * 1.37795 / 2000.0);
        close(signed(5.0, true), -5.0);
        close(signed(5.0, false), 5.0);
        close(wrap_degrees(190.0), -170.0);
        close(wrap_degrees(-190.0), 170.0);
        close(wrap_degrees(180.0), -180.0);
        close(wrap_degrees(-180.0), -180.0);
        close(wrap_degrees(360.0), 0.0);
    }
}
