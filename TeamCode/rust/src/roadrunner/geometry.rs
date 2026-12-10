//! Road Runner geometry and forward automatic differentiation.
//!
//! Positions are in inches, angles are in radians, and derivatives use the
//! same unnormalized convention as Road Runner (`[value, d/dx, d²/dx², ...]`).

use std::ops::{Add, Div, Index, Mul, Neg, Sub};

const SNZ_EPS: f64 = 2.2e-15;

/// Small signed offset used to make SE(2) logarithms stable at zero angle.
pub fn snz(x: f64) -> f64 {
    if x >= 0.0 { SNZ_EPS } else { -SNZ_EPS }
}

/// A value and up to three derivatives, truncated just like Road Runner's
/// dynamically sized `DualNum`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DualNum {
    values: [f64; 4],
    len: usize,
}

impl DualNum {
    pub fn new<const N: usize>(values: [f64; N]) -> Self {
        assert!(N <= 4, "only derivatives up to third order are supported");
        let mut out = [0.0; 4];
        out[..N].copy_from_slice(&values);
        Self {
            values: out,
            len: N,
        }
    }

    pub fn constant(value: f64, size: usize) -> Self {
        assert!(
            size <= 4,
            "only derivatives up to third order are supported"
        );
        let mut out = Self {
            values: [0.0; 4],
            len: size,
        };
        if size > 0 {
            out.values[0] = value;
        }
        out
    }

    pub fn variable(value: f64, size: usize) -> Self {
        let mut out = Self::constant(value, size);
        if size > 1 {
            out.values[1] = 1.0;
        }
        out
    }

    pub fn cons(value: f64, derivatives: Self) -> Self {
        assert!(
            derivatives.len < 4,
            "only derivatives up to third order are supported"
        );
        let mut out = Self {
            values: [0.0; 4],
            len: derivatives.len + 1,
        };
        out.values[0] = value;
        out.values[1..=derivatives.len].copy_from_slice(derivatives.values());
        out
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn size(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn value(&self) -> f64 {
        self.values[0]
    }

    pub fn get(&self, index: usize) -> f64 {
        self.values[index]
    }

    pub fn values(&self) -> &[f64] {
        &self.values[..self.len]
    }

    pub fn drop(&self, count: usize) -> Self {
        assert!(
            count <= self.len,
            "cannot drop more values than are present"
        );
        let mut out = [0.0; 4];
        out[..self.len - count].copy_from_slice(&self.values[count..self.len]);
        Self {
            values: out,
            len: self.len - count,
        }
    }

    fn zip_binary(self, rhs: Self, operation: impl Fn(f64, f64, usize) -> f64) -> Self {
        let len = self.len.min(rhs.len);
        let mut values = [0.0; 4];
        for (index, value) in values.iter_mut().enumerate().take(len) {
            *value = operation(self.values[index], rhs.values[index], index);
        }
        Self { values, len }
    }

    pub fn recip(self) -> Self {
        if self.is_empty() {
            return self;
        }
        let mut out = Self::constant(0.0, self.len);
        let recip = 1.0 / self.values[0];
        out.values[0] = recip;
        if self.len == 1 {
            return out;
        }

        let neg_recip = -recip;
        let neg_recip2 = recip * neg_recip;
        let deriv = neg_recip2 * self.values[1];
        out.values[1] = deriv;
        if self.len == 2 {
            return out;
        }

        let int1 = 2.0 * neg_recip * deriv;
        let deriv2 = int1 * self.values[1] + neg_recip2 * self.values[2];
        out.values[2] = deriv2;
        if self.len == 3 {
            return out;
        }

        let int2 = int1 * self.values[2];
        out.values[3] = int2 + neg_recip2 * self.values[3] + int2
            - 2.0 * (deriv * deriv + recip * deriv2) * self.values[1];
        out
    }

    pub fn sqrt(self) -> Self {
        if self.is_empty() {
            return self;
        }
        let mut out = Self::constant(0.0, self.len);
        let sqrt = self.values[0].sqrt();
        out.values[0] = sqrt;
        if self.len == 1 {
            return out;
        }

        let recip = 1.0 / (2.0 * sqrt);
        let deriv = recip * self.values[1];
        out.values[1] = deriv;
        if self.len == 2 {
            return out;
        }

        let neg_recip = -2.0 * recip;
        let neg_recip2 = recip * neg_recip;
        let int1 = neg_recip2 * deriv;
        let second_deriv = int1 * self.values[1] + recip * self.values[2];
        out.values[2] = second_deriv;
        if self.len == 3 {
            return out;
        }

        let int2 = 2.0 * int1;
        out.values[3] = recip * self.values[3]
            + int2 * self.values[2]
            + (deriv * neg_recip * int2 + neg_recip2 * second_deriv) * self.values[1];
        out
    }

    pub fn sin(self) -> Self {
        if self.is_empty() {
            return self;
        }
        let mut out = Self::constant(0.0, self.len);
        let sin = self.values[0].sin();
        out.values[0] = sin;
        if self.len == 1 {
            return out;
        }

        let cos = self.values[0].cos();
        let deriv = cos * self.values[1];
        out.values[1] = deriv;
        if self.len == 2 {
            return out;
        }

        let in_deriv2 = self.values[1] * self.values[1];
        out.values[2] = cos * self.values[2] - sin * in_deriv2;
        if self.len == 3 {
            return out;
        }

        out.values[3] =
            cos * self.values[3] - 3.0 * sin * self.values[1] * self.values[2] - deriv * in_deriv2;
        out
    }

    pub fn cos(self) -> Self {
        if self.is_empty() {
            return self;
        }
        let mut out = Self::constant(0.0, self.len);
        let cos = self.values[0].cos();
        out.values[0] = cos;
        if self.len == 1 {
            return out;
        }

        let sin = self.values[0].sin();
        let neg_in_deriv = -self.values[1];
        let deriv = sin * neg_in_deriv;
        out.values[1] = deriv;
        if self.len == 2 {
            return out;
        }

        let int = cos * neg_in_deriv;
        out.values[2] = int * self.values[1] - sin * self.values[2];
        if self.len == 3 {
            return out;
        }

        out.values[3] = deriv * neg_in_deriv * self.values[1] + 3.0 * int * self.values[2]
            - sin * self.values[3];
        out
    }

    /// Applies the chain rule to change the independent parameter.
    pub fn reparam(self, old_param: Self) -> Self {
        let len = self.len.min(old_param.len);
        if len == 0 {
            return Self::constant(0.0, 0);
        }
        let mut out = Self::constant(self.values[0], len);
        if len == 1 {
            return out;
        }

        out.values[1] = self.values[1] * old_param.values[1];
        if len == 2 {
            return out;
        }

        let old_deriv2 = old_param.values[1] * old_param.values[1];
        out.values[2] = old_deriv2 * self.values[2] + old_param.values[2] * self.values[1];
        if len == 3 {
            return out;
        }

        out.values[3] = self.values[1] * old_param.values[3]
            + (3.0 * self.values[2] * old_param.values[2] + self.values[3] * old_deriv2)
                * old_param.values[1];
        out
    }
}

impl Index<usize> for DualNum {
    type Output = f64;

    fn index(&self, index: usize) -> &Self::Output {
        &self.values[index]
    }
}

impl Add for DualNum {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        self.zip_binary(rhs, |a, b, _| a + b)
    }
}

impl Sub for DualNum {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        self.zip_binary(rhs, |a, b, _| a - b)
    }
}

impl Mul for DualNum {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        let len = self.len.min(rhs.len);
        if len == 0 {
            return Self::constant(0.0, 0);
        }
        let mut out = Self::constant(self.values[0] * rhs.values[0], len);
        if len == 1 {
            return out;
        }
        out.values[1] = self.values[0] * rhs.values[1] + self.values[1] * rhs.values[0];
        if len == 2 {
            return out;
        }
        out.values[2] = self.values[0] * rhs.values[2]
            + self.values[2] * rhs.values[0]
            + 2.0 * self.values[1] * rhs.values[1];
        if len == 3 {
            return out;
        }
        out.values[3] = self.values[0] * rhs.values[3]
            + self.values[3] * rhs.values[0]
            + 3.0 * (self.values[2] * rhs.values[1] + self.values[1] * rhs.values[2]);
        out
    }
}

impl Div for DualNum {
    type Output = Self;

    fn div(self, rhs: Self) -> Self::Output {
        self * rhs.recip()
    }
}

impl Neg for DualNum {
    type Output = Self;

    fn neg(mut self) -> Self::Output {
        for value in self.values.iter_mut().take(self.len) {
            *value = -*value;
        }
        self
    }
}

impl Add<f64> for DualNum {
    type Output = Self;

    fn add(mut self, rhs: f64) -> Self::Output {
        assert!(!self.is_empty(), "cannot add to an empty dual number");
        self.values[0] += rhs;
        self
    }
}

impl Sub<f64> for DualNum {
    type Output = Self;

    fn sub(mut self, rhs: f64) -> Self::Output {
        assert!(
            !self.is_empty(),
            "cannot subtract from an empty dual number"
        );
        self.values[0] -= rhs;
        self
    }
}

impl Mul<f64> for DualNum {
    type Output = Self;

    fn mul(mut self, rhs: f64) -> Self::Output {
        for value in self.values.iter_mut().take(self.len) {
            *value *= rhs;
        }
        self
    }
}

impl Div<f64> for DualNum {
    type Output = Self;

    fn div(mut self, rhs: f64) -> Self::Output {
        for value in self.values.iter_mut().take(self.len) {
            *value /= rhs;
        }
        self
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Vector2d {
    pub x: f64,
    pub y: f64,
}

impl Vector2d {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y
    }

    pub fn sqr_norm(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.sqr_norm().sqrt()
    }

    /// Interprets an already normalized vector as a rotation.
    pub fn angle_cast(self) -> Rotation2d {
        Rotation2d::new(self.x, self.y)
    }
}

impl Add for Vector2d {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl Sub for Vector2d {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(self.x - rhs.x, self.y - rhs.y)
    }
}

impl Neg for Vector2d {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Self::new(-self.x, -self.y)
    }
}

impl Mul<f64> for Vector2d {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self::Output {
        Self::new(self.x * rhs, self.y * rhs)
    }
}

impl Div<f64> for Vector2d {
    type Output = Self;

    fn div(self, rhs: f64) -> Self::Output {
        Self::new(self.x / rhs, self.y / rhs)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vector2dDual {
    pub x: DualNum,
    pub y: DualNum,
}

impl Vector2dDual {
    pub const fn new(x: DualNum, y: DualNum) -> Self {
        Self { x, y }
    }

    pub fn constant(value: Vector2d, size: usize) -> Self {
        Self::new(
            DualNum::constant(value.x, size),
            DualNum::constant(value.y, size),
        )
    }

    pub fn dot(self, rhs: Self) -> DualNum {
        self.x * rhs.x + self.y * rhs.y
    }

    pub fn sqr_norm(self) -> DualNum {
        self.dot(self)
    }

    pub fn norm(self) -> DualNum {
        self.sqr_norm().sqrt()
    }

    pub fn reparam(self, old_param: DualNum) -> Self {
        Self::new(self.x.reparam(old_param), self.y.reparam(old_param))
    }

    pub fn drop(self, count: usize) -> Self {
        Self::new(self.x.drop(count), self.y.drop(count))
    }

    pub fn value(self) -> Vector2d {
        Vector2d::new(self.x.value(), self.y.value())
    }

    pub fn angle_cast(self) -> Rotation2dDual {
        Rotation2dDual::new(self.x, self.y)
    }
}

impl Add for Vector2dDual {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl Add<Vector2d> for Vector2dDual {
    type Output = Self;

    fn add(self, rhs: Vector2d) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl Sub for Vector2dDual {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(self.x - rhs.x, self.y - rhs.y)
    }
}

impl Neg for Vector2dDual {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Self::new(-self.x, -self.y)
    }
}

impl Div<f64> for Vector2dDual {
    type Output = Self;

    fn div(self, rhs: f64) -> Self::Output {
        Self::new(self.x / rhs, self.y / rhs)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotation2d {
    pub real: f64,
    pub imag: f64,
}

impl Rotation2d {
    pub const fn new(real: f64, imag: f64) -> Self {
        Self { real, imag }
    }

    pub fn exp(angle: f64) -> Self {
        Self::new(angle.cos(), angle.sin())
    }

    pub fn from_double(angle: f64) -> Self {
        Self::exp(angle)
    }

    pub fn vec(self) -> Vector2d {
        Vector2d::new(self.real, self.imag)
    }

    pub fn inverse(self) -> Self {
        Self::new(self.real, -self.imag)
    }

    pub fn log(self) -> f64 {
        self.imag.atan2(self.real)
    }

    pub fn to_double(self) -> f64 {
        self.log()
    }
}

impl Add<f64> for Rotation2d {
    type Output = Self;

    fn add(self, rhs: f64) -> Self::Output {
        self * Self::exp(rhs)
    }
}

impl Sub for Rotation2d {
    type Output = f64;

    fn sub(self, rhs: Self) -> Self::Output {
        (rhs.inverse() * self).log()
    }
}

impl Mul for Rotation2d {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self::new(
            self.real * rhs.real - self.imag * rhs.imag,
            self.real * rhs.imag + self.imag * rhs.real,
        )
    }
}

impl Mul<Vector2d> for Rotation2d {
    type Output = Vector2d;

    fn mul(self, rhs: Vector2d) -> Self::Output {
        Vector2d::new(
            self.real * rhs.x - self.imag * rhs.y,
            self.imag * rhs.x + self.real * rhs.y,
        )
    }
}

impl Mul<PoseVelocity2d> for Rotation2d {
    type Output = PoseVelocity2d;

    fn mul(self, rhs: PoseVelocity2d) -> Self::Output {
        PoseVelocity2d::from_parts(self * rhs.linear_vel, rhs.ang_vel)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotation2dDual {
    pub real: DualNum,
    pub imag: DualNum,
}

impl Rotation2dDual {
    pub fn new(real: DualNum, imag: DualNum) -> Self {
        assert_eq!(
            real.len(),
            imag.len(),
            "real and imaginary sizes must match"
        );
        assert!(
            real.len() <= 3,
            "only derivatives up to second order are supported"
        );
        Self { real, imag }
    }

    pub fn exp(angle: DualNum) -> Self {
        Self::new(angle.cos(), angle.sin())
    }

    pub fn constant(rotation: Rotation2d, size: usize) -> Self {
        Self::new(
            DualNum::constant(rotation.real, size),
            DualNum::constant(rotation.imag, size),
        )
    }

    pub fn plus_angle(self, angle: DualNum) -> Self {
        self * Self::exp(angle)
    }

    pub fn inverse(self) -> Self {
        Self::new(self.real, -self.imag)
    }

    pub fn reparam(self, old_param: DualNum) -> Self {
        Self::new(self.real.reparam(old_param), self.imag.reparam(old_param))
    }

    pub fn velocity(self) -> DualNum {
        self.real * self.imag.drop(1) - self.imag * self.real.drop(1)
    }

    pub fn value(self) -> Rotation2d {
        Rotation2d::new(self.real.value(), self.imag.value())
    }
}

impl Add<f64> for Rotation2dDual {
    type Output = Self;

    fn add(self, rhs: f64) -> Self::Output {
        self * Rotation2d::exp(rhs)
    }
}

impl Add<DualNum> for Rotation2dDual {
    type Output = Self;

    fn add(self, rhs: DualNum) -> Self::Output {
        self.plus_angle(rhs)
    }
}

impl Mul for Rotation2dDual {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self::new(
            self.real * rhs.real - self.imag * rhs.imag,
            self.real * rhs.imag + self.imag * rhs.real,
        )
    }
}

impl Mul<Rotation2d> for Rotation2dDual {
    type Output = Self;

    fn mul(self, rhs: Rotation2d) -> Self::Output {
        Self::new(
            self.real * rhs.real - self.imag * rhs.imag,
            self.real * rhs.imag + self.imag * rhs.real,
        )
    }
}

impl Mul<Vector2dDual> for Rotation2dDual {
    type Output = Vector2dDual;

    fn mul(self, rhs: Vector2dDual) -> Self::Output {
        Vector2dDual::new(
            self.real * rhs.x - self.imag * rhs.y,
            self.real * rhs.x + self.imag * rhs.y,
        )
    }
}

impl Mul<Vector2d> for Rotation2dDual {
    type Output = Vector2dDual;

    fn mul(self, rhs: Vector2d) -> Self::Output {
        Vector2dDual::new(
            self.real * rhs.x - self.imag * rhs.y,
            self.real * rhs.x + self.imag * rhs.y,
        )
    }
}

impl Mul<PoseVelocity2dDual> for Rotation2dDual {
    type Output = PoseVelocity2dDual;

    fn mul(self, rhs: PoseVelocity2dDual) -> Self::Output {
        PoseVelocity2dDual::new(self * rhs.linear_vel, rhs.ang_vel)
    }
}

impl Mul<Pose2d> for Rotation2dDual {
    type Output = Pose2dDual;

    fn mul(self, rhs: Pose2d) -> Self::Output {
        Pose2dDual::new(self * rhs.position, self * rhs.heading)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Twist2d {
    pub line: Vector2d,
    pub angle: f64,
}

impl Twist2d {
    pub const fn new(line: Vector2d, angle: f64) -> Self {
        Self { line, angle }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2d {
    pub position: Vector2d,
    pub heading: Rotation2d,
}

impl Pose2d {
    pub fn new(x: f64, y: f64, heading: f64) -> Self {
        Self::from_parts(Vector2d::new(x, y), Rotation2d::exp(heading))
    }

    pub const fn from_parts(position: Vector2d, heading: Rotation2d) -> Self {
        Self { position, heading }
    }

    pub fn exp(twist: Twist2d) -> Self {
        let heading = Rotation2d::exp(twist.angle);
        let u = twist.angle + snz(twist.angle);
        let c = 1.0 - u.cos();
        let s = u.sin();
        let translation = Vector2d::new(
            (s * twist.line.x - c * twist.line.y) / u,
            (c * twist.line.x + s * twist.line.y) / u,
        );
        Self::from_parts(translation, heading)
    }

    pub fn plus(self, twist: Twist2d) -> Self {
        self * Self::exp(twist)
    }

    pub fn minus_exp(self, rhs: Self) -> Self {
        rhs.inverse() * self
    }

    pub fn inverse(self) -> Self {
        Self::from_parts(
            self.heading.inverse() * -self.position,
            self.heading.inverse(),
        )
    }

    pub fn log(self) -> Twist2d {
        let theta = self.heading.log();
        let half_u = 0.5 * theta + snz(theta);
        let v = half_u / half_u.tan();
        Twist2d::new(
            Vector2d::new(
                v * self.position.x + half_u * self.position.y,
                -half_u * self.position.x + v * self.position.y,
            ),
            theta,
        )
    }
}

impl Default for Pose2d {
    fn default() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
}

impl Add<Twist2d> for Pose2d {
    type Output = Self;

    fn add(self, rhs: Twist2d) -> Self::Output {
        self.plus(rhs)
    }
}

impl Sub for Pose2d {
    type Output = Twist2d;

    fn sub(self, rhs: Self) -> Self::Output {
        self.minus_exp(rhs).log()
    }
}

impl Mul for Pose2d {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self::from_parts(
            self.heading * rhs.position + self.position,
            self.heading * rhs.heading,
        )
    }
}

impl Mul<Vector2d> for Pose2d {
    type Output = Vector2d;

    fn mul(self, rhs: Vector2d) -> Self::Output {
        self.heading * rhs + self.position
    }
}

impl Mul<PoseVelocity2d> for Pose2d {
    type Output = PoseVelocity2d;

    fn mul(self, rhs: PoseVelocity2d) -> Self::Output {
        PoseVelocity2d::from_parts(self.heading * rhs.linear_vel, rhs.ang_vel)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct PoseVelocity2d {
    pub linear_vel: Vector2d,
    pub ang_vel: f64,
}

impl PoseVelocity2d {
    pub const fn new(x: f64, y: f64, angular: f64) -> Self {
        Self::from_parts(Vector2d::new(x, y), angular)
    }

    pub const fn from_parts(linear_vel: Vector2d, ang_vel: f64) -> Self {
        Self {
            linear_vel,
            ang_vel,
        }
    }

    pub fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
}

impl Sub for PoseVelocity2d {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::from_parts(self.linear_vel - rhs.linear_vel, self.ang_vel - rhs.ang_vel)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2dDual {
    pub position: Vector2dDual,
    pub heading: Rotation2dDual,
}

impl Pose2dDual {
    pub const fn new(position: Vector2dDual, heading: Rotation2dDual) -> Self {
        Self { position, heading }
    }

    pub fn from_xy_angle(x: DualNum, y: DualNum, heading: DualNum) -> Self {
        Self::new(Vector2dDual::new(x, y), Rotation2dDual::exp(heading))
    }

    pub fn constant(pose: Pose2d, size: usize) -> Self {
        Self::new(
            Vector2dDual::constant(pose.position, size),
            Rotation2dDual::constant(pose.heading, size),
        )
    }

    pub fn inverse(self) -> Self {
        let heading = self.heading.inverse();
        Self::new(heading * -self.position, heading)
    }

    pub fn reparam(self, old_param: DualNum) -> Self {
        Self::new(
            self.position.reparam(old_param),
            self.heading.reparam(old_param),
        )
    }

    pub fn value(self) -> Pose2d {
        Pose2d::from_parts(self.position.value(), self.heading.value())
    }

    pub fn velocity(self) -> PoseVelocity2dDual {
        PoseVelocity2dDual::new(self.position.drop(1), self.heading.velocity())
    }
}

impl Mul<Pose2d> for Pose2dDual {
    type Output = Self;

    fn mul(self, rhs: Pose2d) -> Self::Output {
        Self::new(
            self.heading * rhs.position + self.position,
            self.heading * rhs.heading,
        )
    }
}

impl Mul for Pose2dDual {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self::new(
            self.heading * rhs.position + self.position,
            self.heading * rhs.heading,
        )
    }
}

impl Mul<PoseVelocity2dDual> for Pose2dDual {
    type Output = PoseVelocity2dDual;

    fn mul(self, rhs: PoseVelocity2dDual) -> Self::Output {
        PoseVelocity2dDual::new(self.heading * rhs.linear_vel, rhs.ang_vel)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseVelocity2dDual {
    pub linear_vel: Vector2dDual,
    pub ang_vel: DualNum,
}

impl PoseVelocity2dDual {
    pub const fn new(linear_vel: Vector2dDual, ang_vel: DualNum) -> Self {
        Self {
            linear_vel,
            ang_vel,
        }
    }

    pub fn constant(velocity: PoseVelocity2d, size: usize) -> Self {
        Self::new(
            Vector2dDual::constant(velocity.linear_vel, size),
            DualNum::constant(velocity.ang_vel, size),
        )
    }

    pub fn value(self) -> PoseVelocity2d {
        PoseVelocity2d::from_parts(self.linear_vel.value(), self.ang_vel.value())
    }
}

impl Add<PoseVelocity2d> for PoseVelocity2dDual {
    type Output = Self;

    fn add(self, rhs: PoseVelocity2d) -> Self::Output {
        Self::new(self.linear_vel + rhs.linear_vel, self.ang_vel + rhs.ang_vel)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Twist2dDual {
    pub line: Vector2dDual,
    pub angle: DualNum,
}

impl Twist2dDual {
    pub const fn new(line: Vector2dDual, angle: DualNum) -> Self {
        Self { line, angle }
    }

    pub fn value(self) -> Twist2d {
        Twist2d::new(self.line.value(), self.angle.value())
    }

    pub fn velocity(self) -> PoseVelocity2dDual {
        PoseVelocity2dDual::new(self.line.drop(1), self.angle.drop(1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    #[test]
    fn dual_arithmetic_and_chain_rule_preserve_derivatives() {
        let x = DualNum::new([0.3, 2.0, 0.5]);
        let square = x * x;
        close(square[0], 0.09);
        close(square[1], 1.2);
        close(square[2], 8.3);

        let sine = x.sin();
        close(sine[0], 0.3_f64.sin());
        close(sine[1], 2.0 * 0.3_f64.cos());
        close(sine[2], 0.5 * 0.3_f64.cos() - 4.0 * 0.3_f64.sin());

        let displacement = DualNum::new([1.0, 3.0, 4.0]);
        let path = DualNum::new([2.0, 5.0, 7.0]).reparam(displacement);
        close(path[0], 2.0);
        close(path[1], 15.0);
        close(path[2], 7.0 * 9.0 + 5.0 * 4.0);
    }

    #[test]
    fn dual_drop_uses_derivatives_not_the_original_value() {
        let increments = Twist2dDual::new(
            Vector2dDual::new(DualNum::new([1.0, 0.0]), DualNum::new([2.0, 0.0])),
            DualNum::new([3.0, 0.0]),
        );
        assert_eq!(increments.velocity().value(), PoseVelocity2d::zero());

        let moving = Twist2dDual::new(
            Vector2dDual::new(DualNum::new([0.0, 4.0]), DualNum::new([0.0, 5.0])),
            DualNum::new([0.0, 6.0]),
        );
        assert_eq!(
            moving.velocity().value(),
            PoseVelocity2d::new(4.0, 5.0, 6.0)
        );
    }

    #[test]
    fn pose_exp_and_log_include_zero_rotation_translation() {
        let twist = Twist2d::new(Vector2d::new(4.0, -2.0), 0.0);
        let pose = Pose2d::exp(twist);
        close(pose.position.x, 4.0);
        close(pose.position.y, -2.0);
        close(pose.heading.log(), 0.0);
        let recovered = pose.log();
        close(recovered.line.x, twist.line.x);
        close(recovered.line.y, twist.line.y);
        close(recovered.angle, 0.0);
    }

    #[test]
    fn pose_composition_inverse_and_errors_use_se2_frames() {
        let pose = Pose2d::new(3.0, -4.0, 0.7);
        let identity = pose * pose.inverse();
        close(identity.position.x, 0.0);
        close(identity.position.y, 0.0);
        close(identity.heading.log(), 0.0);

        let target = Pose2d::new(5.0, 1.0, -0.2);
        let error = target.minus_exp(pose);
        let reconstructed = pose * error;
        close(reconstructed.position.x, target.position.x);
        close(reconstructed.position.y, target.position.y);
        close(reconstructed.heading.log(), target.heading.log());
    }
}
