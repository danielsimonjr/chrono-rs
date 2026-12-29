//! Double-precision geometry following ChVector2, ChVector3, ChQuaternion and ChFrame
//! in src/chrono/core. Rotations are active, right-handed and in radians.

use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

// Only set from the two manual diagnostic tests.
thread_local! {
    pub static ROLLING_PROBE: std::cell::Cell<Option<u8>> = const { std::cell::Cell::new(None) };
    pub static ROLLING_LOG: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

thread_local! {
    pub static REVERSE_STEP: std::cell::Cell<usize> = const { std::cell::Cell::new(usize::MAX) };
}

pub fn sample_reverse(label: &str, data: impl std::fmt::Debug) {
    use std::fmt::Write;
    let step = REVERSE_STEP.get();
    if (515..=538).contains(&step) {
        ROLLING_LOG.with_borrow_mut(|s| writeln!(s, "{label} {step} {data:?}").unwrap());
    }
}

pub fn rolling_record(label: &str, x: f64, y: f64, output: f64) -> f64 {
    use std::fmt::Write;
    if ROLLING_PROBE.get().is_some() {
        ROLLING_LOG
            .with_borrow_mut(|s| writeln!(s, "{label} {x:.17e} {y:.17e} {output:.17e}").unwrap());
    }
    output
}

mod mapped;
pub use mapped::Mapped;
mod planar;
mod single;
mod turn;
pub use single::{
    f32_from_bytes, f32_to_bytes, Coordsysf, Framef, IntVector, Mat3f, Quatf, Vec2b, Vec2f, Vec2i,
    Vec3b, Vec3f, Vec3i, Wrenchf,
};
pub use turn::turn_sin_cos;
pub(crate) use turn::{
    camber_atan2, cardan_asin, cardan_atan2, lug_angle, motor_sin_cos, rolling_tanh,
};
pub(crate) mod stream;
pub(crate) mod sum;
pub mod utils;
mod vector;
pub use planar::{PlanarHull, Vec2};

mod coordsys;
mod frame;
pub use coordsys::Coordsys;
pub use frame::Wrench;

// Platform hypot implementations can differ by one bit. That changes
// normalized contact directions and can select a different BB iterate.
// Use Borges' corrected hypotenuse algorithm with the same operation order
// on native and Wasm. Scale by powers of two to keep squares in range.
pub(crate) fn hypot(x: f64, y: f64) -> f64 {
    if !x.is_finite() || !y.is_finite() {
        return x.hypot(y);
    }
    let (a, b) = (x.abs().max(y.abs()), x.abs().min(y.abs()));
    if b == 0. || b <= a * (0.5 * f64::EPSILON) {
        return a;
    }
    const SCALE: f64 = f64::from_bits((1023 + 600) << 52);
    let scale = if a > f64::from_bits((1023 + 500) << 52) {
        1. / SCALE
    } else if a < f64::from_bits((1023 - 450) << 52) {
        SCALE
    } else {
        1.
    };
    let (a, b) = (a * scale, b * scale);
    let h = (a * a + b * b).sqrt();
    // Evaluate h² - a² - b² with a small, exact subtraction first.
    let error = if h <= 2. * b {
        let d = h - b;
        a * (2. * d - a) + (d - 2. * (a - b)) * d
    } else {
        let d = h - a;
        (4. * d - b) * b + d * d + 2. * d * (a - 2. * b)
    };
    (h - error / (2. * h)) / scale
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

// ChContact builds the tangent plane from the normal and global Y.
pub(crate) fn contact_axes(n: Vec3) -> [Vec3; 3] {
    let n = n * n.norm_squared().sqrt().recip();
    let mut z = n.cross(Vec3::Y);
    if z.norm_squared() == 0. {
        z = n.cross(Vec3::X + Vec3::Y);
    }
    let z = z * z.norm_squared().sqrt().recip();
    [n, z.cross(n), z]
}

impl Vec3 {
    pub const ZERO: Self = Self::new(0., 0., 0.);
    pub const X: Self = Self::new(1., 0., 0.);
    pub const Y: Self = Self::new(0., 1., 0.);
    pub const Z: Self = Self::new(0., 0., 1.);

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    pub fn cross(self, rhs: Self) -> Self {
        Self::new(
            self.y * rhs.z - self.z * rhs.y,
            self.z * rhs.x - self.x * rhs.z,
            self.x * rhs.y - self.y * rhs.x,
        )
    }

    pub fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        hypot(hypot(self.x, self.y), self.z)
    }

    /// Chrono uses the positive x axis for a vector of zero length.
    #[must_use]
    pub fn normalized(mut self) -> Self {
        self.normalize();
        self
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    fn mul(self, rhs: Vec3) -> Vec3 {
        rhs * self
    }
}

impl Div<f64> for Vec3 {
    type Output = Self;
    fn div(self, rhs: f64) -> Self {
        Self::new(self.x / rhs, self.y / rhs, self.z / rhs)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl MulAssign<f64> for Vec3 {
    fn mul_assign(&mut self, rhs: f64) {
        *self = *self * rhs;
    }
}

impl DivAssign<f64> for Vec3 {
    fn div_assign(&mut self, rhs: f64) {
        *self = *self / rhs;
    }
}

/// Scalar-first quaternion. Use a unit quaternion for rotations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

// The joint solver can retain a different BB iterate after a one-bit
// change to the previous attitude. Keep the common small increments
// independent of the host sincos implementation. Use an
// odd/even Taylor pair through degrees nine and eight for |x| <= 1/64.
// The first omitted cosine term is below 2.4e-25.
pub(crate) fn increment_sin_cos(x: f64) -> (f64, f64) {
    if x.abs() > 1. / 64. {
        let (s, c) = x.sin_cos();
        rolling_record("sin", x, 0., s);
        rolling_record("cos", x, 0., c);
        return (s, c);
    }
    let z = x * x;
    let s = -1. / 6. + z * (1. / 120. + z * (-1. / 5040. + z / 362880.));
    let c = 0.5 + z * (-1. / 24. + z * (1. / 720. - z / 40320.));
    (x + (x * z) * s, 1. - z * c)
}

// Evaluate a quaternion half-angle. For a quarter turn the binary64 argument π/4 lies
// just below the real π/4. Its correctly rounded sine is the predecessor of 1/√2, while
// its cosine rounds to 1/√2. Some host libraries return the same value for both, even
// when the compiler folds the call. Keep this rule identical for constants and runtime inputs.
pub(crate) fn half_sin_cos(angle: f64) -> (f64, f64) {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
    if angle.abs() == FRAC_PI_2 {
        (FRAC_1_SQRT_2.next_down().copysign(angle), FRAC_1_SQRT_2)
    } else {
        increment_sin_cos(angle * 0.5)
    }
}

impl Quat {
    pub const IDENTITY: Self = Self::new(1., 0., 0., 0.);

    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }

    /// Normalizes the axis, using positive x for a zero axis.
    pub fn from_axis_angle(axis: Vec3, angle: f64) -> Self {
        let (sin, cos) = half_sin_cos(angle);
        let v = axis.normalized() * sin;
        Self::new(cos, v.x, v.y, v.z)
    }

    /// Convert the columns of a right-handed orthonormal basis to a quaternion.
    /// Pivot on a large component so 180-degree rotations remain well conditioned.
    pub fn from_axes(x: Vec3, y: Vec3, z: Vec3) -> Self {
        let trace = x.x + y.y + z.z;
        // At exactly zero trace Chrono pivots on the scalar component.
        // This fixes the sign used by signed quaternion interpolation.
        let q = if trace >= 0. {
            Self::new(1. + trace, y.z - z.y, z.x - x.z, x.y - y.x)
        } else if x.x >= y.y && x.x >= z.z {
            Self::new(y.z - z.y, 1. + x.x - y.y - z.z, x.y + y.x, x.z + z.x)
        } else if y.y >= z.z {
            Self::new(z.x - x.z, x.y + y.x, 1. - x.x + y.y - z.z, y.z + z.y)
        } else {
            Self::new(x.y - y.x, x.z + z.x, y.z + z.y, 1. - x.x - y.y + z.z)
        };
        q.normalized()
    }

    pub fn vector(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    pub fn is_finite(self) -> bool {
        self.w.is_finite() && self.vector().is_finite()
    }

    pub fn norm(self) -> f64 {
        hypot(hypot(self.w, self.x), hypot(self.y, self.z))
    }

    /// Chrono uses the identity rotation for a quaternion of zero length.
    #[must_use]
    pub fn normalized(self) -> Self {
        let length = self.norm();
        if length < f64::MIN_POSITIVE {
            Self::IDENTITY
        } else if length.is_infinite() && self.is_finite() {
            self.divided_by(f64::MAX).normalized()
        } else {
            self.divided_by(length)
        }
    }

    fn divided_by(self, d: f64) -> Self {
        Self::new(self.w / d, self.x / d, self.y / d, self.z / d)
    }

    #[must_use]
    pub fn conjugate(self) -> Self {
        Self::new(self.w, -self.x, -self.y, -self.z)
    }

    /// Apply a unit quaternion to a local direction.
    pub fn rotate(self, direction: Vec3) -> Vec3 {
        let v = self.vector();
        let t = 2. * v.cross(direction);
        direction + self.w * t + v.cross(t)
    }
}

impl Mul for Quat {
    type Output = Self;

    /// Hamilton product. The right-hand rotation acts first.
    fn mul(self, rhs: Self) -> Self {
        let (a, b) = (self.vector(), rhs.vector());
        let v = self.w * b + rhs.w * a + a.cross(b);
        Self::new(self.w * rhs.w - a.dot(b), v.x, v.y, v.z)
    }
}

/// Pose of a local coordinate system relative to its parent.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Frame {
    pub const IDENTITY: Self = Self {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };

    pub fn new(position: Vec3, rotation: Quat) -> Self {
        Self {
            position,
            rotation: rotation.normalized(),
        }
    }

    pub fn transform_point(self, local: Vec3) -> Vec3 {
        self.position + self.rotation.rotate(local)
    }

    pub fn inverse_transform_point(self, parent: Vec3) -> Vec3 {
        self.rotation.conjugate().rotate(parent - self.position)
    }

    #[must_use]
    pub fn inverse(self) -> Self {
        let rotation = self.rotation.conjugate();
        Self {
            position: rotation.rotate(-self.position),
            rotation,
        }
    }
}

impl Mul for Frame {
    type Output = Self;

    fn mul(self, local: Self) -> Self {
        Self::new(
            self.transform_point(local.position),
            self.rotation * local.rotation,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::FRAC_PI_2;

    fn near(actual: Vec3, expected: Vec3) {
        assert!(
            (actual - expected).norm() < 1e-12,
            "{actual:?} != {expected:?}"
        );
    }

    #[test]
    fn joint_steps_use_the_compiled_small_half_angles() {
        // The joint solver uses from_axis_angle for bodies outside direct contact.
        // Compare both signs before the solver normalizes the product.
        for (x, s, c) in [
            (
                3.3333333047230955e-5,
                3.333333304105812e-5,
                0.9999999994444445,
            ),
            (
                0.002627156795578405,
                0.002627153773494069,
                0.9999965490255706,
            ),
            (
                1.4995303640569781e-5,
                1.4995303640007809e-5,
                0.9999999998875705,
            ),
        ] {
            for sign in [-1., 1.] {
                let q = Quat::from_axis_angle(Vec3::Y, std::hint::black_box(2. * sign * x));
                assert_eq!(q, Quat::new(c, 0., sign * s, 0.));
            }
        }
    }

    #[test]
    fn quarter_turn_half_angles_match_the_compiled_cylinder() {
        for angle in [FRAC_PI_2, std::hint::black_box(FRAC_PI_2)] {
            for sign in [-1., 1.] {
                let q = Quat::from_axis_angle(Vec3::Y, sign * angle);
                assert_eq!(q.w.to_bits(), 0x3fe6_a09e_667f_3bcd);
                assert_eq!((sign * q.y).to_bits(), 0x3fe6_a09e_667f_3bcc);
            }
        }
        for angle in [FRAC_PI_2.next_down(), FRAC_PI_2.next_up(), -0.] {
            let angle = std::hint::black_box(angle);
            assert_eq!(half_sin_cos(angle), (0.5 * angle).sin_cos());
        }
    }

    #[test]
    fn vector_products() {
        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        let a = Vec3::new(-3., 4., 0.);
        assert_eq!(a.norm(), 5.);
        assert_eq!(a.cross(Vec3::Z).dot(a), 0.);
        near(a.normalized(), Vec3::new(-0.6, 0.8, 0.));
    }

    #[test]
    fn corrected_norm_preserves_contact_bits_and_scale() {
        // Raw Bullet cylinder normal at mesh-flight --seam-slide step 25.
        let n = Vec3::new(1.3215766330176848e-6, 2.6431532660353696e-6, 1.);
        assert_eq!(n.norm(), 1.0000000000043665);
        assert_eq!(n.normalized().x, 1.3215766330119142e-6);
        for unit in [f64::from_bits(1), f64::MIN_POSITIVE, 1., f64::MAX / 8.] {
            assert_eq!(hypot(3. * unit, -4. * unit), 5. * unit);
            assert_eq!(hypot(-4. * unit, 3. * unit), 5. * unit);
        }
        assert_eq!(hypot(-0., 0.).to_bits(), 0);
        assert_eq!(hypot(f64::MAX, f64::MIN_POSITIVE), f64::MAX);
        assert_eq!(hypot(f64::INFINITY, f64::NAN), f64::INFINITY);
        assert!(hypot(f64::NAN, 1.).is_nan());
    }

    #[test]
    fn normalization_limits() {
        assert_eq!(Vec3::ZERO.normalized(), Vec3::X);
        assert_eq!(Quat::new(0., 0., 0., 0.).normalized(), Quat::IDENTITY);
        let huge = Vec3::new(f64::MAX, f64::MAX, 0.);
        near(huge.normalized(), (Vec3::X + Vec3::Y).normalized());
        let q = Quat::new(f64::MAX, 0., 0., f64::MAX).normalized();
        near(q.rotate(Vec3::X), Vec3::Y);
        assert!(!Quat::new(f64::NAN, 0., 0., 0.).is_finite());
    }

    #[test]
    fn rotation_order_and_handedness() {
        let x = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let z = Quat::from_axis_angle(2. * Vec3::Z, FRAC_PI_2);
        near((x * z).rotate(Vec3::X), Vec3::Z);
        near((z * x).rotate(Vec3::X), Vec3::Y);
        near(z.conjugate().rotate(Vec3::Y), Vec3::X);
    }

    #[test]
    fn reconstruct_basis_at_half_turns_and_oblique_angles() {
        for axis in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(1., -2., 3.)] {
            for angle in [0., 0.7, core::f64::consts::PI] {
                let q = Quat::from_axis_angle(axis, angle);
                let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| q.rotate(v));
                let recovered = Quat::from_axes(x, y, z);
                near(recovered.rotate(Vec3::X), x);
                near(recovered.rotate(Vec3::Y), y);
                near(recovered.rotate(Vec3::Z), z);
            }
        }
    }

    #[test]
    fn nested_frames_round_trip() {
        let parent = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let child = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::X, FRAC_PI_2));
        let world = parent * child;
        near(world.position, Vec3::ZERO);
        let p = Vec3::new(2., 3., 4.);
        let transformed = parent.transform_point(child.transform_point(p));
        near(world.transform_point(p), transformed);
        near(world.inverse_transform_point(transformed), p);
        near(world.inverse().transform_point(transformed), p);
    }
}
