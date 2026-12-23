//! Double precision complex numbers for the Krylov-Schur iteration.
use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};

/// Complex number with real and imaginary parts in the same unit.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct C64 {
    pub re: f64,
    pub im: f64,
}

impl C64 {
    pub const ZERO: Self = Self { re: 0., im: 0. };
    pub const ONE: Self = Self { re: 1., im: 0. };

    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    pub const fn real(re: f64) -> Self {
        Self { re, im: 0. }
    }

    pub fn conj(self) -> Self {
        Self::new(self.re, -self.im)
    }

    pub fn abs(self) -> f64 {
        crate::math::hypot(self.re, self.im)
    }

    pub fn norm_sqr(self) -> f64 {
        self.re * self.re + self.im * self.im
    }

    pub fn scale(self, factor: f64) -> Self {
        Self::new(self.re * factor, self.im * factor)
    }

    /// Principal square root.
    pub fn sqrt(self) -> Self {
        let r = self.abs();
        if r == 0. {
            return Self::ZERO;
        }
        let re = (0.5 * (r + self.re)).sqrt();
        let im = (0.5 * (r - self.re)).sqrt();
        Self::new(re, if self.im < 0. { -im } else { im })
    }

    pub fn is_finite(self) -> bool {
        self.re.is_finite() && self.im.is_finite()
    }
}

impl Add for C64 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.re + o.re, self.im + o.im)
    }
}
impl Sub for C64 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.re - o.re, self.im - o.im)
    }
}
impl Mul for C64 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(
            self.re * o.re - self.im * o.im,
            self.re * o.im + self.im * o.re,
        )
    }
}
impl Mul<f64> for C64 {
    type Output = Self;
    fn mul(self, o: f64) -> Self {
        self.scale(o)
    }
}
impl Div for C64 {
    type Output = Self;
    // Smith's algorithm avoids overflow of the intermediate products.
    fn div(self, o: Self) -> Self {
        if o.re.abs() >= o.im.abs() {
            let r = o.im / o.re;
            let d = o.re + o.im * r;
            Self::new((self.re + self.im * r) / d, (self.im - self.re * r) / d)
        } else {
            let r = o.re / o.im;
            let d = o.re * r + o.im;
            Self::new((self.re * r + self.im) / d, (self.im * r - self.re) / d)
        }
    }
}
impl Div<f64> for C64 {
    type Output = Self;
    fn div(self, o: f64) -> Self {
        Self::new(self.re / o, self.im / o)
    }
}
impl Neg for C64 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}
impl AddAssign for C64 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl SubAssign for C64 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}
impl MulAssign for C64 {
    fn mul_assign(&mut self, o: Self) {
        *self = *self * o;
    }
}

/// Hermitian product `aᴴ b` of two vectors.
pub fn dotc(a: &[C64], b: &[C64]) -> C64 {
    a.iter()
        .zip(b)
        .fold(C64::ZERO, |s, (x, y)| s + x.conj() * *y)
}

/// Euclidean norm of a complex vector.
pub fn norm(a: &[C64]) -> f64 {
    a.iter().fold(0., |s, x| s + x.norm_sqr()).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn division_and_root() {
        let a = C64::new(3., -4.);
        let b = C64::new(-1., 2.);
        let q = a / b;
        let back = q * b;
        assert!((back - a).abs() < 1e-14);
        let r = C64::new(-3., 4.).sqrt();
        assert!((r * r - C64::new(-3., 4.)).abs() < 1e-14);
        assert!((C64::new(-4., -0.).sqrt().abs() - 2.).abs() < 1e-14);
        assert_eq!(C64::ZERO.sqrt(), C64::ZERO);
    }
}
