//! Additional double-precision operations from ChVector3.h.
use super::Vec3;
use core::ops::{Index, IndexMut};

impl Vec3 {
    pub const fn splat(value: f64) -> Self {
        Self::new(value, value, value)
    }

    pub fn norm_inf(self) -> f64 {
        self.x.abs().max(self.y.abs()).max(self.z.abs())
    }

    #[must_use]
    pub fn abs(self) -> Self {
        Self::new(self.x.abs(), self.y.abs(), self.z.abs())
    }

    #[must_use]
    pub fn component_mul(self, rhs: Self) -> Self {
        Self::new(self.x * rhs.x, self.y * rhs.y, self.z * rhs.z)
    }

    #[must_use]
    pub fn component_div(self, rhs: Self) -> Self {
        Self::new(self.x / rhs.x, self.y / rhs.y, self.z / rhs.z)
    }

    #[must_use]
    pub fn min(self, rhs: Self) -> Self {
        Self::new(self.x.min(rhs.x), self.y.min(rhs.y), self.z.min(rhs.z))
    }

    #[must_use]
    pub fn max(self, rhs: Self) -> Self {
        Self::new(self.x.max(rhs.x), self.y.max(rhs.y), self.z.max(rhs.z))
    }

    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        (self - other).abs().all_lt(Self::splat(tolerance))
    }

    pub fn all_lt(self, other: Self) -> bool {
        self.x < other.x && self.y < other.y && self.z < other.z
    }

    pub fn all_le(self, other: Self) -> bool {
        self.x <= other.x && self.y <= other.y && self.z <= other.z
    }

    /// Replace this vector with its unit direction and report whether it
    /// has normal length. Shorter vectors select positive X.
    pub fn normalize(&mut self) -> bool {
        let length = self.norm();
        if length < f64::MIN_POSITIVE {
            *self = Self::X;
            false
        } else {
            *self = if length.is_infinite() && self.is_finite() {
                // A representable direction can have an unrepresentable length.
                let scaled = *self / f64::MAX;
                scaled / scaled.norm()
            } else {
                *self / length
            };
            true
        }
    }

    #[must_use]
    pub fn with_length(self, length: f64) -> Self {
        self.normalized() * length
    }

    /// ChVector3::GetMaxComponent stores the signed Y value when Y wins
    /// the first comparison. A dominant negative Y therefore selects Z.
    /// Kept for code that needs to reproduce Chrono's choice of normal.
    pub fn chrono_max_component(self) -> usize {
        let (index, value) = if self.y.abs() > self.x.abs() {
            (1, self.y)
        } else {
            (0, self.x.abs())
        };
        if self.z.abs() > value {
            2
        } else {
            index
        }
    }

    /// Reproduce ChVector3::GetOrthogonalVector, including the positive-X
    /// fallback when its auxiliary direction is parallel to the input.
    #[must_use]
    pub fn chrono_orthogonal(self) -> Self {
        let i = self.chrono_max_component();
        let v = Self::new(-self[(i + 1) % 3], self[i], self[(i + 2) % 3]);
        self.cross(v).normalized()
    }

    /// Polar angle from +X and azimuth from +Y towards +Z, in radians.
    pub fn from_polar(polar: f64, azimuth: f64) -> Self {
        let (radius, x) = polar.sin_cos();
        let (s, c) = azimuth.sin_cos();
        Self::new(x, radius * c, radius * s)
    }

    /// VangleYZplane. Input must be a unit vector.
    pub fn angle_yz(self) -> f64 {
        self.x.asin()
    }

    /// VangleYZplaneNorm. Input must be a unit vector.
    pub fn polar_angle(self) -> f64 {
        self.x.acos()
    }

    /// VangleRX is unsigned, so opposite signs of Z yield equal angles.
    pub fn angle_rx(self) -> f64 {
        let projected = Self::new(0., self.y, self.z).normalized();
        if projected == Self::X {
            0.
        } else {
            projected.y.acos()
        }
    }
}

impl Index<usize> for Vec3 {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        [&self.x, &self.y, &self.z][i]
    }
}
impl IndexMut<usize> for Vec3 {
    fn index_mut(&mut self, i: usize) -> &mut f64 {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            2 => &mut self.z,
            _ => panic!("Vec3 component index {i} out of bounds"),
        }
    }
}
