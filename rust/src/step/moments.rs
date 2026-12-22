//! Symmetric second volume moments. All parallel-axis corrections operate
//! on centroid differences, avoiding subtraction of large world moments.
use super::{Frame, Quat, Shape, Vec3};
use crate::{composite::MassProperties, mbd_matrix::Matrix33};
use std::ops::{Add, AddAssign, Mul};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Sym(Vec3, Vec3);

pub(super) fn square(a: Vec3) -> Sym {
    Sym(
        Vec3::new(a.x * a.x, a.y * a.y, a.z * a.z),
        Vec3::new(a.x * a.y, a.x * a.z, a.y * a.z),
    )
}

// a bᵀ + b aᵀ
pub(super) fn mixed(a: Vec3, b: Vec3) -> Sym {
    Sym(
        Vec3::new(2. * a.x * b.x, 2. * a.y * b.y, 2. * a.z * b.z),
        Vec3::new(
            a.x * b.y + a.y * b.x,
            a.x * b.z + a.z * b.x,
            a.y * b.z + a.z * b.y,
        ),
    )
}

pub(super) fn transverse(n: Vec3) -> Sym {
    Sym(Vec3::new(1., 1., 1.), Vec3::ZERO) + square(n) * (-1.)
}

impl Add for Sym {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1)
    }
}
impl AddAssign for Sym {
    fn add_assign(&mut self, other: Self) {
        *self = *self + other;
    }
}
impl Mul<f64> for Sym {
    type Output = Self;
    fn mul(self, f: f64) -> Self {
        Self(self.0 * f, self.1 * f)
    }
}

impl Sym {
    /// Moments ∫x², ∫y², ∫z².
    #[cfg(test)]
    pub fn diagonal(self) -> Vec3 {
        self.0
    }
    fn rotated(self, rotation: Quat) -> Self {
        let [a, b, c] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| rotation.rotate(v));
        square(a) * self.0.x
            + square(b) * self.0.y
            + square(c) * self.0.z
            + mixed(a, b) * self.1.x
            + mixed(a, c) * self.1.y
            + mixed(b, c) * self.1.z
    }
}

// Sum signed face fluxes about a nearby origin before centering once.
#[derive(Clone, Copy, Default)]
pub(super) struct Measure {
    pub volume: f64,
    pub moment: Vec3,
    pub second: Sym,
}

impl Measure {
    pub fn add(&mut self, other: Self) {
        self.volume += other.volume;
        self.moment += other.moment;
        self.second += other.second;
    }
    pub fn centered(self, origin: Vec3) -> Option<Solid> {
        let c = self.moment / self.volume;
        let center = origin + c;
        (self.volume > 0. && self.volume.is_finite() && center.is_finite()).then(|| Solid {
            volume: self.volume,
            center,
            central: self.second + square(c) * (-self.volume),
        })
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Solid {
    pub volume: f64,
    pub center: Vec3,
    pub central: Sym,
}

impl Solid {
    pub fn add(&mut self, other: Self) {
        if self.volume == 0. {
            *self = other;
            return;
        }
        let delta = other.center - self.center;
        let old = self.volume;
        self.volume += other.volume;
        let fraction = other.volume / self.volume;
        self.center += delta * fraction;
        self.central += other.central + square(delta) * (old * fraction);
    }
    /// A cavity: negative volume and second moment, same centroid.
    pub fn negated(self) -> Self {
        Self {
            volume: -self.volume,
            center: self.center,
            central: self.central * -1.,
        }
    }
    pub fn placed(self, frame: Frame) -> Self {
        Self {
            volume: self.volume,
            center: frame.transform_point(self.center),
            central: self.central.rotated(frame.rotation),
        }
    }
}

impl Shape {
    /// Uniform density in kg/m³. The returned centroid and axes are in
    /// world coordinates, with inertia taken about this centroid.
    pub fn mass_properties(&self, density: f64) -> Option<MassProperties> {
        self.properties(
            density,
            self.center,
            self.local_second.rotated(self.frame.rotation),
        )
    }

    /// Centroid and inertia before placement, as in ChBodyEasyCascade.
    pub fn local_mass_properties(&self, density: f64) -> Option<MassProperties> {
        self.properties(density, self.local_center, self.local_second)
    }

    fn properties(&self, density: f64, com: Vec3, second: Sym) -> Option<MassProperties> {
        let mass = self.volume * density;
        let Sym(Vec3 { x, y, z }, products) = second * density;
        let inertia = Matrix33::symmetric(Vec3::new(y + z, x + z, x + y), -products).0;
        let props = MassProperties { mass, com, inertia };
        if !(mass > 0. && mass.is_finite() && com.is_finite()) {
            return None;
        }
        let (moments, _) = props.principal()?;
        (moments.x > 0. && moments.z <= (moments.x + moments.y) * (1. + 1e-12)).then_some(props)
    }
}
