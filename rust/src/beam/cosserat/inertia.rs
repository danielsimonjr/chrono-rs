// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Sectional mass and local inertial response of ChInertiaCosserat.
use super::{Shape, Vec3};
use crate::beam::{SectionInertia, SectionMass};

/// Mass per unit length and transverse moments of a planar cut.
/// All moments are per unit length (kg m), with off-diagonal entry -Jyz.
/// Angles are in radians around the beam's positive X axis.
#[derive(Clone, Copy, Debug)]
pub struct Inertia {
    mass: SectionMass,
    reference: [f64; 3],
    principal: [f64; 3],
}

/// Control assembly of gyroscopic damping and inertial stiffness.
#[derive(Clone, Copy, Debug)]
pub struct InertiaOptions {
    pub damping: bool,
    pub stiffness: bool,
    /// Use Chrono's forward differences of size 1e-8 instead of analytic tangents.
    pub numerical: bool,
}

impl Default for InertiaOptions {
    fn default() -> Self {
        Self {
            damping: true,
            stiffness: true,
            numerical: false,
        }
    }
}

impl Inertia {
    /// Centered section with uniform density (kg/m³), area (m²) and
    /// second moments of area about Y and Z (m⁴).
    pub fn uniform(density: f64, area: f64, iyy: f64, izz: f64) -> Option<Self> {
        if ![density, area, iyy, izz]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.)
        {
            return None;
        }
        Self::from_principal(density * area, [0.; 2], [density * iyy, density * izz, 0.])
    }

    /// Centered circular or rectangular section of uniform density.
    pub fn solid(shape: Shape, density: f64) -> Option<Self> {
        let (area, iyy, izz, _) = shape.moments()?;
        Self::uniform(density, area, iyy, izz)
    }

    /// Principal moments and orientation at the mass center:
    /// `[Jyy_m, Jzz_m, angle]`. The center is the local Y/Z offset in metres.
    /// Retains the supplied axis ordering as in ChInertiaCosseratMassref.
    pub fn from_principal(mu: f64, center: [f64; 2], principal: [f64; 3]) -> Option<Self> {
        let [yy, zz, phi] = principal;
        let [y, z] = center;
        let (s, c) = phi.sin_cos();
        let com = [
            c * c * yy + s * s * zz,
            s * s * yy + c * c * zz,
            (zz - yy) * (c * s),
        ];
        let reference = [
            com[0] + mu * z * z,
            com[1] + mu * y * y,
            com[2] + mu * z * y,
        ];
        Self::checked(mu, center, com, reference, principal)
    }

    /// Moments `[Jyy, Jzz, Jyz]` about the reference line, including
    /// transport from the mass center. Recovers principal moments in
    /// increasing order as in ChInertiaCosseratAdvanced.
    pub fn from_reference(mu: f64, center: [f64; 2], reference: [f64; 3]) -> Option<Self> {
        let [y, z] = center;
        let [yy, zz, yz] = reference;
        let (a, b, t) = (yy - mu * z * z, zz - mu * y * y, -yz + mu * z * y);
        let delta = (b - a) * 0.5;
        let radius = crate::math::hypot(delta, t);
        // Rationalize radius - |delta| to keep the smaller principal
        // moment when one transverse dimension is very small.
        let shift = if t == 0. {
            0.
        } else {
            t * (t / (radius + delta.abs()))
        };
        let phi = if radius == 0. {
            0.
        } else {
            -0.5 * t.atan2(delta)
        };
        Self::checked(
            mu,
            center,
            [a, b, -t],
            reference,
            [a.min(b) - shift, a.max(b) + shift, phi],
        )
    }

    fn checked(
        mu: f64,
        center: [f64; 2],
        com: [f64; 3],
        reference: [f64; 3],
        principal: [f64; 3],
    ) -> Option<Self> {
        if principal[0] <= 0.
            || principal[1] <= 0.
            || !reference.into_iter().chain(principal).all(f64::is_finite)
        {
            return None;
        }
        let mass = SectionMass {
            mass_per_length: mu,
            mass_center: center,
            transverse_inertia_per_length: Some(com),
            polar_inertia_per_length: com[0] + com[1],
        };
        // Reuse the beam's checks on positive definite centroidal moments
        // and finite transport terms.
        mass.sectional_mass([Vec3::X, Vec3::Y, Vec3::Z], 1.).ok()?;
        Some(Self {
            mass,
            reference,
            principal,
        })
    }

    /// Material-axis moments about the center of mass, suitable for beam assembly.
    pub fn section_mass(self) -> SectionMass {
        self.mass
    }
    /// `[Jyy, Jzz, Jyz]` about the reference line.
    pub fn reference(self) -> [f64; 3] {
        self.reference
    }
    /// `[Jyy_m, Jzz_m, angle]` at the center of mass.
    pub fn principal(self) -> [f64; 3] {
        self.principal
    }

    /// Evaluate all quantities per unit length in material coordinates.
    /// Inputs are angular velocity, angular acceleration and acceleration
    /// of the reference line. All three matrices use translation then rotation.
    pub fn evaluate(
        self,
        w: Vec3,
        alpha: Vec3,
        a: Vec3,
        options: InertiaOptions,
    ) -> Option<SectionInertia> {
        // The Rayleigh path uses the same full inertia tensor as Cosserat.
        let mut r = self.mass.inertia(w, alpha, a).ok()?;
        if !options.damping {
            r.damping = [[0.; 6]; 6];
        }
        if !options.stiffness {
            r.stiffness = [[0.; 6]; 6];
        }
        if options.numerical {
            let h = 1e-8;
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            for (j, axis) in axes.into_iter().enumerate() {
                let d = axis * h;
                if options.damping {
                    let q = self
                        .mass
                        .inertia(w + d, Vec3::ZERO, Vec3::ZERO)
                        .ok()?
                        .quadratic;
                    for (i, v) in axes.into_iter().enumerate() {
                        r.damping[i][j + 3] = v.dot(q.force - r.quadratic.force) / h;
                        r.damping[i + 3][j + 3] = v.dot(q.torque - r.quadratic.torque) / h;
                    }
                }
                if options.stiffness {
                    // Mixed bases: hold local angular rates fixed, rotate
                    // the linear acceleration back and total force forward.
                    let p = self.mass.inertia(w, alpha, a - d.cross(a)).ok()?.total;
                    let rotated = r.total.force + d.cross(r.total.force);
                    for (i, v) in axes.into_iter().enumerate() {
                        r.stiffness[i][j + 3] =
                            v.dot(p.force - r.total.force) / h + v.dot(rotated - r.total.force) / h;
                        r.stiffness[i + 3][j + 3] = v.dot(p.torque - r.total.torque) / h;
                    }
                }
            }
            if !r
                .damping
                .iter()
                .chain(&r.stiffness)
                .flatten()
                .all(|x| x.is_finite())
            {
                return None;
            }
        }
        Some(r)
    }
}
