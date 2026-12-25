//! Inertial wrench and analytic tangents following ChBeamSectionEuler.cpp.
use super::{cosserat::Inertia, Error, Reaction, SectionMass};
use crate::{kinematics::MovingFrame, math::Vec3};

/// Per-unit-length section response in local material axes. Matrix rows
/// are force then torque. Columns are translation then rotation.
#[derive(Debug, Clone, Copy)]
pub struct SectionInertia {
    pub mass: [[f64; 6]; 6],
    /// Analytic gyroscopic damping (Ri), with zero translational columns.
    pub damping: [[f64; 6]; 6],
    /// Analytic inertial stiffness (Ki), with zero translational columns.
    pub stiffness: [[f64; 6]; 6],
    /// Centrifugal and gyroscopic terms alone.
    pub quadratic: Reaction,
    /// Mass times acceleration plus the quadratic terms.
    pub total: Reaction,
}

/// Control assembly of gyroscopic damping and inertial stiffness: `compute_inertia_damping_matrix`,
/// `compute_inertia_stiffness_matrix` and `compute_Ri_Ki_by_num_diff` of the C++ sections.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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

/// Prescribed rigid motion of one straight, lumped-mass beam element.
#[derive(Debug, Clone, Copy)]
pub struct SupportLoad {
    /// World load required at the first end, including gravity compensation.
    pub reaction: Reaction,
    /// Instantaneous rate of work of the support in watts.
    pub power: f64,
    pub kinetic_energy: f64,
    pub potential_energy: f64,
}

fn apply(m: &[[f64; 6]; 6], x: Vec3, w: Vec3) -> Reaction {
    let v = [x.x, x.y, x.z, w.x, w.y, w.z];
    let row = |i: usize| m[i].iter().zip(v).map(|(a, b)| a * b).sum();
    Reaction {
        force: Vec3::new(row(0), row(1), row(2)),
        torque: Vec3::new(row(3), row(4), row(5)),
    }
}

impl SectionMass {
    /// The factor of `SetArtificialJyyJzzFactor` that C++ starts with, in m².
    pub const ARTIFICIAL_INERTIA: f64 = 1. / 500.;

    /// `GetInertiaJxxPerUnitLength`: the polar moment about the nodal line in kg m.
    pub fn polar_inertia_about_line(&self) -> f64 {
        let [y, z] = self.mass_center;
        self.polar_inertia_per_length + self.mass_per_length * (y * y + z * z)
    }

    /// `SetInertiaJxxPerUnitLength`: the polar moment about the nodal line in kg m, with the mass and its center kept.
    /// Refused, unchanged, unless the moment about the mass center is positive, and for a Rayleigh section, whose polar
    /// moment is the sum of the two others.
    pub fn set_polar_inertia_about_line(&mut self, jxx: f64) -> Option<()> {
        let [y, z] = self.mass_center;
        let next = Self {
            polar_inertia_per_length: jxx - self.mass_per_length * (y * y + z * z),
            ..*self
        };
        next.sectional_mass([Vec3::X, Vec3::Y, Vec3::Z], 1.).ok()?;
        self.transverse_inertia_per_length
            .is_none()
            .then(|| *self = next)
    }

    /// `ChBeamSectionRayleighAdvancedGeneric::SetMainInertiasInMassReference`: the principal moments `[Jyy, Jzz]` in kg m
    /// at the mass center and the angle of their axes about X in rad, with the mass, its center and the artificial
    /// inertia kept. The polar moment becomes their sum. Refused, unchanged, for moments that are not positive.
    pub fn set_main_inertias(&mut self, [yy, zz, angle]: [f64; 3]) -> Option<()> {
        let of = Inertia::from_principal(self.mass_per_length, self.mass_center, [yy, zz, angle])?;
        *self = Self {
            artificial_inertia: self.artificial_inertia,
            quadratic_terms: true,
            ..of.section_mass()
        };
        Some(())
    }

    /// `ChBeamSectionRayleighAdvancedGeneric::GetMainInertiasInMassReference`: the principal moments in rising order and
    /// their angle. `None` for an Euler section.
    pub fn main_inertias(&self) -> Option<[f64; 3]> {
        let [y, z] = self.mass_center;
        let mu = self.mass_per_length;
        let [yy, zz, yz] = self.transverse_inertia_per_length?;
        let line = [yy + mu * z * z, zz + mu * y * y, yz + mu * z * y];
        Some(Inertia::from_reference(mu, [y, z], line)?.principal())
    }

    /// Evaluate the nonlinear inertia of a section, with all quantities in
    /// local material axes. Supply angular speed, angular acceleration and
    /// linear acceleration of the reference line. Rayleigh sections require
    /// the polar COM moment to equal the sum of the two transverse moments.
    ///
    /// Chrono's advanced Euler section uses only the polar component for
    /// gyroscopic torque, but includes all moments in the analytic Ri matrix.
    /// Thus its Ri is not the exact derivative of that reduced torque.
    pub fn inertia(
        self,
        w: Vec3,
        alpha: Vec3,
        acceleration: Vec3,
    ) -> Result<SectionInertia, Error> {
        if !w.is_finite() || !alpha.is_finite() || !acceleration.is_finite() {
            return Err(Error::InvalidMassData);
        }
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let mass = self.sectional_mass(axes, 1.)?;
        if let Some([yy, zz, _]) = self.transverse_inertia_per_length {
            let xx = self.polar_inertia_per_length;
            if (xx - (yy + zz)).abs() > 64. * f64::EPSILON * xx {
                return Err(Error::InvalidMassData);
            }
        }
        let mu = self.mass_per_length;
        let [my, mz] = self.mass_center;
        let c = Vec3::new(0., my, mz);
        let centrifugal = w.cross(w.cross(c));
        let angular_momentum = |d| apply(&mass, Vec3::ZERO, d).torque;
        let jw = angular_momentum(w);
        let quadratic = if self.quadratic_terms {
            Reaction {
                force: mu * centrifugal,
                torque: w.cross(if self.transverse_inertia_per_length.is_some() {
                    jw
                } else {
                    Vec3::X * (mass[3][3] * w.x)
                }),
            }
        } else {
            Reaction::default()
        };
        let mut total = apply(&mass, acceleration, alpha);
        total.force += quadratic.force;
        total.torque += quadratic.torque;
        let mut damping = [[0.; 6]; 6];
        let mut stiffness = [[0.; 6]; 6];
        for (j, d) in axes.into_iter().enumerate() {
            let df = mu * (d.cross(w.cross(c)) + w.cross(d.cross(c)));
            let dt = d.cross(jw) + w.cross(angular_momentum(d));
            let kf = mu * d.cross(alpha.cross(c) + centrifugal);
            let kt = mu * c.cross(acceleration.cross(d));
            for (i, a) in axes.into_iter().enumerate() {
                damping[i][j + 3] = a.dot(df);
                damping[i + 3][j + 3] = a.dot(dt);
                stiffness[i][j + 3] = a.dot(kf);
                stiffness[i + 3][j + 3] = a.dot(kt);
            }
        }
        if !total.force.is_finite()
            || !total.torque.is_finite()
            || !damping
                .iter()
                .chain(&stiffness)
                .flatten()
                .all(|x| x.is_finite())
        {
            return Err(Error::InvalidMassData);
        }
        Ok(SectionInertia {
            mass,
            damping,
            stiffness,
            quadratic,
            total,
        })
    }

    /// [`Self::inertia`] with the switches of the section: a matrix that is off is zero, and `numerical` replaces the closed
    /// forms by the forward differences of `ChBeamSectionEuler`, which follow the quadratic terms that the section has.
    pub fn inertia_with(
        self,
        w: Vec3,
        alpha: Vec3,
        acceleration: Vec3,
        options: InertiaOptions,
    ) -> Result<SectionInertia, Error> {
        let a = acceleration;
        let mut r = self.inertia(w, alpha, a)?;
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
                    let q = self.inertia(w + d, Vec3::ZERO, Vec3::ZERO)?.quadratic;
                    for (i, v) in axes.into_iter().enumerate() {
                        r.damping[i][j + 3] = v.dot(q.force - r.quadratic.force) / h;
                        r.damping[i + 3][j + 3] = v.dot(q.torque - r.quadratic.torque) / h;
                    }
                }
                if options.stiffness {
                    // Mixed bases: hold local angular rates fixed, rotate
                    // the linear acceleration back and total force forward.
                    let p = self.inertia(w, alpha, a - d.cross(a))?.total;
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
                return Err(Error::InvalidMassData);
            }
        }
        Ok(r)
    }

    /// Required wrench for an undeformed element moving rigidly with its
    /// root frame. The second end lies on local +X. Rotation is normalized
    /// and all motion vectors and gravity are expressed in world axes.
    /// Each end carries half the mass. Potential energy is zero at the world
    /// origin. External loads other than gravity are excluded.
    pub fn lumped_support(
        self,
        length: f64,
        root: MovingFrame,
        gravity: Vec3,
    ) -> Result<SupportLoad, Error> {
        if !root.is_finite()
            || !root.frame.rotation.norm().is_normal()
            || !length.is_normal()
            || length <= 0.
            || !gravity.is_finite()
        {
            return Err(Error::InvalidMassData);
        }
        let q = root.frame.rotation.normalized();
        let local = |v| q.conjugate().rotate(v);
        let (w, alpha) = (root.angular_velocity, root.angular_acceleration);
        let wl = local(w);
        let mut reaction = Reaction::default();
        let mut kinetic_energy = 0.;
        for arm in [Vec3::ZERO, q.rotate(Vec3::X * length)] {
            let v = local(root.velocity + w.cross(arm));
            let a = root.acceleration + alpha.cross(arm) + w.cross(w.cross(arm));
            let response = self.inertia(wl, local(alpha), local(a - gravity))?;
            let f = q.rotate(response.total.force) * (length * 0.5);
            reaction.force += f;
            reaction.torque += q.rotate(response.total.torque) * (length * 0.5) + arm.cross(f);
            let p = apply(&response.mass, v, wl);
            kinetic_energy += 0.25 * length * (p.force.dot(v) + p.torque.dot(wl));
        }
        let [my, mz] = self.mass_center;
        let center = root.frame.position + q.rotate(Vec3::new(0.5 * length, my, mz));
        let potential_energy = -self.mass_per_length * length * gravity.dot(center);
        let power = root.velocity.dot(reaction.force) + w.dot(reaction.torque);
        if !reaction.force.is_finite()
            || !reaction.torque.is_finite()
            || ![power, kinetic_energy, potential_energy]
                .into_iter()
                .all(f64::is_finite)
        {
            return Err(Error::InvalidMassData);
        }
        Ok(SupportLoad {
            reaction,
            power,
            kinetic_energy,
            potential_energy,
        })
    }
}
