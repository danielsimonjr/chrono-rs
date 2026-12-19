//! Material-based Hertz contact with Chrono's OneStep tangential displacement.
//! See ChContactMaterialSMC.cpp and ChContactSMC.cpp in src/chrono/physics.

use super::Body;
use crate::{geometry::Contact, math::Vec3};

/// Elastic properties must remain valid after conversion to single precision. Friction and restitution come from
/// the body's contact material, defaulting to 0.6 and 0.4 in Hertz mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HertzMaterial {
    /// Young's modulus in Pa.
    pub young: f64,
    /// Poisson's ratio, strictly between -1 and 0.5.
    pub poisson: f64,
}

impl Default for HertzMaterial {
    fn default() -> Self {
        Self {
            young: 2e5,
            poisson: 0.3,
        }
    }
}

impl HertzMaterial {
    pub fn valid(self) -> bool {
        let young = self.young as f32;
        let poisson = self.poisson as f32;
        young.is_finite() && young > 0. && poisson > -1. && poisson < 0.5
    }

    // ChContactMaterialCompositeSMC stores and combines surfaces as floats.
    fn compliance(self) -> f32 {
        let nu = self.poisson as f32;
        (1. - nu * nu) / self.young as f32
    }

    fn shear_compliance(self) -> f32 {
        let nu = self.poisson as f32;
        2. * (2. - nu) * (1. + nu) / self.young as f32
    }
}

/// Force on B for the relative witness velocity B minus A. No adhesion.
pub(super) fn force(a: &Body, b: &Body, contact: Contact, relative: Vec3, dt: f64) -> Option<Vec3> {
    let overlap = -contact.depth;
    if overlap <= 0. {
        return Some(Vec3::ZERO);
    }
    let (p, q) = (a.hertz_material, b.hertz_material);
    if !p.valid() || !q.valid() || !dt.is_finite() || dt <= 0. {
        return None;
    }
    let root = (contact.effective_radius * overlap).sqrt();
    let sn = f64::from(2. * (p.compliance() + q.compliance()).recip()) * root;
    if !sn.is_finite() || sn <= 0. {
        return None;
    }

    // GetContactableMass uses the physical mass even on a fixed body.
    let small = a.mass().min(b.mass());
    let mass = small / (1. + small / a.mass().max(b.mass()));
    let restitution = a
        .material
        .restitution
        .unwrap_or(0.4)
        .min(b.material.restitution.unwrap_or(0.4)) as f32;
    // C++ calls log(double) at the floor and log(float) otherwise.
    let log = if f64::from(restitution) < f64::EPSILON {
        f64::EPSILON.ln()
    } else {
        // Round once after a wide log. Native and Wasm logf differ by an
        // ulp at 0.75, which otherwise changes the rebound trajectory.
        f64::from(f64::from(restitution).ln() as f32)
    };
    let beta = log / log.hypot(std::f64::consts::PI);
    let damping = |s: f64| -2. * beta * ((5. / 6.) * mass * s).sqrt();

    let speed = relative.dot(contact.normal);
    let load = (2. / 3.) * sn * overlap - damping(sn) * speed;
    if !load.is_finite() {
        return None;
    }
    if load <= 0. {
        return Some(Vec3::ZERO);
    }
    let mut result = contact.normal * load;
    let friction = a
        .material
        .friction
        .unwrap_or(0.6)
        .min(b.material.friction.unwrap_or(0.6)) as f32;
    let tangent = relative - contact.normal * speed;
    let slip = tangent.norm();
    // ChSystemSMC's default slip threshold is inclusive, in m/s.
    if friction > 0. && slip >= 1e-4 {
        let st = f64::from(8. * (p.shear_compliance() + q.shear_compliance()).recip()) * root;
        let trial = (st * dt + damping(st)) * slip;
        if st <= 0. || !trial.is_finite() {
            return None;
        }
        result -= (tangent / slip) * trial.min(f64::from(friction) * load);
    }
    result.is_finite().then_some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> (Body, Body, Contact) {
        let mut a = Body::new(2., Vec3::ZERO).unwrap();
        a.fixed = true;
        let b = Body::new(3., Vec3::Z * 0.99).unwrap();
        let c = Contact {
            normal: Vec3::Z,
            point_a: Vec3::Z * 0.5,
            point_b: Vec3::Z * 0.49,
            depth: -0.01,
            effective_radius: 0.25,
        };
        (a, b, c)
    }

    #[test]
    fn default_and_mixed_materials() {
        // Reference values for the ChContactSMC Hertz branch evaluated in
        // mixed precision, reduced mass 1.2 kg and sqrt(R * overlap) = 0.05 m.
        let (mut a, mut b, c) = pair();
        let v = Vec3::new(0.05, 0., -0.2);
        let f = force(&a, &b, c, v, 0.001).unwrap();
        assert!((f - Vec3::new(-3.1161178186289704, 0., 85.0007841726061)).norm() < 1e-11);
        a.hertz_material = HertzMaterial {
            young: 1e5,
            poisson: 0.25,
        };
        b.hertz_material = HertzMaterial {
            young: 3e5,
            poisson: 0.1,
        };
        a.material.restitution = Some(0.8);
        b.material.restitution = Some(0.25);
        let f = force(&a, &b, c, v, 0.001).unwrap();
        assert!((f - Vec3::new(-3.7085626730204684, 0., 66.9405839733881)).norm() < 1e-11);
        let reversed = Contact {
            normal: -c.normal,
            point_a: c.point_b,
            point_b: c.point_a,
            ..c
        };
        assert_eq!(force(&b, &a, reversed, -v, 0.001), Some(-f));
    }

    #[test]
    fn elastic_one_step_threshold_and_coulomb_limit() {
        let (mut a, mut b, c) = pair();
        a.material.restitution = Some(1.);
        b.material.restitution = Some(1.);
        let at = |v, dt| force(&a, &b, c, Vec3::X * v, dt).unwrap();
        assert_eq!(at(0.000099, 0.001).x, 0.);
        let f = at(0.0001, 0.001);
        assert!(f.x < 0.);
        assert_eq!(at(0.0001, 0.002).x, 2. * f.x);
        assert_eq!(at(100., 0.001).x, -f64::from(0.6_f32) * f.z);
        b.material.friction = Some(0.1);
        assert_eq!(
            force(&a, &b, c, Vec3::Y * 100., 0.001).unwrap().y,
            -f64::from(0.1_f32) * f.z
        );
        let deeper = Contact {
            depth: 4. * c.depth,
            ..c
        };
        assert_eq!(
            force(&a, &b, deeper, Vec3::ZERO, 0.001).unwrap().z,
            8. * f.z
        );
    }

    #[test]
    fn no_tension_or_contact_at_zero_overlap() {
        let (mut a, b, mut c) = pair();
        a.material.restitution = Some(0.);
        assert_eq!(
            force(&a, &b, c, Vec3::new(1., 0., 10.), 0.001),
            Some(Vec3::ZERO)
        );
        c.depth = 0.;
        assert_eq!(force(&a, &b, c, -Vec3::Z, 0.001), Some(Vec3::ZERO));
    }

    #[test]
    fn invalid_elasticity_and_nonfinite_response() {
        let (mut a, b, c) = pair();
        for poisson in [-1., 0.5, f64::NAN] {
            assert!(!HertzMaterial {
                poisson,
                ..HertzMaterial::default()
            }
            .valid());
        }
        for young in [0., -1., f64::INFINITY] {
            a.hertz_material.young = young;
            assert!(!a.hertz_material.valid());
        }
        a.hertz_material = HertzMaterial::default();
        assert!(force(&a, &b, c, Vec3::Z * f64::MAX, 0.001).is_none());
    }
}
