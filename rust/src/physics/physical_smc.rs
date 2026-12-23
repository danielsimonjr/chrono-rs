//! ChContactForcePhysicalSMC (`src/chrono/physics/ChContactForcePhysicalSMC.h`): a smooth contact force law whose
//! coefficients are used as given, without the masses of the two objects. Deformable node clouds need it because the
//! contact mass of a node proxy is unrelated to the inertia of the coupled finite elements.
//!
//! The normal force is `s · max(0, kn δ − gn vn)` with `s = 1` for Hooke and `s = √δ` for Hertz, where δ is the
//! overlap in m and `vn` the normal component of `vel2 − vel1` in m/s. Above the slip threshold of ChSystemSMC the
//! tangential force opposes the slip velocity `vt`: `min(s (kt h + gt) |vt|, μ · normal)`, with `h` the step of the
//! OneStep model in s or zero for the None model. The torque is always zero. The composite coefficients are the
//! `float` fields of ChContactMaterialCompositeSMC, so every value is rounded to f32 before use, as in C++.
use crate::math::Vec3;

/// `ChContactForcePhysicalSMC::Law`: the dependence of the force on the overlap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicalSmcLaw {
    /// Linear in the overlap: `kn` in N/m, `gn` in N·s/m.
    Hooke,
    /// Scaled by `√δ`: `kn` in N/m^1.5, `gn` in N·s/m^1.5.
    Hertz,
}

/// `ChSystemSMC::TangentialDisplacementModel`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TangentialModel {
    /// No tangential displacement: only the damping `gt` resists slip.
    None,
    /// One step of tangential displacement: `kt` times the step adds to `gt`.
    OneStep,
    /// Contact history from first touch. ChContactForcePhysicalSMC rejects it.
    MultiStep,
}

/// The ChSystemSMC settings that the law reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicalSmcSettings {
    pub tangential: TangentialModel,
    /// `SetSlipVelocityThreshold` in m/s. Values below `f64::EPSILON`, negative ones included, act as `f64::EPSILON`
    /// (`ChSystemSMC.cpp:76-78`).
    pub slip_threshold: f64,
    /// `ChSystem::GetStep` in s, used by the OneStep model.
    pub step: f64,
}

impl Default for PhysicalSmcSettings {
    /// The defaults of ChSystemSMC: OneStep, a threshold of 1e-4 m/s, and the step of 0.04 s that ChSystem starts with.
    fn default() -> Self {
        Self {
            tangential: TangentialModel::OneStep,
            slip_threshold: 1e-4,
            step: 0.04,
        }
    }
}

/// The fields of ChContactMaterialCompositeSMC that the law reads. Each is stored as f32 in C++; the law rounds them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhysicalSmcComposite {
    /// Normal stiffness `kn`, positive.
    pub kn: f64,
    /// Normal damping `gn`, not negative.
    pub gn: f64,
    /// Tangential stiffness `kt`, not negative.
    pub kt: f64,
    /// Tangential damping `gt`, not negative.
    pub gt: f64,
    /// Friction coefficient `mu_eff`, not negative.
    pub mu: f64,
    /// `adhesion_eff` in N; must round to zero.
    pub adhesion: f64,
    /// `adhesionMultDMT_eff`; must round to zero.
    pub adhesion_dmt: f64,
    /// `adhesionSPerko_eff`; must round to zero.
    pub adhesion_perko: f64,
    /// `muRoll_eff`; must round to zero.
    pub rolling: f64,
    /// `muSpin_eff`; must round to zero.
    pub spinning: f64,
}

/// The `std::invalid_argument` cases of `CalculateForceTorque`, in the order in which C++ checks them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicalSmcError {
    /// `mu_eff` is negative or not finite.
    Friction,
    /// `kn` is not positive or not finite after rounding to f32.
    NormalStiffness,
    /// `gn` is negative or not finite.
    NormalDamping,
    /// `kt` is negative or not finite.
    TangentialStiffness,
    /// `gt` is negative or not finite.
    TangentialDamping,
    /// Adhesion, rolling or spinning resistance, or the MultiStep model.
    Unsupported,
    /// An input that is not finite, or a step or threshold that is NaN. C++ has no such check: a NaN overlap gives a
    /// zero force under Hooke (`std::max(0, NaN)`) and NaN under Hertz.
    NotFinite,
}

fn single(value: f64) -> f64 {
    f64::from(value as f32)
}

/// `ChContactForcePhysicalSMC::CalculateForceTorque`: the force in N on object 2, along `normal` (from object 1 to
/// object 2, used as given without normalization), for the overlap `delta` in m and the velocities of the two contact
/// points in m/s. The torque of C++ is always zero and is not returned. Positions, effective radius and masses are
/// not inputs because C++ does not read them. A zero or negative overlap returns zero after the coefficients pass.
pub fn physical_smc_force(
    law: PhysicalSmcLaw,
    settings: PhysicalSmcSettings,
    composite: PhysicalSmcComposite,
    normal: Vec3,
    vel1: Vec3,
    vel2: Vec3,
    delta: f64,
) -> Result<Vec3, PhysicalSmcError> {
    let mu = single(composite.mu);
    if !mu.is_finite() || mu < 0. {
        return Err(PhysicalSmcError::Friction);
    }
    let checks = [
        (composite.kn, true, PhysicalSmcError::NormalStiffness),
        (composite.gn, false, PhysicalSmcError::NormalDamping),
        (composite.kt, false, PhysicalSmcError::TangentialStiffness),
        (composite.gt, false, PhysicalSmcError::TangentialDamping),
    ];
    for (value, positive, error) in checks {
        let value = single(value);
        if !value.is_finite() || if positive { value <= 0. } else { value < 0. } {
            return Err(error);
        }
    }
    let extras = [
        composite.adhesion,
        composite.adhesion_dmt,
        composite.adhesion_perko,
        composite.rolling,
        composite.spinning,
    ];
    if settings.tangential == TangentialModel::MultiStep || extras.iter().any(|&v| single(v) != 0.)
    {
        return Err(PhysicalSmcError::Unsupported);
    }
    if !(normal.is_finite() && vel1.is_finite() && vel2.is_finite() && delta.is_finite())
        || settings.slip_threshold.is_nan()
        || !settings.step.is_finite()
    {
        return Err(PhysicalSmcError::NotFinite);
    }
    if delta <= 0. {
        return Ok(Vec3::ZERO);
    }
    let (kn, gn, kt, gt) = (
        single(composite.kn),
        single(composite.gn),
        single(composite.kt),
        single(composite.gt),
    );
    let relative = vel2 - vel1;
    let vn = relative.dot(normal);
    let tangent = relative - normal * vn;
    // ChVector3::Length, the square root of the sum of squares (not a hypot).
    let speed = tangent.norm_squared().sqrt();
    let scale = match law {
        PhysicalSmcLaw::Hooke => 1.,
        PhysicalSmcLaw::Hertz => delta.sqrt(),
    };
    let magnitude = scale * (kn * delta - gn * vn).max(0.);
    let mut force = normal * magnitude;
    if speed > 0. && speed >= settings.slip_threshold.max(f64::EPSILON) {
        let history = match settings.tangential {
            TangentialModel::OneStep => settings.step,
            _ => 0.,
        };
        let friction = (scale * (kt * history + gt) * speed).min(mu * magnitude);
        force -= tangent * (friction / speed);
    }
    Ok(force)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn composite() -> PhysicalSmcComposite {
        PhysicalSmcComposite {
            kn: 1e5,
            gn: 10.,
            kt: 2e4,
            gt: 5.,
            mu: 0.5,
            ..Default::default()
        }
    }

    #[test]
    fn analytic_hooke_and_hertz() {
        let settings = PhysicalSmcSettings {
            step: 0.01,
            ..Default::default()
        };
        let (n, v2) = (Vec3::Z, Vec3::new(0.1, 0., -0.2));
        let hooke = physical_smc_force(
            PhysicalSmcLaw::Hooke,
            settings,
            composite(),
            n,
            Vec3::ZERO,
            v2,
            1e-3,
        )
        .unwrap();
        // Normal 1e5 * 1e-3 + 10 * 0.2 = 102 N; friction min((2e4 * 0.01 + 5) * 0.1, 0.5 * 102) = 20.5 N.
        assert!((hooke - Vec3::new(-20.5, 0., 102.)).norm() < 1e-11);
        let hertz = physical_smc_force(
            PhysicalSmcLaw::Hertz,
            settings,
            composite(),
            n,
            Vec3::ZERO,
            v2,
            4e-4,
        )
        .unwrap();
        // √δ = 0.02: normal 0.02 * (40 + 2) = 0.84 N; friction 0.02 * 205 * 0.1 = 0.41 N, below the cap of 0.42 N.
        assert!((hertz - Vec3::new(-0.41, 0., 0.84)).norm() < 1e-11);
        // A friction of 0.125 (exact in f32) caps the slip force at 0.105 N.
        let low = PhysicalSmcComposite {
            mu: 0.125,
            ..composite()
        };
        let capped = physical_smc_force(
            PhysicalSmcLaw::Hertz,
            settings,
            low,
            n,
            Vec3::ZERO,
            v2,
            4e-4,
        )
        .unwrap();
        assert!((capped - Vec3::new(-0.105, 0., 0.84)).norm() < 1e-11);
    }

    #[test]
    fn rejections_follow_the_order_of_cpp() {
        let s = PhysicalSmcSettings::default();
        let call = |c: PhysicalSmcComposite| {
            physical_smc_force(
                PhysicalSmcLaw::Hooke,
                s,
                c,
                Vec3::Z,
                Vec3::ZERO,
                Vec3::X,
                -1.,
            )
        };
        let c = composite();
        assert_eq!(
            call(PhysicalSmcComposite {
                mu: -1.,
                kn: 0.,
                ..c
            }),
            Err(PhysicalSmcError::Friction)
        );
        assert_eq!(
            call(PhysicalSmcComposite { kn: 1e-46, ..c }),
            Err(PhysicalSmcError::NormalStiffness)
        );
        assert_eq!(
            call(PhysicalSmcComposite { kn: 1e39, ..c }),
            Err(PhysicalSmcError::NormalStiffness)
        );
        assert_eq!(
            call(PhysicalSmcComposite {
                gn: -1.,
                kt: -1.,
                ..c
            }),
            Err(PhysicalSmcError::NormalDamping)
        );
        assert_eq!(
            call(PhysicalSmcComposite {
                kt: f64::INFINITY,
                ..c
            }),
            Err(PhysicalSmcError::TangentialStiffness)
        );
        assert_eq!(
            call(PhysicalSmcComposite { gt: f64::NAN, ..c }),
            Err(PhysicalSmcError::TangentialDamping)
        );
        assert_eq!(
            call(PhysicalSmcComposite { spinning: 0.1, ..c }),
            Err(PhysicalSmcError::Unsupported)
        );
        // -1e-50 rounds to -0 in f32, which equals zero.
        assert_eq!(
            call(PhysicalSmcComposite {
                adhesion: -1e-50,
                ..c
            }),
            Ok(Vec3::ZERO)
        );
        let multi = PhysicalSmcSettings {
            tangential: TangentialModel::MultiStep,
            ..s
        };
        assert_eq!(
            physical_smc_force(
                PhysicalSmcLaw::Hertz,
                multi,
                c,
                Vec3::Z,
                Vec3::ZERO,
                Vec3::X,
                1e-3
            ),
            Err(PhysicalSmcError::Unsupported)
        );
        assert_eq!(
            physical_smc_force(
                PhysicalSmcLaw::Hertz,
                s,
                c,
                Vec3::Z,
                Vec3::ZERO,
                Vec3::X,
                f64::NAN
            ),
            Err(PhysicalSmcError::NotFinite)
        );
    }
}
