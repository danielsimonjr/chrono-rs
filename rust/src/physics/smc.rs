//! Smooth contact laws for Chrono's sequential rigid-body solver.
//! See ChContactMaterialSMC.cpp and ChContactSMC.cpp in src/chrono/physics.

use super::contact_material::{
    CompositeSmc, CompositionStrategy, ContactMaterialSmc, DefaultComposition, SurfaceFriction,
};
use super::Body;
use crate::{geometry::Contact, math::Vec3};

/// Elastic properties must remain valid after conversion to single precision. Friction and restitution come from
/// the body's contact material, defaulting to 0.6 and 0.4 in SMC mode.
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
}

/// Normal and tangential response used by the smooth contact solver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SmcModel {
    Hooke,
    Hertz,
    PlainCoulomb,
    /// ChContactSMC currently evaluates Flores with the Hooke law.
    Flores,
}

/// Attraction applied to penetrating contacts after clamping repulsion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SmcAdhesion {
    Constant,
    Dmt,
    /// ChContactSMC currently evaluates Perko with constant adhesion.
    Perko,
}

/// ChSystemSMC settings for all rigid contacts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Smc {
    pub model: SmcModel,
    /// Derive stiffness and damping from elasticity and restitution.
    pub use_material_properties: bool,
    /// Include a single step of tangential displacement. Disabling it
    /// retains tangential damping. PlainCoulomb ignores this setting.
    pub one_step: bool,
    pub adhesion: SmcAdhesion,
    /// Minimum speed in m/s at which friction acts.
    pub slip_threshold: f64,
    /// Characteristic impact speed in m/s for material-based Hooke contacts.
    pub impact_velocity: f64,
    /// Override the geometric effective radius in metres.
    pub effective_radius: Option<f64>,
}

impl Default for Smc {
    fn default() -> Self {
        Self {
            model: SmcModel::Hertz,
            use_material_properties: true,
            one_step: true,
            adhesion: SmcAdhesion::Constant,
            slip_threshold: 1e-4,
            impact_velocity: 1.,
            effective_radius: None,
        }
    }
}

impl Smc {
    pub fn valid(self) -> bool {
        let positive = |v: f64| v.is_finite() && v > 0.;
        positive(self.slip_threshold)
            && positive(self.impact_velocity)
            && self.effective_radius.is_none_or(positive)
    }
}

/// Per-surface coefficients. The first four apply only when material-based
/// stiffness and damping are disabled. Their scaling depends on the model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SmcMaterial {
    /// Normal stiffness coefficient.
    pub kn: f64,
    /// Tangential stiffness coefficient.
    pub kt: f64,
    /// Normal damping coefficient.
    pub gn: f64,
    /// Tangential damping coefficient.
    pub gt: f64,
    /// Constant attraction in N.
    pub adhesion: f64,
    /// DMT attraction in N per square root of a metre.
    pub adhesion_dmt: f64,
}

impl Default for SmcMaterial {
    fn default() -> Self {
        Self {
            kn: 2e5,
            kt: 2e5,
            gn: 40.,
            gt: 20.,
            adhesion: 0.,
            adhesion_dmt: 0.,
        }
    }
}

impl SmcMaterial {
    pub fn valid(self) -> bool {
        [
            self.kn,
            self.kt,
            self.gn,
            self.gt,
            self.adhesion,
            self.adhesion_dmt,
        ]
        .into_iter()
        .all(|v| v >= 0. && (v as f32).is_finite())
    }
}

struct Coefficients {
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
}

/// Only contact properties enter the constitutive law. Deformable
/// triangle proxies have their own contact mass, independent of node mass.
pub(crate) struct Surface {
    pub mass: f64,
    pub material: super::Material,
    pub smc_material: SmcMaterial,
    pub hertz_material: HertzMaterial,
}

impl From<&Body> for Surface {
    fn from(body: &Body) -> Self {
        Self {
            mass: body.mass(),
            material: body.material,
            smc_material: body.smc_material,
            hertz_material: body.hertz_material,
        }
    }
}

impl Surface {
    /// The ChContactMaterialSMC of the surface: friction and restitution from [super::Material] (0.6 and 0.4 when
    /// unset), the elastic constants and the four coefficients with the two adhesions. The rigid surfaces carry no
    /// Perko adhesion and no rolling or spinning resistance.
    pub(super) fn material(&self) -> ContactMaterialSmc {
        ContactMaterialSmc {
            friction: SurfaceFriction {
                static_friction: self.material.friction.unwrap_or(0.6) as f32,
                sliding_friction: self.material.friction.unwrap_or(0.6) as f32,
                restitution: self.material.restitution.unwrap_or(0.4) as f32,
                ..SurfaceFriction::default()
            },
            young_modulus: self.hertz_material.young as f32,
            poisson_ratio: self.hertz_material.poisson as f32,
            constant_adhesion: self.smc_material.adhesion as f32,
            adhesion_mult_dmt: self.smc_material.adhesion_dmt as f32,
            adhesion_s_perko: 0.,
            kn: self.smc_material.kn as f32,
            kt: self.smc_material.kt as f32,
            gn: self.smc_material.gn as f32,
            gt: self.smc_material.gt as f32,
        }
    }
}

/// ChContactMaterialCompositeSMC of two surfaces.
pub(crate) fn composite(laws: &dyn CompositionStrategy, a: &Surface, b: &Surface) -> CompositeSmc {
    CompositeSmc::combine(laws, &a.material(), &b.material())
}

fn coefficients(
    settings: Smc,
    [a, b]: [f64; 2],
    pair: &CompositeSmc,
    radius: f64,
    overlap: f64,
    ordered: bool,
) -> Option<Coefficients> {
    // GetContactableMass uses the physical mass even on a fixed body.
    let small = a.min(b);
    let mass = if ordered && (a * b).is_normal() && (a + b).is_finite() {
        a * b / (a + b)
    } else {
        small / (1. + small / a.max(b))
    };
    if !settings.use_material_properties {
        let (kn, kt, gn, gt) = (
            f64::from(pair.kn),
            f64::from(pair.kt),
            f64::from(pair.gn),
            f64::from(pair.gt),
        );
        let (k, g) = match settings.model {
            SmcModel::Hooke | SmcModel::Flores => (1., mass),
            SmcModel::Hertz => {
                let scale = radius * overlap.sqrt();
                (scale, scale * mass)
            }
            SmcModel::PlainCoulomb => {
                let scale = overlap.sqrt();
                return Some(Coefficients {
                    kn: scale * kn,
                    gn: scale * gn,
                    kt: 0.,
                    gt: 0.,
                });
            }
        };
        return Some(Coefficients {
            kn: k * kn,
            kt: k * kt,
            gn: g * gn,
            gt: g * gt,
        });
    }
    let young = pair.e_eff;
    if young <= 0. || !young.is_finite() {
        return None;
    }
    let restitution = pair.cr_eff;
    // C++ calls log(double) at the floor and log(float) otherwise.
    let log = if f64::from(restitution) < f64::EPSILON {
        f64::EPSILON.ln()
    } else {
        // Round once after a wide log. Native and Wasm logf differ by an
        // ulp at 0.75, which otherwise changes the rebound trajectory.
        f64::from(f64::from(restitution).ln() as f32)
    };

    if matches!(settings.model, SmcModel::Hooke | SmcModel::Flores) {
        let base = (16. / 15.) * radius.sqrt() * f64::from(young);
        let log = log.min((1. - f64::EPSILON).ln());
        let kn = base * (mass * settings.impact_velocity.powi(2) / base).powf(0.2);
        let gn = (4. * mass * kn / (1. + (std::f64::consts::PI / log).powi(2))).sqrt();
        return Some(Coefficients {
            kn,
            kt: kn,
            gn,
            gt: gn,
        });
    }
    // ChContactSMC.cpp:100-104 in its own order of operations.
    let pi = std::f64::consts::PI;
    let beta = log / (log * log + pi * pi).sqrt();
    let damping = |s: f64| -2. * (5f64 / 6.).sqrt() * beta * (s * mass).sqrt();
    let (root, kt) = if settings.model == SmcModel::Hertz {
        let root = (radius * overlap).sqrt();
        let kt = f64::from(8. * pair.g_eff) * root;
        if kt <= 0. {
            return None;
        }
        (root, kt)
    } else {
        (overlap.sqrt(), 0.)
    };
    let sn = f64::from(2. * young) * root;
    (sn > 0.).then_some(Coefficients {
        kn: (2. / 3.) * sn,
        kt,
        gn: damping(sn),
        gt: damping(kt),
    })
}

/// The force on B of the contact law of a system, a [super::PhysicalSmcLaw] or the default one, with the pair values
/// `pair`: see [composite_force]. None when the law refuses them.
pub(super) fn law_force(
    settings: Smc,
    law: Option<super::PhysicalSmcLaw>,
    masses: [f64; 2],
    pair: &CompositeSmc,
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Option<Vec3> {
    system_force(false, settings, law, masses, pair, contact, relative, dt)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn system_force(
    ordered: bool,
    settings: Smc,
    law: Option<super::PhysicalSmcLaw>,
    masses: [f64; 2],
    pair: &CompositeSmc,
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Option<Vec3> {
    match law {
        Some(law) => physical_force(law, settings, pair, contact, relative, dt).ok(),
        None => composite_force(ordered, settings, masses, pair, contact, relative, dt),
    }
}

pub(crate) fn surface_force(
    settings: Smc,
    a: &Surface,
    b: &Surface,
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Option<Vec3> {
    surface_law_force(settings, None, [a, b], contact, relative, dt)
}

/// [surface_force] with the contact law of a system.
pub(crate) fn surface_law_force(
    settings: Smc,
    law: Option<super::PhysicalSmcLaw>,
    [a, b]: [&Surface; 2],
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Option<Vec3> {
    let pair = composite(&DefaultComposition, a, b);
    law_force(
        settings,
        law,
        [a.mass, b.mass],
        &pair,
        contact,
        relative,
        dt,
    )
}

/// The force on B of `ChDefaultContactForceTorqueSMC::CalculateForceTorque` with the pair values `pair` for the
/// masses of the two objects in kg.
fn composite_force(
    exact: bool,
    settings: Smc,
    masses: [f64; 2],
    pair: &CompositeSmc,
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Option<Vec3> {
    let overlap = -contact.depth;
    if overlap <= 0. {
        return Some(Vec3::ZERO);
    }
    let radius = settings
        .effective_radius
        .unwrap_or(contact.effective_radius);
    if !radius.is_finite() || radius <= 0. || !dt.is_finite() || dt <= 0. {
        return None;
    }
    let Coefficients { kn, kt, gn, gt } =
        coefficients(settings, masses, pair, radius, overlap, exact)?;
    let speed = relative.dot(contact.normal);
    let load = kn * overlap - gn * speed;
    if !load.is_finite() || !kt.is_finite() || !gt.is_finite() {
        return None;
    }
    let adhesion = match settings.adhesion {
        SmcAdhesion::Constant | SmcAdhesion::Perko => f64::from(pair.adhesion_eff),
        SmcAdhesion::Dmt => f64::from(pair.adhesion_mult_dmt_eff) * radius.sqrt(),
    };
    let normal = load.max(0.) - adhesion;
    let mut result = contact.normal * normal;
    let mu = f64::from(pair.mu_eff);
    let tangent = relative - contact.normal * speed;
    let slip = if exact {
        tangent.norm_squared().sqrt()
    } else {
        tangent.norm()
    };
    if load >= 0. && mu > 0. && slip >= settings.slip_threshold {
        // PlainCoulomb uses repulsion before adhesion. Hooke and Hertz cap
        // by the absolute net force, including any attractive component.
        let friction = if settings.model == SmcModel::PlainCoulomb {
            mu * (5. * slip).tanh() * load
        } else {
            // Keep the operation order used by HZ01 checkpoints so that
            // resuming sliding Hertz contacts preserves the trajectory.
            let trial = if settings.one_step {
                if exact {
                    kt * (dt * slip) + gt * slip
                } else {
                    (kt * dt + gt) * slip
                }
            } else {
                gt * slip
            };
            if !trial.is_finite() {
                return None;
            }
            trial.min(mu * normal.abs())
        };
        result -= if exact {
            tangent * (friction / slip)
        } else {
            (tangent / slip) * friction
        };
    }
    result.is_finite().then_some(result)
}

/// The force on B of `ChContactForcePhysicalSMC` installed with `ChSystemSMC::SetContactForceTorqueAlgorithm`, for
/// the relative witness velocity B minus A, with the pair values `composite`. The model and the use of material properties in `settings` are not read; `one_step` selects OneStep
/// or None, and the step `dt` in s is the history of OneStep.
fn physical_force(
    law: super::PhysicalSmcLaw,
    settings: Smc,
    composite: &CompositeSmc,
    contact: Contact,
    relative: Vec3,
    dt: f64,
) -> Result<Vec3, super::PhysicalSmcError> {
    use super::physical_smc::{PhysicalSmcSettings, TangentialModel};
    let physical = PhysicalSmcSettings {
        tangential: if settings.one_step {
            TangentialModel::OneStep
        } else {
            TangentialModel::None
        },
        slip_threshold: settings.slip_threshold,
        step: dt,
    };
    super::physical_smc_force(
        law,
        physical,
        composite,
        contact.normal,
        Vec3::ZERO,
        relative,
        -contact.depth,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn force(
        settings: Smc,
        a: &Body,
        b: &Body,
        contact: Contact,
        relative: Vec3,
        dt: f64,
    ) -> Option<Vec3> {
        surface_force(settings, &a.into(), &b.into(), contact, relative, dt)
    }

    #[test]
    fn hertz_damping_uses_the_chrono_expression_order() {
        // ChContactSMC.cpp:99-104: beta = loge / sqrt(loge * loge + pi * pi) and
        // gn = -2 * sqrt(5 / 6) * beta * sqrt(Sn * m). A hypot or a joined root rounds differently.
        let (a, mut b, _) = pair();
        let mut differs = 0;
        for i in 1..400 {
            b.material.restitution = Some(f64::from(i) / 400.);
            let (sa, sb): (Surface, Surface) = ((&a).into(), (&b).into());
            let pair = composite(&DefaultComposition, &sa, &sb);
            let (radius, overlap) = (0.25, 0.01);
            let got = coefficients(
                Smc::default(),
                [sa.mass, sb.mass],
                &pair,
                radius,
                overlap,
                false,
            )
            .unwrap();
            let small = sa.mass.min(sb.mass);
            let mass = small / (1. + small / sa.mass.max(sb.mass));
            let loge = f64::from(f64::from(pair.cr_eff).ln() as f32);
            let beta = loge / (loge * loge + std::f64::consts::PI * std::f64::consts::PI).sqrt();
            let sqrt_rd = (radius * overlap).sqrt();
            let sn = f64::from(2. * pair.e_eff) * sqrt_rd;
            let st = f64::from(8. * pair.g_eff) * sqrt_rd;
            let gn = -2. * (5f64 / 6.).sqrt() * beta * (sn * mass).sqrt();
            let gt = -2. * (5f64 / 6.).sqrt() * beta * (st * mass).sqrt();
            assert_eq!((got.gn, got.gt), (gn, gt), "cr {}", pair.cr_eff);
            differs += usize::from(log_hypot_beta(loge) != beta);
        }
        // The cases above include restitutions where the two expressions part.
        assert!(differs > 0);
    }

    fn log_hypot_beta(log: f64) -> f64 {
        log / crate::math::hypot(log, std::f64::consts::PI)
    }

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
        let f = force(Smc::default(), &a, &b, c, v, 0.001).unwrap();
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
        let f = force(Smc::default(), &a, &b, c, v, 0.001).unwrap();
        assert!((f - Vec3::new(-3.7085626730204684, 0., 66.9405839733881)).norm() < 1e-11);
        let reversed = Contact {
            normal: -c.normal,
            point_a: c.point_b,
            point_b: c.point_a,
            ..c
        };
        assert_eq!(force(Smc::default(), &b, &a, reversed, -v, 0.001), Some(-f));
    }

    #[test]
    fn elastic_one_step_threshold_and_coulomb_limit() {
        let (mut a, mut b, c) = pair();
        a.material.restitution = Some(1.);
        b.material.restitution = Some(1.);
        let at = |v, dt| force(Smc::default(), &a, &b, c, Vec3::X * v, dt).unwrap();
        assert_eq!(at(0.000099, 0.001).x, 0.);
        let f = at(0.0001, 0.001);
        assert!(f.x < 0.);
        assert_eq!(at(0.0001, 0.002).x, 2. * f.x);
        assert_eq!(at(100., 0.001).x, -f64::from(0.6_f32) * f.z);
        b.material.friction = Some(0.1);
        assert_eq!(
            force(Smc::default(), &a, &b, c, Vec3::Y * 100., 0.001)
                .unwrap()
                .y,
            -f64::from(0.1_f32) * f.z
        );
        let deeper = Contact {
            depth: 4. * c.depth,
            ..c
        };
        assert_eq!(
            force(Smc::default(), &a, &b, deeper, Vec3::ZERO, 0.001)
                .unwrap()
                .z,
            8. * f.z
        );
    }

    #[test]
    fn no_tension_or_contact_at_zero_overlap() {
        let (mut a, b, mut c) = pair();
        a.material.restitution = Some(0.);
        assert_eq!(
            force(Smc::default(), &a, &b, c, Vec3::new(1., 0., 10.), 0.001),
            Some(Vec3::ZERO)
        );
        c.depth = 0.;
        assert_eq!(
            force(Smc::default(), &a, &b, c, -Vec3::Z, 0.001),
            Some(Vec3::ZERO)
        );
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
        assert!(force(Smc::default(), &a, &b, c, Vec3::Z * f64::MAX, 0.001).is_none());
    }

    #[test]
    fn direct_coefficients_scale_by_model() {
        let (mut a, mut b, c) = pair();
        // Pair coefficients kn=1000, kt=200, gn=5, gt=1, reduced mass 1.2.
        a.smc_material = SmcMaterial {
            kn: 800.,
            kt: 100.,
            gn: 4.,
            gt: 0.,
            ..SmcMaterial::default()
        };
        b.smc_material = SmcMaterial {
            kn: 1200.,
            kt: 300.,
            gn: 6.,
            gt: 2.,
            ..SmcMaterial::default()
        };
        let response = |model, one_step| {
            let settings = Smc {
                model,
                use_material_properties: false,
                one_step,
                ..Smc::default()
            };
            force(settings, &a, &b, c, Vec3::new(0.1, 0., -0.5), 0.01).unwrap()
        };
        let hooke = response(SmcModel::Hooke, true);
        assert!((hooke - Vec3::new(-0.32, 0., 13.)).norm() < 1e-12);
        assert!((response(SmcModel::Hooke, false).x + 0.12).abs() < 1e-12);
        assert!((response(SmcModel::Hertz, true) - hooke * 0.025).norm() < 1e-12);
        let plain = response(SmcModel::PlainCoulomb, true);
        assert!((plain.z - 1.25).abs() < 1e-12);
        assert!((plain.x + f64::from(0.6_f32) * 0.5_f64.tanh() * plain.z).abs() < 1e-12);
    }

    #[test]
    fn adhesion_order_and_radius_override() {
        let (mut a, mut b, c) = pair();
        a.smc_material.adhesion = 201.;
        b.smc_material.adhesion = 200.;
        a.smc_material.adhesion_dmt = 100.;
        b.smc_material.adhesion_dmt = 101.;
        a.material.friction = Some(0.5);
        let v = Vec3::X * 100.;
        let mut settings = Smc {
            model: SmcModel::PlainCoulomb,
            use_material_properties: false,
            ..Smc::default()
        };
        // 200 N of compression exactly canceled by attraction, yet the
        // PlainCoulomb tangential force is based on the full compression.
        assert_eq!(force(settings, &a, &b, c, v, 0.01), Some(Vec3::X * -100.));
        settings.model = SmcModel::Hooke;
        assert_eq!(
            force(settings, &a, &b, c, v, 0.01),
            Some(Vec3::new(-900., 0., 1800.))
        );
        settings.adhesion = SmcAdhesion::Dmt;
        settings.effective_radius = Some(4.);
        assert_eq!(
            force(settings, &a, &b, c, v + Vec3::Z * 100., 0.01),
            Some(Vec3::Z * -200.)
        );
    }

    #[test]
    fn material_hooke_velocity_and_plain_radius_independence() {
        let (a, b, c) = pair();
        let mut settings = Smc {
            model: SmcModel::Hooke,
            ..Smc::default()
        };
        let load = |s| force(s, &a, &b, c, Vec3::ZERO, 0.01).unwrap().z;
        let base = load(settings);
        // k is proportional to the fifth root of the squared impact velocity.
        settings.impact_velocity = 32.;
        assert!((load(settings) / base - 4.).abs() < 1e-12);
        settings.model = SmcModel::PlainCoulomb;
        let plain = load(settings);
        settings.effective_radius = Some(1.);
        assert_eq!(load(settings), plain);
        settings.model = SmcModel::Hertz;
        assert_eq!(load(settings), plain);
    }

    #[test]
    fn reject_invalid_settings_and_coefficients() {
        assert!(Smc::default().valid() && SmcMaterial::default().valid());
        for x in [0., -1., f64::INFINITY, f64::NAN] {
            assert!(!Smc {
                effective_radius: Some(x),
                ..Smc::default()
            }
            .valid());
            assert!(!Smc {
                slip_threshold: x,
                ..Smc::default()
            }
            .valid());
            assert!(!Smc {
                impact_velocity: x,
                ..Smc::default()
            }
            .valid());
        }
        for x in [-1., f64::MAX, f64::NAN] {
            assert!(!SmcMaterial {
                adhesion_dmt: x,
                ..SmcMaterial::default()
            }
            .valid());
        }
    }
}
