//! Surface contact materials and their pair composition, from
//! ChContactMaterial.h, ChContactMaterialNSC.h and ChContactMaterialSMC.h
//! in src/chrono/physics.
//!
//! Chrono stores every coefficient as a `float` and combines two surfaces
//! in single precision, so the records here hold `f32`. The composites are
//! the values that ChContactContainerNSC and ChContactContainerSMC hand to
//! each contact. A composite of two valid surfaces that overflows single
//! precision, for instance a stiffness mean of two values near `f32::MAX`,
//! is rejected rather than returned as infinity.

/// `ChContactMethod`: non-smooth complementarity or smooth penalty contact.
/// Archives write NSC as 0 and SMC as 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactMethod {
    Nsc,
    Smc,
}

/// The five coefficients of `ChContactMaterial` that both methods share.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceFriction {
    /// Static Coulomb coefficient, 0.6 by default.
    pub static_friction: f32,
    /// Sliding Coulomb coefficient, 0.6 by default.
    pub sliding_friction: f32,
    /// Rolling resistance length in metres, 0 by default.
    pub rolling_friction: f32,
    /// Spinning resistance length in metres, 0 by default.
    pub spinning_friction: f32,
    /// Normal coefficient of restitution in [0, 1], 0.4 by default.
    pub restitution: f32,
}

impl Default for SurfaceFriction {
    fn default() -> Self {
        Self {
            static_friction: 0.6,
            sliding_friction: 0.6,
            rolling_friction: 0.,
            spinning_friction: 0.,
            restitution: 0.4,
        }
    }
}

fn nonnegative(v: f32) -> bool {
    v.is_finite() && v >= 0.
}

impl SurfaceFriction {
    /// `ChContactMaterial::SetFriction`: the static and the sliding
    /// coefficient together. A negative or non-finite value is rejected
    /// and leaves both unchanged.
    pub fn set_friction(&mut self, value: f32) -> bool {
        if !nonnegative(value) {
            return false;
        }
        self.static_friction = value;
        self.sliding_friction = value;
        true
    }

    /// Finite nonnegative coefficients and a restitution not above one.
    pub fn valid(&self) -> bool {
        [
            self.static_friction,
            self.sliding_friction,
            self.rolling_friction,
            self.spinning_friction,
            self.restitution,
        ]
        .into_iter()
        .all(nonnegative)
            && self.restitution <= 1.
    }
}

/// `ChContactMaterialNSC`. Every coefficient beyond the shared friction
/// defaults to zero, which gives a rigid, cohesionless contact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactMaterialNsc {
    pub friction: SurfaceFriction,
    /// Largest normal pulling force in N.
    pub cohesion: f32,
    /// Damping as a multiple of stiffness, in s.
    pub dampingf: f32,
    /// Normal compliance in m/N.
    pub compliance: f32,
    /// Tangential compliance in m/N.
    pub compliance_t: f32,
    /// Rolling compliance in rad/(N m).
    pub compliance_rolling: f32,
    /// Spinning compliance in rad/(N m).
    pub compliance_spinning: f32,
}

impl ContactMaterialNsc {
    /// `GetContactMethod`.
    pub const METHOD: ContactMethod = ContactMethod::Nsc;

    /// All coefficients finite and nonnegative, restitution not above one.
    pub fn valid(&self) -> bool {
        self.friction.valid()
            && [
                self.cohesion,
                self.dampingf,
                self.compliance,
                self.compliance_t,
                self.compliance_rolling,
                self.compliance_spinning,
            ]
            .into_iter()
            .all(nonnegative)
    }
}

/// `ChContactMaterialSMC`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactMaterialSmc {
    pub friction: SurfaceFriction,
    /// Young's modulus in Pa, 2e5 by default.
    pub young_modulus: f32,
    /// Poisson ratio in (-1, 0.5), 0.3 by default.
    pub poisson_ratio: f32,
    /// Constant adhesion force in N.
    pub constant_adhesion: f32,
    /// Derjaguin-Muller-Toporov multiplier in N per square root of a metre.
    pub adhesion_mult_dmt: f32,
    /// Perko adhesion coefficient in N/m.
    pub adhesion_s_perko: f32,
    /// Normal stiffness coefficient, 2e5 by default.
    pub kn: f32,
    /// Tangential stiffness coefficient, 2e5 by default.
    pub kt: f32,
    /// Normal damping coefficient, 40 by default.
    pub gn: f32,
    /// Tangential damping coefficient, 20 by default.
    pub gt: f32,
}

impl Default for ContactMaterialSmc {
    fn default() -> Self {
        Self {
            friction: SurfaceFriction::default(),
            young_modulus: 2e5,
            poisson_ratio: 0.3,
            constant_adhesion: 0.,
            adhesion_mult_dmt: 0.,
            adhesion_s_perko: 0.,
            kn: 2e5,
            kt: 2e5,
            gn: 40.,
            gt: 20.,
        }
    }
}

impl ContactMaterialSmc {
    /// `GetContactMethod`.
    pub const METHOD: ContactMethod = ContactMethod::Smc;

    /// A positive finite modulus, a Poisson ratio in (-1, 0.5) and finite
    /// nonnegative coefficients otherwise.
    pub fn valid(&self) -> bool {
        self.friction.valid()
            && self.young_modulus.is_finite()
            && self.young_modulus > 0.
            && self.poisson_ratio > -1.
            && self.poisson_ratio < 0.5
            && [
                self.constant_adhesion,
                self.adhesion_mult_dmt,
                self.adhesion_s_perko,
                self.kn,
                self.kt,
                self.gn,
                self.gt,
            ]
            .into_iter()
            .all(nonnegative)
    }

    /// `(1 - nu^2) / E`, one surface's share of `1 / E_eff`.
    pub(crate) fn normal_compliance(&self) -> f32 {
        let nu = self.poisson_ratio;
        (1. - nu * nu) / self.young_modulus
    }

    /// `2 (2 - nu)(1 + nu) / E`, one surface's share of `1 / G_eff`.
    pub(crate) fn shear_compliance(&self) -> f32 {
        let nu = self.poisson_ratio;
        2. * (2. - nu) * (1. + nu) / self.young_modulus
    }
}

/// A `ChContactMaterial` of either method.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ContactMaterial {
    Nsc(ContactMaterialNsc),
    Smc(ContactMaterialSmc),
}

impl ContactMaterial {
    /// `ChContactMaterial::DefaultMaterial`.
    pub fn default_material(method: ContactMethod) -> Self {
        match method {
            ContactMethod::Nsc => Self::Nsc(ContactMaterialNsc::default()),
            ContactMethod::Smc => Self::Smc(ContactMaterialSmc::default()),
        }
    }

    /// `GetContactMethod`.
    pub fn method(&self) -> ContactMethod {
        match self {
            Self::Nsc(_) => ContactMethod::Nsc,
            Self::Smc(_) => ContactMethod::Smc,
        }
    }
}

/// `ChContactMaterialData`: method-neutral coefficients of a collision
/// shape, in the single precision that Chrono stores.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactMaterialData {
    /// Coefficient of friction, 0.8 by default.
    pub mu: f32,
    /// Coefficient of restitution, 0.01 by default.
    pub cr: f32,
    /// Young's modulus in Pa, 2e7 by default.
    pub young: f32,
    /// Poisson ratio, 0.3 by default.
    pub poisson: f32,
    /// Normal stiffness, 2e5 by default.
    pub kn: f32,
    /// Normal damping, 40 by default.
    pub gn: f32,
    /// Tangential stiffness, 2e5 by default.
    pub kt: f32,
    /// Tangential damping, 20 by default.
    pub gt: f32,
}

impl Default for ContactMaterialData {
    fn default() -> Self {
        Self {
            mu: 0.8,
            cr: 0.01,
            young: 2e7,
            poisson: 0.3,
            kn: 2e5,
            gn: 40.,
            kt: 2e5,
            gt: 20.,
        }
    }
}

impl ContactMaterialData {
    /// `CreateMaterial`. NSC takes only the friction, as static and sliding
    /// coefficient, and the restitution. SMC also takes the elastic
    /// constants and the four coefficients; its adhesion stays zero. Data
    /// that would make an invalid material is rejected.
    pub fn create_material(&self, method: ContactMethod) -> Option<ContactMaterial> {
        let mut friction = SurfaceFriction::default();
        friction.set_friction(self.mu).then_some(())?;
        friction.restitution = self.cr;
        let material = match method {
            ContactMethod::Nsc => ContactMaterial::Nsc(ContactMaterialNsc {
                friction,
                ..ContactMaterialNsc::default()
            }),
            ContactMethod::Smc => ContactMaterial::Smc(ContactMaterialSmc {
                friction,
                young_modulus: self.young,
                poisson_ratio: self.poisson,
                kn: self.kn,
                gn: self.gn,
                kt: self.kt,
                gt: self.gt,
                ..ContactMaterialSmc::default()
            }),
        };
        let valid = match &material {
            ContactMaterial::Nsc(m) => m.valid(),
            ContactMaterial::Smc(m) => m.valid(),
        };
        valid.then_some(material)
    }
}

/// `ChContactMaterialCompositionStrategy`. Each default method is the law
/// of the C++ base class; an implementation may replace any of them.
pub trait CompositionStrategy {
    /// Static, sliding, rolling and spinning friction: the smaller value.
    fn combine_friction(&self, a1: f32, a2: f32) -> f32 {
        a1.min(a2)
    }
    /// NSC cohesion and SMC constant adhesion: the smaller value.
    fn combine_cohesion(&self, a1: f32, a2: f32) -> f32 {
        a1.min(a2)
    }
    /// Restitution: the smaller value.
    fn combine_restitution(&self, a1: f32, a2: f32) -> f32 {
        a1.min(a2)
    }
    /// NSC damping factor: the smaller value.
    fn combine_damping(&self, a1: f32, a2: f32) -> f32 {
        a1.min(a2)
    }
    /// NSC compliances: two surfaces in series add.
    fn combine_compliance(&self, a1: f32, a2: f32) -> f32 {
        a1 + a2
    }
    /// SMC DMT and Perko multipliers: the smaller value.
    fn combine_adhesion_multiplier(&self, a1: f32, a2: f32) -> f32 {
        a1.min(a2)
    }
    /// SMC kn and kt: the mean, summed before halving as in Chrono.
    fn combine_stiffness_coefficient(&self, a1: f32, a2: f32) -> f32 {
        (a1 + a2) / 2.
    }
    /// SMC gn and gt: the mean, summed before halving as in Chrono.
    fn combine_damping_coefficient(&self, a1: f32, a2: f32) -> f32 {
        (a1 + a2) / 2.
    }
}

/// The base `ChContactMaterialCompositionStrategy`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DefaultComposition;

impl CompositionStrategy for DefaultComposition {}

/// One of the combination laws a strategy can choose per coefficient.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CombineLaw {
    Min,
    Max,
    Sum,
    /// `(a1 + a2) / 2` in single precision.
    Mean,
}

impl CombineLaw {
    /// Law codes 0 to 3 in the order of the variants.
    pub fn from_code(code: f64) -> Option<Self> {
        [Self::Min, Self::Max, Self::Sum, Self::Mean]
            .into_iter()
            .zip([0., 1., 2., 3.])
            .find_map(|(law, c)| (c == code).then_some(law))
    }

    pub fn apply(self, a1: f32, a2: f32) -> f32 {
        match self {
            Self::Min => a1.min(a2),
            Self::Max => a1.max(a2),
            Self::Sum => a1 + a2,
            Self::Mean => (a1 + a2) / 2.,
        }
    }
}

/// A strategy that picks one law per coefficient group, in the order of
/// the `CompositionStrategy` methods: friction, cohesion, restitution,
/// damping, compliance, adhesion multiplier, stiffness coefficient and
/// damping coefficient. Its default equals [DefaultComposition].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CompositionLaws(pub [CombineLaw; 8]);

impl Default for CompositionLaws {
    fn default() -> Self {
        use CombineLaw::{Mean, Min, Sum};
        Self([Min, Min, Min, Min, Sum, Min, Mean, Mean])
    }
}

impl CompositionStrategy for CompositionLaws {
    fn combine_friction(&self, a1: f32, a2: f32) -> f32 {
        self.0[0].apply(a1, a2)
    }
    fn combine_cohesion(&self, a1: f32, a2: f32) -> f32 {
        self.0[1].apply(a1, a2)
    }
    fn combine_restitution(&self, a1: f32, a2: f32) -> f32 {
        self.0[2].apply(a1, a2)
    }
    fn combine_damping(&self, a1: f32, a2: f32) -> f32 {
        self.0[3].apply(a1, a2)
    }
    fn combine_compliance(&self, a1: f32, a2: f32) -> f32 {
        self.0[4].apply(a1, a2)
    }
    fn combine_adhesion_multiplier(&self, a1: f32, a2: f32) -> f32 {
        self.0[5].apply(a1, a2)
    }
    fn combine_stiffness_coefficient(&self, a1: f32, a2: f32) -> f32 {
        self.0[6].apply(a1, a2)
    }
    fn combine_damping_coefficient(&self, a1: f32, a2: f32) -> f32 {
        self.0[7].apply(a1, a2)
    }
}

/// `ChContactMaterialCompositeNSC`. The default is the all-zero record of
/// the C++ default constructor.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CompositeNsc {
    pub static_friction: f32,
    pub sliding_friction: f32,
    pub rolling_friction: f32,
    pub spinning_friction: f32,
    pub restitution: f32,
    pub cohesion: f32,
    pub dampingf: f32,
    pub compliance: f32,
    pub compliance_t: f32,
    pub compliance_rolling: f32,
    pub compliance_spinning: f32,
}

impl CompositeNsc {
    /// Combine two surfaces. Invalid surfaces and non-finite or negative
    /// results are rejected.
    pub fn new(
        strategy: &dyn CompositionStrategy,
        mat1: &ContactMaterialNsc,
        mat2: &ContactMaterialNsc,
    ) -> Option<Self> {
        if !mat1.valid() || !mat2.valid() {
            return None;
        }
        let (f1, f2) = (&mat1.friction, &mat2.friction);
        let s = strategy;
        let c = Self {
            static_friction: s.combine_friction(f1.static_friction, f2.static_friction),
            sliding_friction: s.combine_friction(f1.sliding_friction, f2.sliding_friction),
            restitution: s.combine_restitution(f1.restitution, f2.restitution),
            cohesion: s.combine_cohesion(mat1.cohesion, mat2.cohesion),
            dampingf: s.combine_damping(mat1.dampingf, mat2.dampingf),
            compliance: s.combine_compliance(mat1.compliance, mat2.compliance),
            compliance_t: s.combine_compliance(mat1.compliance_t, mat2.compliance_t),
            rolling_friction: s.combine_friction(f1.rolling_friction, f2.rolling_friction),
            spinning_friction: s.combine_friction(f1.spinning_friction, f2.spinning_friction),
            compliance_rolling: s
                .combine_compliance(mat1.compliance_rolling, mat2.compliance_rolling),
            compliance_spinning: s
                .combine_compliance(mat1.compliance_spinning, mat2.compliance_spinning),
        };
        c.values().into_iter().all(nonnegative).then_some(c)
    }

    /// The members in declaration order.
    pub fn values(&self) -> [f32; 11] {
        [
            self.static_friction,
            self.sliding_friction,
            self.rolling_friction,
            self.spinning_friction,
            self.restitution,
            self.cohesion,
            self.dampingf,
            self.compliance,
            self.compliance_t,
            self.compliance_rolling,
            self.compliance_spinning,
        ]
    }
}

/// `ChContactMaterialCompositeSMC`. The default is the all-zero record of
/// the C++ default constructor.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CompositeSmc {
    /// Effective elasticity modulus in Pa.
    pub e_eff: f32,
    /// Effective shear modulus in Pa.
    pub g_eff: f32,
    /// Effective friction, from the static coefficients only.
    pub mu_eff: f32,
    pub mu_roll_eff: f32,
    pub mu_spin_eff: f32,
    pub cr_eff: f32,
    pub adhesion_eff: f32,
    pub adhesion_mult_dmt_eff: f32,
    pub adhesion_s_perko_eff: f32,
    pub kn: f32,
    pub kt: f32,
    pub gn: f32,
    pub gt: f32,
}

impl CompositeSmc {
    /// Combine two surfaces. The effective moduli invert the summed
    /// compliances of both surfaces in single precision. Invalid surfaces
    /// and non-finite or negative results are rejected.
    pub fn new(
        strategy: &dyn CompositionStrategy,
        mat1: &ContactMaterialSmc,
        mat2: &ContactMaterialSmc,
    ) -> Option<Self> {
        if !mat1.valid() || !mat2.valid() {
            return None;
        }
        let c = Self::combine(strategy, mat1, mat2);
        c.values().into_iter().all(nonnegative).then_some(c)
    }

    /// The constructor of ChContactMaterialCompositeSMC without the checks of [Self::new]: the rigid SMC step
    /// reads only the members that its force law needs, as C++ does.
    pub(crate) fn combine(
        strategy: &dyn CompositionStrategy,
        mat1: &ContactMaterialSmc,
        mat2: &ContactMaterialSmc,
    ) -> Self {
        let inv_e = mat1.normal_compliance() + mat2.normal_compliance();
        let inv_g = mat1.shear_compliance() + mat2.shear_compliance();
        let (f1, f2) = (&mat1.friction, &mat2.friction);
        let s = strategy;
        Self {
            e_eff: 1. / inv_e,
            g_eff: 1. / inv_g,
            mu_eff: s.combine_friction(f1.static_friction, f2.static_friction),
            mu_roll_eff: s.combine_friction(f1.rolling_friction, f2.rolling_friction),
            mu_spin_eff: s.combine_friction(f1.spinning_friction, f2.spinning_friction),
            cr_eff: s.combine_restitution(f1.restitution, f2.restitution),
            adhesion_eff: s.combine_cohesion(mat1.constant_adhesion, mat2.constant_adhesion),
            adhesion_mult_dmt_eff: s
                .combine_adhesion_multiplier(mat1.adhesion_mult_dmt, mat2.adhesion_mult_dmt),
            adhesion_s_perko_eff: s
                .combine_adhesion_multiplier(mat1.adhesion_s_perko, mat2.adhesion_s_perko),
            kn: s.combine_stiffness_coefficient(mat1.kn, mat2.kn),
            kt: s.combine_stiffness_coefficient(mat1.kt, mat2.kt),
            gn: s.combine_damping_coefficient(mat1.gn, mat2.gn),
            gt: s.combine_damping_coefficient(mat1.gt, mat2.gt),
        }
    }

    /// The members in declaration order.
    pub fn values(&self) -> [f32; 13] {
        [
            self.e_eff,
            self.g_eff,
            self.mu_eff,
            self.mu_roll_eff,
            self.mu_spin_eff,
            self.cr_eff,
            self.adhesion_eff,
            self.adhesion_mult_dmt_eff,
            self.adhesion_s_perko_eff,
            self.kn,
            self.kt,
            self.gn,
            self.gt,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_follow_the_constructors() {
        let f = SurfaceFriction::default();
        assert_eq!(
            [f.static_friction, f.sliding_friction, f.restitution],
            [0.6, 0.6, 0.4]
        );
        assert_eq!(CompositeNsc::default().values(), [0.; 11]);
        assert_eq!(CompositeSmc::default().values(), [0.; 13]);
        assert_eq!(
            ContactMaterial::default_material(ContactMethod::Smc).method(),
            ContactMethod::Smc
        );
        assert_eq!(CompositionLaws::default().0[4], CombineLaw::Sum);
    }

    #[test]
    fn rejections_leave_the_material_unchanged() {
        let mut f = SurfaceFriction::default();
        for bad in [-0.1, f32::NAN, f32::INFINITY] {
            assert!(!f.set_friction(bad));
            assert_eq!(f, SurfaceFriction::default());
        }
        assert!(f.set_friction(0.));
        assert_eq!([f.static_friction, f.sliding_friction], [0.; 2]);
        let bad_data = ContactMaterialData {
            poisson: 0.5,
            ..ContactMaterialData::default()
        };
        assert!(bad_data.create_material(ContactMethod::Smc).is_none());
        // NSC does not use the elastic constants.
        assert!(bad_data.create_material(ContactMethod::Nsc).is_some());
        for law in [-1., 4., 0.5, f64::NAN] {
            assert!(CombineLaw::from_code(law).is_none());
        }
    }

    #[test]
    fn invalid_or_overflowing_pairs_are_rejected() {
        let d = DefaultComposition;
        let nsc = ContactMaterialNsc::default();
        let mut bad = nsc;
        bad.friction.restitution = 1.5;
        assert!(CompositeNsc::new(&d, &nsc, &bad).is_none());
        let mut huge = nsc;
        huge.compliance = f32::MAX;
        assert!(CompositeNsc::new(&d, &huge, &huge).is_none());
        let smc = ContactMaterialSmc::default();
        let stiff = ContactMaterialSmc {
            kn: f32::MAX,
            ..smc
        };
        assert!(CompositeSmc::new(&d, &stiff, &smc).is_some());
        assert!(CompositeSmc::new(&d, &stiff, &stiff).is_none());
        let soft = ContactMaterialSmc {
            young_modulus: 0.,
            ..smc
        };
        assert!(CompositeSmc::new(&d, &soft, &smc).is_none());
    }

    #[test]
    fn each_coefficient_follows_its_own_law() {
        use CombineLaw::{Max, Mean, Min, Sum};
        let codes = [0., 1., 2., 3.].map(|c| CombineLaw::from_code(c).unwrap());
        assert_eq!(codes, [Min, Max, Sum, Mean]);
        // Cohesion takes Max and the adhesion multipliers Sum, so the SMC
        // constant adhesion must use CombineCohesion, as in C++.
        let laws = CompositionLaws([Min, Max, Min, Min, Sum, Sum, Mean, Mean]);
        let a = ContactMaterialSmc {
            constant_adhesion: 1.,
            adhesion_mult_dmt: 1.,
            adhesion_s_perko: 1.,
            ..ContactMaterialSmc::default()
        };
        let b = ContactMaterialSmc {
            constant_adhesion: 3.,
            adhesion_mult_dmt: 3.,
            adhesion_s_perko: 3.,
            ..a
        };
        let c = CompositeSmc::new(&laws, &a, &b).unwrap();
        assert_eq!(c.adhesion_eff, 3.);
        assert_eq!([c.adhesion_mult_dmt_eff, c.adhesion_s_perko_eff], [4., 4.]);
        let n1 = ContactMaterialNsc {
            cohesion: 1.,
            ..ContactMaterialNsc::default()
        };
        let n2 = ContactMaterialNsc { cohesion: 3., ..n1 };
        assert_eq!(CompositeNsc::new(&laws, &n1, &n2).unwrap().cohesion, 3.);
    }

    #[test]
    fn series_compliance_and_effective_moduli() {
        let d = DefaultComposition;
        let smc = ContactMaterialSmc::default();
        let c = CompositeSmc::new(&d, &smc, &smc).unwrap();
        // E_eff = E / (2 (1 - nu^2)) and G_eff = E / (4 (2 - nu)(1 + nu)).
        assert!((f64::from(c.e_eff) - 2e5 / (2. * 0.91)).abs() < 1e-2);
        assert!((f64::from(c.g_eff) - 2e5 / (4. * 1.7 * 1.3)).abs() < 1e-2);
        let a = ContactMaterialNsc {
            compliance: 1e-5,
            ..ContactMaterialNsc::default()
        };
        let c = CompositeNsc::new(&d, &a, &a).unwrap();
        assert_eq!(c.compliance, 2e-5);
    }
}
