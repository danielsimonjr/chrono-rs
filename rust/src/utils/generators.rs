// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `src/chrono/utils/ChUtilsGenerators.h`: sets of bodies at the points of a
//! sampler, with sizes, densities and contact materials of a mixture. SI
//! units.

use super::creators::{diagonal, CreatedBody, DEFAULT_VISUAL};
use crate::{
    chrono_io::csv::CsvWriter,
    geometry::{Capsule, Cone, Cuboid, Cylinder, Ellipsoid, Sphere},
    math::{Frame, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMethod, SurfaceFriction},
        Body, ContactCompliance, ContactResistance, HertzMaterial, Material, SmcMaterial, System,
    },
    sampling::{Axis, DrawsLeft, NormalDistribution, RandomEngine, Sampler, Volume},
};
use std::ops::Range;

/// Most bodies of one generator.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_BODIES: usize = 1 << 20;
#[cfg(target_arch = "wasm32")]
pub const MAX_BODIES: usize = 1 << 14;

/// Most ingredients of one mixture.
pub const MAX_INGREDIENTS: usize = 1 << 10;

/// `MixtureType`: the shape of an ingredient and the meaning of its size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MixtureType {
    /// x is the radius.
    Sphere,
    /// Semi-axes.
    Ellipsoid,
    /// Half lengths.
    Box,
    /// x is the radius, y the height along the Z axis.
    Cylinder,
    /// x is the base radius and z the height. The sample marks the axis midpoint.
    Cone,
    /// x is the radius, z the length of the cylindrical part along the Z axis.
    Capsule,
}

/// Volume, gyration, bounding radius and bounding box dimensions of a shape.
struct Properties {
    center: Vec3,
    volume: f64,
    gyration: Vec3,
    radius: f64,
    extent: Vec3,
}

impl MixtureType {
    fn properties(self, size: Vec3) -> Option<Properties> {
        let of = |volume, gyration, radius, bounds: crate::geometry::Aabb| Properties {
            center: Vec3::ZERO,
            volume,
            gyration,
            radius,
            extent: bounds.max - bounds.min,
        };
        Some(match self {
            Self::Sphere => {
                let s = Sphere::new(size.x)?;
                of(s.volume(), s.gyration(), s.bounding_radius(), s.bounds())
            }
            Self::Ellipsoid => {
                let p = Ellipsoid::new(size * 2.)?.properties();
                of(p.volume, p.gyration, p.bounding_radius, p.bounds)
            }
            Self::Box => {
                let s = Cuboid::new(size * 2.)?;
                of(s.volume(), s.gyration(), s.bounding_radius(), s.bounds())
            }
            Self::Cylinder => {
                let s = Cylinder::new(size.x, size.y)?;
                let bounds = s.bounds(Frame::IDENTITY);
                of(s.volume(), s.gyration(), s.bounding_radius(), bounds)
            }
            Self::Cone => {
                let p = Cone::new(size.x, size.z)?.properties();
                Properties {
                    center: p.center,
                    ..of(p.volume, p.gyration, p.bounding_radius, p.bounds)
                }
            }
            Self::Capsule => {
                let s = Capsule::new(size.x, size.z)?;
                let bounds = s.bounds(Frame::IDENTITY);
                of(s.volume(), s.gyration(), s.bounding_radius(), bounds)
            }
        })
    }
}

/// The engine of a call with the draws that its distributions have left.
struct Draws<'a> {
    engine: &'a mut RandomEngine,
    left: DrawsLeft,
}

/// A normal distribution truncated to a range.
#[derive(Clone, Debug)]
struct Truncated<T> {
    normal: NormalDistribution<T>,
    min: T,
    max: T,
}

impl Truncated<f32> {
    /// `allowed` tells whether a bound is a valid value of the property.
    fn new([mean, stddev, min, max]: [f32; 4], allowed: impl Fn(f32) -> bool) -> Option<Self> {
        let normal = NormalDistribution::<f32>::new(mean, stddev)?;
        let ok = min.is_finite() && max.is_finite() && min <= max && allowed(min) && allowed(max);
        ok.then_some(Self { normal, min, max })
    }

    /// The value, or `default` without a distribution.
    fn draw(this: &mut Option<Self>, draws: &mut Draws, default: f32) -> Option<f32> {
        match this {
            Some(d) => d
                .normal
                .sample_listed(draws.engine, [d.min, d.max], &mut draws.left),
            None => Some(default),
        }
    }
}

/// Called with each body made from an ingredient, after the call that makes
/// the bodies has added all of them.
pub type AddBodyCallback = Box<dyn FnMut(&GeneratedBody)>;

/// Called with the points of the sampler and a flag for each, set to true;
/// a flag set to false leaves the point without a body.
pub type CreateObjectsCallback = Box<dyn FnMut(&[Vec3], &mut [bool])>;

/// The distributions of an ingredient, whose saved second values change with
/// each draw.
#[derive(Clone, Debug, Default)]
struct Distributions {
    friction: Option<Truncated<f32>>,
    cohesion: Option<Truncated<f32>>,
    young: Option<Truncated<f32>>,
    poisson: Option<Truncated<f32>>,
    restitution: Option<Truncated<f32>>,
    density: Option<Truncated<f64>>,
    size: Option<SizeRange>,
}

/// One distribution for the three components, each with its own range.
#[derive(Clone, Debug)]
struct SizeRange {
    normal: NormalDistribution<f64>,
    min: Vec3,
    max: Vec3,
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}

fn store(to: &mut Option<Truncated<f32>>, v: [f32; 4], allowed: impl Fn(f32) -> bool) -> bool {
    let new = Truncated::new(v, allowed);
    let ok = new.is_some();
    if ok {
        *to = new;
    }
    ok
}

impl Distributions {
    /// `SetMaterialProperties`: the material of the next body.
    fn material(&mut self, draws: &mut Draws, default: ContactMaterial) -> Option<ContactMaterial> {
        Some(match default {
            ContactMaterial::Nsc(mut m) => {
                self.friction(draws, &mut m.friction)?;
                m.cohesion = Truncated::draw(&mut self.cohesion, draws, m.cohesion)?;
                ContactMaterial::Nsc(m)
            }
            ContactMaterial::Smc(mut m) => {
                m.young_modulus = Truncated::draw(&mut self.young, draws, m.young_modulus)?;
                m.poisson_ratio = Truncated::draw(&mut self.poisson, draws, m.poisson_ratio)?;
                self.friction(draws, &mut m.friction)?;
                let restitution = m.friction.restitution;
                m.friction.restitution =
                    Truncated::draw(&mut self.restitution, draws, restitution)?;
                m.constant_adhesion =
                    Truncated::draw(&mut self.cohesion, draws, m.constant_adhesion)?;
                ContactMaterial::Smc(m)
            }
        })
    }

    fn friction(&mut self, draws: &mut Draws, to: &mut SurfaceFriction) -> Option<()> {
        if let Some(d) = &mut self.friction {
            to.set_friction(d.normal.sample_listed(
                draws.engine,
                [d.min, d.max],
                &mut draws.left,
            )?);
        }
        Some(())
    }

    /// `GetSize`. The compiled class draws the last component first: C++
    /// leaves the order of the arguments of a constructor open.
    fn size(&mut self, draws: &mut Draws, default: Vec3) -> Option<Vec3> {
        let Some(d) = &mut self.size else {
            return Some(default);
        };
        let mut draw = |min, max| {
            d.normal
                .sample_listed(draws.engine, [min, max], &mut draws.left)
        };
        let z = draw(d.min.z, d.max.z)?;
        let y = draw(d.min.y, d.max.y)?;
        let x = draw(d.min.x, d.max.x)?;
        Some(Vec3::new(x, y, z))
    }

    /// `GetDensity`.
    fn density(&mut self, draws: &mut Draws, default: f64) -> Option<f64> {
        match &mut self.density {
            Some(d) => d
                .normal
                .sample_listed(draws.engine, [d.min, d.max], &mut draws.left),
            None => Some(default),
        }
    }
}

/// `ChMixtureIngredient`: one kind of body, with constant properties or
/// truncated normal distributions of them.
pub struct MixtureIngredient {
    kind: MixtureType,
    ratio: f64,
    material: ContactMaterial,
    density: f64,
    size: Vec3,
    draws: Distributions,
    callback: Option<AddBodyCallback>,
}

impl MixtureIngredient {
    fn new(method: ContactMethod, kind: MixtureType, ratio: f64) -> Self {
        Self {
            kind,
            ratio,
            material: ContactMaterial::default_material(method),
            density: 1.,
            size: Vec3::new(1., 1., 1.),
            draws: Distributions::default(),
            callback: None,
        }
    }

    /// `NormalizeMixture` puts this ingredient into an empty mixture.
    fn unit_sphere(method: ContactMethod) -> Self {
        Self::new(method, MixtureType::Sphere, 1.)
    }

    pub fn kind(&self) -> MixtureType {
        self.kind
    }

    /// The share of the ingredient; the shares of a mixture count relative
    /// to their sum.
    pub fn ratio(&self) -> f64 {
        self.ratio
    }

    /// `SetDefaultMaterial`: the material without the distributions, which
    /// this call removes. False, unchanged, for a material of the other
    /// contact method or with an invalid coefficient.
    pub fn set_default_material(&mut self, material: ContactMaterial) -> bool {
        let valid = match &material {
            ContactMaterial::Nsc(m) => m.valid(),
            ContactMaterial::Smc(m) => m.valid(),
        };
        let ok = valid && material.method() == self.material.method();
        if ok {
            self.material = material;
            self.draws = Distributions {
                density: self.draws.density.take(),
                size: self.draws.size.take(),
                ..Distributions::default()
            };
        }
        ok
    }

    /// `SetDefaultDensity` in kg/m³, instead of a distribution. False,
    /// unchanged, unless positive and finite.
    pub fn set_default_density(&mut self, density: f64) -> bool {
        let ok = positive(density);
        if ok {
            self.density = density;
            self.draws.density = None;
        }
        ok
    }

    /// `SetDefaultSize`, instead of a distribution; see [MixtureType] for
    /// the components. False, unchanged, for a size that makes no shape.
    pub fn set_default_size(&mut self, size: Vec3) -> bool {
        let ok = size.is_finite() && self.kind.properties(size).is_some();
        if ok {
            self.size = size;
            self.draws.size = None;
        }
        ok
    }

    /// `SetDistributionFriction`: static and sliding friction. This and the
    /// setters below return false, unchanged, for a standard deviation that
    /// is not positive, for min > max and for a bound that the property
    /// cannot have.
    pub fn set_distribution_friction(
        &mut self,
        mean: f32,
        stddev: f32,
        min: f32,
        max: f32,
    ) -> bool {
        store(&mut self.draws.friction, [mean, stddev, min, max], |x| {
            x >= 0.
        })
    }

    /// `SetDistributionCohesion` in N: the cohesion of NSC and the constant
    /// adhesion of SMC materials.
    pub fn set_distribution_cohesion(
        &mut self,
        mean: f32,
        stddev: f32,
        min: f32,
        max: f32,
    ) -> bool {
        store(&mut self.draws.cohesion, [mean, stddev, min, max], |x| {
            x >= 0.
        })
    }

    /// `SetDistributionYoung` in Pa, for SMC only.
    pub fn set_distribution_young(&mut self, mean: f32, stddev: f32, min: f32, max: f32) -> bool {
        store(&mut self.draws.young, [mean, stddev, min, max], |x| x > 0.)
    }

    /// `SetDistributionPoisson`, for SMC only.
    pub fn set_distribution_poisson(&mut self, mean: f32, stddev: f32, min: f32, max: f32) -> bool {
        store(&mut self.draws.poisson, [mean, stddev, min, max], |x| {
            x > -1. && x < 0.5
        })
    }

    /// `SetDistributionRestitution`, for SMC only.
    pub fn set_distribution_restitution(
        &mut self,
        mean: f32,
        stddev: f32,
        min: f32,
        max: f32,
    ) -> bool {
        store(&mut self.draws.restitution, [mean, stddev, min, max], |x| {
            (0. ..=1.).contains(&x)
        })
    }

    /// `SetDistributionDensity` in kg/m³.
    pub fn set_distribution_density(&mut self, mean: f64, stddev: f64, min: f64, max: f64) -> bool {
        let Some(normal) = NormalDistribution::<f64>::new(mean, stddev) else {
            return false;
        };
        let ok = positive(min) && positive(max) && min <= max;
        if ok {
            self.draws.density = Some(Truncated { normal, min, max });
        }
        ok
    }

    /// `SetDistributionSize`: every component from the same mean and standard
    /// deviation, in the range of its own. The largest size must make a
    /// shape. Each component is drawn, also one without a meaning for the
    /// shape, so its range must be one that the distribution meets.
    pub fn set_distribution_size(&mut self, mean: f64, stddev: f64, min: Vec3, max: Vec3) -> bool {
        let Some(normal) = NormalDistribution::<f64>::new(mean, stddev) else {
            return false;
        };
        let ordered = min.x <= max.x && min.y <= max.y && min.z <= max.z;
        let ok = ordered
            && min.is_finite()
            && max.is_finite()
            && [min, max]
                .into_iter()
                .all(|size| self.kind.properties(size).is_some());
        if ok {
            self.draws.size = Some(SizeRange { normal, min, max });
        }
        ok
    }

    /// `RegisterAddBodyCallback`; None removes it.
    pub fn register_add_body_callback(&mut self, callback: Option<AddBodyCallback>) {
        self.callback = callback;
    }
}

/// One body of a [Generator] (`BodyInfo`).
#[derive(Clone, Debug)]
pub struct GeneratedBody {
    /// Index of the ingredient.
    pub ingredient: usize,
    pub kind: MixtureType,
    /// Density in kg/m³.
    pub density: f64,
    /// Size, see [MixtureType].
    pub size: Vec3,
    pub material: ContactMaterial,
    pub tag: i32,
    /// Velocity in m/s.
    pub velocity: Vec3,
    /// The shapes, mass properties and initial frame.
    pub body: CreatedBody,
    /// The index of the body in the system, if one was given.
    pub id: Option<usize>,
}

impl GeneratedBody {
    /// The body of a [System]; `step` turns the cohesion of an NSC material
    /// into an impulse. None for a shape that a [System] does not hold: an
    /// ellipsoid or a cone.
    fn to_system_body(&self, step: Option<f64>) -> Option<Body> {
        let (mass, position, s) = (self.body.mass, self.body.frame.position, self.size);
        let mut body = match self.kind {
            MixtureType::Sphere => {
                let mut body = Body::new(mass, position).ok()?;
                body.radius = s.x;
                body
            }
            MixtureType::Box => Body::cuboid(mass, position, s * 2.).ok()?,
            MixtureType::Cylinder => Body::cylinder(mass, position, s.x, s.y).ok()?,
            MixtureType::Capsule => Body::capsule(mass, position, s.x, s.z).ok()?,
            MixtureType::Ellipsoid | MixtureType::Cone => return None,
        };
        let i = self.body.inertia.matrix();
        body.inertia = Vec3::new(i[0][0], i[1][1], i[2][2]);
        body.velocity = self.velocity;
        body.set_tag(self.tag);
        let f = f64::from;
        let friction = match &self.material {
            ContactMaterial::Nsc(m) => {
                body.compliance = ContactCompliance {
                    normal: f(m.compliance),
                    tangential: f(m.compliance_t),
                    rolling: f(m.compliance_rolling),
                    spinning: f(m.compliance_spinning),
                    damping: f(m.dampingf),
                };
                if m.cohesion > 0. {
                    body.cohesion_impulse = f(m.cohesion) * step?;
                }
                m.friction
            }
            // A body of the system has no Perko coefficient.
            ContactMaterial::Smc(m) if m.adhesion_s_perko != 0. => return None,
            ContactMaterial::Smc(m) => {
                body.hertz_material = HertzMaterial {
                    young: f(m.young_modulus),
                    poisson: f(m.poisson_ratio),
                };
                body.smc_material = SmcMaterial {
                    kn: f(m.kn),
                    kt: f(m.kt),
                    gn: f(m.gn),
                    gt: f(m.gt),
                    adhesion: f(m.constant_adhesion),
                    adhesion_dmt: f(m.adhesion_mult_dmt),
                };
                m.friction
            }
        };
        body.material = Material {
            friction: Some(f(friction.sliding_friction)),
            restitution: Some(f(friction.restitution)),
            ..Material::default()
        };
        body.resistance = ContactResistance {
            rolling: f(friction.rolling_friction),
            spinning: f(friction.spinning_friction),
        };
        Some(body)
    }
}

/// `ChGenerator`: bodies of a mixture at sampled points.
///
/// C++ adds the bodies to the system of the constructor and draws from a
/// global random engine. Here each call takes the engine and, optionally, the
/// system: None makes the records of [Self::bodies] only. A call that returns
/// None changes nothing but the callbacks' own state; it does so for an
/// invalid volume or sampler, for a distribution whose range is not met, for
/// more than [MAX_BODIES] bodies, and for a system of the other contact
/// method. A system also refuses a [MixtureType::Ellipsoid], a
/// [MixtureType::Cone], an SMC material with a Perko coefficient, and an NSC
/// cohesion without [Self::set_cohesion_step].
pub struct Generator {
    method: ContactMethod,
    mixture: Vec<MixtureIngredient>,
    bodies: Vec<GeneratedBody>,
    start_tag: i32,
    refused: usize,
    total_mass: f64,
    total_volume: f64,
    callback: Option<CreateObjectsCallback>,
    cohesion_step: Option<f64>,
    compiled_quirks: bool,
}

impl Generator {
    /// A generator for a system with this contact method.
    pub fn new(method: ContactMethod) -> Self {
        Self {
            method,
            mixture: Vec::new(),
            bodies: Vec::new(),
            start_tag: 0,
            refused: 0,
            total_mass: 0.,
            total_volume: 0.,
            callback: None,
            cohesion_step: None,
            compiled_quirks: false,
        }
    }

    /// Off by default. On, as in ChUtilsGenerators.cpp:
    /// - a sampler with different spacings takes the X spacing on all axes
    ///   (`sampler.SetSeparation(sampler.GetSeparation())`, lines 328-331);
    /// - [Self::total_num_bodies] counts the points that the callback
    ///   refused (line 593).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The step of the system in s, which turns the cohesion force of NSC
    /// materials into the impulse that a [Body] holds. False, unchanged,
    /// unless positive and finite.
    pub fn set_cohesion_step(&mut self, step: f64) -> bool {
        let ok = positive(step);
        if ok {
            self.cohesion_step = Some(step);
        }
        ok
    }

    /// `AddMixtureIngredient`: density 1 and size (1, 1, 1) until set. None
    /// for a ratio that is not positive and finite, or after
    /// [MAX_INGREDIENTS].
    pub fn add_mixture_ingredient(
        &mut self,
        kind: MixtureType,
        ratio: f64,
    ) -> Option<&mut MixtureIngredient> {
        if !positive(ratio) || self.mixture.len() >= MAX_INGREDIENTS {
            return None;
        }
        self.mixture
            .push(MixtureIngredient::new(self.method, kind, ratio));
        self.mixture.last_mut()
    }

    /// The ingredients in the order of their addition.
    pub fn mixture_mut(&mut self) -> &mut [MixtureIngredient] {
        &mut self.mixture
    }

    /// `SetStartTag`: the tag of the next body; it grows by one for each.
    pub fn set_start_tag(&mut self, tag: i32) {
        self.start_tag = tag;
    }

    /// `RegisterCreateObjectsCallback`; None removes it.
    pub fn register_create_objects_callback(&mut self, callback: Option<CreateObjectsCallback>) {
        self.callback = callback;
    }

    /// `CreateObjectsBox` with a sampler: bodies in the box around `pos` with
    /// half dimensions `hdims`. For SMC a separation below the diameter of
    /// the largest bounding sphere is raised to it, and `sampler` keeps the
    /// new value. This and the functions below return the range of the new
    /// [Self::bodies].
    #[allow(clippy::too_many_arguments)]
    pub fn create_objects_box(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        hdims: Vec3,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        self.create_objects(system, engine, sampler, pos, Volume::Box(hdims), vel)
    }

    /// `CreateObjectsBox` with the spacings `dist` of a grid. For SMC a
    /// spacing below the largest bounding box is raised to its dimension.
    #[allow(clippy::too_many_arguments)]
    pub fn create_objects_box_grid(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        dist: Vec3,
        pos: Vec3,
        hdims: Vec3,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        self.transaction(engine, None, |this, engine, _| {
            let mut sampler = this.grid_sampler(dist)?;
            let points = sampler.sample(engine, pos, Volume::Box(hdims))?;
            this.create_at(system, engine, &points, None, vel)
        })
    }

    /// `CreateObjectsCylinderX`. The radius and the half height are `float`
    /// in C++, here and below.
    #[allow(clippy::too_many_arguments)]
    pub fn create_objects_cylinder_x(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        radius: f32,
        half_height: f32,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let volume = cylinder(Axis::X, radius, half_height);
        self.create_objects(system, engine, sampler, pos, volume, vel)
    }

    /// `CreateObjectsCylinderY`.
    #[allow(clippy::too_many_arguments)]
    pub fn create_objects_cylinder_y(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        radius: f32,
        half_height: f32,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let volume = cylinder(Axis::Y, radius, half_height);
        self.create_objects(system, engine, sampler, pos, volume, vel)
    }

    /// `CreateObjectsCylinderZ`.
    #[allow(clippy::too_many_arguments)]
    pub fn create_objects_cylinder_z(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        radius: f32,
        half_height: f32,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let volume = cylinder(Axis::Z, radius, half_height);
        self.create_objects(system, engine, sampler, pos, volume, vel)
    }

    /// `CreateObjectsSphere`.
    pub fn create_objects_sphere(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        radius: f32,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let volume = Volume::Sphere(f64::from(radius));
        self.create_objects(system, engine, sampler, pos, volume, vel)
    }

    fn create_objects(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        sampler: &mut Sampler,
        pos: Vec3,
        volume: Volume,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        self.transaction(engine, Some(sampler), |this, engine, sampler| {
            let sampler = sampler?;
            this.prepare(sampler)?;
            let points = sampler.sample(engine, pos, volume)?;
            this.create_at(system, engine, &points, None, vel)
        })
    }

    /// Restore the engine and the sampler when `f` fails.
    fn transaction(
        &mut self,
        engine: &mut RandomEngine,
        mut sampler: Option<&mut Sampler>,
        f: impl FnOnce(&mut Self, &mut RandomEngine, Option<&mut Sampler>) -> Option<Range<usize>>,
    ) -> Option<Range<usize>> {
        let saved = (*engine, sampler.as_deref().cloned());
        let made = f(self, engine, sampler.as_deref_mut());
        if made.is_none() {
            *engine = saved.0;
            if let (Some(sampler), Some(old)) = (sampler, saved.1) {
                *sampler = old;
            }
        }
        made
    }

    /// Raise the separation of `sampler` for SMC, as the first half of a
    /// `CreateObjects` function does before it samples.
    pub(crate) fn prepare(&self, sampler: &mut Sampler) -> Option<()> {
        let mut least = 0f64;
        for largest in self.largest()? {
            least = least.max(2. * largest.radius);
        }
        if self.compiled_quirks {
            sampler.set_separation(sampler.separation().max(least));
        } else {
            sampler.raise_spacing(least);
        }
        Some(())
    }

    /// The grid of [Self::create_objects_box_grid].
    pub(crate) fn grid_sampler(&self, dist: Vec3) -> Option<Sampler> {
        let mut dist = dist;
        for largest in self.largest()? {
            dist = dist.max(largest.extent);
        }
        Sampler::grid(dist)
    }

    /// The largest body of each ingredient for SMC; none for NSC, where the
    /// separation does not depend on them.
    fn largest(&self) -> Option<Vec<Properties>> {
        if self.method == ContactMethod::Nsc {
            return Some(Vec::new());
        }
        if self.mixture.is_empty() {
            return Some(vec![MixtureIngredient::unit_sphere(self.method).largest()?]);
        }
        self.mixture
            .iter()
            .map(MixtureIngredient::largest)
            .collect()
    }

    /// The second half: one body at each point whose flag is set. Without
    /// `flags` the registered callback sets them.
    pub(crate) fn create_at(
        &mut self,
        system: Option<&mut System>,
        engine: &mut RandomEngine,
        points: &[Vec3],
        flags: Option<&[bool]>,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let empty = self.mixture.is_empty();
        if empty {
            self.mixture
                .push(MixtureIngredient::unit_sphere(self.method));
        }
        let made = self.add_bodies(system, engine, points, flags, vel);
        if empty && made.is_none() {
            self.mixture.clear();
        }
        made
    }

    fn add_bodies(
        &mut self,
        mut system: Option<&mut System>,
        engine: &mut RandomEngine,
        points: &[Vec3],
        flags: Option<&[bool]>,
        vel: Vec3,
    ) -> Option<Range<usize>> {
        let room = MAX_BODIES.saturating_sub(self.bodies.len());
        let wrong = |s: &&mut System| s.contact_method() != Some(self.method);
        if points.len() > room || !vel.is_finite() || system.as_ref().is_some_and(wrong) {
            return None;
        }
        let mut own = vec![true; points.len()];
        match (flags, &mut self.callback) {
            (Some(flags), _) if flags.len() == points.len() => own.copy_from_slice(flags),
            (Some(_), _) => return None,
            (None, Some(callback)) => callback(points, &mut own),
            (None, None) => (),
        }

        // NormalizeMixture: the ratios and their exclusive sums.
        let sum: f64 = self.mixture.iter().map(|m| m.ratio).sum();
        let ratios: Vec<f64> = self.mixture.iter().map(|m| m.ratio / sum).collect();
        let mut starts = vec![0.; ratios.len()];
        for i in 1..ratios.len() {
            starts[i] = starts[i - 1] + ratios[i - 1];
        }

        let mut distributions: Vec<_> = self.mixture.iter().map(|m| m.draws.clone()).collect();
        let mut draws = Draws {
            engine,
            left: DrawsLeft::default(),
        };
        let (mut mass, mut volume, mut tag) = (self.total_mass, self.total_volume, self.start_tag);
        let mut made = Vec::new();
        let mut added = Vec::new();
        for (&point, _) in points.iter().zip(&own).filter(|(_, &flag)| flag) {
            // SelectIngredient.
            let value = draws.engine.canonical();
            let index = starts.iter().rposition(|&s| value > s).unwrap_or(0);
            let (ingredient, d) = (&self.mixture[index], &mut distributions[index]);
            let material = d.material(&mut draws, ingredient.material)?;
            let size = d.size(&mut draws, ingredient.size)?;
            let density = d.density(&mut draws, ingredient.density)?;
            let body = ingredient.body(point, size, density, &material)?;
            mass += body.1.mass;
            volume += body.0;
            let mut record = GeneratedBody {
                ingredient: index,
                kind: ingredient.kind,
                density,
                size,
                material,
                tag,
                velocity: vel,
                body: body.1,
                id: None,
            };
            tag = tag.wrapping_add(1);
            if let Some(system) = &system {
                record.id = Some(system.bodies().len() + added.len());
                added.push(record.to_system_body(self.cohesion_step)?);
            }
            made.push(record);
        }

        // Nothing below fails.
        if let Some(system) = &mut system {
            for body in added {
                system.add_body(body);
            }
        }
        for (i, m) in self.mixture.iter_mut().enumerate() {
            m.ratio = ratios[i];
            m.draws = std::mem::take(&mut distributions[i]);
        }
        (self.total_mass, self.total_volume, self.start_tag) = (mass, volume, tag);
        self.refused += points.len() - made.len();
        let start = self.bodies.len();
        self.bodies.append(&mut made);
        for body in &self.bodies[start..] {
            if let Some(callback) = &mut self.mixture[body.ingredient].callback {
                callback(body);
            }
        }
        Some(start..self.bodies.len())
    }

    /// The bodies created so far.
    pub fn bodies(&self) -> &[GeneratedBody] {
        &self.bodies
    }

    /// `writeObjectInfo`: the text of the file with the type (0 to 5 in the
    /// order of [MixtureType]), position, size, density and mass of each
    /// body, with six digits. The positions are the present ones of the
    /// bodies in `system`, or the initial ones without it.
    pub fn object_info(&self, system: Option<&System>) -> Option<String> {
        let mut csv = CsvWriter::new(",")?;
        for b in &self.bodies {
            let position = match (system, b.id) {
                (Some(system), Some(id)) => system.body(id)?.position,
                _ => b.body.frame.position,
            };
            csv.int(b.kind as i64)?.vec3(position)?.vec3(b.size)?;
            csv.real(b.density)?.real(b.body.mass)?.endl()?;
        }
        Some(csv.file_text(""))
    }

    /// `GetTotalNumBodies`: the number of bodies created.
    pub fn total_num_bodies(&self) -> usize {
        self.bodies.len()
            + if self.compiled_quirks {
                self.refused
            } else {
                0
            }
    }

    /// `GetTotalMass` in kg.
    pub fn total_mass(&self) -> f64 {
        self.total_mass
    }

    /// `GetTotalVolume` in m³.
    pub fn total_volume(&self) -> f64 {
        self.total_volume
    }
}

fn cylinder(axis: Axis, radius: f32, half_height: f32) -> Volume {
    Volume::Cylinder {
        axis,
        radius: f64::from(radius),
        half_height: f64::from(half_height),
    }
}

impl MixtureIngredient {
    /// The properties of the largest body.
    fn largest(&self) -> Option<Properties> {
        self.kind
            .properties(self.draws.size.as_ref().map_or(self.size, |d| d.max))
    }

    /// The volume and the body with its shapes and mass properties.
    fn body(
        &self,
        point: Vec3,
        size: Vec3,
        density: f64,
        material: &ContactMaterial,
    ) -> Option<(f64, CreatedBody)> {
        let p = self.kind.properties(size)?;
        let mass = density * p.volume;
        let mut body = CreatedBody {
            frame: Frame::new(point + p.center, crate::math::Quat::IDENTITY),
            mass,
            inertia: diagonal(p.gyration * mass),
            collide: true,
            ..CreatedBody::default()
        };
        // Keep the collision and visual origins at the sampled point.
        let at = Frame::new(-p.center, crate::math::Quat::IDENTITY);
        let (shapes, look) = (&mut body.shapes, DEFAULT_VISUAL);
        match self.kind {
            MixtureType::Sphere => shapes.add_sphere_geometry(material, size.x, at, look),
            MixtureType::Ellipsoid => shapes.add_ellipsoid_geometry(material, size * 2., at, look),
            MixtureType::Box => shapes.add_box_geometry(material, size * 2., at, look),
            MixtureType::Cylinder => {
                shapes.add_cylinder_geometry(material, size.x, size.y, at, look)
            }
            MixtureType::Cone => shapes.add_cone_geometry(material, size.x, size.z, at, look),
            MixtureType::Capsule => shapes.add_capsule_geometry(material, size.x, size.z, at, look),
        }?;
        (positive(mass) && body.frame.position.is_finite()).then_some((p.volume, body))
    }
}
