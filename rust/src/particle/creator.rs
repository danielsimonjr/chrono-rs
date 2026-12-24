//! The random creators of ChRandomShapeCreator.h with a statistical
//! distribution for each size and for the density. They draw from an
//! explicit ChRandom stream, in the order of the C++ code compiled by GCC.
//! In C++ each stock distribution owns an engine with an unpredictable seed;
//! here all laws and the hull points share the stream of the caller.
//!
//! [super::Emitter] keeps its own closed set of [super::shape::Family]
//! creators. [super::source::Source] emits the particles of this module.

use crate::{
    composite::Tensor,
    distribution::{Distribution, Random},
    geometry::{Cuboid, Cylinder, Sphere},
    math::{Frame, Quat, Vec3},
    surface::{HullPoints, TriangleMesh},
};
use std::{cell::RefCell, f64::consts::PI, rc::Rc};

/// Most vertices drawn for one random hull.
pub const MAX_HULL_POINTS: usize = 1024;
/// Most spheres of one shaving.
pub const MAX_SHAVING_SPHERES: usize = 4096;

/// Solid of a particle in its centroidal frame.
#[derive(Clone, Debug)]
pub enum Solid {
    Sphere(Sphere),
    Box(Cuboid),
    /// The axis is local Y, unlike [super::shape::Shape::Cylinder].
    CylinderY(Cylinder),
    ConvexHull(TriangleMesh),
    /// Spheres of one radius. Overlaps count twice in the mass, as in
    /// ChBodyEasyClusterOfSpheres.
    Spheres {
        radius: f64,
        centers: Vec<Vec3>,
    },
}

/// The ChBody that a creator returns.
#[derive(Clone, Debug)]
pub struct Particle {
    pub frame: Frame,
    pub velocity: Vec3,
    /// In world axes.
    pub angular_velocity: Vec3,
    pub mass: f64,
    /// Centroidal tensor in local axes, with signed off-diagonal entries.
    pub inertia: Tensor,
    pub solid: Solid,
    /// Whether the solid collides (SetAddCollisionShape).
    pub collides: bool,
    /// Whether the solid is drawn (SetAddVisualizationAsset).
    pub visible: bool,
}

fn diagonal(d: Vec3) -> Tensor {
    [[d.x, 0., 0.], [0., d.y, 0.], [0., 0., d.z]]
}

/// Mass, barycenter and centroidal inertia of spheres of one density, in
/// the order of operations of ChBodyEasyClusterOfSpheres::SetupBody.
fn cluster(centers: &[Vec3], radius: f64, density: f64) -> (f64, Vec3, Tensor) {
    let mass = density * (4. / 3. * PI * radius.powi(3));
    let own = 2. / 5. * mass * radius.powi(2);
    let (mut total, mut barycenter) = (0., Vec3::ZERO);
    for &p in centers {
        barycenter = (barycenter * total + p * mass) / (total + mass);
        total += mass;
    }
    let mut inertia = [[0.; 3]; 3];
    for &p in centers {
        let steiner = crate::composite::shift(mass, p - barycenter);
        for (i, row) in inertia.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value += steiner[i][j] + if i == j { own } else { 0. };
            }
        }
    }
    (total, barycenter, inertia)
}

fn constant(value: f64) -> Distribution {
    Distribution::constant(value).expect("finite constant")
}

type Built = (f64, Tensor, Solid);

/// ChRandomShapeCreatorSpheres: diameter 0.02 m and 1000 kg/m³ by default.
#[derive(Clone, Debug)]
pub struct Spheres {
    diameter: Distribution,
    density: Distribution,
}

impl Default for Spheres {
    fn default() -> Self {
        Self {
            diameter: constant(0.02),
            density: constant(1000.),
        }
    }
}

impl Spheres {
    pub fn set_diameter_distribution(&mut self, law: Distribution) {
        self.diameter = law;
    }

    pub fn set_density_distribution(&mut self, law: Distribution) {
        self.density = law;
    }

    fn build(&self, rng: &mut Random) -> Option<Built> {
        let sphere = Sphere::new(0.5 * self.diameter.sample(rng)?)?;
        let mass = sphere.volume() * self.density.sample(rng)?;
        let inertia = diagonal(sphere.gyration() * mass);
        Some((mass, inertia, Solid::Sphere(sphere)))
    }
}

/// ChRandomShapeCreatorBoxes: cubes of 0.01 m and 1000 kg/m³ by default.
#[derive(Clone, Debug)]
pub struct Boxes {
    x_size: Distribution,
    ratio_yz: Distribution,
    ratio_z: Distribution,
    density: Distribution,
}

impl Default for Boxes {
    fn default() -> Self {
        Self {
            x_size: constant(0.01),
            ratio_yz: constant(1.),
            ratio_z: constant(1.),
            density: constant(1000.),
        }
    }
}

impl Boxes {
    /// The X size, meant as the longest one.
    pub fn set_x_size_distribution(&mut self, law: Distribution) {
        self.x_size = law;
    }

    /// Ratio of both the Y and the Z size to the X size. Each axis takes its
    /// own draw.
    pub fn set_size_ratio_yz_distribution(&mut self, law: Distribution) {
        self.ratio_yz = law;
    }

    /// Additional ratio of the Z size.
    pub fn set_size_ratio_z_distribution(&mut self, law: Distribution) {
        self.ratio_z = law;
    }

    pub fn set_density_distribution(&mut self, law: Distribution) {
        self.density = law;
    }

    /// Sizes and density lose their sign, only in this creator.
    fn build(&self, rng: &mut Random) -> Option<Built> {
        let x = self.x_size.sample(rng)?.abs();
        let y = (x * self.ratio_yz.sample(rng)?).abs();
        let z = (x * self.ratio_yz.sample(rng)? * self.ratio_z.sample(rng)?).abs();
        let cuboid = Cuboid::new(Vec3::new(x, y, z))?;
        let mass = cuboid.volume() * self.density.sample(rng)?.abs();
        let inertia =
            diagonal(Vec3::new(y * y + z * z, x * x + z * z, x * x + y * y) * (1. / 12. * mass));
        Some((mass, inertia, Solid::Box(cuboid)))
    }
}

/// ChRandomShapeCreatorCylinders: diameter 0.02 m, twice as long, and
/// 1000 kg/m³ by default. The axis is local Y.
#[derive(Clone, Debug)]
pub struct Cylinders {
    diameter: Distribution,
    length_factor: Distribution,
    density: Distribution,
}

impl Default for Cylinders {
    fn default() -> Self {
        Self {
            diameter: constant(0.02),
            length_factor: constant(2.),
            density: constant(1000.),
        }
    }
}

impl Cylinders {
    pub fn set_diameter_distribution(&mut self, law: Distribution) {
        self.diameter = law;
    }

    /// Ratio of the length to the diameter.
    pub fn set_length_factor_distribution(&mut self, law: Distribution) {
        self.length_factor = law;
    }

    pub fn set_density_distribution(&mut self, law: Distribution) {
        self.density = law;
    }

    fn build(&self, rng: &mut Random) -> Option<Built> {
        let radius = 0.5 * self.diameter.sample(rng)?;
        let height = self.length_factor.sample(rng)? * 2. * radius;
        let cylinder = Cylinder::new(radius, height)?;
        let mass = cylinder.volume() * self.density.sample(rng)?;
        let axial = 0.5 * mass * radius * radius;
        let side = 1. / 12. * mass * (3. * radius * radius + height * height);
        let inertia = diagonal(Vec3::new(side, axial, side));
        Some((mass, inertia, Solid::CylinderY(cylinder)))
    }
}

/// ChRandomShapeCreatorConvexHulls: hulls of random points in the positive
/// octant, stretched to the chord and its ratios. Six points, a chord of
/// 0.01 m and 1000 kg/m³ by default.
#[derive(Clone, Debug)]
pub struct ConvexHulls {
    points: usize,
    chord: Distribution,
    ratio_yz: Distribution,
    ratio_z: Distribution,
    density: Distribution,
}

impl Default for ConvexHulls {
    fn default() -> Self {
        Self {
            points: 6,
            chord: constant(0.01),
            ratio_yz: constant(1.),
            ratio_z: constant(1.),
            density: constant(1000.),
        }
    }
}

impl ConvexHulls {
    /// Vertices drawn for each hull; the hull can keep fewer. Accepts 1 to
    /// [MAX_HULL_POINTS], or returns None without a change.
    pub fn set_npoints(&mut self, points: usize) -> Option<()> {
        (1..=MAX_HULL_POINTS)
            .contains(&points)
            .then(|| self.points = points)
    }

    /// Twice the largest X coordinate of the points before the hull moves to
    /// its barycenter.
    pub fn set_chord_distribution(&mut self, law: Distribution) {
        self.chord = law;
    }

    pub fn set_size_ratio_yz_distribution(&mut self, law: Distribution) {
        self.ratio_yz = law;
    }

    pub fn set_size_ratio_z_distribution(&mut self, law: Distribution) {
        self.ratio_z = law;
    }

    pub fn set_density_distribution(&mut self, law: Distribution) {
        self.density = law;
    }

    fn build(&self, rng: &mut Random) -> Option<Built> {
        let chord = self.chord.sample(rng)?;
        let ratio_yz = self.ratio_yz.sample(rng)?;
        let ratio_z = self.ratio_z.sample(rng)?;
        let mut largest = Vec3::ZERO;
        let mut points = Vec::with_capacity(self.points);
        for _ in 0..self.points {
            let (x, y, z) = (rng.get(), rng.get(), rng.get());
            largest = Vec3::new(largest.x.max(x), largest.y.max(y), largest.z.max(z));
            points.push(Vec3::new(x, y, z));
        }
        for p in &mut points {
            p.x *= 0.5 * chord / largest.x;
            p.y *= ratio_yz * (0.5 * chord / largest.y);
            p.z *= ratio_yz * (0.5 * chord / largest.z) * ratio_z;
        }
        let density = self.density.sample(rng)?;
        let (mesh, solid) = HullPoints::new(points)?.bullet_solid(density)?;
        let vertices = mesh.vertices().iter().map(|&v| v - solid.center).collect();
        let mesh = TriangleMesh::new(vertices, mesh.faces().to_vec()).ok()?;
        Some((solid.mass, solid.inertia, Solid::ConvexHull(mesh)))
    }
}

/// ChRandomShapeCreatorShavings: a row of equal spheres along a twisted
/// line. Diameter 0.02 m, three diameters long, straight, a sphere every
/// half diameter and 1000 kg/m³ by default.
#[derive(Clone, Debug)]
pub struct Shavings {
    spacing_factor: f64,
    diameter: Distribution,
    length_ratio: Distribution,
    twist_u: Distribution,
    twist_v: Distribution,
    density: Distribution,
}

impl Default for Shavings {
    fn default() -> Self {
        Self {
            spacing_factor: 0.5,
            diameter: constant(0.02),
            length_ratio: constant(3.),
            twist_u: constant(0.),
            twist_v: constant(0.),
            density: constant(1000.),
        }
    }
}

impl Shavings {
    /// Largest distance between spheres in diameters. The distance shrinks
    /// to end the row at the drawn length. Returns None, unchanged, unless
    /// the factor is positive and finite.
    pub fn set_spheres_spacing_factor(&mut self, factor: f64) -> Option<()> {
        (factor.is_finite() && factor > 0.).then(|| self.spacing_factor = factor)
    }

    pub fn set_diameter_distribution(&mut self, law: Distribution) {
        self.diameter = law;
    }

    /// Ratio of the whole length to the diameter, at least one.
    pub fn set_length_ratio_distribution(&mut self, law: Distribution) {
        self.length_ratio = law;
    }

    /// Rotation about local Y per metre of the line.
    pub fn set_twist_distribution_u(&mut self, law: Distribution) {
        self.twist_u = law;
    }

    /// Rotation about local X, the direction of the line, per metre.
    pub fn set_twist_distribution_v(&mut self, law: Distribution) {
        self.twist_v = law;
    }

    pub fn set_density_distribution(&mut self, law: Distribution) {
        self.density = law;
    }

    fn build(&self, rng: &mut Random) -> Option<Built> {
        let twist_u = self.twist_u.sample(rng)?;
        let twist_v = self.twist_v.sample(rng)?;
        let diameter = self.diameter.sample(rng)?;
        let ratio = self.length_ratio.sample(rng)?.max(1.);
        let sphere = Sphere::new(0.5 * diameter)?;
        let sweep = diameter * ratio - diameter;
        let intervals = (sweep / (diameter * self.spacing_factor)).ceil();
        // Also refuses a NaN.
        if !(0.0..MAX_SHAVING_SPHERES as f64).contains(&intervals) {
            return None;
        }
        let mut centers = vec![Vec3::ZERO];
        if intervals > 0. {
            let step = sweep / intervals;
            let turn = Quat::from_axis_angle(Vec3::Y, step * twist_u)
                * Quat::from_axis_angle(Vec3::X, step * twist_v);
            let mut frame = Frame::IDENTITY;
            for _ in 0..intervals as usize {
                frame.position += frame.rotation.rotate(Vec3::X * step);
                frame.rotation = frame.rotation * turn;
                centers.push(frame.position);
            }
        }
        let (mass, barycenter, inertia) =
            cluster(&centers, sphere.radius(), self.density.sample(rng)?);
        for p in &mut centers {
            *p -= barycenter;
        }
        let solid = Solid::Spheres {
            radius: sphere.radius(),
            centers,
        };
        Some((mass, inertia, solid))
    }
}

pub use super::shape::FamilyMode;

/// A creator that several mixtures and sources can use, as a C++
/// `shared_ptr`.
pub type Shared = Rc<RefCell<Creator>>;

#[derive(Clone, Debug)]
struct Member {
    creator: Shared,
    probability: f64,
    /// Share that the selection compares, normalized by `setup`.
    target: f64,
    generated: f64,
}

/// ChRandomShapeCreatorFromFamilies: chooses the first family, from a random
/// start, that has not reached its share of the particles or of their mass.
/// A family can be another mixture.
#[derive(Clone, Debug)]
pub struct Families {
    mode: FamilyMode,
    members: Vec<Member>,
    obtained: Vec<f64>,
}

impl Default for Families {
    fn default() -> Self {
        Self {
            mode: FamilyMode::Count,
            members: Vec::new(),
            obtained: Vec::new(),
        }
    }
}

impl Families {
    /// Remove all families. The probability mode stays.
    pub fn reset(&mut self) {
        self.members.clear();
        self.obtained.clear();
    }

    /// Append a family with a finite, nonnegative probability. Call
    /// [Self::setup] after the last one unless they sum to one.
    pub fn add_family(&mut self, creator: Shared, probability: f64) -> Option<()> {
        if !probability.is_finite() || probability < 0. {
            return None;
        }
        self.members.push(Member {
            creator,
            probability,
            target: probability,
            generated: 0.,
        });
        self.obtained.push(0.);
        Some(())
    }

    fn restart(&mut self) {
        self.members.iter_mut().for_each(|m| m.generated = 0.);
        self.obtained.fill(0.);
    }

    /// Normalize the probabilities and restart the balance. Repeated calls
    /// give the same shares. Returns None, unchanged, if the sum is zero or
    /// not finite. An empty mixture stays empty.
    pub fn setup(&mut self) -> Option<()> {
        let sum: f64 = self.members.iter().map(|m| m.probability).sum();
        self.scale(sum, |m| m.probability)
    }

    /// The compiled C++: a repeated call divides the normalized shares by
    /// the sum of the given probabilities once more, so that they no longer
    /// sum to one and families pass their share.
    pub fn setup_compiled(&mut self) -> Option<()> {
        let sum: f64 = self.members.iter().map(|m| m.probability).sum();
        self.scale(sum, |m| m.target)
    }

    fn scale(&mut self, sum: f64, base: fn(&Member) -> f64) -> Option<()> {
        if self.members.is_empty() {
            return Some(());
        }
        let scale = 1. / sum;
        if !scale.is_finite() || scale <= 0. {
            return None;
        }
        for m in &mut self.members {
            m.target = base(m) * scale;
        }
        self.restart();
        Some(())
    }

    /// Measure shares in particles or in mass. Restarts the balance.
    pub fn set_probability_mode(&mut self, mode: FamilyMode) {
        self.mode = mode;
        self.restart();
    }

    pub fn probability_mode(&self) -> FamilyMode {
        self.mode
    }

    /// Shares obtained before the last particle: like the C++ vector, they
    /// are updated at the start of each generation.
    pub fn obtained_percentuals(&self) -> &[f64] {
        &self.obtained
    }

    fn generate(&mut self, rng: &mut Random, pose: Frame) -> Option<Particle> {
        let n = self.members.len();
        if n == 0 {
            return None;
        }
        let total: f64 = self.members.iter().map(|m| m.generated).sum();
        if total > 0. {
            for (share, m) in self.obtained.iter_mut().zip(&self.members) {
                *share = m.generated / total;
            }
        }
        let start = ((n - 1) as f64 * rng.get()) as usize;
        let index = (start..n)
            .chain(0..start)
            .find(|&i| self.obtained[i] < self.members[i].target)
            .unwrap_or(start);
        let member = &mut self.members[index];
        // A mixture that contains itself is refused here.
        let mut particle = member.creator.try_borrow_mut().ok()?.generate(rng, pose)?;
        let amount = match self.mode {
            FamilyMode::Count => 1.,
            FamilyMode::Mass => particle.mass,
        };
        let generated = member.generated + amount;
        if !generated.is_finite() {
            return None;
        }
        member.generated = generated;
        particle.frame = pose;
        Some(particle)
    }
}

/// The creator classes derived from ChRandomShapeCreator.
#[derive(Clone, Debug)]
pub enum Kind {
    Spheres(Spheres),
    Boxes(Boxes),
    Cylinders(Cylinders),
    ConvexHulls(ConvexHulls),
    Shavings(Shavings),
    Families(Families),
}

/// ChRandomShapeCreator::AddBodyCallback: receives the new particle, the
/// pose asked for and the creator, and can edit the particle.
pub type AddBodyCallback = Rc<RefCell<dyn FnMut(&mut Particle, Frame, &Kind)>>;

/// Base class ChRandomShapeCreator around one of the derived classes.
#[derive(Clone)]
pub struct Creator {
    pub kind: Kind,
    collides: bool,
    visible: bool,
    callback: Option<AddBodyCallback>,
}

impl std::fmt::Debug for Creator {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Creator")
            .field("kind", &self.kind)
            .field("collides", &self.collides)
            .field("visible", &self.visible)
            .field("callback", &self.callback.is_some())
            .finish()
    }
}

impl Creator {
    /// Particles collide and are visible until the setters say otherwise.
    pub fn new(kind: Kind) -> Self {
        Self {
            kind,
            collides: true,
            visible: true,
            callback: None,
        }
    }

    pub fn shared(self) -> Shared {
        Rc::new(RefCell::new(self))
    }

    /// No effect on a mixture, whose families have their own flags.
    pub fn set_add_collision_shape(&mut self, on: bool) {
        self.collides = on;
    }

    /// No effect on a mixture, whose families have their own flags.
    pub fn set_add_visualization_asset(&mut self, on: bool) {
        self.visible = on;
    }

    /// Replace the callback that follows each particle; None removes it.
    pub fn register_add_body_callback(&mut self, callback: Option<AddBodyCallback>) {
        self.callback = callback;
    }

    /// RandomGenerate: a particle at `pose` without this creator's callback.
    /// The callbacks of the families of a mixture run. Returns None for a
    /// drawn size, density or mass that is not positive and finite, for a
    /// hull without volume and for an empty mixture; the stream has then
    /// advanced.
    pub fn random_generate(&mut self, rng: &mut Random, pose: Frame) -> Option<Particle> {
        let (mass, inertia, solid) = match &mut self.kind {
            Kind::Spheres(c) => c.build(rng)?,
            Kind::Boxes(c) => c.build(rng)?,
            Kind::Cylinders(c) => c.build(rng)?,
            Kind::ConvexHulls(c) => c.build(rng)?,
            Kind::Shavings(c) => c.build(rng)?,
            Kind::Families(c) => return c.generate(rng, pose),
        };
        let valid = mass > 0.
            && mass.is_finite()
            && (0..3).all(|i| inertia[i][i] > 0. && inertia[i][i].is_finite());
        valid.then_some(Particle {
            frame: pose,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            mass,
            inertia,
            solid,
            collides: self.collides,
            visible: self.visible,
        })
    }

    /// RandomGenerateAndCallbacks.
    pub fn generate(&mut self, rng: &mut Random, pose: Frame) -> Option<Particle> {
        let mut particle = self.random_generate(rng, pose)?;
        if let Some(callback) = &self.callback {
            (callback.try_borrow_mut().ok()?)(&mut particle, pose, &self.kind);
        }
        Some(particle)
    }
}
