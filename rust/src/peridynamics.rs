//! Bond-based and ordinary state-based peridynamics.
//!
//! For solids the initial positions define the stress-free configuration. The reference
//! neighborhood is fixed except for irreversible tensile fractures. Broken
//! bonds keep their indices so clients can track damage across steps.
use crate::{
    math::Vec3,
    neighbors::NeighborGrid,
    physics::contact_material::{CompositeNsc, ContactMaterialNsc, DefaultComposition},
};

mod attributes;
use attributes::MatterKind;
pub use attributes::NodeAttributes;
mod checkpoint;
mod contact;
mod container;
use container::Leak;
pub use container::{Counts, HorizonRule};
mod energy;
mod fill;
pub use fill::{Cloud, Fill, LayeredCloud, Shape, MAX_LAYERS};
mod forces;
mod implicit;
mod linear;
mod liquid;
mod obstacle;
pub use obstacle::Obstacle;
mod materials;
pub use materials::{influence, volume_correction, LinearLimits};
mod springs;
mod step;
mod visual;
pub use visual::{BondGlyphs, BondVisual, Field, NodeGlyphs, NodeVisual, Property, Range, Values};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidInput,
    NumericalFailure,
    /// The projected constraint residual did not reach the requested tolerance.
    NonConvergence,
}

/// Linearly implicit Euler with projected successive over-relaxation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Implicit {
    /// Permanently disable a bond above this relative extension.
    /// This must be at least the material's fracture stretch.
    pub break_stretch: f64,
    /// Absolute projected velocity residual in m/s.
    pub tolerance: f64,
    /// Sweep limit per step, from 1 through 100,000.
    pub max_iterations: usize,
}

/// Spherical collision surfaces for exposed nodes. All radii are in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    pub radius: f64,
    pub material: crate::physics::Nsc,
}

/// One active contact in the last accepted step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Impact {
    pub a: usize,
    pub b: usize,
    /// Unit vector pointing from a to b at the start of the step.
    pub normal: Vec3,
    /// Total normal and friction impulse applied to b (N s).
    pub impulse: Vec3,
    /// Initial overlap in meters, negative for anticipated impacts.
    pub penetration: f64,
}

/// The contact material of one pair of a step: friction, restitution,
/// cohesion (N), damping factor (s) and the normal and tangential
/// compliances (m/N), from ChContactMaterialCompositeNSC.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct PairSurface {
    pub friction: f64,
    pub restitution: f64,
    pub cohesion: f64,
    pub damping: f64,
    pub compliance: f64,
    pub compliance_t: f64,
}

/// Uniform 3D micro-brittle material with Poisson's ratio 1/4.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// Young's modulus (Pa).
    pub young: f64,
    /// Mass per reference volume (kg/m³).
    pub density: f64,
    /// Stiffness-proportional damping (seconds).
    pub damping: f64,
    /// Lose tensile strength when relative extension strictly exceeds this value.
    pub max_stretch: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Node {
    pub position: Vec3,
    pub velocity: Vec3,
    /// Reference volume (m³). Mass is density times volume.
    pub volume: f64,
    pub fixed: bool,
    /// Remains set once a neighboring bond breaks.
    pub boundary: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bond {
    pub a: usize,
    pub b: usize,
    pub rest: f64,
    /// Index of the [Part] (the matter) that holds the bond; 0 in a system
    /// of one law.
    pub material: usize,
    /// True after loss of tensile strength, including after complete breakage.
    pub fractured: bool,
    /// A fully broken bond cannot transmit any force.
    pub broken: bool,
}

/// Cumulative damage after successful steps. Pending changes in [Response]
/// count only once that step succeeds. Times are step-end times in seconds.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Damage {
    /// Bonds still transmitting tension.
    pub intact: usize,
    /// Bonds that lost tensile strength, including completely broken bonds.
    pub fractured: usize,
    /// Bonds that no longer transmit even compression.
    pub broken: usize,
    pub first_fracture_time: Option<f64>,
    pub first_break_time: Option<f64>,
}

/// Neighborhood volumes used to normalize bond stiffness.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Normalization {
    /// Recompute with intact bonds, matching ChMatterPeriBB.
    #[default]
    Intact,
    /// Use the original neighbor volumes even after fracture. An intact
    /// bond then retains its initial stiffness as adjacent bonds fail.
    Reference,
}

/// Mechanical energy in joules. The gravitational datum is the origin.
/// No accumulated work or heat is included.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Energy {
    /// Translational kinetic energy of nodes and moving spheres.
    pub translation: f64,
    /// Rotational kinetic energy of moving spheres.
    pub rotation: f64,
    /// Gravitational energy of nodes and moving spheres.
    pub potential: f64,
    /// Recoverable strain energy in the current bond network.
    pub elastic: f64,
    pub total: f64,
}

/// Identical axial springs joining every pair within the reference horizon.
/// Stiffness (N/m) and damping (N s/m) apply directly to each bond.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Springs {
    /// Mass per unit volume, kg/m³.
    pub density: f64,
    pub stiffness: f64,
    pub damping: f64,
    /// Optional tensile extension limit as a fraction of reference length.
    pub max_stretch: Option<f64>,
}

/// Weakly compressible liquid after ChMatterPeriLiquid, whose header marks
/// it as not ready. By default the forces are a symmetric SPH form: poly6
/// density with the self term, spiky pressure gradient along the unit
/// separation, and a viscous force that pulls neighbor velocities together.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Liquid {
    /// Reference density (kg/m³).
    pub density: f64,
    /// Dynamic viscosity (Pa s).
    pub viscosity: f64,
    /// Pressure change per unit density change (m²/s²).
    pub pressure_stiffness: f64,
    /// Reproduce ChMatterPeriLiquid::ComputeForces as compiled: density
    /// without the self term and with the node's own mass, a pressure
    /// gradient along the unnormalized separation, endpoint forces that
    /// differ when volumes differ, and a viscous force along
    /// `v_a - v_b` on node `a` (the lower index), which separates the
    /// velocities. A node without neighbors has zero volume and no force;
    /// the C++ divides zero by zero when such a node keeps a stale bond.
    pub compiled_quirks: bool,
}

/// Current liquid properties. Reference volumes and particle masses stay fixed.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LiquidState {
    /// Poly6 density (kg/m³).
    pub density: f64,
    /// Gauge pressure (Pa).
    pub pressure: f64,
    /// Mass divided by current density (m³).
    pub volume: f64,
}

const PAIR_LIMIT: usize = if cfg!(target_arch = "wasm32") {
    1_000_000
} else {
    usize::MAX
};

/// Most implicit bonds, each a constraint row of every step: on Wasm a step
/// with this many rows and 900,000 explicit bonds on 100,000 nodes stays
/// below 96 MiB of memory (250,000 rows took 106 MiB).
const IMPLICIT_LIMIT: usize = if cfg!(target_arch = "wasm32") {
    100_000
} else {
    usize::MAX
};

/// Most implicit rows times PSOR sweeps of one step: on Wasm one step then
/// visits at most 1e8 rows (about 8 s; 1,000 sweeps of 250,000 rows took
/// 20 s).
const SWEEP_LIMIT: usize = if cfg!(target_arch = "wasm32") {
    100_000_000
} else {
    usize::MAX
};

/// The law of one matter of a composite system ([Part::matter]). The
/// densities inside the laws are not used: a composite system takes one
/// mass per node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Matter {
    /// ChMatterPeriBB.
    Brittle(Material),
    /// ChMatterPeriLinearElastic, with the influence horizon/rest of the
    /// horizon of the part.
    Linear(LinearElastic),
    /// ChMatterPeriSprings, or ChMatterPeriSpringsBreakable with a stretch
    /// limit.
    Springs(Springs),
    /// ChMatterPeriLiquid: its nodes interact with the nodes of the same
    /// part within the horizon of the part, found anew at every evaluation.
    Liquid(Liquid),
    /// ChMatterPeriBBimplicit: each bond is a compliant constraint of the
    /// linearly implicit step, with the stiffness of [Matter::Brittle] over
    /// the active bonds of the part and the compliance interval dt +
    /// `material.damping` (s); it adds no explicit force. A bond whose
    /// stretch exceeds `material.max_stretch` (max_stretch_fracture) only
    /// pushes from then on, and one beyond `break_stretch`
    /// (max_stretch_break, at least the fracture stretch) is removed. Wasm
    /// limits the bonds of all implicit parts together to 100,000 and the
    /// bonds times the PSOR sweeps ([System::set_solver]) to 1e8.
    Implicit {
        material: Material,
        break_stretch: f64,
    },
}

impl Matter {
    fn valid(&self) -> bool {
        match self {
            Self::Brittle(m) => valid_brittle(m),
            Self::Linear(m) => LinearElastic { density: 1., ..*m }.moduli().is_ok(),
            Self::Springs(m) => valid_springs(m),
            Self::Liquid(m) => valid_liquid(m),
            Self::Implicit {
                material,
                break_stretch,
            } => {
                valid_brittle(material)
                    && break_stretch.is_finite()
                    && *break_stretch >= material.max_stretch
            }
        }
    }
}

/// The horizon (m) of each node, the half size (m) of its broadphase box and
/// the rule for a pair.
struct NodeReach {
    horizons: Vec<f64>,
    half: Vec<f64>,
    rule: HorizonRule,
}

impl NodeReach {
    /// Whether the nodes `a` and `b`, `delta` apart, are bonded.
    fn bonds(&self, a: usize, b: usize, delta: Vec3) -> bool {
        // The boxes of the mean rule always overlap within its distance.
        let reach = self.half[a] + self.half[b];
        delta.norm() <= self.rule.reach(&self.horizons, a, b)
            && (self.rule == HorizonRule::Mean
                || [delta.x, delta.y, delta.z].iter().all(|d| d.abs() <= reach))
    }
}

/// One matter of a composite cloud ([System::new_composite]): its law, the
/// indices of its nodes and the horizon of its nodes.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub matter: Matter,
    pub nodes: Vec<usize>,
    /// Horizon of the nodes of this part in m (`ChNodePeri::SetHorizonRadius`,
    /// as `ChPeridynamics::Fill` sets it from its spacing); `None` takes the
    /// horizon of the system.
    pub horizon: Option<f64>,
}

impl Part {
    /// A ChMatterPeriBB part.
    pub fn brittle(material: Material, nodes: Vec<usize>, horizon: Option<f64>) -> Self {
        Self {
            matter: Matter::Brittle(material),
            nodes,
            horizon,
        }
    }
}

/// Most parts of [System::new_composite].
pub const MAX_PARTS: usize = 64;

#[derive(Debug, Clone, PartialEq)]
enum Law {
    Liquid(Liquid, f64),
    Brittle(Material),
    /// Several ChMatterPeriBB matters, with one mass per node.
    Composite(Vec<Part>, Vec<f64>),
    Linear(LinearLaw),
    Springs(Springs),
}

impl Law {
    /// Reference density in kg/m³; `None` for a composite.
    fn density(&self) -> Option<f64> {
        match self {
            Self::Brittle(m) => Some(m.density),
            Self::Linear(m) => Some(m.density),
            Self::Springs(m) => Some(m.density),
            Self::Liquid(m, _) => Some(m.density),
            Self::Composite(..) => None,
        }
    }
}

fn valid_springs(springs: &Springs) -> bool {
    springs.stiffness.is_finite()
        && springs.stiffness > 0.
        && springs.damping.is_finite()
        && springs.damping >= 0.
        && springs.max_stretch.is_none_or(|v| v.is_finite() && v >= 0.)
}

fn valid_liquid(liquid: &Liquid) -> bool {
    [liquid.viscosity, liquid.pressure_stiffness]
        .iter()
        .all(|x| x.is_finite() && *x >= 0.)
        && liquid.density.is_finite()
        && liquid.density > 0.
}

fn valid_brittle(material: &Material) -> bool {
    material.young.is_finite()
        && material.young > 0.
        && [material.max_stretch, material.damping]
            .iter()
            .all(|x| x.is_finite() && *x >= 0.)
}

/// Isotropic state-based material following ChMatterPeriLinearElastic.
/// Young's modulus is in Pa and density in kg/m³.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearElastic {
    pub young: f64,
    pub density: f64,
    /// Strictly between -1 and 0.5.
    pub poisson: f64,
}

impl LinearElastic {
    /// Convert shear modulus G and Young's modulus E using ν = E/(2G) − 1.
    pub fn from_shear(young: f64, density: f64, shear: f64) -> Result<Self, Error> {
        let law = Self {
            young,
            density,
            poisson: 0.5 * (young / shear) - 1.,
        };
        law.moduli()?;
        Ok(law)
    }

    /// Return the bulk and shear moduli in Pa.
    pub fn moduli(self) -> Result<(f64, f64), Error> {
        if !(self.poisson > -1. && self.poisson < 0.5) {
            return Err(Error::InvalidInput);
        }
        let bulk = self.young / (3. * (1. - 2. * self.poisson));
        let shear = self.young / (2. * (1. + self.poisson));
        if ![self.density, bulk, shear]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
        {
            return Err(Error::InvalidInput);
        }
        Ok((bulk, shear))
    }
}

#[derive(Debug, Clone, PartialEq)]
struct LinearLaw {
    density: f64,
    bulk: f64,
    shear: f64,
    horizon: f64,
    weighted_volume: Vec<f64>,
}

/// One state-based node. Isolated nodes have zero weight and response.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LinearState {
    /// Sum of influence times squared rest length times neighbor volume (m⁵).
    pub weighted_volume: f64,
    /// Dimensionless volumetric strain.
    pub dilatation: f64,
    /// This node's share of recoverable energy in joules.
    pub elastic_energy: f64,
}

/// Snapshot before any pending fracture is applied.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Response {
    /// Internal forces (N), including those on fixed supports.
    pub forces: Vec<Vec3>,
    /// Current liquid properties per particle. Empty for solids.
    pub liquid: Vec<LiquidState>,
    /// State-based nodal values. Empty for other materials.
    pub fields: Vec<LinearState>,
    /// Indices due to lose tensile strength on the next successful step.
    pub fractures: Vec<usize>,
    /// Indices due to lose all strength. Can overlap with fractures.
    pub breaks: Vec<usize>,
    /// Recoverable energy in the current intact family (J).
    pub elastic_energy: f64,
}

#[derive(Debug, Clone, PartialEq)]
struct Motion {
    nodes: Vec<Node>,
    impacts: Vec<Impact>,
    obstacles: Vec<Obstacle>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct System {
    nodes: Vec<Node>,
    bonds: Vec<Bond>,
    law: Law,
    gravity: Vec3,
    time: f64,
    response: Response,
    damage: Damage,
    reference_family: Option<Vec<f64>>,
    implicit: Option<Implicit>,
    contact: Option<Contact>,
    projectile_envelopes: Option<[f64; 2]>,
    fragment_envelopes: Option<[f64; 3]>,
    impacts: Vec<Impact>,
    obstacles: Vec<Obstacle>,
    /// ChMatterPeriSpringsBreakable and the breaking step of
    /// ChMatterPeriBBimplicit as compiled; see [System::set_compiled_quirks].
    compiled_quirks: bool,
    /// The compiled contact; see [System::set_contact_quirks].
    contact_quirks: bool,
    /// Horizon of the nodes outside every part with a horizon, in m.
    horizon: f64,
    /// One contact surface per part and one collision radius per node; see
    /// [System::set_surfaces].
    surfaces: Option<Surfaces>,
    /// One horizon per node; see [System::new_composite_with_horizons].
    horizons: Option<Vec<f64>>,
    /// The limits of each linear elastic part, or none for the defaults.
    linear_limits: Vec<LinearLimits>,
    /// Collision radius of each node in m given with the horizons.
    collision_radii: Option<Vec<f64>>,
    /// [NodeAttributes::volume_size] of each node in m.
    volume_sizes: Vec<f64>,
    /// Velocity change over the last step per second, in m/s².
    accelerations: Vec<Vec3>,
    /// The nodes with a collision model in the last search.
    colliding: Vec<bool>,
    /// The bonds broken by the last step, in increasing order.
    fresh_breaks: Vec<usize>,
    /// The bonds that lost their tensile strength in the last step, those
    /// broken included, in increasing order.
    fresh_fractures: Vec<usize>,
    /// The internal forces (N) that the last step applied.
    applied: Vec<Vec3>,
    /// The nodes removed as compiled; see [System::remove_node].
    leaks: Vec<Leak>,
    /// The rule for the pairs of [System::horizons].
    horizon_rule: HorizonRule,
}

/// The contact surface of each matter (`ChMatterPeri::SetContactMaterial`)
/// and the collision radius of each node (`ChNodePeri::SetCollisionRadius`).
#[derive(Debug, Clone, PartialEq)]
struct Surfaces {
    materials: Vec<ContactMaterialNsc>,
    radii: Vec<f64>,
    /// The first part that holds each node, in part order; `None` for a node
    /// of no part, which has no collision model.
    first: Vec<Option<usize>>,
}

impl System {
    /// Bond every pair within or exactly at the horizon in meters.
    /// Wasm limits the initial cloud to 100,000 nodes and 1,000,000 bonds.
    pub fn new(
        nodes: Vec<Node>,
        material: Material,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        Self::build(nodes, Law::Brittle(material), horizon, gravity, None, None)
    }

    /// Use compliant axial constraints. Fractured bonds can transmit
    /// compression until their stretch exceeds the complete break threshold.
    /// Wasm limits the bonds to 100,000 and the bonds times
    /// `options.max_iterations` to 1e8.
    pub fn new_implicit(
        nodes: Vec<Node>,
        material: Material,
        horizon: f64,
        gravity: Vec3,
        options: Implicit,
    ) -> Result<Self, Error> {
        if !options.break_stretch.is_finite()
            || options.break_stretch < material.max_stretch
            || !options.tolerance.is_finite()
            || options.tolerance <= 0.
            || !(1..=100_000).contains(&options.max_iterations)
        {
            return Err(Error::InvalidInput);
        }
        Self::build(
            nodes,
            Law::Brittle(material),
            horizon,
            gravity,
            Some(options),
            None,
        )
    }

    /// Several matters in one ChPeridynamics: each [Part] bonds the pairs of
    /// its own nodes within or exactly at its horizon (m), [Part::horizon] or
    /// else `horizon`, as ChMatterPeri::AddProximity compares the distance
    /// with the horizon of one node of the pair, so a node shared by two
    /// parts, as at the interface of the layered FillBox
    /// ([Fill::layered_box]), carries the bonds of both, a pair of shared
    /// nodes is bonded once per part, and nodes of different parts meet only
    /// through contact. A liquid part has no bonds: its nodes interact with
    /// the nodes of the same part found within its horizon at every
    /// evaluation, and it may not share nodes (the compiled
    /// ChMatterPeriLiquid overwrites the node volume that the other matters
    /// read). The parts add their forces in part order, as
    /// ChPeridynamics::IntLoadResidual_F calls the ComputeForces of each
    /// matter in AddMatter order; each part computes its own family
    /// volumes, weighted volumes and densities. `masses` holds the mass of
    /// each node in kg (the layered FillBox keeps the full mass on a
    /// half-volume shared node). A node in no part has no bonds. At most
    /// [MAX_PARTS] parts; Wasm also limits the bonds of all parts together
    /// to 1,000,000. [System::set_normalization] is rejected. With a
    /// [Matter::Implicit] part each step is linearly implicit, as Chrono's
    /// EULER_IMPLICIT_LINEARIZED: the forces of the other parts at the start
    /// of the step enter the free motion and the implicit bonds are solved
    /// as constraints by PSOR with the tolerance 1e-12 m/s and 1000 sweeps,
    /// which [System::set_solver] changes.
    pub fn new_composite(
        nodes: Vec<Node>,
        masses: Vec<f64>,
        parts: Vec<Part>,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        Self::composite(nodes, masses, parts, horizon, gravity, None)
    }

    /// The rules of [System::new_composite] for the parts of `n` nodes.
    fn check_parts(n: usize, masses: &[f64], parts: &[Part]) -> Result<(), Error> {
        let mut seen = vec![0u64; n];
        if parts.is_empty()
            || parts.len() > MAX_PARTS
            || masses.len() != n
            || masses.iter().any(|m| !m.is_finite() || *m <= 0.)
        {
            return Err(Error::InvalidInput);
        }
        for (k, part) in parts.iter().enumerate() {
            if !part.matter.valid()
                || part.nodes.len() > n
                || part.horizon.is_some_and(|h| !(h.is_finite() && h > 0.))
            {
                return Err(Error::InvalidInput);
            }
            for &i in &part.nodes {
                match seen.get_mut(i) {
                    Some(bits) if *bits & (1 << k) == 0 => *bits |= 1 << k,
                    _ => return Err(Error::InvalidInput),
                }
            }
        }
        // The compiled liquid overwrites ChNodePeri::volume, which a shared
        // node would carry into the stiffness of the other matters.
        for (k, part) in parts.iter().enumerate() {
            if matches!(part.matter, Matter::Liquid(_))
                && part.nodes.iter().any(|&i| seen[i] != 1 << k)
            {
                return Err(Error::InvalidInput);
            }
        }
        Ok(())
    }

    fn composite(
        nodes: Vec<Node>,
        masses: Vec<f64>,
        parts: Vec<Part>,
        horizon: f64,
        gravity: Vec3,
        horizons: Option<NodeReach>,
    ) -> Result<Self, Error> {
        Self::check_parts(nodes.len(), &masses, &parts)?;
        let implicit = parts
            .iter()
            .any(|p| matches!(p.matter, Matter::Implicit { .. }))
            .then_some(Implicit {
                // Each implicit part carries its own break stretch.
                break_stretch: f64::INFINITY,
                tolerance: 1e-12,
                max_iterations: 1000,
            });
        Self::build(
            nodes,
            Law::Composite(parts, masses),
            horizon,
            gravity,
            implicit,
            horizons,
        )
    }

    /// [System::new_composite] with one horizon per node in m
    /// (ChNodePeri::SetHorizonRadius), in place of [Part::horizon], which
    /// must be `None`, and collision radii of at most half the horizon.
    ///
    /// With [HorizonRule::Mean] a part bonds a pair of its nodes when their
    /// distance is at most the mean of their horizons, and a linear elastic
    /// part weights the bond with this mean, so the order of the nodes does
    /// not matter.
    ///
    /// With [HorizonRule::Compiled], as ChMatterPeri::AddProximity compares
    /// the distance with the horizon of the lower-address node, a part bonds
    /// a pair when their distance is at most the horizon of the node with
    /// the lower index, and when the boxes of half size horizon/2 around the
    /// two nodes overlap (the Bullet broadphase that reports the pair): on
    /// each axis the separation is at most the mean of the two horizons.
    /// [System::new_composite_with_radii] takes larger collision radii. The
    /// index stands for the address, which in the C++ follows the allocator,
    /// so a matter whose nodes have different horizons gets a bond set that
    /// depends on the allocation order; order the nodes by address to
    /// reproduce one run. The C++ tests the boxes in single precision, so a
    /// pair within about 1e-7 of the mean on an axis may differ. A linear
    /// elastic part weights each bond with the horizon of its lower-index
    /// node, as ChMatterPeriLinearElastic reads that of node A.
    ///
    /// A liquid part is rejected. The contact envelope of a node uses its own horizon. The
    /// system horizon is the largest one.
    pub fn new_composite_with_horizons(
        nodes: Vec<Node>,
        masses: Vec<f64>,
        parts: Vec<Part>,
        horizons: Vec<f64>,
        gravity: Vec3,
        rule: HorizonRule,
    ) -> Result<Self, Error> {
        let radii = horizons.iter().map(|h| 0.5 * h).collect();
        Self::new_composite_with_radii(nodes, masses, parts, horizons, radii, gravity, rule)
    }

    /// [System::new_composite_with_horizons] with the collision radius of
    /// each node in m (ChNodePeri::SetCollisionRadius, as ChPeridynamics::Fill
    /// sets it before the bonds exist). ChMatterPeriBase::
    /// ComputeCollisionStateChanges gives a node the Bullet envelope
    /// max(0, horizon/2 - radius), so the broadphase box of a node has the
    /// half size max(radius, horizon/2), and a pair is reported when its
    /// separation on each axis is at most the sum of the two half sizes. The
    /// radii decide only the bonds of [HorizonRule::Compiled] and the
    /// [System::proximities]; the contact takes the radii of
    /// [System::set_surfaces]. Rejected, with no system, for a radius that
    /// is not finite and positive or a wrong count.
    pub fn new_composite_with_radii(
        nodes: Vec<Node>,
        masses: Vec<f64>,
        parts: Vec<Part>,
        horizons: Vec<f64>,
        radii: Vec<f64>,
        gravity: Vec3,
        rule: HorizonRule,
    ) -> Result<Self, Error> {
        if horizons.len() != nodes.len()
            || radii.len() != nodes.len()
            || horizons.iter().any(|h| !(h.is_finite() && *h > 0.))
            || radii.iter().any(|r| !(r.is_finite() && *r > 0.))
            || parts
                .iter()
                .any(|p| p.horizon.is_some() || matches!(p.matter, Matter::Liquid(_)))
        {
            return Err(Error::InvalidInput);
        }
        let horizon = horizons.iter().copied().fold(0., f64::max);
        let half = horizons
            .iter()
            .zip(&radii)
            .map(|(h, r)| r.max(0.5 * h))
            .collect();
        let mut model = Self::composite(
            nodes,
            masses,
            parts,
            horizon,
            gravity,
            Some(NodeReach {
                horizons,
                half,
                rule,
            }),
        )?;
        model.collision_radii = Some(radii);
        Ok(model)
    }

    /// The tolerance (m/s, the absolute projected velocity residual) and the
    /// sweep limit (1 through 100,000) of the PSOR solve of an implicit
    /// system or of a composite system with a [Matter::Implicit] part
    /// (ChSolverPSOR::SetTolerance and SetMaxIterations); on Wasm the
    /// implicit bonds times the sweep limit are at most 1e8. Rejected for any
    /// other system or invalid values, with the state unchanged.
    pub fn set_solver(&mut self, tolerance: f64, max_iterations: usize) -> Result<(), Error> {
        let rows = self.implicit_rows();
        match &mut self.implicit {
            Some(options)
                if tolerance.is_finite()
                    && tolerance > 0.
                    && (1..=100_000).contains(&max_iterations)
                    && rows
                        .saturating_mul(max_iterations)
                        .saturating_sub(SWEEP_LIMIT)
                        == 0 =>
            {
                options.tolerance = tolerance;
                options.max_iterations = max_iterations;
                Ok(())
            }
            _ => Err(Error::InvalidInput),
        }
    }

    /// The implicit bonds, each a constraint row of the PSOR solve.
    fn implicit_rows(&self) -> usize {
        match &self.law {
            _ if self.implicit.is_none() => 0,
            Law::Composite(parts, _) => self
                .bonds
                .iter()
                .filter(|b| matches!(parts[b.material].matter, Matter::Implicit { .. }))
                .count(),
            _ => self.bonds.len(),
        }
    }

    /// Start an explicit state-based solid with a fixed reference
    /// neighborhood. As in Chrono's linear elastic force calculation, the
    /// material has no bond damage or viscous damping.
    pub fn new_linear(
        nodes: Vec<Node>,
        law: LinearElastic,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        let (bulk, shear) = law.moduli()?;
        let linear = LinearLaw {
            density: law.density,
            bulk,
            shear,
            horizon,
            weighted_volume: vec![0.; nodes.len()],
        };
        Self::build(nodes, Law::Linear(linear), horizon, gravity, None, None)
    }

    /// Start an explicit liquid simulation. Neighbor pairs are recomputed
    /// at each step and never appear as persistent bonds.
    pub fn new_liquid(
        nodes: Vec<Node>,
        liquid: Liquid,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        if !valid_liquid(&liquid) {
            return Err(Error::InvalidInput);
        }
        Self::build(
            nodes,
            Law::Liquid(liquid, horizon),
            horizon,
            gravity,
            None,
            None,
        )
    }

    /// Start an explicit spring network. Extension beyond the optional
    /// threshold removes that spring's force immediately. Neighboring
    /// springs continue to act even when they share the same node.
    pub fn new_springs(
        nodes: Vec<Node>,
        springs: Springs,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        if !valid_springs(&springs) {
            return Err(Error::InvalidInput);
        }
        Self::build(nodes, Law::Springs(springs), horizon, gravity, None, None)
    }

    /// Reproduce ChMatterPeriSpringsBreakable::ComputeForces as compiled in
    /// a spring network with a stretch limit: each spring force is divided
    /// by the volume of the node it acts on, although ChNodePeri documents
    /// F_peridyn as a force and ChPeridynamics applies it as one; and a
    /// spring that exceeds the limit adds its force, then sets the whole
    /// force of both endpoints to zero, which also drops the forces that
    /// springs earlier in bond order put there, and in a composite system
    /// the forces of the matters before it in part order. The C++ visits springs in
    /// the order of its hash map, so with several springs per node its
    /// results depend on node addresses. The C++ then erases the broken
    /// spring inside its range loop (ChMatterPeriSprings.cpp:71), which is
    /// undefined behaviour; here the bond stays marked broken.
    ///
    /// The same switch reproduces the step in which a bond of
    /// ChMatterPeriBBimplicit breaks (an implicit system or a
    /// [Matter::Implicit] part): ChMatterPeriBBimplicit::ComputeForces marks
    /// the bond BROKEN, but its constraint row stays in the descriptor with
    /// the push-only box of a fracture until the Setup of the next step erases
    /// it (ChMatterPeriBBimplicit.cpp:109-133), so in that step the broken
    /// bond still resists closure. The header documents a broken bond as one
    /// that transmits no force.
    ///
    /// By default (off) forces are in newtons, a broken spring drops only
    /// its own force and a bond beyond its break stretch has no row from the
    /// step in which it breaks. Rejected, with the system unchanged, for a
    /// system with neither breakable springs (the plain ChMatterPeriSprings
    /// has no limit) nor implicit bonds, or when the forces of the current
    /// state are not finite.
    pub fn set_compiled_quirks(&mut self, on: bool) -> Result<(), Error> {
        let breakable = |law: &Springs| law.max_stretch.is_some();
        let accepted = match &self.law {
            Law::Springs(law) => breakable(law),
            Law::Brittle(_) => self.implicit.is_some(),
            Law::Composite(parts, _) => parts.iter().any(|p| match &p.matter {
                Matter::Springs(law) => breakable(law),
                Matter::Implicit { .. } => true,
                _ => false,
            }),
            _ => false,
        };
        if !accepted {
            return Err(Error::InvalidInput);
        }
        let previous = std::mem::replace(&mut self.compiled_quirks, on);
        match forces::evaluate(self) {
            Ok(response) => {
                self.response = response;
                Ok(())
            }
            Err(error) => {
                self.compiled_quirks = previous;
                Err(error)
            }
        }
    }

    /// ChPeridynamics::ForceToRest: stop every node, keeping its position,
    /// and evaluate the forces anew (damping depends on the velocities).
    /// Obstacles keep their motion. On a numerical failure the state is
    /// unchanged.
    pub fn force_to_rest(&mut self) -> Result<(), Error> {
        let velocities: Vec<Vec3> = self.nodes.iter().map(|n| n.velocity).collect();
        for node in &mut self.nodes {
            node.velocity = Vec3::ZERO;
        }
        match forces::evaluate(self) {
            Ok(response) => {
                self.response = response;
                Ok(())
            }
            Err(error) => {
                for (node, v) in self.nodes.iter_mut().zip(velocities) {
                    node.velocity = v;
                }
                Err(error)
            }
        }
    }

    /// Reference density for the current material in kg/m³; for a
    /// composite system the total node mass over the total node volume.
    pub fn density(&self) -> f64 {
        self.law.density().unwrap_or_else(|| {
            let mass: f64 = (0..self.nodes.len()).map(|i| self.node_mass(i)).sum();
            mass / self.nodes.iter().map(|n| n.volume).sum::<f64>()
        })
    }

    /// Mass of node `i` in kg: the given mass in a composite system, else
    /// density times volume.
    pub fn mass(&self, i: usize) -> Option<f64> {
        (i < self.nodes.len()).then(|| self.node_mass(i))
    }

    fn node_mass(&self, i: usize) -> f64 {
        match &self.law {
            Law::Composite(_, masses) => masses[i],
            law => law.density().unwrap_or(f64::NAN) * self.nodes[i].volume,
        }
    }

    /// Whether a bond of any part that is not completely broken joins nodes
    /// `a < b`. The bonds of each part are sorted by node pair.
    fn joined(&self, a: usize, b: usize) -> bool {
        let mut start = 0;
        while let Some(first) = self.bonds.get(start) {
            let part = first.material;
            let end = start + self.bonds[start..].partition_point(|x| x.material == part);
            let group = &self.bonds[start..end];
            if group
                .binary_search_by_key(&(a, b), |bond| (bond.a, bond.b))
                .is_ok_and(|k| !group[k].broken)
            {
                return true;
            }
            start = end;
        }
        false
    }

    /// The parts of a composite system ([System::new_composite]); empty for
    /// a system of one law.
    pub fn parts(&self) -> &[Part] {
        match &self.law {
            Law::Composite(parts, _) => parts,
            _ => &[],
        }
    }

    fn build(
        mut nodes: Vec<Node>,
        mut law: Law,
        horizon: f64,
        gravity: Vec3,
        implicit: Option<Implicit>,
        horizons: Option<NodeReach>,
    ) -> Result<Self, Error> {
        if let Law::Brittle(material) = &law {
            if !valid_brittle(material) {
                return Err(Error::InvalidInput);
            }
        }
        // A composite has validated masses; its volumes only need to be
        // positive for the stiffness normalization.
        let density = law.density().unwrap_or(1.);
        if nodes.is_empty()
            || (cfg!(target_arch = "wasm32") && nodes.len() > 100_000)
            || !gravity.is_finite()
            || ![density, horizon].iter().all(|x| x.is_finite() && *x > 0.)
        {
            return Err(Error::InvalidInput);
        }
        for n in &mut nodes {
            let mass = n.volume * density;
            if !n.position.is_finite() || !n.velocity.is_finite() || !mass.is_finite() || mass <= 0.
            {
                return Err(Error::InvalidInput);
            }
            if n.fixed {
                n.velocity = Vec3::ZERO;
            }
        }
        let bonds = if matches!(law, Law::Liquid(..)) {
            Vec::new()
        } else {
            Self::reference_bonds(&nodes, &mut law, horizon, horizons.as_ref())?
        };
        let rows = match &law {
            _ if implicit.is_none() => 0,
            Law::Composite(parts, _) => bonds
                .iter()
                .filter(|b| matches!(parts[b.material].matter, Matter::Implicit { .. }))
                .count(),
            _ => bonds.len(),
        };
        let sweeps = implicit.map_or(0, |o| o.max_iterations);
        // Written as differences: off Wasm both limits are usize::MAX.
        if rows.saturating_sub(IMPLICIT_LIMIT) > 0
            || rows.saturating_mul(sweeps).saturating_sub(SWEEP_LIMIT) > 0
        {
            return Err(Error::InvalidInput);
        }
        let mut model = Self::assemble(nodes, bonds, law, gravity, horizon, implicit);
        if let Some(reach) = horizons {
            model.horizons = Some(reach.horizons);
            model.horizon_rule = reach.rule;
        }
        model.colliding = model.initial_colliding();
        model.response = forces::evaluate(&model)?;
        Ok(model)
    }

    /// A system at time zero without contact, whose response is not
    /// evaluated yet.
    fn assemble(
        nodes: Vec<Node>,
        bonds: Vec<Bond>,
        law: Law,
        gravity: Vec3,
        horizon: f64,
        implicit: Option<Implicit>,
    ) -> Self {
        Self {
            implicit,
            law,
            response: Response::default(),
            damage: Damage {
                intact: bonds.len(),
                ..Damage::default()
            },
            reference_family: None,
            contact: None,
            projectile_envelopes: None,
            fragment_envelopes: None,
            impacts: Vec::new(),
            obstacles: Vec::new(),
            compiled_quirks: false,
            contact_quirks: false,
            horizon,
            surfaces: None,
            horizon_rule: HorizonRule::default(),
            horizons: None,
            linear_limits: Vec::new(),
            collision_radii: None,
            volume_sizes: vec![NodeAttributes::default().volume_size; nodes.len()],
            accelerations: vec![Vec3::ZERO; nodes.len()],
            colliding: Vec::new(),
            fresh_breaks: Vec::new(),
            fresh_fractures: Vec::new(),
            applied: vec![Vec3::ZERO; nodes.len()],
            leaks: Vec::new(),
            nodes,
            bonds,
            gravity,
            time: 0.,
        }
    }

    fn reference_bonds(
        nodes: &[Node],
        law: &mut Law,
        horizon: f64,
        horizons: Option<&NodeReach>,
    ) -> Result<Vec<Bond>, Error> {
        let positions: Vec<_> = nodes.iter().map(|n| n.position).collect();
        let mut grid = NeighborGrid::default();
        // A composite searches the largest horizon of its parts.
        let reach = match law {
            Law::Composite(parts, _) => parts
                .iter()
                .filter_map(|p| p.horizon)
                .fold(horizon, f64::max),
            _ => horizon,
        };
        let pairs = grid
            .search(&positions, reach, true, PAIR_LIMIT)
            .ok_or(Error::InvalidInput)?;
        if let Law::Composite(parts, _) = law {
            return Self::composite_bonds(&positions, pairs, parts, horizon, horizons);
        }
        let mut bonds = Vec::with_capacity(pairs.len());
        for &(a, b) in pairs {
            let rest = (positions[b] - positions[a]).norm();
            if rest == 0. {
                return Err(Error::InvalidInput);
            }
            if let Law::Linear(law) = law {
                // The influence horizon/rest cancels one factor of rest.
                // Reference weights stay constant for this undamaged law.
                for (i, j) in [(a, b), (b, a)] {
                    let weight = linear::weight(horizon, rest, nodes[j].volume);
                    law.weighted_volume[i] += weight;
                    if weight <= 0. || !law.weighted_volume[i].is_finite() {
                        return Err(Error::NumericalFailure);
                    }
                }
            }
            bonds.push(Bond {
                a,
                b,
                rest,
                material: 0,
                fractured: false,
                broken: false,
            });
        }
        Ok(bonds)
    }

    /// The bonds of each part in turn, so the bonds of one part are
    /// contiguous and in pair order. A part bonds the pairs of its nodes
    /// within or exactly at its horizon (`horizon` when it has none). The
    /// count is checked before allocating.
    fn composite_bonds(
        positions: &[Vec3],
        pairs: &[(usize, usize)],
        parts: &[Part],
        horizon: f64,
        horizons: Option<&NodeReach>,
    ) -> Result<Vec<Bond>, Error> {
        let mut member = vec![0u64; positions.len()];
        let mut reach = Vec::with_capacity(parts.len());
        for (k, part) in parts.iter().enumerate() {
            if matches!(part.matter, Matter::Liquid(_)) {
                reach.push(f64::NAN);
                continue;
            }
            for &i in &part.nodes {
                member[i] |= 1 << k;
            }
            reach.push(part.horizon.unwrap_or(horizon));
        }
        // The parts that hold both nodes and reach their distance.
        let mut common = Vec::new();
        common
            .try_reserve_exact(pairs.len())
            .map_err(|_| Error::InvalidInput)?;
        for &(a, b) in pairs {
            let delta = positions[b] - positions[a];
            let distance = delta.norm();
            // With node horizons the pair is the same for every part.
            let reached = horizons.map(|h| h.bonds(a, b, delta));
            let mut bits = member[a] & member[b];
            let mut mask = 0u64;
            while bits != 0 {
                let k = bits.trailing_zeros() as usize;
                if reached.unwrap_or(distance <= reach[k]) {
                    mask |= 1 << k;
                }
                bits &= bits - 1;
            }
            common.push(mask);
        }
        let count: usize = common.iter().map(|m| m.count_ones() as usize).sum();
        if count.saturating_sub(PAIR_LIMIT) > 0 {
            return Err(Error::InvalidInput);
        }
        let mut bonds = Vec::new();
        bonds
            .try_reserve_exact(count)
            .map_err(|_| Error::InvalidInput)?;
        for k in 0..parts.len() {
            for (&(a, b), mask) in pairs.iter().zip(&common) {
                if mask & (1 << k) == 0 {
                    continue;
                }
                let rest = (positions[b] - positions[a]).norm();
                if rest == 0. {
                    return Err(Error::InvalidInput);
                }
                bonds.push(Bond {
                    a,
                    b,
                    rest,
                    material: k,
                    fractured: false,
                    broken: false,
                });
            }
        }
        Ok(bonds)
    }

    /// Choose a bond stiffness convention before the first step. Both
    /// conventions agree in the initial undamaged configuration, so the
    /// initial forces and energy are independent of this choice.
    pub fn set_normalization(&mut self, mode: Normalization) -> Result<(), Error> {
        if self.time != 0. || !matches!(self.law, Law::Brittle(_)) {
            return Err(Error::InvalidInput);
        }
        match mode {
            Normalization::Intact => self.reference_family = None,
            Normalization::Reference if self.reference_family.is_none() => {
                self.reference_family = Some(forces::intact_volumes(self)?);
            }
            Normalization::Reference => {}
        }
        Ok(())
    }

    pub fn normalization(&self) -> Normalization {
        if self.reference_family.is_some() {
            Normalization::Reference
        } else {
            Normalization::Intact
        }
    }

    /// Enable contact before the first step. Pass one boundary flag per
    /// node, or an empty slice to retain the flags supplied at construction.
    /// Complete bond breaks expose both endpoints on subsequent steps.
    pub fn set_contact(&mut self, contact: Contact, flags: &[bool]) -> Result<(), Error> {
        if self.time != 0.
            || (!flags.is_empty() && flags.len() != self.nodes.len())
            || contact.radius <= 0.
            || !(2. * contact.radius).is_finite()
            || !contact.material.valid()
        {
            return Err(Error::InvalidInput);
        }
        let previous = self.contact.replace(contact);
        if let Err(error) = self.validate_spheres(&self.obstacles) {
            self.contact = previous;
            return Err(error);
        }
        for (node, &flag) in self.nodes.iter_mut().zip(flags) {
            node.boundary = flag;
        }
        Ok(())
    }

    /// Reproduce the compiled contact of exposed nodes:
    /// ChMatterPeriBase::ComputeCollisionStateChanges gives every boundary
    /// node a collision sphere and nothing excludes two nodes joined by an
    /// intact bond, so a compressed bond also gets a hard contact on top of
    /// the compression it carries; and ChConstraintContactNormal::Project
    /// compares the cohesion of a surface ([System::set_surfaces]), which
    /// ChContactMaterialNSC documents as a force in N, with the impulse of
    /// the step. By default (off) two nodes joined by a bond that is not
    /// completely broken never collide and the impulse bound of the cohesion
    /// is the cohesion times the time step. Rejected, with the system
    /// unchanged, without [System::set_contact] or after the first step.
    pub fn set_contact_quirks(&mut self, on: bool) -> Result<(), Error> {
        if self.contact.is_none() || self.time != 0. {
            return Err(Error::InvalidInput);
        }
        self.contact_quirks = on;
        Ok(())
    }

    /// Give each matter its own contact surface and each node its own
    /// collision radius in m, after [System::set_contact] and before the
    /// first step: `materials` holds one surface per part of a composite
    /// system (`ChMatterPeri::SetContactMaterial`, in part order) or one for
    /// a system of one law, `radii` one radius per node
    /// (`ChNodePeri::SetCollisionRadius`).
    ///
    /// As in ChMatterPeriBase::ComputeCollisionStateChanges, a node takes
    /// the surface of the first part that holds it, a node of no part has no
    /// collision model and never collides, and the Bullet envelope of a node
    /// is max(0, h/2 - r) with its radius r and the horizon h of its first
    /// part ([Part::horizon], else the horizon of the system); this envelope
    /// replaces the node envelopes of [System::set_fragment_envelopes] and
    /// [System::set_projectile_envelopes]. Two nodes collide with the
    /// composite of their surfaces (ChContactMaterialCompositeNSC with the
    /// default strategy, in single precision): the smaller friction,
    /// restitution, cohesion and damping and the sum of the compliances.
    /// [Contact::material] keeps the bounce threshold and the recovery
    /// settings of the system, and remains the surface of the obstacles. A
    /// nonzero compliance makes the normal and tangent rows compliant
    /// (ChContactNSC::ContIntLoadConstraint_C); a nonzero cohesion lets the
    /// normal impulse pull (see [System::set_contact_quirks] for its unit).
    ///
    /// Rejected, with the system unchanged, for a wrong count, an invalid
    /// surface, a radius that is not finite and positive, or a radius or
    /// envelope that the configured Bullet queries cannot read.
    pub fn set_surfaces(
        &mut self,
        materials: Vec<ContactMaterialNsc>,
        radii: Vec<f64>,
    ) -> Result<(), Error> {
        let parts = self.parts().len().max(1);
        if self.contact.is_none()
            || self.time != 0.
            || materials.len() != parts
            || radii.len() != self.nodes.len()
            || materials.iter().any(|m| !m.valid())
            || radii
                .iter()
                .any(|r| !(r.is_finite() && *r > 0. && (2. * r).is_finite()))
        {
            return Err(Error::InvalidInput);
        }
        let first = self.first_parts();
        let previous = self.surfaces.replace(Surfaces {
            materials,
            radii,
            first,
        });
        if let Err(error) = self.validate_spheres(&self.obstacles) {
            self.surfaces = previous;
            return Err(error);
        }
        Ok(())
    }

    /// Collision sphere of node `i`: its radius and Bullet envelope in m, or
    /// `None` for a node without a collision model. `envelope` is the node
    /// envelope configured for the query, replaced by max(0, h/2 - r) once
    /// [System::set_surfaces] is called.
    pub(crate) fn sphere(&self, i: usize, envelope: f64) -> Option<(f64, f64)> {
        let contact = self.contact?;
        match &self.surfaces {
            None => Some((contact.radius, envelope)),
            Some(s) => {
                let k = s.first[i]?;
                let r = s.radii[i];
                let h = self.node_horizon(i, Some(k));
                Some((r, (0.5 * h - r).max(0.)))
            }
        }
    }

    /// Horizon of node `i` in m, whose first part is `first`.
    fn node_horizon(&self, i: usize, first: Option<usize>) -> f64 {
        match &self.horizons {
            Some(h) => h[i],
            None => first
                .and_then(|k| self.parts().get(k)?.horizon)
                .unwrap_or(self.horizon),
        }
    }

    /// The contact material of nodes `a` and `b` (or `a` with an obstacle
    /// when `b` is `None`): the composite of their surfaces, or
    /// [Contact::material] without [System::set_surfaces].
    pub(crate) fn pair_surface(&self, a: usize, b: Option<usize>) -> Result<PairSurface, Error> {
        let contact = self.contact.ok_or(Error::InvalidInput)?;
        let plain = PairSurface {
            friction: contact.material.friction,
            restitution: contact.material.restitution,
            ..PairSurface::default()
        };
        let (Some(s), Some(b)) = (&self.surfaces, b) else {
            return Ok(plain);
        };
        let surface = |i: usize| s.first[i].map(|k| &s.materials[k]);
        let (Some(left), Some(right)) = (surface(a), surface(b)) else {
            return Err(Error::NumericalFailure);
        };
        let c =
            CompositeNsc::new(&DefaultComposition, left, right).ok_or(Error::NumericalFailure)?;
        Ok(PairSurface {
            friction: f64::from(c.static_friction),
            restitution: f64::from(c.restitution),
            cohesion: f64::from(c.cohesion),
            damping: f64::from(c.dampingf),
            compliance: f64::from(c.compliance),
            compliance_t: f64::from(c.compliance_t),
        })
    }

    /// Check every collision sphere of the configured Bullet queries against
    /// `obstacles`.
    fn validate_spheres(&self, obstacles: &[Obstacle]) -> Result<(), Error> {
        let spheres = |envelope: f64| -> Vec<(f64, f64)> {
            (0..self.nodes.len())
                .filter_map(|i| self.sphere(i, envelope))
                .collect()
        };
        if let Some(envelopes) = self.projectile_envelopes {
            obstacle::validate_envelopes(&spheres(envelopes[0]), envelopes, obstacles)?;
        }
        if let Some(envelopes) = self.fragment_envelopes {
            obstacle::validate_fragments(&spheres(envelopes[0]), envelopes, obstacles)?;
        }
        Ok(())
    }

    /// Contacts with a nonzero normal impulse (negative only for a cohesive
    /// surface). Obstacle indices start at the node count.
    pub fn impacts(&self) -> &[Impact] {
        &self.impacts
    }

    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }
    pub fn bonds(&self) -> &[Bond] {
        &self.bonds
    }
    /// Read committed bond counts and onset times without copying the network.
    pub fn damage(&self) -> Damage {
        self.damage
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Inspect forces without changing bond status or advancing the clock.
    pub fn response(&self) -> &Response {
        &self.response
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_setup_preserves_flags_and_is_atomic() {
        let n = Node {
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
            volume: 1.,
            fixed: false,
            boundary: true,
        };
        let m = Material {
            young: 1.,
            density: 1.,
            damping: 0.,
            max_stretch: 1.,
        };
        let mut model = System::new(vec![n], m, 1., Vec3::ZERO).unwrap();
        let contact = Contact {
            radius: 0.5,
            material: Default::default(),
        };
        model.set_contact(contact, &[]).unwrap();
        assert!(model.nodes()[0].boundary);
        let initial = model.clone();
        for radius in [0., -1., f64::MAX, f64::NAN] {
            assert_eq!(
                model.set_contact(Contact { radius, ..contact }, &[false]),
                Err(Error::InvalidInput)
            );
        }
        assert_eq!(
            model.set_contact(contact, &[false, false]),
            Err(Error::InvalidInput)
        );
        assert_eq!(model, initial);
        model.step(0.01, &[]).unwrap();
        assert_eq!(
            model.set_contact(contact, &[false]),
            Err(Error::InvalidInput)
        );
        assert!(model.nodes()[0].boundary);
    }

    #[test]
    fn a_pair_is_joined_while_any_part_keeps_its_bond() {
        let node = |x: f64| Node {
            position: Vec3::X * x,
            velocity: Vec3::ZERO,
            volume: 1.,
            fixed: false,
            boundary: true,
        };
        let m = Material {
            young: 1.,
            density: 1.,
            damping: 0.,
            max_stretch: 1.,
        };
        let parts = vec![
            Part {
                matter: Matter::Brittle(m),
                nodes: vec![0, 1, 2],
                horizon: None,
            },
            Part {
                matter: Matter::Brittle(m),
                nodes: vec![1, 2],
                horizon: None,
            },
        ];
        let nodes = vec![node(0.), node(1.), node(2.)];
        let mut model = System::new_composite(nodes, vec![1.; 3], parts, 1.5, Vec3::ZERO).unwrap();
        // Part 0 bonds 0-1 and 1-2, part 1 bonds 1-2 again: not sorted by pair.
        let pairs: Vec<_> = model
            .bonds()
            .iter()
            .map(|b| (b.a, b.b, b.material))
            .collect();
        assert_eq!(pairs, [(0, 1, 0), (1, 2, 0), (1, 2, 1)]);
        model.bonds[1].broken = true;
        assert!(model.joined(1, 2) && model.joined(0, 1) && !model.joined(0, 2));
        model.bonds[2].broken = true;
        assert!(!model.joined(1, 2));
    }

    #[test]
    fn linear_moduli_from_shear_match_chrono() {
        for (young, shear) in [(120., 48.), (100., 100.), (9., 4.)] {
            let material = LinearElastic::from_shear(young, 1., shear).unwrap();
            let (k, g) = material.moduli().unwrap();
            assert!((k - young * shear / (3. * (3. * shear - young))).abs() < 1e-12);
            assert_eq!(g, shear);
        }
        for shear in [0., -1., 1., f64::NAN, f64::INFINITY] {
            assert_eq!(
                LinearElastic::from_shear(3., 1., shear),
                Err(Error::InvalidInput)
            );
        }
    }

    #[test]
    fn closed_horizon_preserves_face_neighbors_and_rejects_duplicates() {
        let nodes: Vec<_> = (0..8)
            .map(|i| Node {
                position: Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64),
                velocity: Vec3::ZERO,
                volume: 1.,
                fixed: false,
                boundary: false,
            })
            .collect();
        let material = Material {
            young: 1.,
            density: 1.,
            damping: 0.,
            max_stretch: 0.1,
        };
        let model = System::new(nodes.clone(), material, 1., Vec3::ZERO).unwrap();
        assert_eq!(model.bonds().len(), 12);
        assert!(model.bonds().iter().all(|b| b.a < b.b && b.rest == 1.));
        assert_eq!(
            System::new(vec![nodes[0]; 2], material, 1., Vec3::ZERO),
            Err(Error::InvalidInput)
        );
        let points: Vec<_> = nodes.iter().map(|n| n.position).collect();
        let mut grid = NeighborGrid::default();
        assert!(grid.search(&points, 1., true, 11).is_none());
        assert_eq!(grid.search(&points, 1., true, 12).unwrap().len(), 12);
    }
}
