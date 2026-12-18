//! Bond-based and ordinary state-based peridynamics.
//!
//! The initial positions define the stress-free configuration. The reference
//! neighborhood is fixed except for irreversible tensile fractures. Broken
//! bonds keep their indices so clients can track damage across steps.
use crate::{math::Vec3, neighbors::NeighborGrid};

mod contact;
mod energy;
mod fill;
pub use fill::{Cloud, Fill, Shape};
mod forces;
mod implicit;
mod linear;
mod obstacle;
pub use obstacle::Obstacle;
mod step;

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
    /// Initial overlap in meters, zero when just touching.
    pub penetration: f64,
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
    /// True after loss of tensile strength, including after complete breakage.
    pub fractured: bool,
    /// A fully broken bond cannot transmit any force.
    pub broken: bool,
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
    /// State-based nodal values. Empty for bond-based systems.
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
    material: Material,
    gravity: Vec3,
    time: f64,
    response: Response,
    linear: Option<LinearLaw>,
    reference_family: Option<Vec<f64>>,
    implicit: Option<Implicit>,
    contact: Option<Contact>,
    impacts: Vec<Impact>,
    obstacles: Vec<Obstacle>,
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
        Self::build(nodes, material, horizon, gravity, None, None)
    }

    /// Use compliant axial constraints. Fractured bonds can transmit
    /// compression until their stretch exceeds the complete break threshold.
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
        Self::build(nodes, material, horizon, gravity, Some(options), None)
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
        let material = Material {
            young: law.young,
            density: law.density,
            damping: 0.,
            max_stretch: f64::MAX,
        };
        let linear = LinearLaw {
            bulk,
            shear,
            horizon,
            weighted_volume: vec![0.; nodes.len()],
        };
        Self::build(nodes, material, horizon, gravity, None, Some(linear))
    }

    fn build(
        mut nodes: Vec<Node>,
        material: Material,
        horizon: f64,
        gravity: Vec3,
        implicit: Option<Implicit>,
        mut linear: Option<LinearLaw>,
    ) -> Result<Self, Error> {
        if nodes.is_empty()
            || (cfg!(target_arch = "wasm32") && nodes.len() > 100_000)
            || !gravity.is_finite()
            || ![material.young, material.density, horizon]
                .iter()
                .all(|x| x.is_finite() && *x > 0.)
            || ![material.max_stretch, material.damping]
                .iter()
                .all(|x| x.is_finite() && *x >= 0.)
        {
            return Err(Error::InvalidInput);
        }
        for n in &mut nodes {
            let mass = n.volume * material.density;
            if !n.position.is_finite() || !n.velocity.is_finite() || !mass.is_finite() || mass <= 0.
            {
                return Err(Error::InvalidInput);
            }
            if n.fixed {
                n.velocity = Vec3::ZERO;
            }
        }
        let positions: Vec<_> = nodes.iter().map(|n| n.position).collect();
        let limit = if cfg!(target_arch = "wasm32") {
            1_000_000
        } else {
            usize::MAX
        };
        let mut grid = NeighborGrid::default();
        let pairs = grid
            .search(&positions, horizon, true, limit)
            .ok_or(Error::InvalidInput)?;
        let mut bonds = Vec::with_capacity(pairs.len());
        for &(a, b) in pairs {
            let rest = (positions[b] - positions[a]).norm();
            if rest == 0. {
                return Err(Error::InvalidInput);
            }
            if let Some(law) = &mut linear {
                // The influence horizon/rest cancels one factor of rest.
                // Reference weights stay constant for this undamaged law.
                for (i, j) in [(a, b), (b, a)] {
                    let weight = horizon * rest * nodes[j].volume;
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
                fractured: false,
                broken: false,
            });
        }
        let mut model = Self {
            implicit,
            linear,
            response: Response::default(),
            reference_family: None,
            contact: None,
            impacts: Vec::new(),
            obstacles: Vec::new(),
            nodes,
            bonds,
            material,
            gravity,
            time: 0.,
        };
        model.response = forces::evaluate(&model)?;
        Ok(model)
    }

    /// Choose a bond stiffness convention before the first step. Both
    /// conventions agree in the initial undamaged configuration, so the
    /// initial forces and energy are independent of this choice.
    pub fn set_normalization(&mut self, mode: Normalization) -> Result<(), Error> {
        if self.time != 0. || self.linear.is_some() {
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
        for (node, &flag) in self.nodes.iter_mut().zip(flags) {
            node.boundary = flag;
        }
        self.contact = Some(contact);
        Ok(())
    }

    /// Contacts with a positive normal impulse. Obstacle indices start at the node count.
    pub fn impacts(&self) -> &[Impact] {
        &self.impacts
    }

    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }
    pub fn bonds(&self) -> &[Bond] {
        &self.bonds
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
