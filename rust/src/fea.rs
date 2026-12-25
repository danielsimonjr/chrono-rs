//! Three-dimensional trusses and linear tetrahedra, following src/chrono/fea/ChElementBar.cpp.
//! Bars carry axial tension and compression with stiffness-proportional damping.
//! All quantities use SI units. No bending stiffness or rotational DOFs are present.

use crate::{math::Vec3, tetra::Rayleigh};

pub mod builder;
pub mod contact;
pub mod corotation;
mod edge;
pub mod element_traits;
pub mod elements;
pub mod export;
pub(crate) mod jacobian;
pub mod lu;
pub mod node_load;
pub mod polar;
mod projection;
pub mod rotutils;
pub mod sections;
pub mod step;
#[cfg(target_arch = "wasm32")]
pub(crate) use projection::sum_triangle_reactions;
pub use projection::{
    triangle_reactions, BulletHistory, ContactSettings, CoupledContacts, EdgeContact, EdgePair,
    FaceContact, MixedContacts, MultipleContacts, NodeFace, NodePlane, NodeTriangle, PlaneContact,
    Projection, RigidContact, RigidHistory, RigidMesh, RigidPairContact, RigidTriangle,
    RigidTriangleHistory, StackContacts, SurfaceCompliance, SurfaceMaterial, SurfaceResistance,
    SweptEdgeContact, SweptMixedContacts, TriangleContact, TriangleImpact,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidNode,
    InvalidMass,
    InvalidBar,
    InvalidTetra,
    InvalidStep,
    InvalidProjection,
    MasslessNode,
    DegenerateBar,
    NonFinite,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidNode => "unknown or incompatible node",
            Self::InvalidMass => "point mass must be finite and nonnegative",
            Self::InvalidTetra => "unknown or invalid solid element",
            Self::InvalidBar => "unknown bar or invalid bar properties",
            Self::InvalidProjection => "invalid node link, contact surface or projection settings",
            Self::InvalidStep => "time must advance by a finite positive amount",
            Self::MasslessNode => "a free node requires positive total mass",
            Self::DegenerateBar => "coincident endpoints have no axial direction",
            Self::NonFinite => "non-finite mesh state or load",
        })
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub reference: Vec3,
    pub position: Vec3,
    pub velocity: Vec3,
    /// Persistent external force, excluding gravity.
    pub load: Vec3,
    pub fixed: bool,
    /// Point mass plus lumped contributions from attached bars and tetrahedra.
    pub mass: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct BarState {
    pub length: f64,
    pub rest_length: f64,
    /// Positive in tension, including the viscous force.
    pub force: f64,
    pub strain: f64,
    /// Elastic stress, excluding damping.
    pub stress: f64,
    pub mass: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Bar {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) rest: f64,
    // Relax changes the force reference, while diagnostics use the setup length.
    pub(crate) force_rest: f64,
    pub(crate) mass: f64,
    pub(crate) young: f64,
    pub(crate) stiffness: f64,
    pub(crate) damping: f64,
    area: f64,
    density: f64,
    rayleigh: f64,
}

/// The inputs of a `ChElementBar`: its nodes and its constants.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BarProperties {
    /// Node IDs A and B.
    pub nodes: [usize; 2],
    /// `GetArea`, in m².
    pub area: f64,
    /// `GetDensity`, in kg/m³.
    pub density: f64,
    /// `GetYoungModulus`, in Pa.
    pub young: f64,
    /// `GetRayleighDamping`: the stiffness-proportional coefficient, in s.
    pub rayleigh_damping: f64,
}

impl BarProperties {
    /// `GetNode(n)`: the ID of node `n` (0 or 1); `None` beyond.
    pub fn node(&self, n: usize) -> Option<usize> {
        self.nodes.get(n).copied()
    }
}

// Match ChVector3::Length for bar extensions and contact distances. Retain
// the scaled norm when squaring components would lose the exponent range.
pub(crate) fn chrono_length(delta: Vec3) -> f64 {
    let squared = delta.norm_squared();
    if squared.is_normal() {
        squared.sqrt()
    } else {
        delta.norm()
    }
}

// ChVector3 normalizes with a single reciprocal for ordinary lengths.
fn direction(delta: Vec3, length: f64) -> Vec3 {
    if length.is_normal() {
        delta * length.recip()
    } else {
        delta / length
    }
}

impl Bar {
    /// `ChElementBar::SetupInitial` between the nodes `ids` at the reference distance `rest` (m).
    pub(crate) fn new(
        [a, b]: [usize; 2],
        rest: f64,
        area: f64,
        density: f64,
        young: f64,
        damping: f64,
    ) -> Result<Self, Error> {
        let mass = rest * area * density;
        let stiffness = area * young / rest;
        let viscous = stiffness * damping;
        if [area, density, young, stiffness, mass * 0.5]
            .iter()
            .any(|&x| x <= 0.0 || !x.is_finite())
            || damping < 0.0
            || !viscous.is_finite()
        {
            return Err(Error::InvalidBar);
        }
        Ok(Self {
            a,
            b,
            rest,
            force_rest: rest,
            mass,
            young,
            stiffness,
            damping: viscous,
            area,
            density,
            rayleigh: damping,
        })
    }

    /// `ChElementBar::ComputeKRMmatricesGlobal` at the positions of `nodes`.
    pub(crate) fn krm(
        &self,
        nodes: &[Node],
        k: f64,
        r: f64,
        m: f64,
    ) -> Result<[[f64; 6]; 6], Error> {
        let (axis, state) = self.evaluate(nodes)?;
        let dir = [axis.x, axis.y, axis.z];
        let axial = k * self.stiffness + r * self.damping;
        let transverse = k * self.stiffness * (state.length - self.force_rest) / state.length;
        let mut h = [[0.0; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                let v = dir[i] * dir[j];
                let diagonal = if i == j { 1.0 } else { 0.0 };
                let term = axial * v + transverse * (diagonal - v);
                let combined = term + m * (self.mass * 0.5) * diagonal;
                if !combined.is_finite() {
                    return Err(Error::NonFinite);
                }
                h[i][j] = combined;
                h[i + 3][j + 3] = combined;
                h[i + 3][j] = -term;
                h[i][j + 3] = -term;
            }
        }
        Ok(h)
    }

    pub(crate) fn evaluate(&self, nodes: &[Node]) -> Result<(Vec3, BarState), Error> {
        let a = &nodes[self.a];
        let b = &nodes[self.b];
        let delta = b.position - a.position;
        let length = chrono_length(delta);
        if length == 0.0 {
            return Err(Error::DegenerateBar);
        }
        let axis = direction(delta, length);
        let speed = axis.dot(b.velocity - a.velocity);
        let extension = length - self.force_rest;
        let strain = (length - self.rest) / self.rest;
        let stress = self.young * strain;
        let force = self.stiffness * extension + self.damping * speed;
        if !force.is_finite() || !stress.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((
            axis,
            BarState {
                length,
                rest_length: self.rest,
                force,
                strain,
                stress,
                mass: self.mass,
            },
        ))
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Solid {
    pub ids: [usize; 4],
    pub element: crate::tetra::Tetra,
    pub damping: Rayleigh,
}

impl Solid {
    pub(crate) fn damping_forces(
        &self,
        nodes: &[Node],
        corotated: bool,
        fixed_only: bool,
    ) -> Result<[Vec3; 4], Error> {
        let velocities = self.ids.map(|i| {
            if fixed_only && !nodes[i].fixed {
                Vec3::ZERO
            } else {
                nodes[i].velocity
            }
        });
        if corotated {
            return self
                .element
                .rayleigh_tangent(
                    self.ids.map(|i| nodes[i].position),
                    velocities,
                    self.damping,
                    0.,
                    0.,
                )
                .map(|(forces, _)| forces)
                .map_err(|_| Error::InvalidTetra);
        }
        let mut forces = velocities.map(|v| v * (-self.element.nodal_mass() * self.damping.alpha));
        if self.damping.beta != 0. {
            for (force, restoring) in forces
                .iter_mut()
                .zip(self.element.internal_forces(velocities))
            {
                *force += restoring * self.damping.beta;
            }
        }
        if !forces.iter().all(|f| f.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok(forces)
    }

    fn corotated(&self, nodes: &[Node]) -> Result<crate::tetra::Corotated, Error> {
        let positions = self.ids.map(|i| nodes[i].position);
        let references = self.ids.map(|i| nodes[i].reference);
        self.element
            .corotated_with_reference(positions, references)
            .map_err(|_| Error::InvalidTetra)
    }

    pub fn displacement(&self, nodes: &[Node]) -> [Vec3; 4] {
        self.ids.map(|i| nodes[i].position - nodes[i].reference)
    }
}

/// Explicit force integration for a structural mesh with lumped nodal masses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ExplicitMethod {
    /// Update position using the new velocity (the default for [Mesh::step]).
    #[default]
    SemiImplicit,
    /// Forward Euler using the incoming velocity.
    Euler,
    /// Two-stage explicit trapezoidal rule.
    Heun,
    /// Classical four-stage Runge–Kutta.
    RungeKutta,
}

// Keep both contributions independent. Subtracting a large point mass
// from the rounded total can erase the entire element contribution.
#[derive(Clone, Copy, Debug)]
struct MassParts {
    point: f64,
    elements: f64,
    // Accumulate separately so a large bar cannot erase a small solid.
    solids: f64,
}

impl MassParts {
    fn gravity_mass(self, automatic: Option<bool>) -> f64 {
        match automatic {
            None => self.point + self.elements,
            Some(true) => self.point + self.solids,
            Some(false) => 0.,
        }
    }

    fn total(self) -> Result<f64, Error> {
        let total = self.point + self.elements;
        total.is_finite().then_some(total).ok_or(Error::NonFinite)
    }
}

/// A structural mesh, `ChMesh`. Gravity follows `ChMesh::SetAutomaticGravity(true)`, the C++ default: point masses and
/// tetrahedra get weight, bars get none (`ChElementBar` is no `ChLoadableUVW`, so its gravity force is zero).
/// [`Mesh::use_lumped_gravity`] selects a lumped model in which every lumped mass, bars included, gets weight.
#[derive(Clone, Debug)]
pub struct Mesh {
    pub gravity: Vec3,
    pub(crate) nodes: Vec<Node>,
    masses: Vec<MassParts>,
    pub(crate) solids: Vec<Solid>,
    pub(crate) bars: Vec<Bar>,
    pub(crate) time: f64,
    corotated: bool,
    automatic_gravity: Option<bool>,
    forces: Vec<Vec3>,
    next: Vec<Node>,
    weighted: Vec<(Vec3, Vec3)>,
}

impl Default for Mesh {
    fn default() -> Self {
        Self {
            gravity: Vec3::ZERO,
            nodes: Vec::new(),
            masses: Vec::new(),
            solids: Vec::new(),
            bars: Vec::new(),
            time: 0.,
            corotated: false,
            automatic_gravity: Some(true),
            forces: Vec::new(),
            next: Vec::new(),
            weighted: Vec::new(),
        }
    }
}

impl Mesh {
    /// An empty mesh with the gravitational acceleration `gravity` in m/s² and ChMesh automatic gravity.
    pub fn new(gravity: Vec3) -> Self {
        Self {
            gravity,
            ..Self::default()
        }
    }

    /// Select ChMesh automatic gravity. When enabled, point masses and
    /// tetrahedra contribute weight. Bar mass contributes only inertia.
    /// Disabling this leaves gravity on coupled rigid bodies unchanged.
    pub fn set_automatic_gravity(&mut self, enabled: bool) {
        self.automatic_gravity = Some(enabled);
    }

    /// Apply gravity to all lumped mass, bars included. ChMesh has no such mode; the default is
    /// `set_automatic_gravity(true)`.
    pub fn use_lumped_gravity(&mut self) {
        self.automatic_gravity = None;
    }

    /// The ChMesh setting (`Some(true)` by default), or None for the lumped gravity model.
    pub fn automatic_gravity(&self) -> Option<bool> {
        self.automatic_gravity
    }

    pub(crate) fn gravity_force(&self, id: usize) -> Vec3 {
        self.gravity * self.masses[id].gravity_mass(self.automatic_gravity)
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn node(&self, id: usize) -> Option<&Node> {
        self.nodes.get(id)
    }

    pub fn add_node(&mut self, position: Vec3, fixed: bool) -> Result<usize, Error> {
        self.add_node_with_mass(position, fixed, 0.)
    }

    /// Create an XYZ node with a concentrated mass in kilograms.
    /// Attached elements add their lumped contributions to this mass.
    /// A free node needs positive total mass before advancing the mesh.
    pub fn add_node_with_mass(
        &mut self,
        position: Vec3,
        fixed: bool,
        mass: f64,
    ) -> Result<usize, Error> {
        if !mass.is_finite() || mass < 0. {
            return Err(Error::InvalidMass);
        }
        if !position.is_finite() {
            return Err(Error::NonFinite);
        }
        let id = self.nodes.len();
        self.masses.push(MassParts {
            point: mass,
            elements: 0.,
            solids: 0.,
        });
        self.nodes.push(Node {
            reference: position,
            position,
            fixed,
            velocity: Vec3::ZERO,
            load: Vec3::ZERO,
            mass,
        });
        Ok(id)
    }

    /// Concentrated mass in kg, excluding the contributions of attached elements.
    pub fn point_mass(&self, id: usize) -> Option<f64> {
        self.masses.get(id).map(|m| m.point)
    }

    /// Replace the point mass without changing velocity, loads or element mass.
    /// A zero total is allowed during assembly, but a free node needs positive
    /// total mass before the next step.
    pub fn set_point_mass(&mut self, id: usize, mass: f64) -> Result<(), Error> {
        let parts = self.masses.get_mut(id).ok_or(Error::InvalidNode)?;
        if !mass.is_finite() || mass < 0. {
            return Err(Error::InvalidMass);
        }
        let next = MassParts {
            point: mass,
            ..*parts
        };
        self.nodes[id].mass = next.total()?;
        *parts = next;
        Ok(())
    }

    // Element validation guarantees distinct endpoints. Check every total
    // before committing any of them so a failed assembly leaves no residue.
    fn add_element_mass<const N: usize>(
        &mut self,
        ids: [usize; N],
        share: f64,
        contributes_weight: bool,
    ) -> Result<(), Error> {
        let mut updated = ids.map(|id| self.masses[id]);
        for parts in &mut updated {
            parts.elements += share;
            if contributes_weight {
                parts.solids += share;
            }
            parts.total()?;
        }
        for (id, parts) in ids.into_iter().zip(updated) {
            self.masses[id] = parts;
            self.nodes[id].mass = parts.point + parts.elements;
        }
        Ok(())
    }

    /// Add a bar in the reference configuration. The Rayleigh damping
    /// coefficient is in seconds, giving axial damping of damping * E * A / L.
    pub fn add_bar(
        &mut self,
        a: usize,
        b: usize,
        area: f64,
        density: f64,
        young: f64,
        damping: f64,
    ) -> Result<usize, Error> {
        let na = self.node(a).ok_or(Error::InvalidNode)?;
        let nb = self.node(b).ok_or(Error::InvalidNode)?;
        let rest = chrono_length(nb.reference - na.reference);
        if rest == 0.0 {
            return Err(Error::DegenerateBar);
        }
        let bar = Bar::new([a, b], rest, area, density, young, damping)?;
        let mass = bar.mass;
        bar.evaluate(&self.nodes)?;
        self.add_element_mass([a, b], mass * 0.5, false)?;
        let id = self.bars.len();
        self.bars.push(bar);
        Ok(id)
    }

    /// Add a four-node linear solid. Element IDs are independent of bar IDs.
    pub fn add_tetra(
        &mut self,
        ids: [usize; 4],
        density: f64,
        young: f64,
        poisson: f64,
    ) -> Result<usize, Error> {
        if ids.iter().any(|&i| i >= self.nodes.len()) {
            return Err(Error::InvalidNode);
        }
        let element = crate::tetra::Tetra::new(
            ids.map(|i| self.nodes[i].reference),
            density,
            young,
            poisson,
        )
        .map_err(|_| Error::InvalidTetra)?;
        self.add_element_mass(ids, element.nodal_mass(), true)?;
        let id = self.solids.len();
        self.solids.push(Solid {
            ids,
            element,
            damping: Rayleigh::default(),
        });
        Ok(id)
    }

    /// Small-strain Cauchy stress, ordered xx, yy, zz, xy, yz, xz.
    pub fn tetra_stress(&self, id: usize) -> Result<[f64; 6], Error> {
        let s = self.solids.get(id).ok_or(Error::InvalidTetra)?;
        let stress = s.element.stress(s.displacement(&self.nodes));
        if stress.iter().all(|v| v.is_finite()) {
            Ok(stress)
        } else {
            Err(Error::NonFinite)
        }
    }

    /// Evaluate elastic strain and stress in the rotating frame and forces in world space.
    /// Uses live nodal references after relaxation and the original setup gradients.
    pub fn tetra_corotated(&self, id: usize) -> Result<crate::tetra::Corotated, Error> {
        self.solids
            .get(id)
            .ok_or(Error::InvalidTetra)?
            .corotated(&self.nodes)
    }

    /// Set mass and stiffness proportional damping on one tetrahedron.
    pub fn set_tetra_damping(&mut self, id: usize, damping: Rayleigh) -> Result<(), Error> {
        damping.validate().map_err(|_| Error::InvalidTetra)?;
        self.solids.get_mut(id).ok_or(Error::InvalidTetra)?.damping = damping;
        Ok(())
    }

    /// World-space damping forces in input node order, excluding elastic forces.
    pub fn tetra_damping_forces(&self, id: usize) -> Result<[Vec3; 4], Error> {
        self.solids
            .get(id)
            .ok_or(Error::InvalidTetra)?
            .damping_forces(&self.nodes, self.corotated, false)
    }

    /// Select corotated tetrahedral forces for dynamic steps.
    /// Linearized implicit steps freeze the rotation. Static methods select their own force law.
    pub fn set_corotated(&mut self, enabled: bool) {
        self.corotated = enabled;
    }

    /// Whether dynamic steps use corotated solids. Defaults to false.
    pub fn corotated(&self) -> bool {
        self.corotated
    }

    /// Stop and pin a node at its current position, or release it.
    /// Pinning a moving node clears its velocity, equivalent to calling
    /// Chrono SetPosDt with zero before SetFixed. Loads and masses persist.
    /// Releasing a node preserves its stored velocity.
    pub fn set_fixed(&mut self, id: usize, fixed: bool) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidNode)?;
        if fixed {
            node.velocity = Vec3::ZERO;
        }
        node.fixed = fixed;
        Ok(())
    }

    /// Match ChNodeFEAxyz::SetFixed by changing only the solver flag.
    /// While fixed, the position stays constant even with a nonzero
    /// stored velocity. Damping still uses that velocity.
    pub fn set_fixed_preserving_velocity(&mut self, id: usize, fixed: bool) -> Result<(), Error> {
        self.nodes.get_mut(id).ok_or(Error::InvalidNode)?.fixed = fixed;
        Ok(())
    }

    /// Clear all nodal velocities, including speeds retained while fixed.
    /// Positions, reference geometry, persistent loads and time are unchanged.
    pub fn force_to_rest(&mut self) {
        for node in &mut self.nodes {
            node.velocity = Vec3::ZERO;
        }
    }

    /// Adopt the current positions as nodal references and stop the mesh.
    /// Like ChMesh::Relax, this preserves the original element masses,
    /// stiffness matrices and bar lengths used for strain reporting.
    pub fn relax(&mut self) -> Result<(), Error> {
        // Validate first so a degenerate solid cannot partially reset a mesh.
        for solid in &self.solids {
            let positions = solid.ids.map(|id| self.nodes[id].position);
            crate::tetra::shape_gradients(positions).ok_or(Error::InvalidTetra)?;
        }
        // The accepted state already has finite, nonzero bar lengths.
        for bar in &mut self.bars {
            bar.force_rest = chrono_length(self.nodes[bar.b].position - self.nodes[bar.a].position);
        }
        for node in &mut self.nodes {
            node.reference = node.position;
        }
        self.force_to_rest();
        Ok(())
    }

    /// Move a free or fixed node in world coordinates without changing its
    /// reference position, velocity, load or mass.
    pub fn set_position(&mut self, id: usize, position: Vec3) -> Result<(), Error> {
        self.set_positions(&[(id, position)])
    }

    /// Apply a batch of distinct node positions atomically. Only the final
    /// configuration is checked, so connected nodes can be moved together.
    pub fn set_positions(&mut self, edits: &[(usize, Vec3)]) -> Result<(), Error> {
        if edits.is_empty() {
            return Ok(());
        }
        if edits.len() > self.nodes.len() {
            return Err(Error::InvalidNode);
        }
        self.next.clone_from(&self.nodes);
        let mut changed = vec![false; self.nodes.len()];
        for &(id, position) in edits {
            let node = self.next.get_mut(id).ok_or(Error::InvalidNode)?;
            if changed[id] {
                return Err(Error::InvalidNode);
            }
            if !position.is_finite() || !(position - node.reference).is_finite() {
                return Err(Error::NonFinite);
            }
            node.position = position;
            changed[id] = true;
        }
        for bar in &self.bars {
            if changed[bar.a] || changed[bar.b] {
                bar.evaluate(&self.next)?;
            }
        }
        for solid in &self.solids {
            if solid.ids.iter().any(|&id| changed[id]) {
                let displacement = solid.displacement(&self.next);
                if !solid
                    .element
                    .stress(displacement)
                    .iter()
                    .all(|v| v.is_finite())
                    || !solid
                        .element
                        .internal_forces(displacement)
                        .iter()
                        .all(|v| v.is_finite())
                {
                    return Err(Error::NonFinite);
                }
            }
        }
        std::mem::swap(&mut self.nodes, &mut self.next);
        Ok(())
    }

    /// Set the current world velocity in m/s without advancing time.
    /// The new velocity enters damping and contact calculations immediately.
    /// Fixed nodes accept only zero velocity.
    pub fn set_velocity(&mut self, id: usize, velocity: Vec3) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidNode)?;
        if !velocity.is_finite() {
            return Err(Error::NonFinite);
        }
        if node.fixed && velocity != Vec3::ZERO {
            return Err(Error::InvalidNode);
        }
        node.velocity = velocity;
        Ok(())
    }

    pub fn set_load(&mut self, id: usize, load: Vec3) -> Result<(), Error> {
        if !load.is_finite() {
            return Err(Error::NonFinite);
        }
        self.nodes.get_mut(id).ok_or(Error::InvalidNode)?.load = load;
        Ok(())
    }

    pub fn bar_state(&self, id: usize) -> Result<BarState, Error> {
        let bar = self.bars.get(id).ok_or(Error::InvalidBar)?;
        Ok(bar.evaluate(&self.nodes)?.1)
    }

    /// The nodes and constants of a bar (`ChElementBar` getters).
    pub fn bar_properties(&self, id: usize) -> Result<BarProperties, Error> {
        let bar = self.bars.get(id).ok_or(Error::InvalidBar)?;
        Ok(BarProperties {
            nodes: [bar.a, bar.b],
            area: bar.area,
            density: bar.density,
            young: bar.young,
            rayleigh_damping: bar.rayleigh,
        })
    }

    /// Internal forces on nodes A and B of a bar, `ChElementBar::ComputeInternalForces`:
    /// the axial force along the unit vector from A to B, positive in tension.
    pub fn bar_forces(&self, id: usize) -> Result<[Vec3; 2], Error> {
        let bar = self.bars.get(id).ok_or(Error::InvalidBar)?;
        let (axis, state) = bar.evaluate(&self.nodes)?;
        Ok([axis * state.force, -axis * state.force])
    }

    /// Element matrix k*K + r*R + m*M in global XYZ order for A then B.
    /// Includes geometric stiffness from the elastic axial force.
    pub fn krm(&self, id: usize, k: f64, r: f64, m: f64) -> Result<[[f64; 6]; 6], Error> {
        let bar = self.bars.get(id).ok_or(Error::InvalidBar)?;
        bar.krm(&self.nodes, k, r, m)
    }

    /// Semi-implicit Euler with explicit internal forces. Resolve the shortest
    /// axial period and damping time scale with small steps. No state is
    /// committed on failure.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_with(dt, ExplicitMethod::SemiImplicit)
    }

    // Evaluate the current trial state. The accepted nodes remain untouched.
    fn stage_forces(&mut self) -> Result<(), Error> {
        self.forces.clear();
        self.forces.extend(self.next.iter().map(|n| n.load));
        for bar in &self.bars {
            let (axis, state) = bar.evaluate(&self.next)?;
            let internal = axis * state.force;
            self.forces[bar.a] += internal;
            self.forces[bar.b] -= internal;
        }
        for solid in &self.solids {
            let mut forces = if self.corotated {
                solid.corotated(&self.next)?.forces
            } else {
                solid
                    .element
                    .internal_forces(solid.displacement(&self.next))
            };
            if solid.damping != Rayleigh::default() {
                let damping = solid.damping_forces(&self.next, self.corotated, false)?;
                for (force, drag) in forces.iter_mut().zip(damping) {
                    *force += drag;
                }
            }
            for (id, force) in solid.ids.into_iter().zip(forces) {
                self.forces[id] += force;
            }
        }
        Ok(())
    }

    /// Advance all free nodes with a common step size. Recompute the bar
    /// directions, damping and solid forces at every intermediate state.
    /// Invalid stages leave the accepted positions, velocities and time intact.
    pub fn step_with(&mut self, dt: f64, method: ExplicitMethod) -> Result<(), Error> {
        let time = self.predict(dt, method)?;
        self.commit(time)
    }

    fn predict(&mut self, dt: f64, method: ExplicitMethod) -> Result<f64, Error> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        if !self.gravity.is_finite() {
            return Err(Error::NonFinite);
        }
        // Each entry gives the weight of this derivative in the final sum
        // and the time fraction for the next trial, relative to the start.
        let stages: &[(f64, f64)] = match method {
            ExplicitMethod::SemiImplicit | ExplicitMethod::Euler => &[(1., 1.)],
            ExplicitMethod::Heun => &[(1., 1.), (1., 0.5)],
            ExplicitMethod::RungeKutta => &[(1., 0.5), (2., 0.5), (2., 1.), (1., 1. / 6.)],
        };
        self.next.clone_from(&self.nodes);
        if stages.len() > 1 {
            self.weighted.clear();
            self.weighted
                .resize(self.nodes.len(), (Vec3::ZERO, Vec3::ZERO));
        }
        for (stage, &(weight, fraction)) in stages.iter().enumerate() {
            self.stage_forces()?;
            for (i, (node, start)) in self.next.iter_mut().zip(&self.nodes).enumerate() {
                if start.fixed {
                    continue;
                }
                if start.mass == 0. {
                    return Err(Error::MasslessNode);
                }
                let mut dx = node.velocity;
                let fraction_mass =
                    self.masses[i].gravity_mass(self.automatic_gravity) / start.mass;
                let mut dv = self.gravity * fraction_mass + self.forces[i] / start.mass;
                if stages.len() > 1 {
                    let sum = &mut self.weighted[i];
                    sum.0 += dx * weight;
                    sum.1 += dv * weight;
                    if stage + 1 == stages.len() {
                        (dx, dv) = *sum;
                    }
                }
                node.velocity = start.velocity + dv * fraction * dt;
                if method == ExplicitMethod::SemiImplicit {
                    dx = node.velocity;
                }
                node.position = start.position + dx * fraction * dt;
                if !node.position.is_finite() || !node.velocity.is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        }
        Ok(time)
    }

    pub(crate) fn validate_corotated(&self, nodes: &[Node]) -> Result<(), Error> {
        if self.corotated {
            for solid in &self.solids {
                solid.corotated(nodes)?;
            }
        }
        Ok(())
    }

    fn commit(&mut self, time: f64) -> Result<(), Error> {
        for bar in &self.bars {
            bar.evaluate(&self.next)?;
        }
        // The last integration stage or contact projection can invert a solid.
        self.validate_corotated(&self.next)?;
        std::mem::swap(&mut self.nodes, &mut self.next);
        self.time = time;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cantilever() -> Mesh {
        let mut mesh = Mesh::default();
        let base = mesh.add_node(Vec3::ZERO, true).unwrap();
        let tip = mesh.add_node(Vec3::Y * 2.0, false).unwrap();
        // Axial stiffness 100 N/m, damping 10 N s/m, mass 2 kg.
        mesh.add_bar(base, tip, 0.5, 2.0, 400.0, 0.1).unwrap();
        mesh
    }

    #[test]
    fn default_gravity_is_the_automatic_gravity_of_ch_mesh() {
        // ChMesh starts with automatic_gravity_load true (ChMesh.h:47): point masses and elements that implement
        // gravity get weight, a ChElementBar (no ChLoadableUVW) gets none.
        for mut mesh in [Mesh::default(), Mesh::new(Vec3::new(0., -9.81, 0.))] {
            mesh.gravity = Vec3::new(0., -9.81, 0.);
            let base = mesh.add_node(Vec3::ZERO, true).unwrap();
            let tip = mesh.add_node_with_mass(Vec3::Y * 2.0, false, 3.).unwrap();
            mesh.add_bar(base, tip, 0.5, 2.0, 400.0, 0.1).unwrap();
            assert_eq!(mesh.automatic_gravity(), Some(true));
            assert_eq!(mesh.gravity_force(tip), Vec3::new(0., -9.81, 0.) * 3.);
            mesh.use_lumped_gravity();
            assert_eq!(mesh.gravity_force(tip), Vec3::new(0., -9.81, 0.) * 4.);
        }
    }

    #[test]
    fn axial_load_stress_and_tangent_matrix() {
        let mut mesh = cantilever();
        mesh.set_load(1, Vec3::Y * 10.0).unwrap();
        mesh.step(0.1).unwrap();
        let s = mesh.bar_state(0).unwrap();
        assert!((s.strain - 0.05).abs() < 1e-12);
        assert!((s.stress - 20.0).abs() < 1e-12);
        assert!((s.force - 20.0).abs() < 1e-12);
        let h = mesh.krm(0, 1.0, 2.0, 3.0).unwrap();
        assert_eq!(h[1][1], 123.0);
        assert_eq!(h[1][4], -120.0);
        assert!((h[0][3] + 10.0 / 2.1).abs() < 1e-12);
        assert_eq!(h[0][3], h[3][0]);
    }

    #[test]
    fn damped_chain_settles_to_series_solution() {
        let mut mesh = cantilever();
        let id = mesh.add_node(Vec3::Y * 4.0, false).unwrap();
        mesh.add_bar(1, id, 0.5, 2.0, 400.0, 0.1).unwrap();
        assert_eq!(mesh.node(1).unwrap().mass, 2.0);
        mesh.set_load(id, Vec3::Y * 10.0).unwrap();
        for _ in 0..2500 {
            mesh.step(0.01).unwrap();
        }
        assert_eq!(mesh.node(0).unwrap().position, Vec3::ZERO);
        assert!((mesh.node(id).unwrap().position.y - 4.2).abs() < 1e-10);
        assert!((mesh.bar_state(1).unwrap().force - 10.0).abs() < 1e-9);
    }

    #[test]
    fn uniform_acceleration_does_not_stretch_free_bar() {
        let mut mesh = Mesh::new(-Vec3::Z * 10.0);
        // Uniform acceleration needs weight on the bar mass; ChMesh gives it none.
        mesh.use_lumped_gravity();
        mesh.add_node(Vec3::ZERO, false).unwrap();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_bar(0, 1, 1.0, 1.0, 1.0, 0.0).unwrap();
        mesh.step(0.1).unwrap();
        assert_eq!(mesh.bar_state(0).unwrap().force, 0.0);
        assert_eq!(mesh.node(0).unwrap().velocity, -Vec3::Z);
    }

    #[test]
    fn invalid_topology_and_collapse_are_transactional() {
        let mut mesh = cantilever();
        assert_eq!(
            mesh.add_bar(0, 0, 1.0, 1.0, 1.0, 0.0),
            Err(Error::DegenerateBar)
        );
        assert_eq!(
            mesh.add_bar(0, 1, 1.0, -1.0, 1.0, 0.0),
            Err(Error::InvalidBar)
        );
        assert_eq!(mesh.node(1).unwrap().mass, 1.0);
        mesh.set_load(1, -Vec3::Y * 2.0).unwrap();
        assert_eq!(mesh.step(1.0), Err(Error::DegenerateBar));
        assert_eq!(mesh.time(), 0.0);
        assert_eq!(mesh.node(1).unwrap().velocity, Vec3::ZERO);
        mesh.add_node(Vec3::X, false).unwrap();
        assert_eq!(mesh.step(0.1), Err(Error::MasslessNode));
    }
}
