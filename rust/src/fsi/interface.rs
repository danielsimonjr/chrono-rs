//! `ChFsiInterface` (`src/chrono_fsi/ChFsiInterface.cpp`) with its two subclasses,
//! `ChFsiInterfaceGeneric` and `ChFsiInterfaceSPH`: the bodies and the FEA meshes that a coupling
//! exposes to the fluid, their states for the fluid and the fluid loads on them.
//!
//! Two defects of the generic interface (`compiled_quirks`):
//! - `ChFsiInterface::GetFsiBodyForce` and `GetFsiBodyTorque` return the zero vectors of
//!   `AddRigidBody`: `LoadSolidForces` (ChFsiInterface.cpp:226) fills the accumulator of the body but
//!   not `fsi_force`, which only `ChFsiInterfaceSPH` writes. By default both interfaces return the
//!   applied load, as ChFsiInterface.h:112 documents.
//! - `FsiMeshState::dir` holds unit vectors (ChFsiDefinitions.h:82), but `CalculateDirectionsMesh1D`
//!   and `CalculateDirectionsMesh2D` (ChFsiInterface.cpp:364, :402) average the segment vectors and
//!   the triangle normals without scaling the result, so a segment of 0.1 m gives a direction of
//!   length 0.1. By default a segment node takes the normalized sum of the unit directions of its
//!   segments, as the SPH kernels do, and a triangle node the unit vector of that average.
use super::{Error, Load};
use crate::{
    fea::contact::{
        surface::{BeamElement, ContactSurface, SurfaceKind, MAX_NODES},
        ContactNode,
    },
    math::{Quat, Vec3},
    mbs_yaml::{fsi::NodeDirections, utils::BodyGeometry},
    physics::{self, Body, System},
    sph::{
        fea::{node_directions_1d, node_directions_2d},
        run::BodyState,
    },
};
use std::collections::BTreeMap;

/// `FsiBodyState`: the state of a body with every vector in absolute axes. The SPH step holds
/// [BodyState], whose angular vectors are in body axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FsiBodyState {
    /// Position (m) and orientation.
    pub pos: Vec3,
    pub rot: Quat,
    /// Linear (m/s) and angular velocity (rad/s).
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    /// Linear (m/s²) and angular acceleration (rad/s²).
    pub lin_acc: Vec3,
    pub ang_acc: Vec3,
}

impl Default for FsiBodyState {
    fn default() -> Self {
        Self {
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            lin_acc: Vec3::ZERO,
            ang_acc: Vec3::ZERO,
        }
    }
}

impl From<&Body> for FsiBodyState {
    fn from(b: &Body) -> Self {
        Self {
            pos: b.position,
            rot: b.orientation,
            lin_vel: b.velocity,
            ang_vel: b.angular_velocity,
            lin_acc: b.acceleration,
            ang_acc: b.angular_acceleration,
        }
    }
}

impl From<&FsiBodyState> for BodyState {
    /// `ChFsiFluidSystemSPH::LoadSolidStates`: the angular vectors turned into body axes
    /// (`RotateBack`).
    fn from(s: &FsiBodyState) -> Self {
        let back = s.rot.conjugate();
        Self {
            position: s.pos,
            orientation: s.rot,
            velocity: s.lin_vel,
            acceleration: s.lin_acc,
            angular_velocity: back.rotate(s.ang_vel),
            angular_acceleration: back.rotate(s.ang_acc),
        }
    }
}

/// `FsiMeshState`: the states of the nodes of one mesh, in absolute axes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FsiMeshState {
    /// Positions (m), velocities (m/s) and accelerations (m/s²).
    pub pos: Vec<Vec3>,
    pub vel: Vec<Vec3>,
    pub acc: Vec<Vec3>,
    /// Node directions: empty without node directions, zero with [NodeDirections::Exact], for which
    /// the C++ interface has no source either.
    pub dir: Vec<Vec3>,
    /// Whether `dir` holds computed directions. The C++ leaves the flag uninitialized otherwise.
    pub has_node_directions: bool,
}

/// `FsiMeshForce`: the fluid force (N) on each node of one mesh, in absolute axes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FsiMeshForce {
    pub force: Vec<Vec3>,
}

/// The states of all solids, as `StoreSolidStates` fills them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SolidStates {
    pub bodies: Vec<FsiBodyState>,
    pub meshes_1d: Vec<FsiMeshState>,
    pub meshes_2d: Vec<FsiMeshState>,
}

/// The fluid loads on all solids, as `LoadSolidForces` takes them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SolidForces {
    /// Force (N) at the center of mass and torque (N m) of each body (`FsiBodyForce`).
    pub bodies: Vec<Load>,
    pub meshes_1d: Vec<FsiMeshForce>,
    pub meshes_2d: Vec<FsiMeshForce>,
}

// ChBodyGeometry::HasCollision. The YAML reader has no cones.
fn has_collision(g: &BodyGeometry) -> bool {
    !(g.coll_spheres.is_empty()
        && g.coll_boxes.is_empty()
        && g.coll_cylinders.is_empty()
        && g.coll_meshes.is_empty()
        && g.coll_hulls.is_empty())
}

/// The state of an FEA node: position (m), velocity (m/s) and acceleration (m/s²).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub acc: Vec3,
}

impl NodeState {
    pub(super) fn is_finite(&self) -> bool {
        self.pos.is_finite() && self.vel.is_finite() && self.acc.is_finite()
    }
}

impl From<&ContactNode> for NodeState {
    /// The position and velocity of a node of a contact surface, which holds no acceleration.
    fn from(n: &ContactNode) -> Self {
        Self {
            pos: n.pos,
            vel: n.pos_dt,
            acc: Vec3::ZERO,
        }
    }
}

/// `FsiBody`: a body of the multibody system that the fluid sees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FsiBody {
    /// Index of the body in its [System].
    pub body: usize,
    /// `fsi_accumulator`: the force accumulator of the fluid loads.
    pub accumulator: usize,
    load: Load,
}

/// `FsiMesh1D` (`N` = 2, segments) and `FsiMesh2D` (`N` = 3, triangles): the elements with xyz
/// nodes of a contact surface. The nodes are numbered by their first use in the elements.
#[derive(Clone, Debug, PartialEq)]
pub struct FsiMesh<const N: usize> {
    elements: Vec<[usize; N]>,
    nodes: Vec<usize>,
    forces: Vec<Vec3>,
    owned_nodes: Vec<[bool; N]>,
    owned_edges: Vec<[bool; N]>,
    reference: Vec<Vec3>,
}

/// `FsiMesh1D`.
pub type FsiMesh1D = FsiMesh<2>;
/// `FsiMesh2D`.
pub type FsiMesh2D = FsiMesh<3>;

impl FsiMesh<2> {
    /// The segments with xyz nodes of `surface`.
    pub fn segments(surface: &ContactSurface) -> Self {
        Self::new(surface, &surface.segments_xyz())
    }
}

impl FsiMesh<3> {
    /// The triangles with xyz nodes of `surface`.
    pub fn triangles(surface: &ContactSurface) -> Self {
        Self::new(surface, &surface.triangles_xyz())
    }
}

impl<const N: usize> FsiMesh<N> {
    // The proxies `ids` of `surface`, each with at least `N` nodes.
    fn new(surface: &ContactSurface, ids: &[usize]) -> Self {
        let proxies = || ids.iter().map(|&i| &surface.proxies()[i]);
        let elements = proxies().map(|p| std::array::from_fn(|k| p.nodes[k]));
        let mut index = BTreeMap::new();
        let mut nodes = Vec::new();
        let elements: Vec<[usize; N]> = elements
            .map(|e| {
                e.map(|n| {
                    *index.entry(n).or_insert_with(|| {
                        nodes.push(n);
                        nodes.len() - 1
                    })
                })
            })
            .collect();
        Self {
            elements,
            forces: vec![Vec3::ZERO; nodes.len()],
            owned_nodes: proxies()
                .map(|p| std::array::from_fn(|k| p.owns_node[k]))
                .collect(),
            owned_edges: proxies()
                .map(|p| std::array::from_fn(|k| p.owns_edge[k]))
                .collect(),
            reference: nodes.iter().map(|&n| surface.nodes()[n].pos).collect(),
            nodes,
        }
    }

    /// `OwnsNode` and `OwnsEdge` of each element: a shared node or edge belongs to one of them.
    pub fn owned_nodes(&self) -> &[[bool; N]] {
        &self.owned_nodes
    }

    pub fn owned_edges(&self) -> &[[bool; N]] {
        &self.owned_edges
    }

    /// The positions of the nodes when the mesh was added (m).
    pub fn reference(&self) -> &[Vec3] {
        &self.reference
    }

    /// The nodes of each element, as indices into [Self::nodes].
    pub fn elements(&self) -> &[[usize; N]] {
        &self.elements
    }

    /// `ind2ptr_map`: the index of each node in the node table of the contact surface.
    pub fn nodes(&self) -> &[usize] {
        &self.nodes
    }

    /// The force accumulators of the nodes: the fluid force (N) on each, zero before the first
    /// exchange.
    pub fn forces(&self) -> &[Vec3] {
        &self.forces
    }
}

/// Which subclass of `ChFsiInterface` the coupling uses (`use_generic_interface` of
/// `ChFsiSystemSPH`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum InterfaceKind {
    /// `ChFsiInterfaceSPH`, the default of `ChFsiSystemSPH`.
    #[default]
    Sph,
    /// `ChFsiInterfaceGeneric`.
    Generic,
}

/// `ChFsiInterface`: the solids of a coupling.
#[derive(Clone, Debug, PartialEq)]
pub struct Interface {
    kind: InterfaceKind,
    verbose: bool,
    directions: NodeDirections,
    compiled_quirks: bool,
    bodies: Vec<FsiBody>,
    meshes_1d: Vec<FsiMesh1D>,
    meshes_2d: Vec<FsiMesh2D>,
}

impl Interface {
    /// An interface without solids, verbose and without node directions.
    pub fn new(kind: InterfaceKind) -> Self {
        Self {
            kind,
            verbose: true,
            directions: NodeDirections::None,
            compiled_quirks: false,
            bodies: Vec::new(),
            meshes_1d: Vec::new(),
            meshes_2d: Vec::new(),
        }
    }

    pub fn kind(&self) -> InterfaceKind {
        self.kind
    }

    /// Choose the subclass; the solids stay.
    pub fn set_kind(&mut self, kind: InterfaceKind) {
        self.kind = kind;
    }

    /// `SetVerbose`: whether [Self::summary] gives the text of `Initialize`.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// Keep the two compiled defects of the generic interface (see the module text).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// `UseNodeDirections`.
    pub fn use_node_directions(&mut self, mode: NodeDirections) {
        self.directions = mode;
    }

    pub fn node_directions(&self) -> NodeDirections {
        self.directions
    }

    /// `AddRigidBody`: expose body `body` of `system` to the fluid and give it a force accumulator.
    /// Returns its index among the FSI bodies. Refused, with nothing changed, for a geometry without
    /// collision shapes (the C++ asserts `HasCollision`), an unknown body or one without a free
    /// accumulator.
    pub fn add_rigid_body(
        &mut self,
        system: &mut System,
        body: usize,
        geometry: Option<&BodyGeometry>,
    ) -> Result<usize, Error> {
        if geometry.is_some_and(|g| !has_collision(g)) {
            return Err(Error::InvalidInput);
        }
        let accumulator = system
            .body_mut(body)
            .and_then(Body::add_accumulator)
            .ok_or(Error::InvalidInput)?;
        self.bodies.push(FsiBody {
            body,
            accumulator,
            load: Load::default(),
        });
        Ok(self.bodies.len() - 1)
    }

    // Take the bodies of `other` and keep the meshes.
    pub(super) fn take_bodies(&mut self, other: Self) {
        self.bodies = other.bodies;
    }

    /// `AddFeaMesh1D`: expose the segments with xyz nodes of `surface`. Returns the index of the
    /// mesh, or None without such a segment (`ChFsiSystem::AddFeaMesh1D` returns a null pointer).
    pub fn add_fea_mesh_1d(&mut self, surface: &ContactSurface) -> Option<usize> {
        (!surface.segments_xyz().is_empty()).then(|| {
            self.meshes_1d.push(FsiMesh1D::segments(surface));
            self.meshes_1d.len() - 1
        })
    }

    // Each ANCF beam in the YAML model has its own local numbering. Offset only
    // the map into the shared FSI node table, leaving element connectivity local.
    pub(super) fn append_cable(&mut self, mut mesh: FsiMesh1D, first: usize) {
        for node in &mut mesh.nodes {
            *node += first;
        }
        self.meshes_1d.push(mesh);
    }

    /// `AddFeaMesh2D`: expose the triangles with xyz nodes of `surface`. Returns as
    /// [Self::add_fea_mesh_1d].
    pub fn add_fea_mesh_2d(&mut self, surface: &ContactSurface) -> Option<usize> {
        (!surface.triangles_xyz().is_empty()).then(|| {
            self.meshes_2d.push(FsiMesh2D::triangles(surface));
            self.meshes_2d.len() - 1
        })
    }

    /// The text that `Initialize` writes to the console: the number of bodies, meshes, nodes and
    /// elements. None when not verbose.
    pub fn summary(&self) -> Option<String> {
        self.verbose.then(|| {
            format!(
                "FSI interface solids\n  Num. bodies:     {}\n  Num meshes 1D:   {}\n  \
                 Num nodes 1D:    {}\n  Num elements 1D: {}\n  Num meshes 2D:   {}\n  \
                 Num nodes 2D:    {}\n  Num elements 2D: {}\n",
                self.num_bodies(),
                self.num_meshes_1d(),
                self.num_nodes_1d(),
                self.num_elements_1d(),
                self.num_meshes_2d(),
                self.num_nodes_2d(),
                self.num_elements_2d()
            )
        })
    }

    /// `GetNumBodies`.
    pub fn num_bodies(&self) -> usize {
        self.bodies.len()
    }

    /// `GetNumMeshes1D`.
    pub fn num_meshes_1d(&self) -> usize {
        self.meshes_1d.len()
    }

    /// `GetNumElements1D`: the segments of all meshes.
    pub fn num_elements_1d(&self) -> usize {
        self.meshes_1d.iter().map(|m| m.elements.len()).sum()
    }

    /// `GetNumNodes1D`: a node of two meshes counts twice.
    pub fn num_nodes_1d(&self) -> usize {
        self.meshes_1d.iter().map(|m| m.nodes.len()).sum()
    }

    /// `GetNumMeshes2D`.
    pub fn num_meshes_2d(&self) -> usize {
        self.meshes_2d.len()
    }

    /// `GetNumElements2D`: the triangles of all meshes.
    pub fn num_elements_2d(&self) -> usize {
        self.meshes_2d.iter().map(|m| m.elements.len()).sum()
    }

    /// `GetNumNodes2D`: a node of two meshes counts twice.
    pub fn num_nodes_2d(&self) -> usize {
        self.meshes_2d.iter().map(|m| m.nodes.len()).sum()
    }

    /// `GetBodies`.
    pub fn bodies(&self) -> &[FsiBody] {
        &self.bodies
    }

    /// `GetMeshes1D`.
    pub fn meshes_1d(&self) -> &[FsiMesh1D] {
        &self.meshes_1d
    }

    /// `GetMeshes2D`.
    pub fn meshes_2d(&self) -> &[FsiMesh2D] {
        &self.meshes_2d
    }

    /// `GetFsiBodyForce` and `GetFsiBodyTorque`: the fluid load that the last exchange applied to
    /// FSI body `i`, force (N) at the center of mass and torque (N m) in absolute axes.
    pub fn body_load(&self, i: usize) -> Option<Load> {
        let b = self.bodies.get(i)?;
        if self.compiled_quirks && self.kind == InterfaceKind::Generic {
            return Some(Load::default());
        }
        Some(b.load)
    }

    /// `AllocateStateVectors`: states of the right sizes, zero.
    pub fn allocate_state_vectors(&self) -> SolidStates {
        let dirs = self.directions != NodeDirections::None;
        let mesh = |n: usize| FsiMeshState {
            pos: vec![Vec3::ZERO; n],
            vel: vec![Vec3::ZERO; n],
            acc: vec![Vec3::ZERO; n],
            dir: vec![Vec3::ZERO; if dirs { n } else { 0 }],
            has_node_directions: false,
        };
        SolidStates {
            bodies: vec![FsiBodyState::default(); self.bodies.len()],
            meshes_1d: self.meshes_1d.iter().map(|m| mesh(m.nodes.len())).collect(),
            meshes_2d: self.meshes_2d.iter().map(|m| mesh(m.nodes.len())).collect(),
        }
    }

    /// `AllocateForceVectors`: loads of the right sizes, zero.
    pub fn allocate_force_vectors(&self) -> SolidForces {
        let mesh = |n: usize| FsiMeshForce {
            force: vec![Vec3::ZERO; n],
        };
        SolidForces {
            bodies: vec![Load::default(); self.bodies.len()],
            meshes_1d: self.meshes_1d.iter().map(|m| mesh(m.nodes.len())).collect(),
            meshes_2d: self.meshes_2d.iter().map(|m| mesh(m.nodes.len())).collect(),
        }
    }

    /// `CheckStateVectors`: whether the vectors have one entry per body, mesh and node. The
    /// directions are not checked, as in C++.
    pub fn check_state_vectors(&self, s: &SolidStates) -> bool {
        fn meshes<const N: usize>(meshes: &[FsiMesh<N>], states: &[FsiMeshState]) -> bool {
            meshes.len() == states.len()
                && meshes.iter().zip(states).all(|(m, s)| {
                    let n = m.nodes.len();
                    s.pos.len() == n && s.vel.len() == n && s.acc.len() == n
                })
        }
        s.bodies.len() == self.bodies.len()
            && meshes(&self.meshes_1d, &s.meshes_1d)
            && meshes(&self.meshes_2d, &s.meshes_2d)
    }

    /// `CheckForceVectors`: whether the vectors have one entry per body, mesh and node.
    pub fn check_force_vectors(&self, f: &SolidForces) -> bool {
        fn meshes<const N: usize>(meshes: &[FsiMesh<N>], forces: &[FsiMeshForce]) -> bool {
            meshes.len() == forces.len()
                && meshes
                    .iter()
                    .zip(forces)
                    .all(|(m, f)| m.nodes.len() == f.force.len())
        }
        f.bodies.len() == self.bodies.len()
            && meshes(&self.meshes_1d, &f.meshes_1d)
            && meshes(&self.meshes_2d, &f.meshes_2d)
    }

    /// `StoreSolidStates`: write the states of the bodies of `system` and of the FEA nodes `nodes`
    /// (the node table of the contact surfaces) to `states`. Refused, with `states` unchanged, for
    /// vectors of other sizes (the C++ throws), an unknown body or node, or with the SPH interface a
    /// node whose element directions cancel.
    pub fn store_solid_states(
        &self,
        system: &System,
        nodes: &[NodeState],
        states: &mut SolidStates,
    ) -> Result<(), Error> {
        if !self.check_state_vectors(states) {
            return Err(Error::InvalidInput);
        }
        let mut next = self.allocate_state_vectors();
        for (state, b) in next.bodies.iter_mut().zip(&self.bodies) {
            *state = system.body(b.body).ok_or(Error::InvalidInput)?.into();
        }
        let average = self.directions == NodeDirections::Average;
        let raw = self.compiled_quirks;
        for (state, m) in next.meshes_1d.iter_mut().zip(&self.meshes_1d) {
            store_nodes(m, nodes, state)?;
            if average {
                state.dir = if raw && self.kind == InterfaceKind::Generic {
                    average_segments(&state.pos, &m.elements)
                } else {
                    node_directions_1d(&state.pos, &m.elements).ok_or(Error::InvalidInput)?
                };
                state.has_node_directions = true;
            }
        }
        for (state, m) in next.meshes_2d.iter_mut().zip(&self.meshes_2d) {
            store_nodes(m, nodes, state)?;
            if average {
                state.dir =
                    node_directions_2d(&state.pos, &m.elements).ok_or(Error::InvalidInput)?;
                if !raw {
                    for d in &mut state.dir {
                        if !d.normalize() {
                            return Err(Error::InvalidInput);
                        }
                    }
                }
                state.has_node_directions = true;
            }
        }
        *states = next;
        Ok(())
    }

    /// `LoadSolidForces`: put the loads `forces` in the accumulators of the bodies of `system` and of
    /// the mesh nodes, in place of those of the last call. Refused, with both unchanged, for vectors
    /// of other sizes (the C++ throws), a non-finite load or an unknown body.
    pub fn load_solid_forces(
        &mut self,
        system: &mut System,
        forces: &SolidForces,
    ) -> Result<(), Error> {
        let finite = |m: &FsiMeshForce| m.force.iter().all(|f| f.is_finite());
        if !self.check_force_vectors(forces)
            || !forces
                .bodies
                .iter()
                .all(|l| l.force.is_finite() && l.torque.is_finite())
            || !forces.meshes_1d.iter().chain(&forces.meshes_2d).all(finite)
            || !self.bodies.iter().all(|b| {
                system
                    .body(b.body)
                    .is_some_and(|x| x.accumulator(b.accumulator).is_some())
            })
        {
            return Err(Error::InvalidInput);
        }
        for (b, load) in self.bodies.iter_mut().zip(&forces.bodies) {
            let body = system.body_mut(b.body).ok_or(Error::InvalidInput)?;
            let at = body.position;
            if !(body.empty_accumulator(b.accumulator)
                && body.accumulate_force(b.accumulator, load.force, at, false)
                && body.accumulate_torque(b.accumulator, load.torque, false))
            {
                return Err(Error::Rigid(physics::Error::InvalidBody));
            }
            b.load = *load;
        }
        for (m, f) in self.meshes_1d.iter_mut().zip(&forces.meshes_1d) {
            m.forces.clone_from(&f.force);
        }
        for (m, f) in self.meshes_2d.iter_mut().zip(&forces.meshes_2d) {
            m.forces.clone_from(&f.force);
        }
        Ok(())
    }

    /// The fluid force (N) on each of `count` nodes of the node table: the sum of its accumulators,
    /// one per mesh that holds the node. None for a mesh node beyond the table or more than
    /// [MAX_NODES] nodes.
    pub fn node_forces(&self, count: usize) -> Option<Vec<Vec3>> {
        if count > MAX_NODES {
            return None;
        }
        let mut sum = vec![Vec3::ZERO; count];
        let one = self.meshes_1d.iter().map(|m| (&m.nodes, &m.forces));
        let two = self.meshes_2d.iter().map(|m| (&m.nodes, &m.forces));
        for (nodes, forces) in one.chain(two) {
            for (&n, &f) in nodes.iter().zip(forces) {
                *sum.get_mut(n)? += f;
            }
        }
        Some(sum)
    }
}

fn store_nodes<const N: usize>(
    mesh: &FsiMesh<N>,
    nodes: &[NodeState],
    state: &mut FsiMeshState,
) -> Result<(), Error> {
    for (j, &n) in mesh.nodes.iter().enumerate() {
        let s = nodes.get(n).ok_or(Error::InvalidInput)?;
        (state.pos[j], state.vel[j], state.acc[j]) = (s.pos, s.vel, s.acc);
    }
    Ok(())
}

// CalculateDirectionsMesh1D as compiled (NODAL_DIR_METHOD 1): the average of the segment vectors at
// each node.
fn average_segments(pos: &[Vec3], segments: &[[usize; 2]]) -> Vec<Vec3> {
    let mut sum = vec![(Vec3::ZERO, 0u32); pos.len()];
    for s in segments {
        let d = pos[s[1]] - pos[s[0]];
        for &n in s {
            sum[n].0 += d;
            sum[n].1 += 1;
        }
    }
    sum.iter()
        .map(|&(d, count)| {
            let c = f64::from(count);
            Vec3::new(d.x / c, d.y / c, d.z / c)
        })
        .collect()
}

/// An FEA mesh as `ChFsiSystem::AddFeaMesh1D` and `AddFeaMesh2D` read it (`fea::ChMesh`).
#[derive(Clone, Copy, Debug, Default)]
pub struct FeaMesh<'a> {
    /// The nodes; the contact surfaces and elements below refer to this table.
    pub nodes: &'a [ContactNode],
    /// `GetContactSurfaces`, in order.
    pub surfaces: &'a [ContactSurface],
    /// The cable and beam elements, in order.
    pub beams: &'a [BeamElement],
    /// The boundary faces of the shell and solid elements (`AddFacesFromBoundary`), for example of
    /// [crate::mesh_io::MeshData::boundary].
    pub boundary: &'a [[usize; 3]],
}

impl FeaMesh<'_> {
    /// The surface of the 1-D coupling: the first segment set with xyz segments, or else the segments
    /// of the cable and beam elements. None without either.
    pub fn segment_surface(&self) -> Option<ContactSurface> {
        let found = |s: &&ContactSurface| !s.segments_xyz().is_empty();
        if let Some(s) = self.surfaces.iter().find(found) {
            return Some(s.clone());
        }
        let mut s = self.empty(SurfaceKind::SegmentSet)?;
        s.add_all_segments(self.beams, 0.).ok()?;
        (!s.segments_xyz().is_empty()).then_some(s)
    }

    /// The surface of the 2-D coupling: the first mesh surface with xyz triangles, or else the
    /// boundary faces. None without either.
    pub fn triangle_surface(&self) -> Option<ContactSurface> {
        let found = |s: &&ContactSurface| !s.triangles_xyz().is_empty();
        if let Some(s) = self.surfaces.iter().find(found) {
            return Some(s.clone());
        }
        let mut s = self.empty(SurfaceKind::Mesh)?;
        s.add_faces_from_triplets(self.boundary, 0.).ok()?;
        (!s.triangles_xyz().is_empty()).then_some(s)
    }

    fn empty(&self, kind: SurfaceKind) -> Option<ContactSurface> {
        let mut s = ContactSurface::new(kind, None, None);
        for n in self.nodes {
            s.add_node(*n).ok()?;
        }
        Some(s)
    }
}
