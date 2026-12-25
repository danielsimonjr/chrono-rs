//! `ChLoadable`, `ChLoadableU`, `ChLoadableUV` and `ChLoadableUVW`: the objects that a load acts on, as the trait
//! [Loadable]. A rigid body is a [BodyLoadable]; an [ElementLoadable] is a finite element, a face of one or a single
//! node, with the nodes that hold its state. The shape functions and Jacobian determinants are those of the element
//! types of this crate.
use std::fmt;
use std::rc::Rc;

use super::BodyLoadable;
use crate::beam::ancf::CableElement;
use crate::fea::elements::{FeaNode, NodeKind, ShellBst};
use crate::hexa::{self, face_determinant, face_shape_functions, Jacobian};
use crate::math::{Quat, Vec3};

/// Largest velocity size of one load: its K, R and M then hold at most 2 MiB each.
pub const MAX_LOAD_COORDS: usize = 512;

/// `ComputeNF`: the generalized load `N' F` (velocity size) and `detJ`.
pub type Nf = Option<(Vec<f64>, f64)>;

/// An object that a load acts on (`ChLoadable`): its state, its blocks in the system vectors, and `N' F` at a point.
///
/// The three `compute_nf` functions are those of `ChLoadableU`, `ChLoadableUV` and `ChLoadableUVW`. One that a class
/// does not have returns None, where `ChLoaderU::SetLoadable` and its siblings take no such object.
pub trait Loadable: fmt::Debug {
    /// `GetLoadableNumCoordsPosLevel`.
    fn loadable_num_coords_pos_level(&self) -> usize;
    /// `GetLoadableNumCoordsVelLevel`.
    fn loadable_num_coords_vel_level(&self) -> usize;
    /// `LoadableGetStateBlockPosLevel`.
    fn loadable_state_block_x(&self) -> Vec<f64>;
    /// `LoadableGetStateBlockVelLevel`.
    fn loadable_state_block_w(&self) -> Vec<f64>;
    /// `LoadableStateIncrement` of the position block `x` by `dw`; None for wrong sizes.
    fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>>;
    /// `GetNumFieldCoords`: the size of `F`.
    fn num_field_coords(&self) -> usize;
    /// `GetNumSubBlocks`.
    fn num_sub_blocks(&self) -> usize;
    /// `GetSubBlockOffset`: the offset of the block in the velocity vector of the system.
    fn sub_block_offset(&self, block: usize) -> usize;
    /// `GetSubBlockSize`.
    fn sub_block_size(&self, block: usize) -> usize;
    /// `IsSubBlockActive`.
    fn is_sub_block_active(&self, block: usize) -> bool;
    /// Whether the block has no rows in the system because its node or body is fixed. The compiled
    /// `ChNodeXYZ::IsSubBlockActive` (ChNodeXYZ.h:100) says active for a fixed node, whose offset is that of the next
    /// free node of the mesh (ChMesh.cpp:223-234).
    fn is_sub_block_fixed(&self, block: usize) -> bool {
        !self.is_sub_block_active(block)
    }
    /// `ChLoadableUVW::GetDensity` (kg/m³; kg/m for a cable).
    fn density(&self) -> f64 {
        0.
    }
    /// `ChLoadableUV::IsTriangleIntegrationNeeded`: `u` and `v` in 0..1 with the triangle tables.
    fn is_triangle_integration_needed(&self) -> bool {
        false
    }
    /// `ChLoadableUVW::IsTetrahedronIntegrationNeeded`: `u`, `v` and `w` in 0..1 with the tetrahedron tables.
    fn is_tetrahedron_integration_needed(&self) -> bool {
        false
    }
    /// `ChLoadableUVW::IsTrianglePrismIntegrationNeeded`: `u` and `v` in 0..1 with the triangle tables, `w` in -1..1.
    fn is_triangle_prism_integration_needed(&self) -> bool {
        false
    }
    /// `ChLoadableU::ComputeNF` at `u` for the field load `f`.
    fn compute_nf_u(&self, _u: f64, _f: &[f64]) -> Nf {
        None
    }
    /// `ChLoadableUV::ComputeNF` at (`u`, `v`).
    fn compute_nf_uv(&self, _u: f64, _v: f64, _f: &[f64]) -> Nf {
        None
    }
    /// `ChLoadableUVW::ComputeNF` at `at`, at the position state `x` when given, else at the stored one.
    fn compute_nf_uvw(&self, _at: Vec3, _f: &[f64], _x: Option<&[f64]>) -> Nf {
        None
    }
}

impl Loadable for BodyLoadable {
    fn loadable_num_coords_pos_level(&self) -> usize {
        BodyLoadable::loadable_num_coords_pos_level(self)
    }
    fn loadable_num_coords_vel_level(&self) -> usize {
        BodyLoadable::loadable_num_coords_vel_level(self)
    }
    fn loadable_state_block_x(&self) -> Vec<f64> {
        BodyLoadable::loadable_state_block_x(self).to_vec()
    }
    fn loadable_state_block_w(&self) -> Vec<f64> {
        BodyLoadable::loadable_state_block_w(self).to_vec()
    }
    fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        (x.len() == 7 && dw.len() == 6)
            .then(|| BodyLoadable::loadable_state_increment(self, x, dw).to_vec())
    }
    fn num_field_coords(&self) -> usize {
        BodyLoadable::num_field_coords(self)
    }
    fn num_sub_blocks(&self) -> usize {
        BodyLoadable::num_sub_blocks(self)
    }
    fn sub_block_offset(&self, block: usize) -> usize {
        BodyLoadable::sub_block_offset(self, block)
    }
    fn sub_block_size(&self, block: usize) -> usize {
        BodyLoadable::sub_block_size(self, block)
    }
    fn is_sub_block_active(&self, block: usize) -> bool {
        BodyLoadable::is_sub_block_active(self, block)
    }
    fn density(&self) -> f64 {
        BodyLoadable::density(self)
    }
    /// `ChBody::ComputeNF`: `at` is a point in world axes (m) and `f` the force and torque there, in world axes. The
    /// torque of `N' F` is in body axes; `detJ` is 1.
    fn compute_nf_uvw(&self, at: Vec3, f: &[f64], x: Option<&[f64]>) -> Nf {
        let own = BodyLoadable::loadable_state_block_x(self);
        let x = x.unwrap_or(&own);
        if f.len() != 6 || x.len() != 7 {
            return None;
        }
        let force = Vec3::new(f[0], f[1], f[2]);
        let arm = at - Vec3::new(x[0], x[1], x[2]);
        let torque = Vec3::new(f[3], f[4], f[5]) + arm.cross(force);
        let t = Quat::new(x[3], x[4], x[5], x[6]).conjugate().rotate(torque);
        Some((vec![force.x, force.y, force.z, t.x, t.y, t.z], 1.))
    }
}

#[derive(Clone)]
enum Shape {
    /// `ChElementCableANCF`: U and UVW, two nodes of a position and a slope.
    Cable(Rc<CableElement>),
    /// `ChElementHexaCorot_8` or `ChElementHexaCorot_20`: UVW.
    Hexahedron(Rc<hexa::Element>),
    /// `ChHexahedronFace`: UV, four nodes.
    HexahedronFace(Jacobian),
    /// `ChElementTetraCorot_4`: UVW, with the reference volume (m³) and the density (kg/m³).
    Tetrahedron { volume: f64, density: f64 },
    /// `ChTetrahedronFace`: UV, three nodes.
    TetrahedronFace,
    /// `ChElementShellBST`: UV and UVW, the main nodes and the neighbours present.
    Shell(Rc<ShellBst>),
    /// `ChNodeFEAxyz` and its gradient classes: UVW.
    Node,
}

/// A finite element, a face or a node as the object of a load, with its nodes ([FeaNode]: position and rate in m and
/// m/s, velocity offset, fixed flag). The nodes are the state: change them through [Self::nodes_mut].
#[derive(Clone)]
pub struct ElementLoadable {
    shape: Shape,
    nodes: Vec<FeaNode>,
}

impl fmt::Debug for ElementLoadable {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self.shape {
            Shape::Cable(_) => "Cable",
            Shape::Hexahedron(_) => "Hexahedron",
            Shape::HexahedronFace(_) => "HexahedronFace",
            Shape::Tetrahedron { .. } => "Tetrahedron",
            Shape::TetrahedronFace => "TetrahedronFace",
            Shape::Shell(_) => "Shell",
            Shape::Node => "Node",
        };
        f.debug_struct(name).field("nodes", &self.nodes).finish()
    }
}

/// `N' F` of the shape values `n` and the force `f`.
fn blocks(n: &[f64], f: Vec3) -> Vec<f64> {
    n.iter().flat_map(|n| [n * f.x, n * f.y, n * f.z]).collect()
}

impl ElementLoadable {
    fn of(shape: Shape, nodes: Vec<FeaNode>, count: usize, kind: NodeKind) -> Option<Self> {
        (nodes.len() == count && nodes.iter().all(|n| n.kind() == kind))
            .then_some(Self { shape, nodes })
    }

    /// `ChElementCableANCF` with its two `ChNodeFEAxyzD` nodes.
    pub fn cable(element: CableElement, nodes: Vec<FeaNode>) -> Option<Self> {
        Self::of(Shape::Cable(Rc::new(element)), nodes, 2, NodeKind::XyzD)
    }

    /// A hexahedron with its `ChNodeFEAxyz` nodes in the order of the element.
    pub fn hexahedron(element: hexa::Element, nodes: Vec<FeaNode>) -> Option<Self> {
        let count = element.kind().nodes();
        let shape = Shape::Hexahedron(Rc::new(element));
        Self::of(shape, nodes, count, NodeKind::Xyz)
    }

    /// `ChHexahedronFace` with its four corner nodes. [Jacobian::Exact] gives the true area factor;
    /// [Jacobian::Chrono] that of the compiled class, four times as large.
    pub fn hexahedron_face(jacobian: Jacobian, nodes: Vec<FeaNode>) -> Option<Self> {
        Self::of(Shape::HexahedronFace(jacobian), nodes, 4, NodeKind::Xyz)
    }

    /// `ChElementTetraCorot_4` of the reference volume `volume` (m³) and density `density` (kg/m³). None for a volume
    /// that is not positive and finite or a negative or non-finite density.
    pub fn tetrahedron(volume: f64, density: f64, nodes: Vec<FeaNode>) -> Option<Self> {
        (volume.is_finite() && volume > 0. && density.is_finite() && density >= 0.).then_some(())?;
        let shape = Shape::Tetrahedron { volume, density };
        Self::of(shape, nodes, 4, NodeKind::Xyz)
    }

    /// `ChTetrahedronFace` with its three nodes.
    pub fn tetrahedron_face(nodes: Vec<FeaNode>) -> Option<Self> {
        Self::of(Shape::TetrahedronFace, nodes, 3, NodeKind::Xyz)
    }

    /// `ChElementShellBST` after its set-up, with the nodes that it uses in their order.
    pub fn shell(element: ShellBst, nodes: Vec<FeaNode>) -> Option<Self> {
        let count = element.num_nodes();
        (count >= 3).then_some(())?;
        Self::of(Shape::Shell(Rc::new(element)), nodes, count, NodeKind::Xyz)
    }

    /// One node of a position and up to three gradients. None for a node without a position.
    pub fn node(node: FeaNode) -> Option<Self> {
        let kind = node.kind();
        (!matches!(kind, NodeKind::XyzP | NodeKind::Curv)).then_some(())?;
        Self::of(Shape::Node, vec![node], 1, kind)
    }

    /// The nodes.
    pub fn nodes(&self) -> &[FeaNode] {
        &self.nodes
    }

    /// The nodes, to change their states, offsets and fixed flags. A node of another class is not possible here: the
    /// slice keeps its length, and a load refuses a loadable whose sizes changed.
    pub fn nodes_mut(&mut self) -> &mut [FeaNode] {
        &mut self.nodes
    }

    fn position(&self, i: usize) -> Option<Vec3> {
        self.nodes.get(i)?.value(0)
    }

    /// The coordinates of node `i` in the blocks of the load.
    fn size(&self, i: usize) -> usize {
        match self.shape {
            Shape::Node => self.nodes[i].loadable_num_coords_vel_level(),
            _ => self.nodes[i].num_coords_vel_level(),
        }
    }

    fn state(&self, rate: bool) -> Vec<f64> {
        let mut out = Vec::new();
        for (i, node) in self.nodes.iter().enumerate() {
            for k in 0..self.size(i) / 3 {
                let v = if rate { node.rate(k) } else { node.value(k) }.unwrap_or(Vec3::ZERO);
                out.extend([v.x, v.y, v.z]);
            }
        }
        out
    }
}

/// The force of a field load, its first three coordinates.
fn force(f: &[f64]) -> Option<Vec3> {
    let &[x, y, z, ..] = f else { return None };
    Some(Vec3::new(x, y, z))
}

impl Loadable for ElementLoadable {
    fn loadable_num_coords_pos_level(&self) -> usize {
        self.loadable_num_coords_vel_level()
    }
    fn loadable_num_coords_vel_level(&self) -> usize {
        (0..self.nodes.len()).map(|i| self.size(i)).sum()
    }
    fn loadable_state_block_x(&self) -> Vec<f64> {
        self.state(false)
    }
    fn loadable_state_block_w(&self) -> Vec<f64> {
        self.state(true)
    }
    /// `NodeIntStateIncrement` of each node.
    fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        let n = self.loadable_num_coords_vel_level();
        (x.len() == n && dw.len() == n).then_some(())?;
        let mut out = x.to_vec();
        let mut at = 0;
        for (i, node) in self.nodes.iter().enumerate() {
            node.node_int_state_increment(at, &mut out, x, at, dw)?;
            at += self.size(i);
        }
        Some(out)
    }
    /// 3 for an element, 6 for a cable (whose `N' F` reads the force alone), the coordinates of a single node.
    fn num_field_coords(&self) -> usize {
        match self.shape {
            Shape::Cable(_) => 6,
            Shape::Node => self.nodes[0].num_field_coords(),
            _ => 3,
        }
    }
    fn num_sub_blocks(&self) -> usize {
        self.nodes.len()
    }
    fn sub_block_offset(&self, block: usize) -> usize {
        self.nodes[block].offsets().1 as usize
    }
    fn sub_block_size(&self, block: usize) -> usize {
        self.size(block)
    }
    /// The node is free; a single node always acts, as `ChNodeFEAxyz::IsSubBlockActive`.
    fn is_sub_block_active(&self, block: usize) -> bool {
        match self.shape {
            Shape::Node => self.nodes[block].is_sub_block_active(0),
            _ => !self.nodes[block].is_fixed(),
        }
    }
    fn is_sub_block_fixed(&self, block: usize) -> bool {
        self.nodes[block].is_fixed()
    }
    fn density(&self) -> f64 {
        match &self.shape {
            Shape::Cable(e) => e.linear_density(),
            Shape::Hexahedron(e) => e.material().density,
            Shape::Tetrahedron { density, .. } => *density,
            Shape::Shell(e) => e.density(),
            Shape::Node => self.nodes[0].density(),
            Shape::HexahedronFace(_) | Shape::TetrahedronFace => 0.,
        }
    }
    fn is_triangle_integration_needed(&self) -> bool {
        match &self.shape {
            Shape::TetrahedronFace => true,
            Shape::Shell(e) => e.is_triangle_integration_needed(),
            _ => false,
        }
    }
    fn is_tetrahedron_integration_needed(&self) -> bool {
        matches!(self.shape, Shape::Tetrahedron { .. })
    }
    fn is_triangle_prism_integration_needed(&self) -> bool {
        match &self.shape {
            Shape::Shell(e) => e.is_triangle_prism_integration_needed(),
            _ => false,
        }
    }
    fn compute_nf_u(&self, u: f64, f: &[f64]) -> Nf {
        let Shape::Cable(e) = &self.shape else {
            return None;
        };
        let (q, det) = e.load(u, force(f)?, false)?;
        Some((q.to_vec(), det))
    }
    fn compute_nf_uv(&self, u: f64, v: f64, f: &[f64]) -> Nf {
        match &self.shape {
            Shape::HexahedronFace(jacobian) => {
                let mut corners = [Vec3::ZERO; 4];
                for (i, c) in corners.iter_mut().enumerate() {
                    *c = self.position(i)?;
                }
                let det = face_determinant(&corners, u, v, *jacobian);
                Some((blocks(&face_shape_functions(u, v), force(f)?), det))
            }
            Shape::TetrahedronFace => {
                let (p0, p1, p2) = (self.position(0)?, self.position(1)?, self.position(2)?);
                let det = (p2 - p0).cross(p1 - p0).norm_squared().sqrt();
                Some((blocks(&[1. - u - v, u, v], force(f)?), det))
            }
            Shape::Shell(e) => {
                let mut q = vec![0.; self.loadable_num_coords_vel_level()];
                let det = e.compute_nf(u, v, &mut q, f)?;
                Some((q, det))
            }
            _ => None,
        }
    }
    fn compute_nf_uvw(&self, at: Vec3, f: &[f64], _x: Option<&[f64]>) -> Nf {
        match &self.shape {
            Shape::Cable(e) => {
                let (q, det) = e.load(at.x, force(f)?, true)?;
                Some((q.to_vec(), det))
            }
            Shape::Hexahedron(e) => {
                let (q, det) = e.nodal_load(at, force(f)?).ok()?;
                Some((q.iter().flat_map(|v| [v.x, v.y, v.z]).collect(), det))
            }
            Shape::Tetrahedron { volume, .. } => {
                let n = [1. - at.x - at.y - at.z, at.x, at.y, at.z];
                Some((blocks(&n, force(f)?), 6. * volume))
            }
            Shape::Shell(e) => {
                let mut q = vec![0.; self.loadable_num_coords_vel_level()];
                let det = e.compute_nf_volume(at.x, at.y, at.z, &mut q, f)?;
                Some((q, det))
            }
            Shape::Node => {
                let mut q = vec![0.; self.loadable_num_coords_vel_level()];
                let det = self.nodes[0].compute_nf(at, &mut q, f)?;
                Some((q, det))
            }
            Shape::HexahedronFace(_) | Shape::TetrahedronFace => None,
        }
    }
}
