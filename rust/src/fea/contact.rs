// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The contactable proxies of the FEA contact surfaces, from
//! `src/chrono/fea/ChContactSurfaceNodeCloud.h` (ChContactNodeXYZ,
//! ChContactNodeXYZRot, ChContactNodeFieldXYZ), `ChContactSurfaceSegmentSet.h`
//! (ChContactSegmentXYZ, ChContactSegmentXYZRot) and `ChContactSurfaceMesh.h`
//! (ChContactTriangleXYZ, ChContactTriangleXYZRot, ChContactTriangleFieldXYZ).
//!
//! One implementation serves the eight C++ classes: a proxy is a node, a
//! segment or a triangle of [`ContactNode`]s of one [`NodeKind`]. The node
//! table belongs to the surface ([`surface::ContactSurface`]); a [`Contactable`]
//! is a borrowed view of one proxy. Lengths are in metres, velocities in m/s,
//! forces in N and torques in N m. State vectors follow the C++ layout: three
//! position coordinates of an xyz node, position and rotation (w x y z) of an
//! xyzrot node; three translational speeds, and for an xyzrot node also the
//! angular velocity in node axes.
//!
//! Documented behaviour is the default. With `compiled_quirks` the
//! surface reproduces the C++ behavior at 47d2a9b0d1:
//! - ChContactNodeXYZRot reports `ONE_3` (ChContactable.h:39 names ONE_6 for
//!   ChNodeFEAxyzrot) and fills only the three position coordinates of its seven
//!   position and six speed coordinates (ChContactSurfaceNodeCloud.h:169-175), so
//!   an increment of that block gives a zero quaternion.
//! - The historical ChContactSegmentXYZRot reads the second node at offset 3, inside the
//!   rotation of the first node, in GetContactPoint, GetContactPointSpeed and
//!   ContactComputeQ (ChContactSurfaceSegmentSet.cpp:222, 236, 280), and
//!   ContactComputeQ writes the force on the second node at offset 3, where the
//!   torque of the first node then replaces it (ChContactSurfaceSegmentSet.cpp:286-291).

pub mod boundary;
pub mod link;
pub mod load;
pub mod mesh_surface;
pub mod surface;

use crate::math::{Coordsys, Quat, Vec3};
use crate::rotation_spline::from_rot_vec;

/// `ChContactable::Type`, in the order of its integer codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactableType {
    Unknown,
    One1,
    One2,
    One3,
    One4,
    One5,
    One6,
    Two33,
    Two66,
    Three333,
    Three666,
}

impl ContactableType {
    /// The integer code of the C++ enum.
    pub fn code(self) -> u32 {
        self as u32
    }
}

/// Kind of the FEA node behind a proxy: `ChNodeFEAxyz`, `ChNodeFEAxyzrot` or
/// the `ChFieldDataPos3D` of a `ChNodeFEAfieldXYZ` in a `ChFieldDisplacement3D`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    Xyz,
    XyzRot,
    FieldXyz,
}

impl NodeKind {
    /// Position coordinates of one node (3 or 7).
    pub fn pos_coords(self) -> usize {
        if self == Self::XyzRot {
            7
        } else {
            3
        }
    }

    /// Speed coordinates of one node (3 or 6).
    pub fn vel_coords(self) -> usize {
        if self == Self::XyzRot {
            6
        } else {
            3
        }
    }
}

/// The state of one FEA node as its proxies read it. `offset_x` and
/// `offset_w` are the offsets of the node in the system position and speed
/// vectors (`NodeGetOffsetPosLevel`, `NodeGetOffsetVelLevel`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactNode {
    pub kind: NodeKind,
    pub pos: Vec3,
    /// Rotation of an xyzrot node; the identity for the other kinds.
    pub rot: Quat,
    pub pos_dt: Vec3,
    /// Angular velocity of an xyzrot node in node axes, rad/s.
    pub ang_vel_local: Vec3,
    pub fixed: bool,
    pub offset_x: usize,
    pub offset_w: usize,
}

impl ContactNode {
    /// A node of `kind` at rest at `pos`, free, at offset zero.
    pub fn new(kind: NodeKind, pos: Vec3) -> Self {
        Self {
            kind,
            pos,
            rot: Quat::IDENTITY,
            pos_dt: Vec3::ZERO,
            ang_vel_local: Vec3::ZERO,
            fixed: false,
            offset_x: 0,
            offset_w: 0,
        }
    }

    fn is_valid(&self) -> bool {
        self.pos.is_finite()
            && self.rot.is_finite()
            && self.pos_dt.is_finite()
            && self.ang_vel_local.is_finite()
            && self.offset_x <= MAX_OFFSET
            && self.offset_w <= MAX_OFFSET
    }

    /// `NodeIntStateIncrement` (and `DataIntStateIncrement` of a field node):
    /// positions add, and a rotation advances by `q_old * q(dw)`.
    fn increment(&self, off_x: usize, x_new: &mut [f64], x: &[f64], off_v: usize, dv: &[f64]) {
        for i in 0..3 {
            x_new[off_x + i] = x[off_x + i] + dv[off_v + i];
        }
        if self.kind == NodeKind::XyzRot {
            let q_old = Quat::new(x[off_x + 3], x[off_x + 4], x[off_x + 5], x[off_x + 6]);
            let rel = from_rot_vec(vec3(dv, off_v + 3));
            let q = chrono_cross(q_old, rel);
            x_new[off_x + 3..off_x + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
        }
    }

    fn write_pos(&self, x: &mut [f64], off: usize, with_rotation: bool) {
        put(x, off, self.pos);
        if self.kind == NodeKind::XyzRot && with_rotation {
            x[off + 3..off + 7].copy_from_slice(&[self.rot.w, self.rot.x, self.rot.y, self.rot.z]);
        }
    }

    fn write_vel(&self, w: &mut [f64], off: usize, with_rotation: bool) {
        put(w, off, self.pos_dt);
        if self.kind == NodeKind::XyzRot && with_rotation {
            put(w, off + 3, self.ang_vel_local);
        }
    }
}

/// Largest node offset in a system state vector.
pub const MAX_OFFSET: usize = 1 << 24;

/// Shape of a proxy: one, two or three nodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProxyShape {
    Node,
    Segment,
    Triangle,
}

impl ProxyShape {
    /// Number of nodes.
    pub fn nodes(self) -> usize {
        match self {
            Self::Node => 1,
            Self::Segment => 2,
            Self::Triangle => 3,
        }
    }
}

/// One proxy of a contact surface: the indices of its nodes in the node table
/// of the surface, the nodes and edges that its collision shape owns, and the
/// surface that it reports as its container (`GetContactSurface`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactProxy {
    pub shape: ProxyShape,
    pub kind: NodeKind,
    pub nodes: [usize; 3],
    /// `OwnsNode`: true for every node of a new proxy.
    pub owns_node: [bool; 3],
    /// `OwnsEdge` of a triangle; edge i joins nodes i and i + 1.
    pub owns_edge: [bool; 3],
    /// Whether the proxy has a container surface (`GetContactSurface` not
    /// null); its physics item is then the one of the surface.
    pub has_container: bool,
}

/// The output of `ComputeJacobianForContactPart`: the rows of the normal and
/// the two tangent directions over the speed coordinates of the proxy
/// variables, in the order of the nodes.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactJacobian {
    pub n: Vec<f64>,
    pub u: Vec<f64>,
    pub v: Vec<f64>,
}

/// Errors of the proxy queries: a state vector of the wrong length, an offset
/// past its end, a value that is not finite, or a query of a triangle on a
/// node or segment proxy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactError {
    Length,
    NonFinite,
    NotTriangle,
    Index,
}

/// A borrowed view of one proxy and its nodes.
#[derive(Clone, Copy, Debug)]
pub struct Contactable<'a> {
    proxy: &'a ContactProxy,
    nodes: [&'a ContactNode; 3],
    compiled_quirks: bool,
    physics_item: Option<usize>,
}

fn vec3(v: &[f64], off: usize) -> Vec3 {
    Vec3::new(v[off], v[off + 1], v[off + 2])
}

fn put(v: &mut [f64], off: usize, x: Vec3) {
    v[off..off + 3].copy_from_slice(&[x.x, x.y, x.z]);
}

fn add(v: &mut [f64], off: usize, x: Vec3) {
    v[off] += x.x;
    v[off + 1] += x.y;
    v[off + 2] += x.z;
}

/// `ChQuaternion::Cross`, in its order of operations.
fn chrono_cross(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

/// `ChVector3::Length`: the square root of the dot product.
fn length(v: Vec3) -> f64 {
    v.dot(v).sqrt()
}

/// `ChVector3::GetNormalized`: positive X below the smallest normal length.
fn normalized(v: Vec3) -> Vec3 {
    let l = length(v);
    if l < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / l)
    }
}

/// `utils::PointTrianglePlaneDistance` as compiled: the signed distance of
/// `b` from the plane of the triangle, along the unit normal of
/// (a2 - a1) x (a3 - a1), and the barycentric weights of vertices 2 and 3 of
/// the projection of `b` on that plane. `None` for a triangle with a cross
/// product shorter than 1e-10, where the compiled function returns
/// `DBL_MAX` and (-1, -1).
pub fn triangle_plane_distance(b: Vec3, a1: Vec3, a2: Vec3, a3: Vec3) -> Option<(f64, f64, f64)> {
    let normal = (a2 - a1).cross(a3 - a1);
    let n_len = length(normal);
    if n_len < 1e-10 {
        return None;
    }
    // ChVector3::operator/(Real) multiplies by the reciprocal.
    let normal = normal * (1. / n_len);
    let distance = (b - a1).dot(normal);
    let [u, v] = crate::geometry::triangle_uv([a1, a2, a3], b - normal * distance);
    Some((distance, u, v))
}

/// The barycentric weights of [`triangle_plane_distance`], or (-1, -1) for a
/// degenerate triangle, as the compiled function leaves them.
pub fn triangle_plane_uv(b: Vec3, a1: Vec3, a2: Vec3, a3: Vec3) -> (f64, f64) {
    triangle_plane_distance(b, a1, a2, a3).map_or((-1., -1.), |(_, u, v)| (u, v))
}

/// `ChTetrahedronFace`: face `face` of a tetrahedron of xyz nodes, the
/// triangle opposite node `face` with the nodes of
/// [`crate::element_load::TETRA_FACE_NODES`]. Its loadable interface (state
/// blocks, sub-blocks, `ComputeNF`) is the one of a `ChContactTriangleXYZ`
/// on the same three nodes, so [`Self::loadable`] gives that view.
///
/// `ComputeNormal` is [`Self::compute_normal`]: `ChLoadableUV::ComputeNormal`
/// documents an outward normal for the boundary of a volume, while the
/// compiled `ChTetrahedronFace::ComputeNormal` (ChTetrahedronFace.h:160-165)
/// returns the node-order normal `(p1 - p0) x (p2 - p0)`, which points inward
/// on an element with positive `det[p1 - p0, p2 - p0, p3 - p0]`. The outward
/// normal is the default; `compiled_quirks` gives the compiled one, as
/// [`crate::element_load::Pressure`] does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TetrahedronFace {
    proxy: ContactProxy,
    face: usize,
    opposite: usize,
    compiled_quirks: bool,
}

impl TetrahedronFace {
    /// `ChTetrahedronFace(element, id)` for the element nodes `nodes` (indices
    /// in a node table) and the face `face` in 0..4; `None` for another face.
    pub fn new(nodes: [usize; 4], face: usize) -> Option<Self> {
        let ids = *crate::element_load::TETRA_FACE_NODES.get(face)?;
        Some(Self {
            proxy: ContactProxy {
                shape: ProxyShape::Triangle,
                kind: NodeKind::Xyz,
                nodes: ids.map(|i| nodes[i]),
                owns_node: [true; 3],
                owns_edge: [true; 3],
                has_container: false,
            },
            face,
            opposite: nodes[face],
            compiled_quirks: false,
        })
    }

    /// With `true`, [`Self::compute_normal`] gives the compiled node-order
    /// normal.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The `compiled_quirks` flag.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `ComputeNormal(u, v)`: the unit normal of the face, the same at every
    /// (u, v). By default it is turned away from the opposite node of the
    /// element (outward); with `compiled_quirks` it is the node-order normal
    /// of [`Contactable::compute_normal`]. `None` when a node of the element
    /// is missing from `table` or a face node is not an xyz node.
    pub fn compute_normal(&self, table: &[ContactNode], u: f64, v: f64) -> Option<Vec3> {
        let n = self.loadable(table)?.compute_normal(u, v).ok()?;
        let opposite = table.get(self.opposite)?.pos;
        let p0 = table[self.proxy.nodes[0]].pos;
        Some(if !self.compiled_quirks && n.dot(opposite - p0) > 0. {
            n * -1.
        } else {
            n
        })
    }

    /// The face index.
    pub fn face(&self) -> usize {
        self.face
    }

    /// `GetNode(i)`: the node table index of face node `i` in 0..3.
    pub fn node(&self, i: usize) -> Option<usize> {
        self.proxy.nodes.get(i).copied()
    }

    /// `ShapeFunctions(N, r, s)`: [1 - r - s, r, s].
    pub fn shape_functions(r: f64, s: f64) -> [f64; 3] {
        [1. - r - s, r, s]
    }

    /// The loadable view of the face over `table`: `GetLoadableNumCoordsPosLevel`
    /// .. `LoadableGetVariables`, `ComputeNF`, `ComputeNormal` and
    /// `IsTriangleIntegrationNeeded`. `None` when a face node is missing or
    /// is not an xyz node.
    pub fn loadable<'a>(&'a self, table: &'a [ContactNode]) -> Option<Contactable<'a>> {
        self.proxy
            .nodes
            .iter()
            .all(|&i| table.get(i).is_some_and(|n| n.kind == NodeKind::Xyz))
            .then(|| Contactable::new(&self.proxy, table, false, None))?
    }
}

impl<'a> Contactable<'a> {
    pub(crate) fn new(
        proxy: &'a ContactProxy,
        table: &'a [ContactNode],
        compiled_quirks: bool,
        physics_item: Option<usize>,
    ) -> Option<Self> {
        let count = proxy.shape.nodes();
        let get = |i: usize| table.get(proxy.nodes[i.min(count - 1)]);
        Some(Self {
            proxy,
            nodes: [get(0)?, get(1)?, get(2)?],
            compiled_quirks,
            physics_item: if proxy.has_container {
                physics_item
            } else {
                None
            },
        })
    }

    fn count(&self) -> usize {
        self.proxy.shape.nodes()
    }

    fn rot_node_quirk(&self) -> bool {
        self.compiled_quirks
            && self.proxy.shape == ProxyShape::Node
            && self.proxy.kind == NodeKind::XyzRot
    }

    fn rot_segment_quirk(&self) -> bool {
        self.compiled_quirks
            && self.proxy.shape == ProxyShape::Segment
            && self.proxy.kind == NodeKind::XyzRot
    }

    /// The proxy record.
    pub fn proxy(&self) -> &ContactProxy {
        self.proxy
    }

    /// `GetNode(i)`: the index of node i in the node table of the surface.
    pub fn node(&self, i: usize) -> Option<usize> {
        (i < self.count()).then(|| self.proxy.nodes[i])
    }

    /// `GetPos`, `GetPos1`, `GetPos2` and `GetPos3`: the position of node i.
    pub fn pos(&self, i: usize) -> Option<Vec3> {
        (i < self.count()).then(|| self.nodes[i].pos)
    }

    /// `OwnsNode(i)`.
    pub fn owns_node(&self, i: usize) -> Option<bool> {
        (i < self.count()).then(|| self.proxy.owns_node[i])
    }

    /// `OwnsEdge(i)` of a triangle.
    pub fn owns_edge(&self, i: usize) -> Option<bool> {
        (self.proxy.shape == ProxyShape::Triangle && i < 3).then(|| self.proxy.owns_edge[i])
    }

    /// `GetContactSurface` and `GetPhysicsItem`: the physics item of the
    /// container, None for a proxy without one.
    pub fn physics_item(&self) -> Option<usize> {
        self.physics_item
    }

    /// `GetContactSurface` is not null.
    pub fn has_contact_surface(&self) -> bool {
        self.proxy.has_container
    }

    /// `GetContactableType`.
    pub fn contactable_type(&self) -> ContactableType {
        let rot = self.proxy.kind == NodeKind::XyzRot;
        match self.proxy.shape {
            ProxyShape::Node if rot && !self.rot_node_quirk() => ContactableType::One6,
            ProxyShape::Node => ContactableType::One3,
            ProxyShape::Segment if rot => ContactableType::Two66,
            ProxyShape::Segment => ContactableType::Two33,
            ProxyShape::Triangle if rot => ContactableType::Three666,
            ProxyShape::Triangle => ContactableType::Three333,
        }
    }

    /// `CreateConstraintTuple`: the node index and the size of each variable
    /// of the tuple.
    pub fn constraint_tuple(&self) -> Vec<(usize, usize)> {
        (0..self.count())
            .map(|i| (self.proxy.nodes[i], self.proxy.kind.vel_coords()))
            .collect()
    }

    /// `IsContactActive`: always true.
    pub fn is_contact_active(&self) -> bool {
        true
    }

    /// `GetContactableNumCoordsPosLevel`.
    pub fn num_coords_pos(&self) -> usize {
        self.count() * self.proxy.kind.pos_coords()
    }

    /// `GetContactableNumCoordsVelLevel`.
    pub fn num_coords_vel(&self) -> usize {
        self.count() * self.proxy.kind.vel_coords()
    }

    /// `GetContactableMass`: 1 kg, as C++ (a node mass can be zero in a mesh
    /// without lumped masses).
    pub fn contactable_mass(&self) -> f64 {
        1.
    }

    /// `ContactableGetStateBlockPosLevel`.
    pub fn state_block_pos(&self) -> Vec<f64> {
        let mut x = vec![0.; self.num_coords_pos()];
        let step = self.proxy.kind.pos_coords();
        for i in 0..self.count() {
            self.nodes[i].write_pos(&mut x, i * step, !self.rot_node_quirk());
        }
        x
    }

    /// `ContactableGetStateBlockVelLevel`.
    pub fn state_block_vel(&self) -> Vec<f64> {
        let mut w = vec![0.; self.num_coords_vel()];
        let step = self.proxy.kind.vel_coords();
        for i in 0..self.count() {
            self.nodes[i].write_vel(&mut w, i * step, !self.rot_node_quirk());
        }
        w
    }

    fn check(&self, x: &[f64], n: usize) -> Result<(), ContactError> {
        if x.len() != n {
            return Err(ContactError::Length);
        }
        if x.iter().any(|v| !v.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        Ok(())
    }

    /// `ContactableIncrementState`: `x` advanced by the speed increment `dw`.
    pub fn increment_state(&self, x: &[f64], dw: &[f64]) -> Result<Vec<f64>, ContactError> {
        self.check(x, self.num_coords_pos())?;
        self.check(dw, self.num_coords_vel())?;
        let mut x_new = vec![0.; x.len()];
        let (px, pw) = (self.proxy.kind.pos_coords(), self.proxy.kind.vel_coords());
        for (i, node) in self.nodes.iter().take(self.count()).enumerate() {
            node.increment(i * px, &mut x_new, x, i * pw, dw);
        }
        Ok(x_new)
    }

    /// The interpolation weights of the nodes at an absolute point: 1 for a
    /// node, 1 - u and u for a segment (`ComputeUfromP`), 1 - u - v, u and v
    /// for a triangle (`ComputeUVfromP`), all from the node positions.
    fn weights_at(&self, p: Vec3, corners: [Vec3; 3]) -> [f64; 3] {
        match self.proxy.shape {
            ProxyShape::Node => [1., 0., 0.],
            ProxyShape::Segment => {
                let (_, u, _) = crate::math::utils::point_line_distance(p, corners[0], corners[1]);
                [1. - u, u, 0.]
            }
            ProxyShape::Triangle => {
                let (u, v) = triangle_plane_uv(p, corners[0], corners[1], corners[2]);
                [1. - u - v, u, v]
            }
        }
    }

    fn weights(&self, p: Vec3) -> [f64; 3] {
        self.weights_at(p, [self.nodes[0].pos, self.nodes[1].pos, self.nodes[2].pos])
    }

    /// `ComputeUVfromP` of a triangle.
    pub fn compute_uv_from_p(&self, p: Vec3) -> Result<(f64, f64), ContactError> {
        if self.proxy.shape != ProxyShape::Triangle {
            return Err(ContactError::NotTriangle);
        }
        let [_, u, v] = self.weights(p);
        Ok((u, v))
    }

    /// `ComputeUfromP` of a segment, None for the other shapes.
    pub fn compute_u_from_p(&self, p: Vec3) -> Option<f64> {
        (self.proxy.shape == ProxyShape::Segment).then(|| self.weights(p)[1])
    }

    // Offsets of the nodes in a contactable state block.
    fn block_offsets(&self, per_node: usize) -> [usize; 3] {
        match self.count() {
            1 => [0; 3],
            2 if self.rot_segment_quirk() => [0, 3, 0],
            2 => [0, per_node, 0],
            _ => [0, per_node, 2 * per_node],
        }
    }

    fn blend(&self, s: [f64; 3], v: [Vec3; 3]) -> Vec3 {
        match self.count() {
            1 => v[0],
            2 => s[0] * v[0] + s[1] * v[1],
            _ => s[0] * v[0] + s[1] * v[1] + s[2] * v[2],
        }
    }

    /// `GetContactPoint`: the point with the weights of `loc_point` (absolute,
    /// as the reference frame of a proxy is the identity) at the positions of
    /// the state `x`.
    pub fn contact_point(&self, loc_point: Vec3, x: &[f64]) -> Result<Vec3, ContactError> {
        self.check(x, self.num_coords_pos())?;
        let o = self.block_offsets(self.proxy.kind.pos_coords());
        Ok(self.blend(self.weights(loc_point), o.map(|k| vec3(x, k))))
    }

    /// `GetContactPointSpeed(loc_point, state_x, state_w)`: the speed of the
    /// point from the speeds `w`.
    pub fn contact_point_speed(
        &self,
        loc_point: Vec3,
        x: &[f64],
        w: &[f64],
    ) -> Result<Vec3, ContactError> {
        self.check(x, self.num_coords_pos())?;
        self.check(w, self.num_coords_vel())?;
        let o = self.block_offsets(self.proxy.kind.vel_coords());
        Ok(self.blend(self.weights(loc_point), o.map(|k| vec3(w, k))))
    }

    /// `GetContactPointSpeed(abs_point)`: from the node speeds.
    pub fn contact_point_speed_abs(&self, abs_point: Vec3) -> Vec3 {
        self.blend(self.weights(abs_point), self.nodes.map(|n| n.pos_dt))
    }

    /// `GetCollisionModelFrame`: the node position (and rotation of an xyzrot
    /// node) for a node proxy, the identity for segments and triangles.
    pub fn collision_model_frame(&self) -> Coordsys {
        match self.proxy.shape {
            ProxyShape::Node if self.proxy.kind == NodeKind::XyzRot => {
                Coordsys::new(self.nodes[0].pos, self.nodes[0].rot)
            }
            ProxyShape::Node => Coordsys::new(self.nodes[0].pos, Quat::IDENTITY),
            _ => Coordsys::IDENTITY,
        }
    }

    /// `ContactForceLoadResidual_F`: add the force `f` at `abs_point` to the
    /// system residual `r`, split by the weights; segments and triangles of
    /// xyzrot nodes also add the torque `t`, split alike, in node axes.
    pub fn load_residual_f(
        &self,
        f: Vec3,
        t: Vec3,
        abs_point: Vec3,
        r: &mut [f64],
    ) -> Result<(), ContactError> {
        if !(f.is_finite() && t.is_finite() && abs_point.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        let rot = self.proxy.kind == NodeKind::XyzRot && self.proxy.shape != ProxyShape::Node;
        let width = if rot { 6 } else { 3 };
        if (0..self.count()).any(|i| self.nodes[i].offset_w + width > r.len()) {
            return Err(ContactError::Index);
        }
        let s = self.weights(abs_point);
        if self.proxy.shape == ProxyShape::Node {
            add(r, self.nodes[0].offset_w, f);
            return Ok(());
        }
        for i in 0..self.count() {
            add(r, self.nodes[i].offset_w, f * s[i]);
        }
        if rot && t != Vec3::ZERO {
            for i in 0..self.count() {
                let node = self.nodes[i];
                let local = Coordsys::new(node.pos, node.rot).inverse_transform_direction(t * s[i]);
                add(r, node.offset_w + 3, local);
            }
        }
        Ok(())
    }

    /// `ContactComputeQ`: the generalized force of `f` and `t` at `point` for
    /// the state `x`, written into `q` from `offset`, with the weights of the
    /// point at the positions of `x`.
    pub fn compute_q(
        &self,
        f: Vec3,
        t: Vec3,
        point: Vec3,
        x: &[f64],
        q: &mut [f64],
        offset: usize,
    ) -> Result<(), ContactError> {
        self.check(x, self.num_coords_pos())?;
        if !(f.is_finite() && t.is_finite() && point.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        let nvel = if self.proxy.shape == ProxyShape::Node {
            3
        } else {
            self.num_coords_vel()
        };
        if offset.saturating_add(nvel) > q.len() {
            return Err(ContactError::Index);
        }
        if self.proxy.shape == ProxyShape::Node {
            put(q, offset, f);
            return Ok(());
        }
        let (px, pw) = (self.proxy.kind.pos_coords(), self.proxy.kind.vel_coords());
        let o = self.block_offsets(px);
        let s = self.weights_at(point, o.map(|k| vec3(x, k)));
        let qo = if self.rot_segment_quirk() {
            [0, 3, 0]
        } else {
            [0, pw, 2 * pw]
        };
        for i in 0..self.count() {
            put(q, offset + qo[i], f * s[i]);
        }
        if self.proxy.shape == ProxyShape::Segment
            && self.proxy.kind == NodeKind::XyzRot
            && !self.compiled_quirks
            && t == Vec3::ZERO
        {
            put(q, offset + 3, Vec3::ZERO);
            put(q, offset + 9, Vec3::ZERO);
        }
        if self.proxy.kind == NodeKind::XyzRot && t != Vec3::ZERO {
            for i in 0..self.count() {
                let c = Coordsys::new(
                    vec3(x, i * px),
                    Quat::new(x[i * px + 3], x[i * px + 4], x[i * px + 5], x[i * px + 6]),
                );
                put(
                    q,
                    offset + i * pw + 3,
                    c.inverse_transform_direction(t * s[i]),
                );
            }
        }
        Ok(())
    }

    /// `ComputeJacobianForContactPart`: the rows of the contact axes (the
    /// columns of `contact_plane`: normal, U, V), negated for the first object
    /// of a contact (`second` false), weighted per node. Rotation speeds get
    /// zero entries.
    pub fn jacobian_for_contact_part(
        &self,
        abs_point: Vec3,
        contact_plane: [Vec3; 3],
        second: bool,
    ) -> Result<ContactJacobian, ContactError> {
        if !(abs_point.is_finite() && contact_plane.iter().all(|c| c.is_finite())) {
            return Err(ContactError::NonFinite);
        }
        let axes = if second {
            contact_plane
        } else {
            contact_plane.map(|c| c * -1.)
        };
        let s = self.weights(abs_point);
        let pw = self.proxy.kind.vel_coords();
        let mut rows = [
            vec![0.; self.num_coords_vel()],
            vec![0.; self.num_coords_vel()],
            vec![0.; self.num_coords_vel()],
        ];
        for (row, axis) in rows.iter_mut().zip(axes) {
            for (i, si) in s.iter().take(self.count()).enumerate() {
                let a = if self.proxy.shape == ProxyShape::Node {
                    axis
                } else {
                    axis * *si
                };
                put(row, i * pw, a);
            }
        }
        let [n, u, v] = rows;
        Ok(ContactJacobian { n, u, v })
    }

    fn triangle(&self) -> Result<(), ContactError> {
        if self.proxy.shape == ProxyShape::Triangle {
            Ok(())
        } else {
            Err(ContactError::NotTriangle)
        }
    }

    /// `GetLoadableNumCoordsPosLevel` of a triangle (9 or 21).
    pub fn loadable_num_coords_pos(&self) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(self.num_coords_pos())
    }

    /// `GetLoadableNumCoordsVelLevel` of a triangle (9 or 18).
    pub fn loadable_num_coords_vel(&self) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(self.num_coords_vel())
    }

    /// `LoadableGetStateBlockPosLevel`: the positions (and rotations) of the
    /// three nodes, written into `x` from `offset`.
    pub fn loadable_state_block_pos(
        &self,
        offset: usize,
        x: &mut [f64],
    ) -> Result<(), ContactError> {
        self.triangle()?;
        if offset.saturating_add(self.num_coords_pos()) > x.len() {
            return Err(ContactError::Index);
        }
        let step = self.proxy.kind.pos_coords();
        for (i, node) in self.nodes.iter().enumerate() {
            node.write_pos(x, offset + i * step, true);
        }
        Ok(())
    }

    /// `LoadableGetStateBlockVelLevel`.
    pub fn loadable_state_block_vel(
        &self,
        offset: usize,
        w: &mut [f64],
    ) -> Result<(), ContactError> {
        self.triangle()?;
        if offset.saturating_add(self.num_coords_vel()) > w.len() {
            return Err(ContactError::Index);
        }
        let step = self.proxy.kind.vel_coords();
        for (i, node) in self.nodes.iter().enumerate() {
            node.write_vel(w, offset + i * step, true);
        }
        Ok(())
    }

    /// `LoadableStateIncrement`: `x_new` = `x` advanced by `dv`, for the block
    /// at `off_x` of the positions and `off_v` of the speeds.
    pub fn loadable_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Result<(), ContactError> {
        self.triangle()?;
        let (px, pw) = (self.proxy.kind.pos_coords(), self.proxy.kind.vel_coords());
        if x.len() != x_new.len()
            || off_x.saturating_add(3 * px) > x.len()
            || off_v.saturating_add(3 * pw) > dv.len()
        {
            return Err(ContactError::Index);
        }
        if x.iter().chain(dv).any(|v| !v.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        for (i, node) in self.nodes.iter().enumerate() {
            node.increment(off_x + i * px, x_new, x, off_v + i * pw, dv);
        }
        Ok(())
    }

    /// `GetNumFieldCoords`: 3, or 6 (force and torque) on xyzrot nodes.
    pub fn num_field_coords(&self) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(self.proxy.kind.vel_coords())
    }

    /// `GetNumSubBlocks`: one per node.
    pub fn num_sub_blocks(&self) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(3)
    }

    /// `GetSubBlockOffset`: the speed offset of node `n`, 0 past the last.
    pub fn sub_block_offset(&self, n: usize) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(if n < 3 { self.nodes[n].offset_w } else { 0 })
    }

    /// `GetSubBlockSize`: 3 or 6 for every block.
    pub fn sub_block_size(&self, _n: usize) -> Result<usize, ContactError> {
        self.triangle()?;
        Ok(self.proxy.kind.vel_coords())
    }

    /// `IsSubBlockActive`: whether node `n` is free, false past the last.
    pub fn is_sub_block_active(&self, n: usize) -> Result<bool, ContactError> {
        self.triangle()?;
        Ok(n < 3 && !self.nodes[n].fixed)
    }

    /// `LoadableGetVariables`: the node index of each variable.
    pub fn loadable_variables(&self) -> Result<Vec<usize>, ContactError> {
        self.triangle()?;
        Ok(self.proxy.nodes.to_vec())
    }

    /// `ComputeNF`: `Q = N' F` at the triangle coordinates (`u`, `v`) and the
    /// determinant of the Jacobian (twice the area). `f` has the field
    /// coordinates (force, and torque on xyzrot nodes).
    pub fn compute_nf(&self, u: f64, v: f64, f: &[f64]) -> Result<(Vec<f64>, f64), ContactError> {
        self.triangle()?;
        self.check(f, self.proxy.kind.vel_coords())?;
        if !(u.is_finite() && v.is_finite()) {
            return Err(ContactError::NonFinite);
        }
        let n = [1. - u - v, u, v];
        let [p0, p1, p2] = self.nodes.map(|n| n.pos);
        let det_j = length((p2 - p0).cross(p1 - p0));
        let pw = self.proxy.kind.vel_coords();
        let mut q = vec![0.; 3 * pw];
        for i in 0..3 {
            for (j, value) in f.iter().enumerate() {
                q[i * pw + j] = n[i] * value;
            }
        }
        Ok((q, det_j))
    }

    /// `ComputeNormal`: the unit normal of the node winding at any (u, v).
    pub fn compute_normal(&self, _u: f64, _v: f64) -> Result<Vec3, ContactError> {
        self.triangle()?;
        let [p0, p1, p2] = self.nodes.map(|n| n.pos);
        Ok(normalized((p1 - p0).cross(p2 - p0)))
    }

    /// `IsTriangleIntegrationNeeded`: true.
    pub fn is_triangle_integration_needed(&self) -> Result<bool, ContactError> {
        self.triangle()?;
        Ok(true)
    }
}
