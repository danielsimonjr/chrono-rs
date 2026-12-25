// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChContactSurface` and its three subclasses `ChContactSurfaceNodeCloud`,
//! `ChContactSurfaceSegmentSet` and `ChContactSurfaceMesh`, as one container of
//! nodes and proxies with the kind of the C++ class.

use super::{ContactNode, ContactProxy, Contactable, NodeKind, ProxyShape, MAX_OFFSET};
use crate::collision::{
    model::CollisionModel,
    shape::{CollisionShape, ConnectedTriangle, SegmentShape, ShapeGeometry},
};
use crate::geometry::Aabb;
use crate::math::{Frame, Vec3};
use crate::physics::contact_material::ContactMaterial;
use std::collections::{BTreeMap, BTreeSet};

/// Largest node table of one surface.
pub const MAX_NODES: usize = 100_000;
/// Largest number of proxies of one surface.
pub const MAX_PROXIES: usize = 200_000;
/// `ChContactSurfaceNodeCloud::AddNode` default point radius, m.
pub const DEFAULT_POINT_RADIUS: f64 = 0.001;

/// A beam element of a mesh as `ChContactSurfaceSegmentSet::AddAllSegments`
/// reads it, by the node indices of the surface table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BeamElement {
    /// `ChElementCableANCF`: nodes A and B (xyz nodes).
    Cable([usize; 2]),
    /// `ChElementBeamANCF_3243`: nodes A and B.
    Ancf3243([usize; 2]),
    /// `ChElementBeamANCF_3333`: nodes A, B and the middle node C, giving the
    /// segments A-C and C-B.
    Ancf3333([usize; 3]),
    /// `ChElementBeamEuler`: nodes A and B (xyzrot nodes).
    Euler([usize; 2]),
}

impl BeamElement {
    fn segments(self) -> (Vec<[usize; 2]>, bool) {
        match self {
            Self::Cable(n) | Self::Ancf3243(n) => (vec![n], false),
            Self::Ancf3333([a, b, c]) => (vec![[a, c], [c, b]], false),
            Self::Euler(n) => (vec![n], true),
        }
    }
}

/// Which C++ subclass a surface is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceKind {
    NodeCloud,
    SegmentSet,
    Mesh,
}

/// Errors of the surface edits. A rejected call leaves the surface unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceError {
    /// A node index past the table, or nodes of different kinds.
    Node,
    /// A proxy index past the list.
    Proxy,
    /// A shape that this kind of surface does not hold.
    Kind,
    /// A value that is not finite, or a negative radius.
    Value,
    /// More than [`MAX_NODES`] nodes or [`MAX_PROXIES`] proxies.
    Limit,
}

/// The output of `OutputSimpleMesh`: vertices with their speeds, faces as
/// indices into the vertex list, and the node and edge ownership of each face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SimpleMesh {
    pub vert_pos: Vec<Vec3>,
    pub vert_vel: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
    pub owns_node: Vec<[bool; 3]>,
    pub owns_edge: Vec<[bool; 3]>,
}

/// A contact surface of an FEA mesh: the node table, the proxies with the
/// radius of their collision shape (the point radius of a cloud node, the
/// sweep radius of a segment or triangle), the wing node of each triangle
/// edge, the contact material, the owner physics item and the collision family.
#[derive(Clone, Debug)]
pub struct ContactSurface {
    kind: SurfaceKind,
    material: Option<ContactMaterial>,
    physics_item: Option<usize>,
    self_collide: bool,
    collision_family: i32,
    nodes: Vec<ContactNode>,
    proxies: Vec<ContactProxy>,
    radius: Vec<f64>,
    wings: Vec<[Option<usize>; 3]>,
    families: Vec<Option<i32>>,
    compiled_quirks: bool,
}

impl ContactSurface {
    /// `ChContactSurface(material, mesh)` of the given kind: no nodes, self
    /// collisions enabled.
    pub fn new(
        kind: SurfaceKind,
        material: Option<ContactMaterial>,
        physics_item: Option<usize>,
    ) -> Self {
        Self {
            kind,
            material,
            physics_item,
            self_collide: true,
            collision_family: 0,
            nodes: Vec::new(),
            proxies: Vec::new(),
            radius: Vec::new(),
            wings: Vec::new(),
            families: Vec::new(),
            compiled_quirks: false,
        }
    }

    /// Reproduce the defects of the compiled proxies (see the module text of
    /// [`super`]).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    pub fn kind(&self) -> SurfaceKind {
        self.kind
    }

    /// `GetMaterialSurface`.
    pub fn material(&self) -> Option<&ContactMaterial> {
        self.material.as_ref()
    }

    /// `GetPhysicsItem`.
    pub fn physics_item(&self) -> Option<usize> {
        self.physics_item
    }

    /// `SetPhysicsItem`.
    pub fn set_physics_item(&mut self, item: Option<usize>) {
        self.physics_item = item;
    }

    /// `DisableSelfCollisions`: proxies added after this call share `family`
    /// and do not collide within it. A family outside 0..15 is rejected.
    pub fn disable_self_collisions(&mut self, family: i32) -> Result<(), SurfaceError> {
        if !(0..15).contains(&family) {
            return Err(SurfaceError::Value);
        }
        self.self_collide = false;
        self.collision_family = family;
        Ok(())
    }

    /// Whether self collisions are enabled (the default).
    pub fn self_collide(&self) -> bool {
        self.self_collide
    }

    /// The collision family of `DisableSelfCollisions`.
    pub fn collision_family(&self) -> i32 {
        self.collision_family
    }

    /// Add a node to the node table and return its index.
    pub fn add_node(&mut self, node: ContactNode) -> Result<usize, SurfaceError> {
        if !node.is_valid() {
            return Err(SurfaceError::Value);
        }
        if self.nodes.len() >= MAX_NODES {
            return Err(SurfaceError::Limit);
        }
        self.nodes.push(node);
        Ok(self.nodes.len() - 1)
    }

    /// The node table.
    pub fn nodes(&self) -> &[ContactNode] {
        &self.nodes
    }

    /// Replace the state of node `i`; its kind cannot change.
    pub fn set_node(&mut self, i: usize, node: ContactNode) -> Result<(), SurfaceError> {
        let old = self.nodes.get(i).ok_or(SurfaceError::Node)?;
        if old.kind != node.kind {
            return Err(SurfaceError::Node);
        }
        if !node.is_valid() {
            return Err(SurfaceError::Value);
        }
        self.nodes[i] = node;
        Ok(())
    }

    /// The proxies in the order of their addition.
    pub fn proxies(&self) -> &[ContactProxy] {
        &self.proxies
    }

    /// The radius of the collision shape of proxy `i`.
    pub fn radius(&self, i: usize) -> Option<f64> {
        self.radius.get(i).copied()
    }

    /// The wing node of each edge of triangle `i` as its connected triangle
    /// shape holds it (`eP1`..`eP3`). An edge that [`ContactSurface::add_face`]
    /// got no wing node for has its own first vertex.
    pub fn wing_nodes(&self, i: usize) -> Option<[usize; 3]> {
        let p = self
            .proxies
            .get(i)
            .filter(|p| p.shape == ProxyShape::Triangle)?;
        let w = self.wings[i];
        Some([
            w[0].unwrap_or(p.nodes[0]),
            w[1].unwrap_or(p.nodes[1]),
            w[2].unwrap_or(p.nodes[2]),
        ])
    }

    /// A view of proxy `i`.
    pub fn contactable(&self, i: usize) -> Option<Contactable<'_>> {
        Contactable::new(
            self.proxies.get(i)?,
            &self.nodes,
            self.compiled_quirks,
            self.physics_item,
        )
    }

    fn kind_of(&self, ids: &[usize]) -> Result<NodeKind, SurfaceError> {
        let kind = self
            .nodes
            .get(*ids.first().ok_or(SurfaceError::Node)?)
            .ok_or(SurfaceError::Node)?
            .kind;
        if ids
            .iter()
            .any(|&i| self.nodes.get(i).map(|n| n.kind) != Some(kind))
        {
            return Err(SurfaceError::Node);
        }
        Ok(kind)
    }

    fn push(
        &mut self,
        shape: ProxyShape,
        ids: &[usize],
        radius: f64,
        wings: [Option<usize>; 3],
    ) -> Result<usize, SurfaceError> {
        let kind = self.kind_of(ids)?;
        if !(radius.is_finite() && radius >= 0.) {
            return Err(SurfaceError::Value);
        }
        if wings
            .iter()
            .flatten()
            .any(|&w| self.nodes.get(w).map(|n| n.kind) != Some(kind))
        {
            return Err(SurfaceError::Node);
        }
        if self.proxies.len() >= MAX_PROXIES {
            return Err(SurfaceError::Limit);
        }
        let mut nodes = [ids[0]; 3];
        nodes[..ids.len()].copy_from_slice(ids);
        self.proxies.push(ContactProxy {
            shape,
            kind,
            nodes,
            owns_node: [true; 3],
            owns_edge: [true; 3],
            has_container: true,
        });
        self.radius.push(radius);
        self.wings.push(wings);
        self.families
            .push((!self.self_collide).then_some(self.collision_family));
        Ok(self.proxies.len() - 1)
    }

    /// `ChContactSurfaceNodeCloud::AddNode`: a point proxy of node `node`
    /// with the point radius `radius` (default [`DEFAULT_POINT_RADIUS`]).
    pub fn add_cloud_node(&mut self, node: usize, radius: f64) -> Result<usize, SurfaceError> {
        if self.kind != SurfaceKind::NodeCloud {
            return Err(SurfaceError::Kind);
        }
        self.push(ProxyShape::Node, &[node], radius, [None; 3])
    }

    /// `ChContactSurfaceNodeCloud::AddNodesFromNodeSet`: a point proxy of each
    /// listed node. All or nothing.
    pub fn add_nodes_from_node_set(
        &mut self,
        nodes: &[usize],
        radius: f64,
    ) -> Result<(), SurfaceError> {
        if self.kind != SurfaceKind::NodeCloud {
            return Err(SurfaceError::Kind);
        }
        if nodes.iter().any(|&n| n >= self.nodes.len()) || !(radius.is_finite() && radius >= 0.) {
            return Err(SurfaceError::Node);
        }
        if nodes.len() > MAX_PROXIES - self.proxies.len() {
            return Err(SurfaceError::Limit);
        }
        for &n in nodes {
            self.push(ProxyShape::Node, &[n], radius, [None; 3])?;
        }
        Ok(())
    }

    /// `ChContactSurfaceNodeCloud::AddAllNodes`: a point proxy of every node
    /// of the table, in table order.
    pub fn add_all_nodes(&mut self, radius: f64) -> Result<(), SurfaceError> {
        let all: Vec<usize> = (0..self.nodes.len()).collect();
        self.add_nodes_from_node_set(&all, radius)
    }

    /// `ChContactSurfaceSegmentSet::AddSegment`: a segment of two nodes with
    /// their ownership and the sweep radius.
    pub fn add_segment(
        &mut self,
        nodes: [usize; 2],
        owns: [bool; 2],
        radius: f64,
    ) -> Result<usize, SurfaceError> {
        if self.kind != SurfaceKind::SegmentSet {
            return Err(SurfaceError::Kind);
        }
        let i = self.push(ProxyShape::Segment, &nodes, radius, [None; 3])?;
        self.proxies[i].owns_node[..2].copy_from_slice(&owns);
        Ok(i)
    }

    /// `ChContactSurfaceSegmentSet::AddAllSegments`: the segments of the beam
    /// elements of a mesh, in element order. The xyz segments come first, then
    /// the xyzrot ones; a segment owns each end node that no earlier segment of
    /// its kind owns. All or nothing.
    pub fn add_all_segments(
        &mut self,
        elements: &[BeamElement],
        radius: f64,
    ) -> Result<(), SurfaceError> {
        if self.kind != SurfaceKind::SegmentSet {
            return Err(SurfaceError::Kind);
        }
        if elements.len() > (MAX_PROXIES - self.proxies.len()) / 2
            || !(radius.is_finite() && radius >= 0.)
        {
            return Err(SurfaceError::Limit);
        }
        let mut segments = Vec::new();
        for e in elements {
            let (pairs, rot) = e.segments();
            for s in pairs {
                if self.kind_of(&s)? != if rot { NodeKind::XyzRot } else { NodeKind::Xyz } {
                    return Err(SurfaceError::Node);
                }
                segments.push((s, rot));
            }
        }
        for rot in [false, true] {
            let mut assigned = BTreeSet::new();
            for (s, _) in segments.iter().filter(|(_, r)| *r == rot) {
                let owns = [assigned.insert(s[0]), assigned.insert(s[1])];
                self.add_segment(*s, owns, radius)?;
            }
        }
        Ok(())
    }

    /// `ChContactSurfaceMesh::AddFace`: a triangle of three nodes, the wing
    /// node across each edge (None: the shape takes the first vertex of the edge), its
    /// node and edge ownership and the sweep radius.
    pub fn add_face(
        &mut self,
        nodes: [usize; 3],
        wings: [Option<usize>; 3],
        owns_node: [bool; 3],
        owns_edge: [bool; 3],
        radius: f64,
    ) -> Result<usize, SurfaceError> {
        if self.kind != SurfaceKind::Mesh {
            return Err(SurfaceError::Kind);
        }
        let i = self.push(ProxyShape::Triangle, &nodes, radius, wings)?;
        self.proxies[i].owns_node = owns_node;
        self.proxies[i].owns_edge = owns_edge;
        Ok(i)
    }

    /// `AddFacesFromTripletsXYZ` (and its xyzrot and field forms): faces of
    /// node triples with the winged edges of shared edges. A face owns each
    /// node and each edge that no earlier face owns; the wing node of an edge
    /// shared by two faces is the far vertex of the other face, and that of a free
    /// edge the vertex of the triangle across it. All or nothing.
    pub fn add_faces_from_triplets(
        &mut self,
        triangles: &[[usize; 3]],
        radius: f64,
    ) -> Result<(), SurfaceError> {
        if self.kind != SurfaceKind::Mesh {
            return Err(SurfaceError::Kind);
        }
        if triangles.len() > MAX_PROXIES - self.proxies.len()
            || !(radius.is_finite() && radius >= 0.)
        {
            return Err(SurfaceError::Limit);
        }
        for t in triangles {
            self.kind_of(t)?;
        }
        let key = |a: usize, b: usize| if a > b { (b, a) } else { (a, b) };
        let edges = |t: &[usize; 3]| [key(t[0], t[1]), key(t[1], t[2]), key(t[2], t[0])];
        // Faces of each edge in insertion order, as the C++ multimap.
        let mut edge_faces: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (it, t) in triangles.iter().enumerate() {
            for e in edges(t) {
                edge_faces.entry(e).or_default().push(it);
            }
        }
        // The first two faces of each edge, and whether its owner is taken.
        let mut winged: BTreeMap<(usize, usize), (bool, Option<usize>)> = edge_faces
            .iter()
            .map(|(&e, f)| (e, (true, f.get(1).copied())))
            .collect();
        let mut added = BTreeSet::new();
        for (it, t) in triangles.iter().enumerate() {
            let mut wings = [None; 3];
            let mut owns_edge = [false; 3];
            for (k, e) in edges(t).into_iter().enumerate() {
                let neighbor = edge_faces[&e].iter().copied().find(|&f| f != it);
                let (free, second) = winged[&e];
                owns_edge[k] = free;
                // The far vertex of the first other face across the edge.
                let wing = neighbor.map(|f| {
                    let other = triangles[f];
                    let mut w = other[0];
                    for &v in &other[1..] {
                        if v != e.0 && v != e.1 {
                            w = v;
                        }
                    }
                    w
                });
                wings[k] = second.and(wing).or(Some(t[(k + 2) % 3]));
            }
            let owns_node = [
                !added.contains(&t[0]),
                !added.contains(&t[1]),
                !added.contains(&t[2]),
            ];
            let i = self.push(ProxyShape::Triangle, t, radius, wings)?;
            self.proxies[i].owns_node = owns_node;
            self.proxies[i].owns_edge = owns_edge;
            added.extend(t.iter().copied());
            for e in edges(t) {
                if let Some(w) = winged.get_mut(&e) {
                    w.0 = false;
                }
            }
        }
        Ok(())
    }

    /// `ConstructFromTrimesh`: an xyz node at each vertex (at rest, free, at
    /// offset zero) and the faces of the mesh, as `AddFacesFromTripletsXYZ`.
    /// All or nothing.
    pub fn construct_from_trimesh(
        &mut self,
        vertices: &[Vec3],
        faces: &[[usize; 3]],
        radius: f64,
    ) -> Result<(), SurfaceError> {
        if self.kind != SurfaceKind::Mesh {
            return Err(SurfaceError::Kind);
        }
        if vertices.len() > MAX_NODES - self.nodes.len()
            || faces.len() > MAX_PROXIES - self.proxies.len()
        {
            return Err(SurfaceError::Limit);
        }
        if vertices.iter().any(|v| !v.is_finite()) || !(radius.is_finite() && radius >= 0.) {
            return Err(SurfaceError::Value);
        }
        if faces.iter().flatten().any(|&i| i >= vertices.len()) {
            return Err(SurfaceError::Node);
        }
        let base = self.nodes.len();
        let mut trial = self.clone();
        for &v in vertices {
            trial.add_node(ContactNode::new(NodeKind::Xyz, v))?;
        }
        let shifted: Vec<[usize; 3]> = faces.iter().map(|f| f.map(|i| i + base)).collect();
        trial.add_faces_from_triplets(&shifted, radius)?;
        *self = trial;
        Ok(())
    }

    /// `SetNodes`: the nodes of proxy `i`, of its kind and count.
    pub fn set_nodes(&mut self, i: usize, nodes: &[usize]) -> Result<(), SurfaceError> {
        let p = self.proxies.get(i).ok_or(SurfaceError::Proxy)?;
        if nodes.len() != p.shape.nodes() || self.kind_of(nodes)? != p.kind {
            return Err(SurfaceError::Node);
        }
        self.proxies[i].nodes[..nodes.len()].copy_from_slice(nodes);
        Ok(())
    }

    /// `SetNodeOwnership` of proxy `i` (the first one or two flags for a node
    /// or segment).
    pub fn set_node_ownership(&mut self, i: usize, owns: [bool; 3]) -> Result<(), SurfaceError> {
        self.proxies
            .get_mut(i)
            .ok_or(SurfaceError::Proxy)?
            .owns_node = owns;
        Ok(())
    }

    /// `SetEdgeOwnership` of triangle `i`.
    pub fn set_edge_ownership(&mut self, i: usize, owns: [bool; 3]) -> Result<(), SurfaceError> {
        let p = self.proxies.get_mut(i).ok_or(SurfaceError::Proxy)?;
        if p.shape != ProxyShape::Triangle {
            return Err(SurfaceError::Kind);
        }
        p.owns_edge = owns;
        Ok(())
    }

    /// `SetContactSurface`: attach proxy `i` to this surface or detach it
    /// (a null container, with no physics item).
    pub fn set_contact_surface(&mut self, i: usize, attached: bool) -> Result<(), SurfaceError> {
        self.proxies
            .get_mut(i)
            .ok_or(SurfaceError::Proxy)?
            .has_container = attached;
        Ok(())
    }

    fn of(&self, shape: ProxyShape, kind: NodeKind) -> Vec<usize> {
        (0..self.proxies.len())
            .filter(|&i| self.proxies[i].shape == shape && self.proxies[i].kind == kind)
            .collect()
    }

    /// `GetNodes`: the proxies of the xyz cloud nodes.
    pub fn cloud_nodes(&self) -> Vec<usize> {
        self.of(ProxyShape::Node, NodeKind::Xyz)
    }

    /// `GetNodesRot`.
    pub fn cloud_nodes_rot(&self) -> Vec<usize> {
        self.of(ProxyShape::Node, NodeKind::XyzRot)
    }

    /// `GetNodesField`.
    pub fn cloud_nodes_field(&self) -> Vec<usize> {
        self.of(ProxyShape::Node, NodeKind::FieldXyz)
    }

    /// `GetNumNodes`: the number of xyz cloud nodes.
    pub fn num_cloud_nodes(&self) -> usize {
        self.cloud_nodes().len()
    }

    /// `GetNumNodesRot`.
    pub fn num_cloud_nodes_rot(&self) -> usize {
        self.cloud_nodes_rot().len()
    }

    /// `GetNode(n)`: the proxy of the n-th xyz cloud node.
    pub fn cloud_node(&self, n: usize) -> Option<usize> {
        self.cloud_nodes().get(n).copied()
    }

    /// `GetNodeRot(n)`.
    pub fn cloud_node_rot(&self, n: usize) -> Option<usize> {
        self.cloud_nodes_rot().get(n).copied()
    }

    /// `GetSegmentsXYZ`.
    pub fn segments_xyz(&self) -> Vec<usize> {
        self.of(ProxyShape::Segment, NodeKind::Xyz)
    }

    /// `GetSegmentsXYZRot`.
    pub fn segments_xyz_rot(&self) -> Vec<usize> {
        self.of(ProxyShape::Segment, NodeKind::XyzRot)
    }

    /// `GetNumSegments`.
    pub fn num_segments(&self) -> usize {
        self.proxies
            .iter()
            .filter(|p| p.shape == ProxyShape::Segment)
            .count()
    }

    /// `GetTrianglesXYZ`.
    pub fn triangles_xyz(&self) -> Vec<usize> {
        self.of(ProxyShape::Triangle, NodeKind::Xyz)
    }

    /// `GetTrianglesXYZRot`.
    pub fn triangles_xyz_rot(&self) -> Vec<usize> {
        self.of(ProxyShape::Triangle, NodeKind::XyzRot)
    }

    /// The triangles of field nodes.
    pub fn triangles_field(&self) -> Vec<usize> {
        self.of(ProxyShape::Triangle, NodeKind::FieldXyz)
    }

    /// `GetNumTriangles`: the xyz and xyzrot triangles, as C++ (it leaves out
    /// the field triangles).
    pub fn num_triangles(&self) -> usize {
        self.triangles_xyz().len() + self.triangles_xyz_rot().len()
    }

    // The faces in the order of the C++ lists: xyz, xyzrot, field.
    fn faces_by_kind(&self) -> Vec<usize> {
        let mut f = self.triangles_xyz();
        f.extend(self.triangles_xyz_rot());
        f.extend(self.triangles_field());
        f
    }

    /// `GetNumVertices`: the distinct nodes of all triangles.
    pub fn num_vertices(&self) -> usize {
        self.faces_by_kind()
            .iter()
            .flat_map(|&i| self.proxies[i].nodes)
            .collect::<BTreeSet<_>>()
            .len()
    }

    /// `GetAABB`: the box of the proxy node positions, the empty box (minimum
    /// at the largest double, maximum at the lowest) without proxies.
    pub fn aabb(&self) -> Aabb {
        let mut b = Aabb::default();
        for p in &self.proxies {
            for &n in &p.nodes[..p.shape.nodes()] {
                b.include(self.nodes[n].pos);
            }
        }
        b
    }

    /// The node table index of each vertex of [`Self::output_simple_mesh`],
    /// numbered by first appearance over the xyz, xyzrot and field triangles,
    /// with the map from node to vertex.
    pub fn vertex_order(&self) -> (Vec<usize>, BTreeMap<usize, usize>) {
        let mut order = Vec::new();
        let mut index: BTreeMap<usize, usize> = BTreeMap::new();
        for &f in &self.faces_by_kind() {
            for &n in &self.proxies[f].nodes {
                index.entry(n).or_insert_with(|| {
                    order.push(n);
                    order.len() - 1
                });
            }
        }
        (order, index)
    }

    /// `OutputSimpleMesh`: the triangles as an indexed mesh. Vertices come
    /// in the order of first use by the xyz faces, then the xyzrot faces,
    /// then the field faces.
    pub fn output_simple_mesh(&self) -> SimpleMesh {
        let mut out = SimpleMesh::default();
        let (order, index) = self.vertex_order();
        for &n in &order {
            out.vert_pos.push(self.nodes[n].pos);
            out.vert_vel.push(self.nodes[n].pos_dt);
        }
        for &f in &self.faces_by_kind() {
            let p = &self.proxies[f];
            out.triangles.push(p.nodes.map(|n| index[&n]));
            out.owns_node.push(p.owns_node);
            out.owns_edge.push(p.owns_edge);
        }
        out
    }

    /// The collision model of proxy `i` at the current node positions (the
    /// work of `SyncCollisionModels`): a point shape at the origin of the
    /// node frame for a cloud node, a segment for a segment, a connected
    /// triangle with the [`ContactSurface::wing_nodes`] for a triangle; with the surface family when self collisions
    /// were disabled before the proxy was added.
    pub fn collision_model(&self, i: usize) -> Option<CollisionModel> {
        let p = self.proxies.get(i)?;
        let r = self.radius[i];
        let pos = |k: usize| self.nodes[p.nodes[k]].pos;
        let geometry = match p.shape {
            ProxyShape::Node => ShapeGeometry::Point {
                point: Vec3::ZERO,
                radius: r,
            },
            ProxyShape::Segment => ShapeGeometry::Segment(SegmentShape {
                points: [pos(0), pos(1)],
                owns: [p.owns_node[0], p.owns_node[1]],
                radius: r,
            }),
            ProxyShape::Triangle => {
                let w = self.wing_nodes(i)?;
                ShapeGeometry::ConnectedTriangle(ConnectedTriangle {
                    vertices: [pos(0), pos(1), pos(2)],
                    neighbors: w.map(|n| Some(self.nodes[n].pos)),
                    owns_vertex: p.owns_node,
                    owns_edge: p.owns_edge,
                    sphere_radius: r,
                })
            }
        };
        let mut model = CollisionModel::default();
        let frame = match p.shape {
            ProxyShape::Node => {
                let c = self.contactable(i)?.collision_model_frame();
                Frame::new(c.position, c.rotation)
            }
            _ => Frame::IDENTITY,
        };
        model.add_shape(CollisionShape::new(geometry, self.material)?, frame);
        if let Some(family) = self.families[i] {
            model.set_family(family);
            model.disallow_collisions_with(family);
        }
        model.set_contactable(Some(i));
        Some(model)
    }

    /// The collision models of all proxies, in proxy order.
    pub fn collision_models(&self) -> Vec<CollisionModel> {
        (0..self.proxies.len())
            .filter_map(|i| self.collision_model(i))
            .collect()
    }

    /// Check the offsets of the node table against a system of `n` speed
    /// coordinates.
    pub fn offsets_fit(&self, n: usize) -> bool {
        n <= MAX_OFFSET
            && self
                .nodes
                .iter()
                .all(|node| node.offset_w + node.kind.vel_coords() <= n)
    }
}
