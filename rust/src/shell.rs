//! Rotation-free Basic Shell Triangles following ChElementShellBST.
//! A triangle uses its three vertices for membrane action and the vertex
//! across each shared edge for bending. Boundary edges have zero moment.
//! Material axes start along the edge from vertex zero to vertex one.

pub use crate::fea::Node;
mod contact;
use crate::{
    math::Vec3,
    shell_material::{Layer, Material},
};
pub use contact::{
    BoxContact, CapsuleContact, CylinderContact, GroupContact, RigidMeshContact, SelfContact,
    ShellContact, SphereContact,
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidNode,
    InvalidFace,
    InvalidMaterial,
    InvalidFamily,
    Rigid(crate::physics::Error),
    InvalidTopology,
    ContactLimit,
    MasslessNode,
    InvalidStep,
    NonFinite,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidNode => "unknown shell node or nonzero velocity on a fixed node",
            Self::InvalidFace => "unknown or degenerate shell triangle",
            Self::Rigid(_) => "rigid-body validation or stepping failed",
            Self::InvalidFamily => "shell collision family must be in 0..=15",
            Self::InvalidMaterial => "invalid shell thickness, density or material",
            Self::InvalidTopology => "duplicate face, nonmanifold edge or inconsistent winding",
            Self::ContactLimit => "shell contact geometry or work limit exceeded",
            Self::MasslessNode => "free shell node has no attached triangle",
            Self::InvalidStep => "time must advance by a finite positive amount",
            Self::NonFinite => "non-finite shell state or load",
        })
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug)]
pub struct Ply {
    pub material: Material,
    pub density: f64,
    pub thickness: f64,
    /// Fiber rotation about the face normal in radians.
    pub angle: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct State {
    /// Current area in square meters.
    pub area: f64,
    pub normal: Vec3,
    /// Membrane strain, curvature and resultants in local (xx, yy, xy) order.
    pub strain: Vec3,
    pub curvature: Vec3,
    pub force: Vec3,
    pub moment: Vec3,
}

#[derive(Clone, Copy, Debug)]
struct Hinge {
    opposite: usize,
    angle: f64,
    weight: Vec3,
}

#[derive(Clone, Debug)]
struct Triangle {
    ids: [usize; 3],
    area: f64,
    dx: [f64; 3],
    dy: [f64; 3],
    section: Layer,
    hinges: [Option<Hinge>; 3],
}

fn geometry([a, b, c]: [Vec3; 3]) -> Result<(Vec3, f64), Error> {
    let cross = (b - a).cross(c - a);
    let twice_area = cross.norm();
    if !twice_area.is_finite()
        || twice_area <= 16.0 * f64::EPSILON * (b - a).norm() * (c - a).norm()
    {
        return Err(Error::InvalidFace);
    }
    Ok((cross / twice_area, twice_area * 0.5))
}

fn angle(normal: Vec3, adjacent: Vec3, edge: Vec3) -> f64 {
    normal.cross(edge).dot(adjacent).atan2(normal.dot(adjacent))
}

impl Triangle {
    fn new(ids: [usize; 3], nodes: &[Node], section: Layer) -> Result<Self, Error> {
        let p = ids.map(|i| nodes[i].reference);
        let (normal, area) = geometry(p)?;
        let x = (p[1] - p[0]).normalized();
        let y = normal.cross(x);
        let gradient = |i: usize| normal.cross(p[(i + 2) % 3] - p[(i + 1) % 3]) / (2.0 * area);
        let dx = std::array::from_fn(|i| gradient(i).dot(x));
        let dy = std::array::from_fn(|i| gradient(i).dot(y));
        Ok(Self {
            ids,
            area,
            dx,
            dy,
            section,
            hinges: [None; 3],
        })
    }

    fn hinge(&self, nodes: &[Node], i: usize, opposite: usize) -> Result<Hinge, Error> {
        let p = self.ids.map(|j| nodes[j].reference);
        let (normal, _) = geometry(p)?;
        let a = p[(i + 1) % 3];
        let b = p[(i + 2) % 3];
        let edge = b - a;
        let (adjacent, other_area) = geometry([a, nodes[opposite].reference, b])?;
        let (x, y) = (self.dx[i], self.dy[i]);
        // h_main / (h_main + h_adjacent) since both heights share a base.
        let ratio = self.area / (self.area + other_area);
        let weight =
            Vec3::new(x * x, y * y, -2.0 * x * y) * (4.0 * self.area * ratio / edge.norm());
        Ok(Hinge {
            opposite,
            angle: angle(normal, adjacent, edge.normalized()),
            weight,
        })
    }

    fn evaluate(
        &self,
        model: BendingModel,
        nodes: &[Node],
        forces: Option<&mut [Vec3]>,
    ) -> Result<State, Error> {
        let p = self.ids.map(|id| nodes[id].position);
        let (normal, area) = geometry(p)?;
        let derivative = |d: [f64; 3]| (p[1] - p[0]) * d[1] + (p[2] - p[0]) * d[2];
        let x = derivative(self.dx);
        let y = derivative(self.dy);
        let strain = Vec3::new(0.5 * (x.dot(x) - 1.0), 0.5 * (y.dot(y) - 1.0), x.dot(y));
        let mut curvature = Vec3::ZERO;
        let mut adjacent_geometry = [(Vec3::ZERO, 0.0); 3];
        for (i, hinge) in self.hinges.iter().enumerate() {
            let Some(h) = hinge else { continue };
            let a = p[(i + 1) % 3];
            let b = p[(i + 2) % 3];
            let geom = geometry([a, nodes[h.opposite].position, b])?;
            adjacent_geometry[i] = geom;
            let delta = angle(normal, geom.0, (b - a).normalized()) - h.angle;
            curvature += h.weight
                * match model {
                    BendingModel::Exact => delta.sin().atan2(delta.cos()),
                    BendingModel::Chrono => delta,
                };
        }
        let (force, moment) = self.section.stress(strain, curvature);
        if !force.is_finite() || !moment.is_finite() {
            return Err(Error::NonFinite);
        }
        if let Some(f) = forces {
            for (i, &id) in self.ids.iter().enumerate() {
                let (dx, dy) = (self.dx[i], self.dy[i]);
                f[id] -= (x * (force.x * dx + force.z * dy) + y * (force.y * dy + force.z * dx))
                    * self.area;
                let Some(h) = self.hinges[i] else { continue };
                let (adjacent, other_area) = adjacent_geometry[i];
                let a = self.ids[(i + 1) % 3];
                let b = self.ids[(i + 2) % 3];
                // Chrono's cM and cI use reference edge projections and
                // approximate the ratio of main to adjacent heights as one.
                // Both formulations use the current face normals.
                let point = |k: usize| match model {
                    BendingModel::Exact => nodes[k].position,
                    BendingModel::Chrono => nodes[k].reference,
                };
                let edge = point(b) - point(a);
                let length = edge.norm();
                let torque = -self.area * moment.dot(h.weight);
                for (k, n, current_area) in [(id, normal, area), (h.opposite, adjacent, other_area)]
                {
                    let s = match model {
                        BendingModel::Exact => current_area,
                        BendingModel::Chrono => self.area,
                    };
                    let load = n * (torque * length / (2.0 * s));
                    let t = (point(k) - point(a)).dot(edge / length) / length;
                    f[k] += load;
                    f[a] -= load * (1.0 - t);
                    f[b] -= load * t;
                }
            }
        }
        Ok(State {
            area,
            normal,
            strain,
            curvature,
            force,
            moment,
        })
    }
}

/// Dihedral angle and force convention for shared shell edges.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BendingModel {
    /// Wrapped angle change and the exact current-geometry energy gradient.
    #[default]
    Exact,
    /// ChElementShellBST angle subtraction and reference force coefficients.
    Chrono,
}

#[derive(Clone, Debug, Default)]
pub struct Mesh {
    scalar_contacts: bool,
    bending: BendingModel,
    filter: contact::CollisionFilter,
    pub gravity: Vec3,
    nodes: Vec<Node>,
    triangles: Vec<Triangle>,
    // Directed edge -> face and local index of the opposite vertex.
    edges: BTreeMap<(usize, usize), (usize, usize)>,
    time: f64,
    forces: Vec<Vec3>,
    next: Vec<Node>,
}

impl Mesh {
    pub fn new(gravity: Vec3) -> Self {
        Self {
            gravity,
            ..Self::default()
        }
    }
    /// Enable Bullet-compatible scalar geometry for self-contact and contact
    /// with other opted-in shells. Mixed pairs keep double precision.
    /// The rigid world's mesh contact mode controls shell-to-rigid queries.
    pub fn set_scalar_contacts(&mut self, enabled: bool) {
        self.scalar_contacts = enabled;
    }

    /// Select the bending convention for subsequent force and state evaluations.
    pub fn set_bending_model(&mut self, model: BendingModel) {
        self.bending = model;
    }

    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn node(&self, id: usize) -> Option<&Node> {
        self.nodes.get(id)
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Vertex indices in the same order supplied when adding the triangle.
    pub fn triangle_nodes(&self, face: usize) -> Option<[usize; 3]> {
        self.triangles.get(face).map(|t| t.ids)
    }

    pub fn add_node(&mut self, position: Vec3, fixed: bool) -> Result<usize, Error> {
        if !position.is_finite() {
            return Err(Error::NonFinite);
        }
        let id = self.nodes.len();
        self.nodes.push(Node {
            reference: position,
            position,
            fixed,
            velocity: Vec3::ZERO,
            load: Vec3::ZERO,
            mass: 0.0,
        });
        Ok(id)
    }

    /// Set world-space nodal velocity in m/s. Fixed nodes must remain at rest.
    pub fn set_velocity(&mut self, id: usize, velocity: Vec3) -> Result<(), Error> {
        if !velocity.is_finite() {
            return Err(Error::NonFinite);
        }
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidNode)?;
        if node.fixed && velocity != Vec3::ZERO {
            return Err(Error::InvalidNode);
        }
        node.velocity = velocity;
        Ok(())
    }

    /// Set a persistent world-space nodal load in newtons.
    pub fn set_load(&mut self, id: usize, load: Vec3) -> Result<(), Error> {
        if !load.is_finite() {
            return Err(Error::NonFinite);
        }
        self.nodes.get_mut(id).ok_or(Error::InvalidNode)?.load = load;
        Ok(())
    }

    pub fn add_triangle(
        &mut self,
        ids: [usize; 3],
        material: Material,
        density: f64,
        thickness: f64,
    ) -> Result<usize, Error> {
        self.add_laminate(
            ids,
            &[Ply {
                material,
                density,
                thickness,
                angle: 0.0,
            }],
        )
    }

    /// Add a centered stack of plies from bottom to top. Adjacent triangles
    /// must traverse their shared edge in opposite directions.
    pub fn add_laminate(&mut self, ids: [usize; 3], plies: &[Ply]) -> Result<usize, Error> {
        if ids.iter().any(|&id| id >= self.nodes.len()) {
            return Err(Error::InvalidNode);
        }
        if plies.is_empty() {
            return Err(Error::InvalidMaterial);
        }
        let mut z = -0.5 * plies.iter().map(|p| p.thickness).sum::<f64>();
        let mut layers = Vec::with_capacity(plies.len());
        let mut density = 0.0;
        for ply in plies {
            if !ply.density.is_finite()
                || ply.density <= 0.0
                || !ply.thickness.is_finite()
                || ply.thickness <= 0.0
            {
                return Err(Error::InvalidMaterial);
            }
            let top = z + ply.thickness;
            layers.push(
                ply.material
                    .layer(z, top, ply.angle)
                    .map_err(|_| Error::InvalidMaterial)?,
            );
            density += ply.density * ply.thickness;
            z = top;
        }
        let section = Layer::laminate(&layers).map_err(|_| Error::InvalidMaterial)?;
        let mut face = Triangle::new(ids, &self.nodes, section)?;
        let mass = density * face.area / 3.0;
        if mass <= 0.0
            || ids
                .iter()
                .any(|&id| !(self.nodes[id].mass + mass).is_finite())
        {
            return Err(Error::InvalidMaterial);
        }
        let edges: [_; 3] = std::array::from_fn(|i| (ids[(i + 1) % 3], ids[(i + 2) % 3]));
        let mut updates = [None; 3];
        for (i, &(a, b)) in edges.iter().enumerate() {
            if self.edges.contains_key(&(a, b)) {
                return Err(Error::InvalidTopology);
            }
            if let Some(&(other, j)) = self.edges.get(&(b, a)) {
                let neighbor = &self.triangles[other];
                if neighbor.ids[j] == ids[i] {
                    return Err(Error::InvalidTopology);
                }
                face.hinges[i] = Some(face.hinge(&self.nodes, i, neighbor.ids[j])?);
                updates[i] = Some((other, j, neighbor.hinge(&self.nodes, j, ids[i])?));
            }
        }
        face.evaluate(self.bending, &self.nodes, None)?;
        let index = self.triangles.len();
        for (i, edge) in edges.into_iter().enumerate() {
            self.edges.insert(edge, (index, i));
            self.nodes[ids[i]].mass += mass;
            if let Some((other, j, hinge)) = updates[i] {
                self.triangles[other].hinges[j] = Some(hinge);
            }
        }
        self.triangles.push(face);
        Ok(index)
    }

    pub fn triangle_state(&self, id: usize) -> Result<State, Error> {
        self.triangles
            .get(id)
            .ok_or(Error::InvalidFace)?
            .evaluate(self.bending, &self.nodes, None)
    }

    // ChContactTriangleXYZ::ComputeUVfromP uses the current node positions.
    // A swept witness can lie off the plane or outside the face. Clamping
    // weights here would change both the velocity and the applied moment.
    fn contact_weights(&self, face: usize, point: Vec3) -> Result<[(usize, f64); 3], Error> {
        let ids = self.triangle_nodes(face).ok_or(Error::InvalidFace)?;
        if !point.is_finite() {
            return Err(Error::NonFinite);
        }
        let [a, b, c] = ids.map(|i| self.nodes[i].position);
        let normal = (b - a).cross(c - a);
        let length = normal.norm();
        if length < 1e-10 || !length.is_finite() {
            return Err(Error::InvalidFace);
        }
        let n = normal / length;
        let projected = point - n * (point - a).dot(n);
        let [u, v] = crate::geometry::triangle_uv([a, b, c], projected);
        let w = 1. - u - v;
        if ![w, u, v].iter().all(|x| x.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok([(ids[0], w), (ids[1], u), (ids[2], v)])
    }

    /// Interpolate world velocity at the projection of a world-space
    /// contact point on the current triangle plane. Weights are unclamped.
    pub fn contact_velocity(&self, face: usize, point: Vec3) -> Result<Vec3, Error> {
        let mut velocity = Vec3::ZERO;
        for (id, weight) in self.contact_weights(face, point)? {
            velocity += self.nodes[id].velocity * weight;
        }
        velocity
            .is_finite()
            .then_some(velocity)
            .ok_or(Error::NonFinite)
    }

    /// Advance one step with transient (face, world point, world force)
    /// loads. Each force acts at its projection onto the current face plane.
    /// Persistent node loads are unchanged. The caller supplies the forces.
    pub fn step_with_contacts(
        &mut self,
        dt: f64,
        contacts: &[(usize, Vec3, Vec3)],
    ) -> Result<(), Error> {
        self.advance(dt, &[], contacts)
    }

    /// Explicit internal forces and semi-implicit Euler. Choose dt to resolve
    /// the fastest elastic modes. A failed step preserves all nodal states.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_with_loads(dt, &[])
    }

    // Transient interface forces are added to the force buffer only. They
    // must never overwrite persistent node loads, even on a rejected step.
    pub(crate) fn step_with_loads(&mut self, dt: f64, loads: &[Vec3]) -> Result<(), Error> {
        self.advance(dt, loads, &[])
    }

    fn advance(
        &mut self,
        dt: f64,
        loads: &[Vec3],
        contacts: &[(usize, Vec3, Vec3)],
    ) -> Result<(), Error> {
        let time = self.prepare_step(dt, loads, contacts)?;
        self.commit_step(time);
        Ok(())
    }

    fn commit_step(&mut self, time: f64) {
        std::mem::swap(&mut self.nodes, &mut self.next);
        self.time = time;
    }

    // Populate scratch space only. Paired stepping validates both proposals
    // before publishing either one.
    fn prepare_step(
        &mut self,
        dt: f64,
        loads: &[Vec3],
        contacts: &[(usize, Vec3, Vec3)],
    ) -> Result<f64, Error> {
        if !loads.is_empty() && loads.len() != self.nodes.len() {
            return Err(Error::InvalidNode);
        }
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        if !self.gravity.is_finite() {
            return Err(Error::NonFinite);
        }
        self.forces.clear();
        self.forces.extend(self.nodes.iter().map(|n| n.load));
        for (force, &load) in self.forces.iter_mut().zip(loads) {
            *force += load;
            if !force.is_finite() {
                return Err(Error::NonFinite);
            }
        }
        for &(face, point, force) in contacts {
            for (id, weight) in self.contact_weights(face, point)? {
                self.forces[id] += force * weight;
                if !self.forces[id].is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        }
        for face in &self.triangles {
            face.evaluate(self.bending, &self.nodes, Some(&mut self.forces))?;
        }
        self.next.clone_from(&self.nodes);
        for (node, &force) in self.next.iter_mut().zip(&self.forces) {
            if node.fixed {
                continue;
            }
            if node.mass == 0.0 {
                return Err(Error::MasslessNode);
            }
            node.velocity += (self.gravity + force / node.mass) * dt;
            node.position += node.velocity * dt;
            if !node.position.is_finite() || !node.velocity.is_finite() {
                return Err(Error::NonFinite);
            }
        }
        for face in &self.triangles {
            face.evaluate(self.bending, &self.next, None)?;
        }
        Ok(time)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn material() -> Material {
        Material::isotropic(1000., 0.).unwrap()
    }

    fn panel() -> Mesh {
        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::Y] {
            mesh.add_node(p, p != Vec3::Y).unwrap();
        }
        mesh.add_triangle([0, 1, 2], material(), 60., 0.1).unwrap();
        mesh.add_triangle([1, 0, 3], material(), 60., 0.1).unwrap();
        mesh
    }

    #[test]
    fn chrono_preserves_raw_angle_change_across_branch_cut() {
        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Y + Vec3::Z * 0.01] {
            mesh.add_node(p, false).unwrap();
        }
        mesh.add_triangle([0, 1, 2], material(), 60., 0.1).unwrap();
        mesh.add_triangle([1, 0, 3], material(), 60., 0.1).unwrap();
        mesh.nodes[3].position.z = -0.01;
        let wrapped = mesh.triangle_state(0).unwrap().curvature;
        assert!(wrapped.norm() < 0.03);
        mesh.set_bending_model(BendingModel::Chrono);
        let raw = mesh.triangle_state(0).unwrap().curvature;
        assert!(raw.norm() > 6.);
        mesh.set_bending_model(BendingModel::Exact);
        assert_eq!(mesh.triangle_state(0).unwrap().curvature, wrapped);
    }

    #[test]
    fn membrane_response_and_mass() {
        let mut mesh = panel();
        assert_eq!(mesh.node(0).unwrap().mass, 2.);
        assert_eq!(mesh.node(2).unwrap().mass, 1.);
        mesh.set_load(2, Vec3::Y * 10.).unwrap();
        mesh.step(0.1).unwrap();
        let face = mesh.triangle_state(0).unwrap();
        assert!((face.area - 0.55).abs() < 1e-12);
        assert!((face.strain - Vec3::Y * 0.105).norm() < 1e-12);
        assert!((face.force - Vec3::Y * 10.5).norm() < 1e-12);
        assert_eq!(face.moment, Vec3::ZERO);
        assert_eq!(mesh.node(0).unwrap().position, Vec3::ZERO);
    }

    #[test]
    fn fold_resists_bending_and_preserves_rigid_motion() {
        let mut mesh = panel();
        for n in &mut mesh.nodes {
            let p = n.position;
            n.position = Vec3::new(-p.y, 3. + p.x, 2.);
        }
        let state = mesh.triangle_state(0).unwrap();
        assert_eq!(state.strain, Vec3::ZERO);
        assert_eq!(state.curvature, Vec3::ZERO);
        mesh.set_load(2, Vec3::Z).unwrap();
        mesh.step(0.1).unwrap();
        mesh.set_load(2, Vec3::ZERO).unwrap();
        let state = mesh.triangle_state(0).unwrap();
        assert!((state.curvature.y - 0.01_f64.atan()).abs() < 1e-12);
        assert!(state.moment.y > 0.);
        mesh.step(0.1).unwrap();
        assert!(mesh.node(2).unwrap().velocity.z < 0.1);
    }

    #[test]
    fn elastic_force_is_negative_energy_gradient() {
        let mut mesh = panel();
        mesh.nodes[2].position += Vec3::new(0.01, -0.02, 0.3);
        mesh.nodes[3].position += Vec3::new(-0.03, 0.01, 0.1);
        let mut forces = [Vec3::ZERO; 4];
        for t in &mesh.triangles {
            t.evaluate(mesh.bending, &mesh.nodes, Some(&mut forces))
                .unwrap();
        }
        let energy = |mesh: &Mesh| {
            mesh.triangles
                .iter()
                .map(|t| {
                    let state = t.evaluate(mesh.bending, &mesh.nodes, None).unwrap();
                    0.5 * t.area
                        * (state.strain.dot(state.force) + state.curvature.dot(state.moment))
                })
                .sum::<f64>()
        };
        for (i, f) in forces.iter().enumerate() {
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let p = mesh.nodes[i].position;
                let h = 1e-6;
                mesh.nodes[i].position = p + axis * h;
                let plus = energy(&mesh);
                mesh.nodes[i].position = p - axis * h;
                let minus = energy(&mesh);
                mesh.nodes[i].position = p;
                assert!((f.dot(axis) + (plus - minus) / (2. * h)).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn invalid_topology_and_collapse_leave_mesh_unchanged() {
        let mut mesh = panel();
        for ids in [[0, 1, 3], [2, 1, 0]] {
            assert_eq!(
                mesh.add_triangle(ids, material(), 60., 0.1),
                Err(Error::InvalidTopology)
            );
        }
        assert_eq!(mesh.node(2).unwrap().mass, 1.);
        mesh.set_load(2, -Vec3::Y).unwrap();
        assert_eq!(mesh.step(1.), Err(Error::InvalidFace));
        assert_eq!(mesh.time(), 0.);
        assert_eq!(mesh.node(2).unwrap().position, Vec3::Y);
    }
}
