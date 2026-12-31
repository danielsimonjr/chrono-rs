//! Boundary contact and internal state of `ChFfrfBody` (ChFfrfBody.cpp:211-342): node clouds on the boundary nodes against
//! boxes, with the contact of the node clouds of a mesh ([crate::ancf_core]).
use super::{fail, v3, Body, BodyError, BoundaryNode, Quat, Vec3};
pub use crate::ancf_core::{ContactMaterial, ContactSettings, MeshContact};
use crate::{
    ancf_core::{Contacts, MeshNode, MAX_CONTACT_BOXES, MAX_NODE_CLOUDS},
    chrono_io::checkpoint_block::{CheckpointError, CheckpointReader, CheckpointWriter},
    fea::contact::surface::{ContactSurface, SurfaceKind},
    fea::contact::{ContactNode, NodeKind},
    geometry::Aabb,
    math::Frame,
    physics::{PhysicalSmcLaw, Smc},
};

/// The contact surfaces of a body, the boxes they touch and the forces of the last contacts.
#[derive(Clone, Debug, Default)]
pub(super) struct BoundaryContact {
    contacts: Option<Contacts>,
    boxes: Vec<MeshNode>,
    /// Force on each boundary node, in N; empty before the first contacts.
    forces: Vec<Vec3>,
}

impl BoundaryNode {
    fn mesh_node(&self, rotates: bool) -> MeshNode {
        let r = self.rotation;
        let (p, v, a) = (self.position, self.velocity, self.acceleration);
        let (w, b) = (self.angular_velocity, self.angular_acceleration);
        let mut node = MeshNode::moving(
            vec![p.x, p.y, p.z],
            vec![v.x, v.y, v.z],
            vec![a.x, a.y, a.z],
        );
        if rotates {
            node = node.rotating(r, w, b);
        }
        node
    }
}

impl Body {
    /// The contact settings of the system of the body: the collision envelope and the safe margin of the boxes (m), and the
    /// SMC settings with a force law, `None` for the default law of ChSystemSMC. A node has the contact mass 1 kg, as in C++,
    /// so C++ asks for a law without masses ([PhysicalSmcLaw]). The surfaces and boxes stay; the history of the contacts
    /// ends. Without this call the body has the defaults of ChSystemSMC, 0 and 0.01 m.
    pub fn set_contact(
        &mut self,
        settings: ContactSettings,
        law: Option<PhysicalSmcLaw>,
    ) -> Result<(), BodyError> {
        let Ok(mut next) = Contacts::new(settings) else {
            return fail("FFRF contact settings are invalid");
        };
        next.set_law(law);
        if let Some(old) = self.contact.contacts.take() {
            next.keep_shapes(old);
        }
        self.contact.contacts = Some(next);
        self.contact.forces.clear();
        Ok(())
    }

    fn default_contacts() -> Result<Contacts, BodyError> {
        Contacts::new(ContactSettings {
            smc: Smc::default(),
            envelope: 0.,
            margin: 0.01,
        })
        .map_err(|_| BodyError("FFRF contact settings are invalid".into()))
    }

    fn contact_nodes(&self) -> Vec<MeshNode> {
        let rotates = self.per_node == 6;
        let nodes = self.nodes.iter().map(|n| n.mesh_node(rotates));
        nodes.chain(self.contact.boxes.iter().cloned()).collect()
    }

    /// `AddContactNodeCloud`: a contact surface of spheres of `radius` (m) on the boundary nodes `indices`, on all of them
    /// for an empty list. Returns its index. Refused with the C++ messages for a radius that is not positive and for an
    /// unknown or repeated node, and for invalid coefficients and more than [MAX_NODE_CLOUDS] surfaces.
    pub fn add_contact_node_cloud(
        &mut self,
        material: ContactMaterial,
        radius: f64,
        indices: &[usize],
    ) -> Result<usize, BodyError> {
        if !super::positive(radius) || !(radius as f32).is_normal() {
            return fail("FFRF contact node radius must be positive and finite");
        }
        let all: Vec<usize>;
        let indices = if indices.is_empty() {
            all = (0..self.nodes.len()).collect();
            &all
        } else {
            indices
        };
        for (k, &i) in indices.iter().enumerate() {
            if i >= self.nodes.len() || indices[..k].contains(&i) {
                return fail(format!(
                    "FFRF contact node index {i} is out of range or repeated"
                ));
            }
        }
        let nodes = self.contact_nodes();
        let mut contacts = match &self.contact.contacts {
            Some(contacts) => contacts.clone(),
            None => Self::default_contacts()?,
        };
        let Ok(id) = contacts.add_cloud(&nodes, indices, radius, material) else {
            return fail(format!(
                "FFRF contact material is invalid, or the body has {MAX_NODE_CLOUDS} surfaces"
            ));
        };
        self.contact.contacts = Some(contacts);
        Ok(id)
    }

    /// The nodes, the radius (m) and the material of the contact surface `cloud`.
    pub fn contact_node_cloud(&self, cloud: usize) -> Option<(&[usize], f64, ContactMaterial)> {
        self.contact.contacts.as_ref()?.cloud(cloud)
    }

    /// A box of side lengths `lengths` (m) at `frame` that the surfaces of the body touch: a ChBody of `mass` (kg) with a
    /// ChCollisionShapeBox at its reference frame, at rest until [Self::move_contact_box]. Returns its index.
    pub fn add_contact_box(
        &mut self,
        frame: &Frame,
        lengths: Vec3,
        mass: f64,
        material: ContactMaterial,
    ) -> Result<usize, BodyError> {
        let bad = || {
            BodyError(format!(
                "FFRF contact box is invalid, or the body has {MAX_CONTACT_BOXES} boxes"
            ))
        };
        let carrier = MeshNode::carrier(frame, mass).ok_or_else(bad)?;
        let mut nodes = self.contact_nodes();
        nodes.push(carrier);
        let mut contacts = match &self.contact.contacts {
            Some(contacts) => contacts.clone(),
            None => Self::default_contacts()?,
        };
        let lengths = [lengths.x, lengths.y, lengths.z];
        let id = contacts
            .add_box(&nodes, nodes.len() - 1, lengths, material)
            .map_err(|_| bad())?;
        self.contact.contacts = Some(contacts);
        self.contact.boxes.extend(nodes.pop());
        Ok(id)
    }

    /// Place the box `index` and give its velocity (m/s) and its angular velocity in the axes of the box (rad/s), as the
    /// body that carries it moves.
    pub fn move_contact_box(
        &mut self,
        index: usize,
        frame: &Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> Result<(), BodyError> {
        let bad = || BodyError("FFRF contact box is unknown or its state is invalid".into());
        let slot = self.contact.boxes.get_mut(index).ok_or_else(bad)?;
        if !velocity.is_finite() || !angular_velocity.is_finite() {
            return Err(bad());
        }
        let mut next = MeshNode::carrier(frame, slot.mass()).ok_or_else(bad)?;
        next.set_velocity(velocity, angular_velocity);
        *slot = next;
        Ok(())
    }

    /// `ChSystem::ComputeCollisions` for the surfaces of the body: find the contacts at the current state and their forces
    /// for a step of `dt` (s). The forces stay in [super::Integrable::load_residual_f] until the next call, so call it once
    /// before each step. It does the work of `AddCollisionModelsToSystem` and `SyncCollisionModels`: every surface takes
    /// part, at the current positions of its nodes. A refusal keeps the contacts and forces of the last call.
    pub fn compute_contacts(&mut self, dt: f64) -> Result<&[MeshContact], BodyError> {
        if !super::positive(dt) {
            return fail("FFRF contact step must be positive and finite");
        }
        let nodes = self.contact_nodes();
        if let Some(contacts) = &mut self.contact.contacts {
            let evaluation = contacts
                .evaluate(&nodes, dt)
                .map_err(|_| BodyError("FFRF contact force is invalid or nonfinite".into()))?;
            let mut forces = vec![Vec3::ZERO; self.nodes.len()];
            for (i, load) in &evaluation.loads {
                if let Some(f) = forces.get_mut(*i) {
                    *f += v3(load);
                }
            }
            contacts.commit(evaluation);
            self.contact.forces = forces;
        }
        Ok(self.contacts())
    }

    /// The contacts of the last [Self::compute_contacts].
    pub fn contacts(&self) -> &[MeshContact] {
        let contacts = self.contact.contacts.as_ref();
        contacts.map_or(&[], Contacts::reports)
    }

    /// Remove every contact surface with its contacts and forces; the boxes and the settings stay.
    pub fn clear_contact_surfaces(&mut self) {
        if let Some(contacts) = &mut self.contact.contacts {
            contacts.clear_surfaces();
        }
        self.contact.forces.clear();
    }

    /// `r += c F` with the contact forces on the boundary nodes.
    pub(super) fn load_contact_forces(&self, r: &mut [f64], c: f64) {
        for (f, r) in self
            .contact
            .forces
            .iter()
            .zip(r.chunks_exact_mut(self.per_node))
        {
            for (out, f) in r.iter_mut().zip([f.x, f.y, f.z]) {
                *out += c * f;
            }
        }
    }

    /// `GetTotalAABB`: the box of the boundary nodes at their current positions, each enlarged by its largest contact
    /// sphere.
    pub fn total_aabb(&self) -> Aabb {
        let mut radii = vec![0_f64; self.nodes.len()];
        for cloud in 0..self.num_contact_surfaces() {
            if let Some((nodes, radius, _)) = self.contact_node_cloud(cloud) {
                for &i in nodes {
                    radii[i] = radii[i].max(radius);
                }
            }
        }
        let mut b = Aabb::default();
        for (node, r) in self.nodes.iter().zip(radii) {
            let r = Vec3::new(r, r, r);
            b.include(node.position - r);
            b.include(node.position + r);
        }
        b
    }

    /// The number of contact surfaces.
    pub fn num_contact_surfaces(&self) -> usize {
        let contacts = self.contact.contacts.as_ref();
        contacts.map_or(0, Contacts::surface_count)
    }

    /// The surface `cloud` as a ChContactSurfaceNodeCloud with the nodes at the current state and at their offsets in the
    /// state of the body, without a material: its collision models are those that `SyncCollisionModels` places.
    pub fn contact_surface(&self, cloud: usize) -> Option<ContactSurface> {
        let (nodes, radius, _) = self.contact_node_cloud(cloud)?;
        let kind = if self.per_node == 6 {
            NodeKind::XyzRot
        } else {
            NodeKind::Xyz
        };
        let mut surface = ContactSurface::new(SurfaceKind::NodeCloud, None, None);
        for &i in nodes {
            let n = &self.nodes[i];
            let mut node = ContactNode::new(kind, n.position);
            node.pos_dt = n.velocity;
            if kind == NodeKind::XyzRot {
                (node.rot, node.ang_vel_local) = (n.rotation, n.angular_velocity);
            }
            (node.offset_x, node.offset_w) = (i * kind.pos_coords(), i * kind.vel_coords());
            let id = surface.add_node(node).ok()?;
            surface.add_cloud_node(id, radius).ok()?;
        }
        Some(surface)
    }

    /// `SupportsCheckpoint`: true. The state vector holds the state of the body, and [Self::save_internal_state] the rest.
    /// A checkpoint does not hold the reduced model.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `SaveInternalState`: the block of the boundary mesh, with its numbers of nodes, elements and fixed nodes and the first
    /// and second time derivatives of the orientation of every node with rotations. None, with the writer unchanged, above
    /// the limits of the writer.
    pub fn save_internal_state(&self, writer: &mut CheckpointWriter) -> Option<()> {
        let start = writer.entries().len();
        let done = self.write_block(writer);
        if done.is_none() {
            writer.rewind(start);
        }
        done
    }

    fn write_block(&self, writer: &mut CheckpointWriter) -> Option<()> {
        for n in [self.nodes.len(), 0, 0] {
            writer.write(n as f64)?;
        }
        writer.write_indexed_blocks(self.nodes.len(), |i, block| {
            if self.per_node == 6 {
                for q in self.nodes[i].mesh_node(true).rotation_rates() {
                    block.write_quat(q)?;
                }
            }
            Some(())
        })?;
        writer.write_indexed_blocks(0, |_, _| Some(()))
    }

    /// `LoadInternalState`: read what [Self::save_internal_state] wrote for a body of the same model, after the state and the
    /// accelerations are set. Refuses the block of another body and values that are not finite; the body and the reader are
    /// then as before.
    pub fn load_internal_state(
        &mut self,
        reader: &mut CheckpointReader,
    ) -> Result<(), CheckpointError> {
        let start = reader.position();
        let read = self.read_block(reader);
        if read.is_err() {
            reader.rewind(start);
        }
        for (node, [w, b]) in self.nodes.iter_mut().zip(read?) {
            (node.angular_velocity, node.angular_acceleration) = (w, b);
        }
        Ok(())
    }

    fn read_block(&self, reader: &mut CheckpointReader) -> Result<Vec<[Vec3; 2]>, CheckpointError> {
        for n in [self.nodes.len(), 0, 0] {
            if reader.read()? != n as f64 {
                return Err(CheckpointError::fail("the body has other boundary nodes"));
            }
        }
        let mut rates = Vec::new();
        reader.read_indexed_blocks(self.nodes.len(), |i, block| {
            if self.per_node == 6 {
                let q: [Quat; 2] = [block.read_quat()?, block.read_quat()?];
                if !q.iter().all(|q| q.is_finite()) {
                    return Err(CheckpointError::fail("a rotation rate is not finite"));
                }
                let mut node = self.nodes[i].mesh_node(true);
                node.set_rotation_rates(q);
                rates.push(node.angular_rates());
            }
            block.check_at_end()
        })?;
        reader.read_indexed_blocks(0, |_, _| Ok(()))?;
        reader.check_at_end()?;
        Ok(rates)
    }
}
