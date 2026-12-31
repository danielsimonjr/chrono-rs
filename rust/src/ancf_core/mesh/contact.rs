//! Smooth contact of mesh contact surfaces with rigid boxes, as a `ChMesh` with node clouds or shell triangles in a
//! `ChSystemSMC` with Bullet collision: each node of a cloud is a sphere (`ChCollisionShapePoint`) and each box sits
//! on a rotation node of the mesh that stands for a `ChBody`. The scalar Bullet query keeps node-cloud manifolds
//! and rebuilds triangle contacts from the current mesh. As in Chrono without stiff contact, the `ChContactSMC`
//! forces enter the step explicitly.
use super::{matrix, mul, mul_t, Error, MeshNode};
use crate::geometry::{CollisionMesh, Contact, ContactManifold, Cuboid, Primitive, Sphere};
use crate::math::{Frame, Vec3};
use crate::physics::smc::{surface_law_force, Surface};
use crate::physics::{HertzMaterial, Material, PhysicalSmcLaw, Smc, SmcMaterial};
use std::collections::BTreeMap;

/// `gContactBreakingThreshold` of Bullet (m), by which each broad-phase box grows.
const BREAKING_THRESHOLD: f64 = 0.02;

/// The most boxes of one mesh.
pub const MAX_CONTACT_BOXES: usize = 64;
/// The maximum combined number of node clouds and triangle surfaces of one mesh.
pub const MAX_NODE_CLOUDS: usize = 64;

/// `ChSystemSMC` contact settings with the collision envelope and the safe margin of boxes (m),
/// `ChCollisionModel::SetDefaultSuggestedEnvelope` and `SetDefaultSuggestedMargin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    pub smc: Smc,
    /// Collision envelope of every shape in m, 0 by default in ChSystemSMC.
    pub envelope: f64,
    /// Safe margin of the boxes in m, 0.01 by default in Chrono.
    pub margin: f64,
}

impl ContactSettings {
    fn valid(&self) -> bool {
        let length = |x: f64| x >= 0. && (x as f32).is_finite();
        self.smc.valid() && length(self.envelope) && length(self.margin)
    }
}

/// The coefficients of one contact surface: `ChContactMaterialSMC` friction and restitution, its Young's modulus
/// (Pa) and Poisson ratio, and the coefficients used when material properties are off.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactMaterial {
    pub material: Material,
    pub hertz: HertzMaterial,
    pub smc: SmcMaterial,
}

impl ContactMaterial {
    pub(super) fn valid(&self) -> bool {
        self.material.valid() && self.hertz.valid() && self.smc.valid()
    }

    pub(super) fn surface(&self, mass: f64) -> Surface {
        Surface {
            mass,
            material: self.material,
            smc_material: self.smc,
            hertz_material: self.hertz,
        }
    }
}

#[derive(Clone, Debug)]
enum Primitives {
    Nodes(Vec<usize>),
    Triangles(Vec<[usize; 3]>),
}

#[derive(Clone, Debug)]
struct ContactSurface {
    primitives: Primitives,
    radius: f64,
    material: ContactMaterial,
}

#[derive(Clone, Debug)]
struct ContactBox {
    node: usize,
    shape: Cuboid,
    material: ContactMaterial,
}

impl<E: super::Element> super::Mesh<E> {
    /// Evaluate the same SMC forces as at the start of a step, without
    /// assembling a structural system or advancing any nodes.
    pub(crate) fn evaluate_tire_contacts(&mut self, dt: f64) -> Result<(), Error> {
        let contact = self.contact.as_mut().ok_or(Error::InvalidInput)?;
        let evaluation = contact.evaluate(&self.nodes, dt)?;
        contact.commit(evaluation);
        Ok(())
    }

    // Resolve the isolated ground/tire pair once at installation. Use the
    // normal box validation even when filtering prevents registration.
    pub(crate) fn add_tire_ground(
        &mut self,
        node: usize,
        lengths: [f64; 3],
        enabled: bool,
    ) -> Result<(), Error> {
        let contact = self.contact.as_mut().ok_or(Error::InvalidInput)?;
        let ground = contact.make_box(&self.nodes, node, lengths, ContactMaterial::default())?;
        if enabled {
            contact.boxes.push(ground);
        }
        Ok(())
    }
}

/// One contact of the last step, reported from the surface side as `ChContactContainer::ReportAllContacts` gives
/// it: the witness point on the surface and on the box (m), the unit normal from the surface to the box, the
/// signed distance (m, negative in penetration), the effective radius (m) and the force on the box in world axes
/// (N).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshContact {
    /// Surface index.
    pub cloud: usize,
    /// Node index for a cloud or face index for a triangle surface.
    pub node: usize,
    pub contact_box: usize,
    pub point_surface: [f64; 3],
    pub point_box: [f64; 3],
    pub normal: [f64; 3],
    pub distance: f64,
    pub effective_radius: f64,
    pub force: [f64; 3],
}

/// The contact surfaces, boxes, settings and persistent manifolds of a mesh.
#[derive(Clone, Debug)]
pub(crate) struct Contacts {
    settings: ContactSettings,
    law: Option<PhysicalSmcLaw>,
    surfaces: Vec<ContactSurface>,
    boxes: Vec<ContactBox>,
    manifolds: BTreeMap<(usize, usize, usize), ContactManifold>,
    reports: Vec<MeshContact>,
}

impl Contacts {
    pub(crate) fn surface_count(&self) -> usize {
        self.surfaces.len()
    }

    pub(crate) fn cloud(&self, id: usize) -> Option<(&[usize], f64, ContactMaterial)> {
        let c = self.surfaces.get(id)?;
        match &c.primitives {
            Primitives::Nodes(ids) => Some((ids, c.radius, c.material)),
            Primitives::Triangles(_) => None,
        }
    }

    pub(super) fn triangles(&self, id: usize) -> Option<&[[usize; 3]]> {
        match &self.surfaces.get(id)?.primitives {
            Primitives::Triangles(faces) => Some(faces),
            Primitives::Nodes(_) => None,
        }
    }

    /// Remove the contact surfaces with their contacts; the boxes and the settings stay.
    pub(crate) fn clear_surfaces(&mut self) {
        self.surfaces.clear();
        self.manifolds.clear();
        self.reports.clear();
    }

    /// Remove the boxes too, whose nodes are gone.
    pub(crate) fn clear_shapes(&mut self) {
        self.clear_surfaces();
        self.boxes.clear();
    }
}

/// What one step adds: generalised forces by node (force, torque in the node frame), the next manifolds and reports.
pub(crate) struct Evaluation {
    pub loads: Vec<(usize, [f64; 6])>,
    manifolds: BTreeMap<(usize, usize, usize), ContactManifold>,
    reports: Vec<MeshContact>,
}

fn position(node: &MeshNode) -> Vec3 {
    Vec3::new(node.x[0], node.x[1], node.x[2])
}

fn array(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

impl Contacts {
    pub(crate) fn new(settings: ContactSettings) -> Result<Self, Error> {
        if !settings.valid() {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            settings,
            law: None,
            surfaces: Vec::new(),
            boxes: Vec::new(),
            manifolds: BTreeMap::new(),
            reports: Vec::new(),
        })
    }

    /// Take the surfaces and boxes of `old`, without its history.
    pub(crate) fn keep_shapes(&mut self, old: Self) {
        self.surfaces = old.surfaces;
        self.boxes = old.boxes;
    }

    pub(crate) fn settings(&self) -> ContactSettings {
        self.settings
    }

    /// `ChSystemSMC::SetContactForceTorqueAlgorithm`: a law without masses, or the default law.
    pub(crate) fn set_law(&mut self, law: Option<PhysicalSmcLaw>) {
        self.law = law;
    }

    pub(crate) fn add_cloud(
        &mut self,
        nodes: &[MeshNode],
        ids: &[usize],
        radius: f64,
        material: ContactMaterial,
    ) -> Result<usize, Error> {
        let mut sorted = ids.to_vec();
        sorted.sort_unstable();
        sorted.dedup();
        let ok = self.surfaces.len() < MAX_NODE_CLOUDS
            && !ids.is_empty()
            && sorted.len() == ids.len()
            && ids.iter().all(|&i| i < nodes.len())
            && Sphere::new(radius).is_some()
            && (radius as f32).is_normal()
            && material.valid();
        if !ok {
            return Err(Error::InvalidInput);
        }
        self.surfaces.push(ContactSurface {
            primitives: Primitives::Nodes(ids.to_vec()),
            radius,
            material,
        });
        Ok(self.surfaces.len() - 1)
    }

    pub(super) fn add_triangles(
        &mut self,
        nodes: &[MeshNode],
        faces: Vec<[usize; 3]>,
        radius: f64,
        material: ContactMaterial,
    ) -> Result<(), Error> {
        if self.surfaces.len() >= MAX_NODE_CLOUDS
            || faces.is_empty()
            || faces.len() > CollisionMesh::MAX_ELEMENTS
            || faces.iter().flatten().any(|&id| id >= nodes.len())
            || radius <= 0.
            || !(radius as f32).is_normal()
            || !material.valid()
            || self.settings.envelope != 0.
        {
            return Err(Error::InvalidInput);
        }
        self.surfaces.push(ContactSurface {
            primitives: Primitives::Triangles(faces),
            radius,
            material,
        });
        Ok(())
    }

    pub(crate) fn add_box(
        &mut self,
        nodes: &[MeshNode],
        node: usize,
        lengths: [f64; 3],
        material: ContactMaterial,
    ) -> Result<usize, Error> {
        let shape = self.make_box(nodes, node, lengths, material)?;
        self.boxes.push(shape);
        Ok(self.boxes.len() - 1)
    }

    fn make_box(
        &self,
        nodes: &[MeshNode],
        node: usize,
        lengths: [f64; 3],
        material: ContactMaterial,
    ) -> Result<ContactBox, Error> {
        let shape = Cuboid::new(Vec3::new(lengths[0], lengths[1], lengths[2]));
        let rotates = nodes.get(node).is_some_and(|n| n.rotates);
        match shape {
            Some(shape)
                if rotates
                    && self.boxes.len() < MAX_CONTACT_BOXES
                    && lengths.iter().all(|&l| (l as f32).is_normal())
                    && material.valid() =>
            {
                Ok(ContactBox {
                    node,
                    shape,
                    material,
                })
            }
            _ => Err(Error::InvalidInput),
        }
    }

    pub(crate) fn reports(&self) -> &[MeshContact] {
        &self.reports
    }

    pub(crate) fn commit(&mut self, evaluation: Evaluation) {
        self.manifolds = evaluation.manifolds;
        self.reports = evaluation.reports;
    }

    /// The contacts and forces at the current state for a step of `dt` (s). A pair keeps its manifold while the
    /// axis-aligned boxes of its shapes, grown by the envelopes and the breaking threshold, overlap, as Bullet keeps
    /// a broad-phase pair. The box is the first shape of each pair, as its body precedes the mesh in the system.
    pub(crate) fn evaluate(&self, nodes: &[MeshNode], dt: f64) -> Result<Evaluation, Error> {
        let ContactSettings {
            smc,
            envelope,
            margin,
        } = self.settings;
        let mut loads = Vec::new();
        let mut manifolds = BTreeMap::new();
        let mut reports = Vec::new();
        for (b, body) in self.boxes.iter().enumerate() {
            let carrier = &nodes[body.node];
            let rotation = carrier.rotation();
            let r = matrix(rotation);
            let centre = position(carrier);
            let frame = Frame::new(centre, rotation);
            let half = body.shape.lengths() * 0.5;
            // The world half extents of the rotated box, grown by the margin and the envelope.
            let reach: [f64; 3] = std::array::from_fn(|i| {
                (0..3)
                    .map(|j| r[i][j].abs() * [half.x, half.y, half.z][j])
                    .sum::<f64>()
                    + margin
                    + envelope
            });
            let omega = mul(&r, Vec3::new(carrier.v[3], carrier.v[4], carrier.v[5]));
            let velocity = Vec3::new(carrier.v[0], carrier.v[1], carrier.v[2]);
            let box_surface = body.material.surface(carrier.mass);
            for (c, surface) in self.surfaces.iter().enumerate() {
                // Both ChContactNodeXYZ and ChContactTriangleXYZ use a contact mass of 1 kg.
                let node_surface = surface.material.surface(1.);
                let mut apply = |id,
                                 weights: &[(usize, f64)],
                                 speed: Vec3,
                                 hit: Contact|
                 -> Result<(), Error> {
                    let arm = hit.point_a - centre;
                    let relative = speed - velocity - omega.cross(arm);
                    let force = surface_law_force(
                        smc,
                        self.law,
                        [&box_surface, &node_surface],
                        hit,
                        relative,
                        dt,
                    )
                    .ok_or(Error::NumericalFailure)?;
                    for &(node, weight) in weights {
                        let f = force * weight;
                        loads.push((node, [f.x, f.y, f.z, 0., 0., 0.]));
                    }
                    let torque = mul_t(&r, arm.cross(-force));
                    loads.push((
                        body.node,
                        [-force.x, -force.y, -force.z, torque.x, torque.y, torque.z],
                    ));
                    reports.push(MeshContact {
                        cloud: c,
                        node: id,
                        contact_box: b,
                        point_surface: array(hit.point_b),
                        point_box: array(hit.point_a),
                        normal: array(-hit.normal),
                        distance: hit.depth,
                        effective_radius: hit.effective_radius,
                        force: array(-force),
                    });
                    Ok(())
                };
                let ids = match &surface.primitives {
                    Primitives::Nodes(ids) => ids,
                    Primitives::Triangles(faces) => {
                        // Each deforming face is a separate world-space Bullet proxy. No rigid anchors persist.
                        let mesh = CollisionMesh::from_nodes(
                            nodes.iter().map(position).collect(),
                            faces.clone(),
                        )
                        .ok_or(Error::NumericalFailure)?;
                        let mut budget = faces.len();
                        let hits = mesh
                            .scalar_shell_primitive(
                                frame,
                                Primitive::Cuboid(body.shape),
                                surface.radius,
                                margin,
                                &mut budget,
                            )
                            .ok_or(Error::NumericalFailure)?;
                        for (face, hit) in hits {
                            let [a, b, c] = faces[face];
                            let [pa, pb, pc] = faces[face].map(|n| position(&nodes[n]));
                            // ChContactTriangleXYZ uses the same unclamped projection for velocity and force.
                            let (_, u, v) = crate::fea::contact::triangle_plane_distance(
                                hit.point_a,
                                pa,
                                pb,
                                pc,
                            )
                            .ok_or(Error::NumericalFailure)?;
                            let weights = [(a, 1. - u - v), (b, u), (c, v)];
                            let speed = weights
                                .iter()
                                .fold(Vec3::ZERO, |sum, &(i, w)| sum + nodes[i].velocity() * w);
                            // The scalar shell routine reports the mesh first. Here the box is A.
                            apply(
                                face,
                                &weights,
                                speed,
                                Contact {
                                    point_a: hit.point_b,
                                    point_b: hit.point_a,
                                    normal: -hit.normal,
                                    ..hit
                                },
                            )?;
                        }
                        continue;
                    }
                };
                let sphere =
                    Primitive::Sphere(Sphere::new(surface.radius).ok_or(Error::InvalidInput)?);
                for &id in ids {
                    let node = &nodes[id];
                    let p = position(node);
                    let near = (0..3).all(|i| {
                        (array(p)[i] - array(centre)[i]).abs()
                            <= reach[i] + surface.radius + envelope + 2. * BREAKING_THRESHOLD
                    });
                    if !near {
                        continue;
                    }
                    let key = (b, c, id);
                    let mut manifold = self.manifolds.get(&key).cloned().unwrap_or_default();
                    // The kept contact points are in the axes of the node, which round them.
                    let turn = if node.rotates {
                        node.rotation()
                    } else {
                        crate::math::Quat::IDENTITY
                    };
                    let hits = Primitive::Cuboid(body.shape)
                        .scalar_direct(
                            sphere,
                            [frame, Frame::new(p, turn)],
                            [envelope; 2],
                            [margin, surface.radius],
                            &mut manifold,
                        )
                        .ok_or(Error::NumericalFailure)?;
                    if !manifold.points().is_empty() {
                        manifolds.insert(key, manifold);
                    }
                    // ChContactContainerSMC::AddContact drops separated pairs; the manifold keeps them.
                    for hit in hits.into_iter().filter(|h| h.depth < 0.) {
                        apply(id, &[(id, 1.)], node.velocity(), hit)?;
                    }
                }
            }
        }
        if loads.iter().flat_map(|(_, l)| l).all(|a| a.is_finite()) {
            Ok(Evaluation {
                loads,
                manifolds,
                reports,
            })
        } else {
            Err(Error::NumericalFailure)
        }
    }

    /// The resultant contact force (N, world) and torque about the node (N m, world) on rotation node `node` in the
    /// last step, `ChBody::GetContactForce` and `GetContactTorque`.
    pub(crate) fn resultant(&self, nodes: &[MeshNode], node: usize) -> ([f64; 3], [f64; 3]) {
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for report in &self.reports {
            let body = &self.boxes[report.contact_box];
            if body.node == node {
                let f = Vec3::new(report.force[0], report.force[1], report.force[2]);
                let p = Vec3::new(
                    report.point_box[0],
                    report.point_box[1],
                    report.point_box[2],
                );
                force += f;
                torque += (p - position(&nodes[node])).cross(f);
            }
        }
        (array(force), array(torque))
    }
}
