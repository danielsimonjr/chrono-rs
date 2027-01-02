//! The finite element meshes of a `ChSystem` (ChSystem.h and ChAssembly.h: `AddMesh`, `RemoveMesh`,
//! `RemoveAllMeshes`, `GetMeshes`, `SearchMesh`, `GetNumMeshes`) with node-to-node constraints
//! (`ChLinkNodeNode`) and node-to-body links (`ChLinkNodeFrame`, `ChLinkNodeSlopeFrame`, `ChLinkMateFix`).
//!
//! A step of a system with meshes is one linear system, as in `ChTimestepperEulerImplicitLinearized` with
//! `ChSolverSparseLU`: the velocities of the bodies, of the shafts and of the mesh nodes with the multipliers of all
//! bilateral rows. Limits and contacts stay for the solver of the system. A removed mesh keeps its index, as a removed
//! body does, until [System::remove_all_meshes] frees all indices. Units: m, kg, s, N.
use super::{object::ObjectInfo, Body, Error, LinkKind, StepFailure, System};
use crate::{
    ancf_core::{BodyPose, JoinedStep, Link, MAX_ACCUMULATORS, MAX_ELEMENTS, MAX_UNKNOWNS},
    fea::{contact::mesh_surface::MAX_FACES, step::Mesh},
    joints::implicit::{Block, BlockSolution, WorldRow},
    math::Vec3,
};

/// Most meshes that one system holds, removed ones included.
pub const MAX_MESHES: usize = 256;
/// Most links between mesh nodes and bodies of one system, removed ones included.
/// Two edges, five nodes per edge and two links per node on 211 M113 treads.
pub const MAX_MESH_LINKS: usize = 211 * 2 * 5 * 2;

#[derive(Clone, Copy)]
enum MeshAssembly {
    Velocity,
    Projection,
    FloatingTrial,
}

#[derive(Debug)]
struct MeshItem {
    mesh: Mesh,
    info: ObjectInfo,
    // ChMesh::automatic_gravity_load
    automatic_gravity: bool,
}

#[derive(Clone, Copy, Debug)]
enum Connection {
    Body(Link),
    NodePair { node: usize, other: (usize, usize) },
}

#[derive(Clone, Debug)]
struct MeshLink {
    mesh: usize,
    link: Connection,
    reaction: Vec<f64>,
}

impl MeshLink {
    fn nodes(&self) -> Option<[(usize, usize); 2]> {
        match self.link {
            Connection::Body(_) => None,
            Connection::NodePair { node, other } => Some([(self.mesh, node), other]),
        }
    }

    fn body_link(&self) -> Option<&Link> {
        match &self.link {
            Connection::Body(link) => Some(link),
            Connection::NodePair { .. } => None,
        }
    }
}

/// The meshes of a [System], their links to bodies and links between nodes.
#[derive(Debug, Default)]
pub(super) struct MeshItems {
    stock_belts: bool,
    use_qr: bool,
    krylov: Option<crate::linear::IterativeLsOptions>,
    // None at the index of a removed mesh.
    meshes: Vec<Option<MeshItem>>,
    // None at the index of a removed link.
    links: Vec<Option<MeshLink>>,
}

impl MeshItems {
    fn push_link(&mut self, link: MeshLink) -> usize {
        let id = self.links.len();
        // Keep the final allocation bounded instead of doubling 4096 slots.
        if id == self.links.capacity() && id > MAX_MESH_LINKS / 2 {
            self.links.reserve_exact(MAX_MESH_LINKS - id);
        }
        self.links.push(Some(link));
        id
    }
}

impl Clone for MeshItems {
    /// A state snapshot: the meshes keep their identity, as the bodies of a cloned system do.
    fn clone(&self) -> Self {
        let copy = |m: &MeshItem| MeshItem {
            mesh: m.mesh.clone(),
            info: m.info.snapshot(),
            automatic_gravity: m.automatic_gravity,
        };
        Self {
            meshes: self.meshes.iter().map(|m| m.as_ref().map(copy)).collect(),
            links: self.links.clone(),
            stock_belts: self.stock_belts,
            use_qr: self.use_qr,
            krylov: self.krylov,
        }
    }
}

/// The meshes in the middle of a step: a copy of the items, which replaces them when the whole step succeeds.
pub(super) struct MeshStep {
    items: Box<MeshItems>,
    /// Index of each mesh, the first unknown of its part and the part.
    parts: Vec<(usize, usize, JoinedStep)>,
    /// Number of rows of each held link in the block; 0 for a link between fixed ends.
    link_rows: Vec<usize>,
    block: Option<Block>,
}

impl MeshStep {
    pub(super) fn take_block(&mut self) -> Block {
        self.block.take().unwrap_or_default()
    }
}

fn pose(body: &Body) -> BodyPose {
    let frame = body.frame();
    BodyPose {
        position: frame.position,
        rotation: frame.rotation,
    }
}

/// Unknowns of a mesh when every node is free: velocity coordinates and rows of its own links.
fn unknowns(mesh: &Mesh) -> usize {
    let nodes = (0..mesh.node_count()).filter_map(|i| mesh.node(i));
    nodes.map(|(_, v)| v.len()).sum::<usize>() + mesh.link_row_count()
}

impl System {
    /// `ChSystem::AddMesh`: add a mesh and return its index. The mesh takes the time of the system, its name is the
    /// default `_obj_<identifier>` of a new `ChObj`, and the gravity of the system acts on it
    /// ([Self::set_mesh_automatic_gravity]). None, with the system unchanged, for a system that holds [MAX_MESHES]
    /// meshes or whose meshes would have more than [MAX_UNKNOWNS] unknowns, [MAX_ELEMENTS] elements, [MAX_ACCUMULATORS]
    /// force accumulators or [MAX_FACES] faces of mesh surfaces together.
    pub fn add_mesh(&mut self, mesh: Mesh) -> Option<usize> {
        self.insert_mesh(mesh, false)
    }

    /// Only the belt builder uses the two independent 3×4 shell assemblies.
    /// Each track must still fit the per-mesh velocity and matrix limits.
    pub(crate) fn add_stock_belt(&mut self, mesh: Mesh, treads: usize) -> Option<usize> {
        if !(2..=106).contains(&treads)
            || mesh.node_count() != 20 * treads
            || mesh.element_count() != 12 * treads
            || unknowns(&mesh) != 120 * treads
            || (0..mesh.element_count()).any(|i| {
                !matches!(
                    mesh.element(i),
                    Some((_, crate::fea::step::Element::ShellAncf(_)))
                )
            })
        {
            return None;
        }
        self.insert_mesh(mesh, true)
    }

    fn insert_mesh(&mut self, mut mesh: Mesh, stock_belts: bool) -> Option<usize> {
        let held = self.meshes.as_deref();
        let total = |count: fn(&Mesh) -> usize| {
            let held = held.iter().flat_map(|items| items.meshes.iter().flatten());
            count(&mesh) + held.map(|m| count(&m.mesh)).sum::<usize>()
        };
        if held.is_some_and(|items| {
            items.stock_belts != stock_belts
                || items.meshes.len() >= if stock_belts { 2 } else { MAX_MESHES }
        }) || (stock_belts && total(Mesh::element_count) > 211 * 12)
            || (!stock_belts
                && (total(unknowns) > MAX_UNKNOWNS || total(Mesh::element_count) > MAX_ELEMENTS))
            || total(Mesh::accumulator_count) > MAX_ACCUMULATORS
            || total(Mesh::surface_face_count) > MAX_FACES
        {
            return None;
        }
        mesh.set_time(self.time);
        let items = self.meshes.get_or_insert_with(Box::default);
        items.stock_belts = stock_belts;
        items.meshes.push(Some(MeshItem {
            mesh,
            info: ObjectInfo::new(),
            automatic_gravity: true,
        }));
        Some(items.meshes.len() - 1)
    }

    fn mesh_item(&self, id: usize) -> Option<&MeshItem> {
        self.meshes.as_deref()?.meshes.get(id)?.as_ref()
    }

    fn mesh_item_mut(&mut self, id: usize) -> Option<&mut MeshItem> {
        self.meshes.as_deref_mut()?.meshes.get_mut(id)?.as_mut()
    }

    /// Mesh `id`, or None for a missing or removed one.
    pub fn mesh(&self, id: usize) -> Option<&Mesh> {
        self.mesh_item(id).map(|m| &m.mesh)
    }

    /// Mesh `id`, to change its nodes, elements, loads and own links. A step fails with [StepFailure::Mesh] when a link
    /// of the system no longer fits its node.
    /// The two stock 3×4 belt meshes are sealed and expose only immutable mesh access.
    pub fn mesh_mut(&mut self, id: usize) -> Option<&mut Mesh> {
        if self.meshes.as_ref()?.stock_belts {
            return None;
        }
        self.mesh_item_mut(id).map(|m| &mut m.mesh)
    }

    /// `ChSystem::GetMeshes`: the indices of the meshes that were not removed, in the order they were added.
    pub fn mesh_ids(&self) -> Vec<usize> {
        self.meshes.as_deref().map_or(Vec::new(), |items| {
            let held = |&i: &usize| items.meshes[i].is_some();
            (0..items.meshes.len()).filter(held).collect()
        })
    }

    /// `ChSystem::GetNumMeshes`: the meshes that were not removed.
    pub fn mesh_count(&self) -> usize {
        self.meshes
            .as_deref()
            .map_or(0, |items| items.meshes.iter().flatten().count())
    }

    /// The `ChObj` identity of mesh `id`: its name, tag and identifier.
    pub fn mesh_info(&self, id: usize) -> Option<&ObjectInfo> {
        self.mesh_item(id).map(|m| &m.info)
    }

    /// `ChObj::SetName` of mesh `id`. False for a missing mesh or a name longer than [super::object::MAX_NAME].
    pub fn set_mesh_name(&mut self, id: usize, name: &str) -> bool {
        self.mesh_item_mut(id)
            .is_some_and(|m| m.info.set_name(name))
    }

    /// `ChSystem::SearchMesh`: the first mesh with this name, or None.
    pub fn search_mesh(&self, name: &str) -> Option<usize> {
        let items = self.meshes.as_deref()?;
        let named = |m: &Option<MeshItem>| m.as_ref().is_some_and(|m| m.info.name() == name);
        items.meshes.iter().position(named)
    }

    /// `ChMesh::SetAutomaticGravity`: whether the gravity of the system acts on the elements and the node masses of
    /// mesh `id`. False for a missing mesh.
    pub fn set_mesh_automatic_gravity(&mut self, id: usize, on: bool) -> bool {
        self.mesh_item_mut(id)
            .map(|m| m.automatic_gravity = on)
            .is_some()
    }

    /// `ChMesh::GetAutomaticGravity` of mesh `id`.
    pub fn mesh_automatic_gravity(&self, id: usize) -> Option<bool> {
        self.mesh_item(id).map(|m| m.automatic_gravity)
    }

    /// `ChSystem::RemoveMesh`. The index stays reserved and the mesh leaves the counts, the search and the step. False,
    /// with the system unchanged, for a missing mesh and for one that a link of the system uses: the C++ keeps such a
    /// link with a node outside the system.
    pub fn remove_mesh(&mut self, id: usize) -> bool {
        let Some(items) = self.meshes.as_deref_mut() else {
            return false;
        };
        if items
            .links
            .iter()
            .flatten()
            .any(|l| l.mesh == id || l.nodes().is_some_and(|ends| ends[1].0 == id))
        {
            return false;
        }
        let removed = items.meshes.get_mut(id).and_then(Option::take).is_some();
        if removed {
            self.force_update();
        }
        removed
    }

    /// `ChSystem::RemoveAllMeshes`: remove every mesh with the links to its nodes, which the C++ would keep without
    /// their nodes. Returns the number of meshes removed. The indices are free again.
    pub fn remove_all_meshes(&mut self) -> usize {
        let count = self.mesh_count();
        self.meshes = None;
        self.link_order.retain(|mark| mark.kind != LinkKind::Mesh);
        self.items.forget_mesh_links();
        self.force_update();
        count
    }

    /// Add a link between a node of mesh `mesh` and a body of the system: [Link::NodeFrame], [Link::NodeSlopeFrame] or
    /// [Link::MateFix], with `body` the index of the body and the frame of the body in the axes of its orientation
    /// (the principal axes). Returns its index among these links. None, with the system unchanged, for a missing mesh
    /// or body, a link that does not fit the node, a second link of the same kind between the same node and body, or
    /// more than [MAX_MESH_LINKS] links.
    pub fn add_mesh_link(&mut self, mesh: usize, link: Link) -> Option<usize> {
        let valid = self.mesh(mesh)?.joined_link_valid(&link);
        self.body(link.ends().1)?;
        let items = self.meshes.as_deref_mut()?;
        let kind = std::mem::discriminant(&link);
        let repeated = items.links.iter().flatten().any(|l| {
            l.mesh == mesh
                && l.body_link().is_some_and(|existing| {
                    existing.ends() == link.ends() && std::mem::discriminant(existing) == kind
                })
        });
        if !valid || repeated || items.links.len() >= MAX_MESH_LINKS {
            return None;
        }
        let id = items.push_link(MeshLink {
            mesh,
            link: Connection::Body(link),
            reaction: vec![0.; Mesh::link_rows(&link)],
        });
        self.mark_link(LinkKind::Mesh);
        Some(id)
    }

    /// `ChLinkNodeNode` between two (mesh, node) pairs. Constrain the three
    /// world coordinates of two distinct XYZ nodes. Their slopes remain free.
    /// Refuse missing, incompatible, identical or already joined endpoints.
    pub fn add_mesh_node_link(&mut self, a: (usize, usize), b: (usize, usize)) -> Option<usize> {
        self.mesh(a.0)?.joined_point(a.1)?;
        self.mesh(b.0)?.joined_point(b.1)?;
        let items = self.meshes.as_deref_mut()?;
        if items.stock_belts
            || a == b
            || items.links.len() >= MAX_MESH_LINKS
            || items
                .links
                .iter()
                .flatten()
                .filter_map(MeshLink::nodes)
                .any(|ends| ends == [a, b] || ends == [b, a])
        {
            return None;
        }
        let id = items.push_link(MeshLink {
            mesh: a.0,
            link: Connection::NodePair {
                node: a.1,
                other: b,
            },
            reaction: vec![0.; 3],
        });
        self.mark_link(LinkKind::Mesh);
        Some(id)
    }

    /// The ordered (mesh, node) endpoints of a `ChLinkNodeNode`.
    pub fn mesh_node_link(&self, id: usize) -> Option<[(usize, usize); 2]> {
        self.meshes.as_deref()?.links.get(id)?.as_ref()?.nodes()
    }

    /// `ChSystem::RemoveLink` for a mesh link. The index stays reserved. False, with the system
    /// unchanged, for a missing link.
    pub fn remove_mesh_link(&mut self, id: usize) -> bool {
        let links = self.meshes.as_deref_mut().map(|items| &mut items.links);
        let link = links.and_then(|links| links.get_mut(id)?.take());
        if link.is_some() {
            self.force_update();
        }
        link.is_some()
    }

    /// Number of indices of these links, those of removed ones included.
    pub(super) fn mesh_link_slots(&self) -> usize {
        self.meshes.as_deref().map_or(0, |items| items.links.len())
    }

    /// `ChLinkNodeFrame::Initialize(node, body, pos)`: the link that holds a node of mesh `mesh` at the point `point`
    /// (world, the node position when None) of a body, with the reference axes of the body, for [Self::add_mesh_link].
    pub fn node_frame_link(
        &self,
        mesh: usize,
        node: usize,
        body: usize,
        point: Option<Vec3>,
    ) -> Option<Link> {
        let b = self.body(body)?;
        let axes = b.reference_moving_frame().frame.rotation;
        self.mesh(mesh)?
            .joined_node_frame((node, body), &pose(b), axes, point)
    }

    /// `ChLinkNodeSlopeFrame::Initialize(node, body, dir)`: the link that holds the first slope of a node of mesh `mesh`
    /// along the direction `direction` (world, the slope itself when None) of a body, for [Self::add_mesh_link].
    pub fn node_slope_frame_link(
        &self,
        mesh: usize,
        node: usize,
        body: usize,
        direction: Option<Vec3>,
    ) -> Option<Link> {
        let b = self.body(body)?;
        let axes = b.reference_moving_frame().frame.rotation;
        self.mesh(mesh)?
            .joined_node_slope((node, body), &pose(b), axes, direction)
    }

    /// `ChLinkMateFix::Initialize(node, body)`: the link that fixes a rotation node of mesh `mesh` to a body at their
    /// current poses, for [Self::add_mesh_link].
    pub fn mate_fix_link(&self, mesh: usize, node: usize, body: usize) -> Option<Link> {
        let b = self.body(body)?;
        self.mesh(mesh)?.joined_mate_fix((node, body), &pose(b))
    }

    /// Link `id` between a mesh node and a body, with the index of its mesh. None for a missing or removed one.
    pub fn mesh_link(&self, id: usize) -> Option<(usize, &Link)> {
        let link = self.meshes.as_deref()?.links.get(id)?.as_ref()?;
        Some((link.mesh, link.body_link()?))
    }

    /// Number of mesh links that were not removed, including node-to-node links.
    pub fn mesh_link_count(&self) -> usize {
        let items = self.meshes.as_deref();
        items.map_or(0, |items| items.links.iter().flatten().count())
    }

    /// The multipliers of a mesh link in the last step. For `ChLinkNodeNode`, the three
    /// entries give the world force on the first node in N, with the opposite force on the second.
    /// For a link between a mesh node and a body (N, and N m for the three
    /// rotation rows of [Link::MateFix]): for [Link::NodeFrame] the force on the node in the frame of the link.
    pub fn mesh_link_reaction(&self, id: usize) -> Option<&[f64]> {
        let link = self.meshes.as_deref()?.links.get(id)?.as_ref()?;
        Some(&link.reaction)
    }

    /// `ChMesh::ForceToRest` of every mesh.
    pub(super) fn force_meshes_to_rest(&mut self) {
        let items = self.meshes.iter_mut().flat_map(|items| &mut items.meshes);
        items.flatten().for_each(|m| m.mesh.force_to_rest());
    }

    pub(super) fn uses_body_in_meshes(&self, id: usize) -> bool {
        self.meshes.as_deref().is_some_and(|items| {
            items
                .links
                .iter()
                .flatten()
                .filter_map(MeshLink::body_link)
                .any(|link| link.ends().1 == id)
        })
    }

    /// Select QR on the private mechanical copy of a dry-cable FSI assembly.
    pub(crate) fn enable_mesh_qr(&mut self) -> Option<()> {
        self.meshes.as_mut()?.use_qr = true;
        Some(())
    }

    /// Use the specified cold Krylov solve for the entire bilateral system.
    pub(crate) fn set_mesh_krylov(
        &mut self,
        options: crate::linear::IterativeLsOptions,
    ) -> Option<()> {
        self.meshes.as_mut()?.krylov = Some(options);
        Some(())
    }

    /// The parts of the meshes and the rows of their links in the step `dt`. The bodies of `next` that the step leaves
    /// out are marked fixed.
    pub(super) fn begin_mesh_step(&mut self, dt: f64) -> Result<Option<MeshStep>, Error> {
        self.assemble_mesh_step(dt, MeshAssembly::Velocity)
    }

    fn assemble_mesh_step(
        &mut self,
        dt: f64,
        mode: MeshAssembly,
    ) -> Result<Option<MeshStep>, Error> {
        let project = !matches!(mode, MeshAssembly::Velocity);
        if self.mesh_count() == 0 {
            return Ok(None);
        }
        let Some(mut items) = self.meshes.clone() else {
            return Ok(None);
        };
        let recovery = if project {
            f64::INFINITY
        } else {
            self.solver_settings.recovery_speed.unwrap_or(0.6)
        };
        let gravity = self.gravity;
        let mut block = Block {
            stock_belts: items.stock_belts,
            use_qr: items.use_qr,
            krylov: items.krylov,
            ..Default::default()
        };
        let mut parts: Vec<(usize, usize, JoinedStep)> = Vec::new();
        let mut stored = 0;
        let mut fail = |id: Option<usize>| {
            self.step_failure = Some(id.map_or(StepFailure::StorageLimit, StepFailure::Mesh));
            Error::ConstraintFailure
        };
        for (id, item) in items.meshes.iter_mut().enumerate() {
            let Some(item) = item else { continue };
            item.mesh.set_time(self.time);
            let gravity = if item.automatic_gravity {
                [gravity.x, gravity.y, gravity.z]
            } else {
                [0.; 3]
            };
            item.mesh.set_gravity(gravity).map_err(|_| fail(Some(id)))?;
            let first = block.rhs.len();
            let assembled = match mode {
                MeshAssembly::Velocity => item.mesh.begin_joined(dt, recovery),
                MeshAssembly::Projection => item.mesh.joined_mass(),
                MeshAssembly::FloatingTrial => item.mesh.floating_trial(),
            };
            let (mut part, matrix) = match assembled {
                Ok(found) => found,
                Err(crate::ancf_core::Error::SolveFailed) => return Err(fail(None)),
                Err(_) => return Err(fail(Some(id))),
            };
            stored += matrix.stored_values();
            if stored > block.matrix_limit() {
                return Err(fail(None));
            }
            block.matrices.push((first, matrix));
            block.rhs.append(&mut part.rhs);
            parts.push((id, first, part));
        }
        let mut link_rows = Vec::with_capacity(items.links.len());
        for link in items.links.iter().flatten() {
            if let Some([a, b]) = link.nodes() {
                // Each mesh contributes its own coordinates and internal multipliers.
                // Use the corresponding part offset even for nonadjacent mesh IDs.
                let endpoint = |(id, node): (usize, usize)| {
                    let mesh = &items.meshes.get(id)?.as_ref()?.mesh;
                    let point = mesh.joined_point(node)?;
                    let (_, first, part) = parts.iter().find(|p| p.0 == id)?;
                    let offset = part.unknown(node, 0).map(|k| first + k);
                    Some((point, offset))
                };
                let (p1, u1) = endpoint(a).ok_or_else(|| fail(Some(a.0)))?;
                let (p2, u2) = endpoint(b).ok_or_else(|| fail(Some(b.0)))?;
                if u1.is_none() && u2.is_none() {
                    link_rows.push(0);
                    continue;
                }
                let error = p1 - p2;
                for j in 0..3 {
                    let entries = [u1.map(|k| (k + j, 1.)), u2.map(|k| (k + j, -1.))];
                    block.rows.push(WorldRow {
                        world: Vec::new(),
                        block: entries.into_iter().flatten().collect(),
                        bias: (error[j] / dt).clamp(-recovery, recovery),
                    });
                }
                link_rows.push(3);
                continue;
            }
            let body_link = link.body_link().ok_or_else(|| fail(Some(link.mesh)))?;
            let (node, body) = body_link.ends();
            let item = items.meshes[link.mesh].as_ref();
            let mesh = item.map(|m| &m.mesh).ok_or_else(|| fail(Some(link.mesh)))?;
            if !mesh.joined_link_valid(body_link) {
                return Err(fail(Some(link.mesh)));
            }
            let inactive = if project {
                !self.bodies[body].is_active()
            } else {
                self.next[body].fixed
            };
            if inactive && mesh.node_fixed(node) == Some(true) {
                link_rows.push(0);
                continue;
            }
            let part = parts.iter().find(|p| p.0 == link.mesh);
            let (_, first, part) = part.ok_or_else(|| fail(Some(link.mesh)))?;
            let rows = mesh.joined_rows(*body_link, &pose(&self.bodies[body]));
            link_rows.push(rows.len());
            for row in rows {
                let unknown = |&(j, x): &(usize, f64)| Some((first + part.unknown(node, j)?, x));
                block.rows.push(WorldRow {
                    world: row.body.iter().map(|&(j, x)| (6 * body + j, x)).collect(),
                    block: row.node.iter().filter_map(unknown).collect(),
                    bias: (row.value / dt).clamp(-recovery, recovery),
                });
            }
        }
        Ok(Some(MeshStep {
            items,
            parts,
            link_rows,
            block: Some(block),
        }))
    }

    /// Evaluate the dry cable at the trial state. This does not integrate
    /// the nodes. The caller owns the complete implicit iteration.
    pub(crate) fn floating_mesh_block(&mut self) -> Option<Block> {
        let mut step = self
            .assemble_mesh_step(1., MeshAssembly::FloatingTrial)
            .ok()??;
        let block = step.take_block();
        self.meshes = Some(step.items);
        Some(block)
    }

    pub(crate) fn scatter_floating_mesh_reactions(&mut self, mut lambda: &[f64]) -> Option<()> {
        let step = self
            .assemble_mesh_step(1., MeshAssembly::Projection)
            .ok()??;
        let links = &mut self.meshes.as_mut()?.links;
        for (link, count) in links.iter_mut().flatten().zip(step.link_rows) {
            let (values, rest) = lambda.split_at_checked(count)?;
            link.reaction.fill(0.);
            link.reaction.get_mut(..count)?.copy_from_slice(values);
            lambda = rest;
        }
        lambda.is_empty().then_some(())
    }

    /// One projected Euler correction on a trial TDPF system. Assemble
    /// [M Jᵀ; J 0] at the tentative pose with right hand side [0; -C].
    /// No velocity, acceleration, reaction or motor clock takes a second step.
    pub(crate) fn project_floating_cables(&mut self, load: usize) -> Option<()> {
        let mut step = self
            .assemble_mesh_step(1., MeshAssembly::Projection)
            .ok()??;
        let mut block = step.take_block();
        // The public Jacobian packs active bodies. WorldRow retains every
        // body slot, including a fixed support before a moving body.
        let active: Vec<_> = self
            .bodies
            .iter()
            .enumerate()
            .filter_map(|(i, b)| b.is_active().then_some(i))
            .collect();
        for mut row in self.load_constraint_jacobians().ok()? {
            if row.unilateral {
                return None;
            }
            for (column, _) in &mut row.jacobian {
                *column = 6 * active.get(*column / 6)? + *column % 6;
            }
            block.rows.push(WorldRow {
                world: row.jacobian,
                block: Vec::new(),
                bias: row.gap,
            });
        }
        if block.rows.is_empty() {
            return Some(());
        }
        let mut inverse = Vec::with_capacity(6 * self.bodies.len());
        for b in &self.bodies {
            if b.is_active() {
                let m = b.mass().recip();
                let i = b.inertia;
                inverse.extend([m, m, m, i.x.recip(), i.y.recip(), i.z.recip()]);
            } else {
                inverse.extend([0.; 6]);
            }
        }
        let mass = self.projection_added_mass(load)?;
        let delta = block.position_delta(&mass, inverse)?;
        let (rigid, nodes) = delta.split_at(6 * self.bodies.len());
        let initial: Vec<_> = self.bodies.iter().map(|b| b.frame().rotation).collect();
        for (b, d) in self.bodies.iter_mut().zip(rigid.as_chunks::<6>().0) {
            if !b.is_active() {
                continue;
            }
            b.position += Vec3::new(d[0], d[1], d[2]);
            let dq = crate::math::Quat::from_rotation_vector(Vec3::new(d[3], d[4], d[5]))?;
            // ChStateScatter restores the same body-local angular velocity
            // at the projected pose. Body stores angular velocity in world axes.
            let local = b.orientation.conjugate().rotate(b.angular_velocity);
            b.orientation = (b.orientation * dq).normalized();
            b.angular_velocity = b.orientation.rotate(local);
            if !b.position.is_finite()
                || !b.orientation.is_finite()
                || !b.angular_velocity.is_finite()
            {
                return None;
            }
        }
        for (id, [first, second]) in &mut self.link_reactions {
            first.project_pair(second, self.joints[*id], &self.bodies, &initial)?;
        }
        for (id, start, _) in step.parts {
            let mesh = &mut step.items.meshes[id].as_mut()?.mesh;
            let (x, v) = mesh.state();
            let x = mesh
                .increment_state(&x, nodes.get(start..start + v.len())?)
                .ok()?;
            mesh.set_state(&x, &v).ok()?;
        }
        self.meshes = Some(step.items);
        Some(())
    }

    /// The items at the end of the step, from the solution of the block.
    pub(super) fn finish_mesh_step(
        &mut self,
        step: MeshStep,
        solution: Option<&BlockSolution>,
        dt: f64,
    ) -> Result<Box<MeshItems>, Error> {
        let mut items = step.items;
        let mut fail = |id: usize| {
            self.step_failure = Some(StepFailure::Mesh(id));
            Error::ConstraintFailure
        };
        let solution = solution.ok_or_else(|| fail(0))?;
        let ends = step.parts.iter().skip(1).map(|p| p.1);
        let ends: Vec<usize> = ends.chain([solution.unknowns.len()]).collect();
        for ((id, first, part), end) in step.parts.into_iter().zip(ends) {
            let item = items.meshes[id].as_mut().ok_or_else(|| fail(id))?;
            item.mesh
                .finish_joined(part, &solution.unknowns[first..end])
                .map_err(|_| fail(id))?;
        }
        let mut at = 0;
        for (link, count) in items.links.iter_mut().flatten().zip(step.link_rows) {
            link.reaction.fill(0.);
            for (r, impulse) in link
                .reaction
                .iter_mut()
                .zip(&solution.impulses[at..at + count])
            {
                *r = impulse / dt;
            }
            at += count;
            if link.reaction.iter().any(|r| !r.is_finite()) {
                return Err(fail(link.mesh));
            }
        }
        Ok(items)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        ancf_core::MAX_MATRIX_ENTRIES, fea::step::Element, linear::IterativeLsOptions, shell_ancf,
    };

    #[test]
    fn stock_belt_assembly_modes_keep_solver_options_and_matrix_budget() {
        let mut belt = Mesh::new_mixed([0.; 3]).unwrap();
        let layer = shell_ancf::Layer {
            thickness: 0.01,
            angle: 0.,
            material: shell_ancf::Material::isotropic(500., 2e6, 0.3).unwrap(),
        };
        // Two stock 3-by-4 webs with no body or node links.
        for tread in 0..2 {
            let first = belt.node_count();
            for x in 0..4 {
                for y in 0..5 {
                    let node = [0.1 * (5 * tread + x) as f64, 0.1 * y as f64, 0., 0., 0., 1.];
                    belt.add_node(&node, &[0.; 6], false).unwrap();
                }
            }
            for x in 0..3 {
                for y in 0..4 {
                    let a = first + 5 * x + y;
                    let ids = [a, a + 5, a + 6, a + 1];
                    let reference = belt.gather(&ids).unwrap().try_into().unwrap();
                    let shell =
                        shell_ancf::Element::new(&reference, 0.1, 0.1, &[layer], 0.01).unwrap();
                    belt.add_element(&ids, Element::ShellAncf(Box::new(shell)))
                        .unwrap();
                }
            }
        }
        let mut world = System::new(Vec3::ZERO);
        assert_eq!(world.add_stock_belt(belt, 2), Some(0));
        world.enable_mesh_qr().unwrap();
        let krylov = IterativeLsOptions {
            max_iterations: Some(23),
            ..Default::default()
        };
        world.set_mesh_krylov(krylov).unwrap();
        for mode in [
            MeshAssembly::Velocity,
            MeshAssembly::Projection,
            MeshAssembly::FloatingTrial,
        ] {
            let block = world
                .assemble_mesh_step(1e-5, mode)
                .unwrap()
                .unwrap()
                .take_block();
            assert_eq!(block.matrices.len(), 1);
            assert!(!block.rhs.is_empty());
            assert!(block.stock_belts);
            assert_eq!(block.matrix_limit(), 2 * MAX_MATRIX_ENTRIES);
            assert!(block.use_qr);
            assert_eq!(block.krylov, Some(krylov));
        }
    }
}
