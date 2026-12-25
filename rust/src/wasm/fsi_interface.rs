//! The solids of the coupling of [super::sph_run::fsi_spring_create]: `ChFsiInterface`
//! ([crate::fsi::interface]).
use super::{
    geometry::{index, DATA},
    mesh_io::text,
    sph::publish,
    sph_run::{spring, spring_mut, Spring},
};
use crate::{
    fea::contact::{
        surface::{BeamElement, ContactSurface, SurfaceKind},
        ContactNode, NodeKind,
    },
    fsi::{FeaMesh, FsiMeshForce, FsiMeshState, InterfaceKind, Load, NodeState, SolidForces},
    math::Vec3,
    mbs_yaml::fsi::NodeDirections,
};

/// Most nodes of the node table, and most nodes and elements over all meshes of a coupling.
const MAX_NODES: usize = 20_000;
const MAX_ELEMENTS: usize = 40_000;

/// Reads the numbers of an input block from its start.
pub(super) struct Reader<'a>(pub(super) &'a [f64]);

impl Reader<'_> {
    /// The number of values left.
    pub(super) fn len(&self) -> usize {
        self.0.len()
    }

    pub(super) fn take(&mut self, n: usize) -> Option<&[f64]> {
        let (head, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(head)
    }

    pub(super) fn vector(&mut self) -> Option<Vec3> {
        let v = self.take(3)?;
        Some(Vec3::new(v[0], v[1], v[2]))
    }

    fn node(&mut self) -> Option<NodeState> {
        let (pos, vel, acc) = (self.vector()?, self.vector()?, self.vector()?);
        Some(NodeState { pos, vel, acc })
    }

    pub(super) fn element<const N: usize>(&mut self) -> Option<[usize; N]> {
        let mut e = [0; N];
        for (e, v) in e.iter_mut().zip(self.take(N)?) {
            *e = index(*v)?;
        }
        Some(e)
    }

    fn elements<const N: usize>(&mut self, n: usize) -> Option<Vec<[usize; N]>> {
        (0..n).map(|_| self.element()).collect()
    }
}

pub(super) fn input<R>(f: impl FnOnce(&mut Reader) -> Option<R>) -> Option<R> {
    let v = DATA.with_borrow_mut(std::mem::take);
    let mut r = Reader(&v);
    if !v.iter().all(|x| x.is_finite()) {
        return None;
    }
    let out = f(&mut r)?;
    r.0.is_empty().then_some(out)
}

fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

pub(super) fn read(value: Option<Vec<f64>>) -> i32 {
    value.map_or(-1, |v| publish(v) as i32)
}

fn edit(f: impl FnOnce(&mut Spring) -> bool) -> i32 {
    spring_mut(|slot| if slot.as_mut().is_some_and(f) { 1 } else { -1 })
}

/// Choose `ChFsiInterfaceSPH` (0) or `ChFsiInterfaceGeneric` (1). Returns 1, or -1 without a system
/// or for another value.
#[no_mangle]
pub extern "C" fn fsi_interface_kind(kind: u32) -> i32 {
    let kind = match kind {
        0 => InterfaceKind::Sph,
        1 => InterfaceKind::Generic,
        _ => return -1,
    };
    edit(|(fsi, _)| {
        fsi.set_interface_kind(kind);
        true
    })
}

/// `UseNodeDirections`: 0 NONE, 1 AVERAGE, 2 EXACT. Returns 1, or -1 (unchanged) without a system,
/// for another value or for a mesh whose element directions cancel at a node.
#[no_mangle]
pub extern "C" fn fsi_interface_directions(mode: u32) -> i32 {
    let mode = match mode {
        0 => NodeDirections::None,
        1 => NodeDirections::Average,
        2 => NodeDirections::Exact,
        _ => return -1,
    };
    edit(|(fsi, system)| fsi.use_node_directions(system, mode).is_ok())
}

/// The parts of an [FeaMesh] and the states of its nodes.
pub(super) struct FeaInput {
    states: Vec<NodeState>,
    nodes: Vec<ContactNode>,
    surfaces: Vec<ContactSurface>,
    beams: Vec<BeamElement>,
    boundary: Vec<[usize; 3]>,
}

impl FeaInput {
    pub(super) fn mesh(&self) -> FeaMesh<'_> {
        FeaMesh {
            nodes: &self.nodes,
            surfaces: &self.surfaces,
            beams: &self.beams,
            boundary: &self.boundary,
        }
    }

    /// Read a mesh as [fsi_interface_mesh] describes it. Only the surfaces of the dimensions
    /// `dims` (1-D, 2-D) that the search of `AddFeaMesh1D` or `AddFeaMesh2D` finds are kept.
    pub(super) fn read(r: &mut Reader, dims: [bool; 2]) -> Option<Self> {
        let head: [usize; 4] = r.element()?;
        let [n, surfaces, beams, faces] = head;
        if n > MAX_NODES || head.iter().any(|&c| c > r.0.len()) {
            return None;
        }
        let states: Vec<NodeState> = (0..n).map(|_| r.node()).collect::<Option<_>>()?;
        let nodes: Vec<ContactNode> = states
            .iter()
            .map(|s| ContactNode {
                pos_dt: s.vel,
                ..ContactNode::new(NodeKind::Xyz, s.pos)
            })
            .collect();
        let mut list = Vec::new();
        for _ in 0..surfaces {
            let [corners, count] = r.element()?;
            if count > MAX_ELEMENTS {
                return None;
            }
            // Only the surfaces of the wanted kind matter to the search; the others stay empty.
            let kind = if corners == 2 {
                SurfaceKind::SegmentSet
            } else {
                SurfaceKind::Mesh
            };
            let mut s = ContactSurface::new(kind, None, None);
            let of = |s: &ContactSurface| s.kind() == kind;
            let wanted = corners >= 2
                && dims.get(corners - 2) == Some(&true)
                && count > 0
                && !list.iter().any(of);
            for node in nodes.iter().filter(|_| wanted) {
                s.add_node(*node).ok()?;
            }
            match corners {
                2 => {
                    for e in r.elements(count)?.iter().filter(|_| wanted) {
                        s.add_segment(*e, [true; 2], 0.).ok()?;
                    }
                }
                3 => {
                    for e in r.elements(count)?.iter().filter(|_| wanted) {
                        s.add_face(*e, [None; 3], [true; 3], [true; 3], 0.).ok()?;
                    }
                }
                _ => return None,
            }
            if wanted {
                list.push(s);
            }
        }
        if beams.max(faces) > MAX_ELEMENTS {
            return None;
        }
        let beams = (0..beams)
            .map(|_| {
                let [kind, a, b, c] = r.element()?;
                match kind {
                    2 => Some(BeamElement::Cable([a, b])),
                    3 => Some(BeamElement::Ancf3333([a, b, c])),
                    _ => None,
                }
            })
            .collect::<Option<Vec<_>>>()?;
        let boundary = r.elements(faces)?;
        Some(Self {
            states,
            nodes,
            surfaces: list,
            beams,
            boundary,
        })
    }
}

fn add_mesh(dim: u32, r: &mut Reader) -> Option<Option<usize>> {
    let read = FeaInput::read(r, [dim == 1, dim == 2])?;
    let mesh = read.mesh();
    // A refused element list is an error, an empty one gives no mesh.
    let (surface, any) = if dim == 1 {
        (mesh.segment_surface(), !mesh.beams.is_empty())
    } else {
        (mesh.triangle_surface(), !mesh.boundary.is_empty())
    };
    let Some(surface) = surface else {
        return (!any).then_some(None);
    };
    spring_mut(|slot| {
        let spring = slot.as_mut()?;
        let (mut fsi, system) = (spring.0.clone(), &spring.1);
        let first = fsi.nodes().is_empty();
        let id = if dim == 1 {
            fsi.add_fea_mesh_1d(system, &surface)
        } else {
            fsi.add_fea_mesh_2d(system, &surface)
        };
        let id = id.ok()??;
        let i = fsi.interface();
        if i.num_nodes_1d() + i.num_nodes_2d() > MAX_NODES
            || i.num_elements_1d() + i.num_elements_2d() > MAX_ELEMENTS
            || (first && !(fsi.set_nodes(&read.states) && fsi.initialize(system).is_ok()))
        {
            return None;
        }
        spring.0 = fsi;
        Some(Some(id))
    })
}

/// `AddFeaMesh1D` (`dim` 1) or `AddFeaMesh2D` (2). DATA: the number of nodes, contact surfaces, beam
/// elements and boundary faces; per node position (m), velocity (m/s) and acceleration (m/s²); per
/// surface its corners per element (2 or 3), its element count and the node indices; per beam 2
/// (two nodes, one unused value) or 3 (`ChElementBeamANCF_3333`) and three values; per face three
/// node indices. Returns the mesh index plus 1, 0 for a mesh without such elements, or -1
/// (unchanged) without a system, for rejected input, or for more than 20000 nodes or 40000
/// elements over all meshes.
#[no_mangle]
pub extern "C" fn fsi_interface_mesh(dim: u32) -> i32 {
    if !(1..=2).contains(&dim) {
        return -1;
    }
    match input(|r| add_mesh(dim, r)) {
        Some(Some(id)) => id as i32 + 1,
        Some(None) => 0,
        None => -1,
    }
}

/// Set the states of the node table, 9 values per node in DATA (see [fsi_interface_mesh]); with
/// `initialize` the fluid takes them at once. Returns 1, or -1 (unchanged) for rejected input.
#[no_mangle]
pub extern "C" fn fsi_interface_nodes(initialize: bool) -> i32 {
    let nodes = input(|r| {
        let n = r.0.len() / 9;
        (0..n).map(|_| r.node()).collect::<Option<Vec<_>>>()
    });
    let Some(nodes) = nodes else {
        return -1;
    };
    edit(|spring| {
        let mut fsi = spring.0.clone();
        let ok = fsi.set_nodes(&nodes) && (!initialize || fsi.initialize(&spring.1).is_ok());
        if ok {
            spring.0 = fsi;
        }
        ok
    })
}

/// Publish the solids: `GetNumBodies`, then the number of meshes, elements and nodes in 1-D and in
/// 2-D; per body its index in the multibody system and its accumulator; per 1-D mesh, then per 2-D
/// mesh, the number of nodes and elements, the node table index of each node and the local nodes of
/// each element. Returns the number of values, or -1 without a system.
#[no_mangle]
pub extern "C" fn fsi_interface_solids() -> i32 {
    read(spring(|(fsi, _)| {
        let i = fsi.interface();
        let mut out: Vec<f64> = [
            i.num_bodies(),
            i.num_meshes_1d(),
            i.num_elements_1d(),
            i.num_nodes_1d(),
            i.num_meshes_2d(),
            i.num_elements_2d(),
            i.num_nodes_2d(),
        ]
        .map(|n| n as f64)
        .into();
        for b in i.bodies() {
            out.extend([b.body as f64, b.accumulator as f64]);
        }
        let mut mesh = |nodes: &[usize], elements: &[&[usize]]| {
            out.extend([nodes.len() as f64, elements.len() as f64]);
            out.extend(nodes.iter().map(|&n| n as f64));
            out.extend(elements.iter().flat_map(|e| e.iter()).map(|&n| n as f64));
        };
        for m in i.meshes_1d() {
            mesh(
                m.nodes(),
                &m.elements().iter().map(|e| &e[..]).collect::<Vec<_>>(),
            );
        }
        for m in i.meshes_2d() {
            mesh(
                m.nodes(),
                &m.elements().iter().map(|e| &e[..]).collect::<Vec<_>>(),
            );
        }
        out
    }))
}

/// `AllocateStateVectors` and `StoreSolidStates`: publish the number of bodies, 1-D and 2-D meshes;
/// per body position, quaternion, linear and angular velocity, linear and angular acceleration
/// (absolute axes); per mesh its node count, its direction count, whether they are computed, and the
/// positions, velocities, accelerations and directions. Returns the number of values, or -1.
#[no_mangle]
pub extern "C" fn fsi_interface_states() -> i32 {
    let states = spring(|(fsi, system)| {
        let i = fsi.interface();
        let mut s = i.allocate_state_vectors();
        i.store_solid_states(system, fsi.nodes(), &mut s).ok()?;
        let mut out = vec![
            s.bodies.len() as f64,
            s.meshes_1d.len() as f64,
            s.meshes_2d.len() as f64,
        ];
        for b in &s.bodies {
            push(&mut out, b.pos);
            out.extend([b.rot.w, b.rot.x, b.rot.y, b.rot.z]);
            for v in [b.lin_vel, b.ang_vel, b.lin_acc, b.ang_acc] {
                push(&mut out, v);
            }
        }
        for m in s.meshes_1d.iter().chain(&s.meshes_2d) {
            let has = f64::from(u8::from(m.has_node_directions));
            out.extend([m.pos.len() as f64, m.dir.len() as f64, has]);
            for v in [&m.pos, &m.vel, &m.acc, &m.dir].into_iter().flatten() {
                push(&mut out, *v);
            }
        }
        Some(out)
    });
    read(states.flatten())
}

/// `CheckStateVectors` for vectors of the sizes in DATA: the number of bodies, 1-D and 2-D meshes,
/// then the number of positions, velocities and accelerations of each mesh. Returns 1 if they fit, 0
/// if not, or -1 without a system or for rejected input.
#[no_mangle]
pub extern "C" fn fsi_interface_check_states() -> i32 {
    let states = input(|r| {
        let [bodies, one, two] = r.element()?;
        if bodies > MAX_NODES || one.checked_add(two)?.checked_mul(3)? != r.0.len() {
            return None;
        }
        let mut meshes = r.elements(one + two)?.into_iter().map(|[pos, vel, acc]| {
            let zero = |n: usize| (n <= MAX_NODES).then(|| vec![Vec3::ZERO; n]);
            Some(FsiMeshState {
                pos: zero(pos)?,
                vel: zero(vel)?,
                acc: zero(acc)?,
                ..Default::default()
            })
        });
        // Stop at the first mesh beyond the largest table in total.
        let mut total = 0;
        let mut list = Vec::new();
        for m in &mut meshes {
            let m = m?;
            total += m.pos.len().max(m.vel.len()).max(m.acc.len());
            if total > 2 * MAX_NODES {
                return None;
            }
            list.push(m);
        }
        let meshes_2d = list.split_off(one);
        Some(crate::fsi::SolidStates {
            bodies: vec![Default::default(); bodies],
            meshes_1d: list,
            meshes_2d,
        })
    });
    let Some(states) = states else {
        return -1;
    };
    spring(|(fsi, _)| i32::from(fsi.interface().check_state_vectors(&states))).unwrap_or(-1)
}

// The number of bodies, 1-D and 2-D meshes and the nodes of each mesh, then with `values` force and
// torque per body and force per node.
fn forces(r: &mut Reader, values: bool) -> Option<SolidForces> {
    let [bodies, one, two] = r.element()?;
    let meshes = one.checked_add(two)?;
    if bodies > MAX_NODES || meshes > r.0.len() {
        return None;
    }
    let sizes: Vec<[usize; 1]> = r.elements(meshes)?;
    if sizes.iter().try_fold(0usize, |t, s| t.checked_add(s[0]))? > 2 * MAX_NODES {
        return None;
    }
    let mut next = || if values { r.vector() } else { Some(Vec3::ZERO) };
    let bodies = (0..bodies)
        .map(|_| {
            let (force, torque) = (next()?, next()?);
            Some(Load { force, torque })
        })
        .collect::<Option<_>>()?;
    let mut meshes_1d = sizes
        .iter()
        .map(|&[n]| {
            let force = (0..n).map(|_| next()).collect::<Option<_>>()?;
            Some(FsiMeshForce { force })
        })
        .collect::<Option<Vec<_>>>()?;
    let meshes_2d = meshes_1d.split_off(one);
    Some(SolidForces {
        bodies,
        meshes_1d,
        meshes_2d,
    })
}

/// `CheckForceVectors` for vectors of the sizes in DATA: the number of bodies, 1-D and 2-D meshes,
/// then the nodes of each mesh. Returns as [fsi_interface_check_states].
#[no_mangle]
pub extern "C" fn fsi_interface_check_forces() -> i32 {
    let Some(f) = input(|r| forces(r, false)) else {
        return -1;
    };
    spring(|(fsi, _)| i32::from(fsi.interface().check_force_vectors(&f))).unwrap_or(-1)
}

/// `LoadSolidForces`: the sizes of [fsi_interface_check_forces], then the force (N) and torque (N m)
/// of each body and the force (N) on each mesh node, in absolute axes. Returns 1, or -1 (unchanged)
/// without a system or for vectors that do not fit.
#[no_mangle]
pub extern "C" fn fsi_interface_load_forces() -> i32 {
    let Some(f) = input(|r| forces(r, true)) else {
        return -1;
    };
    edit(|(fsi, system)| fsi.load_solid_forces(system, &f).is_ok())
}

/// Publish `GetFsiBodyForce` (N) and `GetFsiBodyTorque` (N m) of each FSI body, or with `nodes` the
/// fluid force (N) on each node of the node table. Returns the number of values, or -1.
#[no_mangle]
pub extern "C" fn fsi_interface_loads(nodes: bool) -> i32 {
    let out = spring(|(fsi, _)| {
        let mut out = Vec::new();
        if nodes {
            fsi.node_forces().iter().for_each(|f| push(&mut out, *f));
            return Some(out);
        }
        for i in 0..fsi.interface().num_bodies() {
            let (f, t) = fsi.body_load(i)?;
            push(&mut out, f);
            push(&mut out, t);
        }
        Some(out)
    });
    read(out.flatten())
}

/// The text that `ChFsiInterface::Initialize` prints. Returns its length, 0 when not verbose, or -1
/// without a system.
#[no_mangle]
pub extern "C" fn fsi_interface_summary() -> i32 {
    match spring(|(fsi, _)| fsi.interface().summary()) {
        Some(Some(s)) => text(s),
        Some(None) => 0,
        None => -1,
    }
}
