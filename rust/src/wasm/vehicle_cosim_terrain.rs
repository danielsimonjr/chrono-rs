//! Wasm exports of the terrain nodes of the vehicle co-simulation
//! (`ChVehicleCosimTerrainNodeRigid`, [RigidTerrain],
//! `ChVehicleCosimTerrainNodeSCM`, [ScmTerrain],
//! `ChVehicleCosimTerrainNodeGranularOMP`, [GranularOmpTerrain],
//! `ChVehicleCosimTerrainNodeGranularDEM`, [GranularDemTerrain], and
//! `ChVehicleCosimTerrainNodeGranularSPH`, [GranularSphTerrain]): one node per instance, built
//! from a specification text, given its obstacles, checkpoint and objects,
//! and exchanged state by state. Numbers come back in DATA
//! (`output_buffer`), texts in INPUT.
use super::geometry::INPUT;
use super::vehicle_cosim_granular::{contact_method, publish, put_text, NSC_LIMITS, SMC_LIMITS};
use super::vehicle_cosim_node::input_numbers;
use crate::math::{Quat, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::solver::Apgd;
use crate::surface::TriangleMesh;
use crate::vehicle_cosim::{
    BodyState, CosimError, CosimGeometry, GranularDemTerrain, GranularOmpTerrain,
    GranularSphTerrain, InterfaceType, MeshState, RigidObstacle, RigidTerrain, ScmTerrain, Terrain,
    TerrainSetup, MAX_OBSTACLE_NAME,
};
use std::cell::RefCell;

/// Most vertices of the mesh objects together, most grid nodes of an SCM
/// terrain and most bytes of the OBJ texts of all obstacles together, for less
/// than 96 MiB of memory.
const MAX_VERTICES: usize = 8192;
/// Most objects of a node.
const MAX_OBJECTS: usize = 256;
const MAX_GRID_NODES: usize = 1 << 17;
const MAX_OBJ_BYTES: usize = 256 << 10;
/// Most bytes of the particle, marker and path files of an SPH patch.
const MAX_PATCH_BYTES: usize = 4 << 20;
/// Most APGD iterations of a step.
const MAX_ITERATIONS: usize = 100_000;

enum Node {
    Rigid(Box<RigidTerrain>),
    Scm(Box<ScmTerrain>),
    Omp(Box<GranularOmpTerrain>),
    Dem(Box<GranularDemTerrain>),
    Sph(Box<GranularSphTerrain>),
}

struct Open {
    node: Node,
    /// Bytes of the OBJ texts of the obstacles.
    obj_bytes: usize,
    /// Number of vertices of each mesh object, `None` for a body.
    objects: Vec<Option<usize>>,
    /// `m_init_loc` for the next [cosim_terrain_initialize], at the origin
    /// when empty.
    locations: Vec<Vec3>,
}

thread_local! {
    static TERRAIN: RefCell<Option<Open>> = const { RefCell::new(None) };
}

impl Node {
    fn terrain(&mut self) -> &mut dyn Terrain {
        match self {
            Self::Rigid(t) => &mut **t,
            Self::Scm(t) => &mut **t,
            Self::Omp(t) => &mut **t,
            Self::Dem(t) => &mut **t,
            Self::Sph(t) => &mut **t,
        }
    }

    fn add_obstacle(&mut self, o: RigidObstacle) -> Result<(), CosimError> {
        match self {
            Self::Rigid(t) => t.add_obstacle(o),
            Self::Scm(t) => t.add_obstacle(o),
            Self::Omp(t) => t.add_obstacle(o),
            Self::Dem(t) => t.add_obstacle(o),
            Self::Sph(t) => t.add_obstacle(o),
        }
    }

    fn obstacle(&self, k: usize) -> Option<BodyState> {
        match self {
            Self::Rigid(t) => t.obstacle(k),
            Self::Scm(t) => t.obstacle(k),
            Self::Omp(t) => t.obstacle(k),
            Self::Dem(t) => t.obstacle(k),
            Self::Sph(t) => t.obstacle(k),
        }
    }

    fn set_obstacle(&mut self, k: usize, s: &BodyState) -> bool {
        match self {
            Self::Rigid(t) => t.set_obstacle(k, s),
            Self::Scm(t) => t.set_obstacle(k, s),
            Self::Omp(t) => t.set_obstacle(k, s),
            Self::Dem(t) => t.set_obstacle(k, s),
            Self::Sph(t) => t.set_obstacle(k, s),
        }
    }

    fn move_body(&mut self, i: usize, s: &BodyState) -> bool {
        match self {
            Self::Rigid(t) => t.move_body(i, s),
            Self::Scm(t) => t.move_body(i, s),
            Self::Omp(t) => t.move_body(i, s),
            Self::Dem(t) => t.move_body(i, s),
            Self::Sph(t) => t.move_body(i, s),
        }
    }

    fn move_mesh(&mut self, i: usize, s: &MeshState) -> bool {
        match self {
            Self::Rigid(t) => t.move_mesh(i, s),
            Self::Scm(t) => t.move_mesh(i, s),
            Self::Omp(t) => t.move_mesh(i, s),
            Self::Dem(_) => false,
            Self::Sph(t) => t.move_mesh(i, s),
        }
    }
}

fn with<R>(none: R, f: impl FnOnce(&mut Open) -> R) -> R {
    TERRAIN.with_borrow_mut(|t| t.as_mut().map_or(none, f))
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Position, rotation (w, x, y, z), velocity and angular velocity.
fn body_state(v: &[f64; 13]) -> BodyState {
    BodyState {
        pos: vec3(&v[..3]),
        rot: Quat::new(v[3], v[4], v[5], v[6]),
        lin_vel: vec3(&v[7..10]),
        ang_vel: vec3(&v[10..]),
    }
}

/// The positions, then the velocities of the vertices of a mesh.
fn mesh_state(v: &[f64]) -> MeshState {
    let (p, dp) = v.split_at(v.len() / 2);
    let vectors = |v: &[f64]| v.as_chunks::<3>().0.iter().map(|v| vec3(v)).collect();
    MeshState {
        vpos: vectors(p),
        vvel: vectors(dp),
    }
}

/// Open the terrain node of the specification text in INPUT (at most 64 KiB):
/// `kind` 0 rigid with SMC contact, 1 rigid with NSC contact, 2 SCM, 3 and 4
/// granular OMP with SMC and NSC contact, 5 granular DEM, 6
/// granular SPH, with terrain step `step_size` (s). False, with the previous node kept, for an invalid text or
/// value and for more than 2^17 nodes of an SCM grid. A granular bed is built
/// by [cosim_terrain_settle] or [cosim_terrain_initialize], which refuse more
/// than 8000 particles (OMP with SMC; 3840 with NSC, 16,000 for DEM).
#[no_mangle]
pub extern "C" fn cosim_terrain_open(kind: u32, step_size: f64, compiled_quirks: bool) -> bool {
    if !(step_size.is_finite() && step_size > 0.) {
        return false;
    }
    let node = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        Some(match kind {
            0 | 1 => {
                let method = contact_method(kind == 1);
                let mut t = RigidTerrain::from_json_with(text, method, compiled_quirks).ok()?;
                t.step_size = step_size;
                Node::Rigid(Box::new(t))
            }
            2 => {
                let mut t = ScmTerrain::from_json(text).ok()?;
                let across = |x: f64| 2. * (x / 2. / t.spacing).ceil() + 1.;
                if across(t.length) * across(t.width) > MAX_GRID_NODES as f64 {
                    return None;
                }
                t.step_size = step_size;
                t.compiled_quirks = compiled_quirks;
                Node::Scm(Box::new(t))
            }
            3 | 4 => {
                let method = contact_method(kind == 4);
                let mut t =
                    GranularOmpTerrain::from_json_with(text, method, compiled_quirks).ok()?;
                let [particles, contacts] = if kind == 4 { NSC_LIMITS } else { SMC_LIMITS };
                t.set_limits(particles, contacts);
                t.step_size = step_size;
                Node::Omp(Box::new(t))
            }
            5 => {
                let mut t = GranularDemTerrain::from_json(text, compiled_quirks).ok()?;
                t.step_size = step_size;
                Node::Dem(Box::new(t))
            }
            6 => {
                let mut t = GranularSphTerrain::from_json(text, compiled_quirks).ok()?;
                t.step_size = step_size;
                Node::Sph(Box::new(t))
            }
            _ => return None,
        })
    });
    let open = node.map(|node| Open {
        node,
        obj_bytes: 0,
        objects: Vec::new(),
        locations: Vec::new(),
    });
    let ok = open.is_some();
    if ok {
        TERRAIN.set(open);
    }
    ok
}

/// `AddRigidObstacle` before [cosim_terrain_initialize]: 22 doubles in INPUT
/// (density in kg/m3, position, rotation, center and dimensions of the box in
/// m, then friction, restitution, Young modulus, Poisson ratio, kn, gn, kt,
/// gt), then the name of the mesh, a NUL byte and the text of the OBJ file (at
/// most 256 KiB for all obstacles).
/// False, with the node unchanged, for an invalid obstacle.
#[no_mangle]
pub extern "C" fn cosim_terrain_add_obstacle() -> bool {
    let parsed = INPUT.with_borrow(|b| {
        let (head, obj) = b.split_at_checked(22 * 8)?;
        let mut v = [0.; 22];
        for (v, b) in v.iter_mut().zip(head.as_chunks::<8>().0) {
            *v = f64::from_le_bytes(*b);
        }
        let end = obj.iter().position(|&b| b == 0)?;
        let (name, obj) = (&obj[..end], &obj[end + 1..]);
        if name.len() > MAX_OBSTACLE_NAME || obj.len() > MAX_OBJ_BYTES {
            return None;
        }
        let f = |k: usize| v[14 + k] as f32;
        let obstacle = RigidObstacle {
            mesh: TriangleMesh::from_obj(std::str::from_utf8(obj).ok()?).ok()?,
            name: std::str::from_utf8(name).ok()?.into(),
            density: v[0],
            position: vec3(&v[1..]),
            rotation: Quat::new(v[4], v[5], v[6], v[7]),
            box_center: vec3(&v[8..]),
            box_dimensions: vec3(&v[11..]),
            material: ContactMaterial {
                mu: f(0),
                cr: f(1),
                young: f(2),
                poisson: f(3),
                kn: f(4),
                gn: f(5),
                kt: f(6),
                gt: f(7),
            },
        };
        Some((obstacle, obj.len()))
    });
    let Some((obstacle, bytes)) = parsed else {
        return false;
    };
    with(false, |t| {
        let ok = t.obj_bytes + bytes <= MAX_OBJ_BYTES && t.node.add_obstacle(obstacle).is_ok();
        if ok {
            t.obj_bytes += bytes;
        }
        ok
    })
}

/// `SetInputFromCheckpoint` of an SCM or a granular node with the text in
/// INPUT, before the node is built. False, with the node unchanged, for a
/// rigid or an SPH node, an SCM text that is no checkpoint (a granular node reads it when
/// it is built) and a text above 16 MiB.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_checkpoint() -> bool {
    INPUT.with_borrow(|b| match std::str::from_utf8(b) {
        Ok(text) => with(false, |t| match &mut t.node {
            Node::Scm(s) => s.set_checkpoint(text),
            Node::Omp(s) => s.system().is_none() && s.set_checkpoint(text),
            Node::Dem(s) => s.dem().is_none() && s.set_checkpoint(text),
            Node::Rigid(_) | Node::Sph(_) => false,
        }),
        Err(_) => false,
    })
}

/// `SetNumThreads` of an SCM or a granular OMP node before it is built: the
/// count that its system keeps. False, unchanged, for another node.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_threads(count: i32) -> bool {
    with(false, |t| match &mut t.node {
        Node::Scm(s) if s.system().is_none() => {
            s.num_threads = count;
            true
        }
        Node::Omp(s) if s.system().is_none() => {
            s.num_threads = count;
            true
        }
        _ => false,
    })
}

/// `SetWallThickness` (m) of a granular OMP node before it is built. False,
/// unchanged, for another node and for a thickness that is negative or not
/// finite.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_walls(thickness: f64) -> bool {
    with(false, |t| match &mut t.node {
        Node::Omp(s) if s.system().is_none() && thickness.is_finite() && thickness >= 0. => {
            s.wall_thickness = thickness;
            true
        }
        _ => false,
    })
}

/// `SetIntegratorType` of a granular DEM node before it is built, with the
/// codes of [crate::dem::Integrator]. False, unchanged, for another node or
/// code.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_integrator(code: u32) -> bool {
    let scheme = u8::try_from(code).ok().and_then(|c| c.try_into().ok());
    with(false, |t| match (&mut t.node, scheme) {
        (Node::Dem(s), Some(scheme)) if s.dem().is_none() => {
            s.integrator = scheme;
            true
        }
        _ => false,
    })
}

/// `Settle` of a granular node, before [cosim_terrain_initialize]: for `time`
/// s (`SetSettlingTime`), or with `energy` (J) other than NaN until the kinetic
/// energy is at most that after 0.1 s (`SetSettlingKineticEneryThreshold`),
/// with a particle file at `fps` per second (`EnableSettlingOutput`), none for
/// 0. Returns the number of steps, or -1 with the node unchanged.
#[no_mangle]
pub extern "C" fn cosim_terrain_settle(time: f64, energy: f64, fps: f64) -> i32 {
    let output = fps != 0.;
    let threshold = (!energy.is_nan()).then_some(energy);
    // Every setting and the bed change together or not at all.
    macro_rules! settle {
        ($t:expr) => {{
            let mut next = $t.clone();
            next.settling_time = time;
            next.settling_energy = threshold;
            next.settling_output = output;
            if output {
                next.settling_fps = fps;
            }
            let steps = next.settle().ok().map(|s| s.steps);
            if steps.is_some() {
                *$t = next;
            }
            steps
        }};
    }
    with(None, |t| {
        if !t.objects.is_empty() {
            return None;
        }
        match &mut t.node {
            Node::Omp(s) => settle!(s),
            Node::Dem(s) => settle!(s),
            _ => None,
        }
    })
    .and_then(|n| i32::try_from(n).ok())
    .unwrap_or(-1)
}

/// The granular bed into DATA: particles, kinetic energy (J,
/// `CalcTotalKineticEnergy`), highest particle center (m, `CalcCurrentHeight`),
/// packing density and depth (m, `CalculatePackingDensity`). Returns the count
/// (5), or 0 for another node or before the bed is built.
#[no_mangle]
pub extern "C" fn cosim_terrain_bed() -> usize {
    let bed = with(None, |t| {
        let (n, ke, z, p) = match &t.node {
            Node::Omp(s) => (
                s.num_particles(),
                s.kinetic_energy(),
                s.current_height(),
                s.packing_density(),
            ),
            Node::Dem(s) => (
                s.num_particles(),
                s.kinetic_energy(),
                s.current_height(),
                s.packing_density(),
            ),
            _ => return None,
        };
        let (density, depth) = p?;
        Some([n as f64, ke?, z?, density, depth])
    });
    bed.map_or(0, |b| publish(&b))
}

/// The objects of the list in INPUT: for each one the load mass and the
/// numbers of its geometry.
fn setup(v: &[f64], mesh: bool) -> Option<TerrainSetup> {
    let mut setup = TerrainSetup {
        wheeled: true,
        interface: Some(if mesh {
            InterfaceType::Mesh
        } else {
            InterfaceType::Body
        }),
        ..TerrainSetup::default()
    };
    let mut rest = v;
    while let [mass, tail @ ..] = rest {
        if setup.load_mass.len() == MAX_OBJECTS {
            return None;
        }
        let (geometry, tail) = CosimGeometry::from_numbers(tail).ok()?;
        setup.object_map.push(setup.load_mass.len());
        setup.load_mass.push(*mass);
        setup.locations.push(Vec3::ZERO);
        setup.geometry.push(geometry);
        rest = tail;
    }
    let vertices = |g: &CosimGeometry| g.meshes.iter().map(|m| m.vertices.len()).sum::<usize>();
    let total: usize = setup.geometry.iter().map(vertices).sum();
    (!setup.geometry.is_empty() && total <= MAX_VERTICES).then_some(setup)
}

/// The files of "Patch data files" of a granular SPH node, before
/// [cosim_terrain_initialize]: in INPUT the texts of the particles, the
/// boundary markers and the path, separated by NUL bytes, at most 4 MiB. False,
/// with the node unchanged, for another node, a box patch and invalid texts.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_patch_files() -> bool {
    INPUT.with_borrow(|b| {
        let Some(text) = (b.len() <= MAX_PATCH_BYTES)
            .then(|| std::str::from_utf8(b).ok())
            .flatten()
        else {
            return false;
        };
        let mut parts = text.split('\0');
        let (Some(sph), Some(bce), Some(path), None) =
            (parts.next(), parts.next(), parts.next(), parts.next())
        else {
            return false;
        };
        with(false, |t| match &mut t.node {
            Node::Sph(s) => s.set_patch_files(sph, bce, path),
            _ => false,
        })
    })
}

/// The initial locations (m) of the objects of the next
/// [cosim_terrain_initialize] in INPUT, three doubles each (`m_init_loc`, which
/// the MBS node sends), at the origin when empty. False, with the locations
/// kept, for an initialized node and invalid numbers.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_locations() -> bool {
    let Some(v) = input_numbers().filter(|v| {
        v.len() % 3 == 0 && v.len() <= 3 * MAX_OBJECTS && v.iter().all(|x| x.is_finite())
    }) else {
        return false;
    };
    with(false, |t| {
        let ok = t.objects.is_empty();
        if ok {
            t.locations = v.as_chunks::<3>().0.iter().map(|v| vec3(v)).collect();
        }
        ok
    })
}

/// `OnInitialize` with the MESH (`mesh`) or the BODY interface: doubles in
/// INPUT, for each object its load mass (kg) and its geometry list (see
/// `CosimGeometry::to_numbers`), at most 256 objects and 8192 vertices together. False, with
/// the node unchanged, for invalid objects, another number of objects than of
/// locations in [cosim_terrain_set_locations] and an initialized node.
#[no_mangle]
pub extern "C" fn cosim_terrain_initialize(mesh: bool) -> bool {
    let Some(mut setup) = input_numbers().and_then(|v| setup(&v, mesh)) else {
        return false;
    };
    with(false, |t| {
        if !t.locations.is_empty() {
            if t.locations.len() != setup.locations.len() {
                return false;
            }
            setup.locations.clone_from(&t.locations);
        }
        if !t.objects.is_empty() || t.node.terrain().on_initialize(&setup).is_err() {
            return false;
        }
        let size = |g: &CosimGeometry| Some(g.meshes.first()?.vertices.len());
        t.objects = setup
            .geometry
            .iter()
            .map(|g| size(g).filter(|_| mesh))
            .collect();
        true
    })
}

/// Solve the contacts of an initialized rigid node with NSC contact by APGD,
/// with at most `max_iterations` (100,000) and `tolerance`. False, with the
/// solver unchanged, for another node or value.
#[no_mangle]
pub extern "C" fn cosim_terrain_apgd(max_iterations: usize, tolerance: f64) -> bool {
    with(false, |t| {
        let Node::Rigid(r) = &mut t.node else {
            return false;
        };
        let nsc = r.method == contact_method(true);
        let Some(sys) = r.system_mut().filter(|_| nsc) else {
            return false;
        };
        let ok = max_iterations <= MAX_ITERATIONS
            && sys.set_apgd_settings(Apgd {
                max_iterations,
                tolerance,
                ..Apgd::default()
            });
        if ok {
            sys.joint_solver = crate::joints::Solver::Apgd;
        }
        ok
    })
}

/// The state of object `i` in INPUT: 13 doubles for a body
/// (`UpdateRigidProxy`: position, rotation, velocity and angular velocity), or
/// the positions, then the velocities of the vertices of a mesh
/// (`UpdateMeshProxy`). False, with the node unchanged, for an invalid state.
#[no_mangle]
pub extern "C" fn cosim_terrain_move(i: usize) -> bool {
    let Some(v) = input_numbers() else {
        return false;
    };
    with(false, |t| match t.objects.get(i) {
        Some(None) => {
            <&[f64; 13]>::try_from(&v[..]).is_ok_and(|v| t.node.move_body(i, &body_state(v)))
        }
        Some(Some(n)) if v.len() == 6 * n => t.node.move_mesh(i, &mesh_state(&v)),
        _ => false,
    })
}

/// The load on object `i` into DATA: point, force (N) and moment (N m) of a
/// body (`GetForceRigidProxy`), or the index and the force of each loaded
/// vertex of a mesh (`GetForceMeshProxy`). Returns the count plus one, or 0
/// for no such object.
#[no_mangle]
pub extern "C" fn cosim_terrain_force(i: usize) -> usize {
    with(0, |t| {
        let node = t.node.terrain();
        match t.objects.get(i) {
            Some(None) => {
                let f = node.rigid_force(i);
                let v = [f.point, f.force, f.moment].map(|v| [v.x, v.y, v.z]);
                publish(v.as_flattened()) + 1
            }
            Some(Some(_)) => {
                let c = node.mesh_force(i);
                let v = c.vidx.iter().zip(&c.vforce);
                let v: Vec<f64> = v
                    .flat_map(|(&k, f)| [f64::from(k), f.x, f.y, f.z])
                    .collect();
                publish(&v) + 1
            }
            None => 0,
        }
    })
}

/// `Advance(step)` in terrain steps (at most 2^20). False on failure, with
/// the node of the last completed terrain step.
#[no_mangle]
pub extern "C" fn cosim_terrain_advance(step: f64) -> bool {
    with(false, |t| t.node.terrain().advance(step).is_ok())
}

/// The state of obstacle `k` into DATA, 13 doubles as for a body in
/// [cosim_terrain_move]. Returns the count, or 0 for no such obstacle or
/// before the initialization.
#[no_mangle]
pub extern "C" fn cosim_terrain_obstacle(k: usize) -> usize {
    with(0, |t| {
        t.node.obstacle(k).map_or(0, |s| {
            let (p, q, v, w) = (s.pos, s.rot, s.lin_vel, s.ang_vel);
            publish(&[
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ])
        })
    })
}

/// Set the state of obstacle `k` from the 13 doubles in INPUT. False, with
/// the node unchanged, for an invalid state or no such obstacle.
#[no_mangle]
pub extern "C" fn cosim_terrain_set_obstacle(k: usize) -> bool {
    let v: Option<[f64; 13]> = input_numbers().and_then(|v| v.try_into().ok());
    v.is_some_and(|v| with(false, |t| t.node.set_obstacle(k, &body_state(&v))))
}

/// A text of the node into INPUT: `kind` 0 the file `settings.info`, 1 the
/// checkpoint of a built SCM or granular node; of a granular one also 2 the
/// file of `OnOutputData`, 3 `settling_stats.info` with the wall-clock time
/// `time` (s), 4 the settling file `k` (from 0) and 5 the particles of
/// `OutputVisualizationData` (DEM, SPH); 6 the bodies of `OutputVisualizationData`
/// (rigid and granular nodes; the obstacles of DEM and SPH) with the identifier `k` for
/// the first one. For SPH, 2 gives the files of output frame `k`: each name, a
/// NUL byte, the text and a NUL byte. Returns the length plus one, or 0 for no
/// such text.
#[no_mangle]
pub extern "C" fn cosim_terrain_text(kind: u32, k: usize, time: f64) -> usize {
    let id = i32::try_from(k).ok();
    put_text(with(None, |t| match (&mut t.node, kind) {
        (Node::Rigid(r), 6) => r.visualization_file(id?),
        (Node::Omp(s), 6) => s.visualization_file(id?),
        (Node::Dem(s), 6) => s.obstacle_file(id?),
        (Node::Rigid(r), 0) => Some(r.settings_info()),
        (Node::Scm(s), 0) => Some(s.settings_info()),
        (Node::Scm(s), 1) => s.write_checkpoint(),
        (Node::Omp(s), 0) => s.settings_info(),
        (Node::Omp(s), 1) => s.write_checkpoint(),
        (Node::Omp(s), 2) => s.particle_file(),
        (Node::Omp(s), 3) => s.settling_info(time),
        (Node::Omp(s), 4) => s.settling_files().get(k).cloned(),
        (Node::Dem(s), 0) => s.settings_info(),
        (Node::Dem(s), 1) => s.write_checkpoint(),
        (Node::Dem(s), 2) => s.particle_file(),
        (Node::Dem(s), 3) => s.settling_info(time),
        (Node::Dem(s), 4) => s.settling_files().get(k).cloned(),
        (Node::Dem(s), 5) => s.visualization_file(),
        (Node::Sph(s), 0) => Some(s.settings_info()),
        (Node::Sph(s), 2) => {
            let files = s.output_files(u32::try_from(k).ok()?)?;
            Some(
                files
                    .iter()
                    .map(|(name, t)| format!("{name}\0{t}\0"))
                    .collect(),
            )
        }
        (Node::Sph(s), 5) => s.visualization_file(),
        (Node::Sph(s), 6) => s.obstacle_file(id?),
        _ => None,
    }))
}

/// `PrintMeshProxiesUpdateData` for mesh object `i` of a granular OMP node and
/// the state in INPUT, as for [cosim_terrain_move], into INPUT. Returns the
/// length plus one, or 0 for no such object or an invalid state.
#[no_mangle]
pub extern "C" fn cosim_terrain_mesh_report(i: usize) -> usize {
    let v = input_numbers();
    put_text(with(None, |t| {
        let v = v.filter(|v| t.objects.get(i) == Some(&Some(v.len() / 6)) && v.len() % 6 == 0)?;
        let Node::Omp(s) = &t.node else { return None };
        s.mesh_proxy_report(i, &mesh_state(&v))
    }))
}

/// Into DATA: time (s), length and width of the patch (m), initial height
/// (`GetInitHeight`, m), 1 when the node supports the MESH interface,
/// contacts of the last terrain step (`GetNumContacts`; 0 for SCM, as in the
/// C++), objects, threads of the system (0 before the initialization) and
/// type code (`GetType`, see `cosim_terrain_type_name`). Returns the count (9), or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_terrain_summary() -> usize {
    with(0, |t| {
        let (length, width, contacts, kind) = match &t.node {
            Node::Rigid(r) => (r.length, r.width, r.num_contacts(), r.terrain_type()),
            Node::Scm(s) => (s.length, s.width, 0, s.terrain_type()),
            Node::Omp(s) => (s.length, s.width, s.num_contacts(), s.terrain_type()),
            Node::Dem(s) => (s.length, s.width, s.num_contacts(), s.terrain_type()),
            Node::Sph(s) => (s.length, s.width, s.num_contacts(), s.terrain_type()),
        };
        let clock = |s: &crate::physics::System| (s.time(), s.num_threads_chrono());
        let (time, threads) = match &t.node {
            Node::Rigid(r) => r.system().map(clock),
            Node::Scm(s) => s.system().map(clock),
            Node::Omp(s) => s
                .system()
                .map(|b| (b.time(), s.num_threads.max(0).unsigned_abs())),
            Node::Dem(s) => s.dem().map(|d| (d.time(), 1)),
            Node::Sph(s) => s.system().map(clock),
        }
        .unwrap_or((0., 0));
        let node = t.node.terrain();
        publish(&[
            time,
            length,
            width,
            node.init_height(),
            f64::from(u8::from(node.supports_mesh())),
            contacts as f64,
            t.objects.len() as f64,
            f64::from(threads),
            f64::from(kind.code()),
        ])
    })
}
