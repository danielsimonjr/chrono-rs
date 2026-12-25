//! The FEA meshes and the added boundaries of the system of [super::sph_run::sph_run_create].
use super::{
    fsi_interface::{input, read, Reader},
    sph_run::run_mut,
};
use crate::{
    fsi::{FsiMeshForce, FsiMeshState},
    math::{Frame, Quat, Vec3},
    mbs_yaml::fsi::NodeDirections,
    sph::run::System,
};

fn edit(f: impl FnOnce(&mut System) -> bool) -> i32 {
    match run_mut(f) {
        Some(true) => 1,
        _ => -1,
    }
}

/// `AddFsiBoundary`: fixed boundary markers at the points of DATA (3 values each, m) in the frame at
/// `(x, y, z)` with the quaternion `e`. Returns the marker count of the system, or -1 (unchanged)
/// without a system, after the first step or for refused input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_run_add_boundary(
    x: f64,
    y: f64,
    z: f64,
    e0: f64,
    e1: f64,
    e2: f64,
    e3: f64,
) -> i32 {
    let points = input(|r| {
        (0..r.len() / 3)
            .map(|_| r.vector())
            .collect::<Option<Vec<_>>>()
    });
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(e0, e1, e2, e3),
    };
    let count = points.and_then(|p| {
        run_mut(|s| {
            s.add_boundary(&p, frame)
                .then(|| s.state().position.len() as i32)
        })
    });
    count.flatten().unwrap_or(-1)
}

/// `UseNodeDirections`: 0 NONE, 1 AVERAGE, 2 EXACT. Returns 1, or -1 (unchanged) without a system, for
/// another value, after the first step, or for EXACT before states with directions.
#[no_mangle]
pub extern "C" fn sph_run_node_directions(mode: u32) -> i32 {
    let mode = match mode {
        0 => NodeDirections::None,
        1 => NodeDirections::Average,
        2 => NodeDirections::Exact,
        _ => return -1,
    };
    edit(|s| s.use_node_directions(mode))
}

/// The node states of all meshes. DATA: the number of 1-D and of 2-D meshes; per mesh its node count,
/// whether it has directions, and per node position (m), velocity (m/s), acceleration (m/s²) and, if
/// given, direction. Returns 1, or -1 (unchanged) without a system or for refused input.
#[no_mangle]
pub extern "C" fn sph_run_mesh_states() -> i32 {
    fn mesh(r: &mut Reader) -> Option<FsiMeshState> {
        let [n, directions] = r.element()?;
        if n > r.len() || directions > 1 {
            return None;
        }
        let mut s = FsiMeshState {
            has_node_directions: directions == 1,
            ..Default::default()
        };
        for _ in 0..n {
            s.pos.push(r.vector()?);
            s.vel.push(r.vector()?);
            s.acc.push(r.vector()?);
            if directions == 1 {
                s.dir.push(r.vector()?);
            }
        }
        Some(s)
    }
    let states = input(|r| {
        let [one, two] = r.element()?;
        if one.max(two) > r.len() {
            return None;
        }
        let mut meshes = |n| (0..n).map(|_| mesh(r)).collect::<Option<Vec<_>>>();
        Some((meshes(one)?, meshes(two)?))
    });
    states.map_or(-1, |(one, two)| edit(|s| s.set_mesh_states(&one, &two)))
}

/// Publish the fluid forces on the nodes of the meshes: the number of 1-D and of 2-D meshes; per mesh
/// its node count and per node the force (N). Returns the number of values, or -1 without a system.
#[no_mangle]
pub extern "C" fn sph_run_mesh_forces() -> i32 {
    read(run_mut(|s| {
        let (one, two) = s.mesh_forces();
        let mut out = vec![one.len() as f64, two.len() as f64];
        let mut mesh = |m: &FsiMeshForce| {
            out.push(m.force.len() as f64);
            out.extend(m.force.iter().flat_map(|f| [f.x, f.y, f.z]));
        };
        one.iter().chain(&two).for_each(&mut mesh);
        out
    }))
}

/// `SetActiveDomainMesh1D` (`dim` 1) or `SetActiveDomainMesh2D` (2): the active box from
/// `(x0, y0, z0)` to `(x1, y1, z1)` about each node of mesh `id` (m). Returns 1, or -1 (unchanged)
/// without a system, for an unknown mesh or for an inverted or non-finite box.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_run_active_domain_mesh(
    dim: u32,
    id: u32,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
) -> i32 {
    let (id, min, max) = (id as usize, Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1));
    edit(|s| match dim {
        1 => s.set_active_domain_mesh_1d(id, min, max),
        2 => s.set_active_domain_mesh_2d(id, min, max),
        _ => false,
    })
}
