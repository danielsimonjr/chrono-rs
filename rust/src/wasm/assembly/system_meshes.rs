//! The finite element meshes of the instance's system (ChSystem::AddMesh and the other mesh calls of ChAssembly), stepped
//! with its bodies by `step`. A mesh is built by the `fea_step_*` calls and moved here; `fea_step_select` then names it for
//! the calls that read it or load it.
use super::{input_name, DATA, WORLD};
use crate::math::Vec3;

fn index(id: Option<usize>) -> i32 {
    id.and_then(|i| i32::try_from(i).ok()).unwrap_or(-1)
}

fn write(values: Vec<f64>) -> usize {
    let len = values.len();
    DATA.with(|data| data.replace(values));
    len
}

/// `ChSystem::AddMesh` with the mesh of `fea_step_new`, which leaves its place there: its index, or -1 with the mesh
/// kept there for a full system.
#[no_mangle]
pub extern "C" fn system_mesh_add() -> i32 {
    index(super::super::fea_step::move_to_system())
}

/// `ChSystem::RemoveMesh`; false for a missing mesh or one that a link of the system uses.
#[no_mangle]
pub extern "C" fn system_mesh_remove(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.remove_mesh(id))
}

/// `ChSystem::RemoveAllMeshes` with the links to their nodes: the number of meshes removed.
#[no_mangle]
pub extern "C" fn system_meshes_remove_all() -> usize {
    WORLD.with_borrow_mut(|world| world.remove_all_meshes())
}

/// `ChSystem::GetMeshes` and `GetNumMeshes`: write the indices of the meshes that were not removed and return their number.
#[no_mangle]
pub extern "C" fn system_mesh_ids() -> usize {
    write(WORLD.with_borrow(|world| world.mesh_ids().into_iter().map(|i| i as f64).collect()))
}

/// `ChObj::SetName` of mesh `id` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn system_mesh_set_name(id: usize) -> bool {
    input_name(|name| WORLD.with_borrow_mut(|world| world.set_mesh_name(id, name).then_some(())))
        .is_some()
}

/// `ChSystem::SearchMesh` for the UTF-8 name in the input: the index of the first mesh with it, or -1.
#[no_mangle]
pub extern "C" fn system_mesh_search() -> i32 {
    index(input_name(|name| {
        WORLD.with_borrow(|world| world.search_mesh(name))
    }))
}

/// `ChMesh::SetAutomaticGravity` (0 or 1) of mesh `id`; false for a missing mesh.
#[no_mangle]
pub extern "C" fn system_mesh_set_automatic_gravity(id: usize, on: bool) -> bool {
    WORLD.with_borrow_mut(|world| world.set_mesh_automatic_gravity(id, on))
}

/// `ChMesh::GetAutomaticGravity` of mesh `id`: 0 or 1, or -1 for a missing mesh.
#[no_mangle]
pub extern "C" fn system_mesh_automatic_gravity(id: usize) -> i32 {
    WORLD
        .with_borrow(|world| world.mesh_automatic_gravity(id))
        .map_or(-1, i32::from)
}

/// A link between the node `node` of mesh `mesh` and a body, made from their current state: `kind` 0 a
/// `ChLinkNodeFrame` at the world point (x, y, z), 1 a `ChLinkNodeSlopeFrame` along that world direction, 2 a
/// `ChLinkMateFix`. Without `given` the point is the node and the direction its slope. Its index, or -1.
#[no_mangle]
pub extern "C" fn system_mesh_link(
    kind: u32,
    mesh: usize,
    node: usize,
    body: usize,
    given: bool,
    x: f64,
    y: f64,
    z: f64,
) -> i32 {
    let at = given.then(|| Vec3::new(x, y, z));
    index(WORLD.with_borrow_mut(|world| {
        let link = match kind {
            0 => world.node_frame_link(mesh, node, body, at),
            1 => world.node_slope_frame_link(mesh, node, body, at),
            2 => world.mate_fix_link(mesh, node, body),
            _ => None,
        }?;
        world.add_mesh_link(mesh, link)
    }))
}

/// Write the multipliers of link `id` between a mesh node and a body in the last step (N, N m); return their number, or
/// 0 for a missing link.
#[no_mangle]
pub extern "C" fn system_mesh_link_reaction(id: usize) -> usize {
    match WORLD.with_borrow(|world| world.mesh_link_reaction(id).map(<[f64]>::to_vec)) {
        Some(r) => write(r),
        None => 0,
    }
}
