//! Item lists of `ChCmsAssembly` and the reduced assembly stepped with its boundary items. One
//! container and one system per instance. Item data cross the boundary on DATA; results replace
//! it. Counts are checked against the limits of [crate::cms::CmsItems] before any allocation.
//!
//! Item layout on DATA: the node count, then 24 values per node (position 3, rotation 4 (w, x, y,
//! z), velocity 3, angular velocity 3, mass, inertia 9 by rows, fixed 0 or 1); the block count,
//! then per block its node count k, k pairs (item, node) and the K, R, M matrices (6k x 6k each,
//! row-major); the row count, then per row (item, node, item, node), the 12 Jacobian entries and
//! the unilateral flag.
use super::super::{
    geometry::DATA,
    link_mate::{placed, PLACED_VALUES},
    mesh_io::text,
};
use crate::{
    cms::{
        CmsAssembly, CmsBlock, CmsDamping, CmsItem, CmsItems, CmsNode, CmsRow, CmsSettings,
        CmsSystem, ItemCounts, ItemKind, Mat, ModalSolver, Modes, NodeRef, MAX_BLOCKS, MAX_NODES,
        MAX_ROWS,
    },
    math::{Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static ITEMS: RefCell<CmsItems> = RefCell::new(CmsItems::new());
    static SYSTEM: RefCell<Option<CmsSystem>> = const { RefCell::new(None) };
}

const KINDS: [ItemKind; 4] = [
    ItemKind::Body,
    ItemKind::Link,
    ItemKind::Mesh,
    ItemKind::Other,
];

fn output(values: Vec<f64>) -> usize {
    let n = values.len();
    DATA.with(|d| d.replace(values));
    n
}

fn count(x: f64, max: usize) -> Option<usize> {
    (x.is_finite() && x >= 0. && x.fract() == 0. && x <= max as f64).then_some(x as usize)
}

fn reference(item: f64, node: f64) -> Option<NodeRef> {
    Some(NodeRef {
        item: count(item, u32::MAX as usize)? as u32,
        node: count(node, MAX_NODES)?,
    })
}

// Parse one item of the layout of the module documentation.
fn parse(kind: ItemKind, data: &[f64]) -> Option<CmsItem> {
    let mut data = data;
    let mut take = |k: usize| data.split_off(..k);
    let nodes = count(take(1)?[0], MAX_NODES)?;
    let mut list = Vec::with_capacity(nodes);
    for _ in 0..nodes {
        let v = take(24)?;
        let m = |at: usize| [0, 1, 2].map(|i| [0, 1, 2].map(|j| v[at + 3 * i + j]));
        let mut node = CmsNode::new(
            Vec3::new(v[0], v[1], v[2]),
            Quat::new(v[3], v[4], v[5], v[6]),
            v[13],
            m(14),
        );
        node.velocity = Vec3::new(v[7], v[8], v[9]);
        node.angular_velocity = Vec3::new(v[10], v[11], v[12]);
        node.fixed = match v[23] {
            0. => false,
            1. => true,
            _ => return None,
        };
        list.push(node);
    }
    let blocks = count(take(1)?[0], MAX_BLOCKS)?;
    let mut elements = Vec::new();
    for _ in 0..blocks {
        let k = count(take(1)?[0], MAX_NODES)?;
        let refs = take(2 * k)?;
        let nodes = refs
            .chunks(2)
            .map(|p| reference(p[0], p[1]))
            .collect::<Option<Vec<_>>>()?;
        let size = 36 * k * k;
        let (kk, r, m) = (take(size)?, take(size)?, take(size)?);
        elements.push(CmsBlock {
            nodes,
            stiffness: kk.to_vec(),
            damping: r.to_vec(),
            mass: m.to_vec(),
        });
    }
    let rows = count(take(1)?[0], MAX_ROWS)?;
    let mut constraints = Vec::new();
    for _ in 0..rows {
        let v = take(17)?;
        constraints.push(CmsRow {
            nodes: [reference(v[0], v[1])?, reference(v[2], v[3])?],
            jacobian: [
                std::array::from_fn(|j| v[4 + j]),
                std::array::from_fn(|j| v[10 + j]),
            ],
            unilateral: match v[16] {
                0. => false,
                1. => true,
                _ => return None,
            },
        });
    }
    if !data.is_empty() {
        return None;
    }
    let item = match kind {
        ItemKind::Body if list.len() == 1 && elements.is_empty() && constraints.is_empty() => {
            CmsItem::body(list[0])
        }
        ItemKind::Mesh if constraints.is_empty() => CmsItem::mesh(list, elements),
        ItemKind::Link if list.is_empty() && elements.is_empty() => CmsItem::link(constraints),
        ItemKind::Other if list.is_empty() && constraints.is_empty() => CmsItem::other(elements),
        _ => return None,
    };
    Some(item)
}

/// Add the item on DATA to the boundary or the internal list of its kind (0 body, 1 link, 2 mesh,
/// 3 other), disabled or not (links and other items). Returns its identifier, or -1 with the lists
/// unchanged.
#[no_mangle]
pub extern "C" fn cms_items_add(kind: u32, internal: bool, disabled: bool) -> f64 {
    let Some(&kind) = KINDS.get(kind as usize) else {
        return -1.;
    };
    let Some(mut item) = DATA.with_borrow(|d| parse(kind, d)) else {
        return -1.;
    };
    if disabled && !item.set_disabled(true) {
        return -1.;
    }
    ITEMS.with_borrow_mut(|items| {
        let added = match (internal, kind) {
            (true, _) => items.add_internal(item),
            (false, ItemKind::Body) => items.add_body(item),
            (false, ItemKind::Link) => items.add_link(item),
            (false, ItemKind::Mesh) => items.add_mesh(item),
            (false, ItemKind::Other) => items.add_other_item(item),
        };
        added.map_or(-1., f64::from)
    })
}

/// Remove an item: from the internal list of `kind` (0 to 3), from any internal list (`kind` 4)
/// or from the boundary lists (`kind` 5). False if it is not there.
#[no_mangle]
pub extern "C" fn cms_items_remove(id: f64, kind: u32) -> bool {
    let Some(id) = count(id, u32::MAX as usize) else {
        return false;
    };
    let id = id as u32;
    ITEMS.with_borrow_mut(|items| {
        match kind {
            0 => items.remove_internal_body(id),
            1 => items.remove_internal_link(id),
            2 => items.remove_internal_mesh(id),
            3 => items.remove_internal_other_item(id),
            4 => items.remove_internal(id),
            5 => items.remove(id),
            _ => return false,
        }
        .is_ok()
    })
}

/// Remove all internal items of a kind (0 to 3), or clear both lists (4).
#[no_mangle]
pub extern "C" fn cms_items_remove_all(kind: u32) -> bool {
    ITEMS.with_borrow_mut(|items| {
        match kind {
            0 => items.remove_all_internal_bodies(),
            1 => items.remove_all_internal_links(),
            2 => items.remove_all_internal_meshes(),
            3 => items.remove_all_internal_other_items(),
            4 => items.clear(),
            _ => return false,
        }
        true
    })
}

/// Disable or enable a link or another item. False for a body, a mesh or an unknown item.
#[no_mangle]
pub extern "C" fn cms_items_set_disabled(id: f64, disabled: bool) -> bool {
    let Some(id) = count(id, u32::MAX as usize) else {
        return false;
    };
    ITEMS.with_borrow_mut(|items| {
        let mut ok = false;
        items
            .update_item(id as u32, |item| ok = item.set_disabled(disabled))
            .is_ok()
            && ok
    })
}

/// Counts on DATA: internal, boundary and whole assembly (9 each: bodies, links, meshes, other
/// items, position and velocity coordinates, constraints, bilateral, unilateral), then the sizes of
/// all lists (4) and of the internal lists (4). Returns 35.
#[no_mangle]
pub extern "C" fn cms_items_counts() -> usize {
    let values = ITEMS.with_borrow(|items| {
        let part = |c: ItemCounts| {
            [
                c.bodies,
                c.links,
                c.meshes,
                c.other_items,
                c.coords_pos,
                c.coords_vel,
                c.constraints,
                c.constraints_bilateral,
                c.constraints_unilateral,
            ]
        };
        let s = items.list_sizes();
        let mut v: Vec<f64> = [
            items.counts_internal(),
            items.counts_boundary(),
            items.counts(),
        ]
        .into_iter()
        .flat_map(part)
        .map(|x| x as f64)
        .collect();
        v.extend([s.bodies, s.links, s.meshes, s.other_items].map(|x| x as f64));
        v.extend(
            [
                items.bodies_internal().len(),
                items.links_internal().len(),
                items.meshes_internal().len(),
                items.other_items_internal().len(),
            ]
            .map(|x| x as f64),
        );
        v
    });
    output(values)
}

/// Identifiers of a list on DATA: kind 0 to 3, all items (boundary then internal) or the internal
/// ones only. Returns the count, or -1 for a wrong kind.
#[no_mangle]
pub extern "C" fn cms_items_list(kind: u32, internal_only: bool) -> i32 {
    let ids = ITEMS.with_borrow(|items| match (kind, internal_only) {
        (0, false) => Some(items.bodies()),
        (1, false) => Some(items.links()),
        (2, false) => Some(items.meshes()),
        (3, false) => Some(items.other_items()),
        (0, true) => Some(items.bodies_internal()),
        (1, true) => Some(items.links_internal()),
        (2, true) => Some(items.meshes_internal()),
        (3, true) => Some(items.other_items_internal()),
        _ => None,
    });
    let Some(ids) = ids else {
        return -1;
    };
    let n = ids.len();
    DATA.with(|d| d.replace(ids.into_iter().map(f64::from).collect()));
    n as i32
}

fn push(out: &mut Vec<f64>, m: &Mat) {
    out.extend([m.rows() as f64, m.cols() as f64]);
    out.extend_from_slice(m.data());
}

/// The full K, R, M and Cq (`GetSubassemblyMatrices`) on DATA, each as rows, columns and entries
/// by rows. Returns the length, or 0 if a block or a row names a node that is not in the assembly.
#[no_mangle]
pub extern "C" fn cms_items_matrices() -> usize {
    let Ok(matrices) = ITEMS.with_borrow(|items| items.subassembly_matrices()) else {
        return 0;
    };
    let mut out = Vec::new();
    for m in &matrices {
        push(&mut out, m);
    }
    output(out)
}

/// The files of `WriteSubassemblyMatrices` for the matrices selected by the bits of `mask` (1 M,
/// 2 K, 4 R, 8 Cq), as one text: each file is its name suffix, a new line and its lines, the files
/// separated by NUL bytes. Returns the length of the text, or -1.
#[no_mangle]
pub extern "C" fn cms_items_write(mask: u32, one_indexed: bool) -> i32 {
    let save = [1, 2, 4, 8].map(|b| mask & b != 0);
    match ITEMS.with_borrow(|items| items.write_subassembly_matrices(save, one_indexed)) {
        Ok(files) => text(
            files
                .into_iter()
                .map(|(name, body)| format!("{name}\n{body}"))
                .collect::<Vec<_>>()
                .join("\0"),
        ),
        Err(_) => -1,
    }
}

/// Archive the item lists (`ArchiveOut`) to the byte buffer read by `checkpoint_buffer`. Returns
/// the byte count, or 0 on failure.
#[no_mangle]
pub extern "C" fn cms_items_archive_out() -> usize {
    let Ok(bytes) = ITEMS.with_borrow(CmsItems::archive_out) else {
        return 0;
    };
    let len = bytes.len();
    super::super::geometry::INPUT.with(|input| input.replace(bytes));
    len
}

/// Replace the item lists by the archive in the byte buffer (`ArchiveIn`). Returns false with the
/// lists unchanged for a damaged or invalid archive.
#[no_mangle]
pub extern "C" fn cms_items_archive_in() -> bool {
    super::super::geometry::INPUT.with_borrow_mut(|bytes| {
        let ok = ITEMS.with_borrow_mut(|items| items.archive_in(bytes).is_ok());
        // Release the archive: the lists hold its values now.
        *bytes = Vec::new();
        ok
    })
}

/// Mass properties and frame of the centre of mass of the items (`ComputeMassCenterFrame`): DATA
/// receives the mass, the position (3), the rotation (w, x, y, z) and the inertia about the centre
/// of mass (9, by rows). Returns 17, or 0 without free node.
#[no_mangle]
pub extern "C" fn cms_items_mass_center(compiled_quirks: bool) -> usize {
    let Some(f) = ITEMS.with_borrow(|items| items.mass_center_frame(compiled_quirks)) else {
        return 0;
    };
    let (p, q) = (f.position, f.rotation);
    let mut out = vec![f.mass, p.x, p.y, p.z, q.w, q.x, q.y, q.z];
    out.extend(f.inertia.iter().flatten());
    output(out)
}

fn state_output(system: &CmsSystem) -> Vec<f64> {
    let (x, v) = system.assembly().state();
    let (f, _) = system.assembly().floating_frame();
    let mut out = vec![system.time(), x.len() as f64];
    out.extend(x);
    out.push(v.len() as f64);
    out.extend(v);
    out.push(system.accelerations().len() as f64);
    out.extend_from_slice(system.accelerations());
    out.extend([
        f.position.x,
        f.position.y,
        f.position.z,
        f.rotation.w,
        f.rotation.x,
        f.rotation.y,
        f.rotation.z,
    ]);
    out
}

/// Reduce the items with the Craig-Bampton modes on DATA (the mode count, the eigenvalues, then
/// the shapes on the internal coordinates one after the other), the floating frame F0, Rayleigh
/// damping and the internal node update, and start the system with the gravity. DATA receives the
/// frequencies, Psi, M_red, K_red and R_red (each matrix as rows, columns and entries), then the
/// state. `sparse_lu` chooses the sparse LU solver of `K_IIc` (`SetModalSolver`) in place of the
/// default sparse QR. After the gravity DATA holds the law of each active boundary link: its
/// identifier, then the constrained movements, the frames and the motion of a mate (`placed`).
/// Returns the length, or 0 with the previous system kept.
#[no_mangle]
pub extern "C" fn cms_system_start(
    frame: u32,
    gravity: u32,
    alpha: f64,
    beta: f64,
    internal_nodes_update: bool,
    sparse_lu: bool,
) -> usize {
    // The frame (7 values) and the gravity (3) follow the modes on DATA at the given offsets.
    let result = ITEMS.with_borrow(|items| {
        DATA.with_borrow(|d| -> Option<CmsSystem> {
            let (frame, gravity) = (frame as usize, gravity as usize);
            let f = d.get(frame..frame.checked_add(7)?)?;
            let g = d.get(gravity..gravity.checked_add(3)?)?;
            let (values, rest) = d[gravity + 3..].as_chunks::<{ 1 + PLACED_VALUES }>();
            if !rest.is_empty() || values.len() > items.links().len() {
                return None;
            }
            let laws: Vec<_> = values
                .iter()
                .map(|v| Some((count(v[0], u32::MAX as usize)? as u32, placed(&v[1..])?)))
                .collect::<Option<_>>()?;
            let model = items
                .full_model(
                    Vec3::new(f[0], f[1], f[2]),
                    Quat::new(f[3], f[4], f[5], f[6]),
                )
                .ok()?;
            let rows = 6 * model.internal_items;
            let nm = count(*d.first()?, 100usize.min(rows))?;
            if nm == 0 || frame != 1 + nm + nm * rows || gravity != frame + 7 {
                return None;
            }
            let modes = Modes {
                eigenvalues: d[1..1 + nm].to_vec(),
                vectors: (0..nm)
                    .map(|j| d[1 + nm + j * rows..1 + nm + (j + 1) * rows].to_vec())
                    .collect(),
            };
            let settings = CmsSettings {
                internal_nodes_update,
                modal_solver: if sparse_lu {
                    ModalSolver::SparseLu
                } else {
                    ModalSolver::SparseQr
                },
                ..CmsSettings::default()
            };
            let assembly = CmsAssembly::reduce_with_modes(
                &model,
                settings,
                &CmsDamping::Rayleigh { alpha, beta },
                modes,
            )
            .ok()?;
            CmsSystem::with_links(assembly, items, Vec3::new(g[0], g[1], g[2]), &laws).ok()
        })
    });
    let Some(system) = result else {
        return 0;
    };
    let mut out = vec![system.assembly().frequencies().len() as f64];
    out.extend_from_slice(system.assembly().frequencies());
    push(&mut out, system.assembly().reduction_matrix());
    let (m, k, r) = system.assembly().reduced_matrices();
    for x in [m, k, r] {
        push(&mut out, x);
    }
    out.extend(state_output(&system));
    SYSTEM.with(|s| s.replace(Some(system)));
    output(out)
}

/// Loads on the internal items from DATA (6 per item). False with the loads unchanged.
#[no_mangle]
pub extern "C" fn cms_system_set_applied() -> bool {
    SYSTEM.with_borrow_mut(|s| {
        let Some(system) = s else {
            return false;
        };
        DATA.with_borrow(|d| system.set_applied(d).is_ok())
    })
}

/// Advance `steps` steps of `dt` (at most 10,000) and put the state on DATA: time, x, v, the modal
/// accelerations (each vector after its length) and the floating frame (7). Returns the length, or
/// 0 with the state of the failed step kept.
#[no_mangle]
pub extern "C" fn cms_system_step(dt: f64, steps: u32) -> usize {
    if steps > 10_000 {
        return 0;
    }
    SYSTEM.with_borrow_mut(|s| {
        let Some(system) = s else {
            return 0;
        };
        let start = system.snapshot();
        for _ in 0..steps {
            if system.step(dt).is_err() {
                system.restore(start);
                return 0;
            }
        }
        output(state_output(system))
    })
}

/// Stop the system (`ForceToRest`). DATA receives the state as [cms_system_step] gives it.
/// Returns the length, or 0 without a system.
#[no_mangle]
pub extern "C" fn cms_system_rest() -> usize {
    SYSTEM.with_borrow_mut(|s| {
        let Some(system) = s else {
            return 0;
        };
        let start = system.snapshot();
        if system.force_to_rest().is_err() {
            system.restore(start);
            return 0;
        }
        output(state_output(system))
    })
}

/// Lumped mass of the reduced assembly (`IntLoadLumpedMass_Md`) with the factor `c` into a vector
/// that holds `fill` per entry, the error estimate starting from `err`. DATA receives the vector
/// then the error. Returns the length, or 0 without a system or for non-finite inputs.
#[no_mangle]
pub extern "C" fn cms_system_lumped_mass(
    c: f64,
    fill: f64,
    err: f64,
    compiled_quirks: bool,
) -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(system) = s else {
            return 0;
        };
        if !fill.is_finite() {
            return 0;
        }
        let a = system.assembly();
        let (nb, _, nm) = a.sizes();
        let mut md = vec![fill; 6 * nb + nm];
        let mut err = err;
        if a.load_lumped_mass(&mut md, 0, &mut err, c, compiled_quirks)
            .is_err()
        {
            return 0;
        }
        md.push(err);
        output(md)
    })
}

/// Multipliers of the internal constraints recovered from the reduced state
/// (`IntStateScatterReactions`): DATA receives 1 and the multipliers, or 0 alone without internal
/// update or internal constraints. Returns the length, or 0 without a system.
#[no_mangle]
pub extern "C" fn cms_system_reactions() -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(system) = s else {
            return 0;
        };
        let out = match system.assembly().internal_reactions() {
            Some(l) => std::iter::once(1.).chain(l).collect(),
            None => vec![0.],
        };
        output(out)
    })
}

/// The rows of the boundary links in the order of the items (`IntStateGatherReactions`,
/// `GetConstraintViolation`): DATA receives per link its row count, the multipliers of the last
/// step and the violations. Returns the length, 0 without a system or a boundary link.
#[no_mangle]
pub extern "C" fn cms_system_boundary_links() -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(system) = s else {
            return 0;
        };
        let mut out = Vec::new();
        for link in system.boundary_links() {
            out.push(link.num_constraints() as f64);
            out.extend(link.int_state_gather_reactions());
            out.extend(link.constraint_violation());
        }
        output(out)
    })
}

/// Increment from a reduced state to another (`IntStateGetIncrement`): DATA holds `x_new` then
/// `x` (each of the length of the reduced positions) and receives `Dv`. Returns the length, or 0
/// without a system or for wrong lengths and non-finite values.
#[no_mangle]
pub extern "C" fn cms_system_increment() -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(system) = s else {
            return 0;
        };
        let a = system.assembly();
        let (nb, _, nm) = a.sizes();
        let n = 7 * nb + nm;
        let dv = DATA.with_borrow(|d| {
            if d.len() != 2 * n {
                return None;
            }
            a.state_increment(&d[..n], &d[n..]).ok()
        });
        dv.map_or(0, output)
    })
}

/// Jacobian of the quadratic velocity terms (`ComputeQuadraticVelocityJacobian`) at the corotated
/// velocities on DATA: rows, columns and entries by rows. Returns the length, or 0 without a
/// system or for a wrong length or non-finite values.
#[no_mangle]
pub extern "C" fn cms_system_jacobian() -> usize {
    SYSTEM.with_borrow(|s| {
        let Some(system) = s else {
            return 0;
        };
        let j = DATA.with_borrow(|d| system.assembly().quadratic_velocity_jacobian(d).ok());
        j.map_or(0, |j| {
            let mut out = Vec::new();
            push(&mut out, &j);
            output(out)
        })
    })
}

/// `SupportsCheckpoint`: 1 or 0 for the reduced assembly of the system, else for the items before
/// the reduction.
#[no_mangle]
pub extern "C" fn cms_supports_checkpoint() -> u32 {
    let reduced = SYSTEM.with_borrow(|s| s.as_ref().map(|s| s.assembly().supports_checkpoint()));
    u32::from(reduced.unwrap_or_else(|| ITEMS.with_borrow(|i| i.supports_checkpoint())))
}

/// Save the reduced assembly of the system (`SaveReducedModel`) to the byte buffer read by
/// `checkpoint_buffer`. Returns the byte count, or 0 without a system.
#[no_mangle]
pub extern "C" fn cms_system_save() -> usize {
    let Some(bytes) = SYSTEM.with_borrow(|s| s.as_ref()?.assembly().save_reduced_model().ok())
    else {
        return 0;
    };
    let len = bytes.len();
    super::super::geometry::INPUT.with(|input| input.replace(bytes));
    len
}

/// Replace the reduced assembly of the system by the one archived in the byte buffer
/// (`LoadReducedModel`). DATA receives the state as [cms_system_step] gives it. Returns the
/// length, or 0 with the system unchanged for a damaged archive or one of other sizes.
#[no_mangle]
pub extern "C" fn cms_system_load() -> usize {
    let loaded = super::super::geometry::INPUT.with_borrow_mut(|bytes| {
        let loaded = CmsAssembly::load_reduced_model(bytes);
        *bytes = Vec::new();
        loaded
    });
    let Ok(assembly) = loaded else {
        return 0;
    };
    SYSTEM.with_borrow_mut(|s| {
        let Some(system) = s else {
            return 0;
        };
        if system.set_assembly(assembly).is_err() {
            return 0;
        }
        output(state_output(system))
    })
}
