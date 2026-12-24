//! WebAssembly access to `crate::fea::contact`: one contact surface kept between
//! calls (ChContactSurfaceNodeCloud, ChContactSurfaceSegmentSet or
//! ChContactSurfaceMesh) and the queries of its contactable proxies. Inputs
//! come in DATA (`mesh_values`); results go to DATA (`output_buffer`) and the
//! export returns their count, 0 for invalid input with the state unchanged.
use super::geometry::{index, Input};
use crate::fea::contact::{
    surface::{BeamElement, ContactSurface, SurfaceKind, MAX_NODES},
    ContactNode, Contactable, NodeKind, MAX_OFFSET,
};
use crate::math::{Quat, Vec3};
use std::cell::RefCell;

thread_local! {
    static SURFACE: RefCell<Option<ContactSurface>> = const { RefCell::new(None) };
}

/// Largest system vector of a residual or a generalized force: 2^20 values.
pub const MAX_SYSTEM: usize = 1 << 20;

fn v(d: &[f64], k: usize) -> Vec3 {
    Vec3::new(d[k], d[k + 1], d[k + 2])
}

fn flag(x: f64) -> Option<bool> {
    (x == 0. || x == 1.).then_some(x == 1.)
}

fn node_kind(code: u32) -> Option<NodeKind> {
    [NodeKind::Xyz, NodeKind::XyzRot, NodeKind::FieldXyz]
        .get(code as usize)
        .copied()
}

fn publish(input: Input, out: Vec<f64>) -> usize {
    input.publish_within(out, MAX_SYSTEM * 2)
}

fn with<R>(f: impl FnOnce(&mut ContactSurface) -> Option<R>) -> Option<R> {
    SURFACE.with_borrow_mut(|s| f(s.as_mut()?))
}

/// A new surface: kind 0 node cloud, 1 segment set, 2 mesh; `physics_item`
/// -1 for none.
#[no_mangle]
pub extern "C" fn fea_contact_surface_new(kind: u32, quirks: bool, physics_item: i32) -> bool {
    let Some(kind) = [
        SurfaceKind::NodeCloud,
        SurfaceKind::SegmentSet,
        SurfaceKind::Mesh,
    ]
    .get(kind as usize) else {
        return false;
    };
    if physics_item < -1 {
        return false;
    }
    let mut s = ContactSurface::new(
        *kind,
        None,
        (physics_item >= 0).then_some(physics_item as usize),
    );
    s.set_compiled_quirks(quirks);
    SURFACE.set(Some(s));
    true
}

// A node from 16 values: position, rotation wxyz, speed, angular velocity in
// node axes, fixed, position offset, speed offset.
fn read_node(kind: NodeKind, d: &[f64]) -> Option<ContactNode> {
    let d: &[f64; 16] = d.try_into().ok()?;
    let offset = |x: f64| index(x).filter(|&o| o <= MAX_OFFSET);
    Some(ContactNode {
        kind,
        pos: v(d, 0),
        rot: Quat::new(d[3], d[4], d[5], d[6]),
        pos_dt: v(d, 7),
        ang_vel_local: v(d, 10),
        fixed: flag(d[13])?,
        offset_x: offset(d[14])?,
        offset_w: offset(d[15])?,
    })
}

/// Add a node of kind 0 xyz, 1 xyzrot, 2 field from 16 values; its index + 1.
#[no_mangle]
pub extern "C" fn fea_contact_add_node(kind: u32) -> usize {
    let input = Input::take();
    let Some(node) = node_kind(kind).and_then(|k| read_node(k, &input)) else {
        return 0;
    };
    with(|s| s.add_node(node).ok()).map_or(0, |i| i + 1)
}

/// Replace the state of node `i` from 16 values.
#[no_mangle]
pub extern "C" fn fea_contact_set_node(i: usize) -> bool {
    let input = Input::take();
    with(|s| {
        let kind = s.nodes().get(i)?.kind;
        s.set_node(i, read_node(kind, &input)?).ok()
    })
    .is_some()
}

/// Number of nodes in the table.
#[no_mangle]
pub extern "C" fn fea_contact_node_count() -> usize {
    with(|s| Some(s.nodes().len())).unwrap_or(0)
}

/// `ChContactSurfaceNodeCloud::AddNode`; the proxy index + 1.
#[no_mangle]
pub extern "C" fn fea_contact_add_cloud_node(node: usize, radius: f64) -> usize {
    with(|s| s.add_cloud_node(node, radius).ok()).map_or(0, |i| i + 1)
}

/// `ChContactSurfaceSegmentSet::AddSegment`; the proxy index + 1.
#[no_mangle]
pub extern "C" fn fea_contact_add_segment(
    a: usize,
    b: usize,
    owns_a: bool,
    owns_b: bool,
    radius: f64,
) -> usize {
    with(|s| s.add_segment([a, b], [owns_a, owns_b], radius).ok()).map_or(0, |i| i + 1)
}

/// `ChContactSurfaceMesh::AddFace` from 13 values: three nodes, three wing
/// nodes (-1 for none), three node and three edge ownership flags, the sweep
/// radius; the proxy index + 1.
#[no_mangle]
pub extern "C" fn fea_contact_add_face() -> usize {
    let input = Input::take();
    let Ok(d) = <&[f64; 13]>::try_from(&input[..]) else {
        return 0;
    };
    let read = || -> Option<_> {
        let nodes = [index(d[0])?, index(d[1])?, index(d[2])?];
        let mut wings = [None; 3];
        for k in 0..3 {
            wings[k] = if d[3 + k] == -1. {
                None
            } else {
                Some(index(d[3 + k])?)
            };
        }
        let owns_node = [flag(d[6])?, flag(d[7])?, flag(d[8])?];
        let owns_edge = [flag(d[9])?, flag(d[10])?, flag(d[11])?];
        Some((nodes, wings, owns_node, owns_edge, d[12]))
    };
    let Some((nodes, wings, owns_node, owns_edge, radius)) = read() else {
        return 0;
    };
    with(|s| s.add_face(nodes, wings, owns_node, owns_edge, radius).ok()).map_or(0, |i| i + 1)
}

/// `SetNodes` of proxy `i` with one to three node indices (unused -1).
#[no_mangle]
pub extern "C" fn fea_contact_set_nodes(i: usize, a: i32, b: i32, c: i32) -> bool {
    let ids: Vec<usize> = [a, b, c]
        .iter()
        .take_while(|&&n| n >= 0)
        .map(|&n| n as usize)
        .collect();
    with(|s| s.set_nodes(i, &ids).ok()).is_some()
}

/// `SetNodeOwnership`, `SetEdgeOwnership` (`edges` true) or, with `what` 2,
/// `SetContactSurface` (flag `a` attaches).
#[no_mangle]
pub extern "C" fn fea_contact_set_flags(i: usize, what: u32, a: bool, b: bool, c: bool) -> bool {
    with(|s| match what {
        0 => s.set_node_ownership(i, [a, b, c]).ok(),
        1 => s.set_edge_ownership(i, [a, b, c]).ok(),
        2 => s.set_contact_surface(i, a).ok(),
        _ => None,
    })
    .is_some()
}

fn opt(x: Option<usize>) -> f64 {
    x.map_or(-1., |i| i as f64)
}

fn info(c: &Contactable) -> Vec<f64> {
    let mut out = vec![
        c.contactable_type().code() as f64,
        c.num_coords_pos() as f64,
        c.num_coords_vel() as f64,
        c.contactable_mass(),
        c.is_contact_active() as u8 as f64,
    ];
    let tuple = c.constraint_tuple();
    out.extend((0..3).map(|k| tuple.get(k).map_or(0., |t| t.1 as f64)));
    let f = c.collision_model_frame();
    out.extend([
        f.position.x,
        f.position.y,
        f.position.z,
        f.rotation.w,
        f.rotation.x,
        f.rotation.y,
        f.rotation.z,
    ]);
    out.extend((0..3).map(|k| opt(c.node(k))));
    out.extend((0..3).map(|k| c.owns_node(k).map_or(-1., |b| b as u8 as f64)));
    out.extend((0..3).map(|k| c.owns_edge(k).map_or(-1., |b| b as u8 as f64)));
    out.push(opt(c.physics_item()));
    out.push(c.has_contact_surface() as u8 as f64);
    out.extend((0..3).flat_map(|k| c.pos(k).map_or([f64::NAN; 3], |p| [p.x, p.y, p.z])));
    out.extend(c.state_block_pos());
    out.extend(c.state_block_vel());
    out
}

/// The queries of proxy `i`. `op` 0: 32 values of info (type, coordinates,
/// mass, active, tuple sizes, collision frame, nodes, node and edge
/// ownership, physics item, container flag, node positions) followed by the
/// position and speed state blocks. 1: the increment of the position state
/// x (DATA: x, dw). 2: a point query (DATA: point, F, T, system size n, Q
/// offset, Q size, the contact plane by rows, second, x, w): u, v (or u, 0 of
/// a segment, 0, 0 of a node), contact point, point speed from x and w,
/// absolute point speed, residual (n), Q, the N U V Jacobian rows.
#[no_mangle]
pub extern "C" fn fea_contactable_query(i: usize, op: u32) -> usize {
    let input = Input::take();
    let out = SURFACE.with_borrow(|s| -> Option<Vec<f64>> {
        let c = s.as_ref()?.contactable(i)?;
        let (np, nv) = (c.num_coords_pos(), c.num_coords_vel());
        match op {
            0 => Some(info(&c)),
            1 => {
                (input.len() == np + nv).then_some(())?;
                c.increment_state(&input[..np], &input[np..]).ok()
            }
            2 => {
                let d = &input[..];
                (d.len() == 25 + np + nv).then_some(())?;
                let p = v(d, 0);
                let (n, offset, qn) = (index(d[9])?, index(d[10])?, index(d[11])?);
                (n <= MAX_SYSTEM && qn <= MAX_SYSTEM).then_some(())?;
                let plane = [
                    Vec3::new(d[12], d[15], d[18]),
                    Vec3::new(d[13], d[16], d[19]),
                    Vec3::new(d[14], d[17], d[20]),
                ];
                let second = flag(d[21])?;
                let (x, w) = (&d[25..25 + np], &d[25 + np..]);
                let (u, vv) = match (c.compute_uv_from_p(p), c.compute_u_from_p(p)) {
                    (Ok(uv), _) => uv,
                    (_, Some(u)) => (u, 0.),
                    _ => (0., 0.),
                };
                let mut out = vec![u, vv];
                for q in [
                    c.contact_point(p, x).ok()?,
                    c.contact_point_speed(p, x, w).ok()?,
                    c.contact_point_speed_abs(p),
                ] {
                    out.extend([q.x, q.y, q.z]);
                }
                let mut r = vec![0.; n];
                c.load_residual_f(v(d, 3), v(d, 6), p, &mut r).ok()?;
                out.extend(r);
                let mut q = vec![0.; qn];
                c.compute_q(v(d, 3), v(d, 6), p, x, &mut q, offset).ok()?;
                out.extend(q);
                let j = c.jacobian_for_contact_part(p, plane, second).ok()?;
                out.extend(j.n.iter().chain(&j.u).chain(&j.v));
                Some(out)
            }
            _ => None,
        }
    });
    out.map_or(0, |o| publish(input, o))
}

/// The ChLoadableUV queries of triangle `i`. `op` 0 (DATA: position offset,
/// speed offset, size of x, size of w, increment offsets of x and dv, then
/// dv): pos and vel coordinates, field coordinates, sub blocks, then offset,
/// size and active of three blocks, the variable count, the position block at
/// its offset in a zero x, the speed block in a zero w and the increment of
/// that x. 1 (DATA: u, v, F): Q = N'F, det J, the normal and the triangle
/// integration flag.
#[no_mangle]
pub extern "C" fn fea_contact_triangle_query(i: usize, op: u32) -> usize {
    let input = Input::take();
    let out = SURFACE.with_borrow(|s| -> Option<Vec<f64>> {
        let c = s.as_ref()?.contactable(i)?;
        let d = &input[..];
        match op {
            0 => {
                (d.len() >= 6).then_some(())?;
                let (ox, ow, nx, nw, ix, iv) = (
                    index(d[0])?,
                    index(d[1])?,
                    index(d[2])?,
                    index(d[3])?,
                    index(d[4])?,
                    index(d[5])?,
                );
                (nx <= MAX_SYSTEM && nw <= MAX_SYSTEM).then_some(())?;
                let mut out = vec![
                    c.loadable_num_coords_pos().ok()? as f64,
                    c.loadable_num_coords_vel().ok()? as f64,
                    c.num_field_coords().ok()? as f64,
                    c.num_sub_blocks().ok()? as f64,
                ];
                for b in 0..3 {
                    out.extend([
                        c.sub_block_offset(b).ok()? as f64,
                        c.sub_block_size(b).ok()? as f64,
                        c.is_sub_block_active(b).ok()? as u8 as f64,
                    ]);
                }
                out.push(c.loadable_variables().ok()?.len() as f64);
                let mut x = vec![0.; nx];
                c.loadable_state_block_pos(ox, &mut x).ok()?;
                let mut w = vec![0.; nw];
                c.loadable_state_block_vel(ow, &mut w).ok()?;
                let mut xn = vec![0.; nx];
                c.loadable_state_increment(ix, &mut xn, &x, iv, &d[6..])
                    .ok()?;
                out.extend(x);
                out.extend(w);
                out.extend(xn);
                Some(out)
            }
            1 => {
                (d.len() >= 2).then_some(())?;
                let (mut q, det_j) = c.compute_nf(d[0], d[1], &d[2..]).ok()?;
                let n = c.compute_normal(d[0], d[1]).ok()?;
                q.extend([
                    det_j,
                    n.x,
                    n.y,
                    n.z,
                    c.is_triangle_integration_needed().ok()? as u8 as f64,
                ]);
                Some(q)
            }
            _ => None,
        }
    });
    out.map_or(0, |o| publish(input, o))
}

/// Largest node table, for the JavaScript checks.
#[no_mangle]
pub extern "C" fn fea_contact_max_nodes() -> usize {
    MAX_NODES
}

/// `SetPhysicsItem` (-1 for none) and `DisableSelfCollisions(family)` (with
/// `family` -1 left as it is).
#[no_mangle]
pub extern "C" fn fea_contact_surface_settings(physics_item: i32, family: i32) -> bool {
    if physics_item < -1 || family < -1 {
        return false;
    }
    with(|s| {
        if family >= 0 {
            s.disable_self_collisions(family).ok()?;
        }
        s.set_physics_item((physics_item >= 0).then_some(physics_item as usize));
        Some(())
    })
    .is_some()
}

/// `ChContactSurfaceNodeCloud::AddNodesFromNodeSet` with the node indices in
/// DATA, or `AddAllNodes` when `all` is true.
#[no_mangle]
pub extern "C" fn fea_contact_add_cloud_nodes(all: bool, radius: f64) -> bool {
    let input = Input::take();
    let Some(ids) = input.iter().map(|&x| index(x)).collect::<Option<Vec<_>>>() else {
        return false;
    };
    with(|s| {
        if all {
            s.add_all_nodes(radius)
        } else {
            s.add_nodes_from_node_set(&ids, radius)
        }
        .ok()
    })
    .is_some()
}

/// `ChContactSurfaceSegmentSet::AddAllSegments` with the beam elements in DATA
/// as four values each: type (0 cable, 1 ANCF 3243, 2 ANCF 3333, 3 Euler) and
/// nodes A, B and C (C only for ANCF 3333).
#[no_mangle]
pub extern "C" fn fea_contact_add_all_segments(radius: f64) -> bool {
    let input = Input::take();
    let (chunks, []) = input.as_chunks::<4>() else {
        return false;
    };
    let read = |c: &[f64; 4]| -> Option<BeamElement> {
        let (a, b) = (index(c[1])?, index(c[2])?);
        Some(match c[0] {
            0. => BeamElement::Cable([a, b]),
            1. => BeamElement::Ancf3243([a, b]),
            2. => BeamElement::Ancf3333([a, b, index(c[3])?]),
            3. => BeamElement::Euler([a, b]),
            _ => return None,
        })
    };
    let Some(elements) = chunks.iter().map(read).collect::<Option<Vec<_>>>() else {
        return false;
    };
    with(|s| s.add_all_segments(&elements, radius).ok()).is_some()
}

/// `ConstructFromTrimesh` (DATA: vertex count, face count, vertices, faces)
/// or, with `triplets` true, `AddFacesFromTripletsXYZ` (DATA: node triples).
#[no_mangle]
pub extern "C" fn fea_contact_add_faces(triplets: bool, radius: f64) -> bool {
    let input = Input::take();
    let d = &input[..];
    let faces = |f: &[f64]| -> Option<Vec<[usize; 3]>> {
        let (chunks, []) = f.as_chunks::<3>() else {
            return None;
        };
        chunks
            .iter()
            .map(|c| Some([index(c[0])?, index(c[1])?, index(c[2])?]))
            .collect()
    };
    if triplets {
        let Some(t) = faces(d) else { return false };
        return with(|s| s.add_faces_from_triplets(&t, radius).ok()).is_some();
    }
    let read = || -> Option<(Vec<Vec3>, Vec<[usize; 3]>)> {
        let (nv, nf) = (index(*d.first()?)?, index(*d.get(1)?)?);
        (nv <= MAX_NODES && d.len() == 2 + 3 * nv + 3 * nf).then_some(())?;
        let (xyz, f) = d[2..].split_at(3 * nv);
        Some((
            xyz.as_chunks::<3>().0.iter().map(|c| v(c, 0)).collect(),
            faces(f)?,
        ))
    };
    let Some((vertices, f)) = read() else {
        return false;
    };
    with(|s| s.construct_from_trimesh(&vertices, &f, radius).ok()).is_some()
}

fn bits(b: [bool; 3]) -> [f64; 3] {
    b.map(|x| x as u8 as f64)
}

/// Surface queries. `op` 0: 16 values: the triangle count (`GetNumTriangles`),
/// vertex count, segment count, xyz and xyzrot cloud node counts, proxy count,
/// AABB min and max, self collision flag, collision family, physics item (-1
/// none), node count. 1: the eight proxy lists (triangles xyz, xyzrot, field,
/// segments xyz, xyzrot, cloud nodes xyz, xyzrot, field), each as its length
/// and the proxy indices. 2: `OutputSimpleMesh`: vertex and face counts,
/// positions, speeds, faces, node and edge ownership. 3 (proxy `i`): its
/// collision model: family group, family mask, radius, the wing nodes of a
/// triangle (-1 otherwise), the shape type code and its bounding box.
#[no_mangle]
pub extern "C" fn fea_contact_surface_query(op: u32, i: usize) -> usize {
    let input = Input::take();
    let out = SURFACE.with_borrow(|s| -> Option<Vec<f64>> {
        let s = s.as_ref()?;
        match op {
            0 => {
                let b = s.aabb();
                let mut out = vec![
                    s.num_triangles() as f64,
                    s.num_vertices() as f64,
                    s.num_segments() as f64,
                    s.num_cloud_nodes() as f64,
                    s.num_cloud_nodes_rot() as f64,
                    s.proxies().len() as f64,
                ];
                out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
                out.extend([
                    s.self_collide() as u8 as f64,
                    s.collision_family() as f64,
                    opt(s.physics_item()),
                ]);
                out.push(s.nodes().len() as f64);
                Some(out)
            }
            1 => {
                let mut out = Vec::new();
                for list in [
                    s.triangles_xyz(),
                    s.triangles_xyz_rot(),
                    s.triangles_field(),
                    s.segments_xyz(),
                    s.segments_xyz_rot(),
                    s.cloud_nodes(),
                    s.cloud_nodes_rot(),
                    s.cloud_nodes_field(),
                ] {
                    out.push(list.len() as f64);
                    out.extend(list.iter().map(|&k| k as f64));
                }
                Some(out)
            }
            2 => {
                let m = s.output_simple_mesh();
                let mut out = vec![m.vert_pos.len() as f64, m.triangles.len() as f64];
                out.extend(
                    m.vert_pos
                        .iter()
                        .chain(&m.vert_vel)
                        .flat_map(|p| [p.x, p.y, p.z]),
                );
                out.extend(m.triangles.iter().flat_map(|t| t.map(|k| k as f64)));
                out.extend(m.owns_node.iter().flat_map(|&b| bits(b)));
                out.extend(m.owns_edge.iter().flat_map(|&b| bits(b)));
                Some(out)
            }
            3 => {
                let model = s.collision_model(i)?;
                let shape = &model.shape_instance(0)?.shape;
                let mut out = vec![
                    model.family_group() as f64,
                    model.family_mask() as f64,
                    s.radius(i)?,
                ];
                out.extend(s.wing_nodes(i).map_or([-1.; 3], |w| w.map(|k| k as f64)));
                out.push(shape.kind().code() as f64);
                let b = model.bounding_box(true);
                out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
                Some(out)
            }
            _ => None,
        }
    });
    out.map_or(0, |o| publish(input, o))
}
