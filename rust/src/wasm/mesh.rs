//! Mesh and rigid body worlds have separate clocks and lifetimes.
mod incremental;
mod rheonomic;
use super::geometry::{index, read_geometry, DATA};
use crate::{
    fea::{
        BulletHistory, ContactSettings, EdgeContact, EdgePair, ExplicitMethod, FaceContact, Mesh,
        NodeFace, NodePlane, NodeTriangle, PlaneContact, Projection, RigidContact, RigidHistory,
        RigidMesh, RigidTriangleHistory, SurfaceCompliance, SurfaceMaterial, SurfaceResistance,
        SweptEdgeContact, TriangleContact, TriangleImpact,
    },
    geometry::CollisionMesh,
    math::{Frame, Quat, Vec3},
    physics::{HertzMaterial, SmcMaterial},
    solver::ChronoPsor,
    truss::{
        DynamicBody, FaceLink, FrameLink, SmcForces, SmcSurface, StaticAnalysis, StaticBody,
        StaticTolerance,
    },
};
use std::cell::RefCell;

thread_local! {
    pub(super) static MESH: RefCell<Mesh> = RefCell::new(Mesh::new(Vec3::ZERO));
    static TRIANGLE_HISTORY: RefCell<RigidTriangleHistory> = RefCell::new(RigidTriangleHistory::default());
    static RIGID_HISTORY: RefCell<RigidHistory> = RefCell::new(RigidHistory::default());
    static BULLET_HISTORY: RefCell<BulletHistory> = RefCell::new(BulletHistory::default());
}

#[no_mangle]
pub extern "C" fn mesh_reset(x: f64, y: f64, z: f64) -> bool {
    let g = Vec3::new(x, y, z);
    if !g.is_finite() {
        return false;
    }
    MESH.with(|m| m.replace(Mesh::new(g)));
    mesh_clear_bullet_history();
    mesh_clear_rigid_history();
    true
}

#[no_mangle]
pub extern "C" fn mesh_clear_rigid_history() {
    RIGID_HISTORY.with_borrow_mut(RigidHistory::clear);
    TRIANGLE_HISTORY.with_borrow_mut(RigidTriangleHistory::clear);
}

#[no_mangle]
pub extern "C" fn mesh_clear_bullet_history() {
    BULLET_HISTORY.set(BulletHistory::default());
}

#[no_mangle]
pub extern "C" fn mesh_node(x: f64, y: f64, z: f64, fixed: bool) -> i32 {
    mesh_node_with_mass(x, y, z, u32::from(fixed), 0.)
}

#[no_mangle]
pub extern "C" fn mesh_node_with_mass(x: f64, y: f64, z: f64, fixed: u32, mass: f64) -> i32 {
    if fixed > 1 {
        return -1;
    }
    MESH.with_borrow_mut(|m| {
        m.add_node_with_mass(Vec3::new(x, y, z), fixed == 1, mass)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_bar(
    a: usize,
    b: usize,
    area: f64,
    density: f64,
    young: f64,
    damping: f64,
) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_bar(a, b, area, density, young, damping)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_set_point_mass(i: usize, mass: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_point_mass(i, mass).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_point_mass(i: usize) -> f64 {
    MESH.with_borrow(|m| m.point_mass(i).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn mesh_set_fixed(i: usize, fixed: u32) -> bool {
    fixed <= 1 && MESH.with_borrow_mut(|m| m.set_fixed(i, fixed == 1).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_set_fixed_preserving_velocity(i: usize, fixed: u32) -> bool {
    fixed <= 1 && MESH.with_borrow_mut(|m| m.set_fixed_preserving_velocity(i, fixed == 1).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_is_fixed(i: usize) -> i32 {
    MESH.with_borrow(|m| m.node(i).map_or(-1, |node| i32::from(node.fixed)))
}

#[no_mangle]
pub extern "C" fn mesh_set_automatic_gravity(enabled: bool) {
    MESH.with_borrow_mut(|m| m.set_automatic_gravity(enabled));
}

#[no_mangle]
pub extern "C" fn mesh_use_lumped_gravity() {
    MESH.with_borrow_mut(Mesh::use_lumped_gravity);
}

/// -1 for lumped mass, 0 for disabled, 1 for Chrono automatic gravity.
#[no_mangle]
pub extern "C" fn mesh_automatic_gravity() -> i32 {
    MESH.with_borrow(|m| m.automatic_gravity().map_or(-1, i32::from))
}

#[no_mangle]
pub extern "C" fn mesh_set_corotated(enabled: bool) {
    MESH.with_borrow_mut(|m| m.set_corotated(enabled));
}

#[no_mangle]
pub extern "C" fn mesh_corotated() -> bool {
    MESH.with_borrow(Mesh::corotated)
}

#[no_mangle]
pub extern "C" fn mesh_force_to_rest() {
    MESH.with_borrow_mut(Mesh::force_to_rest);
}

#[no_mangle]
pub extern "C" fn mesh_relax() -> bool {
    MESH.with_borrow_mut(|m| m.relax().is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_reference_position(i: usize, axis: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Some(node) = m.node(i) else {
            return f64::NAN;
        };
        let p = node.reference;
        [p.x, p.y, p.z].get(axis).copied().unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn mesh_set_position(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_position(i, Vec3::new(x, y, z)).is_ok())
}

// DATA holds one [node, x, y, z] record per edit.
#[no_mangle]
pub extern "C" fn mesh_set_positions(count: usize) -> bool {
    MESH.with_borrow_mut(|m| {
        DATA.with_borrow(|data| {
            if count > m.nodes.len() || count.checked_mul(4) != Some(data.len()) {
                return false;
            }
            let mut edits = Vec::new();
            if edits.try_reserve_exact(count).is_err() {
                return false;
            }
            for &[id, x, y, z] in data.as_chunks::<4>().0 {
                let Some(id) = index(id) else {
                    return false;
                };
                edits.push((id, Vec3::new(x, y, z)));
            }
            m.set_positions(&edits).is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_set_velocity(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_velocity(i, Vec3::new(x, y, z)).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_load(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_load(i, Vec3::new(x, y, z)).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_time() -> f64 {
    MESH.with_borrow(Mesh::time)
}

#[no_mangle]
pub extern "C" fn mesh_step_chrono_implicit(dt: f64) -> bool {
    MESH.with_borrow_mut(|m| m.step_chrono_implicit(dt).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_step(dt: f64, implicit: bool) -> bool {
    MESH.with_borrow_mut(|m| {
        if implicit {
            m.step_implicit(dt).is_ok()
        } else {
            m.step(dt).is_ok()
        }
    })
}

fn explicit_method(method: u32) -> Option<ExplicitMethod> {
    match method {
        0 => Some(ExplicitMethod::Euler),
        1 => Some(ExplicitMethod::Heun),
        2 => Some(ExplicitMethod::RungeKutta),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn mesh_step_explicit(dt: f64, method: u32) -> bool {
    let Some(method) = explicit_method(method) else {
        return false;
    };
    MESH.with_borrow_mut(|m| m.step_with(dt, method).is_ok())
}

/// Replace pairs of node IDs in DATA with xyz forces on the first nodes.
/// Return the number of output doubles, or -1 without advancing the mesh.
#[no_mangle]
pub extern "C" fn mesh_step_projected(
    dt: f64,
    method: u32,
    count: usize,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> i32 {
    mesh_step_projected_contacts(
        dt,
        method,
        count,
        0,
        stabilization,
        max_recovery_speed,
        max_iterations,
        omega,
        sharpness,
        tolerance,
    )
}

const MAX_PROJECTED_CONTACTS: usize = 100_000 / 3;
const MAX_CANDIDATES: usize = 10_000_000;
const TRIANGLE_CONTACT_WIDTH: usize = 17;

enum ContactQuery {
    Faces(ContactSettings),
    Edges(ContactSettings),
    Mixed(ContactSettings, ContactSettings),
    SweptEdges(f64),
    SweptMixed(ContactSettings, f64),
}

enum EdgeHits {
    Combined(Vec<EdgePair>),
    Swept(Vec<SweptEdgeContact>),
}

// Each query reads packed node IDs. Swept queries append one radius per
// edge. Only mixed queries include a leading count of the face records.
fn contact_records(
    query: ContactQuery,
    node_count: usize,
    face_count: usize,
    edge_count: usize,
) -> i32 {
    let edge_pairs = edge_count.saturating_mul(edge_count.saturating_sub(1)) / 2;
    if node_count > 100_000
        || face_count > 100_000
        || node_count
            .saturating_mul(face_count)
            .saturating_add(edge_pairs)
            > MAX_CANDIDATES
    {
        return -1;
    }
    let swept = matches!(
        query,
        ContactQuery::SweptEdges(_) | ContactQuery::SweptMixed(..)
    );
    let header = matches!(
        query,
        ContactQuery::Mixed(..) | ContactQuery::SweptMixed(..)
    );
    let id_count = node_count + 3 * face_count + 2 * edge_count;
    let radius_count = if swept { edge_count } else { 0 };
    query_contacts(id_count, radius_count, |mesh, ids, radii| {
        let (nodes, rest) = ids.split_at(node_count);
        let (faces, edges) = rest.split_at(3 * face_count);
        let faces = faces.as_chunks::<3>().0;
        let edges = edges.as_chunks::<2>().0;
        let limit = MAX_PROJECTED_CONTACTS;
        match query {
            ContactQuery::Faces(ContactSettings { radius, friction }) => mesh
                .node_face_contacts_limited(nodes, faces, radius, friction, limit)
                .map(|faces| (faces, EdgeHits::Combined(Vec::new()))),
            ContactQuery::Edges(ContactSettings { radius, friction }) => mesh
                .edge_contacts_limited(edges, radius, friction, limit)
                .map(|edges| (Vec::new(), EdgeHits::Combined(edges))),
            ContactQuery::Mixed(face_settings, edge_settings) => mesh
                .mixed_contacts_limited(nodes, faces, edges, face_settings, edge_settings, limit)
                .map(|hits| (hits.faces, EdgeHits::Combined(hits.edges))),
            ContactQuery::SweptEdges(friction) => mesh
                .swept_edge_contacts_limited(edges, radii, friction, limit)
                .map(|edges| (Vec::new(), EdgeHits::Swept(edges))),
            ContactQuery::SweptMixed(settings, friction) => mesh
                .swept_mixed_contacts_limited(nodes, faces, edges, radii, settings, friction, limit)
                .map(|hits| (hits.faces, EdgeHits::Swept(hits.edges))),
        }
    })
    .map_or(-1, |(faces, edges)| write_contacts(header, faces, edges))
}

fn query_contacts<T>(
    id_count: usize,
    radius_count: usize,
    select: impl FnOnce(&Mesh, &[usize], &[f64]) -> Result<T, crate::fea::Error>,
) -> Option<T> {
    DATA.with_borrow(|data| {
        if data.len() != id_count + radius_count {
            return None;
        }
        let (ids, radii) = data.split_at(id_count);
        let ids = ids.iter().copied().map(index).collect::<Option<Vec<_>>>()?;
        MESH.with_borrow(|mesh| select(mesh, &ids, radii)).ok()
    })
}

fn write_contacts(header: bool, faces: Vec<NodeFace>, edges: EdgeHits) -> i32 {
    DATA.with_borrow_mut(|data| {
        let edge_len = match &edges {
            EdgeHits::Combined(hits) => 6 * hits.len(),
            EdgeHits::Swept(hits) => 7 * hits.len(),
        };
        data.clear();
        if data
            .try_reserve_exact(usize::from(header) + 6 * faces.len() + edge_len)
            .is_err()
        {
            return -1;
        }
        if header {
            data.push(faces.len() as f64);
        }
        for hit in faces {
            data.push(hit.node as f64);
            data.extend(hit.face.map(|id| id as f64));
            data.extend([hit.radius, hit.friction]);
        }
        match edges {
            EdgeHits::Combined(hits) => {
                for hit in hits {
                    data.extend(hit.first.map(|id| id as f64));
                    data.extend(hit.second.map(|id| id as f64));
                    data.extend([hit.radius, hit.friction]);
                }
            }
            EdgeHits::Swept(hits) => {
                for hit in hits {
                    data.extend(hit.first.map(|id| id as f64));
                    data.extend(hit.second.map(|id| id as f64));
                    data.extend(hit.radii);
                    data.push(hit.friction);
                }
            }
        }
        data.len() as i32
    })
}

/// Replace node IDs and face triples with mesh_step_projected_faces records.
#[no_mangle]
pub extern "C" fn mesh_node_face_contacts(
    node_count: usize,
    face_count: usize,
    radius: f64,
    friction: f64,
) -> i32 {
    contact_records(
        ContactQuery::Faces(ContactSettings { radius, friction }),
        node_count,
        face_count,
        0,
    )
}

/// Replace endpoint pairs in DATA with mesh_step_projected_edges records.
#[no_mangle]
pub extern "C" fn mesh_edge_contacts(edge_count: usize, radius: f64, friction: f64) -> i32 {
    contact_records(
        ContactQuery::Edges(ContactSettings { radius, friction }),
        0,
        0,
        edge_count,
    )
}

/// Read endpoint pairs followed by their radii. Each output record is
/// (first A, first B, second A, second B, first radius, second radius, friction).
#[no_mangle]
pub extern "C" fn mesh_swept_edge_contacts(edge_count: usize, friction: f64) -> i32 {
    contact_records(ContactQuery::SweptEdges(friction), 0, 0, edge_count)
}

/// Read node IDs, face triples, then edge pairs. Return the number of
/// doubles in DATA, with a face count followed by face and edge records.
#[no_mangle]
pub extern "C" fn mesh_mixed_contacts(
    node_count: usize,
    face_count: usize,
    edge_count: usize,
    radius: f64,
    friction: f64,
) -> i32 {
    let settings = ContactSettings { radius, friction };
    contact_records(
        ContactQuery::Mixed(settings, settings),
        node_count,
        face_count,
        edge_count,
    )
}

/// Same record layout as mesh_mixed_contacts with independent face and edge settings.
#[no_mangle]
pub extern "C" fn mesh_mixed_contacts_with(
    node_count: usize,
    face_count: usize,
    edge_count: usize,
    face_radius: f64,
    face_friction: f64,
    edge_radius: f64,
    edge_friction: f64,
) -> i32 {
    let faces = ContactSettings {
        radius: face_radius,
        friction: face_friction,
    };
    let edges = ContactSettings {
        radius: edge_radius,
        friction: edge_friction,
    };
    contact_records(
        ContactQuery::Mixed(faces, edges),
        node_count,
        face_count,
        edge_count,
    )
}

/// Append one radius per edge to mesh_mixed_contacts inputs. Output a face
/// count, six doubles per face, then seven per swept edge pair.
#[no_mangle]
pub extern "C" fn mesh_swept_mixed_contacts(
    node_count: usize,
    face_count: usize,
    edge_count: usize,
    face_radius: f64,
    face_friction: f64,
    edge_friction: f64,
) -> i32 {
    let faces = ContactSettings {
        radius: face_radius,
        friction: face_friction,
    };
    contact_records(
        ContactQuery::SweptMixed(faces, edge_friction),
        node_count,
        face_count,
        edge_count,
    )
}

// Each triangle pair has six vertex-face and nine edge-edge candidates.
fn query_surfaces<T>(
    first_count: usize,
    second_count: usize,
    select: impl FnOnce(&Mesh, &[[usize; 3]], &[[usize; 3]]) -> Result<T, crate::fea::Error>,
) -> Option<T> {
    if first_count > 100_000
        || second_count > 100_000
        || first_count.saturating_mul(second_count) > MAX_CANDIDATES / 15
    {
        return None;
    }
    query_contacts(3 * (first_count + second_count), 0, |mesh, ids, _| {
        let (first, second) = ids.as_chunks::<3>().0.split_at(first_count);
        select(mesh, first, second)
    })
}

/// Read two consecutive lists of triangle triples and return the same layout
/// as mesh_swept_mixed_contacts.
#[no_mangle]
pub extern "C" fn mesh_surface_pair_contacts(
    first_count: usize,
    second_count: usize,
    first_radius: f64,
    second_radius: f64,
    friction: f64,
) -> i32 {
    query_surfaces(first_count, second_count, |mesh, first, second| {
        mesh.surface_pair_contacts_limited(
            first,
            second,
            [first_radius, second_radius],
            friction,
            MAX_PROJECTED_CONTACTS,
        )
    })
    .map_or(-1, |hits| {
        write_contacts(true, hits.faces, EdgeHits::Swept(hits.edges))
    })
}

/// Output two face ID triples, both world witnesses, the A-to-B normal,
/// signed gap and friction per contact. Return the number of doubles.
#[no_mangle]
pub extern "C" fn mesh_bullet_surface_contacts(
    first_count: usize,
    second_count: usize,
    first_radius: f64,
    second_radius: f64,
    friction: f64,
) -> i32 {
    mesh_bullet_surface_contacts_with_envelopes(
        first_count,
        second_count,
        first_radius,
        second_radius,
        0.,
        0.,
        friction,
    )
}

/// Same records, with a separate collision envelope for each surface.
#[no_mangle]
pub extern "C" fn mesh_bullet_surface_contacts_with_envelopes(
    first_count: usize,
    second_count: usize,
    first_radius: f64,
    second_radius: f64,
    first_envelope: f64,
    second_envelope: f64,
    friction: f64,
) -> i32 {
    query_surfaces(first_count, second_count, |mesh, first, second| {
        mesh.bullet_surface_contacts_with_envelopes(
            first,
            second,
            [first_radius, second_radius],
            [first_envelope, second_envelope],
            friction,
        )
    })
    .map_or(-1, write_triangle_contacts)
}

/// Advance the remembered surface pairs only after the complete output
/// fits the contact budget and has been written to the shared buffer.
#[no_mangle]
pub extern "C" fn mesh_tracked_bullet_surface_contacts(
    first_count: usize,
    second_count: usize,
    first_radius: f64,
    second_radius: f64,
    first_envelope: f64,
    second_envelope: f64,
    friction: f64,
) -> i32 {
    let Some((history, hits)) = query_surfaces(first_count, second_count, |mesh, first, second| {
        let mut history = BULLET_HISTORY.with_borrow(Clone::clone);
        let hits = history.surface_contacts(
            mesh,
            first,
            second,
            [first_radius, second_radius],
            [first_envelope, second_envelope],
            friction,
        )?;
        Ok((history, hits))
    }) else {
        return -1;
    };
    let size = write_triangle_contacts(hits);
    if size >= 0 {
        BULLET_HISTORY.set(history);
    }
    size
}

/// Query unordered triangle pairs on a single surface. Return the same
/// records as mesh_bullet_surface_contacts, excluding adjacent faces.
#[no_mangle]
pub extern "C" fn mesh_bullet_self_contacts(face_count: usize, radius: f64, friction: f64) -> i32 {
    mesh_bullet_self_contacts_with_envelope(face_count, radius, 0., friction)
}

#[no_mangle]
pub extern "C" fn mesh_bullet_self_contacts_with_envelope(
    face_count: usize,
    radius: f64,
    envelope: f64,
    friction: f64,
) -> i32 {
    let pairs = face_count.saturating_mul(face_count.saturating_sub(1)) / 2;
    if pairs > MAX_CANDIDATES / 15 {
        return -1;
    }
    query_contacts(3 * face_count, 0, |mesh, ids, _| {
        mesh.bullet_self_contacts_with_envelope(ids.as_chunks::<3>().0, radius, envelope, friction)
    })
    .map_or(-1, write_triangle_contacts)
}

fn append_triangle_contact(data: &mut Vec<f64>, hit: TriangleContact) {
    data.extend(hit.first.map(|id| id as f64));
    data.extend(hit.second.map(|id| id as f64));
    for v in [hit.point_a, hit.point_b, hit.normal] {
        data.extend([v.x, v.y, v.z]);
    }
    data.extend([hit.distance, hit.friction]);
}

fn write_triangle_contacts(hits: Vec<TriangleContact>) -> i32 {
    if hits.len() > MAX_PROJECTED_CONTACTS {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data
            .try_reserve_exact(TRIANGLE_CONTACT_WIDTH * hits.len())
            .is_err()
        {
            return -1;
        }
        for hit in hits {
            append_triangle_contact(data, hit);
        }
        data.len() as i32
    })
}

/// Read (point A, point B, force on B) triples of xyz vectors. Write
/// the total world force and torque for each side, first then second.
#[no_mangle]
pub extern "C" fn mesh_triangle_reactions(count: usize, x: f64, y: f64, z: f64) -> i32 {
    DATA.with_borrow_mut(|data| {
        if count > MAX_PROJECTED_CONTACTS || data.len() != 9 * count {
            return -1;
        }
        let records = data
            .as_chunks::<9>()
            .0
            .iter()
            .map(|&[ax, ay, az, bx, by, bz, fx, fy, fz]| {
                (
                    Vec3::new(ax, ay, az),
                    Vec3::new(bx, by, bz),
                    Vec3::new(fx, fy, fz),
                )
            });
        let Ok(loads) = crate::fea::sum_triangle_reactions(records, Vec3::new(x, y, z)) else {
            return -1;
        };
        data.clear();
        if data.try_reserve_exact(12).is_err() {
            return -1;
        }
        for (force, torque) in loads {
            data.extend([force.x, force.y, force.z, torque.x, torque.y, torque.z]);
        }
        data.len() as i32
    })
}

fn projection_settings(
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> Projection {
    Projection {
        stabilization,
        max_recovery_speed,
        solver: ChronoPsor {
            max_iterations,
            omega,
            sharpness,
            tolerance,
            warm_start: false,
        },
    }
}

fn projection_budget(count: usize, max_iterations: usize) -> bool {
    projection_limit(max_iterations).is_some_and(|limit| count <= limit)
}

/// Available groups of three solver rows, including the full sweep allowance.
pub(crate) fn projection_limit(max_iterations: usize) -> Option<usize> {
    (1..=100_000)
        .contains(&max_iterations)
        .then(|| MAX_PROJECTED_CONTACTS.min(100_000_000 / max_iterations / 3))
}

/// DATA starts with local vertices, mass, inertia, position, rotation
/// (wxyz), velocity and local angular velocity. Replace the following face
/// triples with (face, point A, point B, normal, gap, force on B) records.
#[no_mangle]
pub extern "C" fn mesh_step_rigid_triangle(
    dt: f64,
    face_count: usize,
    rigid_radius: f64,
    mesh_radius: f64,
    friction: f64,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> i32 {
    mesh_step_rigid_triangle_with_envelopes(
        dt,
        face_count,
        rigid_radius,
        mesh_radius,
        0.,
        0.,
        friction,
        stabilization,
        max_recovery_speed,
        max_iterations,
        omega,
        sharpness,
        tolerance,
    )
}

/// Same body and contact records, with separate rigid and mesh envelopes.
#[no_mangle]
pub extern "C" fn mesh_step_rigid_triangle_with_envelopes(
    dt: f64,
    face_count: usize,
    rigid_radius: f64,
    mesh_radius: f64,
    rigid_envelope: f64,
    mesh_envelope: f64,
    friction: f64,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> i32 {
    mesh_step_rigid_triangle_impact(
        dt,
        face_count,
        rigid_radius,
        mesh_radius,
        rigid_envelope,
        mesh_envelope,
        friction,
        0.,
        0.1,
        stabilization,
        max_recovery_speed,
        max_iterations,
        omega,
        sharpness,
        tolerance,
    )
}

/// Same records as mesh_step_rigid_triangle, with a common restitution
/// coefficient and minimum rebound speed for the whole surface.
#[no_mangle]
pub extern "C" fn mesh_step_rigid_triangle_impact(
    dt: f64,
    face_count: usize,
    rigid_radius: f64,
    mesh_radius: f64,
    rigid_envelope: f64,
    mesh_envelope: f64,
    friction: f64,
    restitution: f64,
    bounce_threshold: f64,
    stabilization: f64,
    max_recovery_speed: f64,
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> i32 {
    step_rigid(
        dt,
        None,
        face_count,
        [rigid_radius, mesh_radius],
        [rigid_envelope, mesh_envelope],
        [friction, restitution, bounce_threshold],
        projection_settings(
            stabilization,
            max_recovery_speed,
            max_iterations,
            omega,
            sharpness,
            tolerance,
        ),
    )
}

fn read_faces(values: &[f64]) -> Option<Vec<[usize; 3]>> {
    values
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[a, b, c]| Some([index(a)?, index(b)?, index(c)?]))
        .collect()
}

fn write_motion(out: &mut [f64], p: Vec3, q: Quat, v: Vec3, w: Vec3) {
    out.copy_from_slice(&[
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]);
}

fn append_rigid_contact(data: &mut Vec<f64>, hit: RigidContact) {
    data.extend(hit.face.map(|id| id as f64));
    for v in [hit.point_a, hit.point_b, hit.normal] {
        data.extend([v.x, v.y, v.z]);
    }
    data.extend([hit.distance, hit.force.x, hit.force.y, hit.force.z]);
}

fn read_rigid_body(data: &mut &[f64], indexed: Option<(usize, usize)>) -> Option<RigidMesh> {
    let (vertices, faces) = if let Some((nv, nf)) = indexed {
        let geometry = read_geometry(data, nv, nf, CollisionMesh::MAX_ELEMENTS)?;
        (geometry.vertices, geometry.triangles)
    } else {
        let (xyz, rest) = data.split_at_checked(9)?;
        *data = rest;
        let vertices = xyz
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| Vec3::new(x, y, z))
            .collect();
        (vertices, vec![[0, 1, 2]])
    };
    let (state, rest) = data.split_at_checked(17)?;
    *data = rest;
    let xyz = |i: usize| Vec3::new(state[i], state[i + 1], state[i + 2]);
    Some(RigidMesh {
        vertices,
        faces,
        mass: state[0],
        inertia: xyz(1),
        position: xyz(4),
        rotation: Quat::new(state[7], state[8], state[9], state[10]),
        velocity: xyz(11),
        angular_velocity: xyz(14),
    })
}

fn append_internal_contacts(data: &mut Vec<f64>, internal: Vec<(TriangleContact, Vec3)>) {
    for (hit, force) in internal {
        append_triangle_contact(data, hit);
        data.extend([force.x, force.y, force.z]);
    }
}

// Output replaces the input list of deformable face triples. Every rigid
// body has at least one face, so the returned difference is nonnegative.
fn rigid_output_space(
    rigid_face_count: usize,
    face_count: usize,
    contact_width: usize,
    combined: bool,
    stack_pair_hits: Option<usize>,
    with_resistance: bool,
    max_iterations: usize,
) -> Option<usize> {
    if face_count > CollisionMesh::MAX_ELEMENTS {
        return None;
    }
    // Each emitted witness consumes at least one group. Bound the reservation
    // by both geometry and the shared solver limit before mutating state.
    let limit = projection_limit(max_iterations)?;
    let max_hits = face_count
        .saturating_mul(rigid_face_count)
        .saturating_mul(4)
        .min(limit);
    let max_internal = if combined {
        face_count
            .saturating_mul(face_count.saturating_sub(1))
            .saturating_mul(2)
            .min(limit)
    } else {
        0
    };
    let pair_width = if with_resistance { 20 } else { 17 };
    let width = contact_width * max_hits
        + (TRIANGLE_CONTACT_WIDTH + 3) * max_internal
        + pair_width * stack_pair_hits.unwrap_or_default().min(limit);
    let header = 2 * usize::from(combined) + usize::from(stack_pair_hits.is_some());
    Some((header + width.min(20 * limit)).saturating_sub(3 * face_count))
}

enum RigidBatch {
    Triangles(f64, f64),
    Meshes(f64, f64),
    WithSelfContact(f64, f64),
    WithMaterials,
    Stack,
    Linked(usize),
}

enum BatchParameters {
    Shared([f64; 2], [f64; 2]),
    Margins,
    Filtered,
    FaceFiltered,
    FaceMaterials,
    FaceMargins,
    Fixed,
    Kinematic,
    Compliant,
    Cohesive,
    Resistance,
}

macro_rules! rigid_batch_export {
    ($name:ident, $mode:ident $(($links:ident))? $(, $friction:ident, $restitution:ident)?) => {
        #[no_mangle]
        pub extern "C" fn $name(
            dt: f64,
            body_count: usize,
            face_count: usize,
            $($links: usize,)?
            rigid_radius: f64,
            mesh_radius: f64,
            rigid_envelope: f64,
            mesh_envelope: f64,
            $($friction: f64, $restitution: f64,)?
            bounce_threshold: f64,
            stabilization: f64,
            max_recovery_speed: f64,
            max_iterations: usize,
            omega: f64,
            sharpness: f64,
            tolerance: f64,
        ) -> i32 {
            step_rigid_batch(
                dt,
                [body_count, face_count],
                RigidBatch::$mode $(($links))? $(($friction, $restitution))?,
                BatchParameters::Shared([rigid_radius, mesh_radius], [rigid_envelope, mesh_envelope]),
                bounce_threshold,
                projection_settings(
                    stabilization,
                    max_recovery_speed,
                    max_iterations,
                    omega,
                    sharpness,
                    tolerance,
                ),
            )
        }
    };
}

// Triangle bodies repeat the 26-double record. Indexed bodies instead prefix
// each mesh record with local vertex and face counts. Deformable faces follow
// all bodies. Contacts begin with the body index and, when indexed, face ID.
rigid_batch_export!(mesh_step_rigid_triangles, Triangles, friction, restitution);
rigid_batch_export!(mesh_step_rigid_meshes, Meshes, friction, restitution);
// Combined output prefixes both arrays with their counts as in the single-body case.
rigid_batch_export!(
    mesh_step_rigid_meshes_with_self_contact,
    WithSelfContact,
    friction,
    restitution
);
// Materials follow the deformable face triples as friction/restitution pairs,
// one per body in input order, then one for the deformable surface.
rigid_batch_export!(mesh_step_rigid_meshes_with_materials, WithMaterials);
// Add a third count after the two surface counts. The final array carries
// (two body IDs, two face IDs, points A and B, normal, distance, force).
rigid_batch_export!(mesh_step_rigid_stack, Stack);
// Append ordered link pairs after materials and reaction triples after contacts.
rigid_batch_export!(mesh_step_rigid_stack_linked, Linked(link_count));

// Insert (radius, envelope) pairs between the face triples and materials.
// Filtered variants append (family, mask) pairs after all materials.
// The rigid bodies come first, then the deformable surface. FaceFiltered
// gives each deformable face a filter. FaceMaterials also gives each face
// a material. FaceMargins uses the same per-face order for all three lists.
// Fixed and Kinematic append a 0 or 1 per rigid body after the filters.
// Compliant extends friction and restitution with normal compliance,
// tangent compliance and damping. Cohesive adds a sixth value per material.
// Resistance adds rolling, spinning and their respective compliances,
// and appends the torque vector after the force of each rigid pair.
macro_rules! rigid_stack_export {
    ($name:ident, $parameters:ident) => {
        rigid_stack_export!($name, $parameters, Stack);
    };
    ($name:ident, $parameters:ident, $mode:ident $(($links:ident))?) => {
        #[no_mangle]
        pub extern "C" fn $name(
            dt: f64,
            body_count: usize,
            face_count: usize,
            $($links: usize,)?
            bounce_threshold: f64,
            stabilization: f64,
            max_recovery_speed: f64,
            max_iterations: usize,
            omega: f64,
            sharpness: f64,
            tolerance: f64,
        ) -> i32 {
            step_rigid_batch(
                dt,
                [body_count, face_count],
                RigidBatch::$mode $(($links))?,
                BatchParameters::$parameters,
                bounce_threshold,
                projection_settings(
                    stabilization,
                    max_recovery_speed,
                    max_iterations,
                    omega,
                    sharpness,
                    tolerance,
                ),
            )
        }
    };
}

rigid_stack_export!(mesh_step_rigid_stack_with_margins, Margins);
rigid_stack_export!(mesh_step_rigid_stack_filtered, Filtered);
rigid_stack_export!(mesh_step_rigid_stack_face_filtered, FaceFiltered);
rigid_stack_export!(mesh_step_rigid_stack_face_materials, FaceMaterials);
rigid_stack_export!(mesh_step_rigid_stack_face_margins, FaceMargins);
rigid_stack_export!(mesh_step_rigid_stack_fixed, Fixed);
rigid_stack_export!(mesh_step_rigid_stack_kinematic, Kinematic);
rigid_stack_export!(mesh_step_rigid_stack_compliant, Compliant);
rigid_stack_export!(mesh_step_rigid_stack_cohesive, Cohesive);
rigid_stack_export!(mesh_step_rigid_stack_resistance, Resistance);

// Link pairs follow body flags. Reactions follow all pair torque records.
rigid_stack_export!(
    mesh_step_rigid_stack_resistance_linked,
    Resistance,
    Linked(link_count)
);

fn step_rigid_batch(
    dt: f64,
    [body_count, face_count]: [usize; 2],
    mode: RigidBatch,
    layout: BatchParameters,
    bounce_threshold: f64,
    settings: Projection,
) -> i32 {
    let indexed = !matches!(mode, RigidBatch::Triangles(..));
    let stack = matches!(mode, RigidBatch::Stack | RigidBatch::Linked(_));
    let link_count = if let RigidBatch::Linked(n) = mode {
        n
    } else {
        0
    };
    let separate = stack || matches!(mode, RigidBatch::WithMaterials);
    let combined = separate || matches!(mode, RigidBatch::WithSelfContact(..));
    if !(1..=256).contains(&body_count) {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let mut input = data.as_slice();
        let mut bodies = Vec::with_capacity(body_count);
        let mut ends = Vec::with_capacity(body_count);
        let mut vertices = 0;
        let mut rigid_faces = 0;
        let mut max_pair_hits = 0usize;
        for _ in 0..body_count {
            let counts = if indexed {
                let (counts, rest) = input.split_at_checked(2)?;
                input = rest;
                Some((index(counts[0])?, index(counts[1])?))
            } else {
                None
            };
            let (nv, nf) = counts.unwrap_or((3, 1));
            if nv > CollisionMesh::MAX_ELEMENTS - vertices
                || nf > CollisionMesh::MAX_ELEMENTS - rigid_faces
            {
                return None;
            }
            if stack {
                // Four witnesses per pair of faces on distinct bodies.
                // Even two legal 32,768-face meshes would overflow wasm32.
                let added = nf.saturating_mul(rigid_faces).saturating_mul(4);
                max_pair_hits = max_pair_hits.saturating_add(added);
            }
            vertices += nv;
            rigid_faces += nf;
            bodies.push(read_rigid_body(&mut input, counts)?);
            ends.push(data.len() - input.len());
        }
        let with_resistance = matches!(layout, BatchParameters::Resistance);
        let extra = rigid_output_space(
            rigid_faces,
            face_count,
            17 + usize::from(indexed),
            combined,
            stack.then_some(max_pair_hits),
            with_resistance,
            settings.solver.max_iterations,
        )?;
        let body_len = data.len() - input.len();
        let (ids, parameters) = input.split_at_checked(3 * face_count)?;
        let per_surface = 2 * (body_count + 1);
        let per_face = 2 * (body_count + face_count);
        let material_width = match layout {
            BatchParameters::Resistance => 10,
            BatchParameters::Cohesive => 6,
            BatchParameters::Compliant => 5,
            _ => 2,
        };
        let (margin_len, material_len, filter_len) = match layout {
            BatchParameters::Shared(..) => (0, if separate { per_surface } else { 0 }, 0),
            BatchParameters::Margins => (per_surface, per_surface, 0),
            BatchParameters::Filtered => (per_surface, per_surface, per_surface),
            BatchParameters::FaceFiltered => (per_surface, per_surface, per_face),
            BatchParameters::FaceMaterials => (per_surface, per_face, per_face),
            BatchParameters::FaceMargins | BatchParameters::Fixed | BatchParameters::Kinematic => {
                (per_face, per_face, per_face)
            }
            BatchParameters::Compliant
            | BatchParameters::Cohesive
            | BatchParameters::Resistance => (
                per_face,
                material_width * (body_count + face_count),
                per_face,
            ),
        };
        let (margins, rest) = parameters.split_at_checked(margin_len)?;
        let (coefficients, rest) = rest.split_at_checked(material_len)?;
        let (filters, rest) = rest.split_at_checked(filter_len)?;
        if link_count > projection_limit(settings.solver.max_iterations)? {
            return None;
        }
        let cohesive = with_resistance || matches!(layout, BatchParameters::Cohesive);
        let compliant = cohesive || matches!(layout, BatchParameters::Compliant);
        let has_flags =
            compliant || matches!(layout, BatchParameters::Fixed | BatchParameters::Kinematic);
        let flag_count = if has_flags { body_count } else { 0 };
        let (flags, indices) = rest.split_at_checked(flag_count)?;
        if indices.len() != 2 * link_count {
            return None;
        }
        let links = indices
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[a, b]| Some([index(a)?, index(b)?]))
            .collect::<Option<Vec<_>>>()?;
        let mut link_forces = Vec::new();
        let prescribed = flags
            .iter()
            .map(|&flag| match flag {
                0.0 => Some(false),
                1.0 => Some(true),
                _ => None,
            })
            .collect::<Option<Vec<_>>>()?;
        let faces = read_faces(ids)?;
        let margins = margins.as_chunks::<2>().0.to_vec();
        let count = material_len / material_width;
        let mut materials = Vec::with_capacity(count);
        let mut compliance = Vec::with_capacity(if compliant { count } else { 0 });
        let mut cohesion = Vec::with_capacity(if cohesive { count } else { 0 });
        let mut resistance = Vec::with_capacity(if with_resistance { count } else { 0 });
        for row in coefficients.chunks_exact(material_width) {
            materials.push(SurfaceMaterial {
                friction: row[0],
                restitution: row[1],
            });
            if compliant {
                compliance.push(SurfaceCompliance {
                    normal: row[2],
                    tangent: row[3],
                    damping: row[4],
                });
            }
            if cohesive {
                cohesion.push(row[5]);
            }
            if with_resistance {
                resistance.push(SurfaceResistance {
                    rolling: row[6],
                    spinning: row[7],
                    rolling_compliance: row[8],
                    spinning_compliance: row[9],
                });
            }
        }
        let filters = if matches!(layout, BatchParameters::Margins) {
            vec![(0, 0x7fff); body_count + 1]
        } else {
            filters
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[family, mask]| {
                    let family = index(family)?;
                    let mask = index(mask)?;
                    (family < 15 && mask <= 0x7fff).then_some((family as u8, mask as u16))
                })
                .collect::<Option<Vec<_>>>()?
        };
        let reserve = (extra + 3 * link_count).saturating_sub(parameters.len());
        data.try_reserve_exact(reserve).ok()?;
        let (rigid, internal, pairs) = MESH
            .with_borrow_mut(|mesh| {
                TRIANGLE_HISTORY.with_borrow_mut(|history| {
                    let BatchParameters::Shared(radii, envelopes) = layout else {
                        if with_resistance {
                            return mesh
                                .step_rigid_stack_resistance_linked(
                                    dt,
                                    &mut bodies,
                                    &faces,
                                    &links,
                                    &margins,
                                    &materials,
                                    &compliance,
                                    &cohesion,
                                    &resistance,
                                    &filters,
                                    &prescribed,
                                    bounce_threshold,
                                    settings,
                                    history,
                                )
                                .map(|(hits, reactions)| {
                                    link_forces = reactions;
                                    (hits.surface.rigid, hits.surface.internal, hits.pairs)
                                });
                        }
                        if cohesive {
                            return mesh
                                .step_rigid_stack_cohesive(
                                    dt,
                                    &mut bodies,
                                    &faces,
                                    &margins,
                                    &materials,
                                    &compliance,
                                    &cohesion,
                                    &filters,
                                    &prescribed,
                                    bounce_threshold,
                                    settings,
                                    history,
                                )
                                .map(|hits| {
                                    (hits.surface.rigid, hits.surface.internal, hits.pairs)
                                });
                        }
                        if compliant {
                            return mesh
                                .step_rigid_stack_compliant(
                                    dt,
                                    &mut bodies,
                                    &faces,
                                    &margins,
                                    &materials,
                                    &compliance,
                                    &filters,
                                    &prescribed,
                                    bounce_threshold,
                                    settings,
                                    history,
                                )
                                .map(|hits| {
                                    (hits.surface.rigid, hits.surface.internal, hits.pairs)
                                });
                        }
                        if has_flags {
                            let solve = if matches!(layout, BatchParameters::Kinematic) {
                                Mesh::step_rigid_stack_kinematic
                            } else {
                                Mesh::step_rigid_stack_fixed
                            };
                            return solve(
                                mesh,
                                dt,
                                &mut bodies,
                                &faces,
                                &margins,
                                &materials,
                                &filters,
                                &prescribed,
                                bounce_threshold,
                                settings,
                                history,
                            )
                            .map(|hits| (hits.surface.rigid, hits.surface.internal, hits.pairs));
                        }
                        let solve = match layout {
                            BatchParameters::FaceMargins => Mesh::step_rigid_stack_face_margins,
                            BatchParameters::FaceMaterials => Mesh::step_rigid_stack_face_materials,
                            BatchParameters::FaceFiltered => Mesh::step_rigid_stack_face_filtered,
                            _ => Mesh::step_rigid_stack_filtered,
                        };
                        return solve(
                            mesh,
                            dt,
                            &mut bodies,
                            &faces,
                            &margins,
                            &materials,
                            &filters,
                            bounce_threshold,
                            settings,
                            history,
                        )
                        .map(|hits| (hits.surface.rigid, hits.surface.internal, hits.pairs));
                    };
                    let hits = match mode {
                        RigidBatch::Stack | RigidBatch::Linked(_) => {
                            return mesh
                                .step_rigid_stack_linked(
                                    dt,
                                    &mut bodies,
                                    &faces,
                                    &links,
                                    radii,
                                    envelopes,
                                    &materials,
                                    bounce_threshold,
                                    settings,
                                    history,
                                )
                                .map(|(hits, reactions)| {
                                    link_forces = reactions;
                                    (hits.surface.rigid, hits.surface.internal, hits.pairs)
                                });
                        }
                        RigidBatch::WithMaterials => mesh.step_rigid_meshes_with_materials(
                            dt,
                            &mut bodies,
                            &faces,
                            radii,
                            envelopes,
                            &materials,
                            bounce_threshold,
                            settings,
                            history,
                        ),
                        RigidBatch::WithSelfContact(friction, restitution) => mesh
                            .step_rigid_meshes_with_self_contact(
                                dt,
                                &mut bodies,
                                &faces,
                                radii,
                                envelopes,
                                friction,
                                restitution,
                                bounce_threshold,
                                settings,
                                history,
                            ),
                        RigidBatch::Triangles(friction, restitution)
                        | RigidBatch::Meshes(friction, restitution) => {
                            return mesh
                                .step_rigid_meshes(
                                    dt,
                                    &mut bodies,
                                    &faces,
                                    radii,
                                    envelopes,
                                    friction,
                                    restitution,
                                    bounce_threshold,
                                    settings,
                                    history,
                                )
                                .map(|rigid| (rigid, Vec::new(), Vec::new()));
                        }
                    };
                    hits.map(|hits| (hits.rigid, hits.internal, Vec::new()))
                })
            })
            .ok()?;
        data.truncate(body_len);
        for (end, body) in ends.into_iter().zip(bodies) {
            write_motion(
                &mut data[end - 13..end],
                body.position,
                body.rotation,
                body.velocity,
                body.angular_velocity,
            );
        }
        if combined {
            data.extend([rigid.len() as f64, internal.len() as f64]);
        }
        if stack {
            data.push(pairs.len() as f64);
        }
        for (id, hit) in rigid {
            data.push(id as f64);
            if indexed {
                data.push(hit.rigid_face as f64);
            }
            append_rigid_contact(data, hit);
        }
        append_internal_contacts(data, internal);
        for hit in pairs {
            data.extend(hit.bodies.map(|id| id as f64));
            data.extend(hit.faces.map(|id| id as f64));
            for v in [hit.point_a, hit.point_b, hit.normal] {
                data.extend([v.x, v.y, v.z]);
            }
            data.extend([hit.distance, hit.force.x, hit.force.y, hit.force.z]);
            if with_resistance {
                data.extend([hit.torque.x, hit.torque.y, hit.torque.z]);
            }
        }
        for force in link_forces {
            data.extend([force.x, force.y, force.z]);
        }
        Some(data.len() as i32)
    })
    .unwrap_or(-1)
}

#[derive(Clone, Copy)]
enum RigidMode {
    Stateless,
    Tracked,
    WithSelfContact,
    WithMaterials(SurfaceMaterial),
}

macro_rules! rigid_mesh_export {
    ($name:ident, $mode:ident $(, $mesh_friction:ident, $mesh_restitution:ident)?) => {
        /// Like mesh_step_rigid_triangle_impact, with rigid face triples after
        /// the local vertices and a zero-based rigid face index before each hit.
        #[no_mangle]
        pub extern "C" fn $name(
            dt: f64,
            vertex_count: usize,
            rigid_face_count: usize,
            face_count: usize,
            rigid_radius: f64,
            mesh_radius: f64,
            rigid_envelope: f64,
            mesh_envelope: f64,
            friction: f64,
            restitution: f64,
            $($mesh_friction: f64, $mesh_restitution: f64,)?
            bounce_threshold: f64,
            stabilization: f64,
            max_recovery_speed: f64,
            max_iterations: usize,
            omega: f64,
            sharpness: f64,
            tolerance: f64,
        ) -> i32 {
            let mode = RigidMode::$mode $((SurfaceMaterial {
                friction: $mesh_friction,
                restitution: $mesh_restitution,
            }))?;
            step_rigid(
                dt,
                Some((vertex_count, rigid_face_count, mode)),
                face_count,
                [rigid_radius, mesh_radius],
                [rigid_envelope, mesh_envelope],
                [friction, restitution, bounce_threshold],
                projection_settings(
                    stabilization,
                    max_recovery_speed,
                    max_iterations,
                    omega,
                    sharpness,
                    tolerance,
                ),
            )
        }
    };
}

rigid_mesh_export!(mesh_step_rigid_mesh, Stateless);
rigid_mesh_export!(mesh_step_rigid_mesh_tracked, Tracked);
// After the body, write the rigid and internal counts, then rigid records,
// then triangle contact records with an extra xyz force on the second face.
rigid_mesh_export!(mesh_step_rigid_mesh_with_self_contact, WithSelfContact);
// Pass one friction/restitution pair per surface, rigid first.
rigid_mesh_export!(
    mesh_step_rigid_mesh_with_materials,
    WithMaterials,
    mesh_friction,
    mesh_restitution
);

fn step_rigid(
    dt: f64,
    indexed: Option<(usize, usize, RigidMode)>,
    face_count: usize,
    radii: [f64; 2],
    envelopes: [f64; 2],
    impact: [f64; 3],
    settings: Projection,
) -> i32 {
    let (vertex_count, rigid_face_count, mode) = indexed.unwrap_or((3, 1, RigidMode::Stateless));
    let combined = matches!(
        mode,
        RigidMode::WithSelfContact | RigidMode::WithMaterials(_)
    );
    if !(3..=CollisionMesh::MAX_ELEMENTS).contains(&vertex_count)
        || !(1..=CollisionMesh::MAX_ELEMENTS).contains(&rigid_face_count)
    {
        return -1;
    }
    let contact_width = 16 + usize::from(indexed.is_some());
    let Some(extra) = rigid_output_space(
        rigid_face_count,
        face_count,
        contact_width,
        combined,
        None,
        false,
        settings.solver.max_iterations,
    ) else {
        return -1;
    };
    let geometry_len = 3
        * (vertex_count
            + if indexed.is_some() {
                rigid_face_count
            } else {
                0
            });
    let body_width = geometry_len + 17;
    let [friction, restitution, bounce_threshold] = impact;
    DATA.with_borrow_mut(|data| {
        if data.len() != body_width + 3 * face_count || data.try_reserve_exact(extra).is_err() {
            return -1;
        }
        let mut input = data.as_slice();
        let counts = indexed.map(|(nv, nf, _)| (nv, nf));
        let Some(mut body) = read_rigid_body(&mut input, counts) else {
            return -1;
        };
        let Some(faces) = read_faces(input) else {
            return -1;
        };
        let Ok((rigid, internal)) = MESH.with_borrow_mut(|mesh| {
            if combined {
                return RIGID_HISTORY.with_borrow_mut(|history| {
                    let hits = if let RigidMode::WithMaterials(deformable) = mode {
                        let rigid = SurfaceMaterial {
                            friction,
                            restitution,
                        };
                        mesh.step_rigid_mesh_with_materials(
                            dt,
                            &mut body,
                            &faces,
                            radii,
                            envelopes,
                            [rigid, deformable],
                            bounce_threshold,
                            settings,
                            history,
                        )
                    } else {
                        mesh.step_rigid_mesh_with_self_contact(
                            dt,
                            &mut body,
                            &faces,
                            radii,
                            envelopes,
                            friction,
                            restitution,
                            bounce_threshold,
                            settings,
                            history,
                        )
                    };
                    hits.map(|hits| (hits.rigid, hits.internal))
                });
            }
            let hits = if matches!(mode, RigidMode::Tracked) {
                RIGID_HISTORY.with_borrow_mut(|history| {
                    mesh.step_rigid_mesh_tracked(
                        dt,
                        &mut body,
                        &faces,
                        radii,
                        envelopes,
                        friction,
                        restitution,
                        bounce_threshold,
                        settings,
                        history,
                    )
                })
            } else {
                mesh.step_rigid_mesh(
                    dt,
                    &mut body,
                    &faces,
                    radii,
                    envelopes,
                    friction,
                    restitution,
                    bounce_threshold,
                    settings,
                )
            };
            hits.map(|rigid| (rigid, Vec::new()))
        }) else {
            return -1;
        };
        data.truncate(body_width);
        write_motion(
            &mut data[geometry_len + 4..],
            body.position,
            body.rotation,
            body.velocity,
            body.angular_velocity,
        );
        if combined {
            data.extend([rigid.len() as f64, internal.len() as f64]);
        }
        for hit in rigid {
            if indexed.is_some() {
                data.push(hit.rigid_face as f64);
            }
            append_rigid_contact(data, hit);
        }
        append_internal_contacts(data, internal);
        data.len() as i32
    })
}

enum ContactKind {
    Plane,
    Surface,
    Triangle,
    MeshContact,
    MeshImpact,
    Face,
    FaceImpact,
    Edge,
    Mixed(usize),
    MixedImpacts(usize),
    SweptMixed(usize),
}

macro_rules! projection_export {
    ($name:ident, $kind:ident $(, $edge_count:ident)?) => {
        #[no_mangle]
        pub extern "C" fn $name(
            dt: f64,
            method: u32,
            link_count: usize,
            contact_count: usize,
            $($edge_count: usize,)?
            stabilization: f64,
            max_recovery_speed: f64,
            max_iterations: usize,
            omega: f64,
            sharpness: f64,
            tolerance: f64,
        ) -> i32 {
            let settings = projection_settings(
                stabilization, max_recovery_speed, max_iterations, omega, sharpness, tolerance,
            );
            project(
                dt,
                method,
                link_count,
                contact_count,
                ContactKind::$kind $(($edge_count))?,
                settings,
            )
        }
    };
}

// DATA holds node pairs, then one record per contact. Plane records are
// (node, nx, ny, nz, offset, friction). Triangle records are
// (node, vertex A xyz, vertex B xyz, vertex C xyz, radius, friction).
// Face records replace the three xyz positions with three mesh node IDs.
// Face impacts append (restitution, bounce threshold) to face records.
// Mesh impacts append the same pair to mesh_bullet_surface_contacts records.
// Edge records are (first A, first B, second A, second B, radius, friction).
// Mixed input counts face impacts and edge pairs separately, in that order.
// Mixed impacts also append (restitution, bounce threshold) to each edge.
// Swept mixed replaces the combined radius with first and second radii.
// Surfaces append (vx, vy, vz, restitution, bounce threshold) to plane records.
projection_export!(mesh_step_projected_contacts, Plane);
projection_export!(mesh_step_projected_surfaces, Surface);
projection_export!(mesh_step_projected_triangles, Triangle);
projection_export!(mesh_step_projected_mesh_contacts, MeshContact);
projection_export!(mesh_step_projected_mesh_impacts, MeshImpact);
projection_export!(mesh_step_projected_faces, Face);
projection_export!(mesh_step_projected_face_impacts, FaceImpact);
projection_export!(mesh_step_projected_edges, Edge);
projection_export!(mesh_step_projected_mixed, Mixed, edge_count);
projection_export!(mesh_step_projected_mixed_impacts, MixedImpacts, edge_count);
projection_export!(mesh_step_projected_swept_mixed, SweptMixed, edge_count);

/// Read triangle contact records and replace them with XYZ forces on side B.
#[no_mangle]
pub extern "C" fn mesh_step_smc_contacts(
    dt: f64,
    count: usize,
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
    adhesion: f64,
) -> i32 {
    let material = SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        adhesion,
        adhesion_dmt: 0.,
    };
    mesh_smc_step(count, 0, 0, |mesh, contacts, _| {
        mesh.step_smc_contacts(dt, contacts, material)
            .map(|contacts| SmcForces {
                contacts,
                ..Default::default()
            })
    })
}

/// Read two material records followed by the incoming triangle witnesses.
#[no_mangle]
pub extern "C" fn mesh_step_smc_pair(
    dt: f64,
    count: usize,
    model: u32,
    properties: u32,
    one_step: u32,
    adhesion: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> i32 {
    mesh_step_smc_linked(
        dt,
        count,
        model,
        properties,
        one_step,
        adhesion,
        slip_threshold,
        impact_velocity,
        effective_radius,
        0,
        0,
    )
}

/// Two material records, node pairs, face attachments, then contacts.
/// Return force triples in contact, node pair and face order.
#[no_mangle]
pub extern "C" fn mesh_step_smc_linked(
    dt: f64,
    count: usize,
    model: u32,
    properties: u32,
    one_step: u32,
    adhesion: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
    link_count: usize,
    face_count: usize,
) -> i32 {
    let Ok(Some(settings)) = super::assembly::decode_smc(
        model,
        properties,
        one_step,
        adhesion,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return -1;
    };
    let Some(link_end) = link_count.checked_mul(2).and_then(|n| n.checked_add(18)) else {
        return -1;
    };
    let Some(header_len) = face_count
        .checked_mul(7)
        .and_then(|n| n.checked_add(link_end))
    else {
        return -1;
    };
    mesh_smc_step(count, header_len, link_count, |mesh, contacts, header| {
        let surfaces = header[..18].as_chunks::<9>().0;
        let pair = [surfaces[0], surfaces[1]].map(
            |[restitution, kn, kt, gn, gt, adhesion, adhesion_dmt, young, poisson]| SmcSurface {
                restitution,
                coefficients: SmcMaterial {
                    kn,
                    kt,
                    gn,
                    gt,
                    adhesion,
                    adhesion_dmt,
                },
                elasticity: HertzMaterial { young, poisson },
            },
        );
        let links =
            read_node_links(&header[18..link_end]).ok_or(crate::fea::Error::InvalidProjection)?;
        let faces =
            read_face_links(&header[link_end..]).ok_or(crate::fea::Error::InvalidProjection)?;
        mesh.step_smc_linked(dt, contacts, settings, pair, &links, &faces)
    })
}

fn mesh_smc_step(
    count: usize,
    header_len: usize,
    link_count: usize,
    step: impl FnOnce(
        &mut Mesh,
        &[TriangleContact],
        &[f64],
    ) -> Result<SmcForces, crate::truss::AnalysisError>,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        if count
            .checked_mul(TRIANGLE_CONTACT_WIDTH)
            .and_then(|n| header_len.checked_add(n))
            != Some(data.len())
        {
            return -1;
        }
        // Only node pairs require more output than their input records.
        if data.try_reserve_exact(link_count).is_err() {
            return -1;
        }
        let (header, records) = data.split_at(header_len);
        let mut contacts = Vec::with_capacity(count);
        for record in records.as_chunks::<TRIANGLE_CONTACT_WIDTH>().0 {
            let Some(hit) = triangle_impact(record) else {
                return -1;
            };
            contacts.push(hit.contact);
        }
        let Ok(forces) = MESH.with_borrow_mut(|m| step(m, &contacts, header)) else {
            return -1;
        };
        data.clear();
        for f in forces
            .contacts
            .into_iter()
            .chain(forces.links)
            .chain(forces.faces)
        {
            data.extend([f.x, f.y, f.z]);
        }
        (data.len() / 3) as i32
    })
}

fn triangle_impact(record: &[f64]) -> Option<TriangleImpact> {
    let contact = TriangleContact {
        first: [index(record[0])?, index(record[1])?, index(record[2])?],
        second: [index(record[3])?, index(record[4])?, index(record[5])?],
        point_a: Vec3::new(record[6], record[7], record[8]),
        point_b: Vec3::new(record[9], record[10], record[11]),
        normal: Vec3::new(record[12], record[13], record[14]),
        distance: record[15],
        friction: record[16],
    };
    match &record[TRIANGLE_CONTACT_WIDTH..] {
        [] => Some(TriangleImpact::from(contact)),
        &[restitution, bounce_threshold] => Some(TriangleImpact {
            contact,
            restitution,
            bounce_threshold,
        }),
        _ => None,
    }
}

fn edge_contact(record: &[f64]) -> Option<SweptEdgeContact> {
    let first = [index(record[0])?, index(record[1])?];
    let second = [index(record[2])?, index(record[3])?];
    if let &[a, b, friction, restitution, bounce_threshold] = &record[4..] {
        return Some(SweptEdgeContact {
            first,
            second,
            radii: [a, b],
            friction,
            restitution,
            bounce_threshold,
        });
    }
    let pair = EdgePair {
        first,
        second,
        radius: record[4],
        friction: record[5],
    };
    match &record[6..] {
        [] => Some(EdgeContact::from(pair)),
        &[restitution, bounce_threshold] => Some(EdgeContact {
            pair,
            restitution,
            bounce_threshold,
        }),
        _ => None,
    }
    .map(SweptEdgeContact::from)
}

fn face_contact(record: &[f64]) -> Option<FaceContact> {
    let pair = NodeFace {
        node: index(record[0])?,
        face: [index(record[1])?, index(record[2])?, index(record[3])?],
        radius: record[4],
        friction: record[5],
    };
    match &record[6..] {
        [] => Some(FaceContact::from(pair)),
        &[restitution, bounce_threshold] => Some(FaceContact {
            pair,
            restitution,
            bounce_threshold,
        }),
        _ => None,
    }
}

fn plane_contact(record: &[f64]) -> Option<PlaneContact> {
    let plane = NodePlane {
        node: index(record[0])?,
        normal: Vec3::new(record[1], record[2], record[3]),
        offset: record[4],
        friction: record[5],
    };
    match &record[6..] {
        [] => Some(PlaneContact::from(plane)),
        &[x, y, z, restitution, bounce_threshold] => Some(PlaneContact {
            plane,
            velocity: Vec3::new(x, y, z),
            restitution,
            bounce_threshold,
        }),
        _ => None,
    }
}

/// Return xyz forces in the same order, including inactive contacts.
fn project(
    dt: f64,
    method: u32,
    link_count: usize,
    contact_count: usize,
    kind: ContactKind,
    settings: Projection,
) -> i32 {
    // Each link or active contact imposes three scalar constraints.
    let (extra_edges, edge_width) = match kind {
        ContactKind::Mixed(n) => (n, 6),
        ContactKind::MixedImpacts(n) => (n, 8),
        ContactKind::SweptMixed(n) => (n, 9),
        _ => (0, 6),
    };
    let count = link_count
        .saturating_add(contact_count)
        .saturating_add(extra_edges);
    if !projection_budget(count, settings.solver.max_iterations) {
        return -1;
    }
    let method = match method {
        3 => ExplicitMethod::SemiImplicit,
        code => match explicit_method(code) {
            Some(method) => method,
            None => return -1,
        },
    };
    DATA.with_borrow_mut(|data| {
        // Reserve the entire return buffer before the native step commits.
        let width = match kind {
            ContactKind::Plane | ContactKind::Face | ContactKind::Edge => 6,
            ContactKind::FaceImpact
            | ContactKind::Mixed(_)
            | ContactKind::MixedImpacts(_)
            | ContactKind::SweptMixed(_) => 8,
            ContactKind::Surface => 11,
            ContactKind::Triangle => 12,
            ContactKind::MeshContact => TRIANGLE_CONTACT_WIDTH,
            ContactKind::MeshImpact => TRIANGLE_CONTACT_WIDTH + 2,
        };
        let input_len = 2 * link_count + width * contact_count + edge_width * extra_edges;
        let extra = (3 * count).saturating_sub(input_len);
        if data.len() != input_len || data.try_reserve_exact(extra).is_err() {
            return -1;
        }
        let (pairs, records) = data.split_at(2 * link_count);
        let mut links = Vec::with_capacity(link_count);
        for &[a, b] in pairs.as_chunks::<2>().0 {
            let (Some(a), Some(b)) = (index(a), index(b)) else {
                return -1;
            };
            links.push([a, b]);
        }
        let result = match kind {
            ContactKind::Edge
            | ContactKind::Face
            | ContactKind::FaceImpact
            | ContactKind::Mixed(_)
            | ContactKind::MixedImpacts(_)
            | ContactKind::SweptMixed(_) => {
                let face_count = if matches!(kind, ContactKind::Edge) {
                    0
                } else {
                    contact_count
                };
                let (face_data, edge_data) = records.split_at(width * face_count);
                let Some(faces) = face_data
                    .chunks_exact(width)
                    .map(face_contact)
                    .collect::<Option<Vec<_>>>()
                else {
                    return -1;
                };
                let Some(edges) = edge_data
                    .chunks_exact(edge_width)
                    .map(edge_contact)
                    .collect::<Option<Vec<_>>>()
                else {
                    return -1;
                };
                MESH.with_borrow_mut(|mesh| {
                    mesh.step_projected_swept_mixed(dt, method, &links, &faces, &edges, settings)
                })
            }
            ContactKind::MeshContact | ContactKind::MeshImpact => {
                let Some(contacts) = records
                    .chunks_exact(width)
                    .map(triangle_impact)
                    .collect::<Option<Vec<_>>>()
                else {
                    return -1;
                };
                MESH.with_borrow_mut(|mesh| {
                    mesh.step_projected_mesh_impacts(dt, method, &links, &contacts, settings)
                })
            }
            ContactKind::Triangle => {
                let mut triangles = Vec::with_capacity(contact_count);
                for &[id, ax, ay, az, bx, by, bz, cx, cy, cz, radius, friction] in
                    records.as_chunks::<12>().0
                {
                    let Some(node) = index(id) else {
                        return -1;
                    };
                    triangles.push(NodeTriangle {
                        node,
                        vertices: [
                            Vec3::new(ax, ay, az),
                            Vec3::new(bx, by, bz),
                            Vec3::new(cx, cy, cz),
                        ],
                        radius,
                        friction,
                    });
                }
                MESH.with_borrow_mut(|mesh| {
                    mesh.step_projected_triangles(dt, method, &links, &triangles, settings)
                })
            }
            ContactKind::Plane | ContactKind::Surface => {
                let Some(planes) = records
                    .chunks_exact(width)
                    .map(plane_contact)
                    .collect::<Option<Vec<_>>>()
                else {
                    return -1;
                };
                MESH.with_borrow_mut(|mesh| {
                    mesh.step_projected_surfaces(dt, method, &links, &planes, settings)
                })
            }
        };
        let Ok(forces) = result else {
            return -1;
        };
        data.clear();
        for force in forces {
            data.extend([force.x, force.y, force.z]);
        }
        data.len() as i32
    })
}

/// Input rows contain node ID, position XYZ, orientation WXYZ and lock mask.
#[no_mangle]
pub extern "C" fn mesh_static_frames(count: usize, max_iterations: i32, tolerance: f64) -> i32 {
    static_frames(count, max_iterations, tolerance, false)
}

/// Prefix local attachment rows with XYZ, WXYZ, mass, world force and torque.
/// Output starts with the new XYZ and WXYZ before nodal reactions.
#[no_mangle]
pub extern "C" fn mesh_static_body(count: usize, max_iterations: i32, tolerance: f64) -> i32 {
    static_frames(count, max_iterations, tolerance, true)
}

fn static_frame(row: &[f64]) -> Option<FrameLink> {
    let &[id, x, y, z, w, i, j, k, bits] = row else {
        return None;
    };
    let mask @ 1..=7 = index(bits)? else {
        return None;
    };
    Some(FrameLink {
        node: index(id)?,
        frame: Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        },
        axes: [1, 2, 4].map(|bit| mask & bit != 0),
    })
}

fn static_body(row: &[f64; 14]) -> StaticBody {
    let &[x, y, z, w, i, j, k, mass, fx, fy, fz, tx, ty, tz] = row;
    StaticBody {
        frame: Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        },
        mass,
        force: Vec3::new(fx, fy, fz),
        torque: Vec3::new(tx, ty, tz),
    }
}

fn write_static_frames(data: &mut Vec<f64>, bodies: &[StaticBody], forces: Vec<Vec3>) {
    data.clear();
    for body in bodies {
        let p = body.frame.position;
        let q = body.frame.rotation;
        data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    for f in forces {
        data.extend([f.x, f.y, f.z]);
    }
}

fn static_frames(count: usize, max_iterations: i32, tolerance: f64, movable: bool) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Some((header, records)) = data.split_at_checked(if movable { 14 } else { 0 }) else {
            return -1;
        };
        if max_iterations <= 0 || count.checked_mul(9) != Some(records.len()) {
            return -1;
        }
        let mut frames = Vec::with_capacity(count);
        for row in records.as_chunks::<9>().0 {
            let Some(frame) = static_frame(row) else {
                return -1;
            };
            frames.push(frame);
        }
        let mut body = header.first_chunk::<14>().map(static_body);
        let result = MESH.with_borrow_mut(|m| match &mut body {
            Some(body) => m.solve_static_body(body, &frames, max_iterations as usize, tolerance),
            None => m.solve_static_frames(&frames, max_iterations as usize, tolerance),
        });
        let Ok((iterations, forces)) = result else {
            return -1;
        };
        write_static_frames(data, body.as_slice(), forces);
        iterations as i32
    })
}

fn indexed_frames(records: &[f64], body_count: usize) -> Option<Vec<(usize, FrameLink)>> {
    records
        .as_chunks::<10>()
        .0
        .iter()
        .map(|row| {
            let body = index(row[0])?;
            (body < body_count).then_some((body, static_frame(&row[1..])?))
        })
        .collect()
}

/// Append principal inertia, world velocity and local angular velocity to each
/// static body input. Return pose and both velocities per body, then forces.
#[no_mangle]
pub extern "C" fn mesh_step_chrono_bodies(dt: f64, body_count: usize, link_count: usize) -> i32 {
    step_bodies::<23>(dt, body_count, link_count)
}

/// Append local inertia entries xy, xz, yz to each dynamic body record.
#[no_mangle]
pub extern "C" fn mesh_step_chrono_bodies_xy(dt: f64, body_count: usize, link_count: usize) -> i32 {
    step_bodies::<26>(dt, body_count, link_count)
}

fn step_bodies<const N: usize>(dt: f64, body_count: usize, link_count: usize) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Some((header, records)) = body_count
            .checked_mul(N)
            .and_then(|n| data.split_at_checked(n))
        else {
            return -1;
        };
        if body_count == 0 || link_count.checked_mul(10) != Some(records.len()) {
            return -1;
        }
        let Some(links) = indexed_frames(records, body_count) else {
            return -1;
        };
        let mut bodies: Vec<_> = header
            .as_chunks::<N>()
            .0
            .iter()
            .map(|row| DynamicBody {
                body: static_body(row.first_chunk().unwrap()),
                inertia: Vec3::new(row[14], row[15], row[16]),
                velocity: Vec3::new(row[17], row[18], row[19]),
                angular_velocity: Vec3::new(row[20], row[21], row[22]),
            })
            .collect();
        let Ok(forces) = MESH.with_borrow_mut(|m| {
            if N == 23 {
                return m.step_chrono_bodies(dt, &mut bodies, &links);
            }
            let off: Vec<_> = header
                .as_chunks::<N>()
                .0
                .iter()
                .map(|r| Vec3::new(r[23], r[24], r[25]))
                .collect();
            m.step_chrono_bodies_with_inertia_xy(dt, &mut bodies, &links, &off)
        }) else {
            return -1;
        };
        data.clear();
        for b in bodies {
            let Frame {
                position: p,
                rotation: q,
            } = b.body.frame;
            let v = b.velocity;
            let w = b.angular_velocity;
            data.extend([
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]);
        }
        for f in forces {
            data.extend([f.x, f.y, f.z]);
        }
        data.len() as i32
    })
}

/// Body records as in mesh_static_body, then local frame rows prefixed by
/// zero-based body indices. Return all XYZ/WXYZ poses before XYZ reactions.
#[no_mangle]
pub extern "C" fn mesh_static_bodies(
    body_count: usize,
    link_count: usize,
    max_iterations: i32,
    tolerance: f64,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Some((header, records)) = body_count
            .checked_mul(14)
            .and_then(|n| data.split_at_checked(n))
        else {
            return -1;
        };
        if body_count == 0
            || max_iterations <= 0
            || link_count.checked_mul(10) != Some(records.len())
        {
            return -1;
        }
        let Some(links) = indexed_frames(records, body_count) else {
            return -1;
        };
        let mut bodies: Vec<_> = header.as_chunks::<14>().0.iter().map(static_body).collect();
        let result = MESH.with_borrow_mut(|m| {
            m.solve_static_bodies(&mut bodies, &links, max_iterations as usize, tolerance)
        });
        let Ok((iterations, forces)) = result else {
            return -1;
        };
        write_static_frames(data, &bodies, forces);
        iterations as i32
    })
}

/// Read [point, a, b, c, s2, s3, offset] rows and replace with node forces.
#[no_mangle]
pub extern "C" fn mesh_static_faces(count: usize, max_iterations: i32, tolerance: f64) -> i32 {
    if max_iterations <= 0 {
        return -1;
    }
    mesh_face_links(count, |m, faces| {
        m.solve_static_faces(faces, max_iterations as usize, tolerance)
    })
}

/// Read the same rows as mesh_static_faces and return the force count.
#[no_mangle]
pub extern "C" fn mesh_step_chrono_faces(dt: f64, count: usize) -> i32 {
    mesh_face_links(count, |m, faces| {
        m.step_chrono_faces(dt, faces)
            .map(|forces| (forces.len(), forces))
    })
}

// The callers have already checked the record counts and lengths.
fn read_node_links(data: &[f64]) -> Option<Vec<[usize; 2]>> {
    data.as_chunks::<2>()
        .0
        .iter()
        .map(|&[a, b]| Some([index(a)?, index(b)?]))
        .collect()
}

fn read_face_links(data: &[f64]) -> Option<Vec<FaceLink>> {
    data.as_chunks::<7>()
        .0
        .iter()
        .map(|&[point, a, b, c, s2, s3, offset]| {
            Some(FaceLink {
                node: index(point)?,
                face: [index(a)?, index(b)?, index(c)?],
                area: [s2, s3],
                offset,
            })
        })
        .collect()
}

fn mesh_face_links(
    count: usize,
    solve: impl FnOnce(
        &mut Mesh,
        &[crate::truss::FaceLink],
    ) -> Result<(usize, Vec<Vec3>), crate::truss::AnalysisError>,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        if count.checked_mul(7) != Some(data.len()) {
            return -1;
        }
        let Some(faces) = read_face_links(data) else {
            return -1;
        };
        let result = MESH.with_borrow_mut(|m| solve(m, &faces));
        let Ok((iterations, forces)) = result else {
            return -1;
        };
        data.clear();
        for f in forces {
            data.extend([f.x, f.y, f.z]);
        }
        iterations as i32
    })
}

/// Read node pairs and emit correction count, convergence status,
/// active position count and the position and link reaction XYZ vectors.
#[no_mangle]
pub extern "C" fn mesh_static_analysis(
    method: u32,
    count: usize,
    limit: i32,
    relative: f64,
    absolute: f64,
) -> usize {
    let Ok(max_iterations) = usize::try_from(limit) else {
        return 0;
    };
    let analysis = match method {
        0 => StaticAnalysis::Linear,
        1 => StaticAnalysis::Nonlinear {
            max_iterations,
            tolerance: StaticTolerance::Correction { relative, absolute },
        },
        2 => StaticAnalysis::Nonlinear {
            max_iterations,
            tolerance: StaticTolerance::Residual(absolute),
        },
        _ => return 0,
    };
    DATA.with_borrow_mut(|data| {
        if count.checked_mul(2) != Some(data.len()) {
            return 0;
        }
        let Some(links) = read_node_links(data) else {
            return 0;
        };
        let result = MESH.with_borrow_mut(|mesh| mesh.do_static_analysis(analysis, &links));
        let Ok(report) = result else {
            return 0;
        };
        data.clear();
        data.extend([
            report.iterations as f64,
            f64::from(report.converged),
            report.positions.len() as f64,
        ]);
        for v in report.positions.into_iter().chain(report.reactions) {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

/// Read pairs from DATA, replace with XYZ reactions and return correction count.
#[no_mangle]
pub extern "C" fn mesh_static_links(count: usize, max_iterations: i32, tolerance: f64) -> i32 {
    if max_iterations <= 0 {
        return -1;
    }
    mesh_node_links(count, |m, links| {
        m.solve_static_links(links, max_iterations as usize, tolerance)
    })
}

/// Read ordered node pairs and replace them with force triples on success.
#[no_mangle]
pub extern "C" fn mesh_step_chrono_links(dt: f64, count: usize) -> i32 {
    mesh_node_links(count, |m, links| {
        m.step_chrono_links(dt, links)
            .map(|forces| (forces.len(), forces))
    })
}

fn mesh_node_links(
    count: usize,
    solve: impl FnOnce(
        &mut Mesh,
        &[[usize; 2]],
    ) -> Result<(usize, Vec<Vec3>), crate::truss::AnalysisError>,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        if count.checked_mul(2) != Some(data.len()) || data.try_reserve_exact(count).is_err() {
            return -1;
        }
        let Some(links) = read_node_links(data) else {
            return -1;
        };
        let result = MESH.with_borrow_mut(|m| solve(m, &links));
        let Ok((iterations, forces)) = result else {
            return -1;
        };
        data.clear();
        for f in forces {
            data.extend([f.x, f.y, f.z]);
        }
        iterations as i32
    })
}

#[no_mangle]
pub extern "C" fn mesh_static_nonlinear(max_iterations: i32, tolerance: f64) -> i32 {
    if max_iterations <= 0 {
        return -1;
    }
    MESH.with_borrow_mut(|m| {
        m.solve_static_nonlinear(max_iterations as usize, tolerance)
            .map_or(-1, |n| n as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_static_correction(max_iterations: i32, relative: f64, absolute: f64) -> i32 {
    if max_iterations <= 0 {
        return -1;
    }
    MESH.with_borrow_mut(|m| {
        m.solve_static_correction(max_iterations as usize, relative, absolute)
            .map_or(-1, |n| n as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_static() -> bool {
    MESH.with_borrow_mut(|m| m.solve_static().is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_read_node(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Some(n) = m.node(i) else { return f64::NAN };
        let (p, v) = (n.position, n.velocity);
        [p.x, p.y, p.z, v.x, v.y, v.z, n.mass]
            .get(j)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

pub(super) fn bar_values(b: crate::fea::BarState) -> [f64; 6] {
    [b.length, b.rest_length, b.force, b.strain, b.stress, b.mass]
}

#[no_mangle]
pub extern "C" fn mesh_read_bar(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Ok(b) = m.bar_state(i) else {
            return f64::NAN;
        };
        bar_values(b).get(j).copied().unwrap_or(f64::NAN)
    })
}

/// `ChElementBar` getters: node IDs A and B, area, density, Young's modulus
/// and Rayleigh damping (6 values in DATA). Zero for an invalid bar.
#[no_mangle]
pub extern "C" fn mesh_bar_properties(i: usize) -> usize {
    let Ok(p) = MESH.with_borrow(|m| m.bar_properties(i)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            p.nodes[0] as f64,
            p.nodes[1] as f64,
            p.area,
            p.density,
            p.young,
            p.rayleigh_damping,
        ]);
        data.len()
    })
}

/// `ChElementBar` forces on nodes A and B (6 values) or, with `matrix`, the
/// 6 x 6 matrix k K + r R + m M (36 values, row-major), written to DATA.
/// Returns the count, zero for an invalid bar or factor.
#[no_mangle]
pub extern "C" fn mesh_bar_element(i: usize, matrix: bool, k: f64, r: f64, m: f64) -> usize {
    let values = MESH.with_borrow(|mesh| {
        if matrix {
            if ![k, r, m].iter().all(|x| x.is_finite()) {
                return None;
            }
            mesh.krm(i, k, r, m).ok().map(|h| h.as_flattened().to_vec())
        } else {
            let [a, b] = mesh.bar_forces(i).ok()?;
            Some(vec![a.x, a.y, a.z, b.x, b.y, b.z])
        }
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        *data = values;
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn mesh_tetra(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    density: f64,
    young: f64,
    poisson: f64,
) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_tetra([a, b, c, d], density, young, poisson)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_stress(id: usize, i: usize) -> f64 {
    MESH.with_borrow(|m| {
        m.tetra_stress(id)
            .ok()
            .and_then(|s| s.get(i).copied())
            .unwrap_or(f64::NAN)
    })
}
