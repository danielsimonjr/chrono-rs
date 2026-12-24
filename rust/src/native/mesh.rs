//! Owned mesh construction and force queries for the native adapters.
use super::{with_world, Nsc, Solver, Vec3, REGISTRY};
use crate::{
    geometry::CollisionMesh,
    physics::{ContactResistance, MeshContactMode},
    surface::TriangleMesh,
};

const LIMIT: usize = 65_536;

#[derive(Default)]
pub(super) struct Draft {
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
}

/// Start an independent indexed mesh. Release the handle with mesh_drop
/// or consume it with mesh_attach. Zero indicates failure.
#[no_mangle]
pub extern "C" fn chrono_rs_mesh_begin() -> u32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(id) = registry.last.checked_add(1) else {
        return 0;
    };
    registry.last = id;
    registry.drafts.insert(id, Draft::default());
    id
}

#[no_mangle]
pub extern "C" fn chrono_rs_mesh_drop(draft: u32) {
    if let Ok(mut r) = REGISTRY.lock() {
        r.drafts.remove(&draft);
    }
}

#[no_mangle]
pub extern "C" fn chrono_rs_vertex(draft: u32, x: f64, y: f64, z: f64) -> i32 {
    let v = Vec3::new(x, y, z);
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(mesh) = registry.drafts.get_mut(&draft) else {
        return 0;
    };
    if ![x, y, z].iter().all(|&x| (x as f32).is_finite())
        || mesh.vertices.len() == LIMIT
        || !mesh.faces.is_empty()
    {
        return 0;
    }
    mesh.vertices.push(v);
    1
}

#[no_mangle]
pub extern "C" fn chrono_rs_triangle(draft: u32, a: u32, b: u32, c: u32) -> i32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(mesh) = registry.drafts.get_mut(&draft) else {
        return 0;
    };
    let face = [a as usize, b as usize, c as usize];
    if mesh.faces.len() == LIMIT
        || face.iter().any(|&i| i >= mesh.vertices.len())
        || a == b
        || b == c
        || c == a
    {
        return 0;
    }
    mesh.faces.push(face);
    1
}

/// Consume the draft even on rejection. A failed attachment never changes
/// the destination body. Only one shape can be attached before stepping.
#[no_mangle]
pub extern "C" fn chrono_rs_mesh_attach(handle: u32, id: u32, draft: u32, sweep: f64) -> i32 {
    let Some(mesh) = REGISTRY
        .lock()
        .ok()
        .and_then(|mut r| r.drafts.remove(&draft))
    else {
        return 0;
    };
    // Allow the sum of two sweep radii to fit the scalar narrowphase.
    if !(0.0..=f64::from(f32::MAX) / 2.).contains(&sweep) || (sweep != 0. && sweep as f32 == 0.) {
        return 0;
    }
    with_world(handle, |world| {
        if world.time() != 0. {
            return None;
        }
        let body = world.body_mut(id as usize)?;
        if body.mesh.is_some() {
            return None;
        }
        let surface = TriangleMesh::new(mesh.vertices, mesh.faces).ok()?;
        let shape = CollisionMesh::new(surface)?;
        let mut candidate = body.clone();
        candidate.mesh = Some(shape);
        candidate.mesh_sweep_radius = sweep;
        candidate.validate().ok()?;
        *body = candidate;
        Some(1)
    })
    .unwrap_or(0)
}

/// Select scalar mesh narrowphase with either Hertz (1) or hard contact
/// with a Barzilai–Borwein solver (0). Configure before the first step.
/// Friction and recovery speed configure NSC only, whose contacts have no restitution.
/// Hertz uses its default material.
#[no_mangle]
pub extern "C" fn chrono_rs_mesh_contact(
    handle: u32,
    hertz: i32,
    friction: f64,
    recovery_speed: f64,
) -> i32 {
    if !matches!(hertz, 0 | 1)
        || ![friction, recovery_speed]
            .iter()
            .all(|&x| x.is_finite() && x >= 0.)
    {
        return 0;
    }
    with_world(handle, |world| {
        if world.time() != 0. {
            return None;
        }
        if hertz == 1 {
            world.set_nsc(None);
            world.set_hertz(true);
            world.joint_solver = Solver::ChronoPsor;
        } else {
            let settings = Nsc {
                friction,
                restitution: 0.,
                recovery: 1.,
                max_recovery_speed: recovery_speed,
                ..Nsc::default()
            };
            if !settings.valid() {
                return None;
            }
            world.set_hertz(false);
            world.set_nsc(Some(settings));
            world.joint_solver = Solver::BarzilaiBorweinContact;
        }
        world.mesh_contact_mode = MeshContactMode::Scalar;
        Some(1)
    })
    .unwrap_or(0)
}

/// Set per-body NSC rolling and spinning lengths in metres. Each pair
/// uses the smaller value for each direction. Zero disables that component.
#[no_mangle]
pub extern "C" fn chrono_rs_contact_resistance(
    handle: u32,
    id: u32,
    rolling: f64,
    spinning: f64,
) -> i32 {
    let resistance = ContactResistance { rolling, spinning };
    if !resistance.valid() {
        return 0;
    }
    with_world(handle, |world| {
        world.body_mut(id as usize)?.resistance = resistance;
        Some(1)
    })
    .unwrap_or(0)
}

/// Set the collision envelope of a body in metres
/// (`ChCollisionModel::SetEnvelope`). NSC contacts start at this distance.
#[no_mangle]
pub extern "C" fn chrono_rs_collision_envelope(handle: u32, id: u32, envelope: f64) -> i32 {
    if !envelope.is_finite() || envelope < 0. {
        return 0;
    }
    with_world(handle, |world| {
        world.body_mut(id as usize)?.collision_envelope = envelope;
        Some(1)
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_rs_velocity(
    handle: u32,
    id: u32,
    x: f64,
    y: f64,
    z: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> i32 {
    let v = Vec3::new(x, y, z);
    let w = Vec3::new(wx, wy, wz);
    if !v.is_finite() || !w.is_finite() {
        return 0;
    }
    with_world(handle, |world| {
        let body = world.body_mut(id as usize)?;
        body.velocity = v;
        body.angular_velocity = w;
        Some(1)
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_rs_force(handle: u32, id: u32, x: f64, y: f64, z: f64) -> i32 {
    let f = Vec3::new(x, y, z);
    if !f.is_finite() {
        return 0;
    }
    with_world(handle, |world| {
        world.body_mut(id as usize)?.try_apply_force(f).then_some(1)
    })
    .unwrap_or(0)
}

/// Net rigid contact load at the body's current center in world axes.
#[derive(Debug, Clone, Copy, Default)]
#[repr(C)]
pub struct Wrench {
    /// Time of the last step or NaN for an invalid handle or index.
    pub time: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

#[no_mangle]
pub extern "C" fn chrono_rs_contact_load(handle: u32, id: u32) -> Wrench {
    with_world(handle, |world| {
        let i = id as usize;
        let load = world.contact_load_at(i, world.body(i)?.position)?;
        let f = load.force;
        let t = load.torque;
        Some(Wrench {
            time: world.time(),
            fx: f.x,
            fy: f.y,
            fz: f.z,
            tx: t.x,
            ty: t.y,
            tz: t.z,
        })
    })
    .unwrap_or(Wrench {
        time: f64::NAN,
        ..Default::default()
    })
}

/// Report count and time captured under the same system lock. A negative
/// count and NaN time signal failure.
#[derive(Debug, Clone, Copy)]
#[repr(C)]
pub struct ContactCount {
    pub time: f64,
    pub count: i32,
    pub reserved: i32,
}

#[no_mangle]
pub extern "C" fn chrono_rs_contact_count(handle: u32) -> ContactCount {
    with_world(handle, |world| {
        Some(ContactCount {
            time: world.time(),
            count: i32::try_from(world.contact_reports().len()).ok()?,
            reserved: 0,
        })
    })
    .unwrap_or(ContactCount {
        time: f64::NAN,
        count: -1,
        reserved: 0,
    })
}

/// Copy of a solver contact. The normal points from A to B. Positions are
/// the world witnesses before integration. The force and direct couple act
/// on B, excluding the moment of that force about the center of mass.
#[derive(Debug, Clone, Copy, Default)]
#[repr(C)]
pub struct ContactRecord {
    pub time: f64,
    pub a: u32,
    pub b: u32,
    pub depth: f64,
    pub nx: f64,
    pub ny: f64,
    pub nz: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub bx: f64,
    pub by: f64,
    pub bz: f64,
    pub radius: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

/// Pass the time returned by [chrono_rs_contact_count] to reject a read
/// across concurrent steps. Invalid handles, indices and stale reads return
/// a record with NaN time.
#[no_mangle]
pub extern "C" fn chrono_rs_contact_report(
    handle: u32,
    expected_time: f64,
    index: u32,
) -> ContactRecord {
    with_world(handle, |world| {
        if expected_time != world.time() {
            return None;
        }
        let report = world.contact_reports().get(index as usize)?;
        let c = report.hit.contact;
        let n = c.normal;
        let a = c.point_a;
        let b = c.point_b;
        let f = report.force;
        let t = report.torque;
        Some(ContactRecord {
            time: expected_time,
            a: u32::try_from(report.hit.a).ok()?,
            b: u32::try_from(report.hit.b).ok()?,
            depth: c.depth,
            nx: n.x,
            ny: n.y,
            nz: n.z,
            ax: a.x,
            ay: a.y,
            az: a.z,
            bx: b.x,
            by: b.y,
            bz: b.z,
            radius: c.effective_radius,
            fx: f.x,
            fy: f.y,
            fz: f.z,
            tx: t.x,
            ty: t.y,
            tz: t.z,
        })
    })
    .unwrap_or(ContactRecord {
        time: f64::NAN,
        ..Default::default()
    })
}
