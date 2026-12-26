//! Small scalar C ABI used by the Python and C# rigid-body adapters.
//! Handles own independent systems. A released handle cannot be reused.
//! Body and joint indices are local to a system. No borrowed pointers cross
//! the boundary. Positions, velocities and accelerations use SI units.
use crate::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Hit, Nsc, System},
    solver::ChronoPsor,
};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

mod checkpoint;
mod mesh;
mod stepper;
pub use checkpoint::*;
pub use mesh::*;
pub use stepper::*;

struct Registry {
    last: u32,
    drafts: BTreeMap<u32, mesh::Draft>,
    transfers: BTreeMap<u32, checkpoint::Transfer>,
    worlds: BTreeMap<u32, Arc<Mutex<System>>>,
    /// The function of a world and whether it runs now.
    callbacks: BTreeMap<u32, (CollisionCallback, bool)>,
    contacts: BTreeMap<u32, Vec<Hit>>,
}

static REGISTRY: Mutex<Registry> = Mutex::new(Registry {
    last: 0,
    drafts: BTreeMap::new(),
    transfers: BTreeMap::new(),
    worlds: BTreeMap::new(),
    callbacks: BTreeMap::new(),
    contacts: BTreeMap::new(),
});

fn with_world<T>(handle: u32, op: impl FnOnce(&mut System) -> Option<T>) -> Option<T> {
    let world = REGISTRY.lock().ok()?.worlds.get(&handle)?.clone();
    let mut current = world.lock().ok()?;
    op(&mut current)
}

/// Create an NSC system with the sequential Chrono PSOR solver. Zero is failure.
#[no_mangle]
pub extern "C" fn chrono_rs_create(
    gx: f64,
    gy: f64,
    gz: f64,
    iterations: u32,
    tolerance: f64,
) -> u32 {
    let gravity = Vec3::new(gx, gy, gz);
    if !gravity.is_finite() {
        return 0;
    }
    let mut system = System::new(gravity);
    system.joint_solver = Solver::ChronoPsor;
    if !system.set_nsc(Some(Nsc::default()))
        || !system.set_chrono_psor_settings(ChronoPsor {
            max_iterations: iterations as usize,
            tolerance,
            ..Default::default()
        })
    {
        return 0;
    }
    register_world(system)
}

fn register_world(system: System) -> u32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(id) = registry.last.checked_add(1) else {
        return 0;
    };
    registry.last = id;
    registry.worlds.insert(id, Arc::new(Mutex::new(system)));
    id
}

/// Release the registry's ownership. A concurrent operation already holding
/// this system can finish. Subsequent operations reject the handle.
#[no_mangle]
pub extern "C" fn chrono_rs_destroy(handle: u32) -> i32 {
    i32::from(
        REGISTRY
            .lock()
            .ok()
            .and_then(|mut r| {
                r.callbacks.remove(&handle);
                r.worlds.remove(&handle)
            })
            .is_some(),
    )
}

fn rotation(w: f64, x: f64, y: f64, z: f64) -> Option<Quat> {
    let q = Quat::new(w, x, y, z);
    q.norm().is_normal().then(|| q.normalized())
}

/// Add a collision-free body with local principal moments. Return its
/// zero-based index, or -1 if the body or world is invalid.
#[no_mangle]
pub extern "C" fn chrono_rs_body(
    handle: u32,
    mass: f64,
    fixed: i32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    ix: f64,
    iy: f64,
    iz: f64,
) -> i32 {
    with_world(handle, |system| {
        if !matches!(fixed, 0 | 1)
            || ![mass, ix, iy, iz]
                .iter()
                .all(|&i| i.is_finite() && i > 0. && i.recip().is_finite())
        {
            return None;
        }
        let mut body = Body::new(mass, Vec3::new(x, y, z)).ok()?;
        body.fixed = fixed == 1;
        body.orientation = rotation(w, qx, qy, qz)?;
        body.inertia = Vec3::new(ix, iy, iz);
        let id = i32::try_from(system.bodies().len()).ok()?;
        system.add_body(body);
        Some(id)
    })
    .unwrap_or(-1)
}

/// Add a revolute joint around the world marker's local Z axis. Returns
/// the joint index or -1. Quaternions use (w, x, y, z) throughout.
#[no_mangle]
pub extern "C" fn chrono_rs_revolute(
    handle: u32,
    a: u32,
    b: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> i32 {
    with_world(handle, |system| {
        let p = Vec3::new(x, y, z);
        if !p.is_finite() {
            return None;
        }
        let frame = Frame::new(p, rotation(w, qx, qy, qz)?);
        let joint = Joint::lock_revolute(a as usize, b as usize, frame, system.bodies())?;
        let id = i32::try_from(system.joints.len()).ok()?;
        system.joints.push(joint);
        Some(id)
    })
    .unwrap_or(-1)
}

/// Advance one step. Returns one for success, zero on failure. The function of
/// [chrono_rs_collision_callback] runs first.
#[no_mangle]
pub extern "C" fn chrono_rs_step(handle: u32, dt: f64) -> i32 {
    let step = || {
        let hits = stepper::callback_contacts(handle)?;
        with_world(handle, |system| {
            if !system.set_custom_contacts(&hits) {
                return None;
            }
            let done = system.step(dt).ok();
            // A failed step keeps its contacts, which belong to this call only.
            system.set_custom_contacts(&[]);
            done
        })
    };
    i32::from(step().is_some())
}

/// A single atomic read of the center of mass motion in world coordinates.
#[derive(Debug, Clone, Copy)]
#[repr(C)]
pub struct Motion {
    pub time: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
}

/// Unknown body or world returns a nonfinite timestamp.
#[no_mangle]
pub extern "C" fn chrono_rs_motion(handle: u32, id: u32) -> Motion {
    with_world(handle, |system| {
        let body = system.body(id as usize)?;
        let p = body.position;
        let v = body.velocity;
        Some(Motion {
            time: system.time(),
            x: p.x,
            y: p.y,
            z: p.z,
            vx: v.x,
            vy: v.y,
            vz: v.z,
        })
    })
    .unwrap_or(Motion {
        time: f64::NAN,
        x: 0.,
        y: 0.,
        z: 0.,
        vx: 0.,
        vy: 0.,
        vz: 0.,
    })
}

/// A single atomic read of a body's orientation (WXYZ) and angular velocity
/// in world axes (rad/s). Separate from [Motion] to preserve its ABI.
#[derive(Debug, Clone, Copy, Default)]
#[repr(C)]
pub struct Rotation {
    pub time: f64,
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub wx: f64,
    pub wy: f64,
    pub wz: f64,
}

/// Unknown body or world returns a nonfinite timestamp.
#[no_mangle]
pub extern "C" fn chrono_rs_rotation(handle: u32, id: u32) -> Rotation {
    with_world(handle, |system| {
        let body = system.body(id as usize)?;
        let q = body.orientation;
        let omega = body.angular_velocity;
        Some(Rotation {
            time: system.time(),
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
            wx: omega.x,
            wy: omega.y,
            wz: omega.z,
        })
    })
    .unwrap_or(Rotation {
        time: f64::NAN,
        ..Default::default()
    })
}
