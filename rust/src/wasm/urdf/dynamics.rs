//! Dynamics queries reuse the current robot and the root pose and joint
//! coordinates in COORDS. Output replaces DATA only after a successful solve.
use super::{error, pose, Frame, Quat, RefCell, Vec3, COORDS, DATA, ROBOT};
use crate::urdf::{FloatingState, Ground, JointState, SelfContact};

thread_local! {
    static PAIRS: RefCell<Vec<u32>> = const { RefCell::new(Vec::new()) };
    static RATES: RefCell<Vec<f64>> = const { RefCell::new(Vec::new()) };
}

/// Prepare two joint-sized arrays: velocity, then acceleration or effort.
#[no_mangle]
pub extern "C" fn urdf_rates() -> *mut f64 {
    ROBOT.with_borrow(|slot| {
        let Some(robot) = slot else {
            return std::ptr::null_mut();
        };
        RATES.with_borrow_mut(|rates| {
            rates.clear();
            rates.resize(2 * robot.joints.len(), 0.);
            rates.as_mut_ptr()
        })
    })
}

enum Query {
    Dynamics(i32),
    SelfLoads(SelfContact),
    Step(f64, Option<SelfContact>),
    Floating {
        dt: f64,
        linear: Vec3,
        angular: Vec3,
        ground: Option<Ground>,
        contact: Option<SelfContact>,
    },
}

#[no_mangle]
pub extern "C" fn urdf_dynamics(mode: i32, gx: f64, gy: f64, gz: f64) -> i32 {
    evaluate(Query::Dynamics(mode), Vec3::new(gx, gy, gz))
}

/// Read velocity and actuator effort from RATES. Return the next positions
/// followed by the next velocities without mutating the caller's inputs.
#[no_mangle]
pub extern "C" fn urdf_step(dt: f64, gx: f64, gy: f64, gz: f64) -> i32 {
    evaluate(Query::Step(dt, None), Vec3::new(gx, gy, gz))
}

/// Advance a freely moving root and its joints. DATA contains the new root
/// pose (xyz, wxyz), linear and angular velocities, then joint positions and rates.
#[no_mangle]
pub extern "C" fn urdf_step_floating(
    dt: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> i32 {
    let query = Query::Floating {
        dt,
        linear: Vec3::new(vx, vy, vz),
        angular: Vec3::new(wx, wy, wz),
        contact: None,
        ground: None,
    };
    evaluate(query, Vec3::new(gx, gy, gz))
}

/// At dt = 0, return the contact count, maximum penetration and generalized
/// ground forces. A positive dt advances the same state as urdf_step_floating.
#[no_mangle]
pub extern "C" fn urdf_ground(
    dt: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
    height: f64,
    stiffness: f64,
    damping: f64,
    friction: f64,
    slip_speed: f64,
) -> i32 {
    let query = Query::Floating {
        dt,
        linear: Vec3::new(vx, vy, vz),
        angular: Vec3::new(wx, wy, wz),
        contact: None,
        ground: Some(Ground {
            height,
            stiffness,
            damping,
            friction,
            slip_speed,
        }),
    };
    evaluate(query, Vec3::new(gx, gy, gz))
}

/// Allocate a zeroed array of consecutive (link A, link B) IDs.
#[no_mangle]
pub extern "C" fn urdf_pairs(count: usize) -> *mut u32 {
    PAIRS.with_borrow_mut(|ids| {
        ids.clear();
        if count > 250_000 || ids.try_reserve_exact(2 * count).is_err() {
            return std::ptr::null_mut();
        }
        ids.resize(2 * count, 0);
        ids.as_mut_ptr()
    })
}

/// Query joint loads (0) or advance a fixed (1) or floating (2) robot.
/// Mode 3 adds a ground plane to the floating self-contact step.
#[no_mangle]
pub extern "C" fn urdf_self(
    mode: i32,
    dt: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
    k: f64,
    damping: f64,
    friction: f64,
    slip_speed: f64,
    height: f64,
    gk: f64,
    gd: f64,
    gf: f64,
    gs: f64,
) -> i32 {
    let config = SelfContact {
        pairs: PAIRS.with_borrow(|ids| {
            ids.as_chunks::<2>()
                .0
                .iter()
                .map(|pair| (pair[0] as usize, pair[1] as usize))
                .collect()
        }),
        stiffness: k,
        damping,
        friction,
        slip_speed,
    };
    let query = match mode {
        0 => Query::SelfLoads(config),
        1 => Query::Step(dt, Some(config)),
        2 | 3 => Query::Floating {
            dt,
            linear: Vec3::new(vx, vy, vz),
            angular: Vec3::new(wx, wy, wz),
            contact: Some(config),
            ground: (mode == 3).then_some(Ground {
                height,
                stiffness: gk,
                damping: gd,
                friction: gf,
                slip_speed: gs,
            }),
        },
        _ => return error("invalid URDF self-contact mode".into()),
    };
    evaluate(query, Vec3::new(gx, gy, gz))
}

fn loads(contacts: f64, max_depth: f64, effort: Vec<f64>) -> Vec<f64> {
    let mut values = Vec::with_capacity(2 + effort.len());
    values.extend([contacts, max_depth]);
    values.extend(effort);
    values
}

fn flatten(state: FloatingState) -> Vec<f64> {
    let mut out = Vec::with_capacity(13 + 2 * state.joints.position.len());
    pose(&mut out, state.root);
    for v in [state.linear, state.angular] {
        out.extend([v.x, v.y, v.z]);
    }
    out.extend(state.joints.position);
    out.extend(state.joints.velocity);
    out
}

fn evaluate(query: Query, gravity: Vec3) -> i32 {
    let result = ROBOT.with_borrow(|slot| {
        let robot = slot.as_ref().ok_or("missing robot")?;
        COORDS.with_borrow(|coords| {
            let root = Frame {
                position: Vec3::new(coords[0], coords[1], coords[2]),
                rotation: Quat::new(coords[3], coords[4], coords[5], coords[6]),
            };
            let q = &coords[7..];
            match query {
                Query::Dynamics(0) => return robot.mass_matrix(root, q),
                Query::Dynamics(5) => return robot.floating_mass_matrix(root, q),
                _ => {}
            }
            RATES.with_borrow(|rates| {
                if rates.len() != 2 * q.len() {
                    return Err("missing joint rates".into());
                }
                let (qd, second) = rates.split_at(q.len());
                let joints = || JointState {
                    position: q.to_vec(),
                    velocity: qd.to_vec(),
                };
                match query {
                    Query::Dynamics(1) => robot.inverse_dynamics(root, q, qd, second, gravity),
                    Query::Dynamics(2) => robot.accelerations(root, q, qd, second, gravity),
                    Query::Dynamics(3) => robot.passive_effort(qd),
                    Query::Dynamics(4) => {
                        let (kinetic, potential) = robot.energy(root, q, qd, gravity)?;
                        Ok(vec![kinetic, potential])
                    }
                    Query::SelfLoads(config) => {
                        let result = robot.self_loads(root, q, qd, &config)?;
                        Ok(loads(
                            result.contacts as f64,
                            result.max_depth,
                            result.effort,
                        ))
                    }
                    Query::Step(dt, contact) => {
                        let mut state = match contact {
                            Some(config) => {
                                robot.step_self(root, &joints(), second, gravity, dt, &config)?
                            }
                            None => robot.step(root, q, qd, second, gravity, dt)?,
                        };
                        state.position.extend(state.velocity);
                        Ok(state.position)
                    }
                    Query::Floating {
                        dt,
                        linear,
                        angular,
                        ground,
                        contact,
                    } => {
                        let state = FloatingState {
                            root,
                            linear,
                            angular,
                            joints: joints(),
                        };
                        if let Some(config) = contact {
                            return robot
                                .step_contacts(&state, second, gravity, dt, ground, &config)
                                .map(flatten);
                        }
                        match ground {
                            Some(plane) if dt == 0.0 => {
                                let result = robot.ground_loads(&state, plane)?;
                                Ok(loads(
                                    result.contacts as f64,
                                    result.max_depth,
                                    result.effort,
                                ))
                            }
                            Some(plane) => robot
                                .step_ground(&state, second, gravity, dt, plane)
                                .map(flatten),
                            None => robot
                                .step_floating(&state, second, gravity, dt)
                                .map(flatten),
                        }
                    }
                    _ => Err("invalid URDF dynamics mode".into()),
                }
            })
        })
    });
    match result {
        Ok(values) => {
            let len = values.len() as i32;
            DATA.with(|out| out.replace(values));
            len
        }
        Err(msg) => error(msg),
    }
}
