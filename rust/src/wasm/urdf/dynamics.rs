//! Dynamics queries reuse the current robot and the root pose and joint
//! coordinates in COORDS. Output replaces DATA only after a successful solve.
use super::{error, pose, Frame, Quat, RefCell, Vec3, COORDS, DATA, ROBOT};
use crate::urdf::{FloatingState, Ground, JointState};

thread_local! {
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
    Step(f64),
    Floating {
        dt: f64,
        linear: Vec3,
        angular: Vec3,
        ground: Option<Ground>,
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
    evaluate(Query::Step(dt), Vec3::new(gx, gy, gz))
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
                match query {
                    Query::Dynamics(1) => robot.inverse_dynamics(root, q, qd, second, gravity),
                    Query::Dynamics(2) => robot.accelerations(root, q, qd, second, gravity),
                    Query::Dynamics(3) => robot.passive_effort(qd),
                    Query::Dynamics(4) => {
                        let (kinetic, potential) = robot.energy(root, q, qd, gravity)?;
                        Ok(vec![kinetic, potential])
                    }
                    Query::Step(dt) => {
                        let mut state = robot.step(root, q, qd, second, gravity, dt)?;
                        state.position.extend(state.velocity);
                        Ok(state.position)
                    }
                    Query::Floating {
                        dt,
                        linear,
                        angular,
                        ground,
                    } => {
                        let state = FloatingState {
                            root,
                            linear,
                            angular,
                            joints: JointState {
                                position: q.to_vec(),
                                velocity: qd.to_vec(),
                            },
                        };
                        match ground {
                            Some(plane) if dt == 0.0 => {
                                let loads = robot.ground_loads(&state, plane)?;
                                let mut values = Vec::with_capacity(2 + loads.effort.len());
                                values.extend([loads.contacts as f64, loads.max_depth]);
                                values.extend(loads.effort);
                                Ok(values)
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
