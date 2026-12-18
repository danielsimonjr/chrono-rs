//! Dynamics queries reuse the current robot and the root pose and joint
//! coordinates in COORDS. Output replaces DATA only after a successful solve.
use super::{error, Frame, Quat, RefCell, Vec3, COORDS, DATA, ROBOT};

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

fn evaluate(query: Query, gravity: Vec3) -> i32 {
    let result = ROBOT.with_borrow(|slot| {
        let robot = slot.as_ref().ok_or("missing robot")?;
        COORDS.with_borrow(|coords| {
            let root = Frame {
                position: Vec3::new(coords[0], coords[1], coords[2]),
                rotation: Quat::new(coords[3], coords[4], coords[5], coords[6]),
            };
            let q = &coords[7..];
            if let Query::Dynamics(0) = query {
                return robot.mass_matrix(root, q);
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
