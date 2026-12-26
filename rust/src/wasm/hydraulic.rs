//! The input holds 22 configuration values, eight state and step inputs,
//! and four external load parameters. Standalone queries do not alter WORLD.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::hydraulic::{Actuator, Cylinder, Load, State, Throttle, Valve};
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static PARAMS: RefCell<[f64; 34]> = const { RefCell::new([0.; 34]) };
}

#[no_mangle]
pub extern "C" fn hydraulic_input() -> *mut f64 {
    PARAMS.with_borrow_mut(|params| params.as_mut_ptr())
}

fn defaults() -> [f64; 26] {
    let a = Actuator::default();
    let state = State::default();
    let c = a.cylinder;
    let v = a.valve;
    let t = a.throttle.unwrap_or_default();
    [
        a.pump,
        a.tank,
        a.oil_bulk,
        a.hose_bulk,
        a.cylinder_bulk,
        a.hoses[0],
        a.hoses[1],
        a.hoses[2],
        c.piston_diameter,
        c.rod_diameter,
        c.lengths[0],
        c.lengths[1],
        v.limit,
        v.dead_zone,
        v.frequency,
        v.nominal_flow,
        v.nominal_drop,
        u8::from(a.throttle.is_some()) as f64,
        t.diameter,
        t.density,
        t.limit,
        t.discharge,
        state.spool,
        state.pressure[0],
        state.pressure[1],
        state.pressure[2],
    ]
}

fn actuator(p: &[f64; 34]) -> Result<Actuator, String> {
    let throttle = match p[17] {
        0. => None,
        1. => Some(Throttle {
            diameter: p[18],
            density: p[19],
            limit: p[20],
            discharge: p[21],
        }),
        _ => return Err("hydraulic throttle flag must be 0 or 1".into()),
    };
    Ok(Actuator {
        pump: p[0],
        tank: p[1],
        oil_bulk: p[2],
        hose_bulk: p[3],
        cylinder_bulk: p[4],
        hoses: [p[5], p[6], p[7]],
        cylinder: Cylinder {
            piston_diameter: p[8],
            rod_diameter: p[9],
            lengths: [p[10], p[11]],
        },
        valve: Valve {
            limit: p[12],
            dead_zone: p[13],
            frequency: p[14],
            nominal_flow: p[15],
            nominal_drop: p[16],
        },
        throttle,
    })
}

fn state(p: &[f64; 34]) -> State {
    State {
        spool: p[22],
        pressure: [p[23], p[24], p[25]],
    }
}

fn write(state: State, stroke: f64, speed: f64) -> i32 {
    output([
        state.spool,
        state.pressure[0],
        state.pressure[1],
        state.pressure[2],
        stroke,
        speed,
    ])
}

fn output<const N: usize>(values: [f64; N]) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
    });
    N as i32
}

fn query(mode: i32, p: &[f64; 34]) -> Result<i32, String> {
    if mode == 3 {
        return Ok(output(defaults()));
    }
    let model = actuator(p)?;
    let state = state(p);
    let (stroke, speed, command, dt) = (p[26], p[27], p[28], p[29]);
    match mode {
        0 => {
            let response = model.evaluate(state, stroke, speed, command)?;
            let rate = response.rate;
            Ok(output([
                response.force,
                response.flows[0],
                response.flows[1],
                response.throttle_flow,
                rate.spool,
                rate.pressure[0],
                rate.pressure[1],
                rate.pressure[2],
            ]))
        }
        1 => {
            let next = model.step(state, stroke, speed, command, dt)?;
            Ok(write(next, stroke + dt * speed, speed))
        }
        2 => {
            let load = Load {
                mass: p[30],
                force: p[31],
                stiffness: p[32],
                damping: p[33],
            };
            let (next, x, v) = model.step_mass(state, stroke, speed, command, dt, load)?;
            Ok(write(next, x, v))
        }
        _ => Err("invalid hydraulic query mode".into()),
    }
}

/// Modes 0, 1, 2 and 3 evaluate rates, step prescribed motion, step a
/// coupled mass and return the default configuration and state, respectively.
#[no_mangle]
pub extern "C" fn hydraulic_query(mode: i32) -> i32 {
    PARAMS
        .with_borrow(|p| query(mode, p))
        .unwrap_or_else(|message| {
            let length = message.len() as i32;
            INPUT.with(|slot| slot.replace(message.into_bytes()));
            -length
        })
}

/// Attach the configured actuator and initial pressure state to two bodies.
/// Return the actuator index, or -1 for invalid settings or anchors.
#[no_mangle]
pub extern "C" fn hydraulic_add(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let anchor_a = Vec3::new(x, y, z);
    let anchor_b = Vec3::new(u, v, w);
    PARAMS.with_borrow(|p| {
        let Ok(model) = actuator(p) else {
            return -1;
        };
        WORLD.with_borrow_mut(|world| {
            world
                .add_hydraulic(a, b, anchor_a, anchor_b, model, state(p))
                .map_or(-1, |id| id as i32)
        })
    })
}

/// Publish the areas, the chamber lengths and the chamber volumes (2 values each) of a cylinder with the diameters `piston`
/// and `rod` and the chamber lengths `a` and `b` at zero stroke. 0 for a cylinder or a stroke that [Cylinder] refuses.
#[no_mangle]
pub extern "C" fn hydraulic_cylinder(piston: f64, rod: f64, a: f64, b: f64, stroke: f64) -> usize {
    let cylinder = Cylinder {
        piston_diameter: piston,
        rod_diameter: rod,
        lengths: [a, b],
    };
    let state = || {
        let ([a1, a2], [l1, l2], [v1, v2]) = (
            cylinder.areas()?,
            cylinder.chamber_lengths(stroke)?,
            cylinder.volumes(stroke)?,
        );
        Ok::<_, String>(super::links::publish(&[a1, a2, l1, l2, v1, v2]))
    };
    state().unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn hydraulic_command(id: usize, command: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_hydraulic_command(id, command))
}

/// Set the prescribed spool and chamber pressures without advancing time.
#[no_mangle]
pub extern "C" fn hydraulic_set_state(id: usize, spool: f64, a: f64, b: f64, c: f64) -> bool {
    let state = State {
        spool,
        pressure: [a, b, c],
    };
    WORLD.with_borrow_mut(|world| world.set_hydraulic_state(id, state))
}

/// Update slots 22 through 28. Force replaces the standalone command slot.
#[no_mangle]
pub extern "C" fn hydraulic_state(id: usize) -> bool {
    let Some((state, stroke, speed, response)) =
        WORLD.with_borrow(|world| world.hydraulic_state(id))
    else {
        return false;
    };
    PARAMS.with_borrow_mut(|p| {
        p[22] = state.spool;
        p[23..26].copy_from_slice(&state.pressure);
        p[26..29].copy_from_slice(&[stroke, speed, response.force]);
    });
    true
}

/// Backward Euler for isolated assemblies of mounted hydraulic cylinders.
#[no_mangle]
pub extern "C" fn hydraulic_step_implicit(dt: f64, iterations: usize, tolerance: f64) -> i32 {
    WORLD.with_borrow_mut(|world| {
        let n = world
            .bodies()
            .iter()
            .fold(world.hydraulics.len(), |size, b| {
                size.saturating_add(1 + b.accumulator_count())
            });
        // At most five rows per joint in the dense bilateral correction.
        let work = n.saturating_add(world.joints.len().saturating_mul(5).saturating_pow(3));
        if work.saturating_mul(iterations) > 100_000_000 {
            return -1;
        }
        world
            .step_implicit_hydraulics(dt, iterations, tolerance)
            .map_or(-1, |k| k as i32)
    })
}

/// Linearized implicit Euler using the actuator's most recent ODE sample.
#[no_mangle]
pub extern "C" fn hydraulic_step_linearized(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.step_linearized_hydraulics(dt).is_ok())
}

/// Linearized implicit Euler using the full, column-ordered QR descriptor.
#[no_mangle]
pub extern "C" fn hydraulic_step_sparse_qr(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.step_sparse_qr_hydraulics(dt).is_ok())
}

fn marker_pose(values: &[f64]) -> crate::math::Frame {
    crate::math::Frame {
        position: Vec3::new(values[0], values[1], values[2]),
        rotation: crate::math::Quat::new(values[3], values[4], values[5], values[6]),
    }
}

/// Convert one XYZ+WXYZ world frame per joint into two local frames,
/// followed by one reference length per actuator.
#[no_mangle]
pub extern "C" fn hydraulic_markers() -> usize {
    WORLD.with_borrow(|world| {
        DATA.with_borrow_mut(|data| {
            if world.joints.len() > 16
                || world.hydraulics.len() > 42
                || world.hydraulics.is_empty()
                || data.len() != 7 * world.joints.len()
            {
                return 0;
            }
            let frames = data
                .as_chunks::<7>()
                .0
                .iter()
                .map(|r| marker_pose(r))
                .collect::<Vec<_>>();
            let Ok(markers) = world.hydraulic_markers(&frames) else {
                return 0;
            };
            data.clear();
            for frame in markers.joints.into_iter().flatten() {
                let p = frame.position;
                let q = frame.rotation;
                data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            }
            data.extend(markers.lengths);
            data.len()
        })
    })
}

/// Reuse the marker geometry returned by hydraulic_markers.
#[no_mangle]
pub extern "C" fn hydraulic_step_markers(dt: f64, joint_count: usize) -> bool {
    marker_step(dt, joint_count, None)
}

/// As hydraulic_step_markers, appending one command at sample_time per
/// actuator to the input. Reject samples for a different system time.
#[no_mangle]
pub extern "C" fn hydraulic_step_commanded(dt: f64, joint_count: usize, sample_time: f64) -> bool {
    marker_step(dt, joint_count, Some(sample_time))
}

fn marker_step(dt: f64, joint_count: usize, sample_time: Option<f64>) -> bool {
    WORLD.with_borrow_mut(|world| {
        DATA.with_borrow(|data| {
            if world.joints.len() > 16
                || world.hydraulics.len() > 42
                || joint_count != world.joints.len()
                || sample_time.is_some_and(|time| time != world.time())
                || data.len()
                    != 14 * world.joints.len()
                        + (1 + usize::from(sample_time.is_some())) * world.hydraulics.len()
            {
                return false;
            }
            let (pairs, tail) = data.split_at(14 * world.joints.len());
            let (lengths, commands) = tail.split_at(world.hydraulics.len());
            let markers = crate::physics::HydraulicMarkers {
                joints: pairs
                    .as_chunks::<14>()
                    .0
                    .iter()
                    .map(|r| [marker_pose(&r[..7]), marker_pose(&r[7..])])
                    .collect(),
                lengths: lengths.to_vec(),
            };
            if sample_time.is_some() {
                world
                    .step_commanded_hydraulics(dt, &markers, commands)
                    .is_ok()
            } else {
                world.step_marker_hydraulics(dt, &markers).is_ok()
            }
        })
    })
}

/// Body indices, scalar force, stroke, speed, then both world-space
/// points, forces and torques about the respective centers of mass.
#[no_mangle]
pub extern "C" fn hydraulic_wrench(id: usize) -> usize {
    let Some(w) = WORLD.with_borrow(|world| world.hydraulic_wrench(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            w.body_a as f64,
            w.body_b as f64,
            w.axial_force,
            w.stroke,
            w.speed,
        ]);
        for v in [
            w.point_a, w.point_b, w.force_a, w.force_b, w.torque_a, w.torque_b,
        ] {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}
