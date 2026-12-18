//! The input holds 22 configuration values, eight state and step inputs,
//! and four external load parameters. Queries are stateless.
use super::geometry::{DATA, INPUT};
use crate::hydraulic::{Actuator, Cylinder, Load, State, Throttle, Valve};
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
    let state = State {
        spool: p[22],
        pressure: [p[23], p[24], p[25]],
    };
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
