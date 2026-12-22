//! A single guided body and a separate coupled RM3 heave model per Wasm instance.
use super::geometry::{DATA, INPUT};
use crate::tdpf::bemio::{Array, BemioData};
use crate::tdpf::{Heave, HeaveConfig, HeaveModel, HeaveState};
use std::cell::RefCell;

thread_local! {
    static BODY: RefCell<Option<Heave>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn heave_init(nw: usize, nk: usize) -> bool {
    let Some(body) = DATA.with_borrow(|data| {
        let &[mass, gravity, position, velocity, damping, amplitude, period, phase, ramp_duration] =
            data.get(..9)?
        else {
            return None;
        };
        let config = HeaveConfig {
            mass,
            gravity,
            position,
            velocity,
            damping,
            amplitude,
            period,
            phase,
            ramp_duration,
        };
        let model = if data.len() == 9 && nw == 0 && nk == 0 {
            HeaveModel::sphere_5m()
        } else {
            let &[reference_z, buoyancy, stiffness, added_mass] = data.get(9..13)? else {
                return None;
            };
            let split = 13usize.checked_add(nw.checked_mul(3)?)?;
            if data.len() != split.checked_add(nk.checked_mul(2)?)? {
                return None;
            }
            HeaveModel {
                reference_z,
                buoyancy,
                stiffness,
                added_mass,
                excitation: data[13..split].as_chunks::<3>().0.to_vec(),
                radiation: data[split..].as_chunks::<2>().0.to_vec(),
            }
        };
        Heave::new(model, config)
    }) else {
        return false;
    };
    BODY.with(|slot| slot.replace(Some(body)));
    true
}

fn push_array<const N: usize>(out: &mut Vec<f64>, a: &Array<N>) {
    out.extend(a.dims.iter().map(|&d| d as f64));
    out.extend(&a.values);
}

/// Input: a BEMIO file. Output: rho, g, water depth, the direction count and
/// directions, then per body the displaced volume, RIRF time step and, each preceded
/// by its length, cg, cb, RIRF time, frequencies and excitation IRF time; then the
/// arrays (dimensions, values): stiffness, added mass, RIRF, excitation magnitude,
/// excitation phase and excitation IRF. `compiled` reads a variable-length string
/// scalar as the compiled C++ does (0). Returns the output length, or -1.
#[no_mangle]
pub extern "C" fn bemio_read(bodies: usize, compiled: bool) -> i32 {
    let read = |bytes: &Vec<u8>| BemioData::read_with(bytes, bodies, compiled).ok();
    let Some(data) = INPUT.with_borrow(read) else {
        return -1;
    };
    let mut out = vec![
        data.rho,
        data.g,
        data.water_depth,
        data.wave_directions.len() as f64,
    ];
    out.extend(&data.wave_directions);
    for b in &data.bodies {
        out.extend([b.disp_vol, b.rirf_timestep]);
        for v in [
            &b.cg,
            &b.cb,
            &b.rirf_time,
            &b.frequencies,
            &b.excitation_irf_time,
        ] {
            out.push(v.len() as f64);
            out.extend(v);
        }
        push_array(&mut out, &b.lin_matrix);
        push_array(&mut out, &b.inf_added_mass);
        push_array(&mut out, &b.rirf);
        push_array(&mut out, &b.excitation_mag);
        push_array(&mut out, &b.excitation_phase);
        push_array(&mut out, &b.excitation_irf);
    }
    let Ok(len) = i32::try_from(out.len()) else {
        return -1;
    };
    DATA.with(|slot| slot.replace(out));
    len
}

/// Input: a BEMIO file with `bodies` bodies. Output: the heave model of `body` as
/// `heave_init` reads it after the nine configuration values: reference z, buoyancy,
/// stiffness, added mass, excitation rows, radiation rows; the row counts are the
/// last two values. Returns the output length, or -1.
#[no_mangle]
pub extern "C" fn bemio_heave_model(bodies: usize, body: usize) -> i32 {
    let model = INPUT
        .with_borrow(|bytes| HeaveModel::from_bemio(&BemioData::read(bytes, bodies).ok()?, body));
    let Some(m) = model else { return -1 };
    let mut out = vec![m.reference_z, m.buoyancy, m.stiffness, m.added_mass];
    out.extend(m.excitation.iter().flatten());
    out.extend(m.radiation.iter().flatten());
    out.extend([m.excitation.len() as f64, m.radiation.len() as f64]);
    let Ok(len) = i32::try_from(out.len()) else {
        return -1;
    };
    DATA.with(|slot| slot.replace(out));
    len
}

fn row(state: HeaveState) -> [f64; 3] {
    [state.time, state.position, state.velocity]
}

#[no_mangle]
pub extern "C" fn heave_query(action: u32, argument: f64) -> usize {
    BODY.with_borrow_mut(|slot| {
        let Some(body) = slot.as_mut() else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            match action {
                0 | 1 => {
                    if action == 1 {
                        body.reset();
                    }
                    out.extend(row(body.state()));
                }
                2 => {
                    let Some(step) = body.step(argument) else {
                        return 0;
                    };
                    out.extend(row(step.start));
                    out.extend(row(step.end));
                    out.extend([
                        step.elevation,
                        step.hydrostatic,
                        step.radiation,
                        step.excitation,
                        step.damping,
                        step.acceleration,
                    ]);
                }
                3 => {
                    let Some(transfer) = body.model().excitation_transfer(argument) else {
                        return 0;
                    };
                    out.extend(transfer);
                }
                4 => {
                    let Some(response) = body.regular_response(argument) else {
                        return 0;
                    };
                    out.extend([response.mean, response.amplitude, response.lag]);
                }
                _ => return 0,
            }
            out.len()
        })
    })
}

use crate::tdpf::rm3::{Rm3, Rm3Config, Rm3State};

thread_local! {
    static PAIR: RefCell<Option<Rm3>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn rm3_init(amplitude: f64, period: f64, phase: f64, damping: f64) -> bool {
    let Some(pair) = Rm3::new(Rm3Config {
        amplitude,
        period,
        phase,
        damping,
    }) else {
        return false;
    };
    PAIR.with(|slot| slot.replace(Some(pair)));
    true
}

fn pair_state(out: &mut Vec<f64>, s: Rm3State) {
    out.push(s.time);
    out.extend(s.position);
    out.extend(s.velocity);
    out.extend(s.acceleration);
    out.extend([s.bearing_force, s.stroke()]);
}

#[no_mangle]
pub extern "C" fn rm3_query(action: u32, dt: f64) -> usize {
    PAIR.with_borrow_mut(|slot| {
        let Some(pair) = slot.as_mut() else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            match action {
                0 | 1 => {
                    if action == 1 {
                        pair.reset();
                    }
                    pair_state(out, pair.state());
                }
                2 => {
                    let Some(step) = pair.step(dt) else {
                        return 0;
                    };
                    pair_state(out, step.start);
                    pair_state(out, step.end);
                    out.extend(step.hydrostatic);
                    out.extend(step.excitation);
                    out.extend(step.radiation);
                    out.extend(step.cross_radiation);
                    out.push(step.pto_force);
                }
                _ => return 0,
            }
            out.len()
        })
    })
}
