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

use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::tdpf::{
    ExcitationInterpolation, ExcitationMethod, Partition, RadiationMethod, SeaState,
};
use crate::tdpf::constraints::{FloatingLink, LockKind, MAX_LINKS};
use crate::tdpf::floating::{FloatingBody, FloatingSystem};
use crate::tdpf::hydro::{BodyState, HydroModel, HydroOptions, MAX_BODIES};
use crate::tdpf::waves::MAX_ETA_SAMPLES;

/// Largest number of sea state partitions passed to `tdpf_hydro_init`.
const MAX_PARTITIONS: usize = 64;
/// Values before the partitions in `tdpf_hydro_init`.
const HYDRO_HEAD: usize = 34;

thread_local! {
    pub(super) static HYDRO: RefCell<Option<HydroModel>> = const { RefCell::new(None) };
    pub(super) static FLOATING: RefCell<Option<FloatingSystem>> = const { RefCell::new(None) };
}

fn code(value: f64, names: &[&'static str]) -> Option<&'static str> {
    names.get(super::geometry::index(value)?).copied()
}

/// The options of `tdpf_hydro_init`: sea state kind (0 none, 1 regular, 2 irregular),
/// depth, g, amplitude, omega, direction (deg), phase, n_omega, n_theta, omega_min,
/// omega_max, seed, partition count P, record length E; radiation truncation, smoothing
/// (0 none, 1 sg, 2 moving_average), window, taper (0 or 1), start, end and final
/// amplitude; excitation method (0 auto, 1 IRF, 2 frequency domain), interpolation (0
/// Cartesian, 1 polar), ramp, excitation truncation, gravity x, y, z, compiled quirks (0
/// or 1), radiation method (0 RIRF convolution, 1 state space), state-space max order, R²
/// threshold, largest Hankel size and R² samples; then P × (spectrum
/// (0 jonswap, 1 pierson_moskowitz), Hs, Tp, gamma, spreading (0 none, 1 cos2s), mean
/// direction (deg), s) and E × (time, elevation).
fn hydro_options(data: &[f64]) -> Option<HydroOptions> {
    let head = data.get(..HYDRO_HEAD)?;
    let count = |v: f64, max: usize| super::geometry::index(v).filter(|&n| n <= max);
    let partitions = count(head[12], MAX_PARTITIONS)?;
    let record = count(head[13], MAX_ETA_SAMPLES)?;
    let int = |v: f64| (v.fract() == 0. && v.abs() <= f64::from(i32::MAX)).then_some(v as i32);
    if data.len() != HYDRO_HEAD + 7 * partitions + 2 * record {
        return None;
    }
    let mut sea = SeaState {
        kind: code(head[0], &["none", "regular", "irregular"])?.into(),
        depth: head[1],
        g: head[2],
        amplitude: head[3],
        omega: head[4],
        direction_deg: head[5],
        phase_rad: head[6],
        n_omega: int(head[7])?,
        n_theta: int(head[8])?,
        omega_min: head[9],
        omega_max: head[10],
        seed: int(head[11])?,
        ..SeaState::default()
    };
    let mut o = HydroOptions::default();
    o.radiation.truncation_time = head[14];
    o.radiation.smoothing_type = code(head[15], &["none", "sg", "moving_average"])?.into();
    o.radiation.smoothing_window = int(head[16])?;
    o.radiation.taper_enabled = code(head[17], &["off", "on"])? == "on";
    o.radiation.taper_start_fraction = head[18];
    o.radiation.taper_end_fraction = head[19];
    o.radiation.taper_final_amplitude = head[20];
    o.excitation_method = [
        ExcitationMethod::Auto,
        ExcitationMethod::IrfConvolution,
        ExcitationMethod::FrequencyDomain,
    ][super::geometry::index(head[21]).filter(|&i| i < 3)?];
    o.excitation_interpolation = [
        ExcitationInterpolation::Cartesian,
        ExcitationInterpolation::Polar,
    ][super::geometry::index(head[22]).filter(|&i| i < 2)?];
    o.ramp_duration = head[23];
    o.excitation_truncation_time = head[24];
    o.gravity = Vec3::new(head[25], head[26], head[27]);
    o.compiled_quirks = code(head[28], &["off", "on"])? == "on";
    o.radiation.method = [
        RadiationMethod::RirfConvolution,
        RadiationMethod::StateSpace,
    ][super::geometry::index(head[29]).filter(|&i| i < 2)?];
    o.radiation.max_order = int(head[30])?;
    o.radiation.r2_threshold = head[31];
    o.radiation.max_hankel_size = int(head[32])?;
    o.radiation.r2_num_samples = int(head[33])?;
    let rest = &data[HYDRO_HEAD..];
    for p in rest[..7 * partitions].as_chunks::<7>().0 {
        sea.partitions.push(Partition {
            spectrum: code(p[0], &["jonswap", "pierson_moskowitz"])?.into(),
            hs: p[1],
            tp: p[2],
            gamma: p[3],
            spreading: code(p[4], &["none", "cos2s"])?.into(),
            mean_direction_deg: p[5],
            s: p[6],
        });
    }
    if record > 0 {
        sea.eta_file_path = "eta".into();
        o.eta_record = Some(rest[7 * partitions..].as_chunks::<2>().0.to_vec());
    }
    o.sea_state = sea;
    Some(o)
}

/// Input: a BEMIO file and the options of [hydro_options]. Builds the hydrodynamic model
/// of `ChFsiFluidSystemTDPF` for `bodies` bodies and drops a floating system. Returns the
/// number of wave components (0 in still water), or -1.
#[no_mangle]
pub extern "C" fn tdpf_hydro_init(bodies: usize) -> i32 {
    if bodies == 0 || bodies > MAX_BODIES {
        return -1;
    }
    let Some(options) = DATA.with_borrow(|d| hydro_options(d)) else {
        return -1;
    };
    let model = INPUT.with_borrow(|bytes| {
        let data = BemioData::read(bytes, bodies).ok()?;
        HydroModel::new(&data, bodies, &options).ok()
    });
    let Some(model) = model else { return -1 };
    let Ok(n) = i32::try_from(model.wave().components.len()) else {
        return -1;
    };
    HYDRO.with(|slot| slot.replace(Some(model)));
    FLOATING.with(|slot| slot.replace(None));
    n
}

fn read_state(s: &[f64]) -> BodyState {
    BodyState {
        position: Vec3::new(s[0], s[1], s[2]),
        rotation: Quat::new(s[3], s[4], s[5], s[6]),
        velocity: Vec3::new(s[7], s[8], s[9]),
        angular_velocity: Vec3::new(s[10], s[11], s[12]),
    }
}

/// Queries of the model of `tdpf_hydro_init`. Action 0: loads at time `argument` for the
/// 13 values per body of the input (position, quaternion, velocity, angular velocity in
/// the absolute frame), 6 per body out. 1: added mass blocks (36 per body). 2: wave
/// elevation, velocity and acceleration at the input (x, y, z) and time `argument`. 3:
/// reset. 4: equilibrium (center of gravity) per body. 5: wave components (omega, k,
/// direction, amplitude, phase each). 6: the number of fitted state-space pairs, then
/// force DOF, velocity DOF, R² and mode count of each. 7: the co-simulation step `argument`
/// (s) of the first state-space evaluation after a reset (`HydroModel::set_step`). Returns the
/// output length, or 0.
#[no_mangle]
pub extern "C" fn tdpf_hydro_query(action: u32, argument: f64) -> usize {
    HYDRO.with_borrow_mut(|slot| {
        let Some(m) = slot.as_mut() else { return 0 };
        DATA.with_borrow_mut(|data| {
            let mut out = Vec::new();
            match action {
                0 => {
                    if data.len() != 13 * m.bodies() {
                        return 0;
                    }
                    let states: Vec<BodyState> = data
                        .as_chunks::<13>()
                        .0
                        .iter()
                        .map(|s| read_state(s))
                        .collect();
                    let Some(loads) = m.evaluate(&states, argument) else {
                        return 0;
                    };
                    for f in loads {
                        out.extend([
                            f.force.x, f.force.y, f.force.z, f.torque.x, f.torque.y, f.torque.z,
                        ]);
                    }
                }
                1 => (0..m.bodies())
                    .for_each(|b| out.extend(m.added_mass(b).into_iter().flatten().flatten())),
                2 => {
                    let &[x, y, z] = data.as_slice() else {
                        return 0;
                    };
                    let p = Vec3::new(x, y, z);
                    if !p.is_finite() || !argument.is_finite() {
                        return 0;
                    }
                    let (v, a) = (
                        m.wave().velocity(p, argument),
                        m.wave().acceleration(p, argument),
                    );
                    out.extend([
                        m.wave().elevation(p, argument),
                        v.x,
                        v.y,
                        v.z,
                        a.x,
                        a.y,
                        a.z,
                    ]);
                }
                3 => {
                    m.reset();
                    out.push(0.);
                }
                4 => (0..m.bodies())
                    .filter_map(|b| m.equilibrium(b))
                    .for_each(|c| out.extend([c.x, c.y, c.z])),
                5 => m
                    .wave()
                    .components
                    .iter()
                    .for_each(|c| out.extend([c.omega, c.k, c.direction, c.amplitude, c.phase])),
                6 => {
                    let pairs = m.state_space().map(|s| s.pairs.as_slice()).unwrap_or(&[]);
                    out.push(pairs.len() as f64);
                    for p in pairs {
                        out.extend([p.i as f64, p.j as f64, p.r2, p.modes.len() as f64]);
                    }
                }
                7 => {
                    if !m.set_step(argument) {
                        return 0;
                    }
                    out.push(argument);
                }
                _ => return 0,
            }
            *data = out;
            data.len()
        })
    })
}

/// Largest kernel length of [tdpf_fit_kernel] (samples).
const MAX_FIT_SAMPLES: usize = 100_000;
/// Largest number of evaluation times of [tdpf_fit_kernel].
const MAX_FIT_TIMES: usize = 1000;

/// Input: the `samples` values of one radiation kernel (spacing `dt` s), then up to
/// [MAX_FIT_TIMES] times (s). `RadiationStateSpaceFitter::FitKernel` with `max_order` (at
/// most `MAX_ORDER`), `max_hankel` and `r2_samples`, within `MAX_KERNEL_FIT_WORK`. Output:
/// order, R², then the fitted kernel `C exp(A t) B` at each time. Returns the output length,
/// 2 (order 0, R² 0) when no order fits, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn tdpf_fit_kernel(
    samples: usize,
    dt: f64,
    max_order: usize,
    max_hankel: usize,
    r2_samples: usize,
) -> usize {
    use crate::tdpf::state_space::{fit_kernel, fit_work, MAX_KERNEL_FIT_WORK, MAX_ORDER};
    DATA.with_borrow_mut(|data| {
        if !(1..=MAX_FIT_SAMPLES).contains(&samples)
            || data.len() < samples
            || data.len() - samples > MAX_FIT_TIMES
            || max_order == 0
            || max_order > MAX_ORDER as usize
            || max_hankel == 0
            || r2_samples == 0
            || !(dt > 0. && dt.is_finite())
            || data.iter().any(|v| !v.is_finite())
            || fit_work(samples, max_order, max_hankel, r2_samples) > MAX_KERNEL_FIT_WORK
        {
            return 0;
        }
        let (kernel, times) = data.split_at(samples);
        let mut out = vec![0., 0.];
        if let Some(fit) = fit_kernel(kernel, dt, max_order, max_hankel, r2_samples) {
            out = vec![fit.order as f64, fit.r2];
            for &t in times {
                out.push(fit.kernel(t).unwrap_or(f64::NAN));
            }
        }
        *data = out;
        data.len()
    })
}

/// Input: per body of the model of `tdpf_hydro_init` the mass, 9 inertia values (row
/// major), position, quaternion, velocity and angular velocity in body axes (23 values),
/// then gravity and `refs` reference points (0 or one per body, body axes). Moves the
/// model into a floating system. Returns false (model kept) on invalid input.
#[no_mangle]
pub extern "C" fn tdpf_floating_init(refs: usize) -> bool {
    let Some(n) = HYDRO.with_borrow(|m| m.as_ref().map(HydroModel::bodies)) else {
        return false;
    };
    if refs != 0 && refs != n {
        return false;
    }
    let parsed = DATA.with_borrow(|d| {
        if d.len() != 23 * n + 3 + 3 * refs {
            return None;
        }
        let bodies: Vec<FloatingBody> = d[..23 * n]
            .as_chunks::<23>()
            .0
            .iter()
            .map(|b| FloatingBody {
                mass: b[0],
                inertia: [[b[1], b[2], b[3]], [b[4], b[5], b[6]], [b[7], b[8], b[9]]],
                position: Vec3::new(b[10], b[11], b[12]),
                rotation: Quat::new(b[13], b[14], b[15], b[16]),
                velocity: Vec3::new(b[17], b[18], b[19]),
                angular_velocity: Vec3::new(b[20], b[21], b[22]),
            })
            .collect();
        let g = Vec3::new(d[23 * n], d[23 * n + 1], d[23 * n + 2]);
        let points: Vec<Vec3> = d[23 * n + 3..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        Some((bodies, g, points))
    });
    let Some((bodies, g, points)) = parsed else {
        return false;
    };
    let Some(model) = HYDRO.with_borrow(|m| m.clone()) else {
        return false;
    };
    let Ok(system) = FloatingSystem::new(model, bodies, g, &points) else {
        return false;
    };
    HYDRO.with(|slot| slot.replace(None));
    FLOATING.with(|slot| slot.replace(Some(system)));
    true
}

/// Values per link of `tdpf_floating_links`.
const LINK_VALUES: usize = 17;

/// Input: `count` links (at most [MAX_LINKS]) of 17 values each: kind (0 `ChLinkLockLock`, 1
/// `ChLinkLockRevolute`, 2 `ChLinkLockPrismatic`, 3 `ChLinkTSDA`, 4 spherical, 5 cylindrical,
/// 6 point-line, 7 point-plane, 8 universal), body 1 and body 2 (index
/// in the floating system, -1 for the fixed ground), then for a lock frame 1 and frame 2
/// (position, quaternion), for a spring point 1, point 2, stiffness, damping and six zeros
/// (absolute, at the current poses). Sets the links of the floating system of
/// `tdpf_floating_init` before its first step with the clamp `recovery` (m/s) of `C / h`.
/// Returns false (links kept) on invalid input.
#[no_mangle]
pub extern "C" fn tdpf_floating_links(count: usize, recovery: f64) -> bool {
    if count > MAX_LINKS {
        return false;
    }
    let links = DATA.with_borrow(|d| {
        if d.len() != LINK_VALUES * count {
            return None;
        }
        let body = |v: f64| -> Option<Option<usize>> {
            if v == -1. {
                Some(None)
            } else {
                super::geometry::index(v).map(Some)
            }
        };
        let v3 = |s: &[f64]| Vec3::new(s[0], s[1], s[2]);
        let frame = |s: &[f64]| Frame {
            position: v3(s),
            rotation: Quat::new(s[3], s[4], s[5], s[6]),
        };
        d.as_chunks::<LINK_VALUES>()
            .0
            .iter()
            .map(|r| {
                let (body1, body2) = (body(r[1])?, body(r[2])?);
                let kind = match super::geometry::index(r[0])? {
                    0 => LockKind::Lock,
                    1 => LockKind::Revolute,
                    2 => LockKind::Prismatic,
                    4 => LockKind::Spherical,
                    5 => LockKind::Cylindrical,
                    6 => LockKind::PointLine,
                    7 => LockKind::PointPlane,
                    8 => {
                        return Some(FloatingLink::Universal {
                            body1,
                            body2,
                            frame1: frame(&r[3..10]),
                            frame2: frame(&r[10..17]),
                        })
                    }
                    3 => {
                        return r[11..]
                            .iter()
                            .all(|&v| v == 0.)
                            .then_some(FloatingLink::Spring {
                                body1,
                                body2,
                                point1: v3(&r[3..6]),
                                point2: v3(&r[6..9]),
                                stiffness: r[9],
                                damping: r[10],
                            })
                    }
                    _ => return None,
                };
                Some(FloatingLink::Lock {
                    kind,
                    body1,
                    body2,
                    frame1: frame(&r[3..10]),
                    frame2: frame(&r[10..17]),
                })
            })
            .collect::<Option<Vec<_>>>()
    });
    let Some(links) = links else { return false };
    FLOATING.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.set_links(&links, recovery).is_ok())
    })
}

/// Input: per hydrodynamic body its 6 × 6N added-mass block (N excludes dry bodies),
/// row-major. `ChFsiSystemTDPF::SetBodyAddedMassBlocks`: replaces the added mass, unshifted.
/// Returns false (added mass kept) on invalid input.
#[no_mangle]
pub extern "C" fn tdpf_floating_added_mass() -> bool {
    FLOATING.with_borrow_mut(|slot| {
        let Some(sys) = slot.as_mut() else {
            return false;
        };
        let n = sys.model().bodies();
        DATA.with_borrow(|d| {
            d.len() == 36 * n * n && {
                let blocks: Vec<Vec<f64>> = d.chunks_exact(36 * n).map(<[f64]>::to_vec).collect();
                sys.set_added_mass_blocks(&blocks).is_ok()
            }
        })
    })
}

/// Set a YAML motor command. INPUT contains the UTF-8 controller name.
#[no_mangle]
pub extern "C" fn tdpf_floating_set_actuation(value: f64) -> bool {
    INPUT.with_borrow(|bytes| {
        let Ok(name) = std::str::from_utf8(bytes) else {
            return false;
        };
        FLOATING.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|s| s.set_actuation(name, value).is_some())
        })
    })
}

/// Set a YAML force or torque command. INPUT contains the UTF-8 controller name.
#[no_mangle]
pub extern "C" fn tdpf_floating_set_load(x: f64, y: f64, z: f64) -> bool {
    INPUT.with_borrow(|bytes| {
        let Ok(name) = std::str::from_utf8(bytes) else {
            return false;
        };
        FLOATING.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|s| s.set_load(name, Vec3::new(x, y, z)).is_some())
        })
    })
}

/// Floating system of `tdpf_floating_init`. Action 0: state (time, then 13 values per
/// body: position, quaternion, velocity, angular velocity in body axes). 1: reset, then
/// the state. 2: one step of length `argument`: the state after it and 6 load values per
/// body. 3: mass matrix (6N × 6N). Returns the output length, or 0.
#[no_mangle]
pub extern "C" fn tdpf_floating_query(action: u32, argument: f64) -> usize {
    FLOATING.with_borrow_mut(|slot| {
        let Some(sys) = slot.as_mut() else { return 0 };
        let mut loads = Vec::new();
        match action {
            0 => {}
            1 => sys.reset(),
            2 => match sys.step(argument) {
                Some(l) => loads = l,
                None => return 0,
            },
            3 => {
                let m = sys.mass_matrix();
                let len = m.len();
                DATA.with(|d| d.replace(m));
                return len;
            }
            _ => return 0,
        }
        let mut out = vec![sys.time()];
        for b in sys.bodies() {
            let (p, q, v, w) = (b.position, b.rotation, b.velocity, b.angular_velocity);
            out.extend([
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]);
        }
        for f in loads {
            out.extend([
                f.force.x, f.force.y, f.force.z, f.torque.x, f.torque.y, f.torque.z,
            ]);
        }
        DATA.with(|d| d.replace(out));
        DATA.with_borrow(Vec::len)
    })
}
