//! ChPreciceAdapter with the in-memory partner and the recording probe of
//! src/tests/rust/precice-adapter.sh.
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::precice::{Adapter, Probe, ProbeOptions, Script, ScriptedPartner, Trace};
use std::cell::RefCell;
use std::rc::Rc;

/// Most coupling passes and FSI bodies of one call; the largest run stays
/// well below 96 MiB of Wasm memory (checked by precice_adapter.mjs).
const MAX_PASSES: f64 = 2000.;
const MAX_BODIES: usize = 4;
const MAX_TEXT: usize = 1 << 20;

/// Input text: preCICE XML, NUL, adapter YAML (empty to configure the probe
/// interfaces), NUL, participant name. Flags: 1 WINDOW_END, 2 configure
/// interfaces, 4 solver gravity, 8 frame acceleration y0 + slope t along
/// (dx, dy, dz), 16 compiled quirks, 32 initial data. The result holds
/// rows prefixed by their length; a rejected configuration or run ends with
/// the row [99, error code]. Returns the number of values, 0 for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn precice_trace(
    window: f64,
    end: f64,
    iterations: u32,
    step: f64,
    bodies: u32,
    flags: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    y0: f64,
    slope: f64,
) -> usize {
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, participant] = parts[..] else {
        return 0;
    };
    let iterations = iterations as usize;
    let bodies = bodies as usize;
    let passes = (end / window).ceil() * iterations as f64 * (window / step.min(window)).ceil();
    if flags >= 64
        || passes.is_nan()
        || passes > MAX_PASSES
        || bodies > MAX_BODIES
        || ![dx, dy, dz, y0, slope].iter().all(|v| v.is_finite())
    {
        return 0;
    }
    let script = Script::reference(window, end, iterations, flags & 32 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let options = ProbeOptions {
        participant: participant.to_owned(),
        interfaces: flags & 2 != 0,
        gravity: flags & 4 != 0,
        step,
        bodies,
        window_end: flags & 1 != 0,
    };
    let mut probe = Probe::new(options, trace.clone());
    let result = (|| {
        let mut adapter = Adapter::new(xml, "")?;
        if yaml.is_empty() {
            probe.configure(&mut adapter)?;
        } else {
            adapter.read_configuration_yaml(yaml)?;
        }
        adapter.set_compiled_quirks(flags & 16 != 0);
        if flags & 8 != 0 {
            adapter.set_frame_acceleration(
                Vec3::new(dx, dy, dz),
                Box::new(move |t: f64| y0 + slope * t),
            )?;
        }
        adapter.initialize(partner, &mut probe)?;
        adapter.run(&mut probe, MAX_PASSES as usize)?;
        adapter.finalize(&mut probe)
    })();
    let mut out = Vec::new();
    for row in trace.borrow().iter() {
        out.push(row.len() as f64);
        out.extend_from_slice(row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// Most coupling bodies and points of [precice_mbs_trace], most coupling
/// meshes and data blocks of its YAML, and most values of its trace: passes
/// times (blocks (4 + 3 vertices) + 16 bodies + 8), with the larger of the
/// body and point counts as vertices, bounds the trace. With the data blocks
/// and the copy of the result the largest run stays below 96 MiB.
const MAX_MBS_BODIES: usize = 16;
const MAX_MBS_POINTS: usize = 4096;
const MAX_MBS_MESHES: usize = 8;
const MAX_MBS_BLOCKS: usize = 64;
const MAX_MBS_VALUES: f64 = 3e6;

/// One body of [precice_mbs_trace]: mass (kg), principal inertia (kg m²),
/// COM frame in the reference frame and reference frame in the world (each
/// a position, a rotation axis and an angle in rad), COM velocity and
/// angular velocity in world axes, then the coupling points.
fn mbs_body(words: &mut impl Iterator<Item = f64>) -> Option<(crate::physics::Body, Vec<Vec3>)> {
    use crate::math::{Frame, Quat};
    let mut n = [0.; 25];
    for x in n.iter_mut() {
        *x = words.next()?;
    }
    let v = |i: usize| Vec3::new(n[i], n[i + 1], n[i + 2]);
    let frame = |i: usize| -> Option<Frame> {
        let (axis, angle) = (v(i + 3), n[i + 6]);
        let length = axis.norm();
        (length.is_normal() && angle.is_finite())
            .then(|| Frame::new(v(i), Quat::from_axis_angle(axis * (1. / length), angle)))
    };
    let (mass, inertia, velocity, angular) = (n[0], v(1), v(18), v(21));
    let count = n[24];
    if !(0. ..=MAX_MBS_POINTS as f64).contains(&count) || count.fract() != 0. {
        return None;
    }
    let mut points = Vec::with_capacity(count as usize);
    for _ in 0..count as usize {
        points.push(Vec3::new(words.next()?, words.next()?, words.next()?));
    }
    if !(inertia.x > 0. && inertia.y > 0. && inertia.z > 0. && inertia.is_finite())
        || !velocity.is_finite()
        || !angular.is_finite()
    {
        return None;
    }
    let mut body = crate::physics::Body::new(mass, Vec3::ZERO).ok()?;
    body.inertia = inertia;
    body.set_com_to_reference(frame(4)?).ok()?;
    body.set_reference_to_world(frame(11)?).ok()?;
    body.velocity = velocity;
    body.angular_velocity = angular;
    Some((body, points))
}

/// ChPreciceAdapterMbs with the scripted partner of precice-mbs.sh. Input
/// text: preCICE XML, NUL, adapter YAML, NUL, then whitespace-separated
/// numbers: the body count and each body as [mbs_body] reads it, with the
/// point count before the points. Flags: 1 frame acceleration y0 + slope t
/// along (dx, dy, dz), 2 compiled quirks, 4 initial data. Gravity in m/s²,
/// times in s. Rows as in [precice_trace], with the before-step (2) and
/// after-step (5) rows of the generator. Returns the number of values, 0
/// for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn precice_mbs_trace(
    window: f64,
    end: f64,
    iterations: u32,
    step: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    flags: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    y0: f64,
    slope: f64,
) -> usize {
    use crate::physics::System;
    use crate::precice::Mbs;
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, numbers] = parts[..] else {
        return 0;
    };
    let passes = (end / window).ceil() * iterations as f64 * (window / step.min(window)).ceil();
    let gravity = Vec3::new(gx, gy, gz);
    if flags >= 8
        || passes.is_nan()
        || passes > MAX_PASSES
        || !gravity.is_finite()
        || ![dx, dy, dz, y0, slope].iter().all(|v| v.is_finite())
    {
        return 0;
    }
    let mut words = numbers
        .split_whitespace()
        .map(|w| w.parse::<f64>().unwrap_or(f64::NAN));
    let count = words.next().unwrap_or(f64::NAN);
    if !(0. ..=MAX_MBS_BODIES as f64).contains(&count) || count.fract() != 0. {
        return 0;
    }
    let mut system = System::new(gravity);
    let mut points = Vec::new();
    let mut total = 0;
    for _ in 0..count as usize {
        let Some((body, p)) = mbs_body(&mut words) else {
            return 0;
        };
        total += p.len();
        if total > MAX_MBS_POINTS {
            return 0;
        }
        system.add_body(body);
        points.push(p);
    }
    if words.next().is_some() {
        return 0;
    }
    let script = Script::reference(window, end, iterations as usize, flags & 4 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let Ok(mut mbs) = Mbs::new(system, step) else {
        return 0;
    };
    let Ok(mut adapter) = Adapter::<ScriptedPartner>::new(xml, "model_MBS") else {
        return 0;
    };
    if adapter.read_configuration_yaml(yaml).is_err() {
        return 0;
    }
    let meshes = adapter.mesh_names();
    let blocks: usize = meshes
        .iter()
        .map(|m| adapter.read_names(m).len() + adapter.write_names(m).len())
        .sum();
    let vertices = total.max(points.len()) as f64;
    let values = passes * (blocks as f64 * (4. + 3. * vertices) + 16. * points.len() as f64 + 8.);
    if meshes.len() > MAX_MBS_MESHES || blocks > MAX_MBS_BLOCKS || values > MAX_MBS_VALUES {
        return 0;
    }
    mbs.set_compiled_quirks(flags & 2 != 0);
    let push = |v: &mut Vec<f64>, a: Vec3| v.extend([a.x, a.y, a.z]);
    let ids: Vec<usize> = (0..points.len()).collect();
    let t = trace.clone();
    mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
        let mut v = vec![2., time];
        for b in s.bodies() {
            let a = b.accumulator(0).unwrap_or_default();
            push(&mut v, a.force);
            push(&mut v, a.torque);
        }
        t.borrow_mut().push(v);
    })));
    let t = trace.clone();
    mbs.set_after_step(Some(Box::new(move |s: &mut System, time, step| {
        let mut v = vec![5., time, step];
        for b in s.bodies() {
            let r = b.reference_moving_frame().frame;
            push(&mut v, r.position);
            v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
            push(&mut v, b.velocity);
            push(&mut v, b.angular_velocity);
        }
        t.borrow_mut().push(v);
    })));
    let result = (|| {
        adapter.set_compiled_quirks(flags & 2 != 0);
        for (body, p) in ids.iter().zip(&points) {
            mbs.add_coupling_body(*body, p)?;
        }
        if flags & 1 != 0 {
            adapter.set_frame_acceleration(
                Vec3::new(dx, dy, dz),
                Box::new(move |t: f64| y0 + slope * t),
            )?;
        }
        adapter.initialize(partner, &mut mbs)?;
        adapter.run(&mut mbs, MAX_PASSES as usize)?;
        adapter.finalize(&mut mbs)
    })();
    let mut out = Vec::new();
    for row in trace.borrow_mut().drain(..) {
        out.push(row.len() as f64);
        out.extend_from_slice(&row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// Most coupling passes of [precice_tdpf_trace]. Its trace holds at most
/// passes times (blocks (4 + 3 bodies) + 36 bodies + 8) values, bounded by
/// the budget of [precice_mbs_trace].
const MAX_TDPF_PASSES: f64 = 2000.;

/// ChPreciceAdapterTdpf on the hydrodynamic model of `tdpf_hydro_init`,
/// with the scripted partner of precice-tdpf.sh. Input text: preCICE XML,
/// NUL, adapter YAML, NUL, then the initial reference frame of each body
/// (position in m, rotation axis and angle in rad), whitespace-separated.
/// Flags: 1 initial data. Rows as in [precice_trace].
/// Returns the number of values, 0 for invalid input or without a model.
#[no_mangle]
pub extern "C" fn precice_tdpf_trace(window: f64, end: f64, iterations: u32, flags: u32) -> usize {
    use crate::math::{Frame, Quat};
    use crate::precice::Tdpf;
    let Some(model) = super::tdpf::HYDRO.with_borrow(|m| m.clone()) else {
        return 0;
    };
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, numbers] = parts[..] else {
        return 0;
    };
    let passes = (end / window).ceil() * iterations as f64;
    if flags >= 2 || passes.is_nan() || passes > MAX_TDPF_PASSES {
        return 0;
    }
    let words: Vec<f64> = numbers
        .split_whitespace()
        .map(|w| w.parse::<f64>().unwrap_or(f64::NAN))
        .collect();
    if words.len() != 7 * model.bodies() {
        return 0;
    }
    let mut tdpf = Tdpf::new(model);
    for w in words.as_chunks::<7>().0 {
        let axis = Vec3::new(w[3], w[4], w[5]);
        let length = axis.norm();
        if !length.is_normal() || !w[6].is_finite() {
            return 0;
        }
        let rotation = Quat::from_axis_angle(axis * (1. / length), w[6]);
        if tdpf
            .add_coupling_body(Frame::new(Vec3::new(w[0], w[1], w[2]), rotation))
            .is_err()
        {
            return 0;
        }
    }
    let script = Script::reference(window, end, iterations as usize, flags & 1 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let Ok(mut adapter) = Adapter::<ScriptedPartner>::new(xml, "model_TDPF") else {
        return 0;
    };
    if adapter.read_configuration_yaml(yaml).is_err() {
        return 0;
    }
    let meshes = adapter.mesh_names();
    let blocks: usize = meshes
        .iter()
        .map(|m| adapter.read_names(m).len() + adapter.write_names(m).len())
        .sum();
    let bodies = tdpf.num_bodies() as f64;
    let values = passes * (blocks as f64 * (4. + 3. * bodies) + 36. * bodies + 8.);
    if meshes.len() > MAX_MBS_MESHES || blocks > MAX_MBS_BLOCKS || values > MAX_MBS_VALUES {
        return 0;
    }
    let result = (|| {
        adapter.initialize(partner, &mut tdpf)?;
        adapter.run(&mut tdpf, MAX_TDPF_PASSES as usize)?;
        adapter.finalize(&mut tdpf)
    })();
    let mut out = Vec::new();
    for row in trace.borrow_mut().drain(..) {
        out.push(row.len() as f64);
        out.extend_from_slice(&row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}
