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
