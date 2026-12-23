//! Wasm exports of the granular terrain node of the vehicle co-simulation
//! (`ChVehicleCosimTerrainNodeGranularOMP`, [GranularOmpTerrain]): one bed per
//! instance, built from a specification text, settled and stepped, with its
//! bodies, contact count, kinetic energy and the contact load of any body
//! read back through the DATA buffer (`output_buffer`).
use super::geometry::{DATA, INPUT};
use crate::vehicle_cosim::{GranularOmpTerrain, Terrain};
use std::cell::RefCell;

thread_local! {
    static BED: RefCell<Option<GranularOmpTerrain>> = const { RefCell::new(None) };
}

fn publish(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend_from_slice(values);
        d.len()
    })
}

/// Build a bed from the GRANULAR_OMP specification text in INPUT (at most
/// 64 KiB), with terrain step `step_size` (s) and settling time
/// `settling_time` (s); `compiled_quirks` reproduces the compiled reader.
/// The bed is constructed at once (at most 16,000 particles). False, with
/// the previous bed kept, for an invalid text or value.
#[no_mangle]
pub extern "C" fn granular_omp_open(
    step_size: f64,
    settling_time: f64,
    compiled_quirks: bool,
) -> bool {
    let Some(mut bed) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        GranularOmpTerrain::from_json(text, compiled_quirks).ok()
    }) else {
        return false;
    };
    bed.step_size = step_size;
    bed.settling_time = settling_time;
    if bed.construct().is_err() {
        return false;
    }
    BED.with(|s| s.replace(Some(bed)));
    true
}

/// `Settle`: the number of steps taken, or -1 with the bed unchanged (no
/// bed, more than 2^20 steps, a failed step).
#[no_mangle]
pub extern "C" fn granular_omp_settle() -> i32 {
    BED.with_borrow_mut(|b| match b.as_mut().map(GranularOmpTerrain::settle) {
        Some(Ok(s)) => i32::try_from(s.steps).unwrap_or(-1),
        _ => -1,
    })
}

/// Advance the bed by `step` s in terrain steps (at most 2^20). False, with
/// the bed of the last completed terrain step, on failure.
#[no_mangle]
pub extern "C" fn granular_omp_advance(step: f64) -> bool {
    BED.with_borrow_mut(|b| b.as_mut().is_some_and(|b| b.advance(step).is_ok()))
}

/// Number of bodies (container, particles, proxies), or 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_omp_bodies() -> usize {
    BED.with_borrow(|b| {
        b.as_ref()
            .and_then(|b| b.system())
            .map_or(0, |s| s.bodies.len())
    })
}

/// Into DATA: time (s), number of particles, contacts of the last step,
/// kinetic energy (J), highest particle center (m), initial height (m),
/// packing density and depth (m). Returns the count (8), or 0 without a bed.
#[no_mangle]
pub extern "C" fn granular_omp_summary() -> usize {
    BED.with_borrow(|b| {
        let Some(b) = b.as_ref() else { return 0 };
        let (Some(sys), Some(ke), Some(z), Some((eta, depth))) = (
            b.system(),
            b.kinetic_energy(),
            b.current_height(),
            b.packing_density(),
        ) else {
            return 0;
        };
        publish(&[
            sys.time(),
            b.num_particles() as f64,
            sys.num_contacts() as f64,
            ke,
            z,
            b.init_height(),
            eta,
            depth,
        ])
    })
}

/// Into DATA, body `i`: tag, position (m), rotation (w, x, y, z), velocity
/// (m/s), angular velocity in the body frame (rad/s), then the contact force
/// (N, absolute frame) and torque (N m, body frame) of the last step.
/// Returns the count (20), or 0 for no such body.
#[no_mangle]
pub extern "C" fn granular_omp_body(i: usize) -> usize {
    BED.with_borrow(|b| {
        let Some(sys) = b.as_ref().and_then(|b| b.system()) else {
            return 0;
        };
        let Some(body) = sys.bodies.get(i) else {
            return 0;
        };
        let (p, q, v, w) = (
            body.position,
            body.rotation,
            body.velocity,
            body.angular_velocity_local(),
        );
        let (f, t) = sys.contact_load(i);
        publish(&[
            f64::from(body.tag),
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            f.x,
            f.y,
            f.z,
            t.x,
            t.y,
            t.z,
        ])
    })
}
