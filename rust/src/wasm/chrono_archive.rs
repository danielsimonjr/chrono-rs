//! Each Wasm instance owns a ChArchiveJSON model or checkpoint and an
//! independent, lazily constructed simulation starting at its saved time.
use super::geometry::{DATA, INPUT};
use crate::chrono_archive::{MotorKind, Simulation, SystemArchive};
use std::cell::RefCell;

struct Loaded {
    archive: SystemArchive,
    simulation: Option<Simulation>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

fn load(parse: fn(&str) -> Option<SystemArchive>) -> Option<usize> {
    let archive = INPUT.with_borrow(|bytes| {
        if bytes.len() > 4 * 1024 * 1024 {
            return None;
        }
        parse(std::str::from_utf8(bytes).ok()?)
    })?;
    let n = archive.body_ids().len();
    let m = archive.motor_count();
    let size = 2usize.checked_add(n)?.checked_add(m.checked_mul(4)?)?;
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.try_reserve_exact(size).ok()?;
        data.extend([n as f64, m as f64]);
        data.extend(archive.body_ids().iter().copied().map(f64::from));
        for i in 0..m {
            data.extend(archive.motor_ids(i)?.map(f64::from));
        }
        Some(())
    })?;
    LOADED.with(|slot| {
        slot.replace(Some(Loaded {
            archive,
            simulation: None,
        }))
    });
    Some(size)
}

/// Read UTF-8 from INPUT. Return body and motor counts, body IDs, then
/// (motor ID, body 1 ID, body 2 ID, function ID) per motor.
#[no_mangle]
pub extern "C" fn chrono_archive_read() -> usize {
    load(SystemArchive::parse).unwrap_or(0)
}

/// Load a running system with motor history. Output matches chrono_archive_read.
#[no_mangle]
pub extern "C" fn chrono_archive_read_checkpoint() -> usize {
    load(SystemArchive::from_checkpoint).unwrap_or(0)
}

/// Command kind by link index. Preserve the four-ID archive record layout.
#[no_mangle]
pub extern "C" fn chrono_archive_motor_kind(index: usize) -> i32 {
    match LOADED.with_borrow(|slot| slot.as_ref()?.archive.motor_kind(index)) {
        Some(MotorKind::Speed) => 0,
        Some(MotorKind::Angle) => 1,
        None => -1,
    }
}

fn write_json(json: Option<String>) -> usize {
    let Some(json) = json else { return 0 };
    let len = json.len();
    INPUT.with(|slot| slot.replace(json.into_bytes()));
    len
}

/// Serialize the loaded document, independently of the simulation clock.
#[no_mangle]
pub extern "C" fn chrono_archive_json() -> usize {
    write_json(LOADED.with_borrow(|slot| slot.as_ref()?.archive.to_json()))
}

/// Save the last accepted simulation state, requiring a successful step
/// since the most recent load, reset or edit.
#[no_mangle]
pub extern "C" fn chrono_archive_checkpoint_json() -> usize {
    write_json(LOADED.with_borrow(|slot| slot.as_ref()?.simulation.as_ref()?.checkpoint_json()))
}

#[no_mangle]
pub extern "C" fn chrono_archive_sample(id: u32, time: f64) -> usize {
    if !time.is_finite() {
        return 0;
    }
    let Some(sample) = LOADED.with_borrow(|slot| slot.as_ref()?.archive.sample(id, time)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(sample);
    });
    sample.len()
}

#[no_mangle]
pub extern "C" fn chrono_archive_set_constant(id: u32, value: f64) -> bool {
    LOADED.with_borrow_mut(|slot| {
        let Some(loaded) = slot else { return false };
        if !value.is_finite() || !loaded.archive.set_constant(id, value) {
            return false;
        }
        loaded.simulation = None;
        true
    })
}

#[no_mangle]
pub extern "C" fn chrono_archive_reset() -> bool {
    LOADED.with_borrow_mut(|slot| {
        let Some(loaded) = slot else { return false };
        loaded.simulation = None;
        true
    })
}

// Reserve the entire state before advancing time. Body rows are XYZ, WXYZ,
// world linear velocity, world angular velocity. Motor torques follow.
fn state(loaded: &mut Loaded, dt: Option<f64>, data: &mut Vec<f64>) -> Option<usize> {
    let n = loaded.archive.body_ids().len();
    let m = loaded.archive.motor_count();
    let size = 1usize.checked_add(n.checked_mul(13)?)?.checked_add(m)?;
    data.clear();
    data.try_reserve_exact(size).ok()?;
    if loaded.simulation.is_none() {
        loaded.simulation = Some(loaded.archive.simulation()?);
    }
    let sim = loaded.simulation.as_mut()?;
    if sim.bodies().len() != n {
        return None;
    }
    if let Some(dt) = dt {
        sim.step(dt)?;
    }
    data.push(sim.time());
    for body in sim.bodies() {
        let p = body.position;
        let q = body.orientation;
        let v = body.velocity;
        let w = body.angular_velocity;
        data.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    for i in 0..m {
        data.push(sim.torque(i)?);
    }
    Some(size)
}

fn run(dt: Option<f64>) -> usize {
    LOADED
        .with_borrow_mut(|slot| DATA.with_borrow_mut(|data| state(slot.as_mut()?, dt, data)))
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_state() -> usize {
    run(None)
}

#[no_mangle]
pub extern "C" fn chrono_archive_step(dt: f64) -> usize {
    if dt.is_finite() && dt > 0. {
        run(Some(dt))
    } else {
        0
    }
}
