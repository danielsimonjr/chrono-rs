use crate::shaft::{self, converter::Converter, Link, Shaft};
use std::cell::RefCell;

use crate::shaft::checkpoint::Train;

thread_local! {
    pub(super) static TRAIN:RefCell<Train>=RefCell::new(Train::default());
}

#[no_mangle]
pub extern "C" fn shaft_add(inertia: f64, angle: f64, speed: f64, torque: f64, fixed: bool) {
    TRAIN.with_borrow_mut(|t| {
        t.shafts.push(Shaft {
            inertia,
            angle,
            speed,
            torque,
            fixed,
        })
    });
}
#[no_mangle]
pub extern "C" fn shaft_link(a: usize, b: usize, clutch: bool, value: f64, modulation: f64) {
    TRAIN.with_borrow_mut(|t| {
        t.links.push(if clutch {
            Link::Clutch {
                a,
                b,
                capacity: value,
                modulation,
            }
        } else {
            Link::Gear { a, b, ratio: value }
        });
    });
}
/// Return the new link index, or -1 without changing the train.
fn add_link(train: &mut Train, link: Link) -> i32 {
    let Ok(id) = i32::try_from(train.links.len()) else {
        return -1;
    };
    if train.links.try_reserve(1).is_err() {
        return -1;
    }
    train.links.push(link);
    id
}

#[no_mangle]
pub extern "C" fn shaft_freewheel(
    a: usize,
    b: usize,
    forward: bool,
    pitch: f64,
    phase: f64,
) -> i32 {
    TRAIN.with_borrow_mut(|train| {
        let Some(link) = Link::freewheel(a, b, forward, pitch, phase, &train.shafts) else {
            return -1;
        };
        add_link(train, link)
    })
}

/// Field 0 is the extreme relative angle, field 1 the signed gap in radians.
#[no_mangle]
pub extern "C" fn shaft_freewheel_read(id: usize, field: usize) -> f64 {
    TRAIN.with_borrow(|train| {
        let Some((record, gap)) = train
            .links
            .get(id)
            .and_then(|link| link.freewheel_state(&train.shafts))
        else {
            return f64::NAN;
        };
        match field {
            0 => record,
            1 => gap,
            _ => f64::NAN,
        }
    })
}

#[no_mangle]
pub extern "C" fn shaft_planetary(a: usize, b: usize, c: usize, r1: f64, r2: f64, r3: f64) -> i32 {
    TRAIN.with_borrow_mut(|train| {
        let ratios = [r1, r2, r3];
        if !shaft::valid_planetary(a, b, c, ratios, train.shafts.len()) {
            return -1;
        }
        add_link(train, Link::Planetary { a, b, c, ratios })
    })
}

/// Signed reaction on the selected shaft, in N·m, at the last solve.
#[no_mangle]
pub extern "C" fn shaft_planetary_torque(id: usize, port: usize) -> f64 {
    TRAIN.with_borrow(|train| {
        let (Some(link), Some(&reaction)) = (train.links.get(id), train.reactions.get(id)) else {
            return f64::NAN;
        };
        link.planetary_torques(reaction)
            .and_then(|torques| torques.get(port).copied())
            .unwrap_or(f64::NAN)
    })
}

fn converter_table(bytes: &[u8]) -> Option<Vec<[f64; 2]>> {
    let mut rows = Vec::new();
    rows.try_reserve_exact(bytes.len() / 16).ok()?;
    for row in bytes.chunks_exact(16) {
        rows.push([
            f64::from_le_bytes(row[..8].try_into().ok()?),
            f64::from_le_bytes(row[8..].try_into().ok()?),
        ]);
    }
    Some(rows)
}

/// Read consecutive capacity and torque-ratio tables of little-endian
/// (speed ratio, value) pairs. Converter IDs are independent of link IDs.
#[no_mangle]
pub extern "C" fn shaft_converter_add(
    a: usize,
    b: usize,
    c: usize,
    n_capacity: usize,
    n_ratio: usize,
) -> i32 {
    let converter = super::geometry::INPUT.with_borrow(|bytes| {
        if n_capacity.checked_add(n_ratio)?.checked_mul(16)? != bytes.len() {
            return None;
        }
        let (capacity, ratio) = bytes.split_at(n_capacity * 16);
        Some(Converter {
            shafts: [a, b, c],
            capacity: converter_table(capacity)?,
            torque_ratio: converter_table(ratio)?,
        })
    });
    let Some(converter) = converter else {
        return -1;
    };
    TRAIN.with_borrow_mut(|train| {
        let Ok(id) = i32::try_from(train.converters.len()) else {
            return -1;
        };
        if !converter.valid(train.shafts.len()) || train.converters.try_reserve(1).is_err() {
            return -1;
        }
        train.converters.push(converter);
        id
    })
}

/// Evaluate the current speed ratio, three torques and flow warnings.
#[no_mangle]
pub extern "C" fn shaft_converter_read(id: usize, field: usize) -> f64 {
    TRAIN.with_borrow(|train| {
        let Some(state) = train
            .converters
            .get(id)
            .and_then(|c| c.evaluate(&train.shafts))
        else {
            return f64::NAN;
        };
        match field {
            0 => state.speed_ratio,
            1..=3 => state.torques[field - 1],
            4 => u8::from(state.reverse_flow) as f64,
            5 => u8::from(state.wrong_direction) as f64,
            _ => f64::NAN,
        }
    })
}

#[no_mangle]
pub extern "C" fn shaft_torque(id: usize, torque: f64) -> bool {
    TRAIN.with_borrow_mut(|t| {
        let Some(s) = t.shafts.get_mut(id) else {
            return false;
        };
        s.torque = torque;
        true
    })
}
#[no_mangle]
pub extern "C" fn shaft_modulation(id: usize, value: f64) -> bool {
    TRAIN.with_borrow_mut(|t| {
        let Some(Link::Clutch { modulation, .. }) = t.links.get_mut(id) else {
            return false;
        };
        *modulation = value;
        true
    })
}
#[no_mangle]
pub extern "C" fn shaft_step(dt: f64) -> bool {
    TRAIN.with_borrow_mut(|t| t.step(dt).is_ok())
}
#[no_mangle]
pub extern "C" fn shaft_read(id: usize, i: usize) -> f64 {
    TRAIN.with_borrow(|t| {
        match i {
            0 => t.shafts.get(id).map(|s| s.angle),
            1 => t.shafts.get(id).map(|s| s.speed),
            _ => t.reactions.get(id).copied(),
        }
        .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn shaft_compliant(
    a: usize,
    b: usize,
    ratio: f64,
    stiffness: f64,
    damping: f64,
) -> bool {
    TRAIN.with_borrow_mut(|train| {
        let Some(link) = Link::compliant_gear(a, b, ratio, stiffness, damping, &train.shafts)
        else {
            return false;
        };
        train.links.push(link);
        true
    })
}

#[no_mangle]
pub extern "C" fn gear_load(
    a: f64,
    b: f64,
    torque: f64,
    pressure: f64,
    helix: f64,
    k: f64,
) -> usize {
    let Some(g) = crate::gear::analyze(a, b, torque, pressure, helix, k) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            g.ratio,
            g.tangential,
            g.radial,
            g.axial,
            g.normal,
            g.tangential_stiffness,
            g.torsional_stiffness,
            g.deformation,
            g.slip,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_link_count() -> usize {
    TRAIN.with_borrow(|t| t.links.len())
}
