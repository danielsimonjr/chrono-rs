use crate::shaft::{self, Link, Shaft};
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
    TRAIN.with_borrow_mut(|t| {
        let Ok(r) = shaft::advance(&mut t.shafts, &mut t.links, dt) else {
            return false;
        };
        t.reactions = r;
        true
    })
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
