//! Coupled shaft and rigid-body dynamics for one WebAssembly instance.
use super::{shafts::TRAIN, WORLD};
use crate::{
    coupled::{Coupling, Couplings},
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static COUPLINGS: RefCell<Couplings> = RefCell::new(Couplings::default());
}

#[no_mangle]
pub extern "C" fn shaft_count() -> usize {
    TRAIN.with_borrow(|train| train.shafts.len())
}

/// The axis and translation anchor are in body-local coordinates.
#[no_mangle]
pub extern "C" fn coupling_add(
    kind: u32,
    shaft: usize,
    body: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let axis = Vec3::new(x, y, z);
    let link = match kind {
        0 => Coupling::Rotation { shaft, body, axis },
        1 => Coupling::Translation {
            shaft,
            body,
            axis,
            point: Vec3::new(u, v, w),
        },
        _ => return -1,
    };
    add(link)
}

/// Gearbox shaft axes are specified in the housing's local frame.
#[no_mangle]
pub extern "C" fn gearbox_add(
    a: usize,
    b: usize,
    body: usize,
    ratio: f64,
    angled: u32,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let output_axis = match angled {
        0 => None,
        1 => Some(Vec3::new(u, v, w)),
        _ => return -1,
    };
    add(Coupling::Gearbox {
        a,
        b,
        body,
        ratio,
        axis: Vec3::new(x, y, z),
        output_axis,
    })
}

fn add(link: Coupling) -> i32 {
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                couplings
                    .add(link, world, train)
                    .and_then(|id| i32::try_from(id).ok())
                    .unwrap_or(-1)
            })
        })
    })
}

/// Torques on shafts A and B, then the housing's local XYZ torque.
#[no_mangle]
pub extern "C" fn gearbox_read(id: usize, field: usize) -> f64 {
    COUPLINGS.with_borrow(|couplings| {
        let Some((a, b, housing)) = couplings.gearbox_reactions(id) else {
            return f64::NAN;
        };
        [a, b, housing.x, housing.y, housing.z]
            .get(field)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

/// Last solved multiplier, or NaN for an unsolved or invalid coupling.
#[no_mangle]
pub extern "C" fn coupling_read(id: usize) -> f64 {
    COUPLINGS.with_borrow(|couplings| couplings.reactions.get(id).copied().unwrap_or(f64::NAN))
}

// The fluid/rigid solver already exports coupled_step.
#[no_mangle]
pub extern "C" fn shaft_coupled_step(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| couplings.step(world, train, dt).is_ok())
        })
    })
}

#[no_mangle]
pub extern "C" fn shaft_coupled_step_warm(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| couplings.step_warm(world, train, dt).is_ok())
        })
    })
}

#[no_mangle]
pub extern "C" fn gearbox_set_ratio(id: usize, ratio: f64) -> bool {
    WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow_mut(|c| c.set_gearbox_ratio(id, ratio, w, t)))
    })
}

#[no_mangle]
pub extern "C" fn gearbox_set_axis(id: usize, x: f64, y: f64, z: f64, output: u32) -> bool {
    output <= 1
        && WORLD.with_borrow(|w| {
            TRAIN.with_borrow(|t| {
                COUPLINGS.with_borrow_mut(|c| {
                    c.set_gearbox_axis(id, Vec3::new(x, y, z), output == 1, w, t)
                })
            })
        })
}

#[no_mangle]
pub extern "C" fn gearbox_state(id: usize) -> usize {
    let Some(s) = WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow(|c| c.gearbox_state(id, w, t)))
    }) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        let out = s.output_axis.unwrap_or(Vec3::ZERO);
        data.clear();
        data.extend([
            s.a as f64,
            s.b as f64,
            s.body as f64,
            s.ratio,
            s.axis.x,
            s.axis.y,
            s.axis.z,
            f64::from(s.output_axis.is_some()),
            out.x,
            out.y,
            out.z,
        ]);
        data.extend(s.speeds);
        data.extend([s.spin.x, s.spin.y, s.spin.z, s.residual]);
        if let Some(p) = s.power {
            data.extend([p.input, p.output, p.housing]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_body_edit(id: usize, field: u32, x: f64, y: f64, z: f64) -> bool {
    let v = Vec3::new(x, y, z);
    WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| {
            COUPLINGS.with_borrow_mut(|c| match field {
                0 => c.set_shaft_direction(id, v, w, t),
                1 => c.set_shaft_point(id, v, w, t),
                _ => false,
            })
        })
    })
}

#[no_mangle]
pub extern "C" fn shaft_body_state(id: usize) -> usize {
    let Some(s) = WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow(|c| c.shaft_body_state(id, w, t)))
    }) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|d| {
        let p = s.point.unwrap_or(Vec3::ZERO);
        d.clear();
        d.extend([
            s.shaft as f64,
            s.body as f64,
            s.axis.x,
            s.axis.y,
            s.axis.z,
            f64::from(s.point.is_some()),
            p.x,
            p.y,
            p.z,
            s.shaft_speed,
            s.body_speed,
            s.residual,
        ]);
        if let Some(r) = s.chrono_reaction {
            d.extend([r.shaft, r.body.x, r.body.y, r.body.z]);
        }
        d.len()
    })
}
