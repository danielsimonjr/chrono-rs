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

/// Last solved reaction on the shaft, or NaN for an unsolved or invalid coupling.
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
