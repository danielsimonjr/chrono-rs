//! Connect the standalone world's rigid bodies to the descriptor instance.
use super::{DATA, DESCRIPTOR};
use crate::wasm::WORLD;

#[no_mangle]
pub extern "C" fn descriptor_rigid_input(
    off_v: usize,
    off_l: usize,
    nv: usize,
    nr: usize,
    nl: usize,
) -> bool {
    let snapshot = WORLD.with_borrow(|world| {
        if world.bodies().len() > 4096 || world.joints.len() > 4096 {
            return None;
        }
        DATA.with_borrow(|data| {
            let (v, rest) = data.split_at_checked(nv)?;
            let (r, rest) = rest.split_at_checked(nr)?;
            let (lambda, qc) = rest.split_at_checked(nl)?;
            world.int_to_descriptor(off_v, v, r, off_l, lambda, qc).ok()
        })
    });
    let Some(snapshot) = snapshot else {
        return false;
    };
    DESCRIPTOR.set(Some(snapshot));
    true
}

#[no_mangle]
pub extern "C" fn descriptor_rigid_output(off_v: usize, off_l: usize, nv: usize) -> usize {
    DESCRIPTOR.with_borrow(|descriptor| {
        let Some(d) = descriptor else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Some((v, lambda)) = data.split_at_mut_checked(nv) else {
                return 0;
            };
            if WORLD
                .with_borrow(|world| world.int_from_descriptor(d, off_v, v, off_l, lambda))
                .is_err()
            {
                return 0;
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn descriptor_rigid_constraints(
    op: u32,
    factor: f64,
    clamp: f64,
    enabled: bool,
) -> bool {
    DESCRIPTOR.with_borrow_mut(|descriptor| {
        let Some(d) = descriptor else {
            return false;
        };
        WORLD.with_borrow_mut(|world| {
            match op {
                0 => world.constraints_bi_reset(d),
                1 => world.constraints_bi_load_c(d, factor, enabled.then_some(clamp)),
                2 => world.constraints_fetch_reactions(d, factor),
                3 => world.constraints_bi_load_ct(d, factor),
                _ => return false,
            }
            .is_ok()
        })
    })
}
