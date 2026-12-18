//! One von Mises material point per Wasm instance. DATA holds either six
//! engineering strain components or the full 64-value constitutive response.

use super::geometry::DATA;
use crate::plasticity::{State, VonMises};
use std::cell::RefCell;

thread_local! {
    static MATERIAL: RefCell<Option<VonMises>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn plastic_new(young: f64, poisson: f64, elastic_yield: f64) -> i32 {
    let Ok(model) = VonMises::new(young, poisson, elastic_yield) else {
        return -1;
    };
    MATERIAL.with(|slot| slot.replace(Some(model)));
    1
}

pub(super) fn output(state: &State) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend_from_slice(&state.strain);
        out.extend_from_slice(&state.elastic);
        out.extend_from_slice(&state.plastic);
        out.extend_from_slice(&state.stress);
        out.extend([
            state.equivalent_stress,
            state.yield_stress,
            state.elastic_energy,
            state.dissipated,
        ]);
        for row in &state.tangent {
            out.extend_from_slice(row);
        }
        out.len() as i32
    })
}

/// Supply total strain in xx, yy, zz, xy, yz, xz order. A trial response
/// does not advance the material's committed strain or plastic work.
#[no_mangle]
pub extern "C" fn plastic_update(commit: bool) -> i32 {
    let Ok(strain) = DATA.with_borrow(|data| <[f64; 6]>::try_from(data.as_slice())) else {
        return -1;
    };
    if !strain.iter().all(|x| x.is_finite()) {
        return -1;
    }
    MATERIAL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let response = if commit {
            model.update(strain)
        } else {
            model.trial(strain)
        };
        match response {
            Ok(state) => output(&state),
            Err(_) => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn plastic_state() -> i32 {
    MATERIAL.with_borrow(|slot| match slot {
        Some(model) => output(model.state()),
        None => -1,
    })
}
