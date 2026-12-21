//! Independent von Mises and Drucker–Prager material points per Wasm instance.
//! Both use six engineering strains and the same 64-value response prefix.

use super::geometry::DATA;
use crate::plasticity::{DruckerPrager, State, VonMises};
use std::cell::RefCell;

thread_local! {
    static DRUCKER: RefCell<Option<DruckerPrager>> = const { RefCell::new(None) };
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
    response(state, &[])
}

fn response(state: &State, extra: &[f64]) -> i32 {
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
        out.extend_from_slice(extra);
        out.len() as i32
    })
}

fn read_strain() -> Option<[f64; 6]> {
    let strain = DATA.with_borrow(|data| <[f64; 6]>::try_from(data.as_slice()).ok())?;
    strain.iter().all(|x| x.is_finite()).then_some(strain)
}

/// Supply total strain in xx, yy, zz, xy, yz, xz order. A trial response
/// does not advance the material's committed strain or plastic work.
#[no_mangle]
pub extern "C" fn plastic_update(commit: bool) -> i32 {
    evaluate(commit, false)
}

/// Same layout as `plastic_update` with an incremental strain input.
#[no_mangle]
pub extern "C" fn plastic_increment(commit: bool) -> i32 {
    evaluate(commit, true)
}

fn evaluate(commit: bool, increment: bool) -> i32 {
    let Some(strain) = read_strain() else {
        return -1;
    };
    MATERIAL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let response = match (commit, increment) {
            (false, false) => model.trial(strain),
            (true, false) => model.update(strain),
            (false, true) => model.trial_increment(strain),
            (true, true) => model.update_increment(strain),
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

fn install_drucker(result: Result<DruckerPrager, crate::tetra::Error>) -> i32 {
    let Ok(model) = result else {
        return -1;
    };
    DRUCKER.with(|slot| slot.replace(Some(model)));
    1
}

#[no_mangle]
pub extern "C" fn drucker_new(
    young: f64,
    poisson: f64,
    intercept: f64,
    alpha: f64,
    dilatancy: f64,
) -> i32 {
    install_drucker(DruckerPrager::new(
        young, poisson, intercept, alpha, dilatancy,
    ))
}

#[no_mangle]
pub extern "C" fn drucker_mohr(
    young: f64,
    poisson: f64,
    cohesion: f64,
    phi: f64,
    inner: bool,
    dilatancy: f64,
) -> i32 {
    install_drucker(DruckerPrager::from_mohr_coulomb(
        young, poisson, cohesion, phi, inner, dilatancy,
    ))
}

fn drucker_output(model: &DruckerPrager, state: &State) -> i32 {
    response(
        state,
        &[
            model.mean_stress(state),
            model.radius(state),
            model.yield_function(state),
        ],
    )
}

#[no_mangle]
pub extern "C" fn drucker_update(commit: bool) -> i32 {
    let Some(strain) = read_strain() else {
        return -1;
    };
    DRUCKER.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let result = if commit {
            model.update(strain)
        } else {
            model.trial(strain)
        };
        match result {
            Ok(state) => drucker_output(model, &state),
            Err(_) => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn drucker_state() -> i32 {
    DRUCKER.with_borrow(|slot| match slot {
        Some(model) => drucker_output(model, model.state()),
        None => -1,
    })
}
