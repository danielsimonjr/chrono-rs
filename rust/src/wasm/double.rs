//! Full double-wishbone suspension and standalone spring-damper force laws.
use super::{
    coupled::COUPLINGS,
    geometry::{Input, DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    axle::{DoubleAxle, DoubleSpec},
    links::{LinearOde, LinkTsda},
    math::Vec3,
    tsda::ForceLaw,
};
use std::sync::Arc;

/// Return the spring ID for a JSON force law between body-local anchors.
#[no_mangle]
pub extern "C" fn tsda_add(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> i32 {
    let law = INPUT.with_borrow(|bytes| ForceLaw::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(law) = law else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        world
            .add_tsda(a, b, Vec3::new(ax, ay, az), Vec3::new(bx, by, bz), law)
            .ok()
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

/// Give the spring `id` a [LinearOde] of `n` states, from DATA: the initial states, the matrix by rows, four input factors
/// for each state, the output factors and the four direct factors. False, with the system unchanged, for bad input.
#[no_mangle]
pub extern "C" fn spring_set_ode(id: usize, n: usize) -> bool {
    let input = Input::take();
    let set = || {
        if !(1..=LinkTsda::MAX_STATES).contains(&n) || input.len() != n * n + 6 * n + 4 {
            return None;
        }
        let (initial, rest) = input.split_at(n);
        let (matrix, rest) = rest.split_at(n * n);
        let (rows, rest) = rest.split_at(4 * n);
        let (output, direct) = rest.split_at(n);
        let law = Arc::new(LinearOde::new(
            initial.to_vec(),
            matrix.chunks_exact(n).map(<[f64]>::to_vec).collect(),
            rows.as_chunks::<4>().0.to_vec(),
            output.to_vec(),
            direct.try_into().ok()?,
        )?);
        let mut link = LinkTsda::new();
        link.register_force_functor(Some(law.clone()));
        link.register_ode(law).then_some(())?;
        WORLD.with_borrow_mut(|world| world.set_spring_ode(id, link).ok())
    };
    set().is_some()
}

/// Write the states of the ODE of the spring `id` to DATA and return their count, 0 without an ODE.
#[no_mangle]
pub extern "C" fn spring_states(id: usize) -> usize {
    let states = WORLD.with_borrow(|world| world.spring_states(id).map(<[f64]>::to_vec));
    states.map_or(0, |states| {
        Input::take().publish_within(states, LinkTsda::MAX_STATES)
    })
}

/// `ChLinkTSDA::SetStates` from DATA. False, unchanged, for a spring without states or another count.
#[no_mangle]
pub extern "C" fn spring_set_states(id: usize) -> bool {
    let input = Input::take();
    WORLD.with_borrow_mut(|world| world.set_spring_states(id, &input).is_ok())
}

/// Use -1 to anchor the tie rods to the chassis. Each ID pair is left/right,
/// except hinges, balls and bushings, which are upper/lower for each side.
/// Absent handles are -1. The final two triples describe physical tie rods.
#[no_mangle]
pub extern "C" fn double_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    const SIZE: usize = DOUBLE_SIZE;
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() || steering < -1 {
        return 0;
    }
    let steering = usize::try_from(steering).ok();
    let spec = INPUT.with_borrow(|bytes| DoubleSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(SIZE).is_err() {
            return 0;
        }
        let axle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(
                        world,
                        train,
                        couplings,
                        chassis,
                        location,
                        [left, right],
                        steering,
                    )
                })
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        write_double(data, axle);
        debug_assert_eq!(data.len(), SIZE);
        data.len()
    })
}

/// The number of values of [write_double].
pub(super) const DOUBLE_SIZE: usize = 43;

/// Append the same 43 values for standalone and vehicle installations.
pub(super) fn write_double(data: &mut Vec<f64>, axle: DoubleAxle) {
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.uprights,
        axle.shocks,
        axle.upper,
        axle.lower,
        axle.springs,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    let optional = |id: Option<usize>| id.map_or(-1., |id| id as f64);
    data.extend(axle.tierods.map(optional));
    for pair in axle.hinges {
        data.extend(pair.map(optional));
    }
    for pair in axle.balls {
        data.extend(pair.map(|id| id as f64));
    }
    data.push(axle.track);
    for pair in axle.bushings {
        data.extend(pair.map(optional));
    }
    if let Some(links) = axle.links {
        for rod in links {
            data.push(rod.body as f64);
            data.extend([rod.universal, rod.ball].map(optional));
        }
    } else {
        data.extend([-1.; 6]);
    }
    // The spherical and universal bushings of each tie rod body with bushing data.
    for side in 0..2 {
        let pair = axle.links.and_then(|links| links[side].bushings);
        data.extend(pair.map_or([-1.; 2], |ids| ids.map(|id| id as f64)));
    }
}
