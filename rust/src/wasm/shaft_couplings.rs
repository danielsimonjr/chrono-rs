//! Shaft couplings as standalone objects: the freewheel of a system with any solver (one for each Wasm instance), the load of
//! a law between two shafts and the sizes that the couplings report.

use super::{geometry::index, link_lock::input, links::publish};
use crate::shaft::{FreewheelSolver, Shaft, ShaftCoupling, ShaftsLoad, SystemFreewheel};
use std::cell::RefCell;

thread_local! {
    static WHEEL: RefCell<Option<SystemFreewheel>> = const { RefCell::new(None) };
}

fn with<T>(f: impl FnOnce(&mut SystemFreewheel) -> Option<T>) -> Option<T> {
    WHEEL.with_borrow_mut(|wheel| wheel.as_mut().and_then(f))
}

/// Publish GetNumAffectedCoords (-1 when the class has none), GetNumConstraintsBilateral and GetNumCoordsPosLevel of
/// coupling `kind` in the order of [ShaftCoupling::ALL]. 0 for an unknown kind.
#[no_mangle]
pub extern "C" fn shaft_coupling_counts(kind: f64) -> usize {
    index(kind)
        .and_then(|i| ShaftCoupling::ALL.get(i))
        .map_or(0, |c| {
            publish(&[
                c.num_affected_coords().map_or(-1., |n| n as f64),
                c.num_constraints_bilateral() as f64,
                c.num_coords_pos_level() as f64,
            ])
        })
}

/// Publish the 5 pairs of [ShaftsLoad::points] for the angles and the speeds of the two shafts in the shared buffer (4
/// values). 0 for a refused state.
#[no_mangle]
pub extern "C" fn shaft_load_points() -> usize {
    let points = || {
        let v = input(4)?;
        let shaft = |i: usize| Shaft {
            angle: v[i],
            speed: v[2 + i],
            ..Shaft::default()
        };
        ShaftsLoad::points(&[shaft(0), shaft(1)])
    };
    points().map_or(0, |p| publish(p.as_flattened()))
}

/// Publish the torque, the load (2), K (4) and R (4) of [ShaftsLoad::from_torques] for the 5 torques in the shared buffer.
/// 0 for refused torques.
#[no_mangle]
pub extern "C" fn shaft_load_from_torques(quirks: bool) -> usize {
    let load = || ShaftsLoad::from_torques(input(5)?.try_into().ok()?, quirks);
    load().map_or(0, |l| {
        let mut out = vec![l.torque, l.q[0], l.q[1]];
        out.extend(l.stiffness.iter().chain(&l.damping).flatten());
        publish(&out)
    })
}

/// Make the freewheel of [SystemFreewheel::new]. False, with the last one kept, for a refused value.
#[no_mangle]
pub extern "C" fn system_freewheel_create(
    forward: bool,
    pitch: f64,
    phase: f64,
    quirks: bool,
) -> bool {
    let wheel = SystemFreewheel::new(forward, pitch, phase, quirks);
    let ok = wheel.is_some();
    if ok {
        WHEEL.set(wheel);
    }
    ok
}

/// `Setup` with the solver in the order of [FreewheelSolver::ALL] and, in the shared buffer, the time, the step size and
/// the inertia, angle, speed and 1 when fixed of the two shafts (10 values). 1 when the row changed, 0 when it did not, -1,
/// unchanged, for a refused input.
#[no_mangle]
pub extern "C" fn system_freewheel_setup(solver: f64) -> i32 {
    let setup = || {
        let solver = *FreewheelSolver::ALL.get(index(solver)?)?;
        let v = input(10)?;
        if [v[5], v[9]].iter().any(|&f| f != 0. && f != 1.) {
            return None;
        }
        let shaft = |v: &[f64]| Shaft {
            inertia: v[0],
            angle: v[1],
            speed: v[2],
            torque: 0.,
            fixed: v[3] == 1.,
        };
        with(|w| w.setup(v[0], v[1], &[shaft(&v[2..]), shaft(&v[6..])], solver))
    };
    setup().map_or(-1, i32::from)
}

/// Publish IsEngaged, IsFree, 1 when the record exists, the record, the two reactions, the Jacobian (2), the compliance and
/// the two bounds. 0 without a freewheel.
#[no_mangle]
pub extern "C" fn system_freewheel_state() -> usize {
    with(|w| {
        let ([r1, r2], [j1, j2], [low, high]) =
            (w.reactions(), w.load_constraint_jacobians(), w.bounds());
        Some(publish(&[
            f64::from(w.is_engaged()),
            f64::from(w.is_free()),
            f64::from(w.record().is_some()),
            w.record().unwrap_or(0.),
            r1,
            r2,
            j1,
            j2,
            w.compliance(),
            low,
            high,
        ]))
    })
    .unwrap_or(0)
}

/// `IntLoadConstraint_C`; NaN for an input or a result that is not finite, a negative clamp or without a freewheel.
#[no_mangle]
pub extern "C" fn system_freewheel_constraint(
    relative: f64,
    c: f64,
    clamp: bool,
    limit: f64,
) -> f64 {
    if !relative.is_finite() || !c.is_finite() || !limit.is_finite() || limit < 0. {
        return f64::NAN;
    }
    with(|w| Some(w.int_load_constraint_c(relative, c, clamp, limit)))
        .filter(|v| v.is_finite())
        .unwrap_or(f64::NAN)
}

/// `IntStateScatterReactions`: false, unchanged, for a multiplier that is not finite.
#[no_mangle]
pub extern "C" fn system_freewheel_scatter(multiplier: f64) -> bool {
    with(|w| Some(w.int_state_scatter_reactions(multiplier))).unwrap_or(false)
}
