//! ChFfrfBody and ChFfrfHistoryWriter (ChFfrfBody.h, ChFfrfHistoryWriter.h) at the Wasm boundary. One body is held,
//! made from the reduced model of the held reduction result; a refused call leaves it and DATA as they were and keeps
//! the message for `ffrf_reduction_error`.
use super::super::geometry::{pose, Input, INPUT};
use super::reduction::{ERROR, RESULT};
use crate::ffrf::body::{Body, BodyError, HistoryWriter, MAX_HISTORY_BYTES};
use crate::math::Vec3;
use crate::timestepper::{Integrable, Timestepper, TimestepperKind};
use std::cell::RefCell;

thread_local! {
    static BODY: RefCell<Option<Body>> = const { RefCell::new(None) };
    static HISTORY: RefCell<Option<HistoryWriter>> = const { RefCell::new(None) };
}

pub(super) fn refused(e: BodyError) -> bool {
    ERROR.set(e.0);
    false
}

fn missing() -> BodyError {
    BodyError("FFRF body is missing".into())
}

pub(super) fn with_body<T>(
    f: impl FnOnce(&mut Body) -> Result<T, BodyError>,
) -> Result<T, BodyError> {
    BODY.with_borrow_mut(|b| b.as_mut().map_or_else(|| Err(missing()), f))
}

pub(super) fn publish(values: Vec<f64>) -> usize {
    let count = values.len();
    super::DATA.set(values);
    count
}

/// `ChFfrfBody(model)` from the reduced model of the held reduction result (`ffrf_reduction_build` or
/// `ffrf_component_read`). Returns the velocity count of the body, or 0 with the previous body kept.
#[no_mangle]
pub extern "C" fn ffrf_body_create() -> usize {
    let made = RESULT.with_borrow(|r| match r.as_ref() {
        Some(r) => Body::new(r.model.clone()),
        None => Err(BodyError("FFRF reduction result is missing".into())),
    });
    match made {
        Ok(body) => {
            let nv = body.num_velocities();
            BODY.set(Some(body));
            HISTORY.set(None);
            nv
        }
        Err(e) => {
            refused(e);
            0
        }
    }
}

/// The gravitational acceleration of the system of the body.
#[no_mangle]
pub extern "C" fn ffrf_body_gravity(x: f64, y: f64, z: f64) -> bool {
    with_body(|b| b.set_gravity(Vec3::new(x, y, z))).map_or_else(refused, |()| true)
}

/// `Initialize`. DATA holds the frame (position, wxyz), the linear and angular velocity, the count and values of the
/// elastic coordinates, then the count and values of the elastic rates.
#[no_mangle]
pub extern "C" fn ffrf_body_initialize() -> bool {
    let input = Input::take();
    let done = with_body(|b| {
        let bad = || BodyError("FFRF body initialization data has an invalid size".into());
        let (frame, rest) = input.split_first_chunk::<13>().ok_or_else(bad)?;
        let count = |x: f64| super::super::geometry::index(x).ok_or_else(bad);
        let (&n, rest) = rest.split_first().ok_or_else(bad)?;
        let (elastic, rest) = rest.split_at_checked(count(n)?).ok_or_else(bad)?;
        let (&m, rest) = rest.split_first().ok_or_else(bad)?;
        if rest.len() != count(m)? {
            return Err(bad());
        }
        let v = |k: usize| Vec3::new(frame[k], frame[k + 1], frame[k + 2]);
        let place = pose(frame[..7].try_into().map_err(|_| bad())?);
        b.initialize(&place, v(7), v(10), elastic, rest)
    });
    done.map_or_else(refused, |()| true)
}

/// `SetState`. DATA holds the frame (position, wxyz), then `ne` modal coordinates, `nv` velocities and `na`
/// accelerations (nd, 6 + nd and 6 + nd for the body; other sizes are refused by the body with the C++ messages).
#[no_mangle]
pub extern "C" fn ffrf_body_set_state(ne: usize, nv: usize, na: usize) -> bool {
    let input = Input::take();
    let done = with_body(|b| {
        let bad = || BodyError("FFRF body state has an invalid size".into());
        let total = [7, ne, nv, na]
            .into_iter()
            .try_fold(0_usize, |s, n| s.checked_add(n));
        if total != Some(input.len()) {
            return Err(bad());
        }
        let place = pose(input[..7].try_into().map_err(|_| bad())?);
        let (eta, rest) = input[7..].split_at(ne);
        let (velocity, acceleration) = rest.split_at(nv);
        b.set_state(&place, eta, velocity, acceleration)
    });
    done.map_or_else(refused, |()| true)
}

/// The state of the body into DATA: time, positions, velocities, accelerations and the six reactions; returns the
/// count, or 0 without a body.
#[no_mangle]
pub extern "C" fn ffrf_body_state() -> usize {
    let values = with_body(|b| {
        let (np, nv) = (b.num_positions(), b.num_velocities());
        let (mut x, mut v, mut a, mut l) = (vec![0.; np], vec![0.; nv], vec![0.; nv], [0.; 6]);
        let t = b.state_gather(&mut x, &mut v);
        b.state_gather_acceleration(&mut a);
        b.state_gather_reactions(&mut l);
        Ok([vec![t], x, v, a, l.to_vec()].concat())
    });
    values.map_or(0, publish)
}

/// The state scatter of a timestepper: DATA holds the time, positions, velocities, accelerations and reactions of
/// [ffrf_body_state]. The values are taken as they are (a timestepper trial state is not validated).
#[no_mangle]
pub extern "C" fn ffrf_body_scatter() -> bool {
    let input = Input::take();
    let done = with_body(|b| {
        let (np, nv) = (b.num_positions(), b.num_velocities());
        if input.len() != 1 + np + 2 * nv + 6 || !input.iter().all(|x| x.is_finite()) {
            return Err(BodyError(
                "FFRF body state has an invalid size or nonfinite values".into(),
            ));
        }
        let (t, rest) = input.split_first().unwrap_or((&0., &[]));
        b.state_scatter(&rest[..np], &rest[np..np + nv], *t, true);
        b.state_scatter_acceleration(&rest[np + nv..np + 2 * nv]);
        b.state_scatter_reactions(&rest[np + 2 * nv..]);
        Ok(())
    });
    done.map_or_else(refused, |()| true)
}

/// `IntStateGetIncrement`: DATA holds two position states of [ffrf_body_state] layout, `x_new` then `x`; DATA becomes
/// the increment `dv` and its count is returned, or 0 with the message and DATA kept.
#[no_mangle]
pub extern "C" fn ffrf_body_increment() -> usize {
    let input = Input::take();
    let values = with_body(|b| {
        let np = b.num_positions();
        if input.len() != 2 * np {
            return Err(BodyError(
                "FFRF state increment has an invalid size or nonfinite values".into(),
            ));
        }
        b.state_get_increment(&input[..np], &input[np..])
    });
    match values {
        // The increment (velocity size) is shorter than the two position states it came from.
        Ok(v) => {
            let limit = input.len();
            input.publish_within(v, limit)
        }
        Err(e) => {
            refused(e);
            0
        }
    }
}

/// One step of `dt` seconds with the EULER_IMPLICIT_LINEARIZED timestepper (`DoStepDynamics`), the stabilization
/// clamped at `recovery` (the system's maximum penetration recovery speed; negative for no clamp; NaN is refused). False with the
/// body unchanged for a failed step.
#[no_mangle]
pub extern "C" fn ffrf_body_step(dt: f64, recovery: f64) -> bool {
    if recovery.is_nan() {
        return refused(BodyError("FFRF step recovery speed is NaN".into()));
    }
    let done = BODY.with_borrow_mut(|slot| {
        let body = slot.take().ok_or_else(missing)?;
        let backup = body.clone();
        let mut stepper = match Timestepper::new(TimestepperKind::EulerImplicitLinearized, body) {
            Ok(s) => s,
            Err(_) => {
                *slot = Some(backup);
                return Err(BodyError("FFRF step could not start".into()));
            }
        };
        let limit = (recovery >= 0.).then_some(recovery);
        let result = stepper
            .set_recovery_speed(limit)
            .map_err(|_| ())
            .and_then(|()| stepper.advance(dt).map_err(|_| ()));
        match result {
            Ok(()) => {
                *slot = Some(stepper.into_integrable());
                Ok(())
            }
            Err(()) => {
                *slot = Some(backup);
                Err(BodyError(
                    "FFRF step failed: invalid step, singular system or nonfinite state".into(),
                ))
            }
        }
    });
    done.map_or_else(refused, |()| true)
}

/// `Evaluate` in parts, so that the host can read its clock between them: each call runs one part, and `ns`
/// (nanoseconds) ends the part of the call before when the evaluation is timed. Returns 1 while a part is left or its
/// time is open, 2 at the end,
/// `start` begins a new evaluation, and 0 with the message for a refused evaluation.
#[no_mangle]
pub extern "C" fn ffrf_body_evaluate(with_stiffness: bool, start: bool, ns: u64) -> u32 {
    let part = with_body(|b| {
        if start {
            b.start_evaluation();
        }
        b.evaluate_part(with_stiffness, Some(ns))
    });
    match part {
        Ok(more) => {
            if more {
                1
            } else {
                2
            }
        }
        Err(e) => {
            refused(e);
            0
        }
    }
}

/// `SetForce` and `SetTorque` of a boundary node.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn ffrf_body_load(
    node: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> bool {
    let (force, torque) = (Vec3::new(fx, fy, fz), Vec3::new(tx, ty, tz));
    with_body(|b| b.set_boundary_load(node, force, torque)).map_or_else(refused, |()| true)
}

/// `c IntLoadResidual_F`, or `c IntLoadResidual_F_applied` for `applied`, into DATA; returns its length, or 0 with the
/// message.
#[no_mangle]
pub extern "C" fn ffrf_body_residual(applied: bool, c: f64) -> usize {
    let result = with_body(|b| {
        let mut r = vec![0.; b.num_velocities()];
        if applied {
            b.load_residual_f_applied(&mut r, c);
        } else {
            b.evaluate(false)?;
            b.load_residual_f(&mut r, c);
        }
        if r.iter().all(|x| x.is_finite()) {
            Ok(r)
        } else {
            Err(BodyError("FFRF residual is nonfinite".into()))
        }
    });
    result.map_or_else(
        |e| {
            refused(e);
            0
        },
        publish,
    )
}

/// One field of the body into DATA; returns its count, or 0 with the message (an empty stiffness returns 0 with an
/// empty message and DATA kept). Fields 0 to 12 are those of the last `ffrf_body_evaluate`, refused after a change of
/// the state: q, qd, z, conv, force, constraint, constraint_rate, R (row-major), B,
/// Mz, mass, jac, stiffness; then 13 GetLocalSpeed, 14 the statistics (requests, evaluations, tangents
/// and the seconds of lookup, mapping, invariants, projection, tangent), 15 GetFrame
/// (position, wxyz), 16 the counts (modal, nq, positions, velocities, constraints), 17 the boundary nodes (position,
/// orientation wxyz, velocity, angular velocity in node axes, 13 values each), and those of [super::contact::get].
#[no_mangle]
pub extern "C" fn ffrf_body_get(field: usize) -> usize {
    let values = with_body(|b| {
        Ok(match field {
            0..=12 => {
                let e = b.evaluation()?;
                match field {
                    0 => e.q.clone(),
                    1 => e.qd.clone(),
                    2 => e.z.clone(),
                    3 => e.conv.clone(),
                    4 => e.force.clone(),
                    5 => e.constraint.to_vec(),
                    6 => e.constraint_rate.to_vec(),
                    7 => e.r.as_flattened().to_vec(),
                    8 => e.b.clone(),
                    9 => e.mz.clone(),
                    10 => e.mass.clone(),
                    11 => e.jac.clone(),
                    _ => e.stiffness.clone(),
                }
            }
            13 => b.local_speed(),
            14 => {
                let s = b.evaluation_statistics();
                vec![
                    s.requests as f64,
                    s.evaluations as f64,
                    s.tangents as f64,
                    s.lookup,
                    s.mapping,
                    s.invariants,
                    s.projection,
                    s.tangent,
                ]
            }
            15 => super::super::geometry::fields(b.frame()).to_vec(),
            16 => [
                b.num_coordinates_modal(),
                b.reduced_model().num_coordinates(),
                b.num_positions(),
                b.num_velocities(),
                6,
            ]
            .map(|x| x as f64)
            .to_vec(),
            17 => b
                .boundary_nodes()
                .iter()
                .flat_map(|n| {
                    let (p, r, v, w) = (n.position, n.rotation, n.velocity, n.angular_velocity);
                    [
                        p.x, p.y, p.z, r.w, r.x, r.y, r.z, v.x, v.y, v.z, w.x, w.y, w.z,
                    ]
                })
                .collect(),
            _ => super::contact::get(b, field)?,
        })
    });
    match values {
        // An empty stiffness (no tangent requested yet) is no refusal: DATA is kept and the error text is empty.
        Ok(v) if v.is_empty() => {
            ERROR.set(String::new());
            0
        }
        Ok(v) => publish(v),
        Err(e) => {
            refused(e);
            0
        }
    }
}

/// `ResetEvaluationStatistics` (`kind` 0, or 6 to time the evaluations), `ForceToRest` (1); the refused `Clone` (2), `ArchiveOut` (3), `ArchiveIn`
/// (4) and `IntLoadLumpedMass_Md` (5) keep their message; 7 removes the contact surfaces. True when done.
#[no_mangle]
pub extern "C" fn ffrf_body_action(kind: u32) -> bool {
    let done = with_body(|b| match kind {
        0 | 6 => {
            b.reset_evaluation_statistics(kind == 6);
            Ok(())
        }
        1 => {
            b.force_to_rest();
            Ok(())
        }
        2 => b.clone_item().map(drop),
        3 => b.archive_out(),
        4 => b.archive_in(),
        5 => b.load_lumped_mass(),
        7 => {
            b.clear_contact_surfaces();
            Ok(())
        }
        _ => Err(BodyError("FFRF body action is unknown".into())),
    });
    done.map_or_else(refused, |()| true)
}

/// `ChFfrfHistoryWriter`: `kind` 0 starts the history of the held body (its header row), 1 writes the row of the
/// current state at `time` (refused, with the text kept, when the text would exceed [MAX_HISTORY_BYTES]), 2 closes it and returns its text in the byte buffer of `surface_bytes` with its length.
/// Returns 1 for 0 and 1, the text length for 2, or 0 with the message.
#[no_mangle]
pub extern "C" fn ffrf_history(kind: u32, time: f64) -> usize {
    let result = match kind {
        0 => with_body(|b| {
            HISTORY.set(Some(HistoryWriter::new(b)));
            Ok(1)
        }),
        1 => HISTORY.with_borrow_mut(|h| match h.as_mut() {
            Some(h) => with_body(|b| h.write_within(b, time, MAX_HISTORY_BYTES).map(|()| 1)),
            None => Err(BodyError("FFRF history is not started".into())),
        }),
        2 => match HISTORY.take() {
            Some(h) => {
                let text = h.close().into_bytes();
                let size = text.len();
                INPUT.set(text);
                Ok(size)
            }
            None => Err(BodyError("FFRF history is not started".into())),
        },
        _ => Err(BodyError("FFRF history call is unknown".into())),
    };
    result.unwrap_or_else(|e| {
        refused(e);
        0
    })
}
