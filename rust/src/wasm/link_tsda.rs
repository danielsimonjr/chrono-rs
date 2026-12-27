//! ChLinkTSDA: one standalone [LinkTsda] and its two body states in the Wasm instance. Arrays go in through the shared
//! f64 buffer (`mesh_values`) and come back through `output_buffer`. A Wasm module takes no JavaScript function, so a
//! force functor or an ODE runs between `link_tsda_samples` and `link_tsda_finish`.
use super::{
    geometry::index,
    link_lock::{archive_bytes, body, input, vec3, BODY_VALUES},
    links::publish,
};
use crate::{
    joints::LockBodyState,
    links::{LinkTsda, TsdaResponse},
    math::Frame,
};
use std::cell::RefCell;

thread_local! {
    static LINK: RefCell<(LinkTsda, [LockBodyState; 2])> =
        RefCell::new((LinkTsda::new(), [LockBodyState::at_rest(Frame::IDENTITY); 2]));
}

/// Replace the link by a new one; the body states are kept.
#[no_mangle]
pub extern "C" fn link_tsda_create() {
    LINK.with_borrow_mut(|(link, _)| *link = LinkTsda::new());
}

/// Take the two body states (19 values each, as `link_lock_bodies`) from the shared buffer. False, unchanged, for another
/// length, a non-finite value or a rotation that is not a unit quaternion.
#[no_mangle]
pub extern "C" fn link_tsda_bodies() -> bool {
    let Some(v) = input(2 * BODY_VALUES) else {
        return false;
    };
    let pair = [body(&v[..BODY_VALUES]), body(&v[BODY_VALUES..])];
    pair.iter().all(LockBodyState::valid) && {
        LINK.with_borrow_mut(|(_, bodies)| *bodies = pair);
        true
    }
}

/// `Initialize` at the stored body states with the two points (6 values) of the shared buffer.
#[no_mangle]
pub extern "C" fn link_tsda_initialize(local: bool) -> bool {
    input(6).is_some_and(|v| {
        LINK.with_borrow_mut(|(link, bodies)| {
            link.initialize(bodies, local, [vec3(&v[..3]), vec3(&v[3..])])
        })
    })
}

/// Operations: 0 `SetRestLength`, 1 `SetSpringCoefficient`, 2 `SetDampingCoefficient`, 3 `SetActuatorForce`; with a
/// flag (0 or 1) as value: 4 `IsStiff`, 5 `SetDisabled`, 6 `SetBroken`, 7 the compiled quirks. False, unchanged, for
/// another operation or value.
#[no_mangle]
pub extern "C" fn link_tsda_set(op: f64, value: f64) -> bool {
    let flag = value == 1.;
    LINK.with_borrow_mut(|(link, _)| match index(op) {
        Some(0) => link.set_rest_length(value),
        Some(1) => link.set_spring_coefficient(value),
        Some(2) => link.set_damping_coefficient(value),
        Some(3) => link.set_actuator_force(value),
        Some(op @ 4..=7) if flag || value == 0. => {
            match op {
                4 => link.set_stiff(flag),
                5 => link.set_disabled(flag),
                6 => link.set_broken(flag),
                _ => link.set_compiled_quirks(flag),
            }
            true
        }
        _ => false,
    })
}

/// Take `count` internal states from the shared buffer: with `register` as the initial conditions of a new ODE (1 to
/// 64 states), else `SetStates`. False, unchanged, for another count or a non-finite value.
#[no_mangle]
pub extern "C" fn link_tsda_states(count: usize, register: bool) -> bool {
    if count == 0 || count > LinkTsda::MAX_STATES {
        return false;
    }
    input(count).is_some_and(|v| {
        LINK.with_borrow_mut(|(link, _)| {
            if register {
                link.register_states(v)
            } else {
                link.set_states(&v)
            }
        })
    })
}

/// `LinkTsda::samples` at `time`: for each one the length, its rate, the two points and the internal states (8 values and
/// the states). Returns the value count; zero for a time or a result that is not finite.
#[no_mangle]
pub extern "C" fn link_tsda_samples(time: f64) -> usize {
    LINK.with_borrow(|(link, bodies)| {
        let Some(samples) = link.samples(time, bodies) else {
            return 0;
        };
        let mut v = Vec::with_capacity(samples.len() * (8 + link.num_states()));
        for s in samples {
            v.extend([s.length, s.velocity]);
            v.extend(s.points.iter().flat_map(|p| [p.x, p.y, p.z]));
            v.extend(s.states);
        }
        publish(&v)
    })
}

/// `LinkTsda::finish` at `time`. The shared buffer holds for each sample the force (only with `force`; without it the
/// linear law acts) and the right-hand side of the ODE, then with `jacobian` the rows of `df/dy`. False, with the
/// link unchanged, for another length or a non-finite value.
#[no_mangle]
pub extern "C" fn link_tsda_finish(time: f64, force: i32, jacobian: i32) -> bool {
    // A caller of the export can pass any number: `usize::from` of a bool that holds 100 is 100.
    let (force, jacobian) = (force != 0, jacobian != 0);
    LINK.with_borrow_mut(|(link, bodies)| {
        let n = link.num_states();
        let count = if link.stiff() { 25 + n } else { 1 };
        let width = usize::from(force) + n;
        let square = if jacobian { n * n } else { 0 };
        // Without a functor and without states nothing is asked, and the buffer is not read.
        let v = match count * width + square {
            0 => Vec::new(),
            len => match input(len) {
                Some(v) => v,
                None => return false,
            },
        };
        let answers: Vec<_> = (0..count)
            .map(|i| {
                let part = &v[i * width..(i + 1) * width];
                TsdaResponse {
                    force: force.then(|| part[0]),
                    rhs: part[usize::from(force)..].to_vec(),
                }
            })
            .collect();
        let rows: Option<Vec<Vec<f64>>> = (jacobian && n > 0)
            .then(|| v[count * width..].chunks(n).map(<[f64]>::to_vec).collect());
        link.finish(time, bodies, &answers, rows.as_deref())
            .is_some()
    })
}

/// Writes the rest length, length, deformation, velocity, force, the points in the bodies (6) and in world axes (6), the
/// reaction force (3), the number of states, `IsActive`, stiff, the coefficients k, r and f, the compiled quirks
/// flag, the generalized force (12 and the states) and the states.
#[no_mangle]
pub extern "C" fn link_tsda_state() -> usize {
    LINK.with_borrow(|(link, _)| {
        let mut v = vec![
            link.rest_length(),
            link.length(),
            link.deformation(),
            link.velocity(),
            link.force(),
        ];
        let [a, b] = link.points_rel();
        let [c, d] = link.points_abs();
        for p in [a, b, c, d, link.reaction_force()] {
            v.extend([p.x, p.y, p.z]);
        }
        v.extend([
            link.num_states() as f64,
            f64::from(link.is_active()),
            f64::from(link.stiff()),
            link.spring_coefficient(),
            link.damping_coefficient(),
            link.actuator_force(),
            f64::from(link.compiled_quirks()),
        ]);
        v.extend(link.generalized_force());
        v.extend(link.states());
        publish(&v)
    })
}

/// Writes `IntLoadResidual_F` with factor `c` for bodies that are active or not (12 and the states), then the internal
/// states of `IntStateGather` and `IntStateGatherAcceleration` (none for an inactive link) and of
/// `IntLoadLumpedMass_Md` with factor `c`.
#[no_mangle]
pub extern "C" fn link_tsda_residual(c: f64, active1: bool, active2: bool) -> usize {
    LINK.with_borrow(|(link, _)| {
        let mut v = link.load_residual_f(c, [active1, active2]);
        v.extend(link.state_gather());
        v.extend(link.state_gather_acceleration());
        v.extend(link.load_lumped_mass(c));
        publish(&v)
    })
}

/// `IntLoadResidual_Mv` with factor `c` for the speeds of the shared buffer (one for each state).
#[no_mangle]
pub extern "C" fn link_tsda_mass_times(c: f64) -> usize {
    LINK.with_borrow(|(link, _)| {
        input(link.num_states())
            .and_then(|v| link.load_residual_mv(&v, c))
            .map_or(0, |v| publish(&v))
    })
}

/// Writes the square matrix `which` of a link
/// with Jacobians, row by row: 0 `dQ/dx`, 1 `dQ/dv`, 2 `LoadKRMMatrices(kfactor, rfactor)`. Zero without Jacobians.
#[no_mangle]
pub extern "C" fn link_tsda_matrix(which: f64, kfactor: f64, rfactor: f64) -> usize {
    LINK.with_borrow(|(link, _)| {
        let Some(j) = link.jacobians() else {
            return 0;
        };
        match index(which) {
            Some(i @ 0..=1) => publish(j[i]),
            Some(2) => link.load_krm(kfactor, rfactor).map_or(0, |m| publish(&m)),
            _ => 0,
        }
    })
}

/// `ArchiveOut`: writes the bytes of `LinkTsda::write_archive`, one value per byte.
#[no_mangle]
pub extern "C" fn link_tsda_checkpoint() -> usize {
    LINK.with_borrow(|(link, _)| {
        publish(
            &link
                .write_archive()
                .into_iter()
                .map(f64::from)
                .collect::<Vec<_>>(),
        )
    })
}

/// `ArchiveIn` from `len` bytes of the shared buffer (at most 1024). False, unchanged, for a damaged archive.
#[no_mangle]
pub extern "C" fn link_tsda_restore(len: usize) -> bool {
    if len > 1024 {
        return false;
    }
    archive_bytes(len)
        .and_then(|b| LinkTsda::read_archive(&b))
        .is_some_and(|restored| {
            LINK.with_borrow_mut(|(link, _)| *link = restored);
            true
        })
}
