//! ChLinkRSDA: one standalone [LinkRsda] and its two body states in the Wasm instance. Arrays go in through the shared
//! f64 buffer (`mesh_values`) and come back through `output_buffer`. A torque functor runs in JavaScript between
//! `link_rsda_samples` and `link_rsda_finish`.
use super::{
    geometry::index,
    link_lock::{archive_bytes, body, frame, input, BODY_VALUES, FRAME_VALUES},
    links::publish,
};
use crate::{joints::LockBodyState, links::LinkRsda, math::Frame};
use std::cell::RefCell;

thread_local! {
    static LINK: RefCell<(LinkRsda, [LockBodyState; 2])> =
        RefCell::new((LinkRsda::new(), [LockBodyState::at_rest(Frame::IDENTITY); 2]));
}

/// Replace the link by a new one; the body states are kept.
#[no_mangle]
pub extern "C" fn link_rsda_create() {
    LINK.with_borrow_mut(|(link, _)| *link = LinkRsda::new());
}

/// Take the two body states (19 values each, as `link_lock_bodies`) from the shared buffer. False, unchanged, for
/// another length, a non-finite value or a rotation that is not a unit quaternion.
#[no_mangle]
pub extern "C" fn link_rsda_bodies() -> bool {
    let Some(v) = input(2 * BODY_VALUES) else {
        return false;
    };
    let pair = [body(&v[..BODY_VALUES]), body(&v[BODY_VALUES..])];
    pair.iter().all(LockBodyState::valid) && {
        LINK.with_borrow_mut(|(_, bodies)| *bodies = pair);
        true
    }
}

/// `Initialize` at the stored body states with two frames (7 values each) of the shared buffer.
#[no_mangle]
pub extern "C" fn link_rsda_initialize(local: bool) -> bool {
    let Some(v) = input(2 * FRAME_VALUES) else {
        return false;
    };
    let (Some(f1), Some(f2)) = (frame(&v[..FRAME_VALUES]), frame(&v[FRAME_VALUES..])) else {
        return false;
    };
    LINK.with_borrow_mut(|(link, bodies)| link.initialize_frames(bodies, local, [f1, f2]))
}

/// Operations: 0 `SetRestAngle`, 1 `SetSpringCoefficient`, 2 `SetDampingCoefficient`, 3 `SetActuatorTorque`,
/// 4 `SetNumInitRevolutions` (a whole number of 32 bits); with a flag (0 or 1) as value: 5 `IsStiff`, 6 `SetDisabled`,
/// 7 `SetBroken`, 8 the compiled quirks. False, unchanged, for another operation or value.
#[no_mangle]
pub extern "C" fn link_rsda_set(op: f64, value: f64) -> bool {
    let flag = value == 1.;
    LINK.with_borrow_mut(|(link, _)| match index(op) {
        Some(0) => link.set_rest_angle(value),
        Some(1) => link.set_spring_coefficient(value),
        Some(2) => link.set_damping_coefficient(value),
        Some(3) => link.set_actuator_torque(value),
        Some(4) if f64::from(value as i32) == value => {
            link.set_num_init_revolutions(value as i32);
            true
        }
        Some(op @ 5..=8) if flag || value == 0. => {
            match op {
                5 => link.set_stiff(flag),
                6 => link.set_disabled(flag),
                7 => link.set_broken(flag),
                _ => link.set_compiled_quirks(flag),
            }
            true
        }
        _ => false,
    })
}

/// `LinkRsda::samples` at `time`: the rest angle, then the angle and its rate for each sample. Returns the value count;
/// zero for a time or a result that is not finite.
#[no_mangle]
pub extern "C" fn link_rsda_samples(time: f64) -> usize {
    LINK.with_borrow(|(link, bodies)| {
        let Some(samples) = link.samples(time, bodies) else {
            return 0;
        };
        let mut v = vec![link.rest_angle()];
        v.extend(samples.iter().flat_map(|s| [s.angle, s.velocity]));
        publish(&v)
    })
}

/// `LinkRsda::finish` at `time`, with `functor` the torque at each sample in the shared buffer, else the linear law.
/// False, with the link unchanged, for another length or a non-finite value.
#[no_mangle]
pub extern "C" fn link_rsda_finish(time: f64, functor: bool) -> bool {
    LINK.with_borrow_mut(|(link, bodies)| {
        if !functor {
            return link.finish(time, bodies, None).is_some();
        }
        input(if link.stiff() { 25 } else { 1 })
            .and_then(|v| link.finish(time, bodies, Some(&v)))
            .is_some()
    })
}

/// Writes the rest angle, angle, deformation, velocity, torque, `IsActive`, stiff, the coefficients k, r and t, the
/// compiled quirks flag, the turns and the last angle of the internal state, the axis (3), the frames in the bodies
/// (14), the visual model frame (7) at the stored body state and the torques on body 1 and body 2 (6).
#[no_mangle]
pub extern "C" fn link_rsda_state() -> usize {
    LINK.with_borrow(|(link, bodies)| {
        let (turns, last) = link.save_internal_state();
        let axis = link.axis();
        let mut v = vec![
            link.rest_angle(),
            link.angle(),
            link.deformation(),
            link.velocity(),
            link.torque(),
            f64::from(link.is_active()),
            f64::from(link.stiff()),
            link.spring_coefficient(),
            link.damping_coefficient(),
            link.actuator_torque(),
            f64::from(link.compiled_quirks()),
            f64::from(turns),
            last,
            axis.x,
            axis.y,
            axis.z,
        ];
        let [f1, f2] = link.frames_rel();
        for f in [f1, f2, link.visual_model_frame(&bodies[0])] {
            let (p, q) = (f.position, f.rotation);
            v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        for t in link.generalized_torques() {
            v.extend([t.x, t.y, t.z]);
        }
        publish(&v)
    })
}

/// Writes `IntLoadResidual_F` with factor `c` for bodies that are active or not: the torques on body 1 and body 2.
#[no_mangle]
pub extern "C" fn link_rsda_residual(c: f64, active1: bool, active2: bool) -> usize {
    LINK.with_borrow(|(link, _)| {
        let [a, b] = link.load_residual_f(c, [active1, active2]);
        publish(&[a.x, a.y, a.z, b.x, b.y, b.z])
    })
}

/// Writes the 12 × 12 matrix `which` of a link with Jacobians, row by row: 0 `dQ/dx`, 1 `dQ/dv`, 2
/// `LoadKRMMatrices(kfactor, rfactor)`. Zero without Jacobians.
#[no_mangle]
pub extern "C" fn link_rsda_matrix(which: f64, kfactor: f64, rfactor: f64) -> usize {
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

/// `LoadInternalState`. False, unchanged, for turns that are not a whole number of 32 bits or an angle that is not finite.
#[no_mangle]
pub extern "C" fn link_rsda_load_internal_state(turns: f64, last_angle: f64) -> bool {
    f64::from(turns as i32) == turns
        && LINK.with_borrow_mut(|(link, _)| link.load_internal_state(turns as i32, last_angle))
}

/// `ArchiveOut`: writes the bytes of `LinkRsda::write_archive`, one value per byte.
#[no_mangle]
pub extern "C" fn link_rsda_checkpoint() -> usize {
    LINK.with_borrow(|(link, _)| {
        let bytes: Vec<f64> = link.write_archive().into_iter().map(f64::from).collect();
        publish(&bytes)
    })
}

/// `ArchiveIn` from `len` bytes of the shared buffer (at most 1024). False, unchanged, for a damaged archive.
#[no_mangle]
pub extern "C" fn link_rsda_restore(len: usize) -> bool {
    if len > 1024 {
        return false;
    }
    archive_bytes(len)
        .and_then(|b| LinkRsda::read_archive(&b))
        .is_some_and(|restored| {
            LINK.with_borrow_mut(|(link, _)| *link = restored);
            true
        })
}
