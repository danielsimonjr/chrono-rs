//! ChJoint as a standalone object: one joint for each Wasm instance.

use super::{
    geometry::index,
    link_lock::{body, frame, input, BODY_VALUES, FRAME_VALUES},
    links::publish,
};
use crate::{
    joints::WrapperJoint,
    mbs_yaml::description::{BushingData, JointType},
};
use std::cell::RefCell;

const KINDS: [JointType; 8] = [
    JointType::Lock,
    JointType::Spherical,
    JointType::Revolute,
    JointType::Prismatic,
    JointType::Cylindrical,
    JointType::Universal,
    JointType::PointLine,
    JointType::PointPlane,
];

thread_local! {
    static JOINT: RefCell<Option<WrapperJoint>> = const { RefCell::new(None) };
}

fn with(f: impl FnOnce(&mut WrapperJoint) -> bool) -> bool {
    JOINT.with_borrow_mut(|joint| joint.as_mut().is_some_and(f))
}

/// Make the joint of `ChJoint::Type` `kind` (0 to 7) from the shared buffer: the states of the two bodies (19 values each),
/// the joint frame in world axes (7) and, for a `bushing`, K_lin, D_lin, K_rot, D_rot, K_lin_dof, D_lin_dof, K_rot_dof and
/// D_rot_dof. False, with the last joint kept, for an input that [WrapperJoint::new] refuses.
#[no_mangle]
pub extern "C" fn link_joint_create(kind: f64, bushing: bool) -> bool {
    let make = || {
        let kind = *KINDS.get(index(kind)?)?;
        let extra = if bushing { 8 } else { 0 };
        let v = input(2 * BODY_VALUES + FRAME_VALUES + extra)?;
        let bodies = [body(&v), body(&v[BODY_VALUES..])];
        let v = &v[2 * BODY_VALUES..];
        let data = v[FRAME_VALUES..].try_into().ok().map(|v: [f64; 8]| {
            let [k_lin, d_lin, k_rot, d_rot, k_lin_dof, d_lin_dof, k_rot_dof, d_rot_dof] = v;
            BushingData {
                k_lin,
                d_lin,
                k_rot,
                d_rot,
                k_lin_dof,
                d_lin_dof,
                k_rot_dof,
                d_rot_dof,
            }
        });
        WrapperJoint::new(kind, "", bodies, frame(v)?, data.as_ref())
    };
    match make() {
        Some(joint) => {
            JOINT.set(Some(joint));
            true
        }
        None => false,
    }
}

/// `SetTag`: false, unchanged, for a value that is not a 32-bit integer.
#[no_mangle]
pub extern "C" fn link_joint_set_tag(tag: f64) -> bool {
    let id = tag as i32;
    f64::from(id) == tag
        && with(|joint| {
            joint.set_tag(id);
            true
        })
}

/// The force in the axes of the joint frame, as compiled, or by default in those of body 2.
#[no_mangle]
pub extern "C" fn link_joint_quirks(on: bool) -> bool {
    with(|joint| {
        joint.set_compiled_quirks(on);
        true
    })
}

/// `Update` at `time` and the states of the two bodies in the shared buffer (38 values). False, unchanged, as
/// [WrapperJoint::update].
#[no_mangle]
pub extern "C" fn link_joint_update(time: f64) -> bool {
    input(2 * BODY_VALUES).is_some_and(|v| {
        let bodies = [body(&v), body(&v[BODY_VALUES..])];
        with(|joint| joint.update(time, bodies).is_some())
    })
}

/// Take the `len` multipliers of the shared buffer. False, unchanged, as [WrapperJoint::int_state_scatter_reactions].
#[no_mangle]
pub extern "C" fn link_joint_scatter(len: usize) -> bool {
    len <= 6 && input(len).is_some_and(|l| with(|joint| joint.int_state_scatter_reactions(&l)))
}

/// Writes the type, the tag, `IsKinematic`, compiled quirks, `GetPos` and `GetForce` (3 each), then each constraint
/// violation, and returns the count; zero without a joint.
#[no_mangle]
pub extern "C" fn link_joint_state() -> usize {
    JOINT.with_borrow(|joint| {
        let Some(joint) = joint else {
            return 0;
        };
        let (p, f) = (joint.position(), joint.force());
        let mut v = vec![
            f64::from(joint.kind() as u8),
            f64::from(joint.tag()),
            f64::from(joint.is_kinematic()),
            f64::from(joint.compiled_quirks()),
        ];
        v.extend([p.x, p.y, p.z, f.x, f.y, f.z]);
        v.extend(joint.constraint_violation());
        publish(&v)
    })
}

/// `GetAsLink` (`bushing` false): for each row of the kinematic joint its multiplier and its Jacobian (12). `GetAsBushing`
/// (true): the diagonals of the stiffness and of the damping (6 each). Zero for the other element.
#[no_mangle]
pub extern "C" fn link_joint_element(bushing: bool) -> usize {
    JOINT.with_borrow(|joint| {
        let Some(joint) = joint else {
            return 0;
        };
        if bushing {
            return joint.as_bushing().map_or(0, |b| {
                let diagonal = |m: &[[f64; 6]; 6]| -> [f64; 6] { std::array::from_fn(|i| m[i][i]) };
                publish(&[diagonal(&b.stiffness), diagonal(&b.damping)].concat())
            });
        }
        let l = joint.int_state_gather_reactions();
        let n = joint.constraint_violation().len();
        let mut v = Vec::with_capacity(13 * n);
        for j in 0..n {
            let unit: Vec<f64> = (0..n).map(|i| f64::from(i == j)).collect();
            let Some(row) = joint.int_load_residual_cql(&unit, 1.) else {
                return 0;
            };
            v.push(l.get(j).copied().unwrap_or(0.));
            v.extend(row.concat());
        }
        if v.is_empty() {
            return 0;
        }
        publish(&v)
    })
}
