//! What `ChOutput` writes for the bodies, links and mesh nodes of a system.
use crate::{
    chrono_io::output::{BodyState, FrameState, JointState},
    joints::{
        wrapper::{KinematicLink, WrapperJoint},
        AnchorReaction, LockBodyState,
    },
    math::{Frame, Quat, Vec3, Wrench},
    physics::Body,
};

/// `ChFrameMoving` accelerations of the COM frame of a body: of the position
/// (m/s²) and the second derivative of the quaternion (1/s²).
pub(crate) type Accelerations = (Vec3, Quat);

fn add(a: Quat, b: Quat) -> Quat {
    Quat::new(a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z)
}

fn pure(v: Vec3) -> Quat {
    Quat::new(0., v.x, v.y, v.z)
}

pub(crate) fn accelerations(b: &Body) -> Accelerations {
    let q = b.orientation;
    let rate = pure(b.angular_velocity * 0.5) * q;
    let second = add(
        pure(b.angular_acceleration * 0.5) * q,
        pure(b.angular_velocity * 0.5) * rate,
    );
    (b.acceleration, second)
}

/// The reference frame accelerations that ChBodyAuxRef::Update computes at
/// the current pose and velocity of `b` from the stored COM accelerations.
fn reference_accelerations(b: &Body, (linear, second): Accelerations) -> (Vec3, Vec3) {
    let q = b.orientation;
    let rate = pure(b.angular_velocity * 0.5) * q;
    // The reference origin in the COM frame.
    let p = q
        .conjugate()
        .rotate(b.reference_moving_frame().frame.position - b.position);
    let bent = (second * pure(p) * q.conjugate()).vector() * 2.;
    let turned = (rate * pure(p) * rate.conjugate()).vector() * 2.;
    (
        linear + bent + turned,
        (second * q.conjugate()).vector() * 2.,
    )
}

/// What ChOutput::WriteBodies takes from a body; `stale` holds the COM
/// accelerations of its last ChBodyAuxRef::Update when compiled.
pub(crate) fn body_state(b: &Body, stale: Option<Accelerations>) -> BodyState {
    let moving = b.reference_moving_frame();
    let (ref_acc, ref_ang_acc) = match stale {
        Some(stale) => reference_accelerations(b, stale),
        None => (moving.acceleration, b.angular_acceleration),
    };
    let turning = |lin_vel, lin_acc, ang_acc, frame: Frame| FrameState {
        pos: frame.position,
        rot: frame.rotation,
        lin_vel,
        ang_vel: b.angular_velocity,
        lin_acc,
        ang_acc,
    };
    BodyState {
        id: b.identifier() as i32,
        name: b.name().into_owned(),
        com: turning(
            b.velocity,
            b.acceleration,
            b.angular_acceleration,
            Frame::new(b.position, b.orientation),
        ),
        reference: turning(moving.velocity, ref_acc, ref_ang_acc, moving.frame),
    }
}

/// A body as the wrapper of a joint reads it.
pub(crate) fn lock_state(b: &Body) -> LockBodyState {
    let local = |v: Vec3| b.orientation.conjugate().rotate(v);
    LockBodyState {
        position: b.position,
        rotation: b.orientation,
        velocity: b.velocity,
        angular_velocity: local(b.angular_velocity),
        acceleration: b.acceleration,
        angular_acceleration: local(b.angular_acceleration),
    }
}

/// `ChOutput::WriteJoints` of a kinematic joint: the reactions `loads` (world axes, on body 1 and body 2; zero before the
/// first step) in the axes of the link frames, and the violation of each row. `joint` gives the link frames.
pub(crate) fn joint_state(
    id: i32,
    mut joint: WrapperJoint,
    bodies: [&Body; 2],
    loads: Option<[AnchorReaction; 2]>,
    multipliers: Option<&[f64]>,
) -> Option<JointState> {
    joint.update(0., bodies.map(lock_state))?;
    if let Some(rows) = multipliers {
        // Scatter the floating solver multipliers at the new pose,
        // then shift the opposite wrench between markers as ChLink::GetReaction1 does.
        joint.int_state_scatter_reactions(rows).then_some(())?;
        let (first, second) = match joint.as_link()? {
            KinematicLink::Universal(link) => (link.reaction1(), link.reaction2()),
            KinematicLink::Lock(link) => {
                let markers = link.marker_frames();
                let absolute =
                    |i: usize| Frame::new(bodies[i].position, bodies[i].orientation) * markers[i];
                let (force2, torque2) = link.reaction2();
                let opposite = absolute(1).transform_wrench(Wrench {
                    force: -force2,
                    torque: -torque2,
                });
                let first = absolute(0).inverse_transform_wrench(opposite);
                (
                    first,
                    Wrench {
                        force: force2,
                        torque: torque2,
                    },
                )
            }
        };
        return Some(JointState {
            source: None,
            id,
            name: joint.name().to_owned(),
            force1: first.force,
            torque1: first.torque,
            force2: second.force,
            torque2: second.torque,
            violations: joint.constraint_violation(),
        });
    }
    let frames = match joint.as_link()? {
        KinematicLink::Lock(link) => link.marker_frames(),
        KinematicLink::Universal(link) => link.frames_rel(),
    };
    let local = |side: usize, v: Vec3| {
        let axes = bodies[side].orientation * frames[side].rotation;
        axes.conjugate().rotate(v)
    };
    let part = |side: usize| {
        loads.as_ref().map_or([Vec3::ZERO; 2], |l| {
            [local(side, l[side].force), local(side, l[side].torque)]
        })
    };
    let ([force1, torque1], [force2, torque2]) = (part(0), part(1));
    Some(JointState {
        source: None,
        id,
        name: joint.name().to_owned(),
        force1,
        torque1,
        force2,
        torque2,
        violations: joint.constraint_violation(),
    })
}
