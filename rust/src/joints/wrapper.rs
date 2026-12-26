//! ChJoint: one interface for a kinematic joint and a bushing, as chassis and suspension templates choose between them.

use super::{DirectLink, DirectType, LinkLock, LockBodyState, LockType};
use crate::{
    loads::{Bushing, Response},
    math::{Frame, Vec3},
    mbs_yaml::description::{BushingData, JointType},
    physics::Body,
};

type Matrix6 = [[f64; 6]; 6];

#[derive(Clone, Debug, PartialEq)]
enum Element {
    Lock(Box<LinkLock>),
    Universal(Box<DirectLink>),
    Bushing(Box<Bushing>, [f64; 6]),
}

/// The kinematic joint of a [WrapperJoint].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KinematicLink<'a> {
    Lock(&'a LinkLock),
    Universal(&'a DirectLink),
}

/// ChJoint between body 1 and body 2: a joint of the type, or with [BushingData] a ChLoadBodyBodyBushingGeneric that is
/// stiff where the joint would hold.
#[derive(Clone, Debug, PartialEq)]
pub struct WrapperJoint {
    kind: JointType,
    name: String,
    tag: i32,
    element: Element,
    bodies: [LockBodyState; 2],
    compiled: bool,
}

/// The stiffness and damping of `ChJoint::CreateBushing` in the axes of the joint: translation X, Y, Z, then rotation. None
/// for a joint that slides, which has no bushing.
pub(crate) fn bushing_matrices(kind: JointType, bd: &BushingData) -> Option<[Matrix6; 2]> {
    let free: &[usize] = match kind {
        JointType::Lock => &[],
        JointType::Spherical => &[3, 4, 5],
        JointType::Revolute => &[5],
        JointType::Universal => &[3, 4],
        _ => return None,
    };
    let (mut k, mut d) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..6 {
        (k[i][i], d[i][i]) = if free.contains(&i) {
            (bd.k_rot_dof, bd.d_rot_dof)
        } else if i < 3 {
            (bd.k_lin, bd.d_lin)
        } else {
            (bd.k_rot, bd.d_rot)
        };
    }
    Some([k, d])
}

/// Both bodies as the bushing law reads them.
fn pair(states: &[LockBodyState; 2]) -> Option<[Body; 2]> {
    let body = |s: &LockBodyState| {
        let mut b = Body::new(1., s.position).ok()?;
        b.orientation = s.rotation;
        b.velocity = s.velocity;
        b.angular_velocity = s.rotation.rotate(s.angular_velocity);
        Some(b)
    };
    Some([body(&states[0])?, body(&states[1])?])
}

fn frame(s: &LockBodyState) -> Frame {
    Frame {
        position: s.position,
        rotation: s.rotation,
    }
}

impl WrapperJoint {
    /// `ChJoint(type, name, body1, body2, joint_frame, bushing_data)` with the frame in world axes. None for an invalid
    /// body, frame or coefficient, and for a bushing of a prismatic, cylindrical, point-line or point-plane joint.
    pub fn new(
        kind: JointType,
        name: &str,
        bodies: [LockBodyState; 2],
        joint_frame: Frame,
        bushing: Option<&BushingData>,
    ) -> Option<Self> {
        let [b1, b2] = &bodies;
        if !b1.valid() || !b2.valid() {
            return None;
        }
        let element = if let Some(data) = bushing {
            let [k, d] = bushing_matrices(kind, data)?;
            let mount = Bushing::new(0, 1, joint_frame, k, d, &pair(&bodies)?)?;
            Element::Bushing(Box::new(mount), [0.; 6])
        } else if kind == JointType::Universal {
            let frames = [frame(b1), frame(b2)];
            let link = DirectLink::from_frame(DirectType::Universal, frames, joint_frame, 0.)?;
            Element::Universal(Box::new(link))
        } else {
            let mut link = LinkLock::with_type(match kind {
                JointType::Lock => LockType::Lock,
                JointType::Spherical => LockType::Spherical,
                JointType::Revolute => LockType::Revolute,
                JointType::Prismatic => LockType::Prismatic,
                JointType::Cylindrical => LockType::Cylindrical,
                JointType::PointLine => LockType::PointLine,
                JointType::PointPlane => LockType::PointPlane,
                JointType::Universal => return None,
            });
            if !link.initialize(b1, b2, joint_frame) {
                return None;
            }
            Element::Lock(Box::new(link))
        };
        let mut joint = Self {
            kind,
            name: name.to_owned(),
            tag: -1,
            element,
            bodies,
            compiled: false,
        };
        joint.update(0., bodies)?;
        Some(joint)
    }

    /// `GetTypeString`: "lock", "spherical", "revolute", "prismatic", "cylindrical", "universal", "point-line" or
    /// "point-plane".
    pub fn type_string(kind: JointType) -> &'static str {
        match kind {
            JointType::Lock => "lock",
            JointType::Spherical => "spherical",
            JointType::Revolute => "revolute",
            JointType::Prismatic => "prismatic",
            JointType::Cylindrical => "cylindrical",
            JointType::Universal => "universal",
            JointType::PointLine => "point-line",
            JointType::PointPlane => "point-plane",
        }
    }

    /// The type of the joint.
    pub fn kind(&self) -> JointType {
        self.kind
    }

    /// The name given to [Self::new].
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The tag of the joint or bushing; −1 until it is set.
    pub fn tag(&self) -> i32 {
        self.tag
    }

    /// `SetTag`.
    pub fn set_tag(&mut self, tag: i32) {
        self.tag = tag;
    }

    /// Whether [Self::force] of a turned joint is in the axes of the joint frame, as compiled, and not in the axes of
    /// body 2, as `ChJoint::GetForce` documents.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// See [Self::compiled_quirks].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled = on;
    }

    /// `Update` of the joint or bushing at the states of the bodies. None, unchanged, for an invalid state or a result
    /// that is not finite.
    pub fn update(&mut self, time: f64, bodies: [LockBodyState; 2]) -> Option<()> {
        let [b1, b2] = &bodies;
        if !time.is_finite() || !b1.valid() || !b2.valid() {
            return None;
        }
        match &mut self.element {
            Element::Lock(link) => link.update(time, b1, b2)?,
            Element::Universal(link) => link.update([frame(b1), frame(b2)])?,
            Element::Bushing(mount, wrench) => {
                let Response { wrench: w, .. } = mount.response(&pair(&bodies)?)?;
                if !w.iter().all(|v| v.is_finite()) {
                    return None;
                }
                *wrench = w;
            }
        }
        self.bodies = bodies;
        Some(())
    }

    /// Take the multipliers of a kinematic joint, one for each row of [Self::constraint_violation], for [Self::force].
    /// False, unchanged, for a bushing, another count or a value that is not finite.
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) -> bool {
        match &mut self.element {
            Element::Lock(link) => link.int_state_scatter_reactions(l),
            Element::Universal(link) => link.int_state_scatter_reactions(l),
            Element::Bushing(..) => false,
        }
    }

    /// The multipliers of a kinematic joint as last taken; empty for a bushing.
    pub fn int_state_gather_reactions(&self) -> Vec<f64> {
        match &self.element {
            Element::Lock(link) => link.int_state_gather_reactions(),
            Element::Universal(link) => link.int_state_gather_reactions().to_vec(),
            Element::Bushing(..) => Vec::new(),
        }
    }

    /// `IntLoadResidual_CqL` of a kinematic joint at the last update: `c` times the loads of the multipliers `l` on body 1
    /// and body 2 (force in world axes, torque in body axes). None for a bushing or another count.
    pub fn int_load_residual_cql(&self, l: &[f64], c: f64) -> Option<[[f64; 6]; 2]> {
        let [b1, b2] = &self.bodies;
        match &self.element {
            Element::Lock(link) => link.int_load_residual_cql(l, c, b1, b2),
            Element::Universal(link) => link.int_load_residual_cql(l, c),
            Element::Bushing(..) => None,
        }
    }

    /// The joint frame on body 2, in the axes of the body.
    fn frame2(&self) -> Frame {
        match &self.element {
            Element::Lock(link) => link.marker_frames()[1],
            Element::Universal(link) => link.frames_rel()[1],
            Element::Bushing(mount, _) => mount.local_b,
        }
    }

    /// `GetPos`: the joint point on body 2, in world axes.
    pub fn position(&self) -> Vec3 {
        frame(&self.bodies[1]).transform_point(self.frame2().position)
    }

    /// `GetConstraintViolation`: C of each row, empty for a bushing.
    pub fn constraint_violation(&self) -> Vec<f64> {
        match &self.element {
            Element::Lock(link) => link.constraint_violation().to_vec(),
            Element::Universal(link) => link.constraint_violation(),
            Element::Bushing(..) => Vec::new(),
        }
    }

    /// `GetForce`: the force of the joint or bushing on body 2, in the axes of body 2, in N; see
    /// [Self::compiled_quirks].
    pub fn force(&self) -> Vec3 {
        let force = match &self.element {
            Element::Lock(link) => link.reaction2().0,
            Element::Universal(link) => link.reaction2().force,
            Element::Bushing(_, w) => Vec3::new(w[0], w[1], w[2]),
        };
        if self.compiled {
            force
        } else {
            self.frame2().rotation.rotate(force)
        }
    }

    /// `IsKinematic`: false for a bushing.
    pub fn is_kinematic(&self) -> bool {
        !matches!(self.element, Element::Bushing(..))
    }

    /// `GetAsLink`: None for a bushing.
    pub fn as_link(&self) -> Option<KinematicLink<'_>> {
        match &self.element {
            Element::Lock(link) => Some(KinematicLink::Lock(link)),
            Element::Universal(link) => Some(KinematicLink::Universal(link)),
            Element::Bushing(..) => None,
        }
    }

    /// `GetAsBushing`: None for a kinematic joint. Its bodies are 0 and 1.
    pub fn as_bushing(&self) -> Option<&Bushing> {
        match &self.element {
            Element::Bushing(mount, _) => Some(mount),
            _ => None,
        }
    }
}
