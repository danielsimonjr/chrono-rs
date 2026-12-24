//! Loads on `ChNodeFEAxyzrot` nodes from ChLoadsNodeXYZRot.h: a world force and torque on one node
//! (`ChLoadNodeXYZRot`, `ChLoadNodeXYZRotForceAbs`) and the four bushings between two nodes
//! (`ChLoadNodeXYZRotNodeXYZRot*`) or between a node and a rigid body (`ChLoadNodeXYZRotBody*`).
//!
//! A node state is a [`State`] of [`crate::beam::euler`]: world position and velocity, the rotation of the node axes and
//! the angular velocity in node axes. The bushing laws are those of [`Bushing`] (ChLoadsBody.cpp), applied to two
//! rigid frames built from the node states. Forces are in newtons, torques in newton metres, lengths in metres and
//! angles in radians.
//!
//! The generalized force `Q` follows `ChLoadCustom::load_Q`: per node, the force in world axes, then the torque in
//! the axes of that node (or body). Each [`NodeBushing::evaluate`] is one `ComputeQ` call: a plastic bushing moves
//! its history there, as the C++ class does.

use crate::{
    beam::euler::{Load, State},
    loads::{Bushing, Matrix6, Modulation},
    math::{Frame, Quat, Vec3},
    physics::Body,
};

/// Generalized force on one node: world force, then the torque in node axes.
pub type NodeQ = [f64; 6];

fn valid_state(node: &State) -> bool {
    node.position.is_finite()
        && node.velocity.is_finite()
        && node.spin.is_finite()
        && node.rotation.is_finite()
        && node.rotation.norm() >= f64::MIN_POSITIVE
}

/// A node state with the given pose and motion. The angular velocity `spin` is in node axes.
pub fn node_state(position: Vec3, rotation: Quat, velocity: Vec3, spin: Vec3) -> State {
    State {
        position,
        rotation,
        velocity,
        spin,
        reaction: Load::default(),
    }
}

/// `ChLoadNodeXYZRot::ComputeQ` for a force and a torque in world axes: `Q = [F, Rᵀ T]`.
pub fn node_generalized_force(node: &State, force: Vec3, torque: Vec3) -> Option<NodeQ> {
    if !valid_state(node) || !force.is_finite() || !torque.is_finite() {
        return None;
    }
    let local = node.rotation.conjugate().rotate(torque);
    let q = [force.x, force.y, force.z, local.x, local.y, local.z];
    q.iter().all(|v| v.is_finite()).then_some(q)
}

/// `ChLoadNodeXYZRot` with a force law: `law` receives the node state and returns the force and the torque in world
/// axes, as `ComputeForceTorque` does. Returns `Q`, the force and the torque.
pub fn node_load(
    node: &State,
    law: impl FnOnce(&State) -> (Vec3, Vec3),
) -> Option<(NodeQ, Vec3, Vec3)> {
    if !valid_state(node) {
        return None;
    }
    let (force, torque) = law(node);
    Some((node_generalized_force(node, force, torque)?, force, torque))
}

/// `ChLoadNodeXYZRotForceAbs`: a world force `force` (the base of `SetForceBase`) times a modulation of time, without
/// torque. The default modulation is `ChFunctionConst(1)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeForce {
    pub force: Vec3,
    pub modulation: Modulation,
}

impl NodeForce {
    /// `SupportsCheckpoint` of `ChLoadNodeXYZRot`: true. The load is a value; a copy restores it.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    pub fn new(force: Vec3) -> Self {
        Self {
            force,
            modulation: Modulation::Constant(1.),
        }
    }

    /// `GetForce` after `Update(time)`: the base force times the modulation.
    pub fn force(&self, time: f64) -> Option<Vec3> {
        let f = self.force * self.modulation.value(time)?;
        f.is_finite().then_some(f)
    }

    /// `Q` after `Update(time)`.
    pub fn generalized(&self, node: &State, time: f64) -> Option<NodeQ> {
        node_generalized_force(node, self.force(time)?, Vec3::ZERO)
    }
}

/// Force law of a bushing, in the axes of the application frame on the second participant. The generic law holds two
/// 6×6 matrices inline so that a law stays `Copy`.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NodeBushingLaw {
    /// `*BushingSpherical`: element-wise `k ∘ x + d ∘ ẋ`, no torque.
    Spherical { stiffness: Vec3, damping: Vec3 },
    /// `*BushingPlastic`: the spherical law with box capping at `yield_force`, without hardening. Requires positive
    /// stiffness and yield force on each axis and non-negative damping.
    Plastic {
        stiffness: Vec3,
        damping: Vec3,
        yield_force: Vec3,
    },
    /// `*BushingMate`: the spherical law plus `kr ∘ θ + dr ∘ ω` on the rotation vector of the relative rotation.
    Mate {
        stiffness: Vec3,
        damping: Vec3,
        rotational_stiffness: Vec3,
        rotational_damping: Vec3,
    },
    /// `*BushingGeneric`: `K s + D ṡ` on the six relative coordinates, rows and columns translation XYZ then
    /// rotation XYZ.
    Generic {
        stiffness: Matrix6,
        damping: Matrix6,
    },
}

impl NodeBushingLaw {
    /// The 6×6 stiffness and damping matrices of the law and its yield force: `GetStiffness`, `GetDamping`,
    /// `GetRotationalStiffness` and `GetRotationalDamping` are their diagonals, `GetStiffnessMatrix` and
    /// `GetDampingMatrix` the matrices, `GetYield` the force (plastic law only).
    pub fn matrices(self) -> (Matrix6, Matrix6, Option<Vec3>) {
        let mut k = [[0.; 6]; 6];
        let mut d = [[0.; 6]; 6];
        let diagonal = |m: &mut Matrix6, start: usize, v: Vec3| {
            for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                m[start + i][start + i] = x;
            }
        };
        match self {
            Self::Spherical { stiffness, damping } => {
                diagonal(&mut k, 0, stiffness);
                diagonal(&mut d, 0, damping);
                (k, d, None)
            }
            Self::Plastic {
                stiffness,
                damping,
                yield_force,
            } => {
                diagonal(&mut k, 0, stiffness);
                diagonal(&mut d, 0, damping);
                (k, d, Some(yield_force))
            }
            Self::Mate {
                stiffness,
                damping,
                rotational_stiffness,
                rotational_damping,
            } => {
                diagonal(&mut k, 0, stiffness);
                diagonal(&mut d, 0, damping);
                diagonal(&mut k, 3, rotational_stiffness);
                diagonal(&mut d, 3, rotational_damping);
                (k, d, None)
            }
            Self::Generic { stiffness, damping } => (stiffness, damping, None),
        }
    }
}

/// The second participant of a bushing: another node (`ChLoadNodeXYZRotNodeXYZRot*`) or a rigid body
/// (`ChLoadNodeXYZRotBody*`). The body pose is that of its center of mass.
#[derive(Clone, Copy, Debug)]
pub enum Partner<'a> {
    Node(&'a State),
    Body(&'a Body),
}

impl Partner<'_> {
    fn body(self) -> Option<Body> {
        match self {
            Self::Node(node) => node_body(node),
            Self::Body(body) => Some(body.clone()),
        }
    }
}

fn node_body(node: &State) -> Option<Body> {
    if !valid_state(node) {
        return None;
    }
    let mut body = Body::new(1., node.position).ok()?;
    body.orientation = node.rotation;
    body.velocity = node.velocity;
    body.angular_velocity = node.rotation.rotate(node.spin);
    Some(body)
}

/// One `ComputeQ` of a bushing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeBushingEvaluation {
    /// Node A, then B: world force and the torque in the axes of each participant.
    pub q: [f64; 12],
    /// `GetForce`: the force on B in the axes of its application frame.
    pub force: Vec3,
    /// `GetTorque`: the torque on B in the axes of its application frame.
    pub torque: Vec3,
    /// `GetAbsoluteFrameA` and `GetAbsoluteFrameB`.
    pub frame_a: Frame,
    pub frame_b: Frame,
}

/// A bushing between node A and a partner B, `ChLoadNodeXYZRotNodeXYZRotBushing*` or `ChLoadNodeXYZRotBodyBushing*`.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeBushing {
    law: NodeBushingLaw,
    bushing: Bushing,
}

impl NodeBushing {
    /// The constructor: `frame` is the world application frame, stored in the axes of A and B at their current poses.
    /// Rejects non-finite input, a non-unit frame rotation and the plastic coefficients that [`Bushing::valid`]
    /// rejects: the C++ class divides by a zero stiffness and caps at a negative yield force.
    pub fn new(law: NodeBushingLaw, frame: Frame, a: &State, b: Partner<'_>) -> Option<Self> {
        let pair = [node_body(a)?, b.body()?];
        let (stiffness, damping, yield_force) = law.matrices();
        let mut bushing = Bushing::new(0, 1, frame, stiffness, damping, &pair)?;
        bushing.yield_force = yield_force;
        bushing.valid(&pair).then_some(Self { law, bushing })
    }

    pub fn law(&self) -> NodeBushingLaw {
        self.law
    }

    /// `SupportsCheckpoint`: true. The bushing is a value; a clone holds its whole state, plastic history included,
    /// and restores it by assignment.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `SetStiffness`, `SetDamping`, `SetYield`, `SetRotationalStiffness`, `SetRotationalDamping`,
    /// `SetStiffnessMatrix` and `SetDampingMatrix` in one call. The kind of law cannot change; a rejected law keeps the
    /// bushing unchanged.
    pub fn set_law(&mut self, law: NodeBushingLaw) -> bool {
        if std::mem::discriminant(&law) != std::mem::discriminant(&self.law) {
            return false;
        }
        let (stiffness, damping, yield_force) = law.matrices();
        let mut next = self.bushing.clone();
        next.stiffness = stiffness;
        next.damping = damping;
        next.yield_force = yield_force;
        if !self.check(&next) {
            return false;
        }
        self.law = law;
        self.bushing = next;
        true
    }

    fn check(&self, bushing: &Bushing) -> bool {
        let unit = Body::new(1., Vec3::ZERO).ok();
        unit.is_some_and(|u| bushing.valid(&[u.clone(), u]))
    }

    /// `GetApplicationFrameA` and `GetApplicationFrameB`, in the axes of A and B.
    pub fn application_frames(&self) -> (Frame, Frame) {
        (self.bushing.local_a, self.bushing.local_b)
    }

    /// `SetApplicationFrameA` and `SetApplicationFrameB`. Rejects a non-unit rotation and keeps the old frames.
    pub fn set_application_frames(&mut self, a: Frame, b: Frame) -> bool {
        let mut next = self.bushing.clone();
        next.local_a = a;
        next.local_b = b;
        if !self.check(&next) {
            return false;
        }
        self.bushing = next;
        true
    }

    /// `GetNeutralForce`, `GetNeutralTorque` and `NeutralDisplacement` of the generic bushing.
    pub fn neutral(&self) -> (Vec3, Vec3, Frame) {
        let p = self.bushing.preload;
        (
            Vec3::new(p[0], p[1], p[2]),
            Vec3::new(p[3], p[4], p[5]),
            self.bushing.neutral,
        )
    }

    /// `SetNeutralForce`, `SetNeutralTorque` and `NeutralDisplacement`, which only the generic bushing has. The force
    /// and torque are subtracted from the elastic wrench; the displacement is added to the relative position and
    /// post-multiplies the relative rotation. Rejected for other laws and for a non-unit rotation.
    pub fn set_neutral(&mut self, force: Vec3, torque: Vec3, displacement: Frame) -> bool {
        if !matches!(self.law, NodeBushingLaw::Generic { .. }) {
            return false;
        }
        let mut next = self.bushing.clone();
        next.preload = [force.x, force.y, force.z, torque.x, torque.y, torque.z];
        next.neutral = displacement;
        if !self.check(&next) {
            return false;
        }
        self.bushing = next;
        true
    }

    /// `GetPlasticDeformation`: zero unless the law is plastic.
    pub fn plastic_deformation(&self) -> Vec3 {
        self.bushing.plastic
    }

    /// The force and torque of the current states without moving the plastic history.
    pub fn response(&self, a: &State, b: Partner<'_>) -> Option<NodeBushingEvaluation> {
        self.trial(a, b).map(|(e, _)| e)
    }

    /// `ComputeQ` at the given states. A plastic law commits its new history, as each C++ call does; a rejected call
    /// keeps it.
    pub fn evaluate(&mut self, a: &State, b: Partner<'_>) -> Option<NodeBushingEvaluation> {
        let (evaluation, plastic) = self.trial(a, b)?;
        self.bushing.plastic = plastic;
        Some(evaluation)
    }

    /// The terms of one step of `ChTimestepperEulerImplicitLinearized` with the bushing between two nodes in a
    /// `ChLoadContainer`: `Q` at the states, the matrix `dt R + dt² K` of the forward differences of 1e-8 of
    /// `ChLoadCustomMultiple::ComputeJacobian` (`R = -dQ/dv`, `K = -dQ/dx`, both computed in `ChLoadBase::Update`)
    /// and the trial plastic deformation. The compiled load applies the `Q` of its last `ComputeQ` call, at the angular
    /// velocity of B (node axes, z) plus 1e-8 rad/s, because `ChLoadBase::Update` (ChLoad.cpp:45-51) does not evaluate
    /// `Q` again after the Jacobian. That change is observable: GetContactForce of a stepped ChShaftsElasticGear shows
    /// it (tests/shafts_elastic_gear_step.rs), and a damper turns a body at rest by it (tests/loads_update_state.rs).
    /// [crate::loads::Bushing::compiled_quirks] applies `Q` there; the node bushing leaves that option false, so `Q` is
    /// at the state.
    pub(crate) fn step_terms(
        &self,
        a: &State,
        b: &State,
        dt: f64,
    ) -> Option<([f64; 12], [[f64; 12]; 12], Vec3)> {
        let pair = [node_body(a)?, node_body(b)?];
        let terms = self.bushing.implicit_terms(&pair, dt)?;
        let (q, plastic) = self.bushing.generalized(&pair)?;
        terms
            .matrix
            .iter()
            .flatten()
            .all(|x| x.is_finite())
            .then_some((q, terms.matrix, plastic))
    }

    pub(crate) fn commit_plastic(&mut self, plastic: Vec3) {
        self.bushing.plastic = plastic;
    }

    fn trial(&self, a: &State, b: Partner<'_>) -> Option<(NodeBushingEvaluation, Vec3)> {
        let pair = [node_body(a)?, b.body()?];
        let response = self.bushing.response(&pair)?;
        let (q, plastic) = self.bushing.generalized(&pair)?;
        let w = response.wrench;
        let evaluation = NodeBushingEvaluation {
            q,
            force: Vec3::new(w[0], w[1], w[2]),
            torque: Vec3::new(w[3], w[4], w[5]),
            frame_a: pair[0].frame() * self.bushing.local_a,
            frame_b: pair[1].frame() * self.bushing.local_b,
        };
        Some((evaluation, plastic))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(p: Vec3) -> State {
        node_state(p, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO)
    }

    #[test]
    fn force_abs_scales_and_has_no_torque() {
        let mut f = NodeForce::new(Vec3::new(1., -2., 0.5));
        f.modulation = Modulation::Ramp {
            intercept: 0.5,
            slope: 2.,
        };
        let q = f.generalized(&node(Vec3::X), 0.25).unwrap();
        assert_eq!(q, [1., -2., 0.5, 0., 0., 0.]);
        assert!(f.generalized(&node(Vec3::X), f64::NAN).is_none());
    }

    #[test]
    fn torque_goes_to_node_axes() {
        let mut n = node(Vec3::ZERO);
        n.rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        let q = node_generalized_force(&n, Vec3::ZERO, Vec3::X).unwrap();
        assert!((q[3]).abs() < 1e-15 && (q[4] + 1.).abs() < 1e-15);
    }

    #[test]
    fn rejections_keep_the_bushing() {
        let law = NodeBushingLaw::Plastic {
            stiffness: Vec3::new(1., 1., 1.),
            damping: Vec3::ZERO,
            yield_force: Vec3::new(1., 1., 1.),
        };
        let (a, b) = (node(Vec3::X), node(Vec3::ZERO));
        let mut bushing = NodeBushing::new(law, Frame::IDENTITY, &a, Partner::Node(&b)).unwrap();
        let before = bushing.clone();
        let zero = NodeBushingLaw::Plastic {
            stiffness: Vec3::new(0., 1., 1.),
            damping: Vec3::ZERO,
            yield_force: Vec3::new(1., 1., 1.),
        };
        assert!(!bushing.set_law(zero));
        assert!(NodeBushing::new(zero, Frame::IDENTITY, &a, Partner::Node(&b)).is_none());
        assert!(!bushing.set_law(NodeBushingLaw::Spherical {
            stiffness: Vec3::ZERO,
            damping: Vec3::ZERO
        }));
        assert!(!bushing.set_neutral(Vec3::X, Vec3::ZERO, Frame::IDENTITY));
        let bad = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        };
        assert!(!bushing.set_application_frames(bad, Frame::IDENTITY));
        let mut moved = a;
        moved.position = Vec3::new(f64::NAN, 0., 0.);
        assert!(bushing.evaluate(&moved, Partner::Node(&b)).is_none());
        assert_eq!(bushing, before);
        // A displacement of 3 along x caps at the yield force 1 and leaves a plastic deformation of 2.
        moved.position = Vec3::X * 4.;
        let e = bushing.evaluate(&moved, Partner::Node(&b)).unwrap();
        assert_eq!(e.force.x, 1.);
        assert_eq!(bushing.plastic_deformation(), Vec3::X * 2.);
    }
}
