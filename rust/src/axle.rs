//! Rigid and independent suspension assemblies for wheeled vehicles.
//! The suspension frame is aligned with the chassis, X forward, Y left, Z up.
//! All dynamical state lives in the regular rigid and shaft systems.
use crate::{
    coupled::{Coupling, Couplings},
    joints::{Joint, Rotation},
    loads,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};
use std::f64::consts::FRAC_PI_2;

mod double;
pub(crate) use double::pivot_matrix;
pub use double::{ControlArm, DoubleAxle, DoubleSpec, Element, PivotSpec, Tierod, TierodSpec};
mod generic;
pub use generic::{GenericAxle, GenericSpec};
mod guided;
mod json;
pub use guided::{
    AxleGuidance, DeDion, DeDionSpec, GuidanceSpec, GuidedAxle, GuidedSpec, Panhard, PanhardBar,
    PanhardSpec, PanhardSupport,
};
mod leaf;
pub use leaf::{LeafAxle, LeafElement, LeafSpec, ToeBar, ToeBarSpec};
mod sae;
pub use sae::{SaeAxle, SaeBody, SaeSide, SaeSpec};
mod multi;
pub use multi::{MultiLinkAxle, MultiLinkRod, MultiLinkSpec};
mod single;
pub use single::{SingleArm, SingleAxle, SingleSpec};
mod solid;
pub use solid::{SolidAxle, SolidLink, SolidSpec};
mod strut;
pub use strut::{StrutAxle, StrutBody, StrutElement, StrutSpec};
mod semi;
pub use semi::{SemiArm, SemiAxle, SemiSpec};
mod three;
pub use three::{SideLink, ThreeLinkAxle, ThreeLinkSpec, TrailingArm};
mod truck;
pub use truck::{TruckAxle, TruckBody, TruckLink, TruckSpec, TruckSteering, TruckSteeringSpec};
mod reduced;
pub use reduced::{Arm, ReducedAxle, ReducedSpec, Shock, Upright};
mod getters;
pub use getters::Getter;
mod logs;
pub use logs::NamedViolation;
mod query;
pub use query::{tsda_query, ForceRsda, ForceTsda, PartInertia, Template, TsdaQuery};
mod shapes;
pub use shapes::{LinkShape, VisualBox, VisualCylinder, VisualLink, VisualShapes, VisualSphere};

/// Left spindle. The right spindle mirrors its center across the XZ plane.
/// Radius and width describe visualization only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spindle {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub width: f64,
}

/// Axle tube with a longitudinal pivot. Both points use suspension coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tube {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub pin: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidAxleSpec {
    pub spindle: Spindle,
    /// Shaft inertia on each side in kg·m².
    pub axle_inertia: f64,
    /// Omit to attach the spindle hinges directly to the chassis.
    pub tube: Option<Tube>,
}

/// Component IDs in left, right order. Save these alongside the checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidAxle {
    pub spindles: [usize; 2],
    /// Revolute joint IDs for simple brakes.
    pub hubs: [usize; 2],
    /// Input IDs for a driveline or shaft brakes.
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub tube: Option<usize>,
    pub pin: Option<usize>,
    /// Separation of spindle centers in metres.
    pub track: f64,
}

fn positive(values: &[f64]) -> bool {
    values.iter().all(|&v| v.is_finite() && v > 0.)
}

impl Spindle {
    pub fn valid(&self) -> bool {
        self.com.is_finite()
            && positive(&[
                self.mass,
                self.radius,
                self.width,
                self.inertia.x,
                self.inertia.y,
                self.inertia.z,
                2. * self.com.y,
            ])
    }
}

// The spindle builder and coupling convention are shared by the suspension
// models. Positions in the input files always describe the left side.
struct Mount<'a> {
    base: &'a Body,
    location: Vec3,
    spindle: Spindle,
    axle_inertia: f64,
}

/// The joint of a spindle hub ([Mount::add_hub_joined]).
#[derive(Clone, Copy, PartialEq, Eq)]
enum HubJoint {
    /// ChLinkLockRevolute(spindle, support), as most suspension templates build it.
    SpindleFirst,
    /// ChLinkLockRevolute(support, spindle), as ChRigidSuspension and ChRigidPinnedAxle build it.
    SupportFirst,
}

#[derive(Clone, Copy)]
struct Hub {
    spindle: usize,
    joint: usize,
    shaft: Shaft,
}

/// Kinematics at a reference frame expressed in the physical body's local
/// coordinates. Only use this copy to place parts and set initial velocities.
/// The actual body and its principal inertia frame stay in the system.
fn reference_base(base: &Body, reference: crate::math::Frame) -> Option<Body> {
    base.validate().ok()?;
    if reference == crate::math::Frame::IDENTITY {
        return Some(base.clone());
    }
    if !reference.position.is_finite()
        || !reference.rotation.is_finite()
        || reference.rotation.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    let pose = base.frame() * reference;
    let mut origin = base.clone();
    origin.position = pose.position;
    origin.orientation = pose.rotation;
    if !base.fixed {
        origin.velocity = base.point_velocity(reference.position);
    }
    origin.validate().ok()?;
    Some(origin)
}

/// The body-local coordinates of a point given in the frame `reference` of [reference_base].
fn on_body(reference: crate::math::Frame, point: Vec3) -> Vec3 {
    if reference == crate::math::Frame::IDENTITY {
        point
    } else {
        reference.transform_point(point)
    }
}

fn mirror(point: Vec3, side: f64) -> Vec3 {
    Vec3::new(point.x, side * point.y, point.z)
}

/// The types of ChJoint (ChJoint::Type) that a suspension template may build as a bushing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum JointType {
    Lock,
    Spherical,
    Revolute,
    Universal,
}

impl JointType {
    /// The stiffness or damping diagonal of ChJoint::CreateBushing from the linear, rotational and free rotational
    /// value (BushingData K_lin, K_rot, K_rot_dof or D_lin, D_rot, D_rot_dof): the free rotations of the joint, about
    /// all axes of a spherical, Z of a revolute and X and Y of a universal, take the free value.
    pub(crate) fn bushing_matrix(self, [linear, rotation, free]: [f64; 3]) -> loads::Matrix6 {
        let turn = match self {
            Self::Lock => [rotation; 3],
            Self::Spherical => [free; 3],
            Self::Revolute => [rotation, rotation, free],
            Self::Universal => [free, free, rotation],
        };
        let mut matrix = [[0.; 6]; 6];
        for i in 0..3 {
            matrix[i][i] = linear;
            matrix[i + 3][i + 3] = turn[i];
        }
        matrix
    }
}

/// ChLinkLockRevolute(body1, body2) about a world axis through a point. The templates choose the X axis of the marker,
/// which does not change the constraint.
fn lock_hinge(a: usize, b: usize, point: Vec3, axis: Vec3, bodies: &[Body]) -> Option<Joint> {
    if !axis.is_finite() || !axis.norm().is_normal() {
        return None;
    }
    let z = axis.normalized();
    let y = z
        .cross(if z.x.abs() < 0.6 { Vec3::X } else { Vec3::Y })
        .normalized();
    let frame = Frame::new(point, Quat::from_axes(y.cross(z), y, z));
    Joint::lock_revolute(a, b, frame, bodies)
}

/// One ChJoint of a template (ChJoint::ChJoint(type, name, body1, body2, frame, bushing data)): without bushing data
/// the kinematic link of ChJoint::CreateLink (ChLinkLockLock, ChLinkLockRevolute, ChLinkLockSpherical or
/// ChLinkUniversal on `frame`),
/// with bushing data a ChLoadBodyBodyBushingGeneric on `frame` with the diagonals of [JointType::bushing_matrix].
/// Returns the joint ID or the bushing ID ([System::bushing]); the other is None. None when a body or the frame is
/// invalid.
pub(crate) fn add_vehicle_joint(
    trial: &mut System,
    kind: JointType,
    [a, b]: [usize; 2],
    frame: Frame,
    bushing: Option<&PivotSpec>,
) -> Option<(Option<usize>, Option<usize>)> {
    if let Some(data) = bushing {
        let mount = loads::Bushing::new(
            a,
            b,
            frame,
            kind.bushing_matrix(data.stiffness),
            kind.bushing_matrix(data.damping),
            trial.bodies(),
        )?;
        return Some((None, Some(trial.add_bushing(mount)?)));
    }
    let joint = match kind {
        JointType::Revolute => Joint::lock_revolute(a, b, frame, trial.bodies())?,
        JointType::Spherical => Joint::lock_spherical_frame(a, b, frame, trial.bodies())?,
        JointType::Universal => {
            let [x, y] = [Vec3::X, Vec3::Y].map(|v| frame.rotation.rotate(v));
            Joint::universal(a, b, frame.position, x, y, trial.bodies())?
        }
        JointType::Lock => {
            let mut joint = Joint::weld_at(a, b, frame.position, trial.bodies())?;
            // ChLinkLockLock::Initialize takes the axes of the frame, Joint::weld_at the world axes.
            let Joint::Anchored {
                rotation: Rotation::LockFixed { marker_a, marker_b },
                ..
            } = &mut joint
            else {
                return None;
            };
            if !frame.rotation.norm().is_normal() {
                return None;
            }
            for marker in [marker_a, marker_b] {
                *marker = (*marker * frame.rotation.normalized()).normalized();
            }
            joint
        }
    };
    let id = trial.joints.len();
    trial.joints.push(joint);
    Some((Some(id), None))
}

impl Mount<'_> {
    fn component(&self, mass: f64, inertia: Vec3, center: Vec3) -> Option<Body> {
        let local = self.location + center;
        let mut body = Body::new(mass, self.base.point_to_world(local)).ok()?;
        body.inertia = inertia;
        body.orientation = self.base.frame().rotation;
        if !self.base.fixed {
            body.velocity = self.base.point_velocity(local);
            body.angular_velocity = self.base.angular_velocity;
        }
        body.validate().ok()?;
        Some(body)
    }

    fn add_upright(
        &self,
        trial: &mut System,
        u: Upright,
        side: f64,
        toe: f64,
        camber: f64,
        speed: f64,
    ) -> Option<(usize, Hub)> {
        self.upright_with_axis(trial, u, side, [toe, camber], speed, -1.)
    }

    // ChMacPhersonStrut turns the spindle frame by -pi/2 about local X.
    // This reverses the hinge axis but leaves the shaft coupling at -Y.
    fn add_strut_upright(
        &self,
        trial: &mut System,
        u: Upright,
        side: f64,
        toe: f64,
        camber: f64,
        speed: f64,
    ) -> Option<(usize, Hub)> {
        self.upright_with_axis(trial, u, side, [toe, camber], speed, 1.)
    }

    fn upright_with_axis(
        &self,
        trial: &mut System,
        u: Upright,
        side: f64,
        [toe, camber]: [f64; 2],
        speed: f64,
        hinge_sign: f64,
    ) -> Option<(usize, Hub)> {
        let body = self.component(u.mass, u.inertia, mirror(u.com, side))?;
        self.add_upright_body(trial, body, side, [toe, camber], speed, hinge_sign)
    }

    /// Add a finished upright body with its spindle, hub joint and axle shaft.
    fn add_upright_body(
        &self,
        trial: &mut System,
        body: Body,
        side: f64,
        [toe, camber]: [f64; 2],
        speed: f64,
        hinge_sign: f64,
    ) -> Option<(usize, Hub)> {
        let upright = trial.add_body(body);
        // The upright follows the chassis. Toe and camber apply to the spindle.
        let orientation = self.base.frame().rotation
            * Quat::from_axis_angle(Vec3::Z, -side * toe)
            * Quat::from_axis_angle(Vec3::X, -side * camber);
        let hub = self.add_hub(trial, upright, side, orientation, speed, hinge_sign)?;
        Some((upright, hub))
    }

    fn rod(
        &self,
        trial: &mut System,
        support: usize,
        upright: usize,
        side: f64,
        points: [Vec3; 2],
    ) -> Option<usize> {
        let [a, b] = points.map(|p| self.base.point_to_world(self.location + mirror(p, side)));
        let rod = Joint::distance_at(
            support,
            upright,
            a,
            b,
            (a - b).norm(),
            crate::joints::Mode::Rod,
            trial.bodies(),
        )?;
        let id = trial.joints.len();
        trial.joints.push(rod);
        Some(id)
    }

    fn add_hub(
        &self,
        trial: &mut System,
        support: usize,
        side: f64,
        orientation: Quat,
        spin: f64,
        hinge_sign: f64,
    ) -> Option<Hub> {
        let hinge_axis = hinge_sign * orientation.normalized().rotate(Vec3::Y);
        self.add_hub_with_axis(trial, support, side, orientation, spin, hinge_axis)
    }

    // ChToeBarLeafspringAxle can align the hinge separately from the
    // spindle body. Its shaft remains coupled to the spindle's local -Y.
    fn add_hub_with_axis(
        &self,
        trial: &mut System,
        support: usize,
        side: f64,
        orientation: Quat,
        spin: f64,
        hinge_axis: Vec3,
    ) -> Option<Hub> {
        self.add_hub_joined(
            trial,
            support,
            side,
            orientation,
            spin,
            hinge_axis,
            HubJoint::SpindleFirst,
        )
    }

    /// The hub of ChRigidSuspension and ChRigidPinnedAxle: a ChLinkLockRevolute(support, spindle) on
    /// `chassisRot * QuatFromAngleX(pi / 2)` (ChRigidSuspension.cpp:84, ChRigidPinnedAxle.cpp:118), the support
    /// first where the other templates put the spindle first. `orientation` is the chassis rotation.
    fn add_hub_support_first(
        &self,
        trial: &mut System,
        support: usize,
        side: f64,
        orientation: Quat,
        spin: f64,
    ) -> Option<Hub> {
        let hinge_axis = -orientation.normalized().rotate(Vec3::Y);
        self.add_hub_joined(
            trial,
            support,
            side,
            orientation,
            spin,
            hinge_axis,
            HubJoint::SupportFirst,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn add_hub_joined(
        &self,
        trial: &mut System,
        support: usize,
        side: f64,
        orientation: Quat,
        spin: f64,
        hinge_axis: Vec3,
        kind: HubJoint,
    ) -> Option<Hub> {
        let s = self.spindle;
        let mut body = self.component(s.mass, s.inertia, mirror(s.com, side))?;
        body.orientation = orientation;
        let axis = body.direction_to_world(Vec3::Y);
        body.angular_velocity += spin * axis;
        body.validate().ok()?;
        let shaft = Shaft {
            inertia: self.axle_inertia,
            speed: -body.angular_velocity.dot(axis),
            angle: 0.,
            torque: 0.,
            fixed: false,
        };
        if !shaft.valid() {
            return None;
        }
        let point = body.position;
        let spindle = trial.add_body(body);
        let joint = trial.joints.len();
        // The suspension templates join the spindle to its support with a ChLinkLockRevolute on the marker frame
        // `spindleRot * QuatFromAngleX(pi / 2)` (ChDoubleWishbone.cpp:202-205; -pi / 2 for ChMacPhersonStrut.cpp:178),
        // whose Z axis is the hinge. Its rows are the separation in the axes of the support marker and two
        // quaternion components, each clamped on its own at the recovery speed: after a drift that the clamp
        // saturates they take it back with other velocities than world-axis rows and angle rows. Where toe or camber
        // turns the hinge away from the spindle Y axis (ChToeBarLeafspringAxle.cpp:303, ChSolidAxle.cpp:327), the
        // marker takes that axis.
        let along = orientation
            .normalized()
            .rotate(Vec3::Y)
            .dot(hinge_axis.normalized());
        let hinge = if (along.abs() - 1.).abs() <= 1e-12 {
            let marker = orientation.normalized()
                * Quat::from_axis_angle(Vec3::X, -along.signum() * FRAC_PI_2);
            let (first, second) = if kind == HubJoint::SupportFirst {
                (support, spindle)
            } else {
                (spindle, support)
            };
            Joint::lock_revolute(first, second, Frame::new(point, marker), trial.bodies())?
        } else {
            lock_hinge(spindle, support, point, hinge_axis, trial.bodies())?
        };
        trial.joints.push(hinge);
        Some(Hub {
            spindle,
            joint,
            shaft,
        })
    }
}

// Install only after all fallible assembly steps on the trial world succeed.
fn connect(
    hubs: [Hub; 2],
    train: &mut Train,
    couplings: &mut Couplings,
) -> ([usize; 2], [usize; 2]) {
    let shaft = train.shafts.len();
    let link = couplings.links.len();
    for hub in hubs {
        couplings.links.push(Coupling::Rotation {
            shaft: train.shafts.len(),
            body: hub.spindle,
            axis: -Vec3::Y,
        });
        train.shafts.push(hub.shaft);
    }
    ([shaft, shaft + 1], [link, link + 1])
}

impl RigidAxleSpec {
    pub fn valid(&self) -> bool {
        self.spindle.valid()
            && positive(&[self.axle_inertia])
            && self.tube.is_none_or(|t| {
                t.com.is_finite()
                    && t.pin.is_finite()
                    && positive(&[t.mass, t.radius, t.inertia.x, t.inertia.y, t.inertia.z])
            })
    }

    /// Assemble both sides atomically. Supply the suspension origin in chassis
    /// coordinates and the initial relative spins about local +Y in rad/s.
    /// New bodies inherit the chassis motion at their centers. Axle shafts
    /// follow the absolute spindle angular velocity projected onto local −Y.
    pub fn install(
        self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
    ) -> Option<RigidAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let rotation = base.frame().rotation;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };

        // Build on a trial system so a bad transformed anchor on either
        // side cannot leave a partial assembly or consume any handles.
        let mut trial = world.clone();
        let (tube, pin) = if let Some(t) = self.tube {
            let id = trial.add_body(mount.component(t.mass, t.inertia, t.com)?);
            let anchor = base.point_to_world(location + t.pin);
            let joint = lock_hinge(
                id,
                chassis,
                anchor,
                rotation.rotate(Vec3::X),
                trial.bodies(),
            )?;
            let pin = trial.joints.len();
            trial.joints.push(joint);
            (Some(id), Some(pin))
        } else {
            (None, None)
        };

        let support = tube.unwrap_or(chassis);
        let hubs = [
            mount.add_hub_support_first(&mut trial, support, 1., rotation, spin[0])?,
            mount.add_hub_support_first(&mut trial, support, -1., rotation, spin[1])?,
        ];
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(RigidAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            tube,
            pin,
            track: 2. * self.spindle.com.y,
        })
    }
}
