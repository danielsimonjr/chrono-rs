//! SAE leaf spring suspensions. Each side has two rigid leaf halves and
//! two half clamps. The clamps pivot on the tube and flex relative to
//! the leaves through paired lateral and vertical torsional springs.
use super::{
    add_vehicle_joint, leaf::ToeBarModel, mirror, positive, JointType, LeafAxle, LeafSpec, Mount,
    PivotSpec,
};
use crate::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
#[cfg(test)]
mod tests;

/// Mass and diagonal inertia in a frame initially aligned with the chassis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SaeBody {
    pub mass: f64,
    pub inertia: Vec3,
}

/// Hardpoints of the left spring in suspension coordinates. Arrays of two
/// halves use front (A), rear (B) order.
#[derive(Clone, Debug, PartialEq)]
pub struct SaeSpec {
    /// The auxiliary spring, shocks, axle tube, wheels and optional steering.
    pub base: LeafSpec,
    pub front_hanger: Vec3,
    pub rear_hanger: Vec3,
    pub shackle: Vec3,
    pub clamps: [Vec3; 2],
    pub leaves: [SaeBody; 2],
    pub half_clamp: SaeBody,
    pub shackle_body: SaeBody,
    /// Combined stiffness of the two halves in N/m.
    pub vertical_stiffness: f64,
    pub lateral_stiffness: f64,
    /// Vertical preload per side in N.
    pub vertical_preload: f64,
    /// Rear to front linear stiffness ratio.
    pub bias: f64,
    /// Damping of the rotational springs over their stiffness, in s. The C++
    /// templates fix [Self::DAMPING_FACTOR].
    pub damping_factor: f64,
    /// The factor of the rear lateral spring where it differs:
    /// UAZBUS_SAEToeBarLeafspringAxle.cpp:219 multiplied the front stiffness before #1072.
    pub rear_lateral_damping_factor: Option<f64>,
    /// "Shackle Bushing Data" (getShackleBushingData): the shackle-chassis revolute is a bushing.
    pub shackle_bushing: Option<PivotSpec>,
    /// "Clamp Bushing Data" (getClampBushingData): the two clamp-tube revolutes are bushings.
    pub clamp_bushing: Option<PivotSpec>,
    /// "Leafspring Bushing Data" (getLeafspringBushingData): the two clamp-leaf revolutes are bushings.
    pub leafspring_bushing: Option<PivotSpec>,
}

/// Component IDs on one side, indexed by front and rear half.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SaeSide {
    pub shackle: usize,
    /// The shackle-chassis ChLinkLockRevolute; None where it is a bushing.
    pub shackle_hinge: Option<usize>,
    pub leaves: [usize; 2],
    pub clamps: [usize; 2],
    /// Front hanger and rear shackle ball joints.
    pub balls: [usize; 2],
    /// Clamp-leaf ChLinkLockRevolute joints; None where they are bushings.
    pub leaf_hinges: [Option<usize>; 2],
    /// Clamp-tube ChLinkLockRevolute joints; None where they are bushings.
    pub clamp_hinges: [Option<usize>; 2],
    /// The bushings ([System::bushing]) of the shackle pivot, the clamp-leaf and the clamp-tube revolutes.
    pub shackle_bushing: Option<usize>,
    pub leaf_bushings: [Option<usize>; 2],
    pub clamp_bushings: [Option<usize>; 2],
    /// Rotational spring IDs for clamp-to-leaf bending about local −Y.
    pub vertical: [usize; 2],
    /// Rotational spring IDs for clamp-to-tube motion about local Z.
    pub lateral: [usize; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SaeAxle {
    /// The guide ID refers to the left shackle hinge, or to the left front leaf ball joint when the shackle pivot is
    /// a bushing.
    pub base: LeafAxle,
    /// Left and right spring assemblies.
    pub sides: [SaeSide; 2],
}

/// The rotational stiffnesses (N·m/rad), damping rates (N·m·s/rad) and the constant vertical torque (N·m) of one leaf
/// half.
#[derive(Clone, Copy)]
pub(in crate::axle) struct Rates {
    pub(in crate::axle) vertical: f64,
    pub(in crate::axle) lateral: f64,
    pub(in crate::axle) vertical_damping: f64,
    pub(in crate::axle) lateral_damping: f64,
    pub(in crate::axle) preload: f64,
}

#[derive(Clone, Copy)]
struct Half {
    leaf: usize,
    clamp: usize,
    ball: usize,
    leaf_hinge: (Option<usize>, Option<usize>),
    clamp_hinge: (Option<usize>, Option<usize>),
    vertical: usize,
    lateral: usize,
}

impl SaeBody {
    fn valid(&self) -> bool {
        positive(&[self.mass, self.inertia.x, self.inertia.y, self.inertia.z])
    }
}

impl SaeSpec {
    /// The rotational damping factor of SAELeafspringAxle::Create and
    /// SAEToeBarLeafspringAxle::Create, in s.
    pub const DAMPING_FACTOR: f64 = 0.01;

    pub(in crate::axle) fn rates(&self) -> [Rates; 2] {
        let arms = [
            self.clamps[0] - self.front_hanger,
            self.clamps[1] - self.shackle,
        ];
        let front = |rate| rate / (1. + self.bias);
        std::array::from_fn(|i| {
            let ratio = if i == 0 { 1. } else { self.bias };
            let r = arms[i];
            let r2 = r.dot(r);
            let vertical = front(self.vertical_stiffness) * ratio * r2;
            let lateral = front(self.lateral_stiffness) * ratio * r2;
            // SAELeafspringAxle::Create passes moment.y / Krot as the
            // third LinearSpringDamperTorque argument. That argument is a
            // constant torque, even though the C++ variable says rest_angle.
            let preload = (self.vertical_preload * 0.5 * r.x) / vertical;
            let rear = self.rear_lateral_damping_factor.filter(|_| i == 1);
            Rates {
                vertical,
                lateral,
                vertical_damping: self.damping_factor * vertical,
                lateral_damping: rear.unwrap_or(self.damping_factor) * lateral,
                preload,
            }
        })
    }

    /// The spec as SAELeafspringAxle::Create and SAEToeBarLeafspringAxle::Create store it (compiled quirks): both
    /// read "Leafspring Bushing Data" into the shackle bushing data (SAELeafspringAxle.cpp:167-168,
    /// SAEToeBarLeafspringAxle.cpp:208-209), so the shackle pivot takes the leaf spring data when the file has it, and
    /// getLeafspringBushingData stays null: the clamp-leaf revolutes are always kinematic.
    pub fn with_compiled_quirks(&self) -> Self {
        Self {
            shackle_bushing: self.leafspring_bushing.or(self.shackle_bushing),
            leafspring_bushing: None,
            ..self.clone()
        }
    }

    pub fn valid(&self) -> bool {
        self.base.valid()
            && self.half_clamp.valid()
            && self.shackle_body.valid()
            && self.leaves.iter().all(SaeBody::valid)
            && positive(&[self.vertical_stiffness, self.bias])
            && self.lateral_stiffness.is_finite()
            && self.lateral_stiffness >= 0.
            && self.damping_factor >= 0.
            && self.rear_lateral_damping_factor.is_none_or(|f| f >= 0.)
            && [
                self.shackle_bushing,
                self.clamp_bushing,
                self.leafspring_bushing,
            ]
            .iter()
            .all(|b| b.is_none_or(PivotSpec::valid))
            && (self.shackle - self.rear_hanger).norm().is_normal()
            && (self.clamps[0] - self.clamps[1]).norm().is_normal()
            && self.rates().iter().all(|r| {
                positive(&[r.vertical])
                    && [r.lateral, r.vertical_damping, r.lateral_damping, r.preload]
                        .iter()
                        .all(|x| x.is_finite())
            })
    }

    fn add_side(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        chassis: usize,
        tube: usize,
        side: f64,
    ) -> Option<SaeSide> {
        let point = |p| mount.base.point_to_world(mount.location + mirror(p, side));
        let part = |s: SaeBody, a: Vec3, b: Vec3| {
            mount.component(s.mass, s.inertia, mirror((a + b) * 0.5, side))
        };
        let bend = mount.base.direction_to_world(-Vec3::Y);
        let yaw = mount.base.direction_to_world(Vec3::Z);
        // ChSAELeafspringAxle.cpp:246-349: the shackle and clamp-leaf revolutes have the frame chassisRot *
        // QuatFromAngleX(pi/2) (Z along chassis -Y), the clamp-tube revolutes chassisRot (Z along chassis Z).
        let chassis_axes = mount.base.frame().rotation;
        let bend_axes = chassis_axes * Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
        let shackle = trial.add_body(part(self.shackle_body, self.rear_hanger, self.shackle)?);
        let (shackle_hinge, shackle_bushing) = add_vehicle_joint(
            trial,
            JointType::Revolute,
            [shackle, chassis],
            Frame::new(point(self.rear_hanger), bend_axes),
            self.shackle_bushing.as_ref(),
        )?;

        let rates = self.rates();
        let middle = (self.clamps[0] + self.clamps[1]) * 0.5;
        let mut half = |i: usize, end, support| {
            let pivot = self.clamps[i];
            let leaf = trial.add_body(part(self.leaves[i], end, pivot)?);
            let clamp = trial.add_body(part(self.half_clamp, middle, pivot)?);
            let first = trial.joints.len();
            let ball = add_vehicle_joint(
                trial,
                JointType::Spherical,
                [leaf, support],
                Frame::new(point(end), Quat::IDENTITY),
                None,
            )?;
            (ball.0 == Some(first)).then_some(())?;
            let at = |axes| Frame::new(point(pivot), axes);
            let clamp_hinge = add_vehicle_joint(
                trial,
                JointType::Revolute,
                [clamp, tube],
                at(chassis_axes),
                self.clamp_bushing.as_ref(),
            )?;
            let leaf_hinge = add_vehicle_joint(
                trial,
                JointType::Revolute,
                [clamp, leaf],
                at(bend_axes),
                self.leafspring_bushing.as_ref(),
            )?;

            let rate = rates[i];
            let mut spring = |other, axis, k: f64, damping, preload| {
                let id = trial.torsion_count();
                trial
                    .add_torsion(clamp, other, axis, k, damping, preload)
                    .ok()?;
                Some(id)
            };
            Some(Half {
                leaf,
                clamp,
                ball: first,
                clamp_hinge,
                leaf_hinge,
                lateral: spring(tube, yaw, rate.lateral, rate.lateral_damping, 0.)?,
                vertical: spring(
                    leaf,
                    bend,
                    rate.vertical,
                    rate.vertical_damping,
                    rate.preload,
                )?,
            })
        };
        let halves = [
            half(0, self.front_hanger, chassis)?,
            half(1, self.shackle, shackle)?,
        ];
        Some(SaeSide {
            shackle,
            shackle_hinge,
            leaves: halves.map(|h| h.leaf),
            clamps: halves.map(|h| h.clamp),
            balls: halves.map(|h| h.ball),
            clamp_hinges: halves.map(|h| h.clamp_hinge.0),
            leaf_hinges: halves.map(|h| h.leaf_hinge.0),
            shackle_bushing,
            leaf_bushings: halves.map(|h| h.leaf_hinge.1),
            clamp_bushings: halves.map(|h| h.clamp_hinge.1),
            vertical: halves.map(|h| h.vertical),
            lateral: halves.map(|h| h.lateral),
        })
    }

    /// Assemble both leaf springs at a chassis-local offset. Supply left and
    /// right spindle spin in rad/s and an optional steering link body ID.
    #[allow(clippy::too_many_arguments)]
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<SaeAxle> {
        if !self.valid() {
            return None;
        }
        let (base, sides) = self.base.install_with(
            (world, train, couplings),
            chassis,
            location,
            spin,
            steering,
            ToeBarModel::Sae,
            |mount, trial, tube| {
                let left = self.add_side(mount, trial, chassis, tube, 1.)?;
                let right = self.add_side(mount, trial, chassis, tube, -1.)?;
                Some((left.shackle_hinge.unwrap_or(left.balls[0]), [left, right]))
            },
        )?;
        Some(SaeAxle { base, sides })
    }
}
