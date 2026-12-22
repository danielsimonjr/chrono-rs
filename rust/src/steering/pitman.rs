//! ChPitmanArm linkage with a massless idler arm.
use super::{motor_hinge, mounting_frame, moving_part, Drive, Frame, Joint, System, Vec3};

mod json;
#[cfg(test)]
mod tests;

/// Link or arm with diagonal centroidal inertia in its local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PitmanPart {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    /// Radius of the visualization cylinder.
    pub radius: f64,
}

/// Chrono PitmanArm geometry. All points and directions are expressed
/// in the common steering frame at zero steering input.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PitmanSpec {
    pub link: PitmanPart,
    pub arm: PitmanPart,
    pub pivot: Vec3,
    pub axis: Vec3,
    /// Maximum arm rotation in radians, less than half a turn.
    pub max_angle: f64,
    pub universal: Vec3,
    pub arm_axis: Vec3,
    pub link_axis: Vec3,
    pub idler_pivot: Vec3,
    pub idler_link: Vec3,
    pub idler_axis: Vec3,
    /// Visualization hardpoints on the Pitman and idler sides. The
    /// suspension supplies the hardpoints used by the actual tie rods.
    pub tierods: [Vec3; 2],
}

/// Body and joint IDs to retain alongside a world checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PitmanArm {
    /// Steering link body to which the tie rods attach.
    pub link: usize,
    pub arm: usize,
    pub hinge: usize,
    /// Angular drive for [super::set_steering] and [super::steering_state].
    pub actuator: usize,
    pub universal: usize,
    pub idler: usize,
}

impl PitmanPart {
    fn valid(&self) -> bool {
        self.com.is_finite()
            && [
                self.mass,
                self.inertia.x,
                self.inertia.y,
                self.inertia.z,
                self.radius,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
    }
}

impl PitmanSpec {
    fn valid(&self) -> bool {
        let idler = self.idler_link - self.idler_pivot;
        let crank = self.universal - self.pivot;
        self.link.valid()
            && self.arm.valid()
            && self.max_angle > 0.
            && self.max_angle < std::f64::consts::PI
            && self.tierods.iter().all(|p| p.is_finite())
            && [
                self.axis,
                self.arm_axis,
                self.link_axis,
                self.idler_axis,
                idler,
                crank,
            ]
            .iter()
            .all(|v| v.norm().is_normal())
            && self
                .arm_axis
                .normalized()
                .dot(self.link_axis.normalized())
                .abs()
                <= 1e-10
            && self.idler_axis.normalized().dot(idler.normalized()).abs() <= 1e-10
            && self.axis.normalized().cross(crank.normalized()).norm() > 1e-10
    }

    /// Install both bodies and all four joints together at a chassis-local mount.
    pub fn install(self, world: &mut System, chassis: usize, frame: Frame) -> Option<PitmanArm> {
        if !self.valid() {
            return None;
        }
        let base = world.body(chassis)?;
        let mount = mounting_frame(base, frame)?;
        let body = |part: PitmanPart| moving_part(base, mount, part.com, part.mass, part.inertia);
        let mut trial = world.clone();
        let link = trial.add_body(body(self.link)?);
        let arm = trial.add_body(body(self.arm)?);
        let bodies = trial.bodies();
        let axis = mount.rotation.rotate(self.axis.normalized());
        let pivot = mount.transform_point(self.pivot);
        let com = mount.transform_point(self.arm.com);
        let hinge = motor_hinge(chassis, arm, pivot, axis, com, bodies)?;
        // ChLinkMotorRotationAngle measures chassis relative to arm.
        // Our drive measures arm relative to chassis about the same axis.
        let motor = Drive::pitman(chassis, arm, axis, -self.max_angle, bodies)?;
        let universal = Joint::universal(
            arm,
            link,
            mount.transform_point(self.universal),
            mount.rotation.rotate(self.arm_axis.normalized()),
            mount.rotation.rotate(self.link_axis.normalized()),
            bodies,
        )?;
        let idler = Joint::revolute_spherical(
            chassis,
            link,
            mount.transform_point(self.idler_pivot),
            mount.rotation.rotate(self.idler_axis.normalized()),
            mount.transform_point(self.idler_link),
            bodies,
        )?;
        let first = trial.joints.len();
        trial
            .joints
            .extend([hinge, Joint::Drive(motor), universal, idler]);
        *world = trial;
        Some(PitmanArm {
            link,
            arm,
            hinge: first,
            actuator: first + 1,
            universal: first + 2,
            idler: first + 3,
        })
    }
}
