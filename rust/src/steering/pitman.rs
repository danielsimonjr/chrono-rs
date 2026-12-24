//! ChPitmanArm linkage with a massless idler arm.
use super::{motor_hinge, mounting_frame, moving_part, Drive, Frame, Joint, System, Vec3};
use crate::composite::MassProperties;

mod json;
#[cfg(test)]
mod tests;

/// Link or arm of ChPitmanArm: mass in kg, center of mass in m, and the moments
/// and products (Ixy, Ixz, Iyz) of its centroidal inertia in kg.m2 in the
/// steering frame, as ChPitmanArm passes them to SetInertiaXX and SetInertiaXY.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PitmanPart {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    /// Products of inertia; the tensor must be positive definite. Only the
    /// link may have nonzero products (see [PitmanSpec]).
    pub products: Vec3,
    /// Radius of the visualization cylinder.
    pub radius: f64,
}

/// Chrono PitmanArm geometry. All points and directions are expressed
/// in the common steering frame at zero steering input. A link with products
/// of inertia takes the principal frame of its tensor. The arm keeps the
/// steering frame, because the hinge rows are written in its axes, so the
/// arm must have zero products of inertia.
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
    /// SetVehicleFrameInertiaFlag: the inertia of both bodies is given in
    /// centroidal frames aligned with the chassis, not with the steering frame.
    pub vehicle_frame_inertia: bool,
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

/// Bodies and joints of the linkage, before the joints are part of a world.
pub(super) struct Linkage {
    pub link: usize,
    pub arm: usize,
    /// World axis of the hinge.
    pub axis: Vec3,
    pub hinge: Joint,
    pub universal: Joint,
    pub idler: Joint,
}

impl PitmanPart {
    fn tensor(&self) -> [[f64; 3]; 3] {
        let (d, p) = (self.inertia, self.products);
        [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]]
    }

    fn valid(&self) -> bool {
        self.com.is_finite()
            && self.products.is_finite()
            && crate::dense::Cholesky::new(self.tensor().as_flattened()).is_ok()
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

    /// Add both bodies at a chassis-local mount. The caller adds the joints together with its actuator.
    pub(super) fn linkage(
        &self,
        trial: &mut System,
        chassis: usize,
        frame: Frame,
    ) -> Option<Linkage> {
        if !self.valid() {
            return None;
        }
        let base = trial.body(chassis)?;
        let mount = mounting_frame(base, frame)?;
        let turned = self.vehicle_frame_inertia.then_some(frame.rotation);
        let body = |part: PitmanPart| {
            let mut body = moving_part(base, mount, part.com, part.mass, part.inertia)?;
            if part.products != Vec3::ZERO || turned.is_some() {
                let principal = MassProperties {
                    mass: part.mass,
                    com: Vec3::ZERO,
                    inertia: super::in_steering_axes(part.tensor(), turned),
                }
                .principal_body()?;
                body.orientation = mount.rotation * principal.orientation;
                body.inertia = principal.inertia;
                body.validate().ok()?;
            }
            Some(body)
        };
        let (link, arm) = (body(self.link)?, body(self.arm)?);
        let (link, arm) = (trial.add_body(link), trial.add_body(arm));
        let bodies = trial.bodies();
        let axis = mount.rotation.rotate(self.axis.normalized());
        let pivot = mount.transform_point(self.pivot);
        let com = mount.transform_point(self.arm.com);
        Some(Linkage {
            link,
            arm,
            axis,
            hinge: motor_hinge(chassis, arm, pivot, axis, com, bodies)?,
            universal: Joint::universal(
                arm,
                link,
                mount.transform_point(self.universal),
                mount.rotation.rotate(self.arm_axis.normalized()),
                mount.rotation.rotate(self.link_axis.normalized()),
                bodies,
            )?,
            idler: Joint::revolute_spherical(
                chassis,
                link,
                mount.transform_point(self.idler_pivot),
                mount.rotation.rotate(self.idler_axis.normalized()),
                mount.transform_point(self.idler_link),
                bodies,
            )?,
        })
    }

    /// Install both bodies and all four joints together at a chassis-local mount.
    pub fn install(self, world: &mut System, chassis: usize, frame: Frame) -> Option<PitmanArm> {
        let mut trial = world.clone();
        let parts = self.linkage(&mut trial, chassis, frame)?;
        let Linkage { link, arm, .. } = parts;
        // ChLinkMotorRotationAngle measures chassis relative to arm.
        // Our drive measures arm relative to chassis about the same axis.
        let motor = Drive::pitman(chassis, arm, parts.axis, -self.max_angle, trial.bodies())?;
        let first = trial.joints.len();
        trial.joints.extend([
            parts.hinge,
            Joint::Drive(motor),
            parts.universal,
            parts.idler,
        ]);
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
