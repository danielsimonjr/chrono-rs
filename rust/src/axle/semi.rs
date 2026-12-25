//! ChSemiTrailingArm with a pivot along the two chassis hardpoints: a revolute joint or a bushing.
use super::{add_vehicle_joint, connect, mirror, Element, Hub, JointType, Mount};
use crate::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{SemiArm, SemiSpec};

#[cfg(test)]
mod tests;

/// Component IDs in left, right order. Save with the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SemiAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub arms: [usize; 2],
    /// The ChLinkLockRevolute pivots of the arms, None where the arm has bushing data.
    pub hinges: [Option<usize>; 2],
    /// The pivot bushings (queried with [System::bushing]), None for a rigid pivot.
    pub bushings: [Option<usize>; 2],
    /// Spring and shock IDs are both queried with [System::spring_state].
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    arm: usize,
    hinge: Option<usize>,
    bushing: Option<usize>,
    spring: usize,
    shock: usize,
}

impl SemiArm {
    // Build the principal axes in chassis coordinates, mirroring all three
    // points before constructing the normal. The spindle-side endpoint
    // belongs to the arm and can differ from the wheel bearing center.
    fn orientation(&self, side: f64) -> Option<Quat> {
        let axis = mirror(self.outer - self.inner, side);
        let normal =
            mirror(self.outer - self.spindle, side).cross(mirror(self.inner - self.spindle, side));
        if !axis.norm().is_normal() || !normal.norm().is_normal() {
            return None;
        }
        let x = axis.normalized();
        let z = normal.normalized();
        if x.dot(z).abs() > 1e-10 {
            return None;
        }
        Some(Quat::from_axes(x, z.cross(x), z))
    }
}

impl SemiSpec {
    /// Install both sides atomically at a chassis-local location. The two
    /// spins are relative to the chassis, about each spindle's +Y in rad/s.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
    ) -> Option<SemiAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let mut add_side = |side: f64, speed: f64| {
            let a = &self.arm;
            let local = |p| location + mirror(p, side);
            let rotation = base.frame().rotation;
            let arm_rotation = a.orientation(side)?;
            let mut body = mount.component(a.mass, a.inertia, mirror(a.com, side))?;
            body.orientation = rotation * arm_rotation;
            // ChJoint::REVOLUTE(chassis, arm) on the frame of Z along TA_O - TA_I and Y normal to the arm plane
            // (ChSemiTrailingArm.cpp:142-151): the axes Y, Z, X of the arm body.
            let pivot_axes = Quat::from_axes(
                body.direction_to_world(Vec3::Y),
                body.direction_to_world(Vec3::Z),
                body.direction_to_world(Vec3::X),
            );
            let arm = trial.add_body(body);
            let spindle_rotation = rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber);
            let hub = mount.add_hub(&mut trial, arm, side, spindle_rotation, speed, -1.)?;
            let center = base.point_to_world(local((a.outer + a.inner) * 0.5));
            let (hinge, bushing) = add_vehicle_joint(
                &mut trial,
                JointType::Revolute,
                [chassis, arm],
                Frame::new(center, pivot_axes),
                a.bushing.as_ref(),
            )?;
            let mut element = |e: &Element| {
                let anchor = arm_rotation.conjugate().rotate(mirror(e.arm - a.com, side));
                let id = trial
                    .add_tsda(chassis, arm, local(e.chassis), anchor, e.law.clone())
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                arm,
                hinge,
                bushing,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(SemiAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            arms: sides.map(|s| s.arm),
            hinges: sides.map(|s| s.hinge),
            bushings: sides.map(|s| s.bushing),
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            track: 2. * self.spindle.com.y,
        })
    }
}
