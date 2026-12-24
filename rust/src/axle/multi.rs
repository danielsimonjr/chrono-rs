//! ChMultiLink suspension with an upper wishbone and two lower links.
//! Both elastic elements act on the trailing link.
use super::{connect, mirror, ControlArm, Element, Hub, Mount, Spindle, Upright};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;

/// Left-side hardpoints in the chassis-aligned suspension frame.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiLinkSpec {
    pub spindle: Spindle,
    pub upright: Upright,
    pub upper: ControlArm,
    pub lateral: MultiLinkRod,
    pub trailing: MultiLinkRod,
    /// Inboard and outboard ends of the massless tie rod.
    pub tierod: [Vec3; 2],
    pub spring: Element,
    pub shock: Element,
    pub axle_inertia: f64,
    /// Camber in radians.
    pub camber: f64,
    /// Toe in radians.
    pub toe: f64,
}

/// Link with a universal inboard pivot and an outboard ball joint.
/// Directions use the names and coordinates of the Chrono input file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MultiLinkRod {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub chassis: Vec3,
    pub upright: Vec3,
    pub axis_chassis: Vec3,
    pub axis_link: Vec3,
}

/// Installed component IDs, left side first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MultiLinkAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub uprights: [usize; 2],
    pub shocks: [usize; 2],
    pub springs: [usize; 2],
    pub upper: [usize; 2],
    pub lateral: [usize; 2],
    pub trailing: [usize; 2],
    pub hinges: [usize; 2],
    pub tierods: [usize; 2],
    /// Upper arm, lateral and trailing link ball joints on each upright.
    pub balls: [[usize; 3]; 2],
    /// Lateral and trailing pivots on each side.
    pub universals: [[usize; 2]; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    upper: usize,
    lateral: usize,
    trailing: usize,
    hinge: usize,
    tierod: usize,
    balls: [usize; 3],
    universals: [usize; 2],
    shock: usize,
    spring: usize,
}

impl MultiLinkSpec {
    /// Attach to a chassis at a local offset, with left and right spindle
    /// speeds in rad/s. An optional steering link carries the inboard tie rods.
    /// Failure leaves the world, shaft train and couplings unchanged.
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
    ) -> Option<MultiLinkAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let support = steering.unwrap_or(chassis);
        world.body(support)?.validate().ok()?;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let mut add_side = |side: f64, speed: f64| {
            let local = |p| location + mirror(p, side);
            let point = |p| base.point_to_world(local(p));
            let direction = |p| base.direction_to_world(mirror(p, side));
            let (upright, hub) =
                mount.add_upright(&mut trial, self.upright, side, self.toe, self.camber, speed)?;
            let upper = self.upper.install(
                &mount,
                &mut trial,
                chassis,
                (upright, Quat::IDENTITY),
                side,
                false,
            )?;
            let mut add_rod = |rod: MultiLinkRod, reference: Vec3| {
                let mut body = mount.component(rod.mass, rod.inertia, mirror(rod.com, side))?;
                // ChMultiLink::InitializeSide uses the plane through the two
                // endpoints and a third hardpoint to orient each link's Y.
                let y = direction(rod.upright - reference)
                    .cross(direction(rod.chassis - reference))
                    .normalized();
                let z = direction((rod.chassis - rod.upright).normalized());
                body.orientation = Quat::from_axes(y.cross(z), y, z);
                let id = trial.add_body(body);
                // ChLinkUniversal constrains frame X on body 1 (the rod) to
                // frame Y on body 2 (the chassis). Preserve the C++ order
                // and remove the small projection due to rounded JSON axes.
                let x = direction(rod.axis_chassis.normalized());
                let y = direction(rod.axis_link.normalized());
                let ball = Joint::spherical(id, upright, point(rod.upright), trial.bodies())?;
                let universal = Joint::universal(
                    id,
                    chassis,
                    point(rod.chassis),
                    x,
                    y - x * x.dot(y),
                    trial.bodies(),
                )?;
                let index = trial.joints.len();
                trial.joints.extend([ball, universal]);
                Some((id, index, index + 1))
            };
            let (lateral, lat_ball, lat_pivot) = add_rod(self.lateral, self.trailing.upright)?;
            let (trailing, trail_ball, trail_pivot) = add_rod(self.trailing, self.spring.arm)?;
            let tierod = mount.rod(&mut trial, support, upright, side, self.tierod)?;
            let mut element = |e: &Element| {
                let anchor = trial.body(trailing)?.point_to_local(point(e.arm));
                let id = trial
                    .add_tsda(chassis, trailing, local(e.chassis), anchor, e.law.clone())
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                upright,
                upper: upper.body,
                lateral,
                trailing,
                hinge: upper.hinge?,
                tierod,
                balls: [upper.ball, lat_ball, trail_ball],
                universals: [lat_pivot, trail_pivot],
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(MultiLinkAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            shocks: sides.map(|s| s.shock),
            springs: sides.map(|s| s.spring),
            upper: sides.map(|s| s.upper),
            lateral: sides.map(|s| s.lateral),
            trailing: sides.map(|s| s.trailing),
            hinges: sides.map(|s| s.hinge),
            tierods: sides.map(|s| s.tierod),
            balls: sides.map(|s| s.balls),
            universals: sides.map(|s| s.universals),
            track: 2. * self.spindle.com.y,
        })
    }
}

#[cfg(test)]
mod tests;
