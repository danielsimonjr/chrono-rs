//! Three-link independent rear suspension following ChThreeLinkIRS.
//! A trailing arm carries each spindle and both suspension force elements.
use super::{connect, mirror, Element, Hub, Mount};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{SideLink, ThreeLinkSpec, TrailingArm};

#[cfg(test)]
mod tests;

/// Component IDs in left, right order. Save alongside the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreeLinkAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub arms: [usize; 2],
    pub upper: [usize; 2],
    pub lower: [usize; 2],
    /// Force elements queried with [System::spring_state].
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    /// Chassis, upper and lower connections to each trailing arm.
    pub balls: [[usize; 3]; 2],
    /// Upper and lower connections to the chassis on each side.
    pub universals: [[usize; 2]; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    arm: usize,
    upper: usize,
    lower: usize,
    balls: [usize; 3],
    universals: [usize; 2],
    spring: usize,
    shock: usize,
}

// ChThreeLinkIRS resolves the inertia frames about each link's longitudinal
// axis using world vertical, even when the chassis has pitch or roll.
fn axes(direction: Vec3) -> Option<[Vec3; 3]> {
    let length = direction.norm();
    if !length.is_finite() || length < f64::MIN_POSITIVE {
        return None;
    }
    let x = direction / length;
    let horizontal = Vec3::Z.cross(x);
    if horizontal.norm() <= 1e-12 {
        return None;
    }
    let y = horizontal.normalized();
    Some([x, y, x.cross(y)])
}

impl ThreeLinkSpec {
    /// Assemble both sides at a chassis-local offset. The initial spin on
    /// each spindle is relative to the chassis, about spindle +Y in rad/s.
    /// Reject singular geometry without consuming body, joint or shaft IDs.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
    ) -> Option<ThreeLinkAxle> {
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
            let local = |p| location + mirror(p, side);
            let point = |p| base.point_to_world(local(p));
            let direction = |d| base.direction_to_world(mirror(d, side));
            let mut add_body = |mass, inertia, com, axis| {
                let [x, y, z] = axes(direction(axis))?;
                let mut body = mount.component(mass, inertia, mirror(com, side))?;
                body.orientation = Quat::from_axes(x, y, z);
                Some(trial.add_body(body))
            };
            let a = &self.arm;
            let arm = add_body(a.mass, a.inertia, a.com, a.chassis - a.spindle)?;
            let mut add_link = |l: &SideLink| add_body(l.mass, l.inertia, l.com, l.arm - l.chassis);
            let upper = add_link(&self.upper)?;
            let lower = add_link(&self.lower)?;
            let rotation = base.frame().rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber);
            let hub = mount.add_hub(&mut trial, arm, side, rotation, speed, -1.)?;
            let mut ball = |support, anchor| {
                let id = trial.joints.len();
                let joint = Joint::spherical(support, arm, point(anchor), trial.bodies())?;
                trial.joints.push(joint);
                Some(id)
            };
            let balls = [
                ball(chassis, a.chassis)?,
                ball(upper, self.upper.arm)?,
                ball(lower, self.lower.arm)?,
            ];
            let mut universal = |body, link: &SideLink| {
                // First axis follows the link. The chassis axis is the
                // projection of world Z onto the plane normal to that axis.
                let [x, _, z] = axes(direction(link.axis))?;
                let id = trial.joints.len();
                let joint =
                    Joint::universal(body, chassis, point(link.chassis), x, z, trial.bodies())?;
                trial.joints.push(joint);
                Some(id)
            };
            let universals = [
                universal(upper, &self.upper)?,
                universal(lower, &self.lower)?,
            ];
            let mut element = |e: &Element| {
                let anchor = trial.body(arm)?.point_to_local(point(e.arm));
                let id = trial
                    .add_tsda(chassis, arm, local(e.chassis), anchor, e.law.clone())
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                arm,
                upper,
                lower,
                balls,
                universals,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(ThreeLinkAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            arms: sides.map(|s| s.arm),
            upper: sides.map(|s| s.upper),
            lower: sides.map(|s| s.lower),
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            balls: sides.map(|s| s.balls),
            universals: sides.map(|s| s.universals),
            track: 2. * self.spindle.com.y,
        })
    }
}
