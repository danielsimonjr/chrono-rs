//! Double wishbones with two rigid control arms per side. Each arm pivots
//! about its two inboard hardpoints and meets the upright at a ball joint.
use super::{connect, mirror, Hub, Mount};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{ControlArm, DoubleSpec, Element};

/// Component IDs in left, right order. Retain with the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoubleAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub uprights: [usize; 2],
    /// Damper and spring IDs are both queried with [System::spring_state].
    pub shocks: [usize; 2],
    pub springs: [usize; 2],
    /// Upper and lower arm body IDs.
    pub upper: [usize; 2],
    pub lower: [usize; 2],
    /// Tie rod distance joint IDs.
    pub tierods: [usize; 2],
    /// Chassis pivots on each side, upper then lower.
    pub hinges: [[usize; 2]; 2],
    /// Upright ball joints on each side, upper then lower.
    pub balls: [[usize; 2]; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    arms: [usize; 2],
    hinges: [usize; 2],
    balls: [usize; 2],
    tierod: usize,
    shock: usize,
    spring: usize,
}

// Convert the columns of a right-handed orthonormal basis to a quaternion.
// Pivot on a large component so 180-degree rotations remain well conditioned.
fn from_axes(x: Vec3, y: Vec3, z: Vec3) -> Quat {
    let trace = x.x + y.y + z.z;
    let q = if trace > 0. {
        Quat::new(1. + trace, y.z - z.y, z.x - x.z, x.y - y.x)
    } else if x.x >= y.y && x.x >= z.z {
        Quat::new(y.z - z.y, 1. + x.x - y.y - z.z, x.y + y.x, x.z + z.x)
    } else if y.y >= z.z {
        Quat::new(z.x - x.z, x.y + y.x, 1. - x.x + y.y - z.z, y.z + z.y)
    } else {
        Quat::new(x.y - y.x, x.z + z.x, y.z + z.y, 1. - x.x - y.y + z.z)
    };
    q.normalized()
}

impl ControlArm {
    fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        chassis: usize,
        upright: usize,
        side: f64,
    ) -> Option<(usize, usize, usize)> {
        let point = |v| mount.base.point_to_world(mount.location + mirror(v, side));
        let front = point(self.points.front);
        let back = point(self.points.back);
        let tip = point(self.points.upright);
        let axis = front - back;
        let normal = (back - tip).cross(front - tip);
        if ![axis.norm(), normal.norm()]
            .iter()
            .all(|n| n.is_finite() && *n >= f64::MIN_POSITIVE)
        {
            return None;
        }
        let x = axis.normalized();
        let z = normal.normalized();
        let y = z.cross(x);
        if (y.norm() - 1.).abs() > 1e-10 {
            return None;
        }
        let mut body = mount.component(self.mass, self.inertia, mirror(self.com, side))?;
        body.orientation = from_axes(x, y, z);
        let arm = trial.add_body(body);
        let hinge = trial.joints.len();
        let pivot = Joint::revolute(chassis, arm, (front + back) * 0.5, x, trial.bodies())?;
        let ball = Joint::spherical(upright, arm, tip, trial.bodies())?;
        trial.joints.extend([pivot, ball]);
        Some((arm, hinge, hinge + 1))
    }
}

impl DoubleSpec {
    /// Supply a chassis-local offset and left and right spindle speeds in rad/s.
    /// The optional steering link carries the inboard tie rod anchors. Both
    /// springs and dampers attach to the lower arms at separate hardpoints.
    /// Invalid input leaves all systems unchanged.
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
    ) -> Option<DoubleAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let tie_mount = steering.unwrap_or(chassis);
        world.body(tie_mount)?.validate().ok()?;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let mut add_side = |side: f64, speed: f64| {
            let local = |point| location + mirror(point, side);
            let (upright, hub) =
                mount.add_upright(&mut trial, self.upright, side, self.toe, self.camber, speed)?;
            let (upper, uh, ub) = self
                .upper
                .install(&mount, &mut trial, chassis, upright, side)?;
            let (lower, lh, lb) = self
                .lower
                .install(&mount, &mut trial, chassis, upright, side)?;
            let tierod = mount.rod(&mut trial, tie_mount, upright, side, self.tierod)?;
            let mut add_element = |element: &Element| {
                let point = base.point_to_world(local(element.arm));
                let anchor = trial.body(lower)?.point_to_local(point);
                let id = trial
                    .add_tsda(
                        chassis,
                        lower,
                        local(element.chassis),
                        anchor,
                        element.law.clone(),
                    )
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                upright,
                arms: [upper, lower],
                hinges: [uh, lh],
                balls: [ub, lb],
                tierod,
                shock: add_element(&self.shock)?,
                spring: add_element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(DoubleAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            upper: sides.map(|s| s.arms[0]),
            lower: sides.map(|s| s.arms[1]),
            tierods: sides.map(|s| s.tierod),
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            hinges: sides.map(|s| s.hinges),
            balls: sides.map(|s| s.balls),
            track: 2. * self.spindle.com.y,
        })
    }
}
