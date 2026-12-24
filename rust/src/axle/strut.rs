//! MacPherson suspension with a telescoping strut, one lower control arm
//! and a massless steering tie rod on each side.
use super::{connect, mirror, Hub, Mount};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
};

mod json;
pub use json::{StrutBody, StrutElement, StrutSpec};

#[cfg(test)]
mod tests;

/// Component IDs in left, right order. Retain with the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrutAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub uprights: [usize; 2],
    pub lower: [usize; 2],
    pub struts: [usize; 2],
    /// Lower control arm pivots on the chassis.
    pub hinges: [usize; 2],
    /// Lower control arm ball joints at the uprights.
    pub balls: [usize; 2],
    /// Cylindrical guides between struts and uprights.
    pub cylinders: [usize; 2],
    /// Upper strut mounts on the chassis.
    pub universals: [usize; 2],
    pub tierods: [usize; 2],
    /// Both force elements are queried with [System::spring_state].
    pub springs: [usize; 2],
    pub shocks: [usize; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    lower: usize,
    strut: usize,
    hinge: usize,
    ball: usize,
    cylinder: usize,
    universal: usize,
    tierod: usize,
    shock: usize,
    spring: usize,
}

impl StrutSpec {
    // ChMacPhersonStrut uses one joint frame for both the cylinder (Z)
    // and the universal (X on the chassis, Y on the strut). Construct
    // the normal after mirroring to preserve handedness on the right.
    fn joint_axes(&self, side: f64) -> Option<[Vec3; 3]> {
        let back = self.lower.points.back;
        let tip = mirror(self.spring.upright - back, side);
        let top = mirror(self.spring.chassis - back, side);
        let axis = mirror(self.spring.chassis - self.spring.upright, side);
        let normal = tip.cross(top);
        if !axis.norm().is_normal() || !normal.norm().is_normal() {
            return None;
        }
        let z = axis.normalized();
        let y = normal.normalized();
        if z.dot(y).abs() > 1e-10 {
            return None;
        }
        Some([y.cross(z).normalized(), y, z])
    }

    /// Assemble both sides atomically, with a chassis-local origin and left
    /// and right spindle spins about local +Y in rad/s. Without a steering
    /// link the inboard tie rod anchors are attached to the chassis.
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
    ) -> Option<StrutAxle> {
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
            let (upright, hub) = mount.add_strut_upright(
                &mut trial,
                self.upright,
                side,
                self.toe,
                self.camber,
                speed,
            )?;
            // The strut inertia stays in chassis axes at assembly. Only
            // its joint frame is inclined along the spring hardpoints.
            let center = mirror((self.spring.chassis + self.spring.upright) * 0.5, side);
            let strut =
                trial.add_body(mount.component(self.strut.mass, self.strut.inertia, center)?);
            let [x, y, z] = self.joint_axes(side)?.map(|d| base.direction_to_world(d));
            let tip = base.point_to_world(local(self.spring.upright));
            let top = base.point_to_world(local(self.spring.chassis));
            // ChLinkLock measures the strut in the frame of its second body: the guide axis turns with the upright.
            let guide = Joint::cylindrical(upright, strut, tip, z, trial.bodies())?;
            let pivot = Joint::universal(chassis, strut, top, x, y, trial.bodies())?;
            let cylinder = trial.joints.len();
            trial.joints.extend([guide, pivot]);
            let arm = self.lower.install(
                &mount,
                &mut trial,
                chassis,
                (upright, Quat::IDENTITY),
                side,
                false,
            )?;
            let tierod = mount.rod(&mut trial, support, upright, side, self.tierod)?;
            let mut element = |e: &StrutElement| {
                let anchor = mirror(e.upright - self.upright.com, side);
                let id = trial
                    .add_tsda(chassis, upright, local(e.chassis), anchor, e.law.clone())
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                upright,
                strut,
                lower: arm.body,
                hinge: arm.hinge?,
                ball: arm.ball,
                cylinder,
                universal: cylinder + 1,
                tierod,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(StrutAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            lower: sides.map(|s| s.lower),
            struts: sides.map(|s| s.strut),
            hinges: sides.map(|s| s.hinge),
            balls: sides.map(|s| s.ball),
            cylinders: sides.map(|s| s.cylinder),
            universals: sides.map(|s| s.universal),
            tierods: sides.map(|s| s.tierod),
            shocks: sides.map(|s| s.shock),
            springs: sides.map(|s| s.spring),
            track: 2. * self.spindle.com.y,
        })
    }
}
