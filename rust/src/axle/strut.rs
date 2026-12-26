//! MacPherson suspension with a telescoping strut, one lower control arm
//! and a steering tie rod on each side: a distance constraint or a tie rod body.
use super::{connect, mirror, on_body, reference_base, Hub, Mount, Tierod};
use crate::{
    chassis::Chassis,
    coupled::Couplings,
    joints::Joint,
    math::{Frame, Quat, Vec3},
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
    /// Lower control arm pivots on the chassis (ChLinkLockRevolute), None where the arm has bushing data.
    pub hinges: [Option<usize>; 2],
    /// The lower control arm pivot bushings ([System::bushing]), None for a rigid pivot.
    pub bushings: [Option<usize>; 2],
    /// Lower control arm ball joints at the uprights.
    pub balls: [usize; 2],
    /// Cylindrical guides between struts and uprights.
    pub cylinders: [usize; 2],
    /// Upper strut mounts on the chassis.
    pub universals: [usize; 2],
    /// Distance constraints of the tie rods, None where the tie rods are bodies.
    pub tierods: [Option<usize>; 2],
    /// The tie rod bodies and their joints (UseTierodBodies).
    pub links: Option<[Tierod; 2]>,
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
    hinge: Option<usize>,
    bushing: Option<usize>,
    ball: usize,
    cylinder: usize,
    universal: usize,
    tierod: Option<usize>,
    link: Option<Tierod>,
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
        self.install_standard(
            (world, train, couplings),
            (chassis, Frame::IDENTITY),
            location,
            spin,
            steering,
        )
    }

    /// [Self::install] with `location` in chassis reference coordinates, also when
    /// the chassis principal axes are rotated relative to that frame.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn install_mounted(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: Chassis,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<StrutAxle> {
        self.install_standard(
            (world, train, couplings),
            (chassis.body, chassis.reference),
            location,
            spin,
            steering,
        )
    }

    fn install_standard(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        (chassis, reference): (usize, Frame),
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<StrutAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = &reference_base(world.body(chassis)?, reference)?;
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
            let (tierod, link) = if let Some(spec) = &self.tierod_body {
                // The spherical joint of the tie rod has the world axes (ChMacPhersonStrut.cpp:257-258).
                let points = self.tierod.map(|p| mirror(p, side));
                let link = spec.install(
                    &mount,
                    &mut trial,
                    support,
                    upright,
                    points,
                    Quat::IDENTITY,
                    self.tierod_bushing.as_ref(),
                )?;
                (None, Some(link))
            } else {
                (
                    Some(mount.rod(&mut trial, support, upright, side, self.tierod)?),
                    None,
                )
            };
            let mut element = |e: &StrutElement| {
                let anchor = mirror(e.upright - self.upright.com, side);
                let id = trial
                    .add_tsda(
                        chassis,
                        upright,
                        on_body(reference, local(e.chassis)),
                        anchor,
                        e.law.clone(),
                    )
                    .ok()?;
                (trial.spring_state(id)?.length > 0.).then_some(id)
            };
            Some(Side {
                hub,
                upright,
                strut,
                lower: arm.body,
                hinge: arm.hinge,
                bushing: arm.bushing,
                ball: arm.ball,
                cylinder,
                universal: cylinder + 1,
                tierod,
                link,
                shock: element(&self.shock)?,
                spring: element(&self.spring)?,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let links = match sides.map(|s| s.link) {
            [Some(left), Some(right)] => Some([left, right]),
            [None, None] => None,
            _ => return None,
        };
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
            bushings: sides.map(|s| s.bushing),
            balls: sides.map(|s| s.ball),
            cylinders: sides.map(|s| s.cylinder),
            universals: sides.map(|s| s.universal),
            tierods: sides.map(|s| s.tierod),
            links,
            shocks: sides.map(|s| s.shock),
            springs: sides.map(|s| s.spring),
            track: 2. * self.spindle.com.y,
        })
    }
}
