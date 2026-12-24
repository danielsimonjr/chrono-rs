//! Single-wishbone suspension with a chassis pivot along X and an
//! independently steering upright at the outer end of each control arm.
use super::{connect, mirror, positive, Element, Hub, Mount, Spindle, Upright};
use crate::{
    coupled::Couplings,
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_json::Object,
};

#[cfg(test)]
mod tests;

/// Left-side hardpoints in the chassis-aligned suspension frame, in metres.
#[derive(Clone, Debug, PartialEq)]
pub struct SingleSpec {
    pub spindle: Spindle,
    pub upright: Upright,
    pub arm: SingleArm,
    /// Inboard and outboard anchors for a massless steering tie rod.
    pub tierod: [Vec3; 2],
    /// Combined spring and damper between the chassis and the control arm.
    pub shock: Element,
    pub axle_inertia: f64,
    /// Wheel alignment in radians.
    pub camber: f64,
    pub toe: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SingleArm {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub chassis: Vec3,
    pub upright: Vec3,
}

/// Component IDs in left, right order. Save with the coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SingleAxle {
    pub spindles: [usize; 2],
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub uprights: [usize; 2],
    pub arms: [usize; 2],
    /// Inner arm pivots.
    pub hinges: [usize; 2],
    /// Outer arm pivots at the steering uprights.
    pub kingpins: [usize; 2],
    pub tierods: [usize; 2],
    /// Spring-damper IDs for [System::spring_state].
    pub shocks: [usize; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    arm: usize,
    hinge: usize,
    kingpin: usize,
    tierod: usize,
    shock: usize,
}

impl SingleArm {
    // ChSingleWishbone directs local Y outwards along the arm. Normalize
    // the transverse axes as well when the two pivots differ in height.
    fn orientation(self, side: f64) -> Option<Quat> {
        let axis = mirror(self.upright - self.chassis, side);
        if !axis.norm().is_normal() {
            return None;
        }
        let y = axis.normalized();
        let transverse = y.cross(Vec3::Z);
        if transverse.norm() <= 1e-12 {
            return None;
        }
        let x = transverse.normalized();
        Some(Quat::from_axes(x, y, x.cross(y)))
    }
}

impl SingleSpec {
    /// Read Chrono SingleWishbone with diagonal centroidal inertias, rigid
    /// pivots, a massless tie rod and a single force element per side.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        if part.part()? != ("Suspension", "SingleWishbone")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = part.object("Spindle")?;
        let control = part.object("Control Arm")?;
        let rod = part.object("Tierod")?;
        if spindle.contains("Bushing Data")
            || !rod.only_keys(&["Location Chassis", "Location Upright"])
        {
            return None;
        }
        // Both parts use the same COM and diagonal inertia representation.
        let body = Upright::from_object(control)?;
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright: Upright::from_object(part.object("Upright")?)?,
            arm: SingleArm {
                mass: body.mass,
                com: body.com,
                inertia: body.inertia,
                radius: body.radius,
                chassis: control.vector("Location Chassis")?,
                upright: control.vector("Location Upright")?,
            },
            tierod: [
                rod.vector("Location Chassis")?,
                rod.vector("Location Upright")?,
            ],
            shock: Element::from_object(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let a = self.arm;
        self.spindle.valid()
            && self.upright.valid()
            && a.com.is_finite()
            && a.orientation(1.).is_some()
            && positive(&[
                a.mass,
                a.radius,
                a.inertia.x,
                a.inertia.y,
                a.inertia.z,
                self.axle_inertia,
                (self.tierod[1] - self.tierod[0]).norm(),
            ])
            && self.shock.valid()
            && self.toe.is_finite()
            && self.camber.is_finite()
    }

    /// Assemble both sides atomically. Pass the chassis-local origin, left
    /// and right relative spindle spins about +Y (rad/s), and an optional
    /// steering body. Omit it to anchor the tie rods to the chassis.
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
    ) -> Option<SingleAxle> {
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
            let local = |point| location + mirror(point, side);
            let (upright, hub) =
                mount.add_upright(&mut trial, self.upright, side, self.toe, self.camber, speed)?;
            let a = self.arm;
            let orientation = a.orientation(side)?;
            let mut body = mount.component(a.mass, a.inertia, mirror(a.com, side))?;
            body.orientation = base.frame().rotation * orientation;
            let arm = trial.add_body(body);
            let hinge = trial.joints.len();
            let pivot = Joint::revolute(
                chassis,
                arm,
                base.point_to_world(local(a.chassis)),
                base.direction_to_world(Vec3::X),
                trial.bodies(),
            )?;
            let kingpin = Joint::revolute(
                arm,
                upright,
                base.point_to_world(local(a.upright)),
                base.direction_to_world(Vec3::Z),
                trial.bodies(),
            )?;
            trial.joints.extend([pivot, kingpin]);
            let tierod = mount.rod(&mut trial, support, upright, side, self.tierod)?;
            let anchor = orientation
                .conjugate()
                .rotate(mirror(self.shock.arm - a.com, side));
            let shock = trial
                .add_tsda(
                    chassis,
                    arm,
                    local(self.shock.chassis),
                    anchor,
                    self.shock.law.clone(),
                )
                .ok()?;
            (trial.spring_state(shock)?.length > 0.).then_some(Side {
                hub,
                upright,
                arm,
                hinge,
                kingpin: hinge + 1,
                tierod,
                shock,
            })
        };
        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.hub);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(SingleAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            arms: sides.map(|s| s.arm),
            hinges: sides.map(|s| s.hinge),
            kingpins: sides.map(|s| s.kingpin),
            tierods: sides.map(|s| s.tierod),
            shocks: sides.map(|s| s.shock),
            track: 2. * self.spindle.com.y,
        })
    }
}
