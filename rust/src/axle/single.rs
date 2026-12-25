//! ChSingleWishbone: a control arm pivoting about chassis X, a steering upright on a revolute kingpin at its outer end,
//! one shock per side and a tie rod that is a distance constraint or a body. The arm pivot and the kingpin are ChJoint
//! REVOLUTE (ChSingleWishbone.cpp:166-176): ChLinkLockRevolute, or a bushing for the pivot with "Bushing Data".
use super::{
    add_vehicle_joint, connect, double::principal_frame, mirror, positive, Element, Hub, JointType,
    Mount, PivotSpec, Spindle, Tierod, TierodSpec, Upright,
};
use crate::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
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
    /// Products of inertia (Ixy, Ixz, Iyz) of the upright in kg·m², in its centroidal frame (the chassis axes).
    pub upright_products: Vec3,
    pub arm: SingleArm,
    /// Inboard and outboard tie rod hardpoints.
    pub tierod: [Vec3; 2],
    /// Omit for a massless distance constraint (SingleWishbone::UseTierodBodies).
    pub tierod_body: Option<TierodSpec>,
    /// The "Bushing Data" of a tie rod body (SingleWishbone::getTierodBushingData): both tie rod joints are bushings.
    pub tierod_bushing: Option<PivotSpec>,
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
    /// Products of inertia (Ixy, Ixz, Iyz) in kg·m², in the arm frame.
    pub products: Vec3,
    pub radius: f64,
    pub chassis: Vec3,
    pub upright: Vec3,
    /// The "Bushing Data" of the arm (SingleWishbone::getCABushingData): the chassis pivot is a bushing.
    pub bushing: Option<PivotSpec>,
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
    /// Inner arm pivots (ChLinkLockRevolute); None where the pivot is a bushing.
    pub hinges: [Option<usize>; 2],
    /// Bushings of the inner arm pivots ([System::bushing]) with arm bushing data.
    pub bushings: [Option<usize>; 2],
    /// Outer arm pivots at the steering uprights (ChLinkLockRevolute).
    pub kingpins: [usize; 2],
    /// Tie rod distance constraints; None with tie rod bodies.
    pub tierods: [Option<usize>; 2],
    /// Tie rod bodies with their joints or bushings (UseTierodBodies).
    pub links: Option<[Tierod; 2]>,
    /// Spring-damper IDs for [System::spring_state].
    pub shocks: [usize; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    arm: usize,
    hinge: Option<usize>,
    bushing: Option<usize>,
    kingpin: usize,
    tierod: Option<usize>,
    link: Option<Tierod>,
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
    /// Read Chrono SingleWishbone::Create: moments and products of inertia of the upright and arm, the optional
    /// bushing of the arm pivot, a tie rod that is a distance constraint or a body (with optional bushing data) and a
    /// single force element per side.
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
        if spindle.contains("Bushing Data") {
            return None;
        }
        let (inertia, products) = super::double::moments_and_products(control)?;
        let (upright, upright_products) = Upright::with_products(part.object("Upright")?)?;
        // SingleWishbone::Create reads the "Bushing Data" of a tie rod body only.
        let (tierod_body, tierod_bushing) = TierodSpec::body_from_object(rod)?;
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright,
            upright_products,
            arm: SingleArm {
                mass: control.number("Mass")?,
                com: control.vector("COM")?,
                inertia,
                products,
                radius: control.number("Radius")?,
                chassis: control.vector("Location Chassis")?,
                upright: control.vector("Location Upright")?,
                bushing: if control.contains("Bushing Data") {
                    Some(PivotSpec::from_object(control.object("Bushing Data")?)?)
                } else {
                    None
                },
            },
            tierod: [
                rod.vector("Location Chassis")?,
                rod.vector("Location Upright")?,
            ],
            tierod_body,
            tierod_bushing,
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
            && super::double::valid_tensor(self.upright.inertia, self.upright_products)
            && super::double::valid_tensor(a.inertia, a.products)
            && a.bushing.is_none_or(PivotSpec::valid)
            && self.tierod_body.is_none_or(TierodSpec::valid_body)
            && self.tierod_bushing.is_none_or(PivotSpec::valid)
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
        let chassis_axes = base.frame().rotation;
        let mut add_side = |side: f64, speed: f64| {
            let local = |point| location + mirror(point, side);
            let u = self.upright;
            let mut body = mount.component(u.mass, u.inertia, mirror(u.com, side))?;
            if self.upright_products != Vec3::ZERO {
                // ChSingleWishbone.cpp:137-139: the upright keeps the chassis orientation.
                principal_frame(&mut body, chassis_axes, u.inertia, self.upright_products)?;
            }
            let angles = [self.toe, self.camber];
            let (upright, hub) =
                mount.add_upright_body(&mut trial, body, side, angles, speed, -1.)?;
            let a = &self.arm;
            let orientation = a.orientation(side)?;
            let mut body = mount.component(a.mass, a.inertia, mirror(a.com, side))?;
            body.orientation = chassis_axes * orientation;
            if a.products != Vec3::ZERO {
                principal_frame(&mut body, chassis_axes * orientation, a.inertia, a.products)?;
            }
            let arm = trial.add_body(body);
            // ChSingleWishbone.cpp:166-176: the pivot frame turns chassis Z onto chassis X; the kingpin frame has the
            // chassis axes.
            let pivot_axes =
                chassis_axes * Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
            let at = |point| base.point_to_world(local(point));
            let (hinge, bushing) = add_vehicle_joint(
                &mut trial,
                JointType::Revolute,
                [chassis, arm],
                Frame::new(at(a.chassis), pivot_axes),
                a.bushing.as_ref(),
            )?;
            let (kingpin, _) = add_vehicle_joint(
                &mut trial,
                JointType::Revolute,
                [arm, upright],
                Frame::new(at(a.upright), chassis_axes),
                None,
            )?;
            let (tierod, link) = if let Some(spec) = &self.tierod_body {
                // The spherical joint of the tie rod has the world axes (ChSingleWishbone.cpp:198-199).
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
            let anchor = orientation
                .conjugate()
                .rotate(mirror(self.shock.arm - a.com, side));
            // A principal frame turns the arm body: express the anchor in its axes.
            let anchor = if a.products == Vec3::ZERO {
                anchor
            } else {
                trial.body(arm)?.point_to_local(at(self.shock.arm))
            };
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
                bushing,
                kingpin: kingpin?,
                tierod,
                link,
                shock,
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
        Some(SingleAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            arms: sides.map(|s| s.arm),
            hinges: sides.map(|s| s.hinge),
            bushings: sides.map(|s| s.bushing),
            kingpins: sides.map(|s| s.kingpin),
            tierods: sides.map(|s| s.tierod),
            links,
            shocks: sides.map(|s| s.shock),
            track: 2. * self.spindle.com.y,
        })
    }
}
