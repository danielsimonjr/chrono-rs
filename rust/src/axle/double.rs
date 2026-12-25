//! Double wishbones with two rigid control arms per side. Each arm pivots
//! about its two inboard hardpoints and meets the upright at a ball joint.
use super::{add_vehicle_joint, connect, mirror, on_body, reference_base, Hub, JointType, Mount};
use crate::{
    chassis::Chassis,
    composite::MassProperties,
    coupled::Couplings,
    joints::Joint,
    loads::Matrix6,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};

#[cfg(test)]
mod inertia_tests;
mod json;
pub(in crate::axle) use json::{moments_and_products, valid_tensor};
pub use json::{ControlArm, DoubleSpec, Element, PivotSpec, TierodSpec};

/// Give a body the principal frame of the centroidal tensor with `moments`
/// and `products` (Ixy, Ixz, Iyz) expressed in the axes of `rotation`, as the
/// Pitman link does: a body here holds diagonal inertia only.
pub(in crate::axle) fn principal_frame(
    body: &mut Body,
    rotation: Quat,
    moments: Vec3,
    products: Vec3,
) -> Option<()> {
    let principal = MassProperties {
        mass: body.mass(),
        com: Vec3::ZERO,
        inertia: json::tensor(moments, products),
    }
    .principal_body()?;
    body.orientation = rotation * principal.orientation;
    body.inertia = principal.inertia;
    body.validate().ok()
}

/// A tie rod body (UseTierodBodies) from the inboard universal joint to the outboard ball joint. Without bushing data
/// the two are a ChLinkUniversal and a ChLinkLockSpherical (joint IDs); with getTierodBushingData both are bushings
/// (IDs of [System::bushing]), ball first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tierod {
    pub body: usize,
    pub universal: Option<usize>,
    pub ball: Option<usize>,
    /// The spherical and universal bushings when the tie rod has bushing data.
    pub bushings: Option<[usize; 2]>,
}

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
    /// Distance joint IDs for massless tie rods.
    pub tierods: [Option<usize>; 2],
    /// Body and joint IDs when the tie rods have mass.
    pub links: Option<[Tierod; 2]>,
    /// Rigid chassis pivots on each side, upper then lower.
    pub hinges: [[Option<usize>; 2]; 2],
    /// Compliant chassis pivots in the same order, queried by [System::bushing].
    pub bushings: [[Option<usize>; 2]; 2],
    /// Upright ball joints on each side, upper then lower.
    pub balls: [[usize; 2]; 2],
    pub track: f64,
}

#[derive(Clone, Copy)]
pub(super) struct ArmAssembly {
    pub(super) body: usize,
    pub(super) hinge: Option<usize>,
    pub(super) bushing: Option<usize>,
    pub(super) ball: usize,
}

#[derive(Clone, Copy)]
struct Side {
    hub: Hub,
    upright: usize,
    arms: [ArmAssembly; 2],
    tierod: Option<usize>,
    link: Option<Tierod>,
    shock: usize,
    spring: usize,
}

/// The diagonal of a revolute ChJoint bushing: [JointType::bushing_matrix] of [JointType::Revolute].
pub(crate) fn pivot_matrix(values: [f64; 3]) -> Matrix6 {
    JointType::Revolute.bushing_matrix(values)
}

impl TierodSpec {
    /// Add the tie rod body between `support` (the chassis or the steering link) and `outboard` (the upright or the
    /// knuckle), at the inboard and outboard hardpoints `points` (suspension frame). The body has Z along the rod and
    /// X in the plane of the rod and chassis X; the universal joint has the axes of the body at the inboard point and
    /// the spherical joint the axes `ball_axes` at the outboard point: the chassis axes in ChDoubleWishbone.cpp:271-276,
    /// the world axes (QUNIT) in ChMacPhersonStrut.cpp:257-262, ChMultiLink.cpp:303-308, ChSingleWishbone.cpp:198-203
    /// and ChHendricksonPRIMAXX.cpp:317-322. With `bushing` both joints are bushings (ChJoint::CreateBushing).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        support: usize,
        outboard: usize,
        points: [Vec3; 2],
        ball_axes: Quat,
        bushing: Option<&PivotSpec>,
    ) -> Option<Tierod> {
        let [inboard, outer] = points.map(|p| mount.base.point_to_world(mount.location + p));
        // The body aligns Z with the rod, then projects chassis X onto the plane normal to it for the first universal
        // axis.
        let direction = outer - inboard;
        if !direction.is_finite() || direction.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let z = direction.normalized();
        let normal = z.cross(mount.base.direction_to_world(Vec3::X));
        if normal.norm() <= 1e-12 {
            return None; // No unique universal frame for a longitudinal rod.
        }
        let y = normal.normalized();
        let x = y.cross(z);
        let center = (points[0] + points[1]) * 0.5;
        let mut rod = mount.component(self.mass, self.inertia, center)?;
        let rotation = Quat::from_axes(x, y, z);
        rod.orientation = rotation;
        let body = trial.add_body(rod);
        let (ball, ball_bushing) = add_vehicle_joint(
            trial,
            JointType::Spherical,
            [outboard, body],
            Frame::new(outer, ball_axes),
            bushing,
        )?;
        let (universal, universal_bushing) = add_vehicle_joint(
            trial,
            JointType::Universal,
            [support, body],
            Frame::new(inboard, rotation),
            bushing,
        )?;
        let bushings = match (ball_bushing, universal_bushing) {
            (Some(a), Some(b)) => Some([a, b]),
            _ => None,
        };
        Some(Tierod {
            body,
            universal,
            ball,
            bushings,
        })
    }
}

impl ControlArm {
    /// Add the arm with its pivot on `chassis` and its ball joint on the upright of `ball`, whose marker has the
    /// axes of the second member of `ball` in world coordinates.
    pub(super) fn install(
        &self,
        mount: &Mount<'_>,
        trial: &mut System,
        chassis: usize,
        (upright, ball_axes): (usize, Quat),
        side: f64,
        vehicle_frame: bool,
    ) -> Option<ArmAssembly> {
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
        let frame = Quat::from_axes(x, y, z);
        body.orientation = frame;
        if vehicle_frame {
            // ChDoubleWishbone turns the chassis-frame tensor into the arm
            // frame; the principal frame of the same tensor is equivalent.
            let chassis = mount.base.frame().rotation;
            principal_frame(&mut body, chassis, self.inertia, self.products)?;
        } else if self.products != Vec3::ZERO {
            principal_frame(&mut body, frame, self.inertia, self.products)?;
        }
        let arm = trial.add_body(body);
        let center = (front + back) * 0.5;
        // The pivot is ChJoint::REVOLUTE(chassis, arm) on the frame of Z along the pivot and Y normal to the arm plane
        // (ChDoubleWishbone.cpp:208-222, ChMacPhersonStrut.cpp:215-227, ChMultiLink.cpp:222-237): a
        // ChLinkLockRevolute, whose separation is measured in the axes of the chassis marker with two quaternion rows,
        // each clamped on its own at the recovery speed, or a bushing with the arm's bushing data.
        let (hinge, bushing) = add_vehicle_joint(
            trial,
            JointType::Revolute,
            [chassis, arm],
            Frame::new(center, Quat::from_axes(y, z, x)),
            self.bushing.as_ref(),
        )?;
        // The ball joint is a ChLinkLockSpherical(arm, upright) on `ball_axes`: the chassis axes in
        // ChDoubleWishbone.cpp:225-227, world axes (QUNIT) in ChMacPhersonStrut.cpp:233-234 and ChMultiLink.cpp:240-244.
        // The separation is measured in the axes of the upright marker.
        let ball = trial.joints.len();
        let spherical =
            Joint::lock_spherical_frame(arm, upright, Frame::new(tip, ball_axes), trial.bodies())?;
        trial.joints.push(spherical);
        Some(ArmAssembly {
            body: arm,
            hinge,
            bushing,
            ball,
        })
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
    ) -> Option<DoubleAxle> {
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
    ) -> Option<DoubleAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = &reference_base(world.body(chassis)?, reference)?;
        let tie_mount = steering.unwrap_or(chassis);
        world.body(tie_mount)?.validate().ok()?;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        // `chassisRot`, the axes in which the hardpoints are placed: the marker of the ball joints.
        let chassis_axes = mount.base.frame().rotation;
        let mut trial = world.clone();
        let mut add_side = |side: f64, speed: f64| {
            let local = |point| location + mirror(point, side);
            let u = self.upright;
            let mut body = mount.component(u.mass, u.inertia, mirror(u.com, side))?;
            if self.upright_products != Vec3::ZERO {
                // The upright keeps the chassis orientation in either inertia frame.
                let rotation = body.orientation;
                principal_frame(&mut body, rotation, u.inertia, self.upright_products)?;
            }
            let angles = [self.toe, self.camber];
            let (upright, hub) =
                mount.add_upright_body(&mut trial, body, side, angles, speed, -1.)?;
            let frame = self.vehicle_frame_inertia;
            let upper = self.upper.install(
                &mount,
                &mut trial,
                chassis,
                (upright, chassis_axes),
                side,
                frame,
            )?;
            let lower = self.lower.install(
                &mount,
                &mut trial,
                chassis,
                (upright, chassis_axes),
                side,
                frame,
            )?;
            let (tierod, link) = if let Some(spec) = &self.tierod_body {
                let points = self.tierod.map(|p| mirror(p, side));
                let link = spec.install(
                    &mount,
                    &mut trial,
                    tie_mount,
                    upright,
                    points,
                    chassis_axes,
                    self.tierod_bushing.as_ref(),
                )?;
                (None, Some(link))
            } else {
                let rod = mount.rod(&mut trial, tie_mount, upright, side, self.tierod)?;
                (Some(rod), None)
            };
            let mut add_element = |element: &Element| {
                let point = base.point_to_world(local(element.arm));
                let anchor = trial.body(lower.body)?.point_to_local(point);
                let id = trial
                    .add_tsda(
                        chassis,
                        lower.body,
                        on_body(reference, local(element.chassis)),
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
                tierod,
                link,
                shock: add_element(&self.shock)?,
                spring: add_element(&self.spring)?,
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
        Some(DoubleAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.upright),
            upper: sides.map(|s| s.arms[0].body),
            lower: sides.map(|s| s.arms[1].body),
            tierods: sides.map(|s| s.tierod),
            links,
            springs: sides.map(|s| s.spring),
            shocks: sides.map(|s| s.shock),
            hinges: sides.map(|s| s.arms.map(|arm| arm.hinge)),
            bushings: sides.map(|s| s.arms.map(|arm| arm.bushing)),
            balls: sides.map(|s| s.arms.map(|arm| arm.ball)),
            track: 2. * self.spindle.com.y,
        })
    }
}
