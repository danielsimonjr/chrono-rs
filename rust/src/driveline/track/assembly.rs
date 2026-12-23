use super::{
    damper::{RateLaw, Shock},
    idler::Tensioner,
    SinglePinLayout, TrackAssemblyParts, TrackShoe,
};
use crate::{
    coupled::Coupling,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    tsda::{ForceLaw, Response},
};
use core::f64::consts::FRAC_PI_2;

/// The bodies and elements of one installed single-pin assembly.
///
/// A single-pin track assembly as bodies, joints and force elements of a
/// [System], as `ChTrackAssembly::Initialize` builds it from
/// `ChSprocketSinglePin`, `ChTrackBrakeSimple`, `ChTranslationalDamperSuspension`,
/// `ChTranslationalIdler`, `ChDoubleTrackWheel` and `ChTrackShoeSinglePin`.
///
/// The bodies are added in the order of Chrono: the sprocket gear, then the arm and
/// the road wheel of each suspension, the idler carrier and the idler wheel, the
/// rollers, then the shoes in assembly order. Lengths are in m, masses in kg, inertias in kg·m².
///
/// * The gear turns on a `ChLinkLockRevolute` about the chassis Y axis. Its axle is a
///   shaft of the axle inertia, coupled to the gear about the gear's -Y axis as
///   `ChShaftBodyRotation`; [SinglePinAssembly::coupling] holds the coupling.
/// * Each arm turns on a `ChLinkLockRevolute` at the chassis pin about the suspension Y
///   axis, with the torsional spring (`ChLinkRSDA`: preload, stiffness and damping
///   about the same axis) and, when the suspension has its shock, the translational
///   damper from the chassis point to the arm point (`ChLinkTSDA`).
/// * The carrier slides on a `ChLinkLockPrismatic` along the pitched X axis of the idler
///   frame, with the guide on the carrier (marker 2 of the C++ joint), pushed by the tensioner (`ChLinkTSDA` with preload, free length, stiffness
///   and damping, from the chassis point to the carrier point).
/// * Each wheel turns on a `ChLinkLockRevolute` about its Y axis on its arm or carrier.
///   A roller (ChTrackAssembly.h:57, :81, :138) is a track wheel that turns on the
///   chassis, as `ChTrackAssembly::Initialize` attaches it; rollers do not enter the
///   chain layout, as in `ChTrackAssemblySinglePin::Assemble`.
/// * Shoe `i` connects to shoe `i + 1` (the last to the first) at its pin, half a pitch
///   ahead in the direction of the chain: shoe 0 by a `ChLinkLockSpherical`, shoe 1 by a
///   `ChLinkUniversal` about the Z axis of the next shoe and the Y axis of shoe 1, and
///   every other shoe by a `ChLinkLockRevolute` about its Y axis. The next shoe is body 1
///   of each joint, as in `ChTrackShoeSinglePin::Connect`.
/// * The brake (`ChTrackBrakeSimple` or `ChTrackBrakeShafts`) adds no load without a
///   braking input and is not built. The shaft, the chassis connection and the clutch row
///   of `ChTrackBrakeShafts` change a compiled rig step by 2.8e-11 m/s only.
///
/// The bodies have no collision shapes: the contacts of the track come from
/// [crate::physics::System::set_custom_contacts].
///
/// Not supported (the installer returns `None`): a locked arm, rotational
/// damper suspensions, curve spring or damper laws, a distance idler, single track
/// wheels, and the bending RSDA or bushings between shoes.
#[derive(Clone, Debug, PartialEq)]
pub struct SinglePinAssembly {
    /// The gear body.
    pub sprocket: usize,
    /// Arm and road wheel body of each suspension.
    pub arms: Vec<usize>,
    pub road_wheels: Vec<usize>,
    /// Idler carrier and idler wheel bodies.
    pub carrier: usize,
    pub idler_wheel: usize,
    /// Roller wheel bodies in the order of the description (`ChTrackAssembly::GetRoller`).
    pub rollers: Vec<usize>,
    /// Shoe bodies in assembly order (empty without a track).
    pub shoes: Vec<usize>,
    /// The spring index ([System::spring_state]) of the tensioner.
    pub tensioner: usize,
    /// The spring index of the shock of each suspension, if it has one.
    pub shocks: Vec<Option<usize>>,
    /// The joint index of the gear revolute.
    pub sprocket_joint: usize,
    /// The coupling of the axle shaft (the shaft index given to the installer) to
    /// the gear.
    pub coupling: Coupling,
    /// The axle inertia in kg·m².
    pub axle_inertia: f64,
    /// The chain runs counter-clockwise seen from +Y: the sprocket is in front.
    pub ccw: bool,
}

fn linear(law: &RateLaw) -> Option<f64> {
    match law {
        RateLaw::Linear(c) => Some(*c),
        RateLaw::Curve(_) => None,
    }
}

fn body(world: &mut System, mass: f64, frame: Frame, inertia: Vec3) -> Option<usize> {
    let mut body = Body::new(mass, frame.position).ok()?;
    body.orientation = frame.rotation;
    body.inertia = inertia;
    (inertia.is_finite() && inertia.x > 0. && inertia.y > 0. && inertia.z > 0.)
        .then(|| world.add_body(body))
}

fn joint(world: &mut System, joint: Option<Joint>) -> Option<usize> {
    world.joints.push(joint?);
    Some(world.joints.len() - 1)
}

impl SinglePinAssembly {
    /// Build the assembly of `parts` on the body `chassis` of `world`, at `location`
    /// in the chassis reference frame, with its shoes when `create_shoes` is set.
    /// `shaft` names the axle shaft of [Self::coupling]. On `None` the world may hold
    /// part of the assembly: build into a copy.
    pub fn install(
        world: &mut System,
        parts: &TrackAssemblyParts,
        chassis: usize,
        location: Vec3,
        create_shoes: bool,
        shaft: usize,
    ) -> Option<Self> {
        let d = &parts.description;
        let TrackShoe::SinglePin(shoe) = &parts.shoe else {
            return None;
        };
        if parts.rollers.len() != d.rollers.len()
            || d.shoes.rsda.is_some()
            || d.shoes.bushing.is_some()
            || !location.is_finite()
        {
            return None;
        }
        let base = world.body(chassis)?;
        let chassis_frame = Frame::new(base.position, base.orientation);
        let y2z = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        // Sprocket: ChSprocket::Initialize.
        let gear_at = Frame::new(
            chassis_frame.transform_point(location + d.sprocket.location),
            chassis_frame.rotation,
        );
        let s = &parts.sprocket;
        let sprocket = body(world, s.gear_mass, gear_at, s.gear_inertia)?;
        let bodies = world.bodies();
        let sprocket_joint = joint(
            world,
            Joint::lock_revolute(
                chassis,
                sprocket,
                Frame::new(gear_at.position, gear_at.rotation * y2z),
                bodies,
            ),
        )?;
        let coupling = Coupling::Rotation {
            shaft,
            body: sprocket,
            axis: -Vec3::Y,
        };
        // Suspensions: ChTranslationalDamperSuspension::Construct, then the road wheel.
        let mut arms = Vec::new();
        let mut road_wheels = Vec::new();
        let mut shocks = Vec::new();
        for (r, p) in d.suspensions.iter().zip(&parts.suspensions) {
            let susp = &p.suspension;
            if r.lock_arm || susp.spring_damper.is_none() {
                return None;
            }
            let pose = susp.arm_pose(chassis_frame, location + r.location)?;
            let arm = body(world, susp.arm_mass, pose.arm, susp.arm_inertia)?;
            let bodies = world.bodies();
            joint(
                world,
                Joint::lock_revolute(chassis, arm, pose.joint, bodies),
            )?;
            let axis = pose.joint.rotation.rotate(Vec3::Z);
            world
                .add_torsion(
                    chassis,
                    arm,
                    axis,
                    linear(&susp.spring)?,
                    susp.spring_damper?,
                    susp.preload,
                )
                .ok()?;
            if susp.rest_angle != 0. {
                return None;
            }
            let shock = match (&susp.shock, r.has_shock) {
                (_, false) => None,
                (Shock::Translational { law, .. }, true) => {
                    let [c, a] = pose.shock?;
                    let law = ForceLaw {
                        rest_length: (a - c).norm(),
                        spring: Response::Linear(0.),
                        damper: Response::Linear(linear(law)?),
                        stops: None,
                        preload: 0.,
                        stop_curves: None,
                    };
                    let (lc, la) = local(world, chassis, arm, c, a)?;
                    Some(world.add_tsda(chassis, arm, lc, la, law).ok()?)
                }
                (Shock::Rotational(_), true) => return None,
            };
            let wheel = wheel(world, &p.wheel, chassis_frame, location + r.location, arm)?;
            arms.push(arm);
            road_wheels.push(wheel);
            shocks.push(shock);
        }
        // Idler: ChTranslationalIdler::Construct, then the idler wheel.
        let idler = &parts.idler;
        let Tensioner::Spring {
            free_length,
            preload,
            spring,
            damper,
            ..
        } = &idler.tensioner
        else {
            return None;
        };
        let pose = idler.carrier_pose(chassis_frame, location + d.idler.location)?;
        let carrier = body(
            world,
            idler.carrier_mass,
            pose.carrier,
            idler.carrier_inertia,
        )?;
        let bodies = world.bodies();
        // ChLinkLockPrismatic::Initialize(chassis, carrier) puts its reference marker,
        // marker 2, on the carrier: the guide moves with the carrier. The guide of
        // Joint::Prismatic follows its first body.
        joint(
            world,
            Joint::prismatic(
                carrier,
                chassis,
                pose.joint.position,
                pose.joint.rotation.rotate(Vec3::Z),
                bodies,
            ),
        )?;
        let [tc, tk] = pose.tensioner;
        let (lc, lk) = local(world, chassis, carrier, tc, tk)?;
        let law = ForceLaw {
            rest_length: *free_length,
            spring: Response::Linear(linear(spring)?),
            damper: Response::Linear(linear(damper)?),
            stops: None,
            preload: *preload,
            stop_curves: None,
        };
        let tensioner = world.add_tsda(chassis, carrier, lc, lk, law).ok()?;
        let idler_wheel = wheel(
            world,
            &parts.idler_wheel,
            chassis_frame,
            location + d.idler.location,
            carrier,
        )?;
        // Rollers: ChTrackAssembly::Initialize, always on the chassis body.
        let mut rollers = Vec::new();
        for (r, p) in d.rollers.iter().zip(&parts.rollers) {
            rollers.push(wheel(
                world,
                p,
                chassis_frame,
                location + r.location,
                chassis,
            )?);
        }
        // Shoes: ChTrackAssemblySinglePin::Assemble, then ChTrackShoeSinglePin::Connect.
        let mut shoes = Vec::new();
        let mut ccw = true;
        if create_shoes {
            let layout: SinglePinLayout = parts.single_pin_spec(location)?.assemble()?;
            ccw = layout.ccw;
            for f in &layout.shoes {
                let frame = Frame::new(
                    chassis_frame.transform_point(f.position),
                    chassis_frame.rotation * f.rotation,
                );
                shoes.push(body(world, shoe.mass, frame, shoe.inertia)?);
            }
            let sign = if ccw { 1. } else { -1. };
            for i in 0..shoes.len() {
                let (this, next) = (shoes[i], shoes[(i + 1) % shoes.len()]);
                let b = world.body(this)?;
                let pin = b.position
                    + b.orientation
                        .rotate(Vec3::new(sign * shoe.pitch / 2., 0., 0.));
                let rotation = b.orientation;
                let bodies = world.bodies();
                let link = match i {
                    0 => Joint::spherical(next, this, pin, bodies),
                    1 => {
                        let frame = rotation * Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2);
                        let (na, nb) = (bodies.get(next)?, bodies.get(this)?);
                        Some(Joint::Anchored {
                            a: next,
                            b: this,
                            local_a: na.point_to_local(pin),
                            local_b: nb.point_to_local(pin),
                            rotation: Rotation::Universal {
                                axis_a: na.orientation.conjugate().rotate(frame.rotate(Vec3::X)),
                                axis_b: nb.orientation.conjugate().rotate(frame.rotate(Vec3::Y)),
                            },
                        })
                    }
                    _ => Joint::lock_revolute(
                        next,
                        this,
                        Frame::new(pin, rotation * Quat::from_axis_angle(Vec3::X, FRAC_PI_2)),
                        bodies,
                    ),
                };
                joint(world, link)?;
            }
        }
        Some(Self {
            sprocket,
            arms,
            road_wheels,
            carrier,
            idler_wheel,
            rollers,
            shoes,
            tensioner,
            shocks,
            sprocket_joint,
            coupling,
            axle_inertia: s.axle_inertia,
            ccw,
        })
    }
}

fn local(world: &System, a: usize, b: usize, pa: Vec3, pb: Vec3) -> Option<(Vec3, Vec3)> {
    Some((
        world.body(a)?.point_to_local(pa),
        world.body(b)?.point_to_local(pb),
    ))
}

// ChTrackWheel::Initialize: the wheel at `location` with the chassis orientation, on a
// revolute about its Y axis to the carrier.
fn wheel(
    world: &mut System,
    parts: &super::TrackWheel,
    chassis: Frame,
    location: Vec3,
    carrier: usize,
) -> Option<usize> {
    if !parts.double {
        return None;
    }
    let pose = parts.pose(chassis, location)?;
    let id = body(world, parts.mass, pose.wheel, parts.inertia)?;
    let bodies = world.bodies();
    joint(world, Joint::lock_revolute(carrier, id, pose.joint, bodies))?;
    Some(id)
}
