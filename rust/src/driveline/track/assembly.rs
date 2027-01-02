use super::{
    damper::{RateLaw, Shock, SuspensionForce},
    idler::Tensioner,
    AncfBelt, BandShoe, BandWeb, BushingData, DoublePinJoint, DoublePinShoeSpec, DoublePinTopology,
    ShoeContact, SinglePinLayout, TrackAssemblyParts, TrackShoe,
};
use crate::{
    coupled::Coupling,
    joints::{Joint, Rotation},
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    physics::{Body, Material, System},
    shaft::MotorFunction,
    tsda::{ForceLaw, Response},
};
use core::f64::consts::FRAC_PI_2;

/// The bodies and elements of one installed single-pin, double-pin or band assembly.
///
/// A track assembly as bodies, joints and force elements of a
/// [System], as `ChTrackAssembly::Initialize` builds it from
/// `ChSprocketSinglePin` or `ChSprocketDoublePin`, `ChTrackBrakeSimple`,
/// `ChTranslationalDamperSuspension`, `ChTranslationalIdler`, `ChDoubleTrackWheel` and
/// `ChTrackShoeSinglePin`, `ChTrackShoeDoublePin` or `ChTrackShoeBandBushing`.
///
/// The bodies are added in the order of Chrono: the sprocket gear, then the arm and
/// the road wheel of each suspension, the idler carrier and the idler wheel, the
/// rollers, then the shoes in assembly order (each double-pin shoe followed by its
/// connector, or its left and right connectors). Lengths are in m, masses in kg, inertias in kg·m².
///
/// * The gear turns on a `ChLinkLockRevolute` about the chassis Y axis. Its axle is a
///   shaft of the axle inertia, coupled to the gear about the gear's -Y axis as
///   `ChShaftBodyRotation`; [TrackAssembly::coupling] holds the coupling.
/// * Each arm turns on a `ChLinkLockRevolute` (with "Lock Arm", a `ChLinkLockLock` in the
///   same frame) at the chassis pin about the suspension Y
///   axis, with the torsional spring (`ChLinkRSDA`: preload, stiffness and damping
///   about the same axis) and, when the suspension has its shock, the translational
///   damper from the chassis point to the arm point (`ChLinkTSDA`) of
///   `ChTranslationalDamperSuspension`, or the rotational damper about the arm axis
///   (`ChLinkRSDA`) of `ChRotationalDamperSuspension`, whose spring has no damping.
/// * The carrier slides on a `ChLinkLockPrismatic` along the pitched X axis of the idler
///   frame, with the guide on the carrier (marker 2 of the C++ joint), pushed by the tensioner (`ChLinkTSDA` with preload, free length, stiffness
///   and damping, from the chassis point to the carrier point).
/// * A distance idler (`ChDistanceIdler`) instead turns its carrier on a `ChLinkLockRevolute`
///   about the Y axis of the idler frame at the chassis point, and a `ChLinkLockLinActuator`
///   from the arm of the last suspension (marker 1) to the carrier (marker 2) drives the
///   distance of its two points, see [TensionerLink::Actuator].
/// * Each wheel turns on a `ChLinkLockRevolute` about its Y axis on its arm or carrier.
///   A roller (ChTrackAssembly.h:57, :81, :138) is a track wheel that turns on the
///   chassis, as `ChTrackAssembly::Initialize` attaches it; rollers do not enter the
///   chain layout, as in `ChTrackAssemblySinglePin::Assemble`.
/// * Single-pin shoe `i` connects to shoe `i + 1` (the last to the first) at its pin, half a pitch
///   ahead in the direction of the chain: shoe 0 by a `ChLinkLockSpherical`, shoe 1 by a
///   `ChLinkUniversal` about the Z axis of the next shoe and the Y axis of shoe 1, and
///   every other shoe by a `ChLinkLockRevolute` about its Y axis. The next shoe is body 1
///   of each joint, as in `ChTrackShoeSinglePin::Connect`.
/// * A double-pin shoe connects to its connector and the connector to the next shoe. The one
///   connector of a shoe has the mass and inertia of the two
///   ([DoublePinShoeSpec::connector_body]). Without bushings its shoe 0 has a `ChLinkLockSpherical` and a
///   `ChLinkUniversal`, and every other shoe two `ChLinkLockRevolute`
///   (`ChTrackShoeDoublePin::Connect1`). Two connectors need bushings (`Connect2`).
/// * With "Bushing Data" every pin is a `ChLoadBodyBodyBushingGeneric` in the frame of the
///   revolute, with its free rotation about the pin (`ChJoint::CreateBushing`). Such a
///   bushing is stiff: the compiled `ChSolverBB` and `ChSolverPSOR` refuse it with an
///   exception, and [System::step] adds it to the matrix of the step.
/// * A band shoe (`ChTrackShoeBandBushing`) is a tread body and its web segments, joined to
///   each other and to the next tread by the bushings of the shoe.
/// * With "RSDA Data" every pin has a `ChLinkRSDA` about the Y axis of its first body, with
///   zero torque at parallel body axes (`ChTrackAssemblySegmented::TrackBendingFunctor`).
/// * The brake (`ChTrackBrakeSimple`) adds no load without a braking input and is not built.
///   [super::RigDynamics] adds the shaft and the clutch of a `ChTrackBrakeShafts`.
///
/// The bodies have no collision shapes: the contacts of the track come from
/// [crate::physics::System::set_custom_contacts].
///
/// Not supported (the installer returns `None`): curve spring or damper laws, single track
/// wheels, and a two-connector shoe without bushings (which C++ asserts).
#[derive(Clone, Debug, PartialEq)]
pub struct TrackAssembly {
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
    /// Mesh index and initial belt geometry for ANCF webs joined to the treads.
    pub ancf: Option<(usize, std::sync::Arc<AncfBelt>)>,
    /// Connector bodies of each shoe: none for a single-pin shoe, one, or left and right. For
    /// a band shoe, its web segments from the tread on.
    pub connectors: Vec<Vec<usize>>,
    /// The elements at the pins that `ChTrackShoe::GetTension` of each shoe reads (the pins
    /// between the shoe and its connectors, or the pin of a single-pin shoe).
    pub pins: Vec<Vec<PinLink>>,
    /// The tensioner of the idler.
    pub tensioner: TensionerLink,
    /// The shock of each suspension, if it has one.
    pub shocks: Vec<Option<ShockLink>>,
    /// The torsion index ([System::torsion]) of the spring of each suspension arm.
    pub arm_springs: Vec<usize>,
    /// The joint index of the gear revolute.
    pub sprocket_joint: usize,
    /// Whether the spring of each arm also holds the damper element of `ChTranslationalDamperSuspension`.
    pub arm_dampers: Vec<bool>,
    /// The element between the chassis and each arm: a joint, or the bushing of
    /// [DamperSuspension::arm_bushing](super::DamperSuspension::arm_bushing) with the chassis as body A.
    pub arm_joints: Vec<PinLink>,
    /// The joint index of each road wheel on its arm.
    pub road_wheel_joints: Vec<usize>,
    /// The torsion indices of the bending springs of the track (`ChLinkRSDA` at the pins), in the order of the shoes,
    /// and their stiffness in N·m/rad and damping in N·m·s/rad. None without a bending law.
    pub bending: Vec<usize>,
    pub bending_law: Option<[f64; 2]>,
    /// The joint index of the idler carrier (prismatic or revolute), of the idler wheel and
    /// of each roller.
    pub idler_joint: usize,
    pub idler_wheel_joint: usize,
    pub roller_joints: Vec<usize>,
    /// The coupling of the axle shaft (the shaft index given to the installer) to
    /// the gear.
    pub coupling: Coupling,
    /// The axle inertia in kg·m².
    pub axle_inertia: f64,
    /// The chain runs counter-clockwise seen from +Y: the sprocket is in front.
    pub ccw: bool,
    /// The chassis body and the assembly location in the chassis frame.
    pub chassis: usize,
    pub location: Vec3,
    /// The idler and suspension locations in the chassis frame (the assembly location
    /// plus the location of the part in the assembly).
    pub idler_location: Vec3,
    pub suspension_locations: Vec<Vec3>,
}

/// The element of a `ChJoint`: at a pin of the chain or between the chassis and an arm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PinLink {
    /// A joint index of the system.
    Joint(usize),
    /// A bushing index ([System::bushing]).
    Bushing(usize),
}

/// The shock of an installed suspension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShockLink {
    /// `ChTranslationalDamperSuspension`: the spring index ([System::spring_state]) of its
    /// `ChLinkTSDA` from the chassis point to the arm point.
    Spring(usize),
    /// `ChRotationalDamperSuspension`: the torsion index ([System::torsion]) of its
    /// `ChLinkRSDA` about the arm axis.
    Torsion(usize),
}

/// The tensioner of an installed idler.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TensionerLink {
    /// `ChTranslationalIdler`: the spring index ([System::spring_state]) of its `ChLinkTSDA`.
    Spring(usize),
    /// `ChDistanceIdler`: the joint index of its `ChLinkLockLinActuator`. The distance of
    /// the two marker points ramps from `initial` (the assembled distance) to `distance`
    /// in `time` seconds and then holds (`DistanceIdlerFunction`), plus the constant
    /// `offset` of the actuator. Lengths in m.
    Actuator {
        joint: usize,
        /// The last suspension arm (marker 1) and the carrier (marker 2).
        bodies: [usize; 2],
        /// The marker points in the axes of the arm and of the carrier.
        points: [Vec3; 2],
        initial: f64,
        distance: f64,
        time: f64,
        offset: f64,
        /// The actuator holds the final distance (the ramp has ended).
        holding: bool,
    },
}

impl TensionerLink {
    /// The spring index of a translational idler, `None` for a distance idler.
    pub fn spring(&self) -> Option<usize> {
        match *self {
            Self::Spring(i) => Some(i),
            Self::Actuator { .. } => None,
        }
    }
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

/// The material of each kind of body of an assembly, in any representation.
pub(super) struct PartMaterials<T> {
    pub sprocket: T,
    pub road_wheels: Vec<T>,
    pub idler_wheel: T,
    pub rollers: Vec<T>,
    pub shoe: T,
    /// The connectors of a double-pin shoe or the webs of a band shoe.
    pub link: Option<T>,
}

/// Round a material to the `float` values of Chrono.
pub(super) fn float(m: Material) -> Material {
    let f = |v: Option<f64>| v.map(|v| f64::from(v as f32));
    Material {
        friction: f(m.friction),
        restitution: f(m.restitution),
        stiffness: m.stiffness,
        damping: m.damping,
    }
}

impl TrackAssembly {
    pub(crate) fn attach_belt(
        &mut self,
        world: &mut System,
        belt: AncfBelt,
        compiled_quirks: bool,
    ) -> Option<()> {
        let shoe = belt.shoe();
        for &frame in belt.treads() {
            self.shoes
                .push(body(world, shoe.tread_mass, frame, shoe.tread_inertia)?);
            self.connectors.push(Vec::new());
            self.pins.push(Vec::new());
        }
        let mesh = belt.install_mesh(world, &self.shoes, compiled_quirks)?;
        self.ancf = Some((mesh, std::sync::Arc::new(belt)));
        Some(())
    }

    /// The contact materials of the parts on the bodies, in the single precision of Chrono: the
    /// gear, the road wheels, the idler wheel, the rollers, and the shoes with their connectors.
    /// A shoe has the material of its first contact shape (a band shoe that of its body); the
    /// connectors of a double-pin shoe have the one that meets the sprocket. `None`, with the
    /// materials before it set, for a shoe without contact shapes.
    pub(crate) fn set_materials(
        &self,
        world: &mut System,
        parts: &TrackAssemblyParts,
    ) -> Option<()> {
        let first = |c: &ShoeContact| c.materials.get(c.shapes.first()?.material).copied();
        let (shoe, link) = match &parts.shoe {
            TrackShoe::SinglePin(shoe) => (first(&shoe.contact)?, None),
            TrackShoe::DoublePin(shoe) => (first(&shoe.contact)?, Some(shoe.connector_material)),
            TrackShoe::Band(shoe) => (shoe.body_material, Some(shoe.body_material)),
        };
        let materials = PartMaterials {
            sprocket: parts.sprocket.material,
            road_wheels: parts.suspensions.iter().map(|s| s.wheel.material).collect(),
            idler_wheel: parts.idler_wheel.material,
            rollers: parts.rollers.iter().map(|p| p.material).collect(),
            shoe,
            link,
        };
        self.each_material(&materials, |id, m| {
            world.body_mut(id)?.material = float(m);
            Some(())
        })
    }

    /// Call `set` with each body that has contacts and its material.
    pub(super) fn each_material<T: Copy>(
        &self,
        parts: &PartMaterials<T>,
        mut set: impl FnMut(usize, T) -> Option<()>,
    ) -> Option<()> {
        set(self.sprocket, parts.sprocket)?;
        for (&w, &m) in self.road_wheels.iter().zip(&parts.road_wheels) {
            set(w, m)?;
        }
        set(self.idler_wheel, parts.idler_wheel)?;
        for (&r, &m) in self.rollers.iter().zip(&parts.rollers) {
            set(r, m)?;
        }
        for &s in &self.shoes {
            set(s, parts.shoe)?;
        }
        for &c in self.connectors.iter().flatten() {
            set(c, parts.link?)?;
        }
        Some(())
    }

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
        if parts.rollers.len() != d.rollers.len() || !location.is_finite() {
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
        let mut arm_joints = Vec::new();
        let mut arm_springs = Vec::new();
        let mut arm_dampers = Vec::new();
        let mut road_wheel_joints = Vec::new();
        for (r, p) in d.suspensions.iter().zip(&parts.suspensions) {
            let susp = &p.suspension;
            // The torsion spring of RotationalDamperSuspension (LinearSpringTorque) has no
            // damping; that of TranslationalDamperSuspension (LinearSpringDamperTorque) has.
            let spring_damping = match susp.shock {
                Shock::Rotational(_) => susp.spring_damper.unwrap_or(0.),
                Shock::Translational { .. } => susp.spring_damper?,
            };
            let (pose, basis) = susp.arm_pose_with_basis(
                chassis_frame,
                location + r.location,
                world.full_marker_rows(),
            )?;
            let arm = body(world, susp.arm_mass, pose.arm, susp.arm_inertia)?;
            let bodies = world.bodies();
            arm_joints.push(match susp.arm_bushing {
                _ if r.lock_arm => {
                    let weld = lock(chassis, arm, pose.joint, bodies);
                    PinLink::Joint(joint(world, weld)?)
                }
                Some(data) => revolute_bushing(world, chassis, arm, pose.joint, &data)?,
                None => {
                    if world.full_marker_rows() {
                        world.body_mut(arm)?.retain_basis(basis);
                    }
                    let hinge = Joint::lock_revolute(chassis, arm, pose.joint, world.bodies());
                    PinLink::Joint(joint(world, hinge)?)
                }
            });
            let frames = in_bodies(world, [chassis, arm], pose.joint.rotation)?;
            let spring = [linear(&susp.spring)?, spring_damping, susp.preload];
            arm_springs.push(rsda(world, [chassis, arm], frames, spring)?);
            arm_dampers.push(
                susp.spring_damper.is_some() && matches!(susp.shock, Shock::Translational { .. }),
            );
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
                    Some(ShockLink::Spring(
                        world.add_tsda(chassis, arm, lc, la, law).ok()?,
                    ))
                }
                (Shock::Rotational(law), true) => {
                    // ChRotationalDamperSuspension: a ChLinkRSDA about the arm axis with
                    // the LinearDamperTorque of the description.
                    let law = [0., linear(law)?, 0.];
                    Some(ShockLink::Torsion(rsda(
                        world,
                        [chassis, arm],
                        frames,
                        law,
                    )?))
                }
            };
            let (wheel, revolute) =
                wheel(world, &p.wheel, chassis_frame, location + r.location, arm)?;
            road_wheel_joints.push(revolute);
            arms.push(arm);
            road_wheels.push(wheel);
            shocks.push(shock);
        }
        // Idler: ChTranslationalIdler::Construct or ChDistanceIdler::Construct, then the
        // idler wheel.
        let idler = &parts.idler;
        let pose = idler.carrier_pose(chassis_frame, location + d.idler.location)?;
        let carrier = body(
            world,
            idler.carrier_mass,
            pose.carrier,
            idler.carrier_inertia,
        )?;
        let bodies = world.bodies();
        let idler_joint = world.joints.len();
        let tensioner = match &idler.tensioner {
            Tensioner::Spring {
                free_length,
                preload,
                spring,
                damper,
                ..
            } => {
                // ChLinkLockPrismatic::Initialize(chassis, carrier) puts its reference
                // marker, marker 2, on the carrier: the guide moves with the carrier. The
                // guide of Joint::Prismatic follows its first body.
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
                TensionerLink::Spring(world.add_tsda(chassis, carrier, lc, lk, law).ok()?)
            }
            Tensioner::Distance { time, distance, .. } => {
                joint(
                    world,
                    Joint::lock_revolute(chassis, carrier, pose.joint, bodies),
                )?;
                let arm = *arms.last()?;
                let [pa, pc] = pose.tensioner;
                let initial = (pa - pc).norm();
                // ChDistanceIdler asserts that the actuator extends.
                if !(initial < *distance && *time > 0.) {
                    return None;
                }
                let (la, lc) = local(world, arm, carrier, pa, pc)?;
                let mut link = TensionerLink::Actuator {
                    joint: world.joints.len(),
                    bodies: [arm, carrier],
                    points: [la, lc],
                    initial,
                    distance: *distance,
                    time: *time,
                    offset: 0.,
                    holding: false,
                };
                world.joints.push(link.actuator(world, false)?);
                if world.time() >= *time {
                    link.update(world)?;
                }
                link
            }
        };
        let (idler_wheel, idler_wheel_joint) = wheel(
            world,
            &parts.idler_wheel,
            chassis_frame,
            location + d.idler.location,
            carrier,
        )?;
        // Rollers: ChTrackAssembly::Initialize, always on the chassis body.
        let mut rollers = Vec::new();
        let mut roller_joints = Vec::new();
        for (r, p) in d.rollers.iter().zip(&parts.rollers) {
            let (id, revolute) = wheel(world, p, chassis_frame, location + r.location, chassis)?;
            rollers.push(id);
            roller_joints.push(revolute);
        }
        let chain = if create_shoes {
            Chain::install(world, parts, chassis_frame, location)?
        } else {
            Chain::default()
        };
        Some(Self {
            sprocket,
            arms,
            road_wheels,
            carrier,
            idler_wheel,
            rollers,
            shoes: chain.shoes,
            ancf: None,
            connectors: chain.connectors,
            pins: chain.pins,
            tensioner,
            shocks,
            arm_springs,
            arm_dampers,
            sprocket_joint,
            arm_joints,
            road_wheel_joints,
            bending: chain.bending,
            bending_law: parts.description.shoes.rsda.filter(|_| create_shoes),
            idler_joint,
            idler_wheel_joint,
            roller_joints,
            coupling,
            axle_inertia: s.axle_inertia,
            ccw: !chain.clockwise,
            chassis,
            location,
            idler_location: location + d.idler.location,
            suspension_locations: d
                .suspensions
                .iter()
                .map(|r| location + r.location)
                .collect(),
        })
    }

    /// `ChTrackAssemblySegmented::EnableTrackBendingStiffness`: switch the bending springs of all shoes on or off.
    /// They are on after the installation, and a track without them stays as it is. With `compiled_quirks` the call
    /// does the opposite, because `EnableTrackBendingStiffness(val)` of the shoes calls `SetDisabled(val)`
    /// (ChTrackShoeSinglePin.cpp:88, ChTrackShoeDoublePin.cpp:324). False, with `world` unchanged, when a spring is
    /// not in it.
    pub fn enable_track_bending_stiffness(
        &self,
        world: &mut System,
        enable: bool,
        compiled_quirks: bool,
    ) -> bool {
        let Some([stiffness, damping]) = self.bending_law else {
            return true;
        };
        let on = f64::from(enable != compiled_quirks);
        self.bending.iter().all(|&id| world.torsion(id).is_some())
            && self
                .bending
                .iter()
                .all(|&id| world.set_torsion_law(id, on * stiffness, on * damping, 0.))
    }

    /// `ReportSuspensionForce` of suspension `i` at the current state. With `compiled_quirks` the spring angle and rate
    /// of a `ChTranslationalDamperSuspension` with a spring damper are doubled, because it adds those of the damper to
    /// those of the spring (ChTranslationalDamperSuspension.cpp:175). None for an unknown suspension or `world`.
    pub fn suspension_force(
        &self,
        world: &System,
        i: usize,
        compiled_quirks: bool,
    ) -> Option<SuspensionForce> {
        let torsion = |id: usize| world.torsion(id)?.state(world.bodies());
        let [spring_torque, angle, rate] = torsion(*self.arm_springs.get(i)?)?;
        let twice = compiled_quirks && *self.arm_dampers.get(i)?;
        let elements = if twice { 2. } else { 1. };
        let [shock, shock_displacement, shock_velocity] = match *self.shocks.get(i)? {
            None => [0.; 3],
            Some(ShockLink::Spring(id)) => {
                let s = world.spring_state(id)?;
                [s.force, s.length, s.velocity]
            }
            Some(ShockLink::Torsion(id)) => torsion(id)?,
        };
        Some(SuspensionForce {
            spring_torque,
            spring_displacement: elements * angle,
            spring_velocity: elements * rate,
            shock,
            shock_displacement,
            shock_velocity,
        })
    }
}

/// The bodies and pins of the shoes.
#[derive(Default)]
struct Chain {
    clockwise: bool,
    shoes: Vec<usize>,
    connectors: Vec<Vec<usize>>,
    pins: Vec<Vec<PinLink>>,
    bending: Vec<usize>,
}

impl Chain {
    /// The shoes of `parts`, laid out by `ChTrackAssembly*Pin::Assemble` and joined by
    /// `ChTrackShoe*Pin::Connect`.
    fn install(
        world: &mut System,
        parts: &TrackAssemblyParts,
        chassis: Frame,
        location: Vec3,
    ) -> Option<Self> {
        match &parts.shoe {
            TrackShoe::SinglePin(shoe) => {
                let layout: SinglePinLayout = parts
                    .single_pin_spec(location)?
                    .assemble_markers(world.full_marker_rows())?;
                let mut chain = Self {
                    clockwise: !layout.ccw,
                    ..Self::default()
                };
                for &f in &layout.shoes {
                    let id = body(world, shoe.mass, chassis * f, shoe.inertia)?;
                    chain.shoes.push(id);
                    chain.connectors.push(Vec::new());
                }
                chain.connect_single(world, parts, shoe.pitch)?;
                Some(chain)
            }
            TrackShoe::DoublePin(shoe) => {
                let layout = parts.double_pin_spec(location)?.assemble()?;
                let two = shoe.shoe.topology == DoublePinTopology::TwoConnectors;
                let (mass, inertia) = shoe.connector_body(false);
                let mut chain = Self {
                    clockwise: !layout.ccw,
                    ..Self::default()
                };
                for f in &layout.shoes {
                    let id = body(world, shoe.mass, chassis * f.shoe, shoe.inertia)?;
                    chain.shoes.push(id);
                    let mut connectors =
                        vec![body(world, mass, chassis * f.connector_left, inertia)?];
                    if two {
                        connectors.push(body(world, mass, chassis * f.connector_right, inertia)?);
                    }
                    chain.connectors.push(connectors);
                }
                chain.connect_double(world, parts, shoe)?;
                Some(chain)
            }
            TrackShoe::Band(shoe) => {
                let BandWeb::Bushing { bushing, .. } = &shoe.web else {
                    return None;
                };
                let layout = parts.band_spec(location)?.assemble()?;
                let (mass, inertia, _) = shoe.web_segment();
                let mut chain = Self::default();
                for frames in &layout.shoes {
                    let (&tread, web) = frames.split_first()?;
                    let id = body(world, shoe.tread_mass, chassis * tread, shoe.tread_inertia)?;
                    chain.shoes.push(id);
                    let web = web.iter().map(|&f| body(world, mass, chassis * f, inertia));
                    chain.connectors.push(web.collect::<Option<_>>()?);
                }
                chain.connect_band(world, shoe, bushing)?;
                Some(chain)
            }
        }
    }

    // ChTrackShoeBandBushing::Connect: a bushing from the tread to the first web segment,
    // between the segments, and from the last one to the next tread.
    fn connect_band(
        &mut self,
        world: &mut System,
        shoe: &BandShoe,
        bushing: &BushingData,
    ) -> Option<()> {
        let (_, _, length) = shoe.web_segment();
        for i in 0..self.shoes.len() {
            let mut b = self.shoes[i];
            let mut ahead = Vec3::new(shoe.tooth_base_length / 2., 0., 0.);
            let next = self.shoes[(i + 1) % self.shoes.len()];
            for (n, &a) in self.connectors[i].iter().chain([&next]).enumerate() {
                let hinge = DoublePinJoint::Revolute;
                let link = pin(world, hinge, a, b, ahead, Some(bushing))?;
                if n == 0 {
                    self.pins.push(vec![link]);
                }
                b = a;
                ahead = Vec3::new(length / 2., 0., 0.);
            }
        }
        Some(())
    }

    fn sign(&self) -> f64 {
        if self.clockwise {
            -1.
        } else {
            1.
        }
    }

    // ChTrackShoeSinglePin::Connect.
    fn connect_single(
        &mut self,
        world: &mut System,
        parts: &TrackAssemblyParts,
        pitch: f64,
    ) -> Option<()> {
        let shoes = &parts.description.shoes;
        let local = Vec3::new(self.sign() * pitch / 2., 0., 0.);
        for i in 0..self.shoes.len() {
            let (this, next) = (self.shoes[i], self.shoes[(i + 1) % self.shoes.len()]);
            let kind = match i {
                _ if shoes.bushing.is_some() => DoublePinJoint::Revolute,
                0 => DoublePinJoint::Spherical,
                1 => DoublePinJoint::Universal,
                _ => DoublePinJoint::Revolute,
            };
            let link = if !world.full_marker_rows() || shoes.bushing.is_some() {
                pin(world, kind, next, this, local, shoes.bushing.as_ref())?
            } else {
                let link = single_pin(kind, next, this, local, world.bodies());
                PinLink::Joint(joint(world, link)?)
            };
            self.bending.extend(bend(world, this, next, shoes.rsda)?);
            self.pins.push(vec![link]);
        }
        Some(())
    }

    // ChTrackShoeDoublePin::Connect1 and Connect2.
    fn connect_double(
        &mut self,
        world: &mut System,
        parts: &TrackAssemblyParts,
        shoe: &DoublePinShoeSpec,
    ) -> Option<()> {
        let shoes = &parts.description.shoes;
        let bushing = shoes.bushing.as_ref();
        let sign = self.sign();
        let ahead = Vec3::new(sign * shoe.shoe.connector_length / 2., 0., 0.);
        for i in 0..self.shoes.len() {
            let (this, next) = (self.shoes[i], self.shoes[(i + 1) % self.shoes.len()]);
            let [own, onward] = shoe.shoe.joints(bushing.is_some(), i)?;
            let connectors = &self.connectors[i];
            let sides: &[f64] = if connectors.len() == 2 {
                &[0.5, -0.5]
            } else {
                &[0.]
            };
            let mut pins = Vec::with_capacity(2);
            for (&c, side) in connectors.iter().zip(sides) {
                let at = Vec3::new(sign * shoe.length / 2., side * shoe.shoe.width, 0.);
                pins.push(pin(world, own, c, this, at, bushing)?);
            }
            for &c in connectors {
                self.bending.extend(bend(world, this, c, shoes.rsda)?);
            }
            for &c in connectors {
                pin(world, onward, next, c, ahead, bushing)?;
            }
            for &c in connectors {
                self.bending.extend(bend(world, c, next, shoes.rsda)?);
            }
            self.pins.push(pins);
        }
        Some(())
    }
}

// ChTrackShoeSinglePin::Connect places the joint at the end of the
// current shoe (body B). ChFrame::TransformParentToLocal uses a matrix
// transpose for the point and a raw quaternion product for the marker.
// Normalizing the intermediate frame changes the initial closure error.
fn single_pin(
    kind: DoublePinJoint,
    a: usize,
    b: usize,
    local: Vec3,
    bodies: &[Body],
) -> Option<Joint> {
    use crate::mbd_matrix::Matrix33;
    let (first, second) = (bodies.get(a)?, bodies.get(b)?);
    let (qa, qb) = (first.orientation, second.orientation);
    let ra = Matrix33::from_raw_quaternion(qa)?;
    let rb = Matrix33::from_raw_quaternion(qb)?;
    let point = second.position + rb * local;
    let local_a = ra.transpose() * (point - first.position);
    let local_b = rb.transpose() * (point - second.position);
    let frame = match kind {
        DoublePinJoint::Spherical => Quat::IDENTITY,
        DoublePinJoint::Universal => qb * Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2),
        DoublePinJoint::Revolute => qb * Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
    };
    let marker_a = qa.conjugate() * frame;
    let marker_b = qb.conjugate() * frame;
    let rotation = match kind {
        DoublePinJoint::Spherical => Rotation::LockSpherical { marker_a, marker_b },
        DoublePinJoint::Universal => Rotation::UniversalMarkers { marker_a, marker_b },
        DoublePinJoint::Revolute => Rotation::LockRevolute { marker_a, marker_b },
    };
    (local_a.is_finite() && local_b.is_finite()).then_some(Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation,
    })
}

// The ChJoint of a pin at the point `local` of `b`, in the axes of `b`. `a` is body 1.
fn pin(
    world: &mut System,
    kind: DoublePinJoint,
    a: usize,
    b: usize,
    local: Vec3,
    bushing: Option<&BushingData>,
) -> Option<PinLink> {
    let base = world.body(b)?.frame();
    let at = base.transform_point(local);
    let hinge = Frame::new(
        at,
        base.rotation * Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
    );
    if let Some(data) = bushing {
        return revolute_bushing(world, a, b, hinge, data);
    }
    let bodies = world.bodies();
    let link = match kind {
        DoublePinJoint::Spherical => Joint::lock_spherical(a, b, at, bodies),
        DoublePinJoint::Universal => {
            let q = base.rotation * Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2);
            let (na, nb) = (bodies.get(a)?, bodies.get(b)?);
            Some(Joint::Anchored {
                a,
                b,
                local_a: na.point_to_local(at),
                local_b: nb.point_to_local(at),
                rotation: Rotation::Universal {
                    axis_a: na.orientation.conjugate().rotate(q.rotate(Vec3::X)),
                    axis_b: nb.orientation.conjugate().rotate(q.rotate(Vec3::Y)),
                },
            })
        }
        DoublePinJoint::Revolute => Joint::lock_revolute(a, b, hinge, bodies),
    };
    joint(world, link).map(PinLink::Joint)
}

// ChJoint::CreateBushing of a revolute about the Z axis of the world frame `hinge`.
fn revolute_bushing(
    world: &mut System,
    a: usize,
    b: usize,
    hinge: Frame,
    data: &BushingData,
) -> Option<PinLink> {
    let [k, c] = data.revolute();
    let mount = Bushing::new(a, b, hinge, k, c, world.bodies())?;
    world.add_bushing(mount).map(PinLink::Bushing)
}

// A ChLinkRSDA from `a` to `b` about the Z axis of its frame on `a`, with the frame rotations
// `frames` in the axes of the two bodies, zero rest angle and the angle of ChLinkRSDA::CalcAngle:
// the arc sine of the projection, which differs from the angle in the plane of rotation while a
// joint lets the axes tilt. [System::add_suspension_rsda] has this convention and takes its
// reference along Y x axis at the current pose, so during the call both bodies are turned until
// their spring frames have the world axes. Returns the torsion index.
fn rsda(
    world: &mut System,
    [a, b]: [usize; 2],
    frames: [Quat; 2],
    [stiffness, damping, preload]: [f64; 3],
) -> Option<usize> {
    let turned = [world.body(a)?.orientation, world.body(b)?.orientation];
    world.body_mut(a)?.orientation = frames[0].conjugate();
    world.body_mut(b)?.orientation = frames[1].conjugate();
    let id = world.add_suspension_rsda(a, b, Vec3::Z, stiffness, damping, preload);
    world.body_mut(a)?.orientation = turned[0];
    world.body_mut(b)?.orientation = turned[1];
    id
}

// The rotations of the world frame `frame` in the axes of the bodies `a` and `b`.
fn in_bodies(world: &System, [a, b]: [usize; 2], frame: Quat) -> Option<[Quat; 2]> {
    let local = |id| {
        let q = world.body(id)?.orientation.conjugate() * frame;
        Some(if world.full_marker_rows() {
            q
        } else {
            q.normalized()
        })
    };
    Some([local(a)?, local(b)?])
}

// The ChLinkRSDA of track bending from `a` to `b` about their Y axes: the torque is zero when the
// axes of the two bodies are parallel. Returns its torsion index, if there is a law.
fn bend(world: &mut System, a: usize, b: usize, law: Option<[f64; 2]>) -> Option<Option<usize>> {
    let Some([stiffness, damping]) = law else {
        return Some(None);
    };
    let frame = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    rsda(world, [a, b], [frame; 2], [stiffness, damping, 0.]).map(Some)
}

impl TensionerLink {
    /// The `ChLinkLockLinActuator` of a distance tensioner at the current poses: the ramp
    /// of `DistanceIdlerFunction` before the extension time, or the final distance with
    /// `hold`. `None` for a spring tensioner.
    fn actuator(&self, world: &System, hold: bool) -> Option<Joint> {
        let Self::Actuator {
            bodies: [a, b],
            points: [pa, pb],
            initial,
            distance,
            time,
            offset,
            ..
        } = *self
        else {
            return None;
        };
        let law = if hold {
            MotorFunction::Constant(distance)
        } else {
            MotorFunction::Ramp {
                intercept: initial,
                slope: (distance - initial) / time,
            }
        };
        let (ba, bb) = (world.body(a)?, world.body(b)?);
        Joint::lin_actuator(
            a,
            b,
            ba.point_to_world(pa),
            bb.point_to_world(pb),
            law,
            offset,
            world.bodies(),
        )
    }

    /// The distance of the two points of a distance tensioner at the current poses minus the
    /// distance that its actuator imposes at the current time, in m. `None` for a spring.
    pub(super) fn extension_error(&self, world: &System) -> Option<f64> {
        let Self::Actuator {
            initial,
            distance,
            time,
            offset,
            holding,
            ..
        } = *self
        else {
            return None;
        };
        let part = if holding { 1. } else { world.time() / time };
        let target = initial + (distance - initial) * part + offset;
        Some(self.state(world)?[0] - target)
    }

    /// Switch a distance tensioner to the final distance once the time of `world` reaches
    /// the extension time. A spring tensioner is left as it is.
    pub fn update(&mut self, world: &mut System) -> Option<()> {
        let now = world.time();
        if let Self::Actuator {
            joint,
            time,
            holding,
            ..
        } = *self
        {
            if !holding && now >= time {
                let link = self.actuator(world, true)?;
                *world.joints.get_mut(joint)? = link;
                if let Self::Actuator { holding, .. } = self {
                    *holding = true;
                }
            }
        }
        Some(())
    }

    /// Set the constant offset of the actuator of a distance tensioner in m (C++
    /// `ChLinkLockLinActuator::SetDistanceOffset`). `None`, with nothing changed, for a
    /// spring tensioner or a non-finite offset.
    pub fn set_offset(&mut self, world: &mut System, value: f64) -> Option<()> {
        let mut next = *self;
        let Self::Actuator {
            joint,
            offset,
            holding,
            ..
        } = &mut next
        else {
            return None;
        };
        if !value.is_finite() {
            return None;
        }
        *offset = value;
        let (joint, holding) = (*joint, *holding);
        let link = next.actuator(world, holding)?;
        *world.joints.get_mut(joint)? = link;
        *self = next;
        Some(())
    }

    /// Length in m, rate in m/s and force in N of the tensioner. For a spring, its
    /// [System::spring_state]. For an actuator, the distance of the two marker points, its
    /// rate, and the force of the actuator after a step, positive when it pushes the points
    /// apart (the multiplier of its row, minus the X force of C++ `GetReaction2`; 0 before
    /// the first step).
    pub fn state(&self, world: &System) -> Option<[f64; 3]> {
        match *self {
            Self::Spring(i) => {
                let t = world.spring_state(i)?;
                Some([t.length, t.velocity, t.force])
            }
            Self::Actuator {
                joint,
                bodies: [a, b],
                points: [pa, pb],
                ..
            } => {
                let (ba, bb) = (world.body(a)?, world.body(b)?);
                let d = ba.point_to_world(pa) - bb.point_to_world(pb);
                let v = ba.point_velocity(pa) - bb.point_velocity(pb);
                let length = d.norm();
                let force = world
                    .link_reaction(joint)
                    .and_then(|r| r.multipliers.first().copied())
                    .unwrap_or(0.);
                Some([length, d.dot(v) / length, force])
            }
        }
    }
}

// The ChJoint of type LOCK, a ChLinkLockLock with both markers at `frame` (world).
fn lock(a: usize, b: usize, frame: Frame, bodies: &[Body]) -> Option<Joint> {
    let (fa, fb) = (bodies.get(a)?.frame(), bodies.get(b)?.frame());
    if !frame.rotation.norm().is_normal() {
        return None;
    }
    let q = frame.rotation.normalized();
    let (local_a, local_b) = (
        fa.inverse_transform_point(frame.position),
        fb.inverse_transform_point(frame.position),
    );
    (local_a.is_finite() && local_b.is_finite()).then_some(Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation: Rotation::LockFixed {
            marker_a: (fa.rotation.conjugate() * q).normalized(),
            marker_b: (fb.rotation.conjugate() * q).normalized(),
        },
    })
}

fn local(world: &System, a: usize, b: usize, pa: Vec3, pb: Vec3) -> Option<(Vec3, Vec3)> {
    if world.full_marker_rows() {
        return Some((
            local_point(world.body(a)?, pa),
            local_point(world.body(b)?, pb),
        ));
    }
    Some((
        world.body(a)?.point_to_local(pa),
        world.body(b)?.point_to_local(pb),
    ))
}

// ChTrackWheel::Initialize: the wheel at `location` with the chassis orientation, on a
// revolute about its Y axis to the carrier. Returns the body and the joint index.
fn wheel(
    world: &mut System,
    parts: &super::TrackWheel,
    chassis: Frame,
    location: Vec3,
    carrier: usize,
) -> Option<(usize, usize)> {
    if !parts.double {
        return None;
    }
    let pose = parts.pose(chassis, location)?;
    let id = body(world, parts.mass, pose.wheel, parts.inertia)?;
    let bodies = world.bodies();
    let revolute = Joint::lock_revolute(carrier, id, pose.joint, bodies);
    Some((id, joint(world, revolute)?))
}

fn local_point(b: &Body, p: Vec3) -> Vec3 {
    let r = b.assigned_basis().unwrap_or_else(|| {
        crate::mbd_matrix::Matrix(crate::rotation::raw_quat_matrix(b.orientation))
    });
    r.transpose() * (p - b.position)
}
