use super::{
    assembly::{PinLink, TrackAssembly},
    RigCommand, ShoeContact, TrackAssemblyParts, TrackBrake, TrackShoe, TrackTestRig,
};
use crate::{
    brake::ShaftBrake,
    coupled::Couplings,
    drive::Drive,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, Hit, Material, Nsc, System},
    shaft::{checkpoint::Train, MotorFunction, Shaft},
};
use core::f64::consts::PI;

/// Mass of a post in kg.
const POST_MASS: f64 = 100.;
/// Iterations of `ChSolverBB` in a Chrono vehicle.
pub const VEHICLE_BB_ITERATIONS: usize = 150;

/// The solved `ChTrackTestRig`: a track assembly on a fixed chassis, one post under
/// each road wheel, and the solver settings of a Chrono vehicle.
///
/// [RigDynamics] holds the [System] of the rig, its axle shaft and the input stage
/// [TrackTestRig]. As `ChTrackTestRig::Create` builds it:
/// * The chassis is fixed at the origin with identity orientation.
/// * Each post is a 100 kg body with unit inertia, at its [TrackTestRig::posts]
///   position, held by a `ChLinkMotorLinearPosition` with its prismatic guide to the
///   chassis. The motor frame is the post position turned half a turn about X: its Z
///   axis points down. `ChLinkMotorLinearPosition` measures the chassis frame in the post
///   frame, so the setpoint is the height of the post above its start, as a
///   `ChFunctionSetpoint` with the value and the rate of [RigCommand].
/// * The system is a `ChSystemNSC` with the solver that `ChVehicle` sets: `ChSolverBB`
///   with 150 iterations ([crate::joints::Solver::ChronoBb]), gravity 9.81 m/s² along -Z,
///   a recovery speed of 0.6 m/s and Chrono's full position correction.
/// * The minimum bounce speed is 0.15 m/s, the value that `ChSystemNSC::SetMinBounceSpeed`
///   documents ([RigDynamics::set_min_bounce_speed]). `ChContactContainerNSC` leaves the
///   member uninitialized (ChContactContainerNSC.h:149) and `ChTrackTestRig` never sets it,
///   so the compiled rig reads an indeterminate value (0 in the reference build). Shoes
///   that hit a wheel slower than the threshold over the restitution settle instead of
///   bouncing, so the value decides the step: from the same state, 0 and 0.15 m/s give
///   velocities 0.12 m/s apart within four steps of the M113 rig.
///
/// The materials follow Chrono, whose materials hold `float` values: the post material
/// is the default `ChContactMaterialData` (friction 0.8, restitution 0.01), the gear
/// has the sprocket material, the wheels and rollers theirs, and the shoes the material of their
/// pad shapes (of a band shoe, its body material). NSC contacts combine the smaller friction and restitution of the two
/// bodies.
///
/// Contacts come from [System::set_custom_contacts]: pass them to [RigDynamics::advance].
#[derive(Clone, Debug)]
pub struct RigDynamics {
    /// The input stage: posts, ride height, limit, delay and torque.
    pub rig: TrackTestRig,
    /// The multibody system.
    pub world: System,
    /// The axle shaft (shaft 0) and, with a `ChTrackBrakeShafts`, the brake shaft (shaft 1)
    /// with its open clutch.
    pub train: Train,
    couplings: Couplings,
    /// The released `ChTrackBrakeShafts` between the chassis and the axle, if the assembly has
    /// one. A `ChTrackBrakeSimple` adds no element without a braking input.
    pub brake: Option<ShaftBrake>,
    /// The installed track assembly.
    pub assembly: TrackAssembly,
    /// The post bodies.
    pub posts: Vec<usize>,
    /// Joint index of the motor of each post.
    motors: Vec<usize>,
    /// The chassis and the posts as they were built, for the motor frames.
    reference: Vec<Body>,
}

/// Round a material to the `float` values of Chrono.
fn float(m: Material) -> Material {
    let f = |v: Option<f64>| v.map(|v| f64::from(v as f32));
    Material {
        friction: f(m.friction),
        restitution: f(m.restitution),
        stiffness: m.stiffness,
        damping: m.damping,
    }
}

impl RigDynamics {
    /// Build the rig of a single-pin, double-pin or band assembly with the settings of `rig` (made by
    /// [TrackTestRig::new] with the same `create_track`). `None` for an assembly that
    /// [TrackAssembly::install] does not build. With "Bushing Data" the compiled rig throws in
    /// its first step, because `ChSolverBB` refuses stiffness matrices; this one solves the
    /// bushings with the other rows ([System::step]).
    pub fn new(parts: &TrackAssemblyParts, rig: TrackTestRig, create_track: bool) -> Option<Self> {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_nsc(Some(Nsc {
            recovery: 1.,
            ..Nsc::default()
        }));
        world.joint_solver = Solver::ChronoBb;
        if !world.set_bb_contact_settings(BbContactSettings {
            max_iterations: VEHICLE_BB_ITERATIONS,
            record_violation: false,
        }) || !world.set_max_penetration_recovery_speed(Some(0.6))
        {
            return None;
        }
        let mut chassis = Body::new(1., Vec3::ZERO).ok()?;
        chassis.fixed = true;
        let chassis = world.add_body(chassis);
        let mut train = Train::default();
        train.shafts.push(Shaft {
            inertia: parts.sprocket.axle_inertia,
            ..Shaft::default()
        });
        let mut assembly =
            TrackAssembly::install(&mut world, parts, chassis, Vec3::ZERO, create_track, 0)?;
        // ChDistanceIdler::Construct keeps the default offset of ChLinkLockLinActuator
        // (0.1 m), so the compiled actuator drives the points 0.1 m beyond the documented
        // tensioner distance from the first step on.
        if rig.compiled_quirks && assembly.tensioner.spring().is_none() {
            assembly.tensioner.set_offset(&mut world, 0.1)?;
        }
        let mut couplings = Couplings::default();
        couplings.add(assembly.coupling, &world, &train)?;
        // ChTrackBrakeShafts::Construct: the brake shaft on the chassis, and its open clutch
        // to the axle.
        let brake = match &parts.brake {
            TrackBrake::Shafts(brake) => {
                Some(brake.install(&world, &mut train, &mut couplings, chassis, 0)?)
            }
            TrackBrake::Simple(_) => None,
        };
        // Materials.
        let first = |c: &ShoeContact| c.materials.get(c.shapes.first()?.material).copied();
        let (shoe_material, link_material) = match &parts.shoe {
            TrackShoe::SinglePin(shoe) => (first(&shoe.contact)?, None),
            TrackShoe::DoublePin(shoe) => (first(&shoe.contact)?, Some(shoe.connector_material)),
            TrackShoe::Band(shoe) => (shoe.body_material, Some(shoe.body_material)),
        };
        let set = |world: &mut System, id: usize, m: Material| -> Option<()> {
            world.body_mut(id)?.material = float(m);
            Some(())
        };
        set(&mut world, assembly.sprocket, parts.sprocket.material)?;
        for (&w, s) in assembly.road_wheels.iter().zip(&parts.suspensions) {
            set(&mut world, w, s.wheel.material)?;
        }
        set(&mut world, assembly.idler_wheel, parts.idler_wheel.material)?;
        for (&r, p) in assembly.rollers.iter().zip(&parts.rollers) {
            set(&mut world, r, p.material)?;
        }
        for &s in &assembly.shoes {
            set(&mut world, s, shoe_material)?;
        }
        for &c in assembly.connectors.iter().flatten() {
            set(&mut world, c, link_material?)?;
        }
        if let (TrackShoe::DoublePin(shoe), true) = (&parts.shoe, rig.compiled_quirks) {
            for &c in assembly.connectors.iter().flatten() {
                world.body_mut(c)?.inertia = shoe.connector_body(true).1;
            }
        }
        // Posts.
        let post_material = Material {
            friction: Some(0.8),
            restitution: Some(0.01),
            ..Material::default()
        };
        let axis = Quat::from_axis_angle(Vec3::X, PI).rotate(Vec3::Z);
        let mut posts = Vec::new();
        let mut motors = Vec::new();
        for &p in rig.posts() {
            let mut post = Body::new(POST_MASS, p).ok()?;
            post.inertia = Vec3::new(1., 1., 1.);
            post.material = float(post_material);
            let id = world.add_body(post);
            let bodies = world.bodies();
            let guide = Joint::prismatic(chassis, id, p, axis, bodies)?;
            let drive = Drive::linear_position(
                chassis,
                id,
                p,
                -axis,
                MotorFunction::Constant(0.),
                0.6,
                bodies,
            )?;
            world.joints.push(guide);
            world.joints.push(Joint::Drive(drive));
            motors.push(world.joints.len() - 1);
            posts.push(id);
        }
        let reference = world.bodies().to_vec();
        Some(Self {
            rig,
            world,
            train,
            couplings,
            brake,
            assembly,
            posts,
            motors,
            reference,
        })
    }

    /// One `ChTrackTestRig::Advance` step of `dt` s with the commands of
    /// [TrackTestRig::advance] and the contacts of this step. On an error the rig
    /// is unchanged.
    pub fn advance(&mut self, dt: f64, command: &RigCommand, contacts: &[Hit]) -> Option<()> {
        let n = self.posts.len();
        if command.setpoint.len() != n
            || command.setpoint_speed.len() != n
            || !command.axle_load.is_finite()
        {
            return None;
        }
        let mut next = self.clone();
        let time = next.world.time();
        let axis = Quat::from_axis_angle(Vec3::X, PI).rotate(Vec3::Z);
        for i in 0..n {
            let (value, rate) = (command.setpoint[i], command.setpoint_speed[i]);
            // A setpoint function holds its value and rate at any time.
            let law = MotorFunction::Ramp {
                intercept: value - rate * time,
                slope: rate,
            };
            let at = self.rig.posts()[i];
            let drive =
                Drive::linear_position(0, next.posts[i], at, -axis, law, 0.6, &self.reference)?;
            next.world.joints[next.motors[i]] = Joint::Drive(drive);
        }
        next.assembly.tensioner.update(&mut next.world)?;
        next.train.shafts[0].torque = command.axle_load;
        if !next.world.set_custom_contacts(contacts) {
            return None;
        }
        next.couplings
            .step(&mut next.world, &mut next.train, dt)
            .ok()?;
        *self = next;
        Some(())
    }

    /// `ChIterativeSolver::SetMaxIterations`: the iterations of the solver in each step
    /// ([VEHICLE_BB_ITERATIONS] by default). A count of 0 or above 4,096 is refused with the
    /// rig unchanged.
    pub fn set_max_iterations(&mut self, iterations: usize) -> Option<()> {
        let settings = BbContactSettings {
            max_iterations: iterations,
            record_violation: false,
        };
        self.world.set_bb_contact_settings(settings).then_some(())
    }

    /// `ChSystemNSC::SetMinBounceSpeed`: the smallest rebound speed (restitution times the
    /// approach speed) in m/s for which a contact bounces. A negative or non-finite speed
    /// is refused with the rig unchanged.
    pub fn set_min_bounce_speed(&mut self, speed: f64) -> Option<()> {
        if !speed.is_finite() || speed < 0. {
            return None;
        }
        let mut nsc = self.world.nsc()?;
        nsc.bounce_threshold = speed;
        self.world.set_nsc(Some(nsc)).then_some(())
    }

    /// The minimum bounce speed in m/s (`ChContactContainerNSC::GetMinBounceSpeed`).
    pub fn min_bounce_speed(&self) -> f64 {
        self.world.nsc().map_or(0., |n| n.bounce_threshold)
    }

    /// `ChTrackTestRig::GetActuatorForce`: the force of the position motor of post
    /// `index` at the last step in N (`ChLinkMotorLinearPosition::GetMotorForce`).
    /// `None` for an unknown post.
    pub fn actuator_force(&self, index: usize) -> Option<f64> {
        self.world.drive_reaction(*self.motors.get(index)?)
    }

    /// `ChTrackTestRig::GetActuatorMarkerDist`: `ChLinkMotorLinear::GetMotorPos` of the
    /// motor of post `index`, the position of its chassis marker along the Z axis of its
    /// post marker in m. Both markers start at the post with the Z axis down, so this is
    /// the rise of the post above its start. `None` for an unknown post.
    pub fn actuator_marker_dist(&self, index: usize) -> Option<f64> {
        let post = *self.posts.get(index)?;
        let at = *self.rig.posts().get(index)?;
        let down = Quat::from_axis_angle(Vec3::X, PI);
        let marker = |reference: &Body, now: &Body| {
            let built = Frame::new(reference.position, reference.orientation);
            let local = Frame::new(
                built.inverse_transform_point(at),
                reference.orientation.conjugate() * down,
            );
            Frame::new(
                Frame::new(now.position, now.orientation).transform_point(local.position),
                now.orientation * local.rotation,
            )
        };
        let chassis = marker(self.reference.first()?, self.world.body(0)?);
        let carrier = marker(self.reference.get(post)?, self.world.body(post)?);
        Some(carrier.inverse_transform_point(chassis.position).z)
    }

    /// `ChTrackTestRig::GetMass`: the mass of the track assembly in kg, summed in the
    /// order of `ChTrackAssembly::InitializeInertiaProperties`: the gear, the idler
    /// (carrier plus wheel), each suspension (arm plus road wheel), the rollers and the
    /// shoes. With [TrackTestRig::compiled_quirks] it is 0 as compiled: the rig never
    /// calls `InitializeInertiaProperties`, so `ChTrackAssembly::GetMass` keeps the zero of
    /// the `ChPart` constructor (ChTrackTestRig.cpp:342), against its documentation.
    pub fn mass(&self) -> f64 {
        if self.rig.compiled_quirks {
            return 0.;
        }
        let a = &self.assembly;
        let m = |b: usize| self.world.body(b).map_or(0., Body::mass);
        let mut total = m(a.sprocket);
        total += m(a.carrier) + m(a.idler_wheel);
        for (&arm, &wheel) in a.arms.iter().zip(&a.road_wheels) {
            total += m(arm) + m(wheel);
        }
        for &b in a
            .rollers
            .iter()
            .chain(&a.shoes)
            .chain(a.connectors.iter().flatten())
        {
            total += m(b);
        }
        total
    }

    /// `ChTrackShoe::GetTension` of shoe `index` of a chain with bushings: the force of its
    /// pin bushing on the shoe in N, in the axes of the pin frame of the shoe
    /// (`ChLoadBodyBodyBushingGeneric::GetForce`), or the sum over its left and right pins, at
    /// the current state. `None` for an unknown shoe and for a chain with joints, whose
    /// reaction forces the [System] does not report.
    pub fn tension(&self, index: usize) -> Option<Vec3> {
        let mut total = Vec3::ZERO;
        for &pin in self.assembly.pins.get(index)? {
            let PinLink::Bushing(id) = pin else {
                return None;
            };
            let [x, y, z, ..] = self
                .world
                .bushing(id)?
                .response(self.world.bodies())?
                .wrench;
            total += Vec3::new(x, y, z);
        }
        Some(total)
    }

    /// The shoe bodies with their pose: position and rotation, in assembly order.
    pub fn shoe_frames(&self) -> Vec<Frame> {
        self.assembly
            .shoes
            .iter()
            .filter_map(|&s| self.world.body(s))
            .map(|b| Frame::new(b.position, b.orientation))
            .collect()
    }
}
