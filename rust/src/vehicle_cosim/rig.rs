//! `ChVehicleCosimRigNode`: the single-wheel test rig behind the wheeled MBS
//! node, with the mechanism of the attached drawbar-pull rig
//! (`ChVehicleCosimDBPRig::Initialize`).
//!
//! Bodies, in the order of the C++: chassis and spindle (half of the total
//! mass each, inertia 0.1 kg m^2 about every axis), the fixed ground and the
//! 10 kg carrier. The spindle turns on the chassis about the world Y axis
//! under a speed motor (`ChLinkMotorRotationSpeed`), the chassis slides
//! vertically on the carrier (`ChLinkLockPrismatic`), and the carrier moves
//! along X: under a speed motor (`ChLinkMotorLinearSpeed`, imposed slip) or
//! free on a horizontal prismatic joint against a resistive force ramp
//! (imposed angular speed). Integration is `ChSystemSMC` with Euler implicit
//! linearized steps and the Barzilai-Borwein solver. Units are SI.
//!
//! A terrain force set at synchronization reaches the dynamics one step
//! later: `ChLoadBodyForce` computes its generalized force at the system
//! update that ends a step, so the step that follows `Synchronize` still uses
//! the force of the previous exchange. The lever arm is taken from the
//! spindle pose at that update. The first step of a system starts
//! with an update (`ChSystem::AdvanceDynamics`, `is_updated`), so the force of
//! the first exchange acts in that step already.

use super::dbp::{scientific_line, DbpMechanism, DbpRig, RampToConstant};
use super::nodes::WheeledMbs;
use super::wheeled_vehicle::body_record;
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::chrono_io::csv::CsvWriter;
use crate::cxx_text::stream;
use crate::drive::Drive;
use crate::joints::{Joint, Solver};
use crate::loads::{BodyLoad, Modulation};
use crate::math::{Quat, Vec3};
use crate::physics::{Body, System};

const CHASSIS: usize = 0;
const SPINDLE: usize = 1;
const GROUND: usize = 2;
const CARRIER: usize = 3;
/// Moment of inertia of the chassis and the spindle about each axis, in kg m^2.
const INERTIA: f64 = 0.1;

/// `ChVehicleCosimRigNode`.
#[derive(Clone, Debug)]
pub struct TestRig {
    /// `SetInitialLocation`: spindle position above the terrain height, in m.
    pub init_loc: Vec3,
    /// `SetTotalMass`: chassis plus spindle, at least 2 kg, in kg.
    pub total_mass: f64,
    /// `SetToeAngle`: rotation of the spindle axis about Z, in rad.
    pub toe_angle: f64,
    system: Option<System>,
    motor: usize,
    force_load: usize,
    torque_load: usize,
    rot_func: RampToConstant,
    mechanism: Option<DbpMechanism>,
    // The force of the last exchange, applied at the update ending the next step.
    pending: Option<TerrainForce>,
    // A step was taken since the initialization.
    started: bool,
    // `GetReaction2` of the spindle motor in the last step.
    reaction: MotorReaction,
}

/// `ChLinkMotorRotationSpeed::GetReaction2`: the load of the motor link on the
/// spindle about its center, in the axes of the link frame on the spindle (Z
/// along the axle).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorReaction {
    /// Force in N.
    pub force: Vec3,
    /// Torque in N m.
    pub torque: Vec3,
}

impl Default for TestRig {
    fn default() -> Self {
        Self {
            init_loc: Vec3::ZERO,
            total_mass: 0.,
            toe_angle: 0.,
            system: None,
            motor: 0,
            force_load: 0,
            torque_load: 0,
            rot_func: RampToConstant::new(0., 0., 1.),
            mechanism: None,
            pending: None,
            started: false,
            reaction: MotorReaction::default(),
        }
    }
}

fn body(mass: f64, pos: Vec3, inertia: f64) -> Result<Body, CosimError> {
    let mut b = Body::new(mass, pos).map_err(|_| CosimError::Invalid("rig body mass"))?;
    b.inertia = Vec3::new(inertia, inertia, inertia);
    Ok(b)
}

fn invalid(_: crate::physics::Error) -> CosimError {
    CosimError::Invalid("rig step failed")
}

impl TestRig {
    /// A rig with the spindle at `init_loc` above the terrain.
    pub fn new(init_loc: Vec3, total_mass: f64) -> Option<Self> {
        (init_loc.is_finite() && total_mass.is_finite()).then(|| Self {
            init_loc,
            total_mass,
            ..Self::default()
        })
    }

    pub fn system(&self) -> Option<&System> {
        self.system.as_ref()
    }

    /// State of a rig body; zero before [WheeledMbs::initialize_mbs] and, for
    /// the carrier, before [WheeledMbs::initialize_dbp_rig].
    pub fn body_state(&self, which: RigBody) -> BodyState {
        let Some(b) = self
            .system
            .as_ref()
            .and_then(|s| s.bodies().get(which as usize))
        else {
            return BodyState::default();
        };
        BodyState {
            pos: b.position,
            rot: b.orientation,
            lin_vel: b.velocity,
            ang_vel: b.angular_velocity,
        }
    }

    /// Reaction of the spindle motor on the spindle: the motor torque in N m.
    pub fn motor_torque(&self) -> f64 {
        self.system
            .as_ref()
            .and_then(|s| s.drive_reaction(self.motor))
            .unwrap_or(0.)
    }

    /// Load of the spindle motor on the spindle in the last step.
    pub fn motor_reaction(&self) -> MotorReaction {
        self.reaction
    }

    /// The line that `OnOutputData` appends to `results.dat`, each value in
    /// `std::scientific` with precision 7: the time (s); the spindle position,
    /// velocity and angular velocity in its own axes; the chassis position;
    /// the force and torque of [Self::motor_reaction]; then the four solver
    /// timers (step, setup, solve and update, in s), which are wall-clock
    /// times in Chrono. None before the initialization and for a value that is
    /// not finite.
    pub fn results_line(&self, timers: [f64; 4]) -> Option<String> {
        let sys = self.system.as_ref()?;
        let [chassis, spindle] = [sys.body(CHASSIS)?, sys.body(SPINDLE)?];
        let turn = spindle.orientation.conjugate();
        let mut values = vec![sys.time()];
        for v in [
            spindle.position,
            spindle.velocity,
            turn.rotate(spindle.angular_velocity),
            chassis.position,
            self.reaction.force,
            self.reaction.torque,
        ] {
            values.extend([v.x, v.y, v.z]);
        }
        values.extend(timers);
        (values.iter().all(|v| v.is_finite())).then(|| scientific_line(&values))
    }

    /// The frame file of `OnOutputData` (`ChWriterCSV(" ")`, 6 significant
    /// digits): the time, then for the chassis and the spindle a line with the
    /// identifier, position, rotation, velocity and quaternion derivative.
    /// Chrono numbers the objects of a process, so the caller gives the two
    /// identifiers. None before the initialization and for a value that is not
    /// finite.
    pub fn frame_file(&self, identifiers: [i32; 2]) -> Option<String> {
        let sys = self.system.as_ref()?;
        let mut csv = CsvWriter::new(" ")?;
        csv.real(sys.time())?.endl()?;
        for (body, id) in [CHASSIS, SPINDLE].into_iter().zip(identifiers) {
            let b = body_record(sys.body(body)?);
            csv.int(id.into())?
                .vec3(b.pos)?
                .quat(b.rot)?
                .vec3(b.pos_dt)?
                .quat(b.rot_dt)?
                .endl()?;
        }
        Some(csv.file_text(""))
    }

    /// The file `settings.info` of `InitializeMBS` for the node step
    /// `step_size` (s). None before the initialization.
    pub fn settings_info(&self, step_size: f64) -> Option<String> {
        self.system.as_ref()?;
        Some(format!(
            "System settings\n   Integration step size = {}\nRig body masses\n   \
             total equivalent mass = {}\n   individual body mass  = {}\n\n",
            stream(step_size),
            stream(self.total_mass),
            stream(self.total_mass / 2.),
        ))
    }

    /// `ChLinkMotorLinearSpeed::GetMotorForce` of the imposed-slip rig, in N.
    pub fn linear_motor_force(&self) -> f64 {
        match (&self.system, &self.mechanism) {
            (Some(s), Some(m)) => m.linear_motor_force(s),
            _ => 0.,
        }
    }
}

/// Bodies of the rig.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigBody {
    Chassis = CHASSIS as isize,
    Spindle = SPINDLE as isize,
    Carrier = CARRIER as isize,
}

impl WheeledMbs for TestRig {
    fn initialize_mbs(
        &mut self,
        _terrain_size: [f64; 2],
        terrain_height: f64,
        _path: &[Vec3],
    ) -> Result<usize, CosimError> {
        if !terrain_height.is_finite() {
            return Err(CosimError::Invalid("terrain height must be finite"));
        }
        let origin = self.init_loc + Vec3::new(0., 0., terrain_height);
        let half = self.total_mass.max(2.) / 2.;
        let mut sys = System::new(Vec3::new(0., 0., GRAVITY));
        sys.joint_solver = Solver::BarzilaiBorwein;
        sys.add_body(body(half, origin, INERTIA)?);
        sys.add_body(body(half, origin, INERTIA)?);
        let axis = Quat::from_axis_angle(Vec3::Z, self.toe_angle).rotate(Vec3::Y);
        let rev = Joint::revolute(CHASSIS, SPINDLE, origin, axis, sys.bodies())
            .ok_or(CosimError::Invalid("rig spindle joint"))?;
        let motor = Drive::rotation(CHASSIS, SPINDLE, axis, 0., None, sys.bodies())
            .ok_or(CosimError::Invalid("rig spindle motor"))?;
        sys.joints.push(rev);
        sys.joints.push(Joint::Drive(motor));
        self.motor = 1;
        let load = |vector, point| BodyLoad {
            body: SPINDLE,
            vector,
            local: false,
            point,
            point_local: false,
            reaction: None,
            modulation: Modulation::Constant(1.),
            compiled_frame: None,
        };
        self.force_load = sys
            .add_load(load(Vec3::ZERO, Some(origin)))
            .ok_or(CosimError::Invalid("rig load"))?;
        self.torque_load = sys
            .add_load(load(Vec3::ZERO, None))
            .ok_or(CosimError::Invalid("rig load"))?;
        self.total_mass = half * 2.;
        self.system = Some(sys);
        // A new system has no drawbar-pull mechanism and a resting spindle motor.
        self.pending = None;
        self.started = false;
        self.mechanism = None;
        self.rot_func = RampToConstant::new(0., 0., 1.);
        self.reaction = MotorReaction::default();
        Ok(1)
    }

    fn fix_chassis(&mut self) -> Result<(), CosimError> {
        let chassis = self.system.as_mut().and_then(|s| s.body_mut(CHASSIS));
        chassis
            .ok_or(CosimError::Phase("rig not initialized"))?
            .fixed = true;
        Ok(())
    }

    fn spindle_state(&self, i: usize) -> BodyState {
        debug_assert_eq!(i, 0);
        self.body_state(RigBody::Spindle)
    }

    fn spindle_load(&self, _i: usize) -> f64 {
        self.total_mass
    }

    fn apply_tire_info(&mut self, info: &[[f64; 3]]) {
        // The spindle is at rest at its initial pose here, so a new body
        // with the added mass keeps every joint frame.
        if let (Some(s), Some(t)) = (&mut self.system, info.first()) {
            if let Some(b) = s.body_mut(SPINDLE) {
                if let Ok(new) = body(b.mass() + t[0], b.position, INERTIA) {
                    *b = new;
                }
            }
        }
    }

    fn spindle_position(&self, i: usize) -> Vec3 {
        self.spindle_state(i).pos
    }

    fn apply_spindle_force(&mut self, _i: usize, force: &TerrainForce) {
        self.pending = Some(*force);
    }

    fn chassis_position(&self) -> Vec3 {
        self.body_state(RigBody::Chassis).pos
    }

    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        let Some(sys) = &mut self.system else {
            return Err(CosimError::Phase("rig not initialized"));
        };
        let t = sys.time();
        if let Some(Joint::Drive(d)) = sys.joints.get_mut(self.motor) {
            d.set_speed(self.rot_func.value(t));
        }
        if let Some(m) = &self.mechanism {
            m.prepare(sys);
        }
        let update = |sys: &mut System, f: TerrainForce| {
            sys.loads[self.force_load].vector = f.force;
            sys.loads[self.force_load].point = Some(f.point);
            sys.loads[self.torque_load].vector = f.moment;
        };
        if !self.started {
            if let Some(f) = self.pending.take() {
                update(sys, f);
            }
        }
        let before = sys.bodies()[SPINDLE].clone();
        sys.step(h).map_err(invalid)?;
        // The momentum balance of the spindle over the step: what gravity and
        // the terrain load of the step do not give, the motor link gave.
        let after = &sys.bodies()[SPINDLE];
        let (force, torque) = (
            sys.loads[self.force_load].vector,
            sys.loads[self.torque_load].vector,
        );
        let arm = sys.loads[self.force_load].point.unwrap_or(before.position) - before.position;
        let axes = before.orientation
            * Quat::from_axis_angle(Vec3::Z, self.toe_angle)
            * Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
        let link = axes.conjugate();
        let gained = (after.velocity - before.velocity) * (1. / h) - sys.gravity;
        let turned = (after.angular_velocity - before.angular_velocity) * (INERTIA / h);
        self.reaction = MotorReaction {
            force: link.rotate(gained * after.mass() - force),
            torque: link.rotate(turned - torque - arm.cross(force)),
        };
        // The update at the end of the step evaluates the loads set at the last exchange.
        if let Some(f) = self.pending.take() {
            update(sys, f);
        }
        self.started = true;
        Ok(())
    }

    fn dbp_inputs(&self) -> (f64, f64) {
        match (&self.system, &self.mechanism) {
            (Some(s), Some(m)) => m.inputs(s),
            _ => (0., 0.),
        }
    }

    /// Adds ground, carrier and their joints once, after
    /// [WheeledMbs::initialize_mbs]. A second call or a failure leaves the
    /// rig unchanged.
    fn initialize_dbp_rig(&mut self, rig: &DbpRig) -> Result<(), CosimError> {
        let Some(current) = &self.system else {
            return Err(CosimError::Phase("rig not initialized"));
        };
        if current.bodies().len() != GROUND {
            return Err(CosimError::Phase("drawbar-pull rig already attached"));
        }
        let mut next = current.clone();
        let mechanism = DbpMechanism::attach(&mut next, CHASSIS, rig)?;
        debug_assert_eq!((mechanism.ground(), mechanism.carrier()), (GROUND, CARRIER));
        self.mechanism = Some(mechanism);
        self.rot_func = rig.motor_function();
        self.system = Some(next);
        Ok(())
    }
}
