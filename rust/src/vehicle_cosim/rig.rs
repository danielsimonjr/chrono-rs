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
//! spindle pose at that update.

use super::dbp::{DbpRig, DbpRigKind, RampFunction, RampToConstant};
use super::nodes::WheeledMbs;
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::drive::Drive;
use crate::joints::{Joint, Solver};
use crate::loads::{BodyLoad, Modulation};
use crate::math::{Quat, Vec3};
use crate::physics::{Body, System};

const CHASSIS: usize = 0;
const SPINDLE: usize = 1;
const GROUND: usize = 2;
const CARRIER: usize = 3;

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
    lin_motor: Option<usize>,
    force_load: usize,
    torque_load: usize,
    dbp_load: Option<usize>,
    rot_func: RampToConstant,
    lin_func: Option<RampToConstant>,
    force_func: Option<RampFunction>,
    // The force of the last exchange, applied at the update ending the next step.
    pending: Option<TerrainForce>,
}

impl Default for TestRig {
    fn default() -> Self {
        Self {
            init_loc: Vec3::ZERO,
            total_mass: 0.,
            toe_angle: 0.,
            system: None,
            motor: 0,
            lin_motor: None,
            force_load: 0,
            torque_load: 0,
            dbp_load: None,
            rot_func: RampToConstant::new(0., 0., 1.),
            lin_func: None,
            force_func: None,
            pending: None,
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

    /// `ChLinkMotorLinearSpeed::GetMotorForce` of the imposed-slip rig, in N.
    pub fn linear_motor_force(&self) -> f64 {
        match (&self.system, self.lin_motor) {
            (Some(s), Some(m)) => s.drive_reaction(m).unwrap_or(0.),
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
        sys.add_body(body(half, origin, 0.1)?);
        sys.add_body(body(half, origin, 0.1)?);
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
        self.lin_motor = None;
        self.lin_func = None;
        self.dbp_load = None;
        self.force_func = None;
        self.rot_func = RampToConstant::new(0., 0., 1.);
        Ok(1)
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
                if let Ok(new) = body(b.mass() + t[0], b.position, 0.1) {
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
        if let (Some(m), Some(f)) = (self.lin_motor, self.lin_func) {
            if let Joint::Drive(d) = &mut sys.joints[m] {
                d.set_speed(f.value(t));
            }
        }
        if let (Some(l), Some(f)) = (self.dbp_load, self.force_func) {
            sys.loads[l].vector = Vec3::new(-f.value(t), 0., 0.);
        }
        sys.step(h).map_err(invalid)?;
        // The update at the end of the step evaluates the loads set at the last exchange.
        if let Some(f) = self.pending.take() {
            sys.loads[self.force_load].vector = f.force;
            sys.loads[self.force_load].point = Some(f.point);
            sys.loads[self.torque_load].vector = f.moment;
        }
        Ok(())
    }

    fn dbp_inputs(&self) -> (f64, f64) {
        let v = self.body_state(RigBody::Carrier).lin_vel.x;
        match (self.force_func, &self.system) {
            // `GetForce` of the resistive load, scaled at the update ending the step.
            (Some(f), Some(s)) => (v, f.value(s.time())),
            _ => (v, -self.linear_motor_force()),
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
        // Build on a copy, so that a refused joint leaves the rig as it was.
        let mut next = current.clone();
        let sys = &mut next;
        let chassis = sys.bodies()[CHASSIS].position;
        let mut ground = body(1., Vec3::ZERO, 1.)?;
        ground.fixed = true;
        sys.add_body(ground);
        sys.add_body(body(10., chassis, 1.)?);
        sys.joints.push(
            Joint::prismatic(CARRIER, CHASSIS, chassis, Vec3::Z, sys.bodies())
                .ok_or(CosimError::Invalid("rig vertical joint"))?,
        );
        match rig.kind() {
            DbpRigKind::ImposedSlip { .. } => {
                if let Some(carrier) = sys.body_mut(CARRIER) {
                    carrier.velocity = Vec3::new(rig.initial_carrier_speed(), 0., 0.);
                }
                let guide = Joint::prismatic(GROUND, CARRIER, chassis, Vec3::X, sys.bodies())
                    .ok_or(CosimError::Invalid("rig carrier joint"))?;
                let motor =
                    Drive::linear_tracked(GROUND, CARRIER, chassis, Vec3::X, 0., 0.6, sys.bodies())
                        .ok_or(CosimError::Invalid("rig carrier motor"))?;
                sys.joints.push(guide);
                sys.joints.push(Joint::Drive(motor));
                self.lin_motor = Some(sys.joints.len() - 1);
                self.lin_func = rig.linear_motor_function();
                self.dbp_load = None;
                self.force_func = None;
            }
            DbpRigKind::ImposedAngVel { .. } => {
                let guide = Joint::prismatic(CARRIER, GROUND, chassis, Vec3::X, sys.bodies())
                    .ok_or(CosimError::Invalid("rig carrier joint"))?;
                sys.joints.push(guide);
                // Direction (-1, 0, 0) and point VNULL, both in the carrier frame.
                let load = BodyLoad {
                    body: CARRIER,
                    vector: Vec3::ZERO,
                    local: true,
                    point: Some(Vec3::ZERO),
                    point_local: true,
                    reaction: None,
                    modulation: Modulation::Constant(1.),
                    compiled_frame: None,
                };
                self.dbp_load = Some(sys.add_load(load).ok_or(CosimError::Invalid("rig load"))?);
                self.force_func = rig.force_function();
                self.lin_motor = None;
                self.lin_func = None;
            }
        }
        self.rot_func = rig.motor_function();
        self.system = Some(next);
        Ok(())
    }
}
