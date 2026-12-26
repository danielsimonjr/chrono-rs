//! `ChVehicleCosimViperNode` and `ChVehicleCosimCuriosityNode`: a Viper or
//! Curiosity rover behind the wheeled MBS node. The rover is built at
//! `init_loc` raised by the terrain height, turned by `init_yaw` about Z; its
//! wheels are the spindles, in the order of the C++ `wheel_id` maps (Viper LF,
//! RF, LB, RB; Curiosity LF, RF, LM, RM, LB, RB). A spindle state is the pose
//! of the wheel reference frame (`GetPos`, `GetRot` of the rover parts) with
//! the velocities of the rover. Each tire node gets
//! the load (rover mass less the wheels) / wheel count, in kg.
//!
//! [WheeledMbs::advance] is `PreAdvance` (the `Update` of the rover) and
//! `DoStepDynamics`. The last terrain force of each wheel acts on it, as the
//! `ChLoadBodyForce` and `ChLoadBodyTorque` of the C++ node hold it: a force at a
//! world point and a torque, both in world axes. The loads of a step are those of the
//! update that ended the step before, so a new force acts one step late; that of the
//! first exchange acts at once, because the first step starts with an update. The rover steps in the
//! `ChSystemSMC` of the MBS node. A drawbar-pull rig adds its mechanism
//! ([DbpMechanism]) at the chassis body, and its driver takes the place of the
//! driver of the node: every wheel turns at the speed of the rig, without
//! steering or lift. Units are SI.
//!
//! The C++ nodes pass their driver to the rover unchecked: without
//! `SetDriver` the rover dereferences a null driver (Viper.cpp:589,
//! Curiosity.cpp:547). Here the drive mode is a field with the default
//! [DriveMode::Direct]. The Viper and Curiosity node constructors leave
//! `m_init_yaw` unset (ChVehicleCosimViperNode.cpp:87,
//! ChVehicleCosimCuriosityNode.cpp:88); here it starts at zero.

use super::dbp::{scientific_line, DbpMechanism, RampToConstant};
use super::nodes::WheeledMbs;
use super::{BodyState, CosimError, DbpRig, TerrainForce};
use crate::chrono_io::csv::CsvWriter;
use crate::math::{Quat, Vec3};
use crate::robot::curiosity::{self, Chassis, Curiosity};
use crate::robot::part::PartState;
use crate::robot::rover::{DriveMode, RoverControl};
use crate::robot::rover_parts::RoverModel;
use crate::robot::viper::{self, Viper};

/// Largest text of one rover mesh accepted, in bytes.
pub const MAX_ROVER_MESH_BYTES: usize = 1 << 22;

/// The rover of a [RoverNode].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoverKind {
    /// `ChVehicleCosimViperNode`: 4 wheels.
    Viper,
    /// `ChVehicleCosimCuriosityNode` with its chassis type: 6 wheels.
    Curiosity(Chassis),
}

impl RoverKind {
    /// Number of wheels, and of tire nodes the C++ node asserts.
    pub fn wheels(self) -> usize {
        match self {
            Self::Viper => 4,
            Self::Curiosity(_) => 6,
        }
    }

    /// Number of collision mesh texts the rover reads: the fields of
    /// [viper::Meshes] or [curiosity::Meshes] in their order.
    pub fn mesh_count(self) -> usize {
        match self {
            Self::Viper => 8,
            Self::Curiosity(_) => 7,
        }
    }
}

#[derive(Clone, Debug)]
enum Rover {
    Viper(Viper),
    Curiosity(Curiosity),
}

impl Rover {
    fn parts(&self) -> &[PartState] {
        match self {
            Self::Viper(v) => v.parts(),
            Self::Curiosity(c) => c.parts(),
        }
    }

    fn masses(&self) -> (f64, f64) {
        match self {
            Self::Viper(v) => (v.rover_mass(), v.wheel_mass()),
            Self::Curiosity(c) => (c.rover_mass(), c.wheel_mass()),
        }
    }

    fn model(&self) -> &dyn RoverModel {
        match self {
            Self::Viper(v) => v,
            Self::Curiosity(c) => c,
        }
    }

    fn model_mut(&mut self) -> &mut dyn RoverModel {
        match self {
            Self::Viper(v) => v,
            Self::Curiosity(c) => c,
        }
    }

    fn control_mut(&mut self) -> &mut RoverControl {
        match self {
            Self::Viper(v) => v.control_mut(),
            Self::Curiosity(c) => c.control_mut(),
        }
    }

    fn set_compiled_quirks(&mut self, on: bool) {
        match self {
            Self::Viper(v) => v.set_compiled_quirks(on),
            Self::Curiosity(c) => c.set_compiled_quirks(on),
        }
    }

    // `Update` and `DoStepDynamics(h)`.
    fn step(&mut self, h: f64) -> bool {
        match self {
            Self::Viper(v) => v.step(h).is_ok(),
            Self::Curiosity(c) => c.step(h).is_ok(),
        }
    }

    // Body index of wheel i in the C++ wheel_id order. Viper parts are the
    // chassis, then wheel, upper arm, lower arm and upright per wheel in
    // LF, RF, LB, RB order; Curiosity parts end with the six wheels.
    fn wheel_part(&self, i: usize) -> usize {
        match self {
            Self::Viper(_) => 1 + 4 * i,
            Self::Curiosity(_) => 12 + i,
        }
    }

    // Body indices in the order of `WriteBodyInformation`: the chassis, then
    // for each wheel of a Viper its upper arm, lower arm, upright and wheel,
    // or the wheels of a Curiosity.
    fn written_parts(&self) -> Vec<usize> {
        let mut parts = vec![0];
        match self {
            Self::Viper(_) => parts.extend((0..4).flat_map(|i| [2, 3, 4, 1].map(|k| 4 * i + k))),
            Self::Curiosity(_) => parts.extend((0..6).map(|i| self.wheel_part(i))),
        }
        parts
    }
}

/// `ChVehicleCosimViperNode` or `ChVehicleCosimCuriosityNode` physics.
#[derive(Clone, Debug)]
pub struct RoverNode {
    kind: RoverKind,
    meshes: Vec<String>,
    /// `SetInitialLocation`: chassis reference position above the terrain, in m.
    pub init_loc: Vec3,
    /// `SetInitialYaw`, in rad.
    pub init_yaw: f64,
    /// `SetDriver`: the drive mode of the rover, read at the initialization.
    pub drive: DriveMode,
    /// The wheel speeds (rad/s) of a [DriveMode::Direct] driver in the order of
    /// the spindles; a Viper reads four. Read at every step.
    pub speeds: [f64; 6],
    /// `SetSteering` of the driver: the angles (rad) of the left front, right
    /// front, left back and right back wheels. Read at every step.
    pub steering: [f64; 4],
    /// `SetLifting` of the driver of a Viper, in rad. Read at every step.
    pub lifting: f64,
    /// Reproduce the compiled C++, whose steering and lift motors take a new
    /// angle one step late (see [Viper::set_compiled_quirks]).
    pub compiled_quirks: bool,
    rig: Option<(DbpMechanism, RampToConstant)>,
    rover: Option<Rover>,
    loads: Vec<f64>,
    forces: Vec<TerrainForce>,
    // The forces that act in the next step: those of the last update of the
    // system. None before the first step, which starts with an update.
    acting: Option<Vec<TerrainForce>>,
}

impl RoverNode {
    /// A node of `kind` with the texts of its collision meshes (see
    /// [RoverKind::mesh_count]). `None` for another count or a text above
    /// [MAX_ROVER_MESH_BYTES].
    pub fn new(kind: RoverKind, meshes: Vec<String>) -> Option<Self> {
        if meshes.len() != kind.mesh_count()
            || meshes.iter().any(|m| m.len() > MAX_ROVER_MESH_BYTES)
        {
            return None;
        }
        Some(Self {
            kind,
            meshes,
            init_loc: Vec3::ZERO,
            init_yaw: 0.,
            drive: DriveMode::Direct,
            speeds: [0.; 6],
            steering: [0.; 4],
            lifting: 0.,
            compiled_quirks: false,
            rig: None,
            rover: None,
            loads: Vec::new(),
            forces: Vec::new(),
            acting: None,
        })
    }

    pub fn kind(&self) -> RoverKind {
        self.kind
    }

    /// The parts of the built rover in C++ body order; empty before initialization.
    pub fn parts(&self) -> &[PartState] {
        self.rover.as_ref().map_or(&[], Rover::parts)
    }

    /// The last terrain force on each wheel, with its application point.
    pub fn spindle_forces(&self) -> &[TerrainForce] {
        &self.forces
    }

    fn build(&self, pos: Vec3, rot: Quat) -> Result<Rover, CosimError> {
        let m = &self.meshes;
        let bad = |_| CosimError::Invalid("rover assembly");
        let mode = self.drive.clone();
        Ok(match self.kind {
            RoverKind::Viper => {
                let meshes = viper::Meshes {
                    chassis: &m[0],
                    wheel: &m[1],
                    upper_left: &m[2],
                    upper_right: &m[3],
                    lower_left: &m[4],
                    lower_right: &m[5],
                    upright_left: &m[6],
                    upright_right: &m[7],
                };
                Rover::Viper(Viper::new(&meshes, pos, rot, mode).map_err(bad)?)
            }
            RoverKind::Curiosity(chassis) => {
                let meshes = curiosity::Meshes {
                    rocker_left: &m[0],
                    rocker_right: &m[1],
                    bogie_left: &m[2],
                    bogie_right: &m[3],
                    balancer: &m[4],
                    bar_left: &m[5],
                    bar_right: &m[6],
                };
                let rover = Curiosity::new(&meshes, chassis, pos, rot, mode)
                    .map_err(|_| CosimError::Invalid("rover assembly"))?;
                Rover::Curiosity(rover)
            }
        })
    }

    /// The rover, for its getters, after the initialization.
    pub fn rover(&self) -> Option<&dyn RoverModel> {
        self.rover.as_ref().map(Rover::model)
    }

    /// The mechanism of the attached drawbar-pull rig in the system of the rover.
    pub fn dbp_mechanism(&self) -> Option<&DbpMechanism> {
        self.rig.as_ref().map(|(mechanism, _)| mechanism)
    }

    /// The line that `OnOutputData` appends to `results.dat`, each value in
    /// `std::scientific` with precision 7: the time (s), the position of the
    /// chassis reference frame (m) and the four solver timers (step, setup,
    /// solve and update, in s), which are wall-clock times in Chrono. None
    /// before the initialization and for a value that is not finite.
    pub fn results_line(&self, timers: [f64; 4]) -> Option<String> {
        let state = self.rover.as_ref()?.model().state();
        let p = state.motion(0, false)?.frame.position;
        let [a, b, c, d] = timers;
        let values = [state.system.time(), p.x, p.y, p.z, a, b, c, d];
        (values.iter().all(|v| v.is_finite())).then(|| scientific_line(&values))
    }

    /// The frame file of `OnOutputData` (`ChWriterCSV(" ")`, 6 significant
    /// digits): the time, the number of bodies, then the position and rotation
    /// of the reference frame of each body of `WriteBodyInformation`: the
    /// chassis, and for each wheel of a Viper the upper arm, the lower arm, the
    /// upright and the wheel, or the wheels of a Curiosity. None before the
    /// initialization.
    pub fn frame_file(&self) -> Option<String> {
        let rover = self.rover.as_ref()?;
        let state = rover.model().state();
        let parts = rover.written_parts();
        let mut csv = CsvWriter::new(" ")?;
        csv.real(state.system.time())?.endl()?;
        csv.int(parts.len() as i64)?.endl()?;
        for index in parts {
            let frame = state.motion(index, false)?.frame;
            csv.vec3(frame.position)?.quat(frame.rotation)?.endl()?;
        }
        Some(csv.file_text(""))
    }

    // Center of mass of part `index` of the rover.
    fn center(&self, index: impl Fn(&Rover) -> usize) -> Vec3 {
        let rover = self.rover.as_ref();
        rover
            .and_then(|r| r.model().state().body(index(r)))
            .map_or(Vec3::ZERO, |body| body.position)
    }
}

impl WheeledMbs for RoverNode {
    /// `InitializeMBS`: the rover at `init_loc + (0, 0, terrain_height)`,
    /// turned by `init_yaw`. Refused, unchanged, for a nonfinite pose, an
    /// invalid mesh or drive mode, or a second call.
    fn initialize_mbs(
        &mut self,
        _terrain_size: [f64; 2],
        terrain_height: f64,
        _path: &[Vec3],
    ) -> Result<usize, CosimError> {
        if self.rover.is_some() {
            return Err(CosimError::Phase("the rover is already initialized"));
        }
        let pos = self.init_loc + Vec3::new(0., 0., terrain_height);
        if !self.init_yaw.is_finite() {
            return Err(CosimError::Invalid("rover yaw"));
        }
        let mut rover = self.build(pos, Quat::from_axis_angle(Vec3::Z, self.init_yaw))?;
        if !rover.model_mut().use_smooth_contacts() {
            return Err(CosimError::Invalid("rover assembly"));
        }
        rover.set_compiled_quirks(self.compiled_quirks);
        let n = self.kind.wheels();
        let (total, wheel) = rover.masses();
        let load = (total - n as f64 * wheel) / n as f64;
        self.loads = vec![load; n];
        self.forces = vec![TerrainForce::default(); n];
        self.rover = Some(rover);
        Ok(n)
    }

    fn spindle_state(&self, i: usize) -> BodyState {
        let motion = self
            .rover
            .as_ref()
            .filter(|_| i < self.kind.wheels())
            .and_then(|r| r.model().state().motion(r.wheel_part(i), false));
        motion.map_or_else(BodyState::default, |m| BodyState {
            pos: m.frame.position,
            rot: m.frame.rotation,
            lin_vel: m.velocity,
            ang_vel: m.angular_velocity,
        })
    }

    fn spindle_load(&self, i: usize) -> f64 {
        self.loads.get(i).copied().unwrap_or(0.)
    }

    /// `ApplyTireInfo` does nothing for the rovers.
    fn apply_tire_info(&mut self, _info: &[[f64; 3]]) {}

    /// `GetSpindleBody(i)->GetPos()`: the wheel center of mass.
    fn spindle_position(&self, i: usize) -> Vec3 {
        if i >= self.kind.wheels() {
            return Vec3::ZERO;
        }
        self.center(|r| r.wheel_part(i))
    }

    fn apply_spindle_force(&mut self, i: usize, force: &TerrainForce) {
        if let Some(f) = self.forces.get_mut(i) {
            *f = *force;
        }
    }

    fn fix_chassis(&mut self) -> Result<(), CosimError> {
        let rover = self.rover.as_mut();
        rover
            .ok_or(CosimError::Phase("the rover is not initialized"))?
            .model_mut()
            .fix_chassis(true);
        Ok(())
    }

    /// `GetChassisBody()->GetPos()`: the chassis center of mass.
    fn chassis_position(&self) -> Vec3 {
        self.center(|_| 0)
    }

    /// The rover is unchanged after an error.
    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        let Some(rover) = &self.rover else {
            return Err(CosimError::Phase("the rover is not initialized"));
        };
        // The loads of the last exchange act one step later, but are refused now.
        let finite = |f: &TerrainForce| [f.point, f.force, f.moment].iter().all(|v| v.is_finite());
        if !self.forces.iter().all(finite) {
            return Err(CosimError::Invalid("terrain force"));
        }
        let mut next = rover.clone();
        let acting = self.acting.as_ref().unwrap_or(&self.forces);
        for (i, f) in acting.iter().enumerate() {
            let wheel = next.wheel_part(i);
            if !next
                .model_mut()
                .apply_load(wheel, f.force, f.point, f.moment)
            {
                return Err(CosimError::Invalid("terrain force"));
            }
        }
        let n = self.kind.wheels();
        let time = next.model().state().system.time();
        let (speeds, steering, lifting) = match &self.rig {
            Some((_, motor)) => ([motor.value(time); 6], [0.; 4], 0.),
            None => (self.speeds, self.steering, self.lifting),
        };
        let control = next.control_mut();
        if !(control.set_drive_speeds(&speeds[..n])
            && control.set_steering_angles(steering)
            && control.set_lifting(lifting))
        {
            return Err(CosimError::Invalid("rover driver"));
        }
        if let Some((mechanism, _)) = &self.rig {
            if !mechanism.prepare(&mut next.model_mut().state_mut().system) {
                return Err(CosimError::Invalid("rig mechanism"));
            }
        }
        if !next.step(h) {
            return Err(CosimError::Invalid("rover step"));
        }
        // The update at the end of the step evaluates the loads of the last exchange.
        self.acting = Some(self.forces.clone());
        self.rover = Some(next);
        Ok(())
    }

    /// Carrier speed (m/s) and raw drawbar pull (N) of the attached rig.
    fn dbp_inputs(&self) -> (f64, f64) {
        match (&self.rover, &self.rig) {
            (Some(r), Some((m, _))) => m.inputs(&r.model().state().system),
            _ => (0., 0.),
        }
    }

    /// `ChVehicleCosimDBPRig::Initialize` and `OnInitializeDBPRig`: the
    /// mechanism at the chassis body, and the driver of the rig in place of the
    /// driver of the node. Refused, with the rover unchanged, before the
    /// initialization, for a second rig and under DC motor control, where the
    /// compiled rover writes to speed motors that do not exist
    /// (Viper.cpp:674, Curiosity.cpp).
    fn initialize_dbp_rig(&mut self, rig: &DbpRig) -> Result<(), CosimError> {
        let Some(rover) = &self.rover else {
            return Err(CosimError::Phase("the rover is not initialized"));
        };
        if self.rig.is_some() {
            return Err(CosimError::Phase("the rover has a drawbar-pull rig"));
        }
        let mut next = rover.clone();
        if !next.control_mut().set_direct() {
            return Err(CosimError::Invalid(
                "a drawbar-pull rig needs the speed motors of a rover",
            ));
        }
        let state = next.model_mut().state_mut();
        let mechanism = DbpMechanism::attach(&mut state.system, state.first, rig)?;
        self.rig = Some((mechanism, rig.motor_function()));
        self.rover = Some(next);
        Ok(())
    }
}
