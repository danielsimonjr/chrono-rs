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
//! world point and a torque, both in world axes. A drawbar-pull rig is refused: its
//! carrier mechanism does not exist for the rovers. Units are SI.
//!
//! The C++ nodes pass their driver to the rover unchecked: without
//! `SetDriver` the rover dereferences a null driver (Viper.cpp:589,
//! Curiosity.cpp:547). Here the drive mode is a field with the default
//! [DriveMode::Direct]. The Viper and Curiosity node constructors leave
//! `m_init_yaw` unset (ChVehicleCosimViperNode.cpp:87,
//! ChVehicleCosimCuriosityNode.cpp:88); here it starts at zero.

use super::nodes::WheeledMbs;
use super::{BodyState, CosimError, DbpRig, TerrainForce};
use crate::math::{Quat, Vec3};
use crate::robot::curiosity::{self, Chassis, Curiosity};
use crate::robot::part::PartState;
use crate::robot::rover::DriveMode;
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
    /// `SetDriver`: the drive mode of the rover.
    pub drive: DriveMode,
    rover: Option<Rover>,
    loads: Vec<f64>,
    forces: Vec<TerrainForce>,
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
            rover: None,
            loads: Vec::new(),
            forces: Vec::new(),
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
        let rover = self.build(pos, Quat::from_axis_angle(Vec3::Z, self.init_yaw))?;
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

    /// `GetChassisBody()->GetPos()`: the chassis center of mass.
    fn chassis_position(&self) -> Vec3 {
        self.center(|_| 0)
    }

    /// The rover is unchanged after an error.
    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        let Some(rover) = &self.rover else {
            return Err(CosimError::Phase("the rover is not initialized"));
        };
        let mut next = rover.clone();
        for (i, f) in self.forces.iter().enumerate() {
            let wheel = next.wheel_part(i);
            if !next
                .model_mut()
                .apply_load(wheel, f.force, f.point, f.moment)
            {
                return Err(CosimError::Invalid("terrain force"));
            }
        }
        if !next.step(h) {
            return Err(CosimError::Invalid("rover step"));
        }
        self.rover = Some(next);
        Ok(())
    }

    /// Refused: the carrier of the rig is not modeled for the rovers.
    fn initialize_dbp_rig(&mut self, _rig: &DbpRig) -> Result<(), CosimError> {
        Err(CosimError::Invalid(
            "a rover node takes no drawbar-pull rig",
        ))
    }
}
