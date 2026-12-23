//! `ChVehicleCosimViperNode` and `ChVehicleCosimCuriosityNode`: a Viper or
//! Curiosity rover behind the wheeled MBS node. The rover is built at
//! `init_loc` raised by the terrain height, turned by `init_yaw` about Z; its
//! wheels are the spindles, in the order of the C++ `wheel_id` maps (Viper LF,
//! RF, LB, RB; Curiosity LF, RF, LM, RM, LB, RB). A spindle state is the pose
//! of the wheel reference frame (`GetPos`, `GetRot` of the rover parts) with
//! the velocities of the rover, zero at initialization. Each tire node gets
//! the load (rover mass less the wheels) / wheel count, in kg.
//!
//! The rover models of [crate::robot] build the assembly but do not step
//! (their dynamics and the drive motors are not ported), so [WheeledMbs::advance]
//! is an error: the node runs the initialization exchange and the
//! synchronization of step 0, as the C++ node does before its first advance.
//! Terrain forces are kept per wheel, as the `ChLoadBodyForce` and
//! `ChLoadBodyTorque` of the C++ node hold them. Units are SI.
//!
//! The C++ nodes pass their driver to the rover unchecked: without
//! `SetDriver` the rover dereferences a null driver (Viper.cpp:589,
//! Curiosity.cpp:547). Here the drive mode is a field with the default
//! [DriveMode::Direct]. The Viper and Curiosity node constructors leave
//! `m_init_yaw` unset (ChVehicleCosimViperNode.cpp:87,
//! ChVehicleCosimCuriosityNode.cpp:88); here it starts at zero.

use super::nodes::WheeledMbs;
use super::{BodyState, CosimError, TerrainForce};
use crate::math::{Quat, Vec3};
use crate::robot::curiosity::{self, Chassis, Curiosity};
use crate::robot::part::PartState;
use crate::robot::rover::DriveMode;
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

    fn part(&self, i: usize) -> Option<&PartState> {
        let r = self.rover.as_ref()?;
        r.parts().get(r.wheel_part(i))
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
        self.part(i).map_or_else(BodyState::default, |p| BodyState {
            pos: p.reference.position,
            rot: p.reference.rotation,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
        })
    }

    fn spindle_load(&self, i: usize) -> f64 {
        self.loads.get(i).copied().unwrap_or(0.)
    }

    /// `ApplyTireInfo` does nothing for the rovers.
    fn apply_tire_info(&mut self, _info: &[[f64; 3]]) {}

    /// `GetSpindleBody(i)->GetPos()`: the wheel center of mass.
    fn spindle_position(&self, i: usize) -> Vec3 {
        self.part(i).map_or(Vec3::ZERO, |p| p.com)
    }

    fn apply_spindle_force(&mut self, i: usize, force: &TerrainForce) {
        if let Some(f) = self.forces.get_mut(i) {
            *f = *force;
        }
    }

    /// `GetChassisBody()->GetPos()`: the chassis center of mass.
    fn chassis_position(&self) -> Vec3 {
        self.rover
            .as_ref()
            .and_then(|r| r.parts().first())
            .map_or(Vec3::ZERO, |p| p.com)
    }

    fn advance(&mut self, _h: f64) -> Result<(), CosimError> {
        Err(CosimError::Invalid("the rover dynamics are not ported"))
    }
}
