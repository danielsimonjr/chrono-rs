//! `ChVehicleCosimWheeledVehicleNode`: a JSON wheeled vehicle as the MBS node
//! of a co-simulation. [WheeledVehicle] steps the vehicle as
//! `ChWheeledVehicle::Synchronize` and `Advance` do, with an optional
//! ChPowertrainAssembly of shaft engine and transmission files.
//!
//! The node system follows `ChVehicleCosimWheeledMBSNode`: gravity
//! [GRAVITY], the Chrono Barzilai-Borwein solver with 100 iterations and
//! the recovery clamp 0.6 m/s of the linearized implicit Euler stepper.
//! `InitializeMBS` places the vehicle at the initial location above the
//! terrain height with the initial yaw and gives each spindle a load of the
//! vehicle mass over the spindle count, taken before the tires.
//! `ApplyTireInfo` mounts the node's `DummyTire` on each wheel: it adds the
//! tire mass in kg and an inertia of 0.1 kg·m² per axis to the spindle and
//! reports the spindle force last received. Each step applies those forces
//! through the spindle accumulator (`ChSpindle::AccumulateTireForce`), with
//! no driver: zero steering and braking and a throttle of 0.5.
//!
//! Differences from Chrono: the solver stops after its 100 sweeps, where
//! `ChSolverBB` also stops at the residual 1e-10; the drawbar-pull rig is
//! not supported, as the speed function of `WheeledVehicleDBPDriver` has no
//! counterpart, and [WheeledMbs::initialize_dbp_rig] reports an error.
use super::{BodyState, CosimError, DbpRig, TerrainForce, WheeledMbs, GRAVITY};
use crate::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheeled::{VehicleSpec, WheeledVehicle},
};

/// Throttle of `PreAdvance` without a driver.
const THROTTLE: f64 = 0.5;
/// `DummyTire::GetAddedInertia`, in kg·m² per axis.
const TIRE_INERTIA: f64 = 0.1;

#[derive(Clone, Debug)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
    /// Front left, front right, rear left, rear right.
    spindles: [usize; 4],
    /// The tire accumulator of each spindle.
    slots: [usize; 4],
    loads: [f64; 4],
    forces: [TerrainForce; 4],
    /// Tire information was invalid; the next step reports it.
    bad_tires: bool,
}

/// `ChVehicleCosimWheeledVehicleNode` on a [VehicleSpec] and an optional
/// shaft powertrain.
#[derive(Clone, Debug)]
pub struct WheeledVehicleNode {
    spec: VehicleSpec,
    power: Option<ShaftPowertrainSpec>,
    /// `SetInitPosition`: location of the vehicle reference frame relative to
    /// the center of the terrain top surface, in m.
    pub init_loc: Vec3,
    /// `SetInitYaw`, in radians.
    pub init_yaw: f64,
    scene: Option<Scene>,
}

impl WheeledVehicleNode {
    pub fn new(spec: VehicleSpec, power: Option<ShaftPowertrainSpec>) -> Self {
        Self {
            spec,
            power,
            init_loc: Vec3::ZERO,
            init_yaw: 0.,
            scene: None,
        }
    }

    /// The installed vehicle and its systems, after `InitializeMBS`.
    pub fn vehicle(&self) -> Option<(&System, &Train, &WheeledVehicle)> {
        self.scene.as_ref().map(|s| (&s.world, &s.train, &s.car))
    }

    fn body_state(&self, i: usize) -> Option<BodyState> {
        let s = self.scene.as_ref()?;
        let b = s.world.body(*s.spindles.get(i)?)?;
        Some(BodyState {
            pos: b.position,
            rot: b.orientation,
            lin_vel: b.velocity,
            ang_vel: b.angular_velocity,
        })
    }
}

impl WheeledMbs for WheeledVehicleNode {
    fn initialize_mbs(
        &mut self,
        _terrain_size: [f64; 2],
        terrain_height: f64,
        _path: &[Vec3],
    ) -> Result<usize, CosimError> {
        let origin = self.init_loc + Vec3::new(0., 0., terrain_height);
        if !origin.is_finite() || !self.init_yaw.is_finite() {
            return Err(CosimError::Invalid(
                "initial location, yaw and terrain height must be finite",
            ));
        }
        let mut world = System::new(Vec3::new(0., 0., GRAVITY));
        world.joint_solver = Solver::ChronoBb;
        let settings = BbContactSettings {
            max_iterations: 100,
            ..Default::default()
        };
        if !world.set_bb_contact_settings(settings)
            || !world.set_max_penetration_recovery_speed(Some(0.6))
        {
            return Err(CosimError::Invalid("node solver settings"));
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let frame = Frame::new(origin, Quat::from_axis_angle(Vec3::Z, self.init_yaw));
        let car = WheeledVehicle::install(
            &self.spec,
            self.power.as_ref(),
            (&mut world, &mut train, &mut links),
            frame,
            0.,
        )
        .ok_or(CosimError::Invalid("the vehicle does not install"))?;
        let [fl, fr] = car.car.front.spindles();
        let [rl, rr] = car.car.rear.spindles();
        let spindles = [fl, fr, rl, rr];
        let load = car
            .mass(&world)
            .ok_or(CosimError::Invalid("vehicle mass"))?
            / 4.;
        let mut slots = [0; 4];
        for (slot, &id) in slots.iter_mut().zip(&spindles) {
            let body = world
                .body_mut(id)
                .ok_or(CosimError::Invalid("spindle body"))?;
            *slot = body
                .add_accumulator()
                .ok_or(CosimError::Invalid("spindle accumulator"))?;
        }
        self.scene = Some(Scene {
            world,
            train,
            links,
            car,
            spindles,
            slots,
            loads: [load; 4],
            forces: [TerrainForce::default(); 4],
            bad_tires: false,
        });
        Ok(4)
    }

    fn spindle_state(&self, i: usize) -> BodyState {
        self.body_state(i).unwrap_or_default()
    }

    fn spindle_load(&self, i: usize) -> f64 {
        self.scene
            .as_ref()
            .and_then(|s| s.loads.get(i).copied())
            .unwrap_or(0.)
    }

    /// The tire information of all four wheels is applied, or none of it:
    /// fewer than four entries or a mass that is not positive and finite
    /// leaves the spindles unchanged and fails the next step, until a later
    /// call applies valid information.
    fn apply_tire_info(&mut self, info: &[[f64; 3]]) {
        let Some(s) = self.scene.as_mut() else {
            return;
        };
        let mut world = s.world.clone();
        let applied = info.len() == 4
            && s.spindles.iter().zip(info).all(|(&id, tire)| {
                world
                    .body_mut(id)
                    .and_then(|b| b.add_mass_properties(tire[0], Vec3::splat(TIRE_INERTIA)))
                    .is_some()
            });
        if applied {
            s.world = world;
        }
        s.bad_tires = !applied;
    }

    fn spindle_position(&self, i: usize) -> Vec3 {
        self.body_state(i).map_or(Vec3::ZERO, |b| b.pos)
    }

    fn apply_spindle_force(&mut self, i: usize, force: &TerrainForce) {
        if let Some(slot) = self.scene.as_mut().and_then(|s| s.forces.get_mut(i)) {
            *slot = *force;
        }
    }

    fn chassis_position(&self) -> Vec3 {
        self.scene
            .as_ref()
            .and_then(|s| s.world.body(s.car.car.chassis.body))
            .map_or(Vec3::ZERO, |b| b.position)
    }

    /// `PreAdvance` (vehicle Synchronize with the cached spindle forces),
    /// the step, and `PostAdvance`. A failed step leaves the node unchanged.
    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        let s = self
            .scene
            .as_mut()
            .ok_or(CosimError::Phase("advance before InitializeMBS"))?;
        if s.bad_tires {
            return Err(CosimError::Invalid("tire information"));
        }
        if !h.is_finite() || h <= 0. {
            return Err(CosimError::Invalid("step size must be positive"));
        }
        let mut commands = DriverCommands::default();
        commands.set_throttle(THROTTLE);
        let (mut world, mut train, mut links) = (s.world.clone(), s.train.clone(), s.links.clone());
        s.car
            .synchronize(&mut world, &mut train, &commands)
            .ok_or(CosimError::Invalid("vehicle synchronize"))?;
        for ((&id, &slot), f) in s.spindles.iter().zip(&s.slots).zip(&s.forces) {
            let body = world
                .body_mut(id)
                .ok_or(CosimError::Invalid("spindle body"))?;
            if !body.empty_accumulator(slot)
                || !body.accumulate_force(slot, f.force, f.point, false)
                || !body.accumulate_torque(slot, f.moment, false)
            {
                return Err(CosimError::Invalid("spindle force"));
            }
        }
        s.car
            .advance(&mut world, &mut train, &mut links, h)
            .map_err(|_| CosimError::Invalid("vehicle step"))?;
        (s.world, s.train, s.links) = (world, train, links);
        Ok(())
    }

    fn initialize_dbp_rig(&mut self, _rig: &DbpRig) -> Result<(), CosimError> {
        Err(CosimError::Invalid(
            "the wheeled vehicle node has no drawbar-pull rig",
        ))
    }
}
