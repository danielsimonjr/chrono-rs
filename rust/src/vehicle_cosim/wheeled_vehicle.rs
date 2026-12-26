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
//! through the spindle accumulator (`ChSpindle::AccumulateTireForce`) with the
//! inputs of the driver (`SetDriver`), taken before the driver synchronizes
//! as in the C++, so that they lag one step; without a driver the inputs are
//! zero steering and braking and a throttle of 0.5. After each step the
//! driver advances.
//!
//! An attached drawbar-pull rig (`OnInitializeDBPRig`) adds its mechanism
//! ([DbpMechanism]) to the node system at the chassis body, disconnects the
//! driveline and replaces the driver with `WheeledVehicleDBPDriver`: zero
//! inputs (the initial inputs of `ChDriver`), and at each synchronization the
//! speed of every suspension axle shaft set to the rig's motor function at
//! the vehicle time (`SetPosDt`), before the vehicle synchronizes. The shafts
//! stay free during the step.
//!
//! The output of `OnOutputData` is text: [results_frame] gives the lines that
//! one frame appends to `results.dat` and [frame_file] the frame file
//! `simulation/data_{frame + 1}.dat` (`WriteBodyInformation`), from the
//! records of [WheeledVehicleNode::output_records].
//!
//! Differences from Chrono: the solver stops after its 100 sweeps, where
//! `ChSolverBB` also stops at the residual 1e-10.
use super::dbp::{DbpMechanism, RampToConstant};
use super::nodes::VehicleDriver;
use super::{BodyState, CosimError, DbpRig, TerrainForce, WheeledMbs, GRAVITY};
use crate::{
    coupled::Couplings,
    driver::DriverInputs,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, CompiledQuirks, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheeled::{VehicleSpec, VehicleState, WheeledVehicle},
};

/// Throttle of `PreAdvance` without a driver.
const THROTTLE: f64 = 0.5;
/// `DummyTire::GetAddedInertia`, in kg·m² per axis.
const TIRE_INERTIA: f64 = 0.1;

/// The state of one body as `WriteBodyInformation` writes it: `GetPos`,
/// `GetRot`, `GetPosDt` and `GetRotDt` of its frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyRecord {
    pub pos: Vec3,
    pub rot: Quat,
    pub pos_dt: Vec3,
    pub rot_dt: Quat,
}

/// `GetPos`, `GetRot`, `GetPosDt` and `GetRotDt` of a body.
pub(super) fn body_record(b: &Body) -> BodyRecord {
    let (q, w) = (b.orientation, b.angular_velocity);
    let d = Quat::new(0., w.x, w.y, w.z) * q;
    BodyRecord {
        pos: b.position,
        rot: q,
        pos_dt: b.velocity,
        rot_dt: Quat::new(0.5 * d.w, 0.5 * d.x, 0.5 * d.y, 0.5 * d.z),
    }
}

/// The records of one output frame of the node: the time, the chassis
/// reference frame (`GetRefFrame`), then the chassis and the spindles
/// (front left, front right, rear left, rear right).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputRecords {
    pub time: f64,
    pub reference: Frame,
    pub bodies: [BodyRecord; 5],
}

/// The heading in degrees of a horizontal direction `(x, y)`, normalized
/// first as `ChVector2::GetNormalized` (a length below the least normal
/// double gives the direction (1, 0)).
pub(super) fn heading_deg(x: f64, y: f64) -> f64 {
    let length = (x * x + y * y).sqrt();
    let (ux, uy) = if length < f64::MIN_POSITIVE {
        (1., 0.)
    } else {
        let s = 1. / length;
        (x * s, y * s)
    };
    uy.atan2(ux) * (180. / std::f64::consts::PI)
}

/// The X and Y axes of the rotation matrix of `q`, as `GetRotMat().GetAxisX()`
/// and `GetAxisY()`.
pub(super) fn axes(q: Quat) -> Option<[Vec3; 2]> {
    let [x, y, _] = crate::mbd_matrix::Matrix33::from_quaternion(q)?.columns();
    Some([x, y])
}

/// The lines that `ChVehicleCosimWheeledVehicleNode::OnOutputData` appends
/// to `results.dat` for one frame, in `std::scientific` with precision 7:
/// the time; the reference position and heading of the chassis (the angle
/// of its X axis in the horizontal plane, in degrees); for each spindle its
/// position and heading (the angle of its Y axis turned by -90 degrees);
/// then the four solver timers (step, setup, solve and update, in seconds),
/// which are wall-clock times in Chrono. Values are separated by two
/// spaces. None for a non-finite value.
pub fn results_frame(records: &OutputRecords, timers: [f64; 4]) -> Option<String> {
    let mut out = String::new();
    let mut line = |values: &[f64]| -> Option<()> {
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return None;
            }
            if i > 0 {
                out.push_str("  ");
            }
            out.push_str(&crate::cxx_text::scientific_point(v, 7));
        }
        out.push('\n');
        Some(())
    };
    line(&[records.time])?;
    let (p, [x, _]) = (
        records.reference.position,
        axes(records.reference.rotation)?,
    );
    line(&[p.x, p.y, p.z, heading_deg(x.x, x.y)])?;
    for b in &records.bodies[1..] {
        let [_, y] = axes(b.rot)?;
        line(&[b.pos.x, b.pos.y, b.pos.z, heading_deg(y.y, -y.x)])?;
    }
    line(&timers)?;
    Some(out)
}

/// The frame file of `OnOutputData` (`ChWriterCSV(" ")`, 6 significant
/// digits): the time, the number of bodies, then one line per body with its
/// position, rotation, velocity and quaternion derivative
/// (`WriteBodyInformation`). None for a non-finite value.
pub fn frame_file(records: &OutputRecords) -> Option<String> {
    let mut csv = crate::chrono_io::csv::CsvWriter::new(" ")?;
    csv.real(records.time)?.endl()?;
    csv.int(records.bodies.len() as i64)?.endl()?;
    for b in &records.bodies {
        csv.vec3(b.pos)?
            .quat(b.rot)?
            .vec3(b.pos_dt)?
            .quat(b.rot_dt)?
            .endl()?;
    }
    Some(csv.file_text(""))
}

/// The name of the frame file of output frame `frame`:
/// `OutputFilename(dir, "data", "dat", frame + 1, 5)` without the directory.
pub fn frame_filename(frame: u32) -> String {
    format!("data_{:05}.dat", u64::from(frame) + 1)
}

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
    /// The mechanism of an attached drawbar-pull rig.
    mechanism: Option<DbpMechanism>,
}

/// The driver of the node (`m_driver`).
#[derive(Clone, Debug)]
enum NodeDriver {
    /// No driver: throttle 0.5.
    None,
    /// `SetDriver`.
    Set(Box<dyn VehicleDriver>),
    /// `WheeledVehicleDBPDriver` with the rig's motor function (rad/s).
    Dbp(RampToConstant),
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
    /// Turn the axle shafts of the drawbar-pull driver as the compiled C++
    /// does: at `+speed`, which spins the wheels backward, since the
    /// suspension axle shafts turn the spindles about -Y
    /// (`ChVehicleCosimWheeledVehicleNode.cpp` lines 54-55). The default
    /// turns them at `-speed`, so that the wheels roll forward at the rig's
    /// wheel speed, as the drawbar-pull rig documents. It also gives the
    /// brakes, the engine and the torque converter the torques of the last
    /// Update ([WheeledVehicle::set_brake_lag],
    /// [WheeledVehicle::set_powertrain_lag]), and the steering link the
    /// compiled row of its revolute-spherical joint
    /// ([CompiledQuirks::revolute_spherical_jacobian]).
    pub compiled_quirks: bool,
    driver: NodeDriver,
    /// The inputs of the last `PreAdvance`.
    last_inputs: DriverInputs,
    scene: Option<Scene>,
}

impl WheeledVehicleNode {
    pub fn new(spec: VehicleSpec, power: Option<ShaftPowertrainSpec>) -> Self {
        Self {
            spec,
            power,
            init_loc: Vec3::ZERO,
            init_yaw: 0.,
            compiled_quirks: false,
            driver: NodeDriver::None,
            last_inputs: DriverInputs::default(),
            scene: None,
        }
    }

    /// `SetDriver`: the driver of the next steps. It replaces any driver,
    /// the driver of an attached drawbar-pull rig included, as in the C++.
    pub fn set_driver(&mut self, driver: Box<dyn VehicleDriver>) {
        self.driver = NodeDriver::Set(driver);
    }

    /// The driver set with [Self::set_driver], if it is still the driver.
    pub fn driver(&self) -> Option<&dyn VehicleDriver> {
        match &self.driver {
            NodeDriver::Set(d) => Some(d.as_ref()),
            _ => None,
        }
    }

    /// The speed command of the axle shafts (rad/s) while the
    /// drawbar-pull driver drives the vehicle: its motor function.
    pub fn dbp_motor(&self) -> Option<RampToConstant> {
        match self.driver {
            NodeDriver::Dbp(f) => Some(f),
            _ => None,
        }
    }

    /// The driver inputs that the last step passed to the vehicle
    /// (`m_vehicle->Synchronize(time, driver_inputs, ...)`), zero before the
    /// first step.
    pub fn last_inputs(&self) -> DriverInputs {
        self.last_inputs
    }

    /// The mechanism of the attached drawbar-pull rig in the node system.
    pub fn dbp_mechanism(&self) -> Option<&DbpMechanism> {
        self.scene.as_ref()?.mechanism.as_ref()
    }

    /// The installed vehicle and its systems, after `InitializeMBS`.
    pub fn vehicle(&self) -> Option<(&System, &Train, &WheeledVehicle)> {
        self.scene.as_ref().map(|s| (&s.world, &s.train, &s.car))
    }

    /// Restart the installed vehicle from a recorded state of the compiled
    /// node ([WheeledVehicle::restart_from]) at the current time: its tires
    /// are on the tire nodes, so `state.tires` is empty. The driver, the
    /// inputs of the last step and the spindle forces stay. None, with the
    /// node unchanged, before `InitializeMBS` or for a state that the
    /// vehicle refuses.
    pub fn restart_from(&mut self, state: &VehicleState) -> Option<()> {
        let s = self.scene.as_mut()?;
        if !state.tires.is_empty() {
            return None;
        }
        s.car.restart_from(&mut s.world, &mut s.train, state)
    }

    /// The Barzilai-Borwein settings of the node system (100 sweeps from
    /// `InitializeMBS`, as the compiled node); false, with the settings
    /// unchanged, before `InitializeMBS` or for settings that the system
    /// refuses ([System::set_bb_contact_settings]).
    pub fn set_bb_contact_settings(&mut self, settings: BbContactSettings) -> bool {
        self.scene
            .as_mut()
            .is_some_and(|s| s.world.set_bb_contact_settings(settings))
    }

    /// The records of `OnOutputData` at the current state; None before
    /// `InitializeMBS`. The quaternion derivative of each body is that of
    /// its angular velocity in world axes, ½ (0, ω) q (`SetAngVelParent`).
    pub fn output_records(&self) -> Option<OutputRecords> {
        let s = self.scene.as_ref()?;
        let record = |i: usize| s.world.body(i).map(body_record);
        let chassis = s.car.car.chassis.body;
        let [a, b, c, d] = s.spindles;
        Some(OutputRecords {
            time: s.world.time(),
            reference: s.car.ref_frame(&s.world)?.frame,
            bodies: [
                record(chassis)?,
                record(a)?,
                record(b)?,
                record(c)?,
                record(d)?,
            ],
        })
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
        let mut car = WheeledVehicle::install(
            &self.spec,
            self.power.as_ref(),
            (&mut world, &mut train, &mut links),
            frame,
            0.,
        )
        .ok_or(CosimError::Invalid("the vehicle does not install"))?;
        if self.compiled_quirks {
            // The revolute-spherical joint of the Pitman arm (ChLinkRevoluteSpherical.cpp:225).
            world.set_compiled_quirks(CompiledQuirks {
                revolute_spherical_jacobian: true,
                ..Default::default()
            });
            car.set_brake_lag(&mut world, true)
                .ok_or(CosimError::Invalid("the brakes of the vehicle"))?;
            // The node system is a ChSystemSMC (ChVehicleCosimWheeledMBSNode.cpp:40), which never updates before a
            // step: the engine and the converter apply the torques of the last Update.
            car.set_powertrain_lag(true);
        }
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
            mechanism: None,
        });
        Ok(4)
    }

    fn fix_chassis(&mut self) -> Result<(), CosimError> {
        let missing = CosimError::Phase("vehicle not initialized");
        let Some(s) = &mut self.scene else {
            return Err(missing);
        };
        let chassis = s.car.car.chassis.body;
        s.world.body_mut(chassis).ok_or(missing)?.fixed = true;
        Ok(())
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

    /// `PreAdvance` (the driver inputs, the driver synchronization, then the
    /// vehicle synchronization with the cached spindle forces), the step, and
    /// `PostAdvance` (the driver advance). A failed step leaves the node,
    /// its driver included, unchanged.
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
        let (mut world, mut train, mut links) = (s.world.clone(), s.train.clone(), s.links.clone());
        let mut driver = self.driver.clone();
        let time = world.time();
        let inputs = match &mut driver {
            NodeDriver::None => DriverInputs {
                throttle: THROTTLE,
                ..DriverInputs::default()
            },
            NodeDriver::Set(d) => {
                let inputs = d.inputs();
                d.synchronize(time);
                inputs
            }
            NodeDriver::Dbp(f) => {
                let speed = if self.compiled_quirks {
                    f.value(time)
                } else {
                    -f.value(time)
                };
                for id in [s.car.car.front.shafts(), s.car.car.rear.shafts()].concat() {
                    train
                        .shafts
                        .get_mut(id)
                        .ok_or(CosimError::Invalid("axle shaft"))?
                        .speed = speed;
                }
                DriverInputs::default()
            }
        };
        let mut commands = DriverCommands::default();
        if !(commands.set_steering(inputs.steering)
            && commands.set_throttle(inputs.throttle)
            && commands.set_braking(inputs.brake)
            && commands.set_clutch(inputs.clutch))
        {
            return Err(CosimError::Invalid("driver inputs"));
        }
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
        if let Some(m) = &s.mechanism {
            if !m.prepare(&mut world) {
                return Err(CosimError::Invalid("drawbar-pull rig"));
            }
        }
        s.car
            .advance(&mut world, &mut train, &mut links, h)
            .map_err(|_| CosimError::Invalid("vehicle step"))?;
        if let NodeDriver::Set(d) = &mut driver {
            d.advance(h);
        }
        (s.world, s.train, s.links) = (world, train, links);
        self.driver = driver;
        self.last_inputs = inputs;
        Ok(())
    }

    /// Carrier speed (m/s) and drawbar pull (N) of the attached rig.
    fn dbp_inputs(&self) -> (f64, f64) {
        match &self.scene {
            Some(Scene {
                world,
                mechanism: Some(m),
                ..
            }) => m.inputs(world),
            _ => (0., 0.),
        }
    }

    /// `OnInitializeDBPRig` after `ChVehicleCosimDBPRig::Initialize`: the
    /// mechanism at the chassis body, the driveline disconnected and the
    /// drawbar-pull driver in place of any driver. A second rig or a failure
    /// leaves the node unchanged.
    fn initialize_dbp_rig(&mut self, rig: &DbpRig) -> Result<(), CosimError> {
        let s = self
            .scene
            .as_mut()
            .ok_or(CosimError::Phase("drawbar-pull rig before InitializeMBS"))?;
        if s.mechanism.is_some() {
            return Err(CosimError::Phase("drawbar-pull rig already attached"));
        }
        let (mut world, mut train, mut car) = (s.world.clone(), s.train.clone(), s.car.clone());
        let mechanism = DbpMechanism::attach(&mut world, car.car.chassis.body, rig)?;
        car.disconnect_driveline(&mut train)
            .ok_or(CosimError::Invalid("driveline disconnect"))?;
        (s.world, s.train, s.car) = (world, train, car);
        s.mechanism = Some(mechanism);
        self.driver = NodeDriver::Dbp(rig.motor_function());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heading_normalizes_as_chvector2_get_normalized() {
        // ChVector2::Normalize gives (1, 0) for a length below the least
        // normal double, which a squared component reaches when it
        // underflows; a small length that does not underflow keeps its
        // direction.
        assert_eq!(heading_deg(0., 1e-100), 90.);
        assert_eq!(heading_deg(-1e-100, 0.), 180.);
        assert_eq!(heading_deg(0., 1e-200), 0.);
        assert_eq!(heading_deg(0., 0.), 0.);
        assert_eq!(heading_deg(0., -3.), -90.);
    }
}
