//! `FMU_WheeledVehiclePtrain`
//! (`src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle_ptrain`): a JSON wheeled
//! vehicle with its powertrain. The driver inputs and the load on each wheel
//! (point m, force N, moment N m, world axes) are inputs; the frame of the
//! vehicle and the state of each wheel are outputs.
//!
//! The run-time view (`fps`, `save_img`) belongs to the caller. The branch of
//! `ConfigureSystem` for a vehicle with bushings (MINRES solver, steps of at
//! most 0.2 ms) has no counterpart: [VehicleSpec] refuses files with bushings.
use super::{
    driver::RESOURCES,
    powertrain::{steps_of_interval, Resources},
    units::Model,
    vehicle_units,
};
use crate::{
    coupled::Couplings,
    fmi3::{Exporter, Value},
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::{ConfiguredPowertrain, ShaftPowertrainSpec},
    quaternion_rate::QuaternionRate,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheeled::{VehicleSpec, WheeledVehicle},
};

/// Height of the vehicle frame above `init_loc` in `CreateVehicle` (m).
const RIDE: f64 = 0.5;
/// Iterations of the Barzilai-Borwein solver of a ChVehicle that owns its system.
const ITERATIONS: usize = 150;
/// Recovery speed of the linearized implicit Euler stepper (m/s).
const RECOVERY: f64 = 0.6;
/// The wheels in the order of the variables: front left, front right, rear left, rear right.
pub const WHEELS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// The state of one frame: position, rotation, velocity and angular velocity
/// (world axes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameState {
    pub pos: Vec3,
    pub rot: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
}

impl FrameState {
    const START: Self = Self {
        pos: Vec3::ZERO,
        rot: Quat::new(0., 0., 0., 0.),
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
}

#[derive(Clone, Debug)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
    /// The spindles of [WHEELS] with their tire accumulators.
    spindles: [(usize, usize); 4],
}

/// Co-simulation `FMU_WheeledVehiclePtrain`. With `compiled_quirks` the
/// brakes, the engine and the torque converter apply the torques of the last
/// Update of the system, as the compiled step does
/// ([WheeledVehicle::set_brake_lag], [WheeledVehicle::set_powertrain_lag]),
/// and the revolute-spherical link of a Pitman arm takes the compiled row
/// ([CompiledQuirks::revolute_spherical_jacobian]). By default the torques are
/// those of the present inputs and the row is the derivative of its
/// constraint.
#[derive(Clone, Debug)]
pub struct WheeledVehiclePtrain {
    resources: Resources,
    pub data_path: String,
    pub vehicle_json: String,
    pub engine_json: String,
    pub transmission_json: String,
    /// `ChContactMethod` of the system. The unit has no contacts, so both agree.
    pub system_smc: bool,
    pub init_loc: Vec3,
    pub init_yaw: f64,
    /// Gravitational acceleration (m/s²).
    pub gravity: Vec3,
    /// Largest step of the `doStep` loop (s).
    pub step_size: f64,
    pub out_path: String,
    pub fps: f64,
    pub save_img: bool,
    /// Steering in [-1, 1], throttle, braking and clutch in [0, 1].
    pub driver: [f64; 4],
    /// Point, force and moment on each wheel.
    pub loads: [[Vec3; 3]; 4],
    /// The vehicle frame, then the wheels.
    pub frames: [FrameState; 5],
    pub compiled_quirks: bool,
    scene: Option<Box<Scene>>,
}

impl WheeledVehiclePtrain {
    /// The constructor defaults with the files under [RESOURCES].
    pub fn new(resources: Resources) -> Self {
        Self {
            resources,
            data_path: RESOURCES.into(),
            vehicle_json: format!("{RESOURCES}Vehicle.json"),
            engine_json: format!("{RESOURCES}EngineShafts.json"),
            transmission_json: format!("{RESOURCES}AutomaticTransmissionShafts.json"),
            system_smc: true,
            init_loc: Vec3::ZERO,
            init_yaw: 0.,
            gravity: Vec3::new(0., 0., -9.8),
            step_size: 1e-3,
            out_path: ".".into(),
            fps: 60.,
            save_img: false,
            driver: [0.; 4],
            loads: [[Vec3::ZERO; 3]; 4],
            frames: [FrameState::START; 5],
            compiled_quirks: false,
            scene: None,
        }
    }

    /// The vehicle and its systems after the initialization.
    pub fn vehicle(&self) -> Option<(&System, &Train, &WheeledVehicle)> {
        let s = self.scene.as_ref()?;
        Some((&s.world, &s.train, &s.car))
    }

    /// The settings of the Barzilai-Borwein solver of the vehicle system;
    /// false, with the settings unchanged, before the initialization or for
    /// settings that the system refuses.
    pub fn set_bb_contact_settings(&mut self, settings: BbContactSettings) -> bool {
        self.scene
            .as_mut()
            .is_some_and(|s| s.world.set_bb_contact_settings(settings))
    }

    /// `CreateVehicle` and `ConfigureSystem`.
    fn create(&self) -> Option<Scene> {
        let r = &self.resources;
        let spec = VehicleSpec::from_json(r.text(&self.vehicle_json)?, &r.parts())?;
        let engine = r.text(&self.engine_json)?;
        let transmission = r.text(&self.transmission_json)?;
        let shafts = ShaftPowertrainSpec::from_json(engine, transmission);
        let mut world = System::new(self.gravity);
        world.joint_solver = Solver::ChronoBb;
        let settings = BbContactSettings {
            max_iterations: ITERATIONS,
            ..Default::default()
        };
        if !world.set_bb_contact_settings(settings)
            || !world.set_max_penetration_recovery_speed(Some(RECOVERY))
        {
            return None;
        }
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let frame = Frame::new(
            self.init_loc + Vec3::new(0., 0., RIDE),
            Quat::from_axis_angle(Vec3::Z, self.init_yaw),
        );
        let systems = (&mut world, &mut train, &mut links);
        let mut car = WheeledVehicle::install(&spec, shafts.as_ref(), systems, frame, 0.)?;
        if shafts.is_none() {
            let simple = ConfiguredPowertrain::from_json(engine, transmission)?;
            car.initialize_simple_powertrain(simple)?;
        }
        if self.compiled_quirks {
            car.set_brake_lag(&mut world, true)?;
            car.set_powertrain_lag(true);
            world.set_compiled_quirks(CompiledQuirks {
                revolute_spherical_jacobian: true,
                ..CompiledQuirks::default()
            });
        }
        let ([fl, fr], [rl, rr]) = (car.car.front.spindles(), car.car.rear.spindles());
        let mut spindles = [(fl, 0), (fr, 0), (rl, 0), (rr, 0)];
        for (id, slot) in &mut spindles {
            *slot = world.body_mut(*id)?.add_accumulator()?;
        }
        Some(Scene {
            world,
            train,
            links,
            car,
            spindles,
        })
    }

    /// `SynchronizeVehicle`: the driver inputs, then the wheel loads in place
    /// of the tire forces (`ChWheel::Synchronize`).
    fn synchronize_vehicle(&self, s: &mut Scene) -> Option<()> {
        let mut commands = DriverCommands::default();
        let [steering, throttle, braking, clutch] = self.driver;
        (commands.set_steering(steering)
            && commands.set_throttle(throttle)
            && commands.set_braking(braking)
            && commands.set_clutch(clutch))
        .then_some(())?;
        s.car.synchronize(&mut s.world, &mut s.train, &commands)?;
        for (&(id, slot), [point, force, moment]) in s.spindles.iter().zip(&self.loads) {
            let body = s.world.body_mut(id)?;
            (body.empty_accumulator(slot)
                && body.accumulate_force(slot, *force, *point, false)
                && body.accumulate_torque(slot, *moment, false))
            .then_some(())?;
        }
        Some(())
    }
}

/// One vector variable of a frame or load, with the index of its component.
enum Slot {
    Vector(Vec3, usize),
    Rotation(Quat, usize),
}

fn component(rest: &str, names: &[&str]) -> Option<usize> {
    names.iter().position(|c| *c == rest)
}

const XYZ: [&str; 3] = ["x", "y", "z"];
const QUAT: [&str; 4] = ["e0", "e1", "e2", "e3"];

impl WheeledVehiclePtrain {
    /// A vector or quaternion component of `init_loc`, `g_acc`, `ref_frame`
    /// or `wheel_*`.
    fn slot(&self, name: &str) -> Option<Slot> {
        let (path, c) = name.rsplit_once('.')?;
        let xyz = |v: Vec3| component(c, &XYZ).map(|i| Slot::Vector(v, i));
        let quat = |q: Quat| component(c, &QUAT).map(|i| Slot::Rotation(q, i));
        match path {
            "init_loc" => return xyz(self.init_loc),
            "g_acc" => return xyz(self.gravity),
            _ => {}
        }
        let (owner, field) = path.split_once('.')?;
        if owner == "ref_frame" {
            let f = &self.frames[0];
            return match field {
                "pos" => xyz(f.pos),
                "rot" => quat(f.rot),
                "pos_dt" => xyz(f.velocity),
                "rot_dt" => {
                    quat(QuaternionRate::from_parent(f.rot, f.angular_velocity, Vec3::ZERO)?.dt())
                }
                _ => None,
            };
        }
        let i = component(owner.strip_prefix("wheel_")?, &WHEELS)?;
        let f = &self.frames[i + 1];
        match field {
            "point" => xyz(self.loads[i][0]),
            "force" => xyz(self.loads[i][1]),
            "moment" => xyz(self.loads[i][2]),
            "pos" => xyz(f.pos),
            "rot" => quat(f.rot),
            "lin_vel" => xyz(f.velocity),
            "ang_vel" => xyz(f.angular_velocity),
            _ => None,
        }
    }

    /// The settable vector of a variable: `init_loc`, `g_acc` or a wheel load.
    fn input(&mut self, name: &str) -> Option<&mut f64> {
        let (path, c) = name.rsplit_once('.')?;
        let vector = match path {
            "init_loc" => &mut self.init_loc,
            "g_acc" => &mut self.gravity,
            _ => {
                let (owner, field) = path.split_once('.')?;
                let i = component(owner.strip_prefix("wheel_")?, &WHEELS)?;
                &mut self.loads[i][component(field, &["point", "force", "moment"])?]
            }
        };
        match c {
            "x" => Some(&mut vector.x),
            "y" => Some(&mut vector.y),
            "z" => Some(&mut vector.z),
            _ => None,
        }
    }
}

const DRIVER: [&str; 4] = ["steering", "throttle", "braking", "clutch"];

impl Model for WheeledVehiclePtrain {
    fn table(&self) -> Result<Exporter, String> {
        vehicle_units::wheeled_vehicle_ptrain()
    }

    fn get(&self, name: &str) -> Option<Value> {
        let text = |t: &str| Some(Value::Text(t.into()));
        let real = |x: f64| Some(Value::Real(x));
        match name {
            "data_path" => return text(&self.data_path),
            "vehicle_JSON" => return text(&self.vehicle_json),
            "engine_JSON" => return text(&self.engine_json),
            "transmission_JSON" => return text(&self.transmission_json),
            "out_path" => return text(&self.out_path),
            "system_SMC" => return Some(Value::Boolean(self.system_smc)),
            "save_img" => return Some(Value::Boolean(self.save_img)),
            "init_yaw" => return real(self.init_yaw),
            "step_size" => return real(self.step_size),
            "fps" => return real(self.fps),
            _ => {}
        }
        if let Some(i) = component(name, &DRIVER) {
            return real(self.driver[i]);
        }
        real(match self.slot(name)? {
            Slot::Vector(v, i) => [v.x, v.y, v.z][i],
            Slot::Rotation(q, i) => [q.w, q.x, q.y, q.z][i],
        })
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        match (name, value) {
            ("system_SMC", Value::Boolean(b)) => self.system_smc = b,
            ("save_img", Value::Boolean(b)) => self.save_img = b,
            (name, Value::Text(t)) if t.len() <= 4096 => {
                *match name {
                    "data_path" => &mut self.data_path,
                    "vehicle_JSON" => &mut self.vehicle_json,
                    "engine_JSON" => &mut self.engine_json,
                    "transmission_JSON" => &mut self.transmission_json,
                    "out_path" => &mut self.out_path,
                    _ => return None,
                } = t;
            }
            (name, Value::Real(x)) if x.is_finite() => match name {
                "init_yaw" => self.init_yaw = x,
                "step_size" if x > 0. => self.step_size = x,
                "fps" if x > 0. => self.fps = x,
                _ => match component(name, &DRIVER) {
                    Some(0) if x.abs() <= 1. => self.driver[0] = x,
                    Some(i) if i > 0 && (0. ..=1.).contains(&x) => self.driver[i] = x,
                    Some(_) => return None,
                    None => *self.input(name)? = x,
                },
            },
            _ => return None,
        }
        Some(())
    }

    /// `exitInitializationModeIMPL`: the vehicle, its system and the vehicle
    /// frame. The wheel states stay zero until the first step.
    fn initialize(&mut self) -> Option<()> {
        let scene = self.create()?;
        self.frames[0] = vehicle_frame(&scene)?;
        self.scene = Some(Box::new(scene));
        Some(())
    }

    /// The step synchronizes the vehicle, so that a refused step leaves it.
    fn synchronize(&mut self, _time: f64) {}

    /// `CalculateVehicleOutputs`.
    fn outputs(&mut self) {
        let Some(s) = &self.scene else { return };
        for (frame, (id, _)) in self.frames[1..].iter_mut().zip(s.spindles) {
            if let Some(b) = s.world.body(id) {
                *frame = FrameState {
                    pos: b.position,
                    rot: b.orientation,
                    velocity: b.velocity,
                    angular_velocity: b.angular_velocity,
                };
            }
        }
        if let Some(f) = vehicle_frame(s) {
            self.frames[0] = f;
        }
    }

    fn advance(&mut self, time: &mut f64, current: f64, interval: f64) -> Option<()> {
        let mut s = self.scene.clone()?;
        self.synchronize_vehicle(&mut s)?;
        let span = (time, current, interval, self.step_size);
        steps_of_interval(
            &mut *s,
            |s: &mut Scene| Some(&mut s.train),
            span,
            |s, h| {
                let systems = (&mut s.world, &mut s.train, &mut s.links);
                s.car.advance(systems.0, systems.1, systems.2, h).ok()
            },
        )?;
        self.scene = Some(s);
        Some(())
    }
}

fn vehicle_frame(s: &Scene) -> Option<FrameState> {
    let f = s.car.ref_frame(&s.world)?;
    Some(FrameState {
        pos: f.frame.position,
        rot: f.frame.rotation,
        velocity: f.velocity,
        angular_velocity: f.angular_velocity,
    })
}
