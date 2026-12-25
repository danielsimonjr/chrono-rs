//! `FMU_Powertrain` (`src/chrono_vehicle/fmi/cosim/fmu2_powertrain`): an engine
//! and a transmission on a fixed chassis. The throttle, the clutch and the
//! speed of the drive shaft are inputs; the torque on the drive shaft and the
//! reactions of the engine and of the transmission on the chassis are outputs.
use super::{
    driver::RESOURCES,
    units::{fixed_steps, Model},
    vehicle_units,
};
use crate::{
    coupled::Couplings,
    fmi3::{Exporter, Value},
    math::Vec3,
    physics::{Body, System},
    powertrain::{
        ConfiguredPowertrain, DriveMode, PowertrainQueries, ShaftPowertrainAssembly,
        ShaftPowertrainSpec, ShaftTorques,
    },
    shaft::checkpoint::Train,
};
use std::collections::BTreeMap;

/// Largest number of resource files of one unit.
pub const MAX_FILES: usize = 64;
/// Largest total size of the names and texts of the resource files (bytes).
pub const MAX_FILES_TEXT: usize = 1 << 20;

/// The resource files of a unit: file names under [RESOURCES] with their text.
#[derive(Clone, Debug, Default)]
pub struct Resources(BTreeMap<String, String>);

impl Resources {
    /// At most [MAX_FILES] files with different names that are not empty and
    /// [MAX_FILES_TEXT] bytes in all.
    pub fn new(files: Vec<(String, String)>) -> Option<Self> {
        let count = files.len();
        let bytes: usize = files.iter().map(|(n, t)| n.len() + t.len()).sum();
        if count > MAX_FILES || bytes > MAX_FILES_TEXT || files.iter().any(|(n, _)| n.is_empty()) {
            return None;
        }
        let map: BTreeMap<_, _> = files.into_iter().collect();
        (map.len() == count).then_some(Self(map))
    }

    /// The text of a file given by its path under [RESOURCES] or its name.
    pub fn text(&self, path: &str) -> Option<&str> {
        let name = path.strip_prefix(RESOURCES).unwrap_or(path);
        self.0.get(name).map(String::as_str)
    }

    /// Every file by its name.
    pub fn parts(&self) -> BTreeMap<&str, &str> {
        self.0
            .iter()
            .map(|(n, t)| (n.as_str(), t.as_str()))
            .collect()
    }
}

/// The shaft templates in the system of the unit.
#[derive(Clone, Debug)]
struct Shafts {
    world: System,
    train: Train,
    links: Couplings,
    assembly: ShaftPowertrainAssembly,
    /// The engine and converter torques of the last Update of the system,
    /// which the next step applies.
    torques: Option<ShaftTorques>,
}

#[derive(Clone, Debug)]
enum Power {
    Shafts(Box<Shafts>),
    Simple(Box<ConfiguredPowertrain>),
}

impl Power {
    fn train(&mut self) -> Option<&mut Train> {
        match self {
            Self::Shafts(s) => Some(&mut s.train),
            Self::Simple(_) => None,
        }
    }
}

/// The steps of one `doStepIMPL` after a synchronization. A transmission
/// shifts in its `Synchronize`, which a unit calls once per communication
/// interval, while [crate::shaft::automatic::Automatic] shifts at the start of
/// a step: only the first step may shift.
pub(super) fn steps_of_interval<S>(
    scene: &mut S,
    train: fn(&mut S) -> Option<&mut Train>,
    (time, current, interval, step_size): (&mut f64, f64, f64, f64),
    mut step: impl FnMut(&mut S, f64) -> Option<()>,
) -> Option<()> {
    let modes: Vec<bool> = match train(scene) {
        Some(t) => t.transmissions.iter().map(|g| g.automatic).collect(),
        None => Vec::new(),
    };
    let set = |scene: &mut S, hold: bool| {
        if let Some(t) = train(scene) {
            for (gearbox, mode) in t.transmissions.iter_mut().zip(&modes) {
                gearbox.automatic = *mode && !hold;
            }
        }
    };
    fixed_steps(time, current, interval, step_size, |_, h| {
        step(scene, h)?;
        set(scene, true);
        Some(())
    })?;
    set(scene, false);
    Some(())
}

/// Co-simulation `FMU_Powertrain`.
///
/// `ChEngineShafts` and the shaft transmissions live in the ChSystem of the
/// unit, which the compiled `doStepIMPL` never steps: it calls only
/// `ChPowertrainAssembly::Advance`, which is empty for these templates
/// (`FMU_Powertrain.cpp:231`), so all three outputs stay zero whatever the
/// throttle. By default each step also steps that system over the same
/// interval, as the parameter `step_size` ("integration step size")
/// documents; `compiled_quirks` leaves it at rest. The simple templates
/// integrate nothing, and both settings agree.
#[derive(Clone, Debug)]
pub struct Powertrain {
    resources: Resources,
    pub engine_json: String,
    pub transmission_json: String,
    /// Largest step of the `doStep` loop (s).
    pub step_size: f64,
    pub out_path: String,
    /// Driver inputs, clamped to [0, 1] by the setter's refusal.
    pub throttle: f64,
    pub clutch: f64,
    /// Drive shaft speed (rad/s) from the vehicle.
    pub driveshaft_speed: f64,
    /// Drive shaft torque, engine and transmission reactions (N m).
    pub torques: [f64; 3],
    pub compiled_quirks: bool,
    power: Option<Power>,
}

impl Powertrain {
    /// The constructor defaults with the files under [RESOURCES].
    pub fn new(resources: Resources) -> Self {
        Self {
            resources,
            engine_json: format!("{RESOURCES}EngineShafts.json"),
            transmission_json: format!("{RESOURCES}AutomaticTransmissionShafts.json"),
            step_size: 1e-3,
            out_path: ".".into(),
            throttle: 0.,
            clutch: 0.,
            driveshaft_speed: 0.,
            torques: [0.; 3],
            compiled_quirks: false,
            power: None,
        }
    }

    /// The queries of the engine and the transmission (gear, motor speed and
    /// torques); None before the initialization.
    pub fn queries(&self) -> Option<PowertrainQueries> {
        match self.power.as_ref()? {
            Power::Shafts(s) => s.assembly.queries(&s.train, &s.links),
            Power::Simple(p) => Some(p.queries()),
        }
    }

    /// `SynchronizePowertrain`: the driver inputs and the drive shaft speed.
    fn synchronize_powertrain(&self, power: &mut Power) -> Option<()> {
        match power {
            Power::Shafts(s) => s.assembly.synchronize(
                &mut s.train,
                self.throttle,
                self.clutch,
                None,
                self.driveshaft_speed,
            ),
            Power::Simple(p) => p
                .synchronize(self.driveshaft_speed, self.throttle, DriveMode::Forward)
                .map(|_| ()),
        }
    }

    /// One step of the assembly and, unless `compiled_quirks`, of its system.
    fn step(&self, power: &mut Power, h: f64) -> Option<()> {
        match power {
            Power::Simple(p) => p.advance(h),
            Power::Shafts(_) if self.compiled_quirks => Some(()),
            Power::Shafts(s) => {
                let Shafts {
                    world,
                    train,
                    links,
                    assembly,
                    torques,
                } = &mut **s;
                let applied = match torques {
                    Some(t) => *t,
                    None => assembly.element_torques(train)?,
                };
                assembly.advance(world, train, links, h, applied).ok()?;
                *torques = assembly.element_torques(train);
                Some(())
            }
        }
    }
}

impl Model for Powertrain {
    fn table(&self) -> Result<Exporter, String> {
        vehicle_units::powertrain()
    }

    fn get(&self, name: &str) -> Option<Value> {
        let r = |x: f64| Some(Value::Real(x));
        match name {
            "engine_JSON" => Some(Value::Text(self.engine_json.clone())),
            "transmission_JSON" => Some(Value::Text(self.transmission_json.clone())),
            "out_path" => Some(Value::Text(self.out_path.clone())),
            "step_size" => r(self.step_size),
            "throttle" => r(self.throttle),
            "clutch" => r(self.clutch),
            "driveshaft_speed" => r(self.driveshaft_speed),
            "driveshaft_torque" => r(self.torques[0]),
            "engine_reaction" => r(self.torques[1]),
            "transmission_reaction" => r(self.torques[2]),
            _ => None,
        }
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        match (name, value) {
            ("engine_JSON", Value::Text(t)) if t.len() <= 4096 => self.engine_json = t,
            ("transmission_JSON", Value::Text(t)) if t.len() <= 4096 => self.transmission_json = t,
            ("out_path", Value::Text(t)) if t.len() <= 4096 => self.out_path = t,
            ("step_size", Value::Real(x)) if x.is_finite() && x > 0. => self.step_size = x,
            ("throttle", Value::Real(x)) if (0. ..=1.).contains(&x) => self.throttle = x,
            ("clutch", Value::Real(x)) if (0. ..=1.).contains(&x) => self.clutch = x,
            ("driveshaft_speed", Value::Real(x)) if x.is_finite() => self.driveshaft_speed = x,
            _ => return None,
        }
        Some(())
    }

    /// `CreatePowertrain`: the engine and the transmission of the two files
    /// on a fixed placeholder chassis. A shaft engine takes a shaft
    /// transmission and a simple engine a simple transmission.
    fn initialize(&mut self) -> Option<()> {
        let engine = self.resources.text(&self.engine_json)?;
        let transmission = self.resources.text(&self.transmission_json)?;
        self.power = Some(match ShaftPowertrainSpec::from_json(engine, transmission) {
            Some(spec) => {
                let mut world = System::new(Vec3::ZERO);
                let mut chassis = Body::new(1., Vec3::ZERO).ok()?;
                chassis.fixed = true;
                let chassis = world.add_body(chassis);
                let (mut train, mut links) = (Train::default(), Couplings::default());
                let assembly = spec.install_assembly(&world, &mut train, &mut links, chassis)?;
                Power::Shafts(Box::new(Shafts {
                    world,
                    train,
                    links,
                    assembly,
                    torques: None,
                }))
            }
            None => Power::Simple(Box::new(ConfiguredPowertrain::from_json(
                engine,
                transmission,
            )?)),
        });
        Some(())
    }

    /// The step synchronizes the assembly, so that a refused step leaves it.
    fn synchronize(&mut self, _time: f64) {}

    /// `CalculatePowertrainOutputs`.
    fn outputs(&mut self) {
        if let Some(q) = self.queries() {
            self.torques = [
                q.driveshaft_torque,
                q.engine_reaction_torque,
                q.transmission_reaction_torque,
            ];
        }
    }

    fn advance(&mut self, time: &mut f64, current: f64, interval: f64) -> Option<()> {
        let mut power = self.power.clone()?;
        self.synchronize_powertrain(&mut power)?;
        let span = (time, current, interval, self.step_size);
        steps_of_interval(&mut power, Power::train, span, |p, h| self.step(p, h))?;
        self.power = Some(power);
        Some(())
    }
}
