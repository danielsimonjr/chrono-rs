//! Vehicle classes of chrono_models with two axles whose constructor arguments choose the parts: the description of the
//! choice ([CarSpec]), its installation ([Car]) and what the classes print and answer about an installed vehicle.
//! [super::feda::FedaVehicle] and [super::generic::GenericVehicle] make the descriptions.
use super::BrakeType;
use crate::{
    axle::{ForceTsda, NamedViolation, TsdaQuery},
    chassis::Chassis,
    coupled::Couplings,
    driveline::ShaftDriveline,
    geometry::CollisionMesh,
    json::Value,
    math::{Frame, Vec3},
    physics::System,
    powertrain::{ConfiguredPowertrain, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    steering::Subsystem,
    wheel::{FialaTire, HandlingModel, RigidTire, Side, TMeasyModel},
    wheeled::{
        Axle, ShaftVehicleSpec, SimpleDrive, SimpleVehicleSpec, Steering, SteeringSpec,
        SuspensionSpec, VehicleAssembly, VehicleDefinition, VehicleSpec, WheelBrake,
        WheeledVehicle,
    },
};
use std::collections::BTreeMap;

/// A vehicle class with chosen parts: a WheeledVehicle description and the descriptions that its `Input File` keys name.
#[derive(Clone, Debug)]
pub struct CarSpec {
    manifest: String,
    files: BTreeMap<String, String>,
    definition: Definition,
    fixed: bool,
    compiled_quirks: bool,
}

#[derive(Clone, Debug)]
enum Definition {
    Shaft(Box<ShaftVehicleSpec>),
    Simple(Box<SimpleVehicleSpec>),
}

// Reads one field that both definitions have.
macro_rules! field {
    ($spec:expr, $name:ident) => {
        match &$spec.definition {
            Definition::Shaft(d) => &d.$name,
            Definition::Simple(d) => &d.$name,
        }
    };
}

/// The driveline of an installed [Car].
#[derive(Clone, Debug, PartialEq)]
pub enum CarLine {
    Shaft(ShaftDriveline),
    /// Apply its torque with [SimpleDrive::apply].
    Simple(SimpleDrive),
}

/// An installed two-axle vehicle: the IDs of its parts. Pairs are left, then right; the four wheels and brakes go from
/// front left to rear right.
#[derive(Clone, Debug)]
pub struct Car {
    pub chassis: Chassis,
    pub steering: Steering,
    pub axles: [Axle; 2],
    pub wheels: [usize; 4],
    pub brakes: [WheelBrake; 4],
    pub line: CarLine,
    /// `GetDrivenAxleIndexes` of the driveline.
    pub driven: Vec<usize>,
    /// `GetWheelbase` in m.
    pub wheelbase: f64,
    /// `GetMinTurningRadius` in m.
    pub turning_radius: f64,
    /// `GetMaxSteeringAngle` in rad.
    pub steering_angle: f64,
    steering_spec: SteeringSpec,
}

/// The part of a [Car] whose joints a violation belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogSection {
    /// The suspension of `axle` on `side` (0 left, 1 right).
    Suspension {
        axle: usize,
        side: usize,
    },
    Steering,
}

/// What `DebugLog` of the vehicle classes prints.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CarLog {
    /// `OUT_SPRINGS` and `OUT_SHOCKS`: `ReportSuspensionForce` of each axle and side.
    pub forces: Vec<(usize, usize, ForceTsda)>,
    /// `OUT_CONSTRAINTS`: `ChWheeledVehicle::LogConstraintViolations`, the suspension joints of each axle and side,
    /// then those of the steering.
    pub constraints: Vec<(LogSection, NamedViolation)>,
}

pub(super) fn compile_suspensions<D, B>(definition: &mut VehicleDefinition<D, B>) {
    for axle in &mut definition.axles {
        axle.suspension = axle.suspension.clone().with_compiled_quirks();
    }
}

impl CarSpec {
    // Reads the description. None when a part does not fit or, as ConstructSuspension throws, when the front
    // suspension is not steerable.
    pub(super) fn new(
        manifest: String,
        files: BTreeMap<String, String>,
        fixed: bool,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let parts = files
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        let mut definition = match ShaftVehicleSpec::from_json(&manifest, &parts) {
            Some(d) => Definition::Shaft(Box::new(d)),
            None => Definition::Simple(Box::new(SimpleVehicleSpec::from_json(&manifest, &parts)?)),
        };
        if compiled_quirks {
            match &mut definition {
                Definition::Shaft(d) => compile_suspensions(d),
                Definition::Simple(d) => compile_suspensions(d),
            }
        }
        let spec = Self {
            manifest,
            files,
            definition,
            fixed,
            compiled_quirks,
        };
        spec.suspension(0)?.steerable().then_some(spec)
    }

    /// The WheeledVehicle description, for the readers of [crate::wheeled] with [Self::files].
    pub fn manifest(&self) -> &str {
        &self.manifest
    }

    /// The descriptions of the parts by class name.
    pub fn files(&self) -> &BTreeMap<String, String> {
        &self.files
    }

    /// Whether the chassis is fixed to the ground.
    pub fn is_fixed(&self) -> bool {
        self.fixed
    }

    /// `GetNumberAxles`.
    pub fn axle_count(&self) -> usize {
        field!(self, axles).len()
    }

    /// `GetWheelbase` in m.
    pub fn wheelbase(&self) -> f64 {
        *field!(self, wheelbase)
    }

    /// `GetMinTurningRadius` in m.
    pub fn min_turning_radius(&self) -> f64 {
        *field!(self, turning_radius)
    }

    /// `GetMaxSteeringAngle` in rad. None for a description without the angle.
    pub fn max_steering_angle(&self) -> Option<f64> {
        *field!(self, steering_angle)
    }

    /// The suspension of the front (0) or rear (1) axle.
    pub fn suspension(&self, axle: usize) -> Option<&SuspensionSpec> {
        match &self.definition {
            Definition::Shaft(d) => d.axles.get(axle).map(|a| &a.suspension),
            Definition::Simple(d) => d.axles.get(axle).map(|a| &a.suspension),
        }
    }

    // Speeds whose square is finite, and none for a fixed chassis.
    fn start_speeds(&self, speed: f64, spin: [f64; 4]) -> Option<()> {
        let squares = spin.iter().fold(speed * speed, |s, x| s + x * x);
        (squares.is_finite() && !(self.fixed && speed != 0.)).then_some(())
    }

    /// `Initialize`: the vehicle with its reference frame at `frame`, the forward speed `speed` (m/s) and the angular
    /// velocities `spin` (rad/s) of the wheels from front left to rear right (`SetInitWheelAngVel`). A fixed chassis
    /// takes no speed. Every part starts with the motion of the chassis. The compiled `Initialize` gives the speed to the
    /// chassis body only (ChChassis.cpp:160), so that the joints start with a jump in speed; `compiled_quirks` of the
    /// vehicle gives that start, where the shafts of a driveline on one axle are also at rest and the driveshafts of one
    /// on two axles turn against the sense that their gears impose (ChShaftsDriveline4WD.cpp:192-201). None, with the three
    /// systems unchanged, for invalid values or parts that do not fit.
    pub fn install(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<Car> {
        self.start_speeds(speed, spin)?;
        let angle = self.max_steering_angle()?;
        let first = world.bodies().len();
        let car = match &self.definition {
            Definition::Shaft(d) => {
                let car = d.install(world, train, couplings, frame, speed, spin)?;
                Car::new(car, d, CarLine::Shaft, angle)
            }
            Definition::Simple(d) => {
                let car = d.install(world, train, couplings, frame, speed, spin)?;
                Car::new(car, d, CarLine::Simple, angle)
            }
        };
        if self.fixed {
            world.body_mut(car.chassis.body)?.fixed = true;
        }
        if self.compiled_quirks {
            for id in (first..world.bodies().len()).filter(|id| *id != car.chassis.body) {
                world.body_mut(id)?.velocity = Vec3::ZERO;
            }
            if let CarLine::Shaft(line) = &car.line {
                let one_axle = line.branches.len() == 1;
                if one_axle {
                    // ChShaftsDriveline2WD sets no speed.
                    for &id in &line.carriers {
                        train.shafts[id].speed = 0.;
                    }
                }
                // ChShaftsDriveline4WD.cpp:192-201 divides by the gear ratios, but its gears (lines 119 and 155) have
                // the negative ratios: the three driveshafts start against the sense that the gears impose.
                let drive = (!one_axle).then_some(&line.drive);
                for &id in line.branches.iter().chain(drive) {
                    let shaft = &mut train.shafts[id];
                    shaft.speed = if one_axle { 0. } else { -shaft.speed };
                }
            }
        }
        Some(car)
    }

    /// `Initialize`, then `InitializePowertrain` with the engine and transmission descriptions: the vehicle that
    /// [WheeledVehicle] steps, started as [WheeledVehicle::install_spinning] starts it. It takes a shaft driveline with
    /// simple brakes, and the powertrains of [WheeledVehicle]: the engine and transmission may use
    /// different representations, including all Generic combinations. None, with the three systems unchanged, for any other parts.
    pub fn install_powered(
        &self,
        [engine, transmission]: [&str; 2],
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<WheeledVehicle> {
        self.start_speeds(speed, spin)?;
        let parts = self
            .files
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        let mut spec = VehicleSpec::from_json(&self.manifest, &parts)?;
        if self.compiled_quirks {
            compile_suspensions(&mut spec);
        }
        let shafts = ShaftPowertrainSpec::from_json(engine, transmission);
        let simple = match shafts {
            Some(_) => None,
            None => ConfiguredPowertrain::from_json(engine, transmission),
        };
        let (mut scene, mut line, mut links) = (world.clone(), train.clone(), couplings.clone());
        let mut car = WheeledVehicle::install_spinning(
            &spec,
            shafts.as_ref(),
            (&mut scene, &mut line, &mut links),
            frame,
            speed,
            spin,
            self.compiled_quirks,
        )?;
        if let Some(power) = simple {
            car.initialize_simple_powertrain(power)?;
        } else if shafts.is_none() {
            car.initialize_mixed(engine, transmission, &mut line, &mut links)?;
        }
        if self.fixed {
            scene.body_mut(car.car.chassis.body)?.fixed = true;
        }
        (*world, *train, *couplings) = (scene, line, links);
        Some(car)
    }
}

impl Car {
    fn new<L, D, B>(
        car: VehicleAssembly<L, WheelBrake>,
        spec: &VehicleDefinition<D, B>,
        line: impl FnOnce(L) -> CarLine,
        steering_angle: f64,
    ) -> Self {
        Self {
            chassis: car.chassis,
            steering: car.steering,
            axles: [car.front, car.rear],
            wheels: car.wheels,
            brakes: car.brakes,
            line: line(car.line),
            driven: car.driven,
            wheelbase: car.wheelbase,
            turning_radius: spec.turning_radius,
            steering_angle,
            steering_spec: spec.steering.clone(),
        }
    }

    /// `GetSpringForce`, `GetSpringLength` and `GetSpringDeformation` of `axle` and `side` (0 left, 1 right). None out
    /// of range or for an axle without a spring.
    pub fn spring_query(&self, world: &System, axle: usize, side: usize) -> Option<TsdaQuery> {
        self.axles.get(axle)?.spring_query(world, side)
    }

    /// `GetShockForce`, `GetShockLength` and `GetShockVelocity`, as [Self::spring_query].
    pub fn shock_query(&self, world: &System, axle: usize, side: usize) -> Option<TsdaQuery> {
        self.axles.get(axle)?.shock_query(world, side)
    }

    /// `DebugLog` at the current state of `world`. None for a world without the parts of the vehicle.
    pub fn debug_log(&self, world: &System) -> Option<CarLog> {
        let mut log = CarLog::default();
        for (i, axle) in self.axles.iter().enumerate() {
            for side in 0..2 {
                let forces = axle.report_suspension_force(world, side)?;
                log.forces.extend(forces.into_iter().map(|f| (i, side, f)));
                let section = LogSection::Suspension { axle: i, side };
                let joints = axle.constraint_violations(world, side)?;
                log.constraints
                    .extend(joints.into_iter().map(|v| (section, v)));
            }
        }
        let steering = match (&self.steering_spec, &self.steering) {
            (SteeringSpec::Rack(s), Steering::Rack(a)) => Subsystem::Rack(s, a),
            (SteeringSpec::Pitman(s), Steering::Pitman(a)) => Subsystem::Pitman(s, a),
            (SteeringSpec::Rotary(s), Steering::Rotary(a)) => Subsystem::Rotary(s, a),
            _ => return None,
        };
        let joints = steering.constraint_violations(world)?;
        log.constraints
            .extend(joints.into_iter().map(|v| (LogSection::Steering, v)));
        Some(log)
    }
}

/// `CreateAndInitializeTires`: fit the tire of the description `tire` on the bare rims `wheels`, left before right of
/// every axle from the front, with the one-step force lag of `ChWheel::Synchronize` for the force element tires. `mesh` returns the text of
/// the Wavefront file that a rigid tire with a contact mesh names, by its path in `data/vehicle`. None, with the world
/// unchanged, for a description that no tire model of [System] reads, a missing mesh, or a wheel that has a tire.
pub fn fit_tires(
    world: &mut System,
    wheels: &[usize],
    tire: &str,
    mesh: impl FnOnce(&str) -> Option<String>,
) -> Option<()> {
    let mut scene = world.clone();
    // ReadFileJSON (ChUtilsJSON.cpp:43) skips comments.
    let template = Value::parse_with_comments(tire)?;
    let tire = &template.to_text();
    match template.get("Template")?.as_str()? {
        "RigidTire" => {
            let (model, shape): (RigidTire, Option<CollisionMesh>) =
                RigidTire::from_json(tire, mesh)?;
            for &id in wheels {
                scene.fit_rigid(id, model.clone(), shape.clone())?;
            }
        }
        "FialaTire" => {
            let model = FialaTire::from_json(tire)?;
            for &id in wheels {
                scene.fit_fiala(id, model.clone())?;
            }
        }
        "TMeasyTire" => {
            let model = TMeasyModel::from_json(tire)?;
            for &id in wheels {
                scene.fit_tmeasy(id, model.clone())?;
            }
        }
        _ => {
            let model = HandlingModel::from_json_with(tire, false, |file| {
                super::tir(file).map(str::to_owned)
            })?;
            for (i, &id) in wheels.iter().enumerate() {
                let side = [Side::Left, Side::Right][i % 2];
                scene.fit_handling(id, model.clone(), side)?;
            }
        }
    }
    for &id in wheels {
        scene.set_tire_force_lag(id, true);
    }
    *world = scene;
    Some(())
}

// The brake class that a vehicle class of `prefix` builds.
pub(super) fn brake_class(prefix: &str, brake: BrakeType) -> String {
    let kind = match brake {
        BrakeType::Shafts => "Shafts",
        BrakeType::Simple => "Simple",
    };
    format!("{prefix}_Brake{kind}")
}
