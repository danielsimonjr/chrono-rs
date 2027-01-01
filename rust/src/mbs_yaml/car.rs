//! `ChParserVehicleYAML`: the vehicle of a VEHICLE file with its powertrain, tires and terrain.
//!
//! [VehicleParser] builds the wheeled or tracked vehicle of a [VehicleDescription] from the texts of its JSON files in the
//! system that the solver file describes, and steps it as the loop of `demo_YAML_vehicle.cpp` does: `Synchronize` of the
//! vehicle, then `Advance` and one step of the system.
//!
//! The crate reads no file: the caller gives the vehicle, engine, transmission, tire and terrain files by the names that the
//! description holds, and the files that these name by the names in them (relative to `data/vehicle`, as
//! `GetVehicleDataFile`). As for [TrackedDrive], the caller gives the contacts of a tracked vehicle to
//! [crate::physics::System::set_custom_contacts]; the tires of a wheeled vehicle meet the terrain themselves.
use super::build::{refuse, BuildError, Model, Part};
use super::parser::ParserYaml;
use super::utils::VisualizationType;
use super::vehicle::{VehicleDescription, VehicleKind};
use crate::coupled::Couplings;
use crate::driveline::track::{TrackAssemblyDescription, TrackedVehicleDescription};
use crate::driveline::SimpleDriveline;
use crate::geometry::CollisionMesh;
use crate::joints::Solver;
use crate::kinematics::MovingFrame;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{BbContactSettings, CompiledQuirks, System};
use crate::powertrain::{ConfiguredPowertrain, Mixed, PowertrainQueries, ShaftPowertrainSpec};
use crate::shaft::checkpoint::Train;
use crate::surface::ConnectedAsset;
use crate::terrain::Terrain;
use crate::vehicle_core::DriverCommands;
use crate::vehicle_models::cars::fit_tires;
use crate::vehicle_models::tracked_model::{TrackedParts, TrackedPlacement};
use crate::vehicle_models::tracked_sync::TrackedDrive;
use crate::wheel::Side;
use crate::wheeled::{
    AxleSpec, LinePart, ModelVehicleSpec, MultiAxleSpec, SimpleAxlesSpec, SimpleVehicleSpec,
    VehicleSpec, WheeledVehicle,
};
use std::collections::BTreeMap;

/// The height in m of the terrain of a file without `terrain_json`, which no tire reaches.
const NO_TERRAIN: f64 = -1e9;

/// Iterations of a step that the direct solver refuses.
const FALLBACK_ITERATIONS: usize = 4096;

/// `ChTire::m_stepsize` of a new tire in s (ChTire.cpp:40), which the parser keeps whatever the step of the solver file is.
const TIRE_STEP: f64 = 1e-3;

/// `GetVehicle`: the vehicle in the systems of its parser.
#[derive(Clone, Debug)]
pub enum ParsedVehicle {
    Wheeled(Box<WheeledVehicle>),
    Tracked(Box<TrackedDrive>),
}

/// The visualization type that `CreateVehicle` gives each group of parts. A group that the vehicle does not have is None.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VehicleVisuals {
    pub chassis: VisualizationType,
    pub trailer: Option<VisualizationType>,
    pub subchassis: Option<VisualizationType>,
    pub suspension: VisualizationType,
    pub steering: Option<VisualizationType>,
    pub wheel: Option<VisualizationType>,
    pub tire: Option<VisualizationType>,
    /// Sprockets, idlers, idler wheels, road wheels, rollers and shoes.
    pub track: Option<VisualizationType>,
}

/// The subsystems whose output `CreateVehicle` enables when the file asks for an output database.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VehicleOutputs {
    pub chassis: bool,
    /// Count of axles, all of them.
    pub axles: usize,
    pub steerings: usize,
    pub tracks: usize,
    pub driveline: bool,
}

/// What `CreateVehicle` adds to the system.
#[derive(Clone, Debug)]
pub struct CreatedVehicle {
    pub world: System,
    pub train: Train,
    pub links: Couplings,
    pub vehicle: ParsedVehicle,
    /// `GetTerrain`: None without a terrain file.
    pub terrain: Option<Terrain>,
    pub outputs: VehicleOutputs,
}

/// The state of the vehicle as `ChVehicle` and its powertrain report it.
#[derive(Clone, Copy, Debug)]
pub struct VehicleReport {
    /// Time of the system in s.
    pub time: f64,
    /// `GetPos` in m and `GetRot`: the reference frame of the chassis.
    pub frame: Frame,
    /// `GetSpeed` in m/s.
    pub speed: f64,
    /// `GetOutputTorque` of the powertrain in N·m.
    pub output_torque: f64,
    /// `GetMotorSpeed` of the engine in rad/s.
    pub motor_speed: f64,
    /// `GetOutputMotorshaftSpeed` of the transmission in rad/s.
    pub motorshaft_speed: f64,
    /// `GetCurrentGear`.
    pub gear: i32,
    /// `GetOutputDriveshaftSpeed` of the driveline in rad/s.
    pub driveshaft_speed: f64,
    /// `GetMass` in kg.
    pub mass: f64,
}

/// `ChParserVehicleYAML` after `LoadFile`.
pub struct VehicleParser {
    pub description: VehicleDescription,
    /// The system of the solver file and the base class.
    base: Model,
    created: Option<CreatedVehicle>,
}

/// The files of the caller by name.
type Files<'a> = BTreeMap<&'a str, &'a str>;

fn text<'a>(files: &Files<'a>, name: &str) -> Result<&'a str, BuildError> {
    match files.get(name) {
        Some(text) => Ok(text),
        None => refuse(Part::Input, name, "file not found"),
    }
}

/// The column count and the 16-bit gray levels, top row first, of an image in the plain PGM format (`P2`) with 8 or 16 bits:
/// what `STB::Gray` gives for the image file of a height map. An 8-bit level v is 257 v, as `stbi_load_16` widens it.
fn gray_levels(text: &str) -> Option<(usize, Vec<u16>)> {
    let lines = text.lines().map(|l| l.split('#').next().unwrap_or(""));
    let mut words = lines.flat_map(str::split_ascii_whitespace);
    if words.next()? != "P2" {
        return None;
    }
    let mut number = || words.next()?.parse::<usize>().ok();
    let (columns, rows) = (number()?, number()?);
    let widen = match number()? {
        255 => 257,
        65535 => 1,
        _ => return None,
    };
    // Each level takes two bytes of the text at least, except the last.
    let count = columns.checked_mul(rows);
    let count = count.filter(|&n| n <= text.len().div_ceil(2))?;
    let level = |word: &str| u16::try_from(word.parse::<u32>().ok()?.checked_mul(widen)?).ok();
    let levels: Vec<u16> = words.map(level).take(count + 1).collect::<Option<_>>()?;
    (levels.len() == count).then_some((columns, levels))
}

/// The vehicle of a manifest with two axles and the analytical driveline, as [WheeledVehicle::install_model] takes it. Both
/// suspensions of data/vehicle/Polaris/Polaris.json have the location x = 0, so that `ChWheeledVehicle::GetWheelbase`
/// is zero (WheeledVehicle.cpp:310) and `GetMaxSteeringAngle` too: the wheelbase here is the distance of the axles.
fn simple_vehicle(manifest: &str, files: &Files) -> Option<ModelVehicleSpec> {
    let spec = SimpleVehicleSpec::from_json(manifest, files)?;
    let mut wheelbase = spec.wheelbase;
    if wheelbase == 0. {
        let mut world = System::new(Vec3::ZERO);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let still = [0.; 4];
        let car = spec.install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            still,
        )?;
        let x = |axle: &crate::wheeled::Axle| Some(world.body(axle.spindles()[0])?.position.x);
        wheelbase = x(&car.front)? - x(&car.rear)?;
    }
    Some(ModelVehicleSpec {
        chassis: spec.chassis,
        steering: spec.steering,
        mount: spec.mount,
        axles: spec.axles.map(|a| AxleSpec {
            suspension: a.suspension,
            location: a.location,
            bar: a.bar,
            wheels: a.wheels,
            dual: a.dual,
            brakes: a.brakes.map(Some),
        }),
        line: LinePart::Analytical(SimpleDriveline::Simple(spec.line)),
        driven: spec.driven,
        tire: spec.tire,
        wheelbase,
        turning_radius: spec.turning_radius,
        steering_angle: spec.steering_angle,
    })
}

type Systems<'a> = (&'a mut System, &'a mut Train, &'a mut Couplings);

/// `WheeledVehicle(system, file)` and `Initialize`: the first reader that takes the manifest.
fn wheeled(
    manifest: &str,
    files: &Files,
    power: Option<&ShaftPowertrainSpec>,
    systems: Systems,
    frame: Frame,
    quirks: bool,
) -> Option<WheeledVehicle> {
    type Car = WheeledVehicle;
    let still = [0.; 4];
    if let Some(spec) = VehicleSpec::from_json(manifest, files) {
        return Car::install_spinning(&spec, power, systems, frame, 0., still, quirks);
    }
    let model = ModelVehicleSpec::from_json(manifest, files);
    if let Some(spec) = model.or_else(|| simple_vehicle(manifest, files)) {
        return Car::install_model(&spec, power, systems, frame, 0., still, quirks);
    }
    if let Some(spec) = MultiAxleSpec::from_json(manifest, files) {
        let still = vec![0.; 2 * spec.axles.len()];
        return Car::install_multi_axle(&spec, power, systems, frame, 0., &still, quirks);
    }
    let spec = SimpleAxlesSpec::from_json(manifest, files)?;
    let still = vec![0.; 2 * spec.axles.len()];
    Car::install_simple_axles(&spec, power, systems, frame, 0., &still, quirks)
}

impl VehicleParser {
    /// `ChParserVehicleYAML(file)` and `CreateSystem`. With `compiled_quirks` the vehicle repeats the compiled results where
    /// these differ from the documentation: the brakes, the powertrain and the steering act one step late
    /// ([WheeledVehicle::set_brake_lag] and its siblings, [TrackedDrive::set_lag]) and
    /// [TrackedDrive::install_along] has its quirks.
    pub fn new(description: VehicleDescription, compiled_quirks: bool) -> Result<Self, BuildError> {
        let mut base = Model::new(description.mbs.clone(), compiled_quirks)?;
        base.parser_mut().name.clone_from(&description.model.name);
        Ok(Self {
            description,
            base,
            created: None,
        })
    }

    /// The base class: the output settings.
    pub fn parser(&self) -> &ParserYaml {
        self.base.parser()
    }

    pub fn parser_mut(&mut self) -> &mut ParserYaml {
        self.base.parser_mut()
    }

    /// `HasModelData`: true, as a parser without the model file is refused when it is made.
    pub fn has_model_data(&self) -> bool {
        !self.description.model.vehicle_json.is_empty()
    }

    /// `GetTimestep` in s.
    pub fn timestep(&self) -> f64 {
        self.base.timestep()
    }

    /// `PrintOutputFileInfo`: the names of the output files, one for each vehicle subsystem; empty without output.
    pub fn print_output_file_info(&self) -> String {
        let stem = format!("{}_<subsystem>", self.description.model.name);
        let label = "Output files (one per vehicle subsystem): ";
        self.parser().print_output_file_name(label, &stem)
    }

    /// The solver of the file for joints and shafts.
    fn system(&self) -> Result<System, BuildError> {
        let mut world = self.base.system().clone();
        let iterations = self.base.max_iterations();
        if matches!(world.joint_solver, Solver::ChronoPsor | Solver::Apgd) {
            // The step of the shafts knows the linear solvers and ChSolverBB.
            return refuse(
                Part::Solver,
                "",
                "a vehicle needs a linear solver or BARZILAI_BORWEIN",
            );
        }
        if iterations.is_some()
            && !self
                .description
                .mbs
                .sim
                .solver
                .enable_diagonal_preconditioner
        {
            return refuse(
                Part::Solver,
                "enable_diagonal_preconditioner",
                "a vehicle needs the diagonal preconditioner",
            );
        }
        let settings = BbContactSettings {
            max_iterations: iterations.unwrap_or(FALLBACK_ITERATIONS),
            ..BbContactSettings::default()
        };
        if !world.set_bb_contact_settings(settings) {
            return refuse(Part::Solver, "max_iterations", "too many iterations");
        }
        world.set_compiled_quirks(CompiledQuirks {
            revolute_spherical_jacobian: self.base.compiled_quirks,
            ..world.compiled_quirks()
        });
        if !world.set_max_penetration_recovery_speed(Some(0.6)) {
            return refuse(Part::Solver, "", "the recovery speed was refused");
        }
        Ok(world)
    }

    /// `CreateVehicle`: build the vehicle, its powertrain, its tires and its terrain in a copy of the system of the file.
    /// `files` gives the text of each JSON and Wavefront file by its name, and each height map as a gray image in
    /// the plain PGM format. A new call replaces the vehicle, where the compiled class adds a second one to the system.
    /// Refused, with the parser unchanged, for a missing or invalid file and for a part that the port does not build.
    pub fn create_vehicle(
        &mut self,
        files: &BTreeMap<&str, &str>,
    ) -> Result<&CreatedVehicle, BuildError> {
        let m = &self.description.model;
        let quirks = self.base.compiled_quirks;
        let mut world = self.system()?;
        let (mut train, mut links) = (Train::default(), Couplings::default());
        if !(m.init_position.is_finite() && m.init_yaw.is_finite()) {
            return refuse(Part::Input, "initial_position", "not finite");
        }
        let frame = Frame::new(m.init_position, Quat::from_axis_angle(Vec3::Z, m.init_yaw));
        let manifest = text(files, &m.vehicle_json)?;
        let engine = text(files, &m.engine_json)?;
        let transmission = text(files, &m.transmission_json)?;
        let output = self.parser().output_enabled();
        let vehicle = match m.kind {
            VehicleKind::Wheeled => {
                let car = {
                    let shafts = ShaftPowertrainSpec::from_json(engine, transmission);
                    let systems = (&mut world, &mut train, &mut links);
                    let mut car = wheeled(manifest, files, shafts.as_ref(), systems, frame, quirks);
                    if let (None, Some(car)) = (&shafts, &mut car) {
                        let installed = if let Some(power) =
                            ConfiguredPowertrain::from_json(engine, transmission)
                        {
                            car.initialize_simple_powertrain(power)
                        } else {
                            // Mixed shaft/map components exchange the previous outputs at synchronization.
                            car.initialize_mixed(engine, transmission, &mut train, &mut links)
                        };
                        // The mixed shaft-transmission lag model requires a torque converter.
                        if installed.is_none()
                            || matches!(
                                car.mixed,
                                Some(Mixed::ShaftTransmission {
                                    converter: None,
                                    ..
                                })
                            )
                        {
                            let reason = "the engine and the transmission make no powertrain";
                            return refuse(Part::Input, &m.engine_json, reason);
                        }
                    }
                    let car = car.and_then(|mut car| {
                        car.set_brake_lag(&mut world, quirks)?;
                        car.set_powertrain_lag(quirks);
                        car.set_steering_lag(&mut world, quirks)?;
                        car.set_load_lag(quirks);
                        Some(car)
                    });
                    match car {
                        Some(car) => car,
                        None => {
                            let reason = "the wheeled vehicle cannot be built from its files";
                            return refuse(Part::Input, &m.vehicle_json, reason);
                        }
                    }
                };
                let name = m.tire_json.as_deref().unwrap_or_default();
                let tire = text(files, name)?;
                let wheels: Vec<usize> = car.wheels().chain(car.outer_wheels()).collect();
                let mesh = |file: &str| files.get(file).map(|t| (*t).to_owned());
                if fit_tires(&mut world, &wheels, tire, mesh).is_none() {
                    return refuse(Part::Input, name, "the tire does not fit the wheels");
                }
                for wheel in wheels {
                    world.set_tire_step(wheel, quirks.then_some(TIRE_STEP));
                }
                ParsedVehicle::Wheeled(Box::new(car))
            }
            VehicleKind::Tracked => {
                let made = self.tracked(
                    files,
                    manifest,
                    [engine, transmission],
                    frame,
                    (&mut world, &mut train, &mut links),
                )?;
                ParsedVehicle::Tracked(Box::new(made))
            }
        };
        // ChShaftsClutch decides at the start of a step with a linear solver.
        if self.base.max_iterations().is_none() {
            for id in 0..train.links.len() {
                train.set_linear_clutch(id, true);
            }
        }
        let terrain = match &m.terrain_json {
            None => None,
            Some(name) => {
                let asset = |file: &str| {
                    let text = files.get(file)?;
                    ConnectedAsset::read_obj(text, true, true, CollisionMesh::MAX_ELEMENTS).ok()
                };
                let terrain = Terrain::from_rigid_json(text(files, name)?, asset, |f| {
                    gray_levels(files.get(f)?)
                });
                let Some(mut terrain) = terrain else {
                    return refuse(Part::Input, name, "the rigid terrain cannot be built");
                };
                if world.smc().is_some() {
                    terrain.set_mesh_envelope(0.);
                }
                Some(terrain)
            }
        };
        *world.wheel_terrain_mut() = match &terrain {
            Some(terrain) => terrain.clone(),
            None => Terrain::flat(NO_TERRAIN, 0.).unwrap_or_default(),
        };
        let outputs = match &vehicle {
            _ if !output => VehicleOutputs::default(),
            ParsedVehicle::Wheeled(car) => VehicleOutputs {
                chassis: true,
                axles: car.axle_count(),
                steerings: car.steerings().count(),
                tracks: 0,
                driveline: true,
            },
            ParsedVehicle::Tracked(_) => VehicleOutputs {
                chassis: true,
                axles: 0,
                steerings: 0,
                tracks: 2,
                driveline: true,
            },
        };
        Ok(self.created.insert(CreatedVehicle {
            world,
            train,
            links,
            vehicle,
            terrain,
            outputs,
        }))
    }

    /// `TrackedVehicle(system, file)`, `Initialize` and `InitializePowertrain`.
    fn tracked(
        &self,
        files: &Files,
        manifest: &str,
        power: [&str; 2],
        frame: Frame,
        (world, train, links): Systems,
    ) -> Result<TrackedDrive, BuildError> {
        let m = &self.description.model;
        let quirks = self.base.compiled_quirks;
        let read = |name: &str| files.get(name).map(|t| (*t).to_owned());
        let parts = TrackedVehicleDescription::from_json(manifest).and_then(|d| d.load(read));
        let Some(parts) = parts else {
            let reason = "the tracked vehicle cannot be built from its files";
            return refuse(Part::Input, &m.vehicle_json, reason);
        };
        let materials = |side: usize| {
            let text = files.get(parts.description.tracks[side].as_str())?;
            TrackAssemblyDescription::from_json(text)?.contact_materials(read)
        };
        let materials = match world.smc() {
            Some(_) => materials(0).zip(materials(1)).map(<[_; 2]>::from),
            None => None,
        };
        let placement = TrackedPlacement {
            position: frame,
            materials,
            compiled_quirks: quirks,
            ..TrackedPlacement::default()
        };
        let classes = TrackedParts::of_files(&parts);
        let along = [Vec3::X, Vec3::Y];
        let systems = (&mut *world, train, links);
        let made =
            TrackedDrive::install_parts((classes, parts), placement, Some(power), along, systems);
        let mut car = match made {
            Ok(car) => car,
            Err(e) => return refuse(Part::Input, &m.vehicle_json, format!("{e:?}")),
        };
        if !car.set_lag(world, quirks) {
            return refuse(
                Part::Input,
                &m.vehicle_json,
                "the brakes do not match the system",
            );
        }
        let v = self.visuals();
        let track = v.track.unwrap_or(VisualizationType::None);
        let i = &mut car.installed;
        i.set_chassis_visualization_type(v.chassis);
        i.set_suspension_visualization_type(v.suspension);
        i.set_sprocket_visualization_type(track);
        i.set_idler_visualization_type(track);
        i.set_idler_wheel_visualization_type(track);
        i.set_road_wheel_visualization_type(track);
        i.set_roller_visualization_type(track);
        i.set_track_shoe_visualization_type(track);
        Ok(car)
    }

    /// The visualization types that `CreateVehicle` sets for the vehicle of the file.
    pub fn visuals(&self) -> VehicleVisuals {
        use VisualizationType::{Mesh, Primitives};
        let wheeled = self.description.model.kind == VehicleKind::Wheeled;
        let on_wheels = |v| wheeled.then_some(v);
        VehicleVisuals {
            chassis: Mesh,
            trailer: on_wheels(Mesh),
            subchassis: on_wheels(Primitives),
            suspension: Primitives,
            steering: on_wheels(Primitives),
            wheel: on_wheels(Mesh),
            tire: on_wheels(Mesh),
            track: (!wheeled).then_some(Primitives),
        }
    }

    /// The vehicle and its systems: None before [Self::create_vehicle].
    pub fn created(&self) -> Option<&CreatedVehicle> {
        self.created.as_ref()
    }

    pub fn created_mut(&mut self) -> Option<&mut CreatedVehicle> {
        self.created.as_mut()
    }

    /// `GetVehicle`.
    pub fn vehicle(&self) -> Option<&ParsedVehicle> {
        self.created().map(|c| &c.vehicle)
    }

    /// `GetTerrain`: None without a terrain file and before [Self::create_vehicle].
    pub fn terrain(&self) -> Option<&Terrain> {
        self.created()?.terrain.as_ref()
    }
}

impl CreatedVehicle {
    /// The body ID of the chassis.
    pub fn chassis_body(&self) -> usize {
        match &self.vehicle {
            ParsedVehicle::Wheeled(car) => car.car.chassis.body,
            ParsedVehicle::Tracked(car) => car.installed.chassis.body,
        }
    }

    /// The state of the vehicle; None for IDs that do not match the systems.
    pub fn report(&self) -> Option<VehicleReport> {
        let (world, train) = (&self.world, &self.train);
        let rates = |p: PowertrainQueries| (p.motor_speed, p.motorshaft_speed, p.gear);
        let (frame, speed, output_torque, power, driveshaft_speed, mass) = match &self.vehicle {
            ParsedVehicle::Wheeled(car) => (
                car.ref_frame(world)?.frame,
                car.speed(world)?,
                car.powertrain_output_torque(train)?,
                if let Some(mixed) = &car.mixed {
                    let (engine, motor) = mixed.speeds(train)?;
                    (engine, motor, mixed.gear(train)?)
                } else if let Some(p) = car.simple_powertrain() {
                    rates(p.queries())
                } else {
                    rates(car.power.as_ref()?.queries(train, &self.links)?)
                },
                car.driveshaft_speed(train)?,
                car.mass(world)?,
            ),
            ParsedVehicle::Tracked(car) => {
                let chassis = &car.installed.chassis;
                (
                    chassis.reference_frame(world)?,
                    chassis.kinematics(world)?.speed(),
                    car.powertrain_torque(train)?,
                    rates(car.powertrain_queries(train, &self.links)?),
                    car.driveshaft_speed(train)?,
                    car.inertia(world)?.mass,
                )
            }
        };
        let (motor_speed, motorshaft_speed, gear) = power;
        Some(VehicleReport {
            time: world.time(),
            frame,
            speed,
            output_torque,
            motor_speed,
            motorshaft_speed,
            gear,
            driveshaft_speed,
            mass,
        })
    }

    /// The motion in world axes of the spindles of a wheeled vehicle, left then right of
    /// every axle from the front, or of the bodies of a tracked vehicle in the order of the compiled system.
    pub fn parts(&self) -> Option<Vec<MovingFrame>> {
        let world = &self.world;
        match &self.vehicle {
            ParsedVehicle::Wheeled(car) => (0..2 * car.axle_count())
                .map(|i| {
                    let side = [Side::Left, Side::Right][i % 2];
                    car.spindle(world, i / 2, side)
                })
                .collect(),
            ParsedVehicle::Tracked(_) => {
                Some(world.bodies().iter().map(|b| b.moving_frame()).collect())
            }
        }
    }

    /// `ChVehicle::Synchronize`, on the terrain if there is one. False, with the state unchanged, for a state that the
    /// vehicle refuses.
    pub fn synchronize(&mut self, driver: &DriverCommands) -> bool {
        let (world, train) = (&mut self.world, &mut self.train);
        match &mut self.vehicle {
            ParsedVehicle::Wheeled(car) => car.synchronize(world, train, driver).is_some(),
            ParsedVehicle::Tracked(car) => car.synchronize(world, train, driver).is_some(),
        }
    }

    /// `ChVehicle::Advance` and `DoStepDynamics` of the system over `step` in s. A linear solver never refuses a step: where
    /// the direct solve of a wheeled vehicle finds no solution within its tolerance (a sudden steering input moves the
    /// redundant rows of the steering linkage apart), the step takes the best iterate of Barzilai-Borwein. An error, with
    /// the state unchanged, for a step that is not valid or fails.
    pub fn advance(&mut self, step: f64) -> Result<(), crate::shaft::Error> {
        let (world, train, links) = (&mut self.world, &mut self.train, &mut self.links);
        let car = match &mut self.vehicle {
            ParsedVehicle::Tracked(car) => return car.advance(world, train, links, step),
            ParsedVehicle::Wheeled(car) => car,
        };
        let failed = crate::shaft::Error::World(crate::physics::Error::ConstraintFailure);
        let direct = world.joint_solver;
        match car.advance(world, train, links, step) {
            Err(e) if e == failed && direct == Solver::Psor => {
                world.joint_solver = Solver::ChronoBb;
                let result = car.advance(world, train, links, step);
                world.joint_solver = direct;
                result
            }
            result => result,
        }
    }
}
