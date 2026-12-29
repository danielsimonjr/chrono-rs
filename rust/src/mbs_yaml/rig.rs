//! `ChParserWheelRigYAML`: the test rig of a WHEEL_RIG file, its output and its plots.
//!
//! [WheelRigParser] builds the [WheelRigModel] of a [WheelRigDescription] in the system that the solver file describes,
//! writes the output channels of the rig to the database of the base class and makes the Gnuplot scripts of the
//! `plots` block. The crate reads no file and starts no program: the caller gives the texts of the vehicle files, and
//! [WheelRigParser::generate_plots] returns each script with its file name and its command.
use super::build::{refuse, sample_function, BuildError, Model, Part};
use super::parser::ParserYaml;
use super::utils::FunctionSpec;
use super::vehicle::{
    ActiveDomain, Figure, PlotOutput, RigFunction, RigMode, SteeringInput, TerrainType,
    TireCollision, WheelRigDescription,
};
use crate::chrono_io::output::Channel;
use crate::chrono_postprocess::gnuplot::{GnuPlot, GnuPlotRun, Terminal};
use crate::color::Color;
use crate::terrain::DiscMethod;
use crate::wheel::{
    self, TerrainParamsGranular, TerrainParamsRigid, TerrainParamsScm, TerrainPatchSize,
    WheelAssembly, WheelRigMode, WheelRigModel, WheelRigSoil, WheelRigTerrain, WheelRigTire,
    WheelTestRig,
};
use std::collections::BTreeMap;
use std::rc::Rc;

/// Most frames that [WheelRigParser::write_output] records for plots.
pub const MAX_PLOT_FRAMES: usize = 100_000;
/// Most factories of [WheelRigParser::register_wheel_assembly].
pub const MAX_FACTORIES: usize = 256;

/// `WheelAssemblyFactory`: makes a wheel assembly of the `parameters` of the rig file, which come as pairs of a path
/// ("radius", "tire.width") and a text.
pub type WheelAssemblyFactory = Box<dyn Fn(&[(String, String)]) -> Option<WheelAssembly>>;

/// What [WheelRigParser::generate_plots] gives.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RigPlots {
    /// The script of each figure with its file name and command, in the order of the file.
    pub plots: Vec<GnuPlotRun>,
    /// The warnings that the C++ prints.
    pub warnings: Vec<String>,
}

/// The channels that `WriteOutput` recorded.
#[derive(Clone, Debug, Default)]
struct Record {
    /// Name and units.
    channels: Vec<(String, String)>,
    time: Vec<f64>,
    /// The values of each channel.
    data: Vec<Vec<f64>>,
}

impl Record {
    fn find(&self, name: &str) -> Option<usize> {
        self.channels.iter().position(|(n, _)| n == name)
    }

    fn label(&self, i: usize) -> String {
        let (name, units) = &self.channels[i];
        format!("{name} ({units})")
    }
}

/// `ChParserWheelRigYAML` after `LoadFile`.
pub struct WheelRigParser {
    pub description: WheelRigDescription,
    /// The system of the solver file and the base class.
    base: Model,
    factories: BTreeMap<String, WheelAssemblyFactory>,
    rig: Option<WheelRigModel>,
    record: Record,
}

/// A function of the test over time. A controller function keeps the zero of a ChFunctionSetpoint that nobody sets.
fn motion(f: &RigFunction) -> wheel::RigFunction {
    let RigFunction { function, scaled } = f.clone();
    let scale = if scaled {
        std::f64::consts::PI / 180.
    } else {
        1.
    };
    Rc::new(move |t: f64| match &function {
        FunctionSpec::Controller => 0.,
        spec => sample_function(spec, t).map_or(f64::NAN, |[value, _]| value) * scale,
    })
}

impl WheelRigParser {
    /// `ChParserWheelRigYAML(file)` and `CreateSystem`. With `compiled_quirks` the rig and the scripts repeat the compiled
    /// results where these differ from the documentation (see [Model::new], [WheelAssembly] and
    /// [GnuPlot::set_compiled_quirks]).
    pub fn new(
        description: WheelRigDescription,
        compiled_quirks: bool,
    ) -> Result<Self, BuildError> {
        let mut base = Model::new(description.mbs.clone(), compiled_quirks)?;
        // The rig file names the model, and with it the output file.
        base.parser_mut().name.clone_from(&description.name);
        Ok(Self {
            description,
            base,
            factories: BTreeMap::new(),
            rig: None,
            record: Record::default(),
        })
    }

    /// The base class: the output settings and the output database.
    pub fn parser(&self) -> &ParserYaml {
        self.base.parser()
    }

    pub fn parser_mut(&mut self) -> &mut ParserYaml {
        self.base.parser_mut()
    }

    /// `RegisterWheelAssembly`: a second factory of a name replaces the first. False, with nothing changed, for a new name
    /// when there are [MAX_FACTORIES].
    pub fn register_wheel_assembly(&mut self, name: &str, factory: WheelAssemblyFactory) -> bool {
        let free = self.factories.len() < MAX_FACTORIES || self.factories.contains_key(name);
        if free {
            self.factories.insert(name.into(), factory);
        }
        free
    }

    /// Whether the rig and the scripts repeat the compiled results.
    pub fn compiled_quirks(&self) -> bool {
        self.base.compiled_quirks
    }

    /// `GetRigStep`: the interval in s of each call of [WheelRigModel::advance].
    pub fn rig_step(&self) -> f64 {
        match self.description.rig_step {
            step if step > 0. => step,
            _ => self.base.timestep(),
        }
    }

    /// `PlotsEnabled`.
    pub fn plots_enabled(&self) -> bool {
        !self.description.figures.is_empty()
    }

    /// `OutputEnabled`: the file asks for an output database or for plots.
    pub fn output_enabled(&self) -> bool {
        self.parser().output_enabled() || self.plots_enabled()
    }

    fn assembly(&self, read: &dyn Fn(&str) -> Option<String>) -> Result<WheelAssembly, BuildError> {
        let d = &self.description;
        if d.custom {
            let Some(factory) = self.factories.get(&d.assembly) else {
                let reason = "Unregistered custom wheel assembly";
                return refuse(Part::Input, &d.assembly, reason);
            };
            return match factory(&d.parameters) {
                Some(assembly) => Ok(assembly),
                None => refuse(Part::Input, &d.assembly, "the factory made no assembly"),
            };
        }
        let text = |name: &str| match read(name) {
            Some(text) => Ok(text),
            None => refuse(Part::Input, name, "file not found"),
        };
        let (wheel, tire) = (text(&d.wheel_json)?, text(&d.tire_json)?);
        let suspension = d.suspension_json.as_deref().map(text).transpose()?;
        let quirks = self.base.compiled_quirks;
        let made = WheelAssembly::from_json(&wheel, &tire, suspension.as_deref(), read, quirks);
        let Some(assembly) = made else {
            let reason =
                "the wheel, tire or suspension file is not valid or of an unsupported type";
            return refuse(Part::Input, &d.tire_json, reason);
        };
        let handling = !matches!(assembly.tire, WheelRigTire::Rigid(..));
        if handling && d.terrain != TerrainType::Rigid {
            return refuse(Part::Input, "", "Incompatible tire and terrain");
        }
        Ok(assembly)
    }

    /// The settings of the rig before `Initialize`; None for a number that the rig does not take.
    fn settings(&self) -> Option<WheelTestRig> {
        let (d, test) = (&self.description, &self.description.test);
        let mut rig = WheelTestRig::new(self.base.compiled_quirks);
        rig.gravity = -d.mbs.sim.gravity.z;
        rig.normal_load = d.normal_load;
        rig.camber = d.camber_angle;
        rig.step_size = self.base.timestep();
        let size = TerrainPatchSize {
            length: d.patch.length,
            width: d.patch.width,
            depth: d.patch.depth,
        };
        let terrain = match d.terrain {
            TerrainType::Rigid => WheelRigTerrain::Rigid,
            TerrainType::Scm => WheelRigTerrain::Scm,
            TerrainType::Granular => WheelRigTerrain::Granular,
            TerrainType::Crm => WheelRigTerrain::Crm,
        };
        rig.set_terrain(terrain, size).then_some(())?;
        if let Some(f) = &test.long_speed {
            rig.set_long_speed_function(motion(f));
        }
        if let Some(f) = &test.ang_speed {
            rig.set_ang_speed_function(motion(f));
        }
        if let Some(f) = &test.slip_angle {
            rig.set_slip_angle_function(motion(f));
        }
        let steering = &test.steering;
        match (steering.input, &steering.function) {
            (SteeringInput::Angle, Some(f)) => {
                rig.set_steering_angle_function(motion(f));
                rig.enable_steering_feedback(steering.feedback, steering.time_constant)
                    .then_some(())?;
            }
            (SteeringInput::Actuator, Some(f)) => rig.set_steering_actuator_function(motion(f)),
            _ => {}
        }
        if let Some((slip, base_speed)) = test.long_slip {
            rig.set_constant_longitudinal_slip(slip, base_speed)
                .then_some(())?;
        }
        (rig.set_time_delay(test.time_delay) && rig.set_settling_time(test.settling_time))
            .then_some(rig)
    }

    /// `CreateRig`: build the test rig in a copy of the system of the file and initialize it. `read` gives the text of a
    /// file by the name that the description holds, and of the mesh of a rigid tire by the name in the tire file. A
    /// new call replaces the rig. Refused, with the parser unchanged: a custom assembly without a factory, a handling
    /// tire on a terrain that is not rigid, a file or a number that is not valid, an oversized granular or CRM patch, or a CRM
    /// rig without a rigid mesh tire.
    pub fn create_rig(
        &mut self,
        read: &dyn Fn(&str) -> Option<String>,
    ) -> Result<&WheelRigModel, BuildError> {
        let assembly = self.assembly(read)?;
        let d = &self.description;
        let mode = match d.test.mode {
            RigMode::Suspend => WheelRigMode::Suspend,
            RigMode::Drop => WheelRigMode::Drop,
            RigMode::Test => WheelRigMode::Test,
        };
        let world = self.base.system().clone();
        let soil = match d.terrain {
            TerrainType::Rigid => WheelRigSoil::Rigid(TerrainParamsRigid {
                mu: d.rigid.friction,
                cr: d.rigid.restitution,
                young: d.rigid.young_modulus,
            }),
            TerrainType::Scm => WheelRigSoil::Scm(TerrainParamsScm {
                k_phi: d.scm.bekker_kphi,
                k_c: d.scm.bekker_kc,
                n: d.scm.bekker_n,
                cohesion: d.scm.mohr_cohesion,
                friction_deg: d.scm.mohr_friction,
                janosi: d.scm.janosi_shear,
                grid_spacing: d.scm.grid_spacing,
                vis_mesh: d.scm.visualize_mesh,
            }),
            TerrainType::Granular => WheelRigSoil::Granular(TerrainParamsGranular {
                radius: d.granular.radius,
                density: d.granular.density,
                friction: d.granular.friction,
                cohesion: d.granular.cohesion,
                young: d.granular.young_modulus,
            }),
            TerrainType::Crm => {
                let model = self.settings().and_then(|rig| {
                    let mut model = WheelRigModel::new_crm(
                        world,
                        rig,
                        &assembly,
                        d.crm.as_deref()?,
                        mode,
                        d.test.drop_speed,
                    )?;
                    let corner = match d.active_domain {
                        ActiveDomain::None => return Some(model),
                        ActiveDomain::Box => d.active_domain_size * 0.5,
                        ActiveDomain::Auto => {
                            let WheelRigTire::Rigid(tire, _) = &assembly.tire else {
                                return None;
                            };
                            crate::math::Vec3::new(tire.radius, tire.width / 2., tire.radius) * 2.5
                        }
                    };
                    model
                        .set_wheel_active_domain(crate::geometry::Aabb {
                            min: -corner,
                            max: corner,
                        })
                        .then_some(model)
                });
                let Some(model) = model else {
                    return refuse(Part::Input, &d.name, "cannot build CRM rig (requires a rigid mesh tire and a supported SPH patch)");
                };
                return Ok(self.rig.insert(model));
            }
        };
        let model = self.settings().and_then(|rig| {
            WheelRigModel::new(world, rig, &assembly, soil, mode, d.test.drop_speed)
        });
        let Some(mut model) = model else {
            if matches!(soil, WheelRigSoil::Granular(_)) {
                return refuse(Part::Input, &d.name, "cannot build granular rig (requires a rigid tire and a valid moving patch of at most 4096 particles)");
            }
            return refuse(Part::Input, &d.name, "the test rig cannot be built");
        };
        // A custom assembly keeps the tire of its factory. A rigid tire has no collision type.
        if let Some(collision) = d.collision_type.filter(|_| !d.custom) {
            model.set_tire_collision_type(match collision {
                TireCollision::SinglePoint => DiscMethod::Single,
                TireCollision::FourPoints => DiscMethod::FourPoints,
                TireCollision::Envelope => DiscMethod::Envelope,
            });
        }
        Ok(self.rig.insert(model))
    }

    /// `GetRig`: None before [Self::create_rig].
    pub fn rig(&self) -> Option<&WheelRigModel> {
        self.rig.as_ref()
    }

    pub fn rig_mut(&mut self) -> Option<&mut WheelRigModel> {
        self.rig.as_mut()
    }

    /// `WriteOutput`: write the output channels of the rig as one frame and record them for the plots. False without a
    /// rig. A refused frame, and one above [MAX_PLOT_FRAMES] with plots, changes nothing.
    pub fn write_output(&mut self, frame: i32, time: f64) -> Result<bool, BuildError> {
        let Some(rig) = &self.rig else {
            return Ok(false);
        };
        let plots = self.plots_enabled();
        if !time.is_finite() || plots && self.record.time.len() >= MAX_PLOT_FRAMES {
            return refuse(
                Part::Input,
                "",
                "the frame has no valid time or is one too many",
            );
        }
        let state = rig.hub().zip(rig.outputs());
        let Some((hub, out)) = state else {
            return refuse(Part::Input, "", "the rig has no state");
        };
        let channels: Vec<Channel> = rig
            .rig()
            .output_channels(&hub, &out)
            .into_iter()
            .map(|(name, units, value)| Channel {
                name: name.into(),
                units: units.into(),
                value,
            })
            .collect();
        // The channels of the first frame give the columns of the plots.
        if plots && !self.record.time.is_empty() && self.record.data.len() != channels.len() {
            return refuse(
                Part::Input,
                "",
                "the channels are not those of the first frame",
            );
        }
        let written = self
            .base
            .parser_mut()
            .write_output(frame, time, &[], &channels);
        if let Err(e) = written {
            return refuse(Part::Input, "", format!("the output was refused: {e:?}"));
        }
        if plots {
            let r = &mut self.record;
            if r.channels.is_empty() {
                let names = channels.iter().map(|c| (c.name.clone(), c.units.clone()));
                r.channels = names.collect();
                r.data = vec![Vec::new(); channels.len()];
            }
            r.time.push(time);
            for (column, c) in r.data.iter_mut().zip(&channels) {
                column.push(c.value);
            }
        }
        Ok(true)
    }

    /// `GeneratePlots`: the Gnuplot script of each figure from the recorded frames. A name of a channel that the rig does not
    /// have gives a warning. Refused for a name or a number that a script cannot hold.
    pub fn generate_plots(&self) -> Result<RigPlots, BuildError> {
        let mut out = RigPlots::default();
        if !self.plots_enabled() {
            return Ok(out);
        }
        let r = &self.record;
        if r.time.is_empty() {
            let text = "Warning: no data recorded for plots.";
            out.warnings.push(text.into());
            return Ok(out);
        }
        let measuring = r
            .find("measuring")
            .filter(|_| self.description.plot_measuring_only);
        let frames: Vec<usize> = (0..r.time.len())
            .filter(|&k| measuring.is_none_or(|i| r.data[i][k] > 0.))
            .collect();
        if frames.is_empty() {
            let text = "Warning: no frames to plot (measurements were never enabled).";
            out.warnings.push(text.into());
            return Ok(out);
        }
        for (f, figure) in self.description.figures.iter().enumerate() {
            let number = f + 1;
            let x = match figure.x.as_str() {
                "" => Some((&r.time, "time (s)".to_owned())),
                name => r.find(name).map(|i| (&r.data[i], r.label(i))),
            };
            let Some((x, x_label)) = x else {
                let name = &figure.x;
                let text =
                    format!("Warning: unknown channel '{name}' in plot {number}. Plot skipped.");
                out.warnings.push(text);
                continue;
            };
            let mut y = Vec::new();
            for name in &figure.y {
                match r.find(name) {
                    Some(i) => y.push(i),
                    None => out.warnings.push(format!(
                        "Warning: unknown channel '{name}' in plot {number}. Channel skipped."
                    )),
                }
            }
            if y.is_empty() {
                continue;
            }
            match self.script(number, figure, &frames, (x, &x_label), &y) {
                Some(run) => out.plots.push(run),
                None => {
                    let reason = "a name or a number that a Gnuplot script cannot hold";
                    return refuse(Part::Input, &format!("plot {number}"), reason);
                }
            }
        }
        Ok(out)
    }

    fn script(
        &self,
        number: usize,
        figure: &Figure,
        frames: &[usize],
        (x, x_label): (&[f64], &str),
        y: &[usize],
    ) -> Option<GnuPlotRun> {
        let r = &self.record;
        let select = |values: &[f64]| frames.iter().map(|&k| values[k]).collect::<Vec<_>>();
        let x = select(x);
        let stem = format!("{}/plot_{number}", self.parser().output_dir());
        let mut plot = GnuPlot::with_file(Terminal::default(), &format!("{stem}.gpl"))?;
        plot.set_compiled_quirks(self.base.compiled_quirks);
        match self.description.plot_output {
            PlotOutput::Png => {
                plot.set_persist(false);
                plot.output_png(&format!("{stem}.png"), 800, 600)?;
            }
            PlotOutput::Pdf => {
                plot.set_persist(false);
                plot.output_pdf(&format!("{stem}.pdf"))?;
            }
            PlotOutput::Window => {}
        }
        plot.command("set termoption noenhanced")?;
        plot.set_grid(true, 1., Color::new(0., 0., 0.))?;
        if !figure.title.is_empty() {
            plot.set_title(&figure.title)?;
        }
        plot.set_label_x(x_label)?;
        match *y {
            [only] => plot.set_label_y(&r.label(only))?,
            _ => plot.set_label_y(&r.channels[y[0]].1)?,
        }
        if let Some([min, max]) = figure.y_range {
            plot.set_range("y", min, max, false, false)?;
        }
        for &i in y {
            let name = &r.channels[i].0;
            plot.plot(&x, &select(&r.data[i]), name, " with lines")?;
        }
        plot.finish_run()
    }
}
