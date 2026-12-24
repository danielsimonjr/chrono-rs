//! The YAML constructor of `ChPreciceAdapterMbs`: the multibody model of a
//! `type: MBS` file (`ChParserMbsYAML`, here [Model]) with the member
//! `precice_adapter_config`, which names the coupling bodies with their
//! points and the added mass.
//!
//! A model with FEA beams runs on [Motion], which takes ANCF cables and the
//! bodies on their ends; its `meshes` can be coupled (`LoadMeshesYAML`), its
//! bodies cannot. Not ported: points of STL files. The settings that [Model]
//! or [Motion] refuse (integrators other than Euler implicit linearized,
//! solvers other than Barzilai-Borwein, or MINRES for cables) are refused.
use super::{read_points, Adapter, AddedMassFrame, Error, Mbs, Participant};
use crate::math::Vec3;
use crate::mbs_yaml::build::{sample_function, Model};
use crate::mbs_yaml::cable::Motion;
use crate::mbs_yaml::description::{MbsDescription, MotorActuation};
use crate::mbs_yaml::syntax::{tree, At, Context};
use crate::mbs_yaml::utils::{read_vec3, FunctionSpec};
use crate::physics::System;
use std::collections::BTreeMap;

/// Files by the name that the YAML files give them.
pub type YamlFiles<'a> = BTreeMap<&'a str, &'a [u8]>;

/// What the YAML model adds to the step of a plain system.
#[derive(Clone, Debug)]
pub(super) struct ModelStep {
    iterations: usize,
    /// Joint index and actuation function (rad/s or m/s) of each speed motor.
    motors: Vec<(usize, FunctionSpec)>,
}

fn set_speed(system: &mut System, joint: usize, value: f64) -> bool {
    use crate::joints::Joint;
    match system.joints.get_mut(joint) {
        Some(Joint::Drive(drive)) => drive.set_speed(value),
        Some(joint) => joint.set_rotation_speed(value),
        None => false,
    }
}

/// The value of a motor function at time `t`; a function set by an external
/// controller keeps its initial 0, since the adapter runs no controllers.
fn command(function: &FunctionSpec, t: f64) -> Option<f64> {
    match function {
        FunctionSpec::Controller => Some(0.),
        _ => sample_function(function, t).map(|s| s[0]),
    }
}

impl ModelStep {
    fn new(model: &Model) -> Result<Self, Error> {
        // Each SPEED motor is one joint that takes a speed, in file order.
        let mut probe = model.system().clone();
        let mut joints = (0..probe.joints.len())
            .filter(|&j| set_speed(&mut probe, j, 0.))
            .collect::<Vec<_>>()
            .into_iter();
        let mut motors = Vec::new();
        for (_, m) in &model.description.motors {
            if m.actuation == MotorActuation::Speed {
                motors.push((joints.next().ok_or(Error::Model)?, m.function.clone()));
            }
        }
        if joints.next().is_some() {
            return Err(Error::Model);
        }
        Ok(Self {
            iterations: model.max_iterations(),
            motors,
        })
    }

    /// `ChSystem::DoStepDynamics` with the solver of the YAML file: the motor
    /// functions are taken at the start of the step.
    pub fn advance(&self, system: &mut System, dt: f64) -> Result<(), Error> {
        if self.motors.is_empty() {
            return system
                .step_bb(dt, self.iterations)
                .map_err(|_| Error::Solver);
        }
        let mut trial = system.clone();
        for (joint, function) in &self.motors {
            let value = command(function, trial.time()).ok_or(Error::Solver)?;
            if !set_speed(&mut trial, *joint, value) {
                return Err(Error::Solver);
            }
        }
        trial
            .step_bb(dt, self.iterations)
            .map_err(|_| Error::Solver)?;
        *system = trial;
        Ok(())
    }
}

/// The YAML text without its top-level member `precice_adapter_config`, a
/// key of the adapter that the strict readers of the fluid files refuse. The
/// other lines keep their numbers.
pub(super) fn without_adapter_config(input: &str) -> String {
    let mut inside = false;
    let mut out = String::with_capacity(input.len());
    for line in input.lines() {
        if line.starts_with(|c: char| !c.is_whitespace() && c != '#') {
            // Items of a list may start in the column of their key.
            let item = line.starts_with("- ") || line == "-";
            inside = line.starts_with("precice_adapter_config:") || (inside && item);
        }
        if !inside {
            out.push_str(line);
        }
        out.push('\n');
    }
    out
}

pub(super) fn yaml<T>(r: Result<T, crate::mbs_yaml::YamlError>) -> Result<T, Error> {
    r.map_err(|_| Error::Yaml)
}

fn name(a: &At) -> Result<String, Error> {
    yaml(a.must("name").and_then(|n| n.string()))
}

/// The items of `a[key]`, one per coupling body and named as it is.
fn per_body<'a>(a: &At<'a>, key: &str, bodies: &[String]) -> Result<Vec<At<'a>>, Error> {
    let items = yaml(a.must(key).and_then(|l| l.items()))?;
    if items.len() != bodies.len() {
        return Err(Error::Yaml);
    }
    for (item, body) in items.iter().zip(bodies) {
        if name(item)? != *body {
            return Err(Error::Yaml);
        }
    }
    Ok(items)
}

impl Mbs {
    /// `ChPreciceAdapterMbs(precice_config, input_filename)`: the adapter and
    /// its solver from the preCICE XML text and the text of a `type: MBS`
    /// YAML file. `files` holds the model and solver files, the point files
    /// and the BEMIO file by the names that the YAML files give them.
    ///
    /// The model sets the system, the step size, the soft real time
    /// ([Mbs::enforce_realtime]), the output and visualization settings and
    /// the frame acceleration of the adapter. As in the C++, the adapter
    /// steps the system itself: load controllers and controlled motors keep
    /// their initial zero. `compiled_quirks` builds the model as
    /// [Model::compiled_quirks] describes and sets the compiled behaviour of
    /// the adapter and the solver.
    ///
    /// `Err` is [Error::Model] for a model that cannot be read or built, a
    /// file that is missing or that has no usable points or added mass, and a
    /// coupling body that the model lacks; [Error::Yaml] for an invalid
    /// `precice_adapter_config`.
    pub fn from_yaml<P: Participant>(
        precice_xml: &str,
        input: &str,
        files: &YamlFiles,
        compiled_quirks: bool,
    ) -> Result<(Adapter<P>, Self), Error> {
        let text = |n: &str| {
            let bytes = files.get(n)?;
            std::str::from_utf8(bytes).ok()
        };
        let read = |n: &str| text(n).map(str::to_owned);
        let exists = |n: &str| files.contains_key(n);
        let mut description =
            MbsDescription::load(input, &read, ".", &exists).map_err(|_| Error::Model)?;
        if !description.fea_beams.is_empty() {
            return Self::from_cable_yaml(precice_xml, input, files, &description, compiled_quirks);
        }
        // The adapter applies the frame acceleration, not the model.
        let frame = description.sim.frame_acceleration.take();
        let model = Model::build_with(
            description,
            crate::math::Frame::IDENTITY,
            "",
            compiled_quirks,
        )
        .map_err(|_| Error::Model)?;
        let d = &model.description;

        let mut adapter = Adapter::new(precice_xml, &model.name)?;
        adapter.set_compiled_quirks(compiled_quirks);
        adapter.set_output_settings(&d.output)?;
        adapter.set_visualization_settings(&d.visual)?;
        if let Some(f) = frame {
            // The function was read with the file: a sample at 0 tells
            // whether it has a value.
            command(&f.function, 0.).ok_or(Error::Model)?;
            adapter.set_frame_acceleration(
                f.direction,
                Box::new(move |t: f64| command(&f.function, t).unwrap_or(f64::NAN)),
            )?;
        }
        adapter.read_configuration_yaml(input)?;

        let mut system = model.system().clone();
        for (i, n) in model.body_names.iter().enumerate() {
            let body = system.body_mut(i).ok_or(Error::Model)?;
            if !body.set_name(n) {
                return Err(Error::Model);
            }
        }
        let mut mbs = Self::new(system, model.timestep())?;
        mbs.set_compiled_quirks(compiled_quirks);
        mbs.enforce_realtime(d.sim.enforce_realtime);
        mbs.model = Some(ModelStep::new(&model)?);

        let root = tree(input).ok_or(Error::Yaml)?;
        let ctx = Context::new();
        let config = yaml(At::root(&root, "precice", &ctx).must("precice_adapter_config"))?;
        let mut bodies = Vec::new();
        if let Some(list) = config.opt("bodies") {
            for item in yaml(list.items())? {
                let body = name(&item)?;
                let index = model
                    .body_names
                    .iter()
                    .position(|n| *n == body)
                    .ok_or(Error::Model)?;
                let points = match item.opt("points") {
                    None => Vec::new(),
                    Some(file) => {
                        let file = yaml(file.string())?;
                        load_points(&file, text(&file), compiled_quirks)?
                    }
                };
                mbs.add_coupling_body(index, &points)?;
                bodies.push(body);
            }
        }
        // The model has no FEA mesh of any name.
        if let Some(meshes) = config.opt("meshes") {
            if !yaml(meshes.items())?.is_empty() {
                return Err(Error::Model);
            }
        }
        let (used, dynamic) = {
            let c = adapter.configuration();
            (c.added_mass, c.dynamic_added_mass)
        };
        if used {
            match config.opt("added_mass") {
                Some(a) => mbs.load_added_mass(&a, &bodies, files)?,
                // With increments from other participants the baseline is zero.
                None if dynamic => {}
                None => return Err(Error::Yaml),
            }
        }
        Ok((adapter, mbs))
    }

    /// [Mbs::from_yaml] for a model with FEA beams. The bodies of the model
    /// belong to the cables: naming one in `bodies` is refused, as are added
    /// mass and a frame acceleration.
    fn from_cable_yaml<P: Participant>(
        precice_xml: &str,
        input: &str,
        files: &YamlFiles,
        d: &MbsDescription,
        compiled_quirks: bool,
    ) -> Result<(Adapter<P>, Self), Error> {
        let catalog: BTreeMap<&str, &str> = files
            .iter()
            .filter_map(|(n, b)| Some((*n, std::str::from_utf8(b).ok()?)))
            .collect();
        let motion = Motion::parse_spatial(input, &catalog).ok_or(Error::Model)?;
        let mut adapter = Adapter::new(precice_xml, &d.name)?;
        adapter.set_compiled_quirks(compiled_quirks);
        adapter.set_output_settings(&d.output)?;
        adapter.set_visualization_settings(&d.visual)?;
        adapter.read_configuration_yaml(input)?;
        let config = adapter.configuration();
        if config.added_mass {
            return Err(Error::AddedMass);
        }
        let mut mbs = Self::new(System::new(d.sim.gravity), motion.model().timestep)?;
        mbs.set_compiled_quirks(compiled_quirks);
        mbs.enforce_realtime(d.sim.enforce_realtime);
        mbs.set_cables(motion)?;
        if let Some(fea) = &mut mbs.fea {
            fea.select_output(&d.fea_beams)?;
        }
        let root = tree(input).ok_or(Error::Yaml)?;
        let ctx = Context::new();
        let config = yaml(At::root(&root, "precice", &ctx).must("precice_adapter_config"))?;
        if let Some(bodies) = config.opt("bodies") {
            if !yaml(bodies.items())?.is_empty() {
                return Err(Error::Model);
            }
        }
        if let Some(meshes) = config.opt("meshes") {
            for mesh in yaml(meshes.items())? {
                mbs.add_coupling_mesh(&name(&mesh)?)
                    .map_err(|_| Error::Model)?;
            }
        }
        Ok((adapter, mbs))
    }

    /// `LoadAddedMassYAML`.
    fn load_added_mass(
        &mut self,
        a: &At,
        bodies: &[String],
        files: &YamlFiles,
    ) -> Result<(), Error> {
        if a.opt("reference_points").is_some() {
            let points = per_body(a, "reference_points", bodies)?
                .iter()
                .map(|p| yaml(p.must("location").and_then(|l| read_vec3(&l))))
                .collect::<Result<Vec<_>, _>>()?;
            self.set_added_mass_reference_points(&points)?;
        }
        if let Some(file) = a.opt("h5_filename") {
            // The coefficients of a file are always in inertial axes.
            if a.opt("frame").is_some() {
                return Err(Error::Yaml);
            }
            let bytes = files
                .get(yaml(file.string())?.as_str())
                .ok_or(Error::Model)?;
            return self.set_added_mass_file(bytes).map_err(|_| Error::Model);
        }
        if a.opt("blocks").is_none() {
            return Err(Error::Yaml);
        }
        if let Some(frame) = a.opt("frame") {
            self.set_added_mass_frame(match yaml(frame.upper())?.as_str() {
                "INERTIAL" => AddedMassFrame::Inertial,
                "BODY" => AddedMassFrame::Body,
                _ => return Err(Error::Yaml),
            })?;
        }
        let rho = yaml(a.must("density").and_then(|d| d.f64()))?;
        let mut blocks = Vec::new();
        for block in per_body(a, "blocks", bodies)? {
            let rows = yaml(block.must("data").and_then(|d| d.items()))?;
            if rows.len() != 6 {
                return Err(Error::Yaml);
            }
            let mut values = Vec::with_capacity(36 * bodies.len());
            for row in rows {
                let row = yaml(row.items())?;
                if row.len() != 6 * bodies.len() {
                    return Err(Error::Yaml);
                }
                for v in row {
                    values.push(yaml(v.f64())? * rho);
                }
            }
            blocks.push(values);
        }
        self.set_added_mass_blocks(&blocks)
    }
}

/// The points of a coupling body: the vertices of an OBJ file or a list of
/// [read_points]. Only the extensions that the C++ compares are meshes. The
/// C++ reads the coordinates of an OBJ file in single precision (tinyobj);
/// `quirks` rounds them the same way.
pub(super) fn load_points(
    file: &str,
    text: Option<&str>,
    quirks: bool,
) -> Result<Vec<Vec3>, Error> {
    let extension = file
        .rsplit(['/', '\\'])
        .next()
        .and_then(|n| n.rsplit_once('.'));
    match extension {
        Some((_, "obj" | "OBJ")) => {
            let mesh = crate::surface::TriangleMesh::from_obj(text.ok_or(Error::Model)?)
                .map_err(|_| Error::Model)?;
            let mut points = mesh.vertices().to_vec();
            if quirks {
                for p in &mut points {
                    let single = |v: f64| f64::from(v as f32);
                    *p = Vec3::new(single(p.x), single(p.y), single(p.z));
                }
            }
            Ok(points)
        }
        Some((_, "stl" | "STL")) => Err(Error::Model),
        _ => read_points(text.ok_or(Error::Model)?, quirks).map_err(|_| Error::Model),
    }
}

#[cfg(test)]
mod tests {
    use super::without_adapter_config;

    #[test]
    fn only_the_adapter_member_is_left_out() {
        let text = "a: 1\nprecice_adapter_config:\n  bodies:\n# note\n\n  x: 2\nb:\n  c: 3\n";
        let rest = without_adapter_config(text);
        assert_eq!(rest, "a: 1\n\n\n\n\n\nb:\n  c: 3\n");
        assert_eq!(without_adapter_config("b: 1\n- d\n"), "b: 1\n- d\n");
    }
}
