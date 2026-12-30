//! `ChParserMbsYAML` with any number of model instances: one parser and its system per Wasm instance
//! (`mbs_yaml::instances`). A name goes through the input buffer, numbers through the number buffer. A call that can be
//! refused returns minus the length of the message, which the input buffer then holds.
use super::chassis::read_parts;
use super::geometry::{fields as numbers, DATA, INPUT};
use super::rig_parser::answer;
use super::yaml_parser::{give, texts};
use crate::chrono_io::output::{FrameState, MotorState};
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::description::{MbsDescription, MotorActuation};
use crate::mbs_yaml::{BuildError, LoadController, Model, MotorController};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

/// Longest text of the three files and collision assets together, in bytes.
const MAX_TEXT: usize = 4 << 20;
/// Longest name or list of names, in bytes.
const MAX_NAMES: usize = 1 << 16;
/// Most controllers that may be attached.
const MAX_CONTROLLERS: usize = 4096;

/// The value of a controller of the caller for the next step.
#[derive(Default)]
struct Held(Cell<Vec3>);

impl LoadController for Rc<Held> {
    fn load(&self) -> Vec3 {
        self.0.get()
    }
}

impl MotorController for Rc<Held> {
    fn actuation(&self) -> f64 {
        self.0.get().x
    }
}

struct Loaded {
    model: Model,
    controllers: Vec<Rc<Held>>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

/// Replay implicit Euler PSOR with the archived force seed.
#[no_mangle]
pub extern "C" fn mbs_parser_set_legacy_euler_force_seed(on: bool) -> bool {
    LOADED.with_borrow_mut(|slot| {
        let Some(loaded) = slot.as_mut() else {
            return false;
        };
        loaded.model.set_legacy_euler_force_seed(on);
        true
    })
}

/// The base class of the parser, for the exports of `yaml_parser`.
pub(super) fn with_base<T>(f: impl FnOnce(&mut crate::mbs_yaml::ParserYaml) -> T) -> Option<T> {
    LOADED.with_borrow_mut(|l| Some(f(l.as_mut()?.model.parser_mut())))
}

fn call(f: impl FnOnce(&mut Loaded) -> Result<usize, BuildError>) -> isize {
    let run = |l: &mut Option<Loaded>| {
        let loaded = l.as_mut().ok_or("no parser is loaded")?;
        f(loaded).map_err(|e| e.to_string())
    };
    answer(LOADED.with_borrow_mut(run))
}

/// The name in the input buffer.
fn name() -> String {
    let text = texts::<1>(MAX_NAMES).map(|[name]| name);
    text.unwrap_or_else(|| "\u{fffd}".to_owned())
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The instance of a lookup: a negative one is the current instance.
fn optional(instance: i32) -> Option<usize> {
    usize::try_from(instance).ok()
}

/// `LoadSimData`, `LoadSolverData`, `LoadModelData` and `CreateSystem` of `simulation NUL solver NUL model`
/// followed by optional NUL-separated asset names and contents. Empty YAML files are skipped.
#[no_mangle]
pub extern "C" fn mbs_parser_load(compiled_quirks: bool) -> isize {
    let load = INPUT.with_borrow(|input| {
        if input.len() > MAX_TEXT {
            return Err("the input is too long".to_owned());
        }
        let mut fields = std::str::from_utf8(input)
            .map_err(|e| e.to_string())?
            .split('\0');
        let simulation = fields.next().ok_or("missing simulation field")?;
        let solver = fields.next().ok_or("missing solver field")?;
        let model = fields.next().ok_or("missing model field")?;
        let assets = read_parts(fields).ok_or("bad collision catalog")?;
        let mut d = MbsDescription::default();
        let error = |e: crate::mbs_yaml::YamlError| e.to_string();
        if !simulation.is_empty() {
            d.read_settings("simulation", simulation).map_err(error)?;
        }
        if !solver.is_empty() {
            d.read_solver("solver", solver).map_err(error)?;
        }
        if !model.is_empty() {
            // The names of visual meshes stay names: no file is read.
            d.read_model("model", model, ".", &|_| true)
                .map_err(error)?;
        }
        let model =
            Model::new_with_assets(d, compiled_quirks, &assets).map_err(|e| e.to_string())?;
        LOADED.set(Some(Loaded {
            model,
            controllers: Vec::new(),
        }));
        Ok(0)
    });
    answer(load)
}

/// The number buffer: `HasModelData`, `HasSolverData`, `GetNumInstances`, the instances in the system, whether the system
/// is a ChSystemNSC, the gravity (m/s²), the time and the step size (s), whether the stepper uses implicit
/// corrections, then the index of the first body of each instance.
#[no_mangle]
pub extern "C" fn mbs_parser_info() -> isize {
    call(|l| {
        let m = &l.model;
        let flag = |b: bool| f64::from(u8::from(b));
        let first: Vec<f64> = (0..)
            .map_while(|i| m.first_body(i))
            .map(|i| i as f64)
            .collect();
        let mut out = vec![
            flag(m.has_model_data()),
            flag(m.has_solver_data()),
            m.num_instances() as f64,
            first.len() as f64,
            flag(m.system().smc().is_none()),
        ];
        out.extend(xyz(m.system().gravity));
        out.extend([
            m.system().time(),
            m.timestep(),
            flag(m.system().implicit_stepper().is_some()),
        ]);
        out.extend(first);
        let size = out.len();
        DATA.set(out);
        Ok(size)
    })
}

/// `Populate` at the frame in the number buffer with the prefix in the input buffer. Returns the instance.
#[no_mangle]
pub extern "C" fn mbs_parser_populate() -> isize {
    let prefix = name();
    // Not normalized: the parser refuses a rotation that is not a unit quaternion.
    let frame = DATA.with_borrow(|d| match d[..] {
        [x, y, z, a, b, c, d] => Some(Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(a, b, c, d),
        }),
        _ => None,
    });
    let Some(frame) = frame else {
        return answer(Err("the frame has 7 numbers".to_owned()));
    };
    call(|l| l.model.populate(frame, &prefix))
}

/// `Depopulate`. The controllers of later instances keep their slots.
#[no_mangle]
pub extern "C" fn mbs_parser_depopulate(instance: usize) -> isize {
    call(|l| l.model.depopulate(instance).map(|()| 0))
}

/// The Find functions for the name in the input buffer. `kind`: 0 `FindBodyByName`, 1 `FindBodiesByName`, 2
/// `FindMotorByName`, 3 `FindMotorsByName`, 4 `FindMeshByName`, 5 `FindMeshesByName`, 6 `FindNodeXYZ`, 7
/// `FindNodeXYZrot`. Returns the count of indexes in the number buffer; a node is its mesh and its index there.
#[no_mangle]
pub extern "C" fn mbs_parser_find(kind: u32, node: usize, instance: i32) -> isize {
    let name = name();
    call(|l| {
        let (m, at) = (&l.model, optional(instance));
        let found = match kind {
            0 => vec![m.find_body(&name, at)?],
            1 => m.find_bodies(&name),
            2 => vec![m.find_motor(&name, at)?],
            3 => m.find_motors(&name),
            4 => vec![m.find_mesh(&name, at)?],
            5 => m.find_meshes(&name),
            6 => m.find_node_xyz(&name, node, at).map(|(m, n)| vec![m, n])?,
            _ => m
                .find_node_xyzrot(&name, node, at)
                .map(|(m, n)| vec![m, n])?,
        };
        let size = found.len();
        DATA.set(found.into_iter().map(|i| i as f64).collect());
        Ok(size)
    })
}

/// Ordered mesh/node IDs, violation and the two world reactions of a NODE_NODE link.
#[no_mangle]
pub extern "C" fn mbs_parser_node_pair(instance: i32) -> isize {
    let name = name();
    call(|l| {
        let pair = l.model.node_pair(&name, optional(instance))?;
        let mut out = Vec::with_capacity(13);
        for (mesh, node) in pair.nodes {
            out.extend([mesh as f64, node as f64]);
        }
        for v in [pair.violation, pair.forces[0], pair.forces[1]] {
            out.extend([v.x, v.y, v.z]);
        }
        DATA.set(out);
        Ok(13)
    })
}

/// `AttachLoadController` or, with `motor`, `AttachMotorController` for the name in the input buffer. Returns the slot of
/// [`mbs_parser_set_controller`]. Without `commit` it only tells whether the call would be refused.
#[no_mangle]
pub extern "C" fn mbs_parser_attach(motor: bool, instance: usize, commit: bool) -> isize {
    let name = name();
    if LOADED.with_borrow(|l| {
        l.as_ref()
            .is_some_and(|l| l.controllers.len() >= MAX_CONTROLLERS)
    }) {
        return answer(Err("too many controllers".to_owned()));
    }
    call(|l| {
        let held = Rc::new(Held::default());
        let controller = Rc::new(RefCell::new(Rc::clone(&held)));
        let mut copy = (!commit).then(|| l.model.clone());
        let model = copy.as_mut().unwrap_or(&mut l.model);
        match motor {
            true => model.attach_motor_controller(controller, &name, instance)?,
            false => model.attach_load_controller(controller, &name, instance)?,
        }
        if !commit {
            return Ok(0);
        }
        l.controllers.push(held);
        Ok(l.controllers.len() - 1)
    })
}

/// The load (N or N·m) or the actuation `x` that an attached controller gives at the next step.
#[no_mangle]
pub extern "C" fn mbs_parser_set_controller(slot: usize, x: f64, y: f64, z: f64) -> bool {
    LOADED.with_borrow(|l| {
        let v = Vec3::new(x, y, z);
        let held = l.as_ref().and_then(|l| l.controllers.get(slot));
        held.filter(|_| v.is_finite())
            .map(|held| held.0.set(v))
            .is_some()
    })
}

/// `ApplyLoadControllerLoads` or, with `motor`, `ApplyMotorControllerActuations`: names separated by NUL in the input
/// buffer, three or one numbers for each in the number buffer.
#[no_mangle]
pub extern "C" fn mbs_parser_apply(motor: bool) -> isize {
    let names = name_list();
    let values = DATA.with_borrow(Vec::clone);
    let width = if motor { 1 } else { 3 };
    if values.len() != names.len() * width {
        return answer(Err("each name needs its numbers".to_owned()));
    }
    let values = values.chunks_exact(width);
    call(|l| {
        if motor {
            let set = names.into_iter().zip(values.map(|v| v[0]));
            l.model.apply_actuations(&set.collect())?;
        } else {
            let set = names
                .into_iter()
                .zip(values.map(|v| Vec3::new(v[0], v[1], v[2])));
            l.model.apply_loads(&set.collect())?;
        }
        Ok(0)
    })
}

/// The names in the input buffer; none for an empty one.
fn name_list() -> Vec<String> {
    INPUT.with_borrow(|input| match std::str::from_utf8(input) {
        Ok(text) if !text.is_empty() && text.len() <= MAX_NAMES => {
            text.split('\0').map(str::to_owned).collect()
        }
        _ => Vec::new(),
    })
}

/// The time and the frame, velocity and angular velocity (world axes) of each body of the system in the number buffer.
/// The place of a removed body holds NaN. Returns the count, 0 without a parser.
#[no_mangle]
pub extern "C" fn mbs_parser_state() -> usize {
    LOADED.with_borrow(|l| {
        let Some(l) = l else { return 0 };
        let system = l.model.system();
        let mut out = vec![system.time()];
        for b in system.bodies() {
            if b.is_removed() {
                out.extend([f64::NAN; 13]);
                continue;
            }
            out.extend(numbers(b.frame()));
            out.extend(xyz(b.velocity));
            out.extend(xyz(b.angular_velocity));
        }
        let size = out.len();
        DATA.set(out);
        size
    })
}

/// `DoStepDynamics`. False, with the system unchanged, when the step fails.
#[no_mangle]
pub extern "C" fn mbs_parser_step() -> bool {
    LOADED.with_borrow_mut(|l| l.as_mut().is_some_and(|l| l.model.step().is_some()))
}

/// Position, slope and velocity of each node of a mesh in the number buffer. Returns the count, 0 for a missing mesh.
#[no_mangle]
pub extern "C" fn mbs_parser_nodes(mesh: usize) -> usize {
    LOADED.with_borrow(|l| {
        let Some(mesh) = l.as_ref().and_then(|l| l.model.system().mesh(mesh)) else {
            return 0;
        };
        let mut out = Vec::with_capacity(9 * mesh.node_count());
        for (x, v) in (0..mesh.node_count()).filter_map(|i| mesh.node(i)) {
            out.extend_from_slice(&x[..6]);
            out.extend_from_slice(&v[..3]);
        }
        let size = out.len();
        DATA.set(out);
        size
    })
}

/// `CreateFEAVisualizationAssets`: 12 numbers for each shape of the mesh with the name in the input buffer: data type,
/// glyph type, color map, range (2), smooth faces, wireframe, thickness of the symbols (m) and their color (3), then zero.
#[no_mangle]
pub extern "C" fn mbs_parser_shapes(instance: i32) -> isize {
    let name = name();
    call(|l| {
        let mut out = Vec::new();
        for s in l.model.mesh_shapes(&name, optional(instance))? {
            let c = s.symbols_color;
            let flag = |b: bool| f64::from(u8::from(b));
            out.extend([s.data as u8 as f64, s.glyph as u8 as f64]);
            out.extend([s.colormap as u8 as f64, s.range[0], s.range[1]]);
            out.extend([flag(s.smooth_faces), flag(s.wireframe)]);
            out.extend([s.symbols_thickness, c.r.into(), c.g.into(), c.b.into(), 0.]);
        }
        let size = out.len();
        DATA.set(out);
        Ok(size)
    })
}

/// `GetOutputComponents`: for each item its list (bodies, joints, bushings, tsdas, rsdas, linear motors, rotation motors,
/// mesh nodes), its identifier, the count of its numbers and these numbers. The input buffer holds the names, separated by
/// NUL. Returns the count of numbers; the last one is the length of the names.
#[no_mangle]
pub extern "C" fn mbs_parser_output() -> isize {
    let give_items = |l: &mut Loaded| {
        let Some(c) = l.model.output_components() else {
            return Err(BuildError {
                part: crate::mbs_yaml::build::Part::Input,
                name: "output".to_owned(),
                reason: "the state is not finite".to_owned(),
            });
        };
        let mut names = Vec::new();
        let mut out = Vec::new();
        let mut add = |list: usize, id: f64, name: &str, values: &[&[f64]]| {
            let count: usize = values.iter().map(|v| v.len()).sum();
            out.extend([list as f64, id, count as f64]);
            out.extend(values.iter().copied().flatten());
            names.push(name.to_owned());
        };
        let v = xyz;
        for b in &c.bodies {
            let [com, reference] = [&b.com, &b.reference].map(frame_numbers);
            add(0, b.id.into(), &b.name, &[&com, &reference]);
        }
        for j in &c.joints {
            let loads = [j.force1, j.torque1, j.force2, j.torque2].map(v);
            add(
                1,
                j.id.into(),
                &j.name,
                &[loads.as_flattened(), &j.violations],
            );
        }
        for b in &c.bushings {
            add(2, b.id.into(), &b.name, &[&v(b.force), &v(b.torque)]);
        }
        for t in &c.tsdas {
            let state = [t.length, t.velocity, t.force];
            add(
                3,
                t.id.into(),
                &t.name,
                &[&v(t.point1), &v(t.point2), &state],
            );
        }
        for r in &c.rsdas {
            add(4, r.id.into(), &r.name, &[&[r.angle, r.velocity, r.torque]]);
        }
        let motor = |m: &MotorState| [m.pos, m.vel, m.load];
        for m in &c.lin_motors {
            add(5, m.id.into(), &m.name, &[&motor(m)]);
        }
        for m in &c.rot_motors {
            add(6, m.id.into(), &m.name, &[&motor(m)]);
        }
        for m in &c.mesh_nodes {
            let mesh_id = m.mesh_id.ok_or_else(|| BuildError {
                part: crate::mbs_yaml::build::Part::Input,
                name: m.mesh.clone(),
                reason: "missing mesh identifier".to_owned(),
            })?;
            for n in &m.nodes {
                let slope = v(n.slope.unwrap_or(Vec3::ZERO));
                add(
                    7,
                    n.id.into(),
                    &m.mesh,
                    &[&v(n.pos), &v(n.lin_vel), &slope, &[f64::from(mesh_id)]],
                );
            }
        }
        let length = give(names.join("\0").into_bytes());
        out.push(length as f64);
        let size = out.len();
        DATA.set(out);
        Ok(size)
    };
    call(give_items)
}

fn frame_numbers(f: &FrameState) -> Vec<f64> {
    let mut out = numbers(Frame::new(f.pos, f.rot)).to_vec();
    for v in [f.lin_vel, f.ang_vel, f.lin_acc, f.ang_acc] {
        out.extend(xyz(v));
    }
    out
}

/// `WriteOutput`: 1 when the frame was written, 0 without output.
#[no_mangle]
pub extern "C" fn mbs_parser_write_output(frame: i32, time: f64) -> isize {
    call(|l| l.model.write_output(frame, time).map(usize::from))
}

/// `GetMotorActuationTypeString` of a value of the enumeration; "unknown" for any other. Returns the length of the text.
#[no_mangle]
pub extern "C" fn mbs_parser_actuation_name(value: u32) -> isize {
    let kinds = [
        MotorActuation::Position,
        MotorActuation::Speed,
        MotorActuation::Force,
        MotorActuation::None,
    ];
    let name = kinds.get(value as usize).map_or("unknown", |k| k.name());
    give(name.as_bytes().to_vec())
}
