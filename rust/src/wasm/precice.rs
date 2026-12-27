//! ChPreciceAdapter with the in-memory partner and the recording probe of
//! src/tests/rust/precice-adapter.sh.
mod system_mesh;

use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::precice::{
    Adapter, OutputFormat, OutputMode, OutputProbe, Probe, ProbeOptions, Script, ScriptedPartner,
    Trace,
};
use std::cell::RefCell;
use std::rc::Rc;

/// Most coupling passes and FSI bodies of one call; the largest run stays
/// well below 96 MiB of Wasm memory (checked by precice_adapter.mjs).
const MAX_PASSES: f64 = 2000.;
const MAX_BODIES: usize = 4;
const MAX_TEXT: usize = 1 << 20;

/// Input text: preCICE XML, NUL, adapter YAML (empty to configure the probe
/// interfaces), NUL, participant name. Flags: 1 WINDOW_END, 2 configure
/// interfaces, 4 solver gravity, 8 frame acceleration y0 + slope t along
/// (dx, dy, dz), 16 compiled quirks, 32 initial data. The result holds
/// rows prefixed by their length; a rejected configuration or run ends with
/// the row [99, error code]. Returns the number of values, 0 for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn precice_trace(
    window: f64,
    end: f64,
    iterations: u32,
    step: f64,
    bodies: u32,
    flags: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    y0: f64,
    slope: f64,
) -> usize {
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, participant] = parts[..] else {
        return 0;
    };
    let iterations = iterations as usize;
    let bodies = bodies as usize;
    let passes = (end / window).ceil() * iterations as f64 * (window / step.min(window)).ceil();
    if flags >= 64
        || passes.is_nan()
        || passes > MAX_PASSES
        || bodies > MAX_BODIES
        || ![dx, dy, dz, y0, slope].iter().all(|v| v.is_finite())
    {
        return 0;
    }
    let script = Script::reference(window, end, iterations, flags & 32 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let options = ProbeOptions {
        participant: participant.to_owned(),
        interfaces: flags & 2 != 0,
        gravity: flags & 4 != 0,
        step,
        bodies,
        window_end: flags & 1 != 0,
    };
    let mut probe = Probe::new(options, trace.clone());
    let result = (|| {
        let mut adapter = Adapter::new(xml, "")?;
        if yaml.is_empty() {
            probe.configure(&mut adapter)?;
        } else {
            adapter.read_configuration_yaml(yaml)?;
        }
        adapter.set_compiled_quirks(flags & 16 != 0);
        if flags & 8 != 0 {
            adapter.set_frame_acceleration(
                Vec3::new(dx, dy, dz),
                Box::new(move |t: f64| y0 + slope * t),
            )?;
        }
        adapter.initialize(partner, &mut probe)?;
        adapter.run(&mut probe, MAX_PASSES as usize)?;
        adapter.finalize(&mut probe)
    })();
    let mut out = Vec::new();
    for row in trace.borrow().iter() {
        out.push(row.len() as f64);
        out.extend_from_slice(row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// ReadPoints of ChPreciceAdapter on the text in the shared byte buffer (a
/// count, then one point per line), then SetVerticesToData: the coordinates
/// flattened for a mesh of `dimensions` 2 (x, y) or 3 (x, y, z). With
/// `compiled` a last line without a line end is refused, as the C++ stream
/// throws there. Returns the number of values, -1 for invalid input.
#[no_mangle]
pub extern "C" fn precice_points(dimensions: u32, compiled: u32) -> i32 {
    if !(2..=3).contains(&dimensions) || compiled > 1 {
        return -1;
    }
    let points = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        crate::precice::read_points(text, compiled == 1).ok()
    });
    let Some(points) = points else { return -1 };
    let out = if dimensions == 3 {
        crate::precice::vertices_to_data(&points)
    } else {
        let flat: Vec<[f64; 2]> = points.iter().map(|p| [p.x, p.y]).collect();
        crate::precice::vertices_to_data_2d(&flat)
    };
    let Ok(n) = i32::try_from(out.len()) else {
        return -1;
    };
    DATA.with(|slot| slot.replace(out));
    n
}

/// The state of an initialized adapter as JSON for [precice_output_trace]:
/// names, read time, time step (s), switches, output settings, the parsed
/// configuration and each coupling mesh with its data.
fn describe<P: crate::precice::Participant>(a: &Adapter<P>) -> String {
    use crate::json::Value;
    let s = |t: &str| Value::Str(t.to_owned());
    let strings = |v: &[String]| Value::Array(v.iter().map(|t| s(t)).collect());
    let data = |mesh: &str, names: &[String]| {
        Value::Array(
            names
                .iter()
                .map(|d| {
                    let kind = a
                        .data_type(mesh, d)
                        .unwrap_or(crate::precice::DataType::Generic);
                    Value::object(vec![
                        ("name", s(d)),
                        (
                            "dimensions",
                            Value::Int(a.data_dimensions(mesh, d).unwrap_or(0) as i64),
                        ),
                        ("type", Value::Int(kind as i64)),
                        ("typeName", s(kind.as_str())),
                        ("used", Value::Bool(a.data_used(mesh, d) == Some(true))),
                    ])
                })
                .collect(),
        )
    };
    let meshes = a
        .mesh_names()
        .iter()
        .map(|m| {
            let kind = a.mesh_type(m).unwrap_or(crate::precice::MeshType::Generic);
            Value::object(vec![
                ("name", s(m)),
                ("type", Value::Int(kind as i64)),
                ("typeName", s(kind.as_str())),
                (
                    "dimensions",
                    Value::Int(a.mesh_dimensions(m).unwrap_or(0) as i64),
                ),
                (
                    "vertices",
                    Value::Int(a.num_vertices(m).unwrap_or(0) as i64),
                ),
                ("write", data(m, a.write_names(m))),
                ("read", data(m, a.read_names(m))),
            ])
        })
        .collect();
    let c = a.configuration();
    let schemes = c
        .schemes
        .iter()
        .map(|x| {
            Value::object(vec![
                ("type", s(&x.kind)),
                ("serial", Value::Bool(x.serial)),
                ("first", s(&x.first)),
                ("second", s(&x.second)),
                ("participants", strings(&x.participants)),
            ])
        })
        .collect();
    let settings = a.output_settings();
    Value::object(vec![
        ("modelName", s(a.model_name())),
        ("participantName", s(a.participant_name())),
        (
            "readTime",
            s(match a.read_time() {
                crate::precice::ReadTime::WindowStart => "WINDOW_START",
                crate::precice::ReadTime::WindowEnd => "WINDOW_END",
            }),
        ),
        (
            "maxTimeStepSize",
            a.max_time_step().map_or(Value::Null, Value::Float),
        ),
        ("ongoing", Value::Bool(a.is_coupling_ongoing())),
        ("windowComplete", Value::Bool(a.is_time_window_complete())),
        ("verbose", Value::Bool(a.verbose())),
        ("output", Value::Bool(a.output_enabled())),
        ("outputDir", s(a.output_dir())),
        (
            "outputSettings",
            Value::object(vec![
                ("format", s(settings.format)),
                ("mode", s(settings.mode)),
                ("fps", Value::Float(settings.fps)),
            ]),
        ),
        ("visualize", Value::Bool(a.visualization_enabled())),
        ("imageDir", s(a.image_dir())),
        ("configFile", s(a.config_file())),
        ("useDegrees", Value::Bool(a.use_degrees())),
        ("dataRoot", s(&a.files().root)),
        (
            "configuration",
            Value::object(vec![
                ("summary", strings(&c.summary)),
                ("addedMass", Value::Bool(c.added_mass)),
                ("dynamicAddedMass", Value::Bool(c.dynamic_added_mass)),
                ("schemes", Value::Array(schemes)),
            ]),
        ),
        ("meshes", Value::Array(meshes)),
    ])
    .to_text()
}

/// The verbose ChPreciceAdapter of precice-output.sh with the probe
/// [OutputProbe] and the scripted partner. Input text, separated by NUL:
/// preCICE XML, adapter YAML (empty to configure the probe interfaces),
/// participant, the configuration file name of the messages, the model name,
/// the output directory (empty for the default), the image directory and
/// type. Flags: 1 EnableOutput, 2 EnableVisualization, 4 compiled quirks, 8
/// initial data, 16 shadows, 32 write images, 64 SetVisualizationSettings
/// with `render_fps` (Hz), `camera` (0 Y, 1 Z vertical), the camera location
/// and target (m). `format` 0 NONE, 1 ASCII, 2 HDF5; `mode` 0 FRAMES, 1
/// SERIES; `fps` in Hz, times in s. Rows as in [precice_trace], with the
/// output frames (40, frame, time), the final switches (41, output,
/// visualize, database) and the render schedule (42, frame, time). The shared
/// byte buffer (`mesh_text`) then holds the terminal lines, NUL, the output
/// file, NUL, and the adapter after initialization as [describe] writes it
/// (empty for a rejected run); the last value of the result is its length in bytes. With
/// compiled quirks the output frame counter is shared by the runs of one
/// instance, as the function-static counter of the C++. Returns the number
/// of values, 0 for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn precice_output_trace(
    window: f64,
    end: f64,
    iterations: u32,
    step: f64,
    bodies: u32,
    flags: u32,
    format: u32,
    mode: u32,
    fps: f64,
    render_fps: f64,
    camera: u32,
    lx: f64,
    ly: f64,
    lz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> usize {
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, participant, file_name, model, output_dir, image_dir, image_type] = parts[..]
    else {
        return 0;
    };
    let iterations = iterations as usize;
    let bodies = bodies as usize;
    let passes = (end / window).ceil() * iterations as f64 * (window / step.min(window)).ceil();
    let format = match format {
        0 => OutputFormat::None,
        1 => OutputFormat::Ascii,
        2 => OutputFormat::Hdf5,
        _ => return 0,
    };
    let mode = match mode {
        0 => OutputMode::Frames,
        1 => OutputMode::Series,
        _ => return 0,
    };
    let vertical = match camera {
        0 => 'Y',
        1 => 'Z',
        _ => return 0,
    };
    if flags >= 128 || passes.is_nan() || passes > MAX_PASSES || bodies > MAX_BODIES {
        return 0;
    }
    let script = Script::reference(window, end, iterations, flags & 8 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let options = ProbeOptions {
        participant: participant.to_owned(),
        interfaces: matches!(participant, "Solid" | "Fluid"),
        step,
        bodies,
        ..ProbeOptions::default()
    };
    let mut probe = OutputProbe::new(options, trace.clone());
    let mut lines = String::new();
    let mut file = Vec::new();
    let mut description = String::new();
    let result = (|| {
        let mut adapter = Adapter::new_verbose(xml, model, file_name)?;
        let run = (|| -> Result<(), crate::precice::Error> {
            if yaml.is_empty() {
                probe.configure(&mut adapter)?;
            } else {
                adapter.read_configuration_yaml(yaml)?;
            }
            adapter.enable_output(flags & 1 != 0);
            if !output_dir.is_empty() {
                adapter.set_output_dir(output_dir)?;
            }
            adapter.set_output(format, mode, fps)?;
            adapter.enable_visualization(flags & 2 != 0);
            if flags & 64 != 0 {
                adapter.set_visualization(
                    render_fps,
                    vertical,
                    Vec3::new(lx, ly, lz),
                    Vec3::new(tx, ty, tz),
                    flags & 16 != 0,
                    flags & 32 != 0,
                    image_dir,
                    image_type,
                )?;
            }
            adapter.set_compiled_quirks(flags & 4 != 0);
            adapter.initialize(partner, &mut probe)?;
            description = describe(&adapter);
            adapter.run(&mut probe, MAX_PASSES as usize)?;
            adapter.finalize(&mut probe)?;
            let db = adapter.output_file().transpose()?;
            let flag = |b: bool| f64::from(u8::from(b));
            trace.borrow_mut().push(vec![
                41.,
                flag(adapter.output_enabled()),
                flag(adapter.visualization_enabled()),
                flag(db.is_some()),
            ]);
            for r in adapter.render_frames() {
                trace.borrow_mut().push(vec![42., r.frame as f64, r.time]);
            }
            file = db.map(|(_, bytes)| bytes).unwrap_or_default();
            Ok(())
        })();
        for line in adapter.messages() {
            lines.push_str(line);
            lines.push('\n');
        }
        run
    })();
    let mut out = Vec::new();
    for row in trace.borrow().iter() {
        out.push(row.len() as f64);
        out.extend_from_slice(row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let mut bytes = lines.into_bytes();
    bytes.push(0);
    bytes.extend(file);
    bytes.push(0);
    bytes.extend(description.into_bytes());
    out.push(bytes.len() as f64);
    INPUT.with(|slot| slot.replace(bytes));
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// Most coupling bodies and points of [precice_mbs_trace], most coupling
/// meshes and data blocks of its YAML, and most values of its trace: passes
/// times (blocks (4 + 3 vertices) + 16 bodies + 8), with the larger of the
/// body and point counts as vertices, bounds the trace. With the data blocks
/// and the copy of the result the largest run stays below 96 MiB.
const MAX_MBS_BODIES: usize = 16;
const MAX_MBS_POINTS: usize = 4096;
const MAX_MBS_MESHES: usize = 8;
const MAX_MBS_BLOCKS: usize = 64;
const MAX_MBS_VALUES: f64 = 3e6;

/// One body of [precice_mbs_trace]: mass (kg), principal inertia (kg m²),
/// COM frame in the reference frame and reference frame in the world (each
/// a position, a rotation axis and an angle in rad), COM velocity and
/// angular velocity in world axes, then the coupling points.
fn mbs_body(words: &mut impl Iterator<Item = f64>) -> Option<(crate::physics::Body, Vec<Vec3>)> {
    use crate::math::{Frame, Quat};
    let mut n = [0.; 25];
    for x in n.iter_mut() {
        *x = words.next()?;
    }
    let v = |i: usize| Vec3::new(n[i], n[i + 1], n[i + 2]);
    let frame = |i: usize| -> Option<Frame> {
        let (axis, angle) = (v(i + 3), n[i + 6]);
        let length = axis.norm();
        (length.is_normal() && angle.is_finite())
            .then(|| Frame::new(v(i), Quat::from_axis_angle(axis * (1. / length), angle)))
    };
    let (mass, inertia, velocity, angular) = (n[0], v(1), v(18), v(21));
    let count = n[24];
    if !(0. ..=MAX_MBS_POINTS as f64).contains(&count) || count.fract() != 0. {
        return None;
    }
    let mut points = Vec::with_capacity(count as usize);
    for _ in 0..count as usize {
        points.push(Vec3::new(words.next()?, words.next()?, words.next()?));
    }
    if !(inertia.x > 0. && inertia.y > 0. && inertia.z > 0. && inertia.is_finite())
        || !velocity.is_finite()
        || !angular.is_finite()
    {
        return None;
    }
    let mut body = crate::physics::Body::new(mass, Vec3::ZERO).ok()?;
    body.inertia = inertia;
    body.set_com_to_reference(frame(4)?).ok()?;
    body.set_reference_to_world(frame(11)?).ok()?;
    body.velocity = velocity;
    body.angular_velocity = angular;
    Some((body, points))
}

thread_local! {
    /// The BEMIO file of the next [precice_mbs_trace].
    static MBS_FILE: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

/// Largest BEMIO file of [precice_mbs_file], in bytes.
const MAX_MBS_FILE: usize = 16 << 20;
/// Most revolute joints of [precice_mbs_trace].
const MAX_MBS_JOINTS: usize = 16;

/// Keeps the input buffer as the BEMIO file of the next [precice_mbs_trace],
/// which takes its added mass. Returns its length, 0 for an empty or too
/// large file (the one kept before stays).
#[no_mangle]
pub extern "C" fn precice_mbs_file() -> usize {
    INPUT.with_borrow(|bytes| {
        if bytes.is_empty() || bytes.len() > MAX_MBS_FILE {
            return 0;
        }
        MBS_FILE.replace(bytes.clone());
        bytes.len()
    })
}

/// The added mass and the joints of [precice_mbs_trace]: the axes of the
/// coefficients (0 inertial, 1 body), the number of baseline blocks (-1 for
/// none, -2 for the file of [precice_mbs_file]) and their 36 `bodies` numbers
/// each, the number of reference points and the points (m), the number of
/// ChLinkLockRevolute joints and each as two body indexes and a world frame
/// (position, axis, angle in rad) whose Z is the hinge.
struct MbsLoads {
    frame: crate::precice::AddedMassFrame,
    file: bool,
    blocks: Option<Vec<Vec<f64>>>,
    points: Vec<Vec3>,
    joints: Vec<(usize, usize, crate::math::Frame)>,
}

fn mbs_loads(text: &str, bodies: usize) -> Option<MbsLoads> {
    use crate::math::{Frame, Quat};
    use crate::precice::AddedMassFrame;
    let numbers: Option<Vec<f64>> = text
        .split_whitespace()
        .map(|w| w.parse::<f64>().ok().filter(|v| v.is_finite()))
        .collect();
    let mut words = numbers?.into_iter();
    let count = |v: f64, max: usize| {
        ((0. ..=max as f64).contains(&v) && v.fract() == 0.).then_some(v as usize)
    };
    let frame = match words.next()? {
        0. => AddedMassFrame::Inertial,
        1. => AddedMassFrame::Body,
        _ => return None,
    };
    let kind = words.next()?;
    let blocks = if kind == -1. || kind == -2. {
        None
    } else {
        let mut blocks = Vec::new();
        for _ in 0..count(kind, MAX_MBS_BODIES)? {
            let block: Vec<f64> = words.by_ref().take(36 * bodies).collect();
            if block.len() != 36 * bodies {
                return None;
            }
            blocks.push(block);
        }
        Some(blocks)
    };
    let vector = |words: &mut std::vec::IntoIter<f64>| {
        Some(Vec3::new(words.next()?, words.next()?, words.next()?))
    };
    let mut points = Vec::new();
    for _ in 0..count(words.next()?, MAX_MBS_BODIES)? {
        points.push(vector(&mut words)?);
    }
    let mut joints = Vec::new();
    for _ in 0..count(words.next()?, MAX_MBS_JOINTS)? {
        let a = count(words.next()?, bodies.checked_sub(1)?)?;
        let b = count(words.next()?, bodies - 1)?;
        let (position, axis) = (vector(&mut words)?, vector(&mut words)?);
        let (angle, length) = (words.next()?, axis.norm());
        if !length.is_normal() {
            return None;
        }
        let rotation = Quat::from_axis_angle(axis * (1. / length), angle);
        joints.push((a, b, Frame::new(position, rotation)));
    }
    words.next().is_none().then_some(MbsLoads {
        frame,
        file: kind == -2.,
        blocks,
        points,
        joints,
    })
}

/// Writes the row 18 of a step.
type BeamRow = Box<dyn Fn(&crate::physics::System, f64, &Trace)>;

/// The before-step (2) and after-step (5) rows of the generators for the
/// bodies `ids`, after the row that `beams` writes.
fn record_steps(
    mbs: &mut crate::precice::Mbs,
    trace: &Trace,
    ids: Vec<usize>,
    beams: Option<BeamRow>,
) {
    use crate::physics::System;
    let push = |v: &mut Vec<f64>, a: Vec3| v.extend([a.x, a.y, a.z]);
    let (t, before) = (trace.clone(), ids.clone());
    mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
        let mut v = vec![2., time];
        for b in before.iter().filter_map(|&i| s.body(i)) {
            let a = b.accumulator(0).unwrap_or_default();
            push(&mut v, a.force);
            push(&mut v, a.torque);
        }
        t.borrow_mut().push(v);
    })));
    let t = trace.clone();
    mbs.set_after_step(Some(Box::new(move |s: &mut System, time, step| {
        if let Some(beams) = &beams {
            beams(s, time, &t);
        }
        let mut v = vec![5., time, step];
        for b in ids.iter().filter_map(|&i| s.body(i)) {
            let r = b.reference_moving_frame().frame;
            push(&mut v, r.position);
            v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
            push(&mut v, b.velocity);
            push(&mut v, b.angular_velocity);
        }
        t.borrow_mut().push(v);
    })));
}

/// Whether the trace of a run stays in the budget of [MAX_MBS_VALUES].
fn mbs_budget(
    adapter: &Adapter<ScriptedPartner>,
    passes: f64,
    bodies: usize,
    points: usize,
) -> bool {
    let meshes = adapter.mesh_names();
    let blocks: usize = meshes
        .iter()
        .map(|m| adapter.read_names(m).len() + adapter.write_names(m).len())
        .sum();
    let vertices = points.max(bodies) as f64;
    let values = passes * (blocks as f64 * (4. + 3. * vertices) + 16. * bodies as f64 + 8.);
    meshes.len() <= MAX_MBS_MESHES && blocks <= MAX_MBS_BLOCKS && values <= MAX_MBS_VALUES
}

/// The rows of a run, each after its length, and the row [99, error code] of
/// a rejected one.
fn flat_rows(trace: &Trace, error: Option<crate::precice::Error>) -> Vec<f64> {
    let mut out = Vec::new();
    for row in trace.borrow_mut().drain(..) {
        out.push(row.len() as f64);
        out.extend_from_slice(&row);
    }
    if let Some(error) = error {
        out.extend([2., 99., error as u32 as f64]);
    }
    out
}

/// Most files of [precice_mbs_yaml_file] and their bytes together.
const MAX_YAML_FILES: usize = 16;
const MAX_YAML_BYTES: usize = 32 << 20;

thread_local! {
    /// The files of the next [precice_mbs_yaml_trace] or
    /// [precice_tdpf_yaml_trace], by name.
    static YAML_FILES: RefCell<std::collections::BTreeMap<String, Vec<u8>>> =
        const { RefCell::new(std::collections::BTreeMap::new()) };
}

/// Keeps a file for the next [precice_mbs_yaml_trace],
/// [precice_tdpf_yaml_trace] or [precice_sph_yaml_trace]: the first `name_length` bytes of the input
/// buffer are the name that the YAML files give it, the rest its content. A
/// repeated name replaces the file. The input buffer is taken, not copied.
/// Returns the length of the content; 0, with the files unchanged, for an
/// empty name or content, a name that is not UTF-8, more than 16 files or
/// more than 32 MiB together.
#[no_mangle]
pub extern "C" fn precice_mbs_yaml_file(name_length: usize) -> usize {
    let mut bytes = INPUT.take();
    let Some((name, content)) = bytes.split_at_checked(name_length) else {
        return 0;
    };
    let Ok(name) = std::str::from_utf8(name).map(str::to_owned) else {
        return 0;
    };
    let size = content.len();
    if name.is_empty() || size == 0 {
        return 0;
    }
    YAML_FILES.with_borrow_mut(|files| {
        let others = files.iter().filter(|(n, _)| **n != name);
        let (count, total) = others.fold((0, 0), |(c, s), (_, b)| (c + 1, s + b.len()));
        if count >= MAX_YAML_FILES || total + size > MAX_YAML_BYTES {
            return 0;
        }
        bytes.drain(..name_length);
        files.insert(name, bytes);
        size
    })
}

/// The YAML constructor of ChPreciceAdapterMbs (Mbs::from_yaml) with the
/// scripted partner of precice-mbs-yaml.sh. Input text: preCICE XML, NUL,
/// the YAML file; the files that it names come from [precice_mbs_yaml_file]
/// and are taken by this call. Flags: 1 output enabled, 2 compiled quirks, 4
/// initial data, 8 a partner that asks for mesh edges (rows 17), 16 read
/// values scaled by 1e-5. The rows are those of [precice_mbs_trace] for the
/// coupling bodies; then [43, enforce_realtime]; the last value is the length of the
/// text of `mesh_text`: the names of the coupling bodies, one per line, NUL
/// and the output file. Returns the number of values, 0 for invalid input.
#[no_mangle]
pub extern "C" fn precice_mbs_yaml_trace(
    window: f64,
    end: f64,
    iterations: u32,
    flags: u32,
) -> usize {
    use crate::precice::{Mbs, YamlFiles};
    let files = YAML_FILES.take();
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let Some((xml, yaml)) = text.split_once('\0') else {
        return 0;
    };
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script {
        connectivity: flags & 8 != 0,
        scale: if flags & 16 != 0 { 1e-5 } else { 1. },
        ..Script::reference(window, end, iterations as usize, flags & 4 != 0)
    };
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    if flags >= 32 {
        return 0;
    }
    let (mut names, mut file) = (String::new(), Vec::new());
    let map: YamlFiles = files.iter().map(|(n, b)| (n.as_str(), &b[..])).collect();
    let loaded = Mbs::from_yaml::<ScriptedPartner>(xml, yaml, &map, flags & 2 != 0);
    drop(map);
    drop(files);
    let result = match loaded {
        Err(error) => Err(error),
        Ok((mut adapter, mut mbs)) => {
            let steps = (window / mbs.time_step().min(window)).ceil();
            let passes = (end / window).ceil() * iterations as f64 * steps;
            let ids = mbs.coupling_bodies();
            let (bodies, points) = (mbs.system().bodies().len(), mbs.num_points());
            if passes.is_nan()
                || passes > MAX_PASSES
                || bodies > MAX_MBS_BODIES
                || points > MAX_MBS_POINTS
                || !mbs_budget(&adapter, passes, ids.len(), points)
            {
                return 0;
            }
            for b in ids.iter().filter_map(|&i| mbs.system().body(i)) {
                names.push_str(&b.name());
                names.push('\n');
            }
            record_steps(&mut mbs, &trace, ids, None);
            adapter.enable_output(flags & 1 != 0);
            (|| {
                adapter.initialize(partner, &mut mbs)?;
                adapter.run(&mut mbs, MAX_PASSES as usize)?;
                adapter.finalize(&mut mbs)?;
                let db = adapter.output_file().transpose()?;
                file = db.map(|(_, bytes)| bytes).unwrap_or_default();
                let realtime = f64::from(u8::from(mbs.realtime()));
                trace.borrow_mut().push(vec![43., realtime]);
                Ok(())
            })()
        }
    };
    let mut out = flat_rows(&trace, result.err());
    let mut bytes = names.into_bytes();
    bytes.push(0);
    bytes.extend(file);
    out.push(bytes.len() as f64);
    INPUT.with(|slot| slot.replace(bytes));
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// ChPreciceAdapterMbs with the scripted partner of precice-mbs.sh. Input
/// text: preCICE XML, NUL, adapter YAML, NUL, then whitespace-separated
/// numbers: the body count and each body as [mbs_body] reads it, with the
/// point count before the points; optionally NUL and the numbers of
/// [MbsLoads], which can be empty, and NUL and the numbers of
/// [system_mesh::Meshes]. Flags: 1 frame acceleration y0 + slope t
/// along (dx, dy, dz), 2 compiled quirks, 4 initial data. Gravity in m/s²,
/// times in s. Rows as in [precice_trace], with the before-step (2) and
/// after-step (5) rows of the generator. Returns the number of values, 0
/// for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn precice_mbs_trace(
    window: f64,
    end: f64,
    iterations: u32,
    step: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    flags: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    y0: f64,
    slope: f64,
) -> usize {
    use crate::physics::System;
    use crate::precice::Mbs;
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let (xml, yaml, numbers, loads) = match parts[..] {
        [xml, yaml, numbers] => (xml, yaml, numbers, None),
        [xml, yaml, numbers, loads] | [xml, yaml, numbers, loads, _] => {
            (xml, yaml, numbers, Some(loads).filter(|l| !l.is_empty()))
        }
        _ => return 0,
    };
    let meshes = match parts.get(4).map(|t| system_mesh::Meshes::parse(t)) {
        Some(None) => return 0,
        Some(meshes) => meshes,
        None => None,
    };
    let passes = (end / window).ceil() * iterations as f64 * (window / step.min(window)).ceil();
    let gravity = Vec3::new(gx, gy, gz);
    if flags >= 8
        || passes.is_nan()
        || passes > MAX_PASSES
        || !gravity.is_finite()
        || ![dx, dy, dz, y0, slope].iter().all(|v| v.is_finite())
    {
        return 0;
    }
    let mut words = numbers
        .split_whitespace()
        .map(|w| w.parse::<f64>().unwrap_or(f64::NAN));
    let count = words.next().unwrap_or(f64::NAN);
    if !(0. ..=MAX_MBS_BODIES as f64).contains(&count) || count.fract() != 0. {
        return 0;
    }
    let mut system = System::new(gravity);
    let mut points = Vec::new();
    let mut total = 0;
    for _ in 0..count as usize {
        let Some((body, p)) = mbs_body(&mut words) else {
            return 0;
        };
        total += p.len();
        if total > MAX_MBS_POINTS {
            return 0;
        }
        system.add_body(body);
        points.push(p);
    }
    if words.next().is_some() {
        return 0;
    }
    let loads = match loads.map(|t| mbs_loads(t, points.len())) {
        Some(None) => return 0,
        Some(loads) => loads,
        None => None,
    };
    for &(a, b, frame) in loads.iter().flat_map(|l| &l.joints) {
        let Some(joint) = crate::joints::Joint::lock_revolute(a, b, frame, system.bodies()) else {
            return 0;
        };
        system.joints.push(joint);
    }
    let mut script = Script::reference(window, end, iterations as usize, flags & 4 != 0);
    let (mut nodes, mut turns) = (0, 0);
    if let Some(m) = &meshes {
        (nodes, turns) = m.node_counts();
        m.configure(&mut script);
        if m.add_to(&mut system).is_none() {
            return 0;
        }
    }
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let Ok(mut mbs) = Mbs::new(system, step) else {
        return 0;
    };
    let Ok(mut adapter) = Adapter::<ScriptedPartner>::new(xml, "model_MBS") else {
        return 0;
    };
    if adapter.read_configuration_yaml(yaml).is_err() {
        return 0;
    }
    // A row 18 has as many values as the row of a body for two of its nodes.
    let rows = points.len() + turns.div_ceil(2);
    if !mbs_budget(&adapter, passes, rows, total.max(nodes)) {
        return 0;
    }
    mbs.set_compiled_quirks(flags & 2 != 0);
    let ids: Vec<usize> = (0..points.len()).collect();
    let beams = meshes.as_ref().map(|m| Box::new(m.beam_row()) as BeamRow);
    record_steps(&mut mbs, &trace, ids.clone(), beams);
    let result = (|| {
        if let Some(m) = &meshes {
            m.couple(&mut mbs)?;
        }
        adapter.set_compiled_quirks(flags & 2 != 0);
        for (body, p) in ids.iter().zip(&points) {
            mbs.add_coupling_body(*body, p)?;
        }
        if let Some(l) = &loads {
            if l.file {
                MBS_FILE.with_borrow(|bytes| mbs.set_added_mass_file(bytes))?;
            } else if let Some(blocks) = &l.blocks {
                mbs.set_added_mass_blocks(blocks)?;
            }
            mbs.set_added_mass_frame(l.frame)?;
            mbs.set_added_mass_reference_points(&l.points)?;
        }
        if flags & 1 != 0 {
            adapter.set_frame_acceleration(
                Vec3::new(dx, dy, dz),
                Box::new(move |t: f64| y0 + slope * t),
            )?;
        }
        adapter.initialize(partner, &mut mbs)?;
        adapter.run(&mut mbs, MAX_PASSES as usize)?;
        adapter.finalize(&mut mbs)
    })();
    let out = flat_rows(&trace, result.err());
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// The YAML constructor of ChPreciceAdapterTdpf (Tdpf::from_yaml) with the
/// scripted partner of precice-tdpf-yaml.sh. Input text: preCICE XML, NUL,
/// the YAML file; the files that it names come from [precice_mbs_yaml_file]
/// and are taken by this call. Flags: 1 output enabled, 2 compiled quirks, 4
/// initial data. The rows are those of [precice_trace]; then [43, bodies,
/// wave mesh update frequency in Hz, range minimum and maximum]; the last
/// value is the length of the text of `mesh_text`: the model name, a line
/// end, the color type and map of the wave mesh, one per line, NUL and the
/// output file. Returns the number of values, 0 for invalid input.
#[no_mangle]
pub extern "C" fn precice_tdpf_yaml_trace(
    window: f64,
    end: f64,
    iterations: u32,
    flags: u32,
) -> usize {
    use crate::precice::{Tdpf, YamlFiles};
    let files = YAML_FILES.take();
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let Some((xml, yaml)) = text.split_once('\0') else {
        return 0;
    };
    let passes = (end / window).ceil() * iterations as f64;
    if flags >= 8 || passes.is_nan() || passes > MAX_TDPF_PASSES {
        return 0;
    }
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(window, end, iterations as usize, flags & 4 != 0);
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let (mut names, mut file) = (String::new(), Vec::new());
    let map: YamlFiles = files.iter().map(|(n, b)| (n.as_str(), &b[..])).collect();
    let loaded = Tdpf::from_yaml::<ScriptedPartner>(xml, yaml, &map, flags & 2 != 0);
    drop(map);
    drop(files);
    let result = match loaded {
        Err(error) => Err(error),
        Ok((mut adapter, mut tdpf)) => {
            if !mbs_budget(&adapter, passes, tdpf.num_bodies(), 0) {
                return 0;
            }
            let visual = tdpf.visualization_settings().clone();
            names = format!(
                "{}\n{}\n{}",
                adapter.model_name(),
                visual.color_type,
                visual.color_map
            );
            adapter.enable_output(flags & 1 != 0);
            (|| {
                adapter.initialize(partner, &mut tdpf)?;
                adapter.run(&mut tdpf, MAX_TDPF_PASSES as usize)?;
                adapter.finalize(&mut tdpf)?;
                let db = adapter.output_file().transpose()?;
                file = db.map(|(_, bytes)| bytes).unwrap_or_default();
                let bodies = tdpf.num_bodies() as f64;
                let [low, high] = visual.range;
                trace
                    .borrow_mut()
                    .push(vec![43., bodies, visual.update_fps, low, high]);
                Ok(())
            })()
        }
    };
    let mut out = flat_rows(&trace, result.err());
    let mut bytes = names.into_bytes();
    bytes.push(0);
    bytes.extend(file);
    out.push(bytes.len() as f64);
    INPUT.with(|slot| slot.replace(bytes));
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// Most coupling passes of [precice_sph_yaml_trace] on the SPH driver.
const MAX_SPH_PASSES: f64 = 200.;

/// The YAML constructor of ChPreciceAdapterSph (Sph::from_yaml) with the
/// scripted partner of precice-sph.sh. Input text: preCICE XML, NUL, the
/// YAML file; the files that it names come from [precice_mbs_yaml_file] and
/// are taken by this call. Flags: 1 output enabled, 2 compiled quirks, 4
/// initial data, 8 the scripted fluid of precice-sph-mock.hpp (steps of
/// 0.04 s) in place of the SPH driver, 16 with it a frame acceleration
/// 0.5 + 4 t along (1, 0, 1). The rows are those of the generator; then
/// [43, bodies, cable meshes, fluid particles]; the last value is the length
/// of the text of `mesh_text`: the model name, NUL and the output file.
/// Returns the number of values, 0 for invalid input.
#[no_mangle]
pub extern "C" fn precice_sph_yaml_trace(
    window: f64,
    end: f64,
    iterations: u32,
    flags: u32,
) -> usize {
    use crate::precice::{ScriptedFluid, Sph, YamlFiles};
    let files = YAML_FILES.take();
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let Some((xml, yaml)) = text.split_once('\0') else {
        return 0;
    };
    let scripted = flags & 8 != 0;
    if flags >= 32 || (flags & 16 != 0 && !scripted) {
        return 0;
    }
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(window, end, iterations as usize, flags & 4 != 0);
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let map: YamlFiles = files.iter().map(|(n, b)| (n.as_str(), &b[..])).collect();
    let quirks = flags & 2 != 0;
    let (mut name, mut file) = (String::new(), Vec::new());
    let result = if scripted {
        (|| {
            let mut adapter = Adapter::<ScriptedPartner>::new(xml, "scripted")?;
            adapter.read_configuration_yaml(yaml)?;
            if flags & 16 != 0 {
                let ramp = Box::new(|t: f64| 0.5 + 4. * t);
                adapter.set_frame_acceleration(Vec3::new(1., 0., 1.), ramp)?;
            }
            let mut sph = Sph::new(ScriptedFluid::new(trace.clone()), 0.04)?;
            sph.add_yaml_solids(&adapter, yaml, &map, quirks)?;
            run_sph(
                partner,
                adapter,
                sph,
                flags,
                (window, end, iterations),
                &trace,
                0,
            )
        })()
    } else {
        Sph::from_yaml::<ScriptedPartner>(xml, yaml, &map, quirks).and_then(|(a, s, _)| {
            let particles = s.fluid().system().map_or(0, |s| s.num_fluid());
            run_sph(
                partner,
                a,
                s,
                flags,
                (window, end, iterations),
                &trace,
                particles,
            )
        })
    };
    let error = match result {
        Ok(None) => return 0,
        Ok(Some((n, f))) => {
            (name, file) = (n, f);
            None
        }
        Err(error) => Some(error),
    };
    let mut out = flat_rows(&trace, error);
    let mut bytes = name.into_bytes();
    bytes.push(0);
    bytes.extend(file);
    out.push(bytes.len() as f64);
    INPUT.with(|slot| slot.replace(bytes));
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}

/// Runs the participant of [precice_sph_yaml_trace] to the end: the model
/// name and the output file, or `None` for a run above the limits.
fn run_sph<F: crate::precice::SphFluid>(
    partner: ScriptedPartner,
    mut adapter: Adapter<ScriptedPartner>,
    mut sph: crate::precice::Sph<F>,
    flags: u32,
    (window, end, iterations): (f64, f64, u32),
    trace: &Trace,
    particles: usize,
) -> Result<Option<(String, Vec<u8>)>, crate::precice::Error> {
    let steps = (window / sph.time_step().min(window)).ceil();
    let passes = (end / window).ceil() * iterations as f64 * steps;
    let most = if particles == 0 {
        MAX_PASSES
    } else {
        MAX_SPH_PASSES
    };
    let meshes = sph.coupling_meshes();
    let nodes: usize = meshes.iter().map(|m| m.nodes.len()).sum();
    let (bodies, count) = (sph.num_bodies(), meshes.len());
    // A state row has 19 values per body and 9 per node.
    let states = passes * (19. * bodies as f64 + 9. * nodes as f64);
    if passes.is_nan()
        || passes > most
        || states > MAX_MBS_VALUES
        || !mbs_budget(&adapter, passes, bodies, nodes)
    {
        return Ok(None);
    }
    adapter.enable_output(flags & 1 != 0);
    adapter.initialize(partner, &mut sph)?;
    adapter.run(&mut sph, MAX_PASSES as usize)?;
    adapter.finalize(&mut sph)?;
    let db = adapter.output_file().transpose()?;
    trace
        .borrow_mut()
        .push(vec![43., bodies as f64, count as f64, particles as f64]);
    let file = db.map(|(_, bytes)| bytes).unwrap_or_default();
    Ok(Some((adapter.model_name().to_owned(), file)))
}

/// Most coupling passes of [precice_tdpf_trace]. Its trace holds at most
/// passes times (blocks (4 + 3 bodies) + 36 bodies + 8) values, bounded by
/// the budget of [precice_mbs_trace].
const MAX_TDPF_PASSES: f64 = 2000.;

/// ChPreciceAdapterTdpf on the hydrodynamic model of `tdpf_hydro_init`,
/// with the scripted partner of precice-tdpf.sh. Input text: preCICE XML,
/// NUL, adapter YAML, NUL, then the initial reference frame of each body
/// (position in m, rotation axis and angle in rad), whitespace-separated.
/// Flags: 1 initial data. Rows as in [precice_trace].
/// Returns the number of values, 0 for invalid input or without a model.
#[no_mangle]
pub extern "C" fn precice_tdpf_trace(window: f64, end: f64, iterations: u32, flags: u32) -> usize {
    use crate::math::{Frame, Quat};
    use crate::precice::Tdpf;
    let Some(model) = super::tdpf::HYDRO.with_borrow(|m| m.clone()) else {
        return 0;
    };
    let text = INPUT.with_borrow(|b| {
        (b.len() <= MAX_TEXT)
            .then(|| String::from_utf8(b.clone()).ok())
            .flatten()
    });
    let Some(text) = text else { return 0 };
    let parts: Vec<&str> = text.split('\0').collect();
    let [xml, yaml, numbers] = parts[..] else {
        return 0;
    };
    let passes = (end / window).ceil() * iterations as f64;
    if flags >= 2 || passes.is_nan() || passes > MAX_TDPF_PASSES {
        return 0;
    }
    let words: Vec<f64> = numbers
        .split_whitespace()
        .map(|w| w.parse::<f64>().unwrap_or(f64::NAN))
        .collect();
    if words.len() != 7 * model.bodies() {
        return 0;
    }
    let mut tdpf = Tdpf::new(model);
    for w in words.as_chunks::<7>().0 {
        let axis = Vec3::new(w[3], w[4], w[5]);
        let length = axis.norm();
        if !length.is_normal() || !w[6].is_finite() {
            return 0;
        }
        let rotation = Quat::from_axis_angle(axis * (1. / length), w[6]);
        if tdpf
            .add_coupling_body(Frame::new(Vec3::new(w[0], w[1], w[2]), rotation))
            .is_err()
        {
            return 0;
        }
    }
    let script = Script::reference(window, end, iterations as usize, flags & 1 != 0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let Some(partner) = ScriptedPartner::new(script, trace.clone()) else {
        return 0;
    };
    let Ok(mut adapter) = Adapter::<ScriptedPartner>::new(xml, "model_TDPF") else {
        return 0;
    };
    if adapter.read_configuration_yaml(yaml).is_err() {
        return 0;
    }
    let meshes = adapter.mesh_names();
    let blocks: usize = meshes
        .iter()
        .map(|m| adapter.read_names(m).len() + adapter.write_names(m).len())
        .sum();
    let bodies = tdpf.num_bodies() as f64;
    let values = passes * (blocks as f64 * (4. + 3. * bodies) + 36. * bodies + 8.);
    if meshes.len() > MAX_MBS_MESHES || blocks > MAX_MBS_BLOCKS || values > MAX_MBS_VALUES {
        return 0;
    }
    let result = (|| {
        adapter.initialize(partner, &mut tdpf)?;
        adapter.run(&mut tdpf, MAX_TDPF_PASSES as usize)?;
        adapter.finalize(&mut tdpf)
    })();
    let mut out = Vec::new();
    for row in trace.borrow_mut().drain(..) {
        out.push(row.len() as f64);
        out.extend_from_slice(&row);
    }
    if let Err(error) = result {
        out.extend([2., 99., error as u32 as f64]);
    }
    let len = out.len();
    DATA.with(|slot| slot.replace(out));
    len
}
