//! Replay of src/tests/rust/precice-output.sh: the terminal messages of the
//! verbose ChPreciceAdapter, its output frames and the ASCII output file.
use chrono_rs::math::Vec3;
use chrono_rs::precice::{
    reset_compiled_frame_counters, Adapter, DataBlock, Error, Mesh, OutputFormat, OutputMode,
    OutputProbe, OutputSettings, ProbeOptions, Scheme, Script, ScriptedPartner, Trace,
};
use std::cell::RefCell;
use std::rc::Rc;

const XML_SERIAL: &str = include_str!("precice/serial.xml");
const XML_IMPLICIT: &str = include_str!("precice/implicit.xml");
const XML_ADDED_MASS: &str = include_str!("precice/added-mass.xml");
const YAML: &str = include_str!("precice/solid.yaml");
const CSV: &str = include_str!("precice-output.csv");

/// One reference row: case, code, then numbers or one text (hexadecimal bytes).
enum Row {
    Numbers(usize, Vec<f64>),
    Text(usize, u32, String),
}

fn reference() -> Vec<Row> {
    CSV.lines()
        .map(|l| {
            let mut parts = l.splitn(3, ',');
            let case: usize = parts.next().unwrap().parse().unwrap();
            let code: u32 = parts.next().unwrap().parse().unwrap();
            let rest = parts.next().unwrap_or("");
            if code == 50 || code == 51 {
                let bytes: Vec<u8> = (0..rest.len())
                    .step_by(2)
                    .map(|k| u8::from_str_radix(&rest[k..k + 2], 16).unwrap())
                    .collect();
                Row::Text(case, code, String::from_utf8(bytes).unwrap())
            } else {
                let mut v = vec![f64::from(code)];
                v.extend(
                    rest.split(',')
                        .filter(|s| !s.is_empty())
                        .map(|s| s.parse::<f64>().unwrap()),
                );
                Row::Numbers(case, v)
            }
        })
        .collect()
}

#[derive(Clone)]
struct Options {
    participant: &'static str,
    yaml: bool,
    step: f64,
    bodies: usize,
    format: OutputFormat,
    mode: OutputMode,
    fps: f64,
    output: bool,
    visualize: bool,
}

const SOLID: Options = Options {
    participant: "Solid",
    yaml: false,
    step: 0.04,
    bodies: 0,
    format: OutputFormat::Ascii,
    mode: OutputMode::Frames,
    fps: 20.,
    output: true,
    visualize: false,
};

fn case(id: usize) -> (&'static str, &'static str, Options, Script) {
    let s = Script::reference;
    match id {
        0 | 5 => ("serial.xml", XML_SERIAL, SOLID, s(0.1, 0.3, 1, true)),
        1 => (
            "implicit.xml",
            XML_IMPLICIT,
            Options {
                yaml: true,
                step: 0.05,
                mode: OutputMode::Series,
                fps: 50.,
                ..SOLID
            },
            s(0.1, 0.2, 3, false),
        ),
        2 => (
            "added-mass.xml",
            XML_ADDED_MASS,
            Options {
                bodies: 2,
                step: 0.1,
                format: OutputFormat::None,
                ..SOLID
            },
            s(0.1, 0.2, 1, false),
        ),
        3 => (
            "added-mass.xml",
            XML_ADDED_MASS,
            Options {
                participant: "Fluid",
                bodies: 1,
                step: 1.,
                output: false,
                visualize: true,
                ..SOLID
            },
            s(0.1, 0.2, 1, true),
        ),
        _ => (
            "serial.xml",
            XML_SERIAL,
            Options {
                participant: "Ghost",
                ..SOLID
            },
            s(0.1, 0.3, 1, false),
        ),
    }
}

fn probe_options(o: &Options) -> ProbeOptions {
    ProbeOptions {
        participant: o.participant.to_owned(),
        interfaces: matches!(o.participant, "Solid" | "Fluid"),
        step: o.step,
        bodies: o.bodies,
        ..ProbeOptions::default()
    }
}

/// What one case produced: numeric rows, terminal lines, output file lines.
struct Produced {
    rows: Vec<Vec<f64>>,
    messages: Vec<String>,
    file: Vec<String>,
}

fn run(id: usize, quirks: bool) -> Produced {
    let (file_name, xml, o, script) = case(id);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut messages = Vec::new();
    let mut file = Vec::new();
    let result = (|| -> Result<(), Error> {
        let path = format!("rust/tests/precice/{file_name}");
        let mut adapter = Adapter::new_verbose(xml, "", &path)?;
        let mut probe = OutputProbe::new(probe_options(&o), trace.clone());
        let r = (|| {
            if o.yaml {
                adapter.read_configuration_yaml(YAML)?;
            } else {
                probe.configure(&mut adapter)?;
            }
            adapter.enable_output(o.output);
            adapter.set_output_dir(&format!("case{id}"))?;
            adapter.set_output(o.format, o.mode, o.fps)?;
            adapter.enable_visualization(o.visualize);
            adapter.set_compiled_quirks(quirks);
            let partner =
                ScriptedPartner::new(script.clone(), trace.clone()).ok_or(Error::InvalidInput)?;
            adapter.initialize(partner, &mut probe)?;
            adapter.run(&mut probe, 1000)?;
            adapter.finalize(&mut probe)?;
            trace.borrow_mut().push(vec![
                41.,
                f64::from(u8::from(adapter.output_enabled())),
                f64::from(u8::from(adapter.visualization_enabled())),
                f64::from(u8::from(adapter.output_file().is_some())),
            ]);
            if let Some(f) = adapter.output_file() {
                let (name, bytes) = f?;
                assert!(
                    name.ends_with(&format!("case{id}/mbs_results.FRAMES.txt"))
                        || name.ends_with("SERIES.txt")
                );
                file = String::from_utf8(bytes)
                    .unwrap()
                    .lines()
                    .map(str::to_owned)
                    .collect();
            }
            Ok(())
        })();
        messages = adapter.messages().to_vec();
        r
    })();
    if result.is_err() {
        trace.borrow_mut().push(vec![99.]);
    }
    let rows = trace.borrow().clone();
    Produced {
        rows,
        messages,
        file,
    }
}

fn compare(id: usize, reference: &[Row], got: &Produced, numbers: bool) {
    // Times, states and data are short sums of the same terms (below 3000):
    // allow the last bits of a few additions.
    const TOL: f64 = 1e-12;
    let rows: Vec<&Vec<f64>> = reference
        .iter()
        .filter_map(|r| match r {
            Row::Numbers(c, v) if *c == id => Some(v),
            _ => None,
        })
        .collect();
    let text = |code| -> Vec<&str> {
        reference
            .iter()
            .filter_map(|r| match r {
                Row::Text(c, k, t) if *c == id && *k == code => Some(t.as_str()),
                _ => None,
            })
            .collect()
    };
    if numbers {
        assert_eq!(rows.len(), got.rows.len(), "case {id}: numeric row count");
        for (k, (e, a)) in rows.iter().zip(&got.rows).enumerate() {
            assert_eq!(e.len(), a.len(), "case {id} row {k}: {e:?} vs {a:?}");
            for (x, y) in e.iter().zip(a) {
                assert!(
                    (x - y).abs() <= TOL * x.abs().max(1.),
                    "case {id} row {k}: {e:?} vs {a:?}"
                );
            }
        }
    }
    assert_eq!(text(50), got.messages, "case {id}: terminal lines");
    assert_eq!(text(51), got.file, "case {id}: output file");
}

/// The compiled adapter: the function-static frame counter of Output carries
/// from one adapter to the next (case 1 goes on at frame 6, case 5 writes no frame) and the
/// cumulative "Write data"/"Read data" message is printed once per mesh.
/// OnWriteOutput is `on_write_output` of [OutputProbe]: rows 40 and the file.
#[test]
fn compiled_messages_and_frames_match_the_reference() {
    let reference = reference();
    reset_compiled_frame_counters();
    let mut frames = 0;
    for id in 0..6 {
        let got = run(id, true);
        compare(id, &reference, &got, true);
        frames += got.rows.iter().filter(|r| r[0] == 40.).count();
    }
    assert_eq!(
        frames, 13,
        "6 frames of case 0 and 7 of the implicit case, repeated by its passes"
    );
}

/// The documented adapter: every adapter counts its own frames, so case 5
/// writes the frames of case 0 again, and each data message is printed once.
#[test]
fn documented_frames_restart_with_each_adapter() {
    let reference = reference();
    let first = run(0, false);
    // Output frames and the file are those of the compiled first adapter.
    let frames = |p: &Produced| -> Vec<Vec<f64>> {
        p.rows.iter().filter(|r| r[0] == 40.).cloned().collect()
    };
    let expected: Vec<Vec<f64>> = reference
        .iter()
        .filter_map(|r| match r {
            Row::Numbers(0, v) if v[0] == 40. => Some(v.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(frames(&first), expected);
    let again = run(5, false);
    assert_eq!(frames(&again), expected);
    assert_eq!(first.file, again.file);
    // One "Write data" block per write, not one per mesh.
    let writes = first
        .messages
        .iter()
        .filter(|m| m.ends_with("Write data"))
        .count();
    let prepares = first
        .messages
        .iter()
        .filter(|m| m.ends_with("Prepare write data"))
        .count();
    assert_eq!(writes, prepares);
    let compiled = reference
        .iter()
        .filter(|r| matches!(r, Row::Text(0, 50, t) if t.ends_with("Write data") && !t.ends_with("Prepare write data")))
        .count();
    assert_eq!(compiled, 2 * prepares);
}

/// Refused settings leave the adapter unchanged; a quiet adapter prints nothing.
#[test]
fn invalid_output_settings_are_refused() {
    let mut adapter = Adapter::<ScriptedPartner>::new(XML_SERIAL, "").unwrap();
    assert!(adapter.messages().is_empty());
    // RegisterMesh of a mesh without interface: the C++ only asserts m_interfaces_created.
    assert_eq!(
        adapter.register_mesh("SolidMesh", &[Vec3::ZERO]),
        Err(Error::State)
    );
    let before = adapter.output_settings().clone();
    for fps in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            adapter.set_output(OutputFormat::Ascii, OutputMode::Frames, fps),
            Err(Error::InvalidInput)
        );
    }
    let bad = OutputSettings {
        format: "XML",
        ..before.clone()
    };
    assert!(adapter.set_output_settings(&bad).is_err());
    assert_eq!(adapter.output_settings(), &before);
    let dir = adapter.output_dir().to_owned();
    assert!(adapter.set_output_dir("").is_err());
    assert!(adapter
        .set_output_dir(&"d".repeat(chrono_rs::precice::MAX_PATH + 1))
        .is_err());
    assert!(adapter.set_output_dir("a\0b").is_err());
    assert_eq!(adapter.output_dir(), dir);
    assert!(adapter
        .set_output_dir(&"d".repeat(chrono_rs::precice::MAX_PATH))
        .is_ok());
    assert!(Adapter::<ScriptedPartner>::new_verbose(
        XML_SERIAL,
        "",
        &"p".repeat(chrono_rs::precice::MAX_PATH + 1)
    )
    .is_err());
    // write_output without a format: the C++ dereferences a null database.
    let mut probe = OutputProbe::new(probe_options(&SOLID), Rc::new(RefCell::new(Vec::new())));
    let mut quiet = Adapter::<ScriptedPartner>::new(XML_SERIAL, "").unwrap();
    assert_eq!(quiet.write_output(&mut probe, 0, 0.), Err(Error::State));
    assert!(quiet.output_file().is_none());
}

/// SetVisualizationSettings with rendering: the schedule of Render (frames at
/// times k / render_fps; the C++ draws them in a VSG window) and the image
/// directory `<output dir>/images`; invalid settings are refused unchanged.
/// A direct WriteOutput creates the database and asks the solver for the frame.
#[test]
fn visualization_schedule_and_direct_output() {
    let (_, xml, o, script) = case(0);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter = Adapter::new(xml, "").unwrap();
    let mut probe = OutputProbe::new(probe_options(&o), trace.clone());
    probe.configure(&mut adapter).unwrap();
    adapter.set_verbose(true);
    assert!(adapter.verbose());
    let settings = adapter.visualization_settings().clone();
    for (fps, vertical) in [(0., 'Y'), (f64::NAN, 'Y'), (10., 'X')] {
        assert_eq!(
            adapter.set_visualization(
                fps,
                vertical,
                Vec3::X,
                Vec3::ZERO,
                false,
                true,
                "img",
                "png"
            ),
            Err(Error::InvalidInput)
        );
    }
    let mut bad = settings.clone();
    bad.camera_target = Vec3::new(f64::NAN, 0., 0.);
    assert_eq!(
        adapter.set_visualization_settings(&bad),
        Err(Error::InvalidInput)
    );
    assert_eq!(adapter.visualization_settings(), &settings);
    adapter
        .set_visualization(
            10.,
            'Y',
            Vec3::new(0., 0., 3.),
            Vec3::ZERO,
            false,
            true,
            "img",
            "png",
        )
        .unwrap();
    adapter.enable_visualization(true);
    adapter.set_output_dir("out").unwrap();
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    adapter.initialize(partner, &mut probe).unwrap();
    assert_eq!(adapter.image_dir(), "out/images");
    assert!(adapter.visualization_enabled());
    adapter.run(&mut probe, 1000).unwrap();
    let times: Vec<(usize, f64)> = adapter
        .render_frames()
        .iter()
        .map(|r| (r.frame, r.time))
        .collect();
    // Render runs before each step at the loop times 0, 0.04, 0.08, 0.1, ...
    assert_eq!(times.first(), Some(&(0, 0.)));
    for (k, (frame, time)) in times.iter().enumerate() {
        assert_eq!(*frame, k);
        assert!(*time >= k as f64 / 10. - 1e-12);
    }
    assert_eq!(
        adapter.render_frames()[1].image.as_deref(),
        Some("out/images/img_00002.png")
    );
    // A direct WriteOutput, as the derived adapters call it.
    adapter
        .set_output(OutputFormat::Ascii, OutputMode::Series, 5.)
        .unwrap();
    adapter.write_output(&mut probe, 7, 1.5).unwrap();
    assert_eq!(trace.borrow().last().unwrap(), &vec![40., 7., 1.5]);
    let (name, bytes) = adapter.output_file().unwrap().unwrap();
    assert_eq!(name, "out/mbs_results.SERIES.txt");
    assert!(String::from_utf8(bytes).unwrap().contains("1.5"));
    assert_eq!(
        adapter.write_output(&mut probe, 8, f64::NAN),
        Err(Error::InvalidInput)
    );
}

/// The getters of ChPreciceAdapter after initialization, as the "Register
/// mesh" and "Coupling meshes and data" messages of the reference print
/// them; Output(time) and Render(time) called directly.
#[test]
fn getters_match_the_registration_messages() {
    let reference = reference();
    let lines: Vec<String> = reference
        .iter()
        .filter_map(|r| match r {
            Row::Text(1, 50, t) => Some(t.clone()),
            _ => None,
        })
        .collect();
    let (file_name, xml, o, script) = case(1);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter =
        Adapter::new_verbose(xml, "", &format!("rust/tests/precice/{file_name}")).unwrap();
    assert_eq!(adapter.config_file(), "rust/tests/precice/implicit.xml");
    assert_eq!(adapter.configuration().summary, lines[1..11]);
    adapter.set_model_name("flap");
    assert_eq!(adapter.model_name(), "flap");
    adapter.read_configuration_yaml(YAML).unwrap();
    assert!(
        !adapter.use_degrees(),
        "solid.yaml sets angle_degrees: false"
    );
    assert_eq!(adapter.files().root, ".");
    let mut probe = OutputProbe::new(probe_options(&o), trace.clone());
    let partner = ScriptedPartner::new(script, trace).unwrap();
    adapter.initialize(partner, &mut probe).unwrap();
    for mesh in adapter
        .mesh_names()
        .into_iter()
        .map(str::to_owned)
        .collect::<Vec<_>>()
    {
        let mesh = mesh.as_str();
        let at = lines
            .iter()
            .position(|l| l == &format!("[Solid] Register mesh '{mesh}'"))
            .unwrap();
        let kind = adapter.mesh_type(mesh).unwrap();
        assert_eq!(
            lines[at + 1].trim(),
            format!(
                "dimension:        {}",
                adapter.mesh_dimensions(mesh).unwrap()
            )
        );
        assert_eq!(
            lines[at + 2].trim(),
            format!("num. vertices:    {}", adapter.num_vertices(mesh).unwrap())
        );
        assert_eq!(
            lines[at + 3].trim(),
            format!("mesh type:        {}", kind.as_str())
        );
        let list = |names: &[String]| -> String {
            names
                .iter()
                .filter(|d| adapter.data_used(mesh, d) == Some(true))
                .map(|d| {
                    format!(
                        "'{d}' ({},{})  ",
                        adapter.data_dimensions(mesh, d).unwrap(),
                        adapter.data_type(mesh, d).unwrap().as_str()
                    )
                })
                .collect()
        };
        assert_eq!(
            lines[at + 4],
            format!(
                "        read interfaces:  {}",
                list(adapter.read_names(mesh))
            )
        );
        assert_eq!(
            lines[at + 5],
            format!(
                "        write interfaces: {}",
                list(adapter.write_names(mesh))
            )
        );
    }
    // CouplingMeshInfo, CouplingDataInfo, CouplingSchemeInfo and the added-mass flags.
    let mesh: &Mesh = adapter.mesh("SolidMesh").unwrap();
    let force: &DataBlock = &mesh.data["Force"];
    assert_eq!(
        (mesh.kind.as_str(), mesh.vertex_ids.len()),
        ("RIGID_BODY_REFS", 3)
    );
    assert_eq!(
        (force.kind.as_str(), force.used, force.values.len()),
        ("FORCES", true, 9)
    );
    let config = adapter.configuration();
    assert!(!config.added_mass && !config.dynamic_added_mass);
    let scheme: &Scheme = &config.schemes[0];
    assert_eq!(
        (scheme.kind.as_str(), scheme.serial, scheme.second.as_str()),
        ("serial-implicit", true, "Solid")
    );
    // WriteDataBlock after SetDataBlock, as a derived adapter writes one block.
    adapter
        .set_data_block("SolidMesh", "Displacement", &[0.5; 9])
        .unwrap();
    adapter
        .write_data_block("SolidMesh", "Displacement")
        .unwrap();
    assert_eq!(
        adapter.write_data_block("SolidMesh", "Ghost"),
        Err(Error::InvalidInput)
    );
    assert_eq!(adapter.max_time_step(), Some(0.1));
    assert!(adapter.is_coupling_ongoing());
    assert!(!adapter.is_time_window_complete());
    // Output(time) without output enabled for this adapter's format writes nothing;
    // with ASCII it writes frame 0 at once and the next at 0.1 s (10 Hz).
    adapter.enable_output(true);
    adapter
        .set_output(OutputFormat::Ascii, OutputMode::Frames, 10.)
        .unwrap();
    adapter.output(&mut probe, 0.).unwrap();
    adapter.output(&mut probe, 0.05).unwrap();
    adapter.output(&mut probe, 0.1).unwrap();
    assert_eq!(
        adapter.output(&mut probe, f64::NAN),
        Err(Error::InvalidInput)
    );
    let (_, bytes) = adapter.output_file().unwrap().unwrap();
    assert_eq!(
        String::from_utf8(bytes).unwrap().matches("Time:").count(),
        2
    );
    adapter.render(0.);
    assert!(adapter.render_frames().is_empty());
}

/// A refused Output(time) leaves the frame counter where it was; valid
/// settings objects are taken as given; HDF5 output names the file `.h5`.
#[test]
fn refused_output_keeps_the_frame_and_settings_objects_apply() {
    let (_, xml, o, script) = case(2);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter = Adapter::new(xml, "").unwrap();
    let mut probe = OutputProbe::new(probe_options(&o), trace.clone());
    probe.configure(&mut adapter).unwrap();
    adapter
        .set_output(OutputFormat::None, OutputMode::Frames, 10.)
        .unwrap();
    adapter
        .initialize(
            ScriptedPartner::new(script, trace.clone()).unwrap(),
            &mut probe,
        )
        .unwrap();
    // Format NONE: initialization turned output off; switched on again, the write is refused.
    assert!(!adapter.output_enabled());
    adapter.enable_output(true);
    assert_eq!(adapter.output(&mut probe, 0.), Err(Error::State));
    let settings = OutputSettings {
        format: "HDF5",
        mode: "FRAMES",
        fps: 10.,
    };
    adapter.set_output_settings(&settings).unwrap();
    assert_eq!(adapter.output_settings(), &settings);
    adapter.output(&mut probe, 0.).unwrap();
    assert_eq!(
        trace.borrow().last().unwrap(),
        &vec![40., 0., 0.],
        "frame 0 after the refusal"
    );
    let (name, bytes) = adapter.output_file().unwrap().unwrap();
    assert_eq!(name, "./mbs_results.FRAMES.h5");
    assert_eq!(&bytes[..4], b"\x89HDF");
    let mut vis = adapter.visualization_settings().clone();
    vis.render = true;
    vis.render_fps = 25.;
    vis.camera_vertical = 'Y';
    adapter.set_visualization_settings(&vis).unwrap();
    assert_eq!(adapter.visualization_settings(), &vis);
}

/// A refused InitializeSimulation (an unknown participant) restores the
/// switches that initialization changes: output with format NONE, rendering
/// and the image directory that `<output dir>/images` replaces.
#[test]
fn refused_initialization_restores_the_switches() {
    let (_, xml, o, script) = case(4);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter = Adapter::new(xml, "").unwrap();
    let mut probe = OutputProbe::new(probe_options(&o), trace.clone());
    adapter
        .set_visualization(10., 'Z', Vec3::X, Vec3::ZERO, false, true, "pics", "png")
        .unwrap();
    adapter.enable_visualization(true);
    adapter.enable_output(true);
    adapter
        .set_output(OutputFormat::None, OutputMode::Frames, 10.)
        .unwrap();
    adapter.set_output_dir("out").unwrap();
    let partner = ScriptedPartner::new(script, trace).unwrap();
    assert_eq!(
        adapter.initialize(partner, &mut probe),
        Err(Error::UnknownParticipant)
    );
    assert_eq!(adapter.image_dir(), "pics");
    assert!(adapter.visualization_enabled());
    assert!(adapter.output_enabled());
}

/// The documented adapter prints one "Write data" and one "Read data" block
/// per exchange also with a single coupling mesh (the Fluid of case 3).
#[test]
fn documented_data_messages_with_one_mesh() {
    let got = run(3, false);
    let count = |end: &str| got.messages.iter().filter(|m| m.ends_with(end)).count();
    let prepares = count("Prepare write data");
    assert!(prepares > 0);
    assert_eq!(count("] Write data"), prepares);
    assert_eq!(count("] Read data"), count("Process read data"));
}
