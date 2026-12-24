//! The YAML constructor of ChPreciceAdapterTdpf against the compiled adapter
//! and parser (src/tests/rust/precice-tdpf-yaml.sh, which lists the cases):
//! Tdpf::from_yaml with the fluid, the coupling bodies and the settings of
//! the file, and the empty OnWriteOutput. Rows and tolerance as in
//! precice_tdpf.rs.
use chrono_rs::precice::{
    reset_compiled_frame_counters, Adapter, Error, Script, ScriptedPartner, Tdpf, Trace, YamlFiles,
};
use std::cell::RefCell;
use std::rc::Rc;

const ROOT: &str = env!("CARGO_MANIFEST_DIR");
const TOL: f64 = 1e-11;

/// File, text, replacement and error of the rejected inputs, from case 1 on.
const BAD: [(&str, &str, &str, Error); 3] = [
    (
        "yaml-tdpf.yaml",
        "      location: [0, 0, -10.9]",
        "      place: [0, 0, -10.9]",
        Error::Yaml,
    ),
    ("yaml-tdpf.yaml", "  interfaces:", "  meshes:", Error::Yaml),
    (
        "yaml-tdpf-model.yaml",
        "h5_file: oswec.h5",
        "h5_file: absent.h5",
        Error::Model,
    ),
];

fn text(name: &str) -> String {
    std::fs::read_to_string(format!("{ROOT}/tests/precice/{name}")).unwrap()
}

/// Tdpf::from_yaml with `from` replaced by `to` in the file `name`.
fn load(name: &str, from: &str, to: &str) -> Result<(Adapter<ScriptedPartner>, Tdpf), Error> {
    load_with(name, from, to, true)
}

fn load_with(
    name: &str,
    from: &str,
    to: &str,
    quirks: bool,
) -> Result<(Adapter<ScriptedPartner>, Tdpf), Error> {
    let changed = |n: &str| {
        let t = text(n);
        if n != name {
            return t;
        }
        assert!(t.contains(from));
        t.replacen(from, to, 1)
    };
    let model = changed("yaml-tdpf-model.yaml");
    let solver = changed("yaml-tdpf-solver.yaml");
    let h5 = std::fs::read(format!("{ROOT}/../data/fsi-tdpf/oswec/oswec.h5")).unwrap();
    let files: YamlFiles = [
        ("yaml-tdpf-model.yaml", model.as_bytes()),
        ("yaml-tdpf-solver.yaml", solver.as_bytes()),
        ("oswec.h5", h5.as_slice()),
    ]
    .into();
    Tdpf::from_yaml(
        &text("tdpf.xml"),
        &changed("yaml-tdpf.yaml"),
        &files,
        quirks,
    )
}

#[test]
fn replay_matches_the_compiled_yaml_constructor() {
    let csv = std::fs::read_to_string(format!("{ROOT}/tests/precice-tdpf-yaml.csv")).unwrap();
    let mut cases = vec![Vec::new(); 4];
    for line in csv.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        cases[v[0] as usize].push(v[1..].to_vec());
    }
    reset_compiled_frame_counters();
    let (mut adapter, mut tdpf) = load("", "", "").unwrap();
    adapter.enable_output(true);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(0.1, 0.4, 1, true);
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    adapter.initialize(partner, &mut tdpf).unwrap();
    adapter.run(&mut tdpf, 100).unwrap();
    adapter.finalize(&mut tdpf).unwrap();
    // OnWriteOutput is empty: the database exists and holds nothing.
    let (name, bytes) = adapter.output_file().unwrap().unwrap();
    assert!(name.ends_with("mbs_results.FRAMES.txt"), "{name}");
    trace.borrow_mut().push(vec![41., 1., bytes.len() as f64]);
    let rows = trace.borrow();
    assert_eq!(rows.len(), cases[0].len());
    let mut worst = 0f64;
    for (a, b) in rows.iter().zip(&cases[0]) {
        assert_eq!(a.len(), b.len(), "{a:?} vs {b:?}");
        for (x, y) in a.iter().zip(b) {
            worst = worst.max((x - y).abs() / (1. + y.abs()));
        }
    }
    eprintln!("largest relative error {worst:e}");
    assert!(worst <= TOL, "{worst:e}");
    // The loads are not trivial.
    assert!(rows.iter().any(|r| r[0] == 14. && r[4].abs() > 1e4));
    for (k, (name, from, to, error)) in BAD.into_iter().enumerate() {
        assert_eq!(cases[1 + k], [[99.]]);
        assert_eq!(load(name, from, to).err(), Some(error), "case {}", 1 + k);
    }
}

#[test]
fn the_file_sets_the_names_and_settings() {
    let (adapter, tdpf) = load("", "", "").unwrap();
    assert_eq!(adapter.model_name(), "oswec_fluid");
    assert_eq!(adapter.participant_name(), "Fluid");
    assert_eq!(adapter.output_settings().fps, 20.);
    assert_eq!((tdpf.num_bodies(), tdpf.model().bodies()), (2, 2));
    let v = tdpf.visualization_settings();
    assert_eq!(
        (v.update_fps, v.color_type, v.color_map),
        (25., "HEIGHT", "BLUE")
    );
    assert_eq!(v.range, [-1.5, 1.25]);
    // A wave elevation file is not read.
    let waves = load(
        "yaml-tdpf-model.yaml",
        "    type: regular",
        "    type: irregular\n    eta_file: eta.txt\n    spectrum: PM",
    );
    assert_eq!(waves.err(), Some(Error::Model));
}

/// The solver call itself accepts a frame and adds nothing to the database.
#[test]
fn an_output_frame_holds_nothing() {
    use chrono_rs::chrono_io::{output::OutputMode, output_ascii::OutputAscii};
    use chrono_rs::precice::{OutputDb, Solver};
    let (_, mut tdpf) = load("", "", "").unwrap();
    let mut db = OutputDb::Ascii(Box::new(OutputAscii::new(OutputMode::Frames)));
    Solver::<ScriptedPartner>::on_write_output(&mut tdpf, 0, 0.5, &mut db).unwrap();
    assert!(db.finish().unwrap().is_empty());
}

/// The documented reader refuses unknown keys of the fluid file, but takes
/// the member of the adapter; the compiled one takes any key.
#[test]
fn documented_reading_takes_the_adapter_member() {
    let (_, tdpf) = load_with("", "", "", false).unwrap();
    assert_eq!(tdpf.num_bodies(), 2);
    let unknown = ("yaml-tdpf.yaml", "output:\n", "surprise: 1\noutput:\n");
    for (quirks, ok) in [(false, false), (true, true)] {
        let loaded = load_with(unknown.0, unknown.1, unknown.2, quirks);
        assert_eq!(loaded.is_ok(), ok, "{quirks}");
    }
}
