//! Replay of src/tests/rust/precice-adapter.sh: the compiled ChPreciceAdapter
//! driven by an in-memory partner and a recording participant.
use chrono_rs::math::Vec3;
use chrono_rs::precice::{
    read_points, vertices_to_data, vertices_to_data_2d, Adapter, Error, Probe, ProbeOptions,
    ReadTime, Script, ScriptedPartner, Trace,
};
use std::cell::RefCell;
use std::rc::Rc;

const XML_SERIAL: &str = include_str!("precice/serial.xml");
const XML_IMPLICIT: &str = include_str!("precice/implicit.xml");
const XML_MULTI: &str = include_str!("precice/multi.xml");
const XML_ADDED_MASS: &str = include_str!("precice/added-mass.xml");
const YAML: &str = include_str!("precice/solid.yaml");

fn reference() -> Vec<Vec<f64>> {
    include_str!("precice-adapter.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

struct Case {
    xml: &'static str,
    options: ProbeOptions,
    script: Script,
    yaml: bool,
    frame: bool,
    quirks: bool,
}

fn case(id: usize) -> Case {
    let solid = ProbeOptions::default();
    let fluid = ProbeOptions {
        participant: "Fluid".into(),
        bodies: 1,
        step: 1.,
        ..solid.clone()
    };
    let s = |w, e, k, i| Script::reference(w, e, k, i);
    let (xml, options, script) = match id {
        0 => (XML_SERIAL, solid, s(0.1, 0.3, 1, true)),
        1 => (
            XML_IMPLICIT,
            ProbeOptions {
                step: 0.05,
                ..solid
            },
            s(0.1, 0.2, 3, false),
        ),
        2 => (
            XML_ADDED_MASS,
            ProbeOptions {
                bodies: 2,
                step: 0.1,
                ..solid
            },
            s(0.1, 0.2, 1, false),
        ),
        3 => (XML_ADDED_MASS, fluid, s(0.1, 0.2, 1, true)),
        4 => (
            XML_SERIAL,
            ProbeOptions {
                window_end: true,
                ..fluid
            },
            s(0.1, 0.3, 1, false),
        ),
        5 => (
            XML_MULTI,
            ProbeOptions {
                window_end: true,
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
        6 => (
            XML_SERIAL,
            ProbeOptions {
                participant: "Ghost".into(),
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
        7 => (
            XML_SERIAL,
            ProbeOptions {
                interfaces: false,
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
        8 => (
            XML_ADDED_MASS,
            ProbeOptions {
                participant: "Both".into(),
                interfaces: false,
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
        9 => (
            XML_ADDED_MASS,
            ProbeOptions {
                participant: "Twice".into(),
                interfaces: false,
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
        _ => (
            XML_SERIAL,
            ProbeOptions {
                gravity: false,
                ..solid
            },
            s(0.1, 0.3, 1, false),
        ),
    };
    Case {
        xml,
        options,
        script,
        yaml: id == 1,
        frame: id == 1 || id == 10,
        quirks: id == 1,
    }
}

/// Run one case like `run()` of the generator; Err for an exception.
fn run(c: Case) -> (Result<(), Error>, Vec<Vec<f64>>) {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let result = (|| {
        let mut adapter = Adapter::new(c.xml, "")?;
        let mut probe = Probe::new(c.options.clone(), trace.clone());
        if c.yaml {
            adapter.read_configuration_yaml(YAML)?;
        } else {
            probe.configure(&mut adapter)?;
        }
        adapter.set_compiled_quirks(c.quirks);
        if c.frame {
            adapter
                .set_frame_acceleration(Vec3::new(0., 2., 0.), Box::new(|t: f64| 0.5 + 3.0 * t))?;
        }
        let partner = ScriptedPartner::new(c.script.clone(), trace.clone()).unwrap();
        adapter.initialize(partner, &mut probe)?;
        for mesh in adapter.mesh_names() {
            let mut row = vec![
                30.,
                code(mesh),
                adapter.mesh_dimensions(mesh).unwrap() as f64,
            ];
            row.push(adapter.num_vertices(mesh).unwrap() as f64);
            row.push(adapter.mesh_type(mesh).unwrap() as usize as f64);
            for data in adapter
                .write_names(mesh)
                .iter()
                .chain(adapter.read_names(mesh))
            {
                row.push(code(data));
                row.push(adapter.data_dimensions(mesh, data).unwrap() as f64);
                row.push(f64::from(u8::from(adapter.data_used(mesh, data).unwrap())));
                if c.yaml {
                    row.push(adapter.data_type(mesh, data).unwrap() as usize as f64);
                }
            }
            trace.borrow_mut().push(row);
        }
        let read = f64::from(u8::from(adapter.read_time() == ReadTime::WindowEnd));
        trace
            .borrow_mut()
            .push(vec![31., read, adapter.max_time_step().unwrap()]);
        adapter.run(&mut probe, 1000)?;
        adapter.finalize(&mut probe)
    })();
    let rows = trace.borrow().clone();
    (result, rows)
}

fn code(name: &str) -> f64 {
    [
        "",
        "SolidMesh",
        "SolidPlane",
        "SolidAddedMass1",
        "SolidAddedMass2",
        "FluidAddedMass",
        "FluidMesh",
    ]
    .iter()
    .chain(&["Force", "Displacement", "Pressure", "Flux", "am1", "am2"])
    .position(|n| *n == name)
    .map_or(0., |i| if i > 6 { (i - 6) as f64 } else { i as f64 })
}

fn compare(id: usize, expected: &[&Vec<f64>], actual: &[Vec<f64>]) {
    // Times and states are short sums of the same terms; read values are
    // below 3000. Allow the last bits of a few additions.
    const TOLERANCE: f64 = 1e-12;
    assert_eq!(expected.len(), actual.len(), "case {id} row count");
    for (e, a) in expected.iter().zip(actual) {
        assert_eq!(e.len() - 1, a.len(), "case {id}: {e:?} vs {a:?}");
        for (x, y) in e[1..].iter().zip(a) {
            assert!(
                (x - y).abs() <= TOLERANCE * x.abs().max(1.),
                "case {id}: {e:?} vs {a:?}"
            );
        }
    }
}

#[test]
fn coupling_traces_replay_the_compiled_adapter() {
    let rows = reference();
    assert_eq!(rows.len(), 236);
    for id in 0..=10 {
        let expected: Vec<_> = rows.iter().filter(|r| r[0] == id as f64).collect();
        let failed = expected.last().unwrap()[1] == 99.;
        let (result, trace) = run(case(id));
        if id == 10 {
            // The C++ throws at the first step; the port rejects the solver
            // without gravity before anything is exchanged.
            assert!(failed);
            assert_eq!(result, Err(Error::Gravity));
            assert!(trace.is_empty());
            continue;
        }
        assert_eq!(result.is_err(), failed, "case {id}: {result:?}");
        compare(
            id,
            &expected[..expected.len() - usize::from(failed)],
            &trace,
        );
    }
    let errors: Vec<_> = (4..=9).map(|id| run(case(id)).0.unwrap_err()).collect();
    use Error::*;
    assert_eq!(
        errors,
        [
            ReadTime,
            ReadTime,
            UnknownParticipant,
            MissingMesh,
            AddedMass,
            AddedMass
        ]
    );
    // Cases 11 and 12: no file, and YAML where XML belongs.
    assert!(rows.iter().any(|r| r[..2] == [11., 99.]) && rows.iter().any(|r| r[..2] == [12., 99.]));
    assert_eq!(
        Adapter::<ScriptedPartner>::new("", "").err(),
        Some(Configuration)
    );
    assert_eq!(
        Adapter::<ScriptedPartner>::new(YAML, "").err(),
        Some(Configuration)
    );
}

#[test]
fn utilities_replay_the_compiled_adapter() {
    let rows: Vec<_> = reference().into_iter().filter(|r| r[0] == 13.).collect();
    assert_eq!(
        rows[0][2..],
        vertices_to_data_2d(&[[1., 2.], [-3., 4.5]])[..]
    );
    assert_eq!(
        rows[1][2..],
        vertices_to_data(&[Vec3::new(1., 2., 3.), Vec3::new(-4., 5., 6.5)])[..]
    );
    let points = read_points(include_str!("precice/points.txt"), false).unwrap();
    assert_eq!(rows[2][2..], vertices_to_data(&points)[..]);
    // The last line has no line end: the C++ stream throws at end of file.
    let unterminated = include_str!("precice/points-unterminated.txt");
    assert_eq!(rows[3][1], 99.);
    assert_eq!(read_points(unterminated, true), Err(Error::InvalidInput));
    assert_eq!(read_points(unterminated, false).unwrap().len(), 2);
    assert_eq!(rows[4][1], 99.);
    // The count line is read by the same getline (ChPreciceAdapter.cpp:1120): without a
    // line end the stream reaches the end of the file and throws, even for zero points.
    assert_eq!(read_points("0", true), Err(Error::InvalidInput));
    assert_eq!(read_points("0", false).unwrap().len(), 0);
    assert_eq!(read_points("0\n", true).unwrap().len(), 0);
}

#[test]
fn a_rollback_restores_the_checkpoint_time_unless_compiled_quirks() {
    // Implicit windows of 0.1 s in steps of 0.05 s, three passes each.
    let times = |quirks: bool| {
        let mut c = case(1);
        c.quirks = quirks;
        let (result, trace) = run(c);
        result.unwrap();
        trace
            .iter()
            .filter(|r| r[0] == 5.)
            .map(|r| r[1])
            .collect::<Vec<_>>()
    };
    let documented = times(false);
    let expected = [
        0., 0.05, 0., 0.05, 0., 0.05, 0.1, 0.15, 0.1, 0.15, 0.1, 0.15,
    ];
    assert_eq!(documented.len(), expected.len());
    for (t, e) in documented.iter().zip(expected) {
        assert!((t - e).abs() < 1e-15, "{documented:?}");
    }
    // As compiled, each pass after a rollback starts where the last step began.
    let compiled = times(true);
    let cxx: Vec<f64> = reference()
        .iter()
        .filter(|r| r[..2] == [1., 5.])
        .map(|r| r[2])
        .collect();
    assert_eq!(compiled, cxx);
    assert!(
        (compiled[2] - 0.05).abs() < 1e-15 && (compiled[11] - 0.35).abs() < 1e-15,
        "{compiled:?}"
    );
}

#[test]
fn rejected_calls_leave_the_adapter_unchanged() {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter = Adapter::<ScriptedPartner>::new(XML_SERIAL, "model").unwrap();
    let mut probe = Probe::new(ProbeOptions::default(), trace.clone());
    probe.configure(&mut adapter).unwrap();
    use chrono_rs::precice::MeshType::Generic;
    assert_eq!(
        adapter.add_coupling_mesh_interface("SolidMesh", Generic, &["A"], &[]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        adapter.add_coupling_mesh_interface("M", Generic, &["A"], &["A"]),
        Err(Error::InvalidInput)
    );
    let long = "x".repeat(257);
    assert_eq!(
        adapter.add_coupling_mesh_interface(&long, Generic, &[], &[]),
        Err(Error::InvalidInput)
    );
    assert_eq!(adapter.mesh_names(), ["SolidMesh", "SolidPlane"]);
    assert_eq!(
        adapter
            .set_frame_acceleration(Vec3::ZERO, Box::new(|_: f64| 1.))
            .err(),
        Some(Error::InvalidInput)
    );
    assert_eq!(
        adapter.register_mesh("SolidMesh", &[Vec3::ZERO]),
        Err(Error::State)
    );
    assert_eq!(adapter.step(&mut probe), Err(Error::State));
    // A failed initialization keeps the adapter ready for another try.
    adapter.set_read_time(ReadTime::WindowEnd).unwrap();
    let partner =
        || ScriptedPartner::new(Script::reference(0.1, 0.2, 1, false), trace.clone()).unwrap();
    let mut second = Adapter::<ScriptedPartner>::new(XML_MULTI, "").unwrap();
    probe.configure(&mut second).unwrap();
    second.set_read_time(ReadTime::WindowEnd).unwrap();
    assert_eq!(
        second.initialize(partner(), &mut probe),
        Err(Error::ReadTime)
    );
    assert!(second
        .mesh("SolidMesh")
        .unwrap()
        .data
        .values()
        .all(|d| !d.used));
    second.set_read_time(ReadTime::WindowStart).unwrap();
    second.initialize(partner(), &mut probe).unwrap();
    assert!(!second.read_time_lags());
    adapter.initialize(partner(), &mut probe).unwrap();
    assert_eq!(adapter.initialize(partner(), &mut probe), Err(Error::State));
    assert_eq!(adapter.set_participant_name("Fluid"), Err(Error::State));
    let before = adapter
        .data_block("SolidMesh", "Displacement")
        .unwrap()
        .to_vec();
    assert_eq!(
        adapter.set_data_block("SolidMesh", "Displacement", &[1.; 8]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        adapter.set_data_block("SolidMesh", "Nope", &[1.; 9]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        adapter.data_block("SolidMesh", "Displacement").unwrap(),
        before
    );
    assert_eq!(
        adapter.register_mesh_flat("SolidMesh", &[0., 1.]),
        Err(Error::InvalidInput)
    );
    assert_eq!(adapter.num_vertices("SolidMesh"), Some(3));
    assert_eq!(
        adapter.read_data_block("SolidMesh", "Force", -1.).err(),
        Some(Error::InvalidInput)
    );
    // A zero solver step would loop forever in C++.
    let mut stuck = Probe::new(
        ProbeOptions {
            step: 0.,
            ..ProbeOptions::default()
        },
        trace.clone(),
    );
    let rows = trace.borrow().len();
    assert_eq!(adapter.step(&mut stuck), Err(Error::InvalidInput));
    assert_eq!((trace.borrow().len(), adapter.time()), (rows, 0.));
    // Two windows of steps 0.04, 0.04 and 0.02 s.
    assert_eq!(adapter.run(&mut probe, 1000), Ok(6));
    assert!(!adapter.is_coupling_ongoing() && adapter.is_time_window_complete());
    assert_eq!(adapter.step(&mut probe), Ok(false));
    adapter.finalize(&mut probe).unwrap();
    assert_eq!(adapter.finalize(&mut probe), Err(Error::State));
}

#[test]
fn readers_reject_malformed_and_oversized_input() {
    assert_eq!(
        read_points("2\n1 2 3\n7 8\n", false),
        Err(Error::InvalidInput)
    );
    assert_eq!(read_points("2\n1 2 3\n", false), Err(Error::InvalidInput));
    assert_eq!(read_points("1\n1 nan 3\n", false), Err(Error::InvalidInput));
    assert_eq!(read_points("1048576\n", false), Err(Error::InvalidInput));
    assert_eq!(read_points("1048575\n", false), Err(Error::InvalidInput));
    let ok = format!("0\n{}", "");
    assert_eq!(read_points(&ok, false).unwrap().len(), 0);
    let mut a = Adapter::<ScriptedPartner>::new(XML_SERIAL, "").unwrap();
    assert_eq!(
        a.read_configuration_yaml("precice_adapter_config:\n  participant_name: Solid\n"),
        Err(Error::Yaml)
    );
    let bad_type = YAML.replace("type: forces", "type: momentum");
    assert_eq!(a.read_configuration_yaml(&bad_type), Err(Error::Yaml));
    assert!(a.mesh_names().is_empty() && a.participant_name().is_empty());
    a.read_configuration_yaml(YAML).unwrap();
    assert_eq!(
        chrono_rs::precice::participant_name_yaml(YAML),
        Ok("Solid".into())
    );
    assert_eq!(a.read_time(), ReadTime::WindowEnd);
    assert_eq!(a.read_configuration_yaml(YAML), Err(Error::State));
    for xml in [
        "<precice-configuration><mesh/></precice-configuration>",
        "<other/>",
        "<precice-configuration>",
    ] {
        assert_eq!(
            Adapter::<ScriptedPartner>::new(xml, "").err(),
            Some(Error::Configuration)
        );
    }
    let script = |w: f64, e: f64, k: usize| {
        ScriptedPartner::new(Script::reference(w, e, k, false), Rc::default())
    };
    assert!(
        script(0., 1., 1).is_none()
            && script(0.1, 1., 0).is_none()
            && script(1e-7, 1., 1).is_none()
    );
    assert!(script(1e-6, 1., 1000).is_some() && script(0.1, 1., 1001).is_none());
}

/// A probe whose body count changes after initialization, or whose
/// OnWriteData fails.
struct Fickle {
    inner: Probe,
    bodies: std::cell::Cell<usize>,
    fail_write: bool,
}

impl<P: chrono_rs::precice::Participant> chrono_rs::precice::Solver<P> for Fickle {
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        self.inner.initialize(adapter)
    }
    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        self.inner.on_read_data(adapter)
    }
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        if self.fail_write {
            return Err(Error::InvalidInput);
        }
        self.inner.on_write_data(adapter)
    }
    fn on_read_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        chrono_rs::precice::Solver::<P>::on_read_checkpoint(&mut self.inner, time)
    }
    fn on_write_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        chrono_rs::precice::Solver::<P>::on_write_checkpoint(&mut self.inner, time)
    }
    fn time_step(&self, max: f64) -> f64 {
        chrono_rs::precice::Solver::<P>::time_step(&self.inner, max)
    }
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        chrono_rs::precice::Solver::<P>::advance(&mut self.inner, time, dt)
    }
    fn fsi_bodies(&self) -> usize {
        // One body less at every call after the first.
        let n = self.bodies.get();
        self.bodies.set(n.saturating_sub(1));
        n
    }
    fn on_read_added_mass(&mut self, blocks: &[chrono_rs::precice::Block]) {
        chrono_rs::precice::Solver::<P>::on_read_added_mass(&mut self.inner, blocks)
    }
    fn on_write_added_mass(&mut self, blocks: &mut [chrono_rs::precice::Block]) {
        chrono_rs::precice::Solver::<P>::on_write_added_mass(&mut self.inner, blocks)
    }
}

#[test]
fn added_mass_blocks_keep_the_body_count_of_initialization() {
    // A solver that reports more bodies after RegisterMeshAM must not index
    // past the registered pseudo-mesh (the sending side panicked here).
    for (participant, bodies) in [("Fluid", 1), ("Solid", 2)] {
        let trace: Trace = Rc::new(RefCell::new(Vec::new()));
        let options = ProbeOptions {
            participant: participant.into(),
            bodies,
            step: 0.1,
            ..ProbeOptions::default()
        };
        let mut solver = Fickle {
            inner: Probe::new(options, trace.clone()),
            bodies: std::cell::Cell::new(bodies),
            fail_write: false,
        };
        let mut adapter = Adapter::new(XML_ADDED_MASS, "").unwrap();
        solver.inner.configure(&mut adapter).unwrap();
        let partner =
            ScriptedPartner::new(Script::reference(0.1, 0.2, 1, false), trace.clone()).unwrap();
        adapter.initialize(partner, &mut solver).unwrap();
        assert_eq!(adapter.run(&mut solver, 100), Ok(2));
        for row in trace.borrow().iter().filter(|r| r[0] == 9.) {
            assert_eq!(row.len(), 1 + bodies, "{row:?}");
        }
    }
}
#[test]
fn a_failed_initial_write_leaves_the_adapter_unchanged() {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut solver = Fickle {
        inner: Probe::new(ProbeOptions::default(), trace.clone()),
        bodies: std::cell::Cell::new(0),
        fail_write: true,
    };
    let mut adapter = Adapter::new(XML_SERIAL, "").unwrap();
    solver.inner.configure(&mut adapter).unwrap();
    let before: Vec<_> = adapter
        .mesh_names()
        .iter()
        .map(|m| adapter.mesh(m).unwrap().clone())
        .collect();
    let partner =
        || ScriptedPartner::new(Script::reference(0.1, 0.3, 1, true), trace.clone()).unwrap();
    assert_eq!(
        adapter.initialize(partner(), &mut solver),
        Err(Error::InvalidInput)
    );
    let after: Vec<_> = adapter
        .mesh_names()
        .iter()
        .map(|m| adapter.mesh(m).unwrap().clone())
        .collect();
    assert_eq!(before, after);
    assert_eq!(adapter.max_time_step(), None);
    solver.fail_write = false;
    adapter.initialize(partner(), &mut solver).unwrap();
    assert_eq!(adapter.run(&mut solver, 100), Ok(9));
}

#[test]
fn configuration_flags_read_time_lag_and_mesh_checks() {
    use chrono_rs::precice::Configuration;
    let serial = Configuration::parse(XML_SERIAL).unwrap();
    assert!(!serial.added_mass && !serial.dynamic_added_mass);
    let am = Configuration::parse(XML_ADDED_MASS).unwrap();
    assert!(am.added_mass && am.dynamic_added_mass);
    // An added-mass mesh that no participant provides is static added mass.
    let unprovided = XML_SERIAL.replace(
        "<mesh name=\"FluidMesh\"",
        "<mesh name=\"SolidAddedMass9\" dimensions=\"3\" /><mesh name=\"FluidMesh\"",
    );
    let fixed = Configuration::parse(&unprovided).unwrap();
    assert!(fixed.added_mass && !fixed.dynamic_added_mass);
    // Solid is second in its only serial scheme: WINDOW_START lags one window.
    assert_eq!(
        serial.validate_read_time("Solid", ReadTime::WindowStart),
        Ok(true)
    );
    assert_eq!(
        serial.validate_read_time("Fluid", ReadTime::WindowStart),
        Ok(false)
    );

    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut probe = Probe::new(ProbeOptions::default(), trace.clone());
    let mut adapter = Adapter::new(XML_SERIAL, "").unwrap();
    probe.configure(&mut adapter).unwrap();
    let partner = |s: Script| ScriptedPartner::new(s, trace.clone()).unwrap();
    adapter
        .initialize(partner(Script::reference(0.1, 0.3, 1, false)), &mut probe)
        .unwrap();
    assert!(adapter.read_time_lags());
    // A 2D mesh registered from 3D points drops the z components.
    let rows = trace.borrow().len();
    adapter
        .register_mesh(
            "SolidPlane",
            &[Vec3::new(1., 2., 9.), Vec3::new(3., 4., 9.)],
        )
        .unwrap();
    assert_eq!(trace.borrow()[rows], [15., 2., 2., 1., 2., 3., 4.]);

    // Added-mass data must be scalar; the rejection changes nothing.
    let options = ProbeOptions {
        participant: "Fluid".into(),
        bodies: 1,
        ..ProbeOptions::default()
    };
    let mut fluid = Probe::new(options, trace.clone());
    let mut adapter = Adapter::new(XML_ADDED_MASS, "").unwrap();
    fluid.configure(&mut adapter).unwrap();
    let mut script = Script::reference(0.1, 0.2, 1, false);
    script.data_dimensions.insert("am1".into(), 3);
    assert_eq!(
        adapter.initialize(partner(script), &mut fluid),
        Err(Error::AddedMass)
    );
    assert_eq!(adapter.max_time_step(), None);
    assert_eq!(adapter.num_vertices("FluidMesh"), Some(0));
}
