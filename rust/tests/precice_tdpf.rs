//! ChPreciceAdapterTdpf against the compiled adapter (src/tests/rust/precice-tdpf.sh):
//! the TDPF fluid of the two-body OSWEC in a regular wave reads the body states of
//! the scripted partner of precice-mock.hpp and writes the hydrodynamic loads.
//! Rows are case, event, numbers: 11-16 the partner calls (15 mesh vertices, 13
//! read values, 14 written values), 99 an exception.
//!
//! Tolerance: relative to each value, |a - b| <= 1e-11 (1 + |b|). The loads sum
//! products of 1e5 to 1e8 N terms with the trigonometric functions of the wave,
//! where glibc and the Rust runtime may differ by one ulp (as in tdpf_hydro.rs).
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::precice::{Adapter, Error, Script, ScriptedPartner, Solver, Tdpf, Trace};
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::hydro::{BodyState, HydroModel, HydroOptions};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/precice/");
const TOL: f64 = 1e-11;

fn read(name: &str) -> String {
    std::fs::read_to_string(format!("{DIR}{name}")).unwrap()
}

fn reference() -> BTreeMap<usize, Vec<Vec<f64>>> {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/precice-tdpf.csv"
    ))
    .unwrap();
    let mut cases = BTreeMap::<usize, Vec<Vec<f64>>>::new();
    for line in text.lines().filter(|l| !l.is_empty()) {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        cases
            .entry(v[0] as usize)
            .or_default()
            .push(v[1..].to_vec());
    }
    cases
}

/// The OSWEC in the regular wave of the generator (scene 4 of tdpf-hydro.sh).
fn model() -> HydroModel {
    let bytes = std::fs::read(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../data/fsi-tdpf/oswec/oswec.h5"
    ))
    .unwrap();
    let mut o = HydroOptions::default();
    o.sea_state.kind = "regular".into();
    o.sea_state.amplitude = 0.8;
    o.sea_state.omega = 0.9;
    o.sea_state.direction_deg = 30.;
    o.sea_state.phase_rad = -0.4;
    let data = BemioData::read(&bytes, 2).unwrap();
    HydroModel::new(&data, 2, &o).unwrap()
}

fn frames() -> [Frame; 2] {
    [
        Frame::new(Vec3::new(0., 0., -3.9), Quat::from_axis_angle(Vec3::Y, 0.2)),
        Frame::new(Vec3::new(0., 0., -10.9), Quat::IDENTITY),
    ]
}

fn case(id: usize) -> (&'static str, Script) {
    let s = |end, iterations, initial| Script::reference(0.1, end, iterations, initial);
    match id {
        0 => ("tdpf.yaml", s(0.5, 1, true)),
        1 => ("tdpf-vel.yaml", s(0.3, 1, false)),
        2 => ("tdpf.yaml", s(0.3, 2, false)),
        3 => ("tdpf-generic.yaml", s(0.3, 1, false)),
        4 => ("tdpf-am.yaml", s(0.2, 1, false)),
        5..=8 => (
            [
                "tdpf-bad-read.yaml",
                "tdpf-bad-write.yaml",
                "tdpf-points.yaml",
                "tdpf-plane.yaml",
            ][id - 5],
            s(0.2, 1, false),
        ),
        _ => unreachable!(),
    }
}

fn run(id: usize) -> (Vec<Vec<f64>>, Option<Error>) {
    let (yaml, script) = case(id);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let mut tdpf = Tdpf::new(model());
    let result = (|| {
        let mut adapter = Adapter::new(&read("tdpf.xml"), "model_TDPF")?;
        adapter.read_configuration_yaml(&read(yaml))?;
        for f in frames() {
            tdpf.add_coupling_body(f)?;
        }
        adapter.initialize(partner, &mut tdpf)?;
        adapter.run(&mut tdpf, 1000)?;
        adapter.finalize(&mut tdpf)
    })();
    let rows = trace.borrow().clone();
    (rows, result.err())
}

#[test]
fn replay_matches_the_compiled_adapter() {
    let cases = reference();
    assert_eq!(cases.len(), 9);
    let mut worst = (0., 0, 0);
    for (&id, expected) in &cases {
        let (mut rows, error) = run(id);
        if expected.last() == Some(&vec![99.])
            && expected.iter().all(|r| r[0] == 15. || r[0] == 99.)
        {
            // The C++ registers the meshes before the bad one; the port none.
            assert!(rows.is_empty(), "case {id}: {rows:?}");
            assert_eq!(error, Some(Error::Interface), "case {id}");
            continue;
        }
        if error.is_some() {
            assert_eq!(error, Some(Error::Solver), "case {id}");
            rows.push(vec![99.]);
        }
        assert_eq!(rows.len(), expected.len(), "case {id}: {rows:?}");
        for (k, (a, b)) in rows.iter().zip(expected).enumerate() {
            assert_eq!(a.len(), b.len(), "case {id} row {k}: {a:?} vs {b:?}");
            for (x, y) in a.iter().zip(b) {
                let e = (x - y).abs() / (1. + y.abs());
                assert!(e <= TOL, "case {id} row {k}: {a:?} vs {b:?}");
                if e > worst.0 {
                    worst = (e, id, k);
                }
            }
        }
    }
    eprintln!("largest relative error {worst:?}");
}

/// OnWriteDataAM sends zero increments although the model has a nonzero
/// infinite-frequency added mass: the receiver holds it as its baseline.
#[test]
fn added_mass_blocks_are_zero_increments() {
    let m = model();
    assert!((0..2).any(|b| m
        .added_mass(b)
        .unwrap()
        .iter()
        .flatten()
        .any(|v| v.abs() > 1.)));
    let (rows, error) = run(4);
    assert_eq!(error, None);
    // Write rows of FluidAddedMass (code 5) and am1 (code 5): 72 values.
    let sent: Vec<&Vec<f64>> = rows
        .iter()
        .filter(|r| r[0] == 14. && r[1] == 5. && r[2] == 5.)
        .collect();
    assert_eq!(sent.len(), 2);
    for r in sent {
        assert_eq!(r[3], 72.);
        assert_eq!(&r[4..], [0.; 72].as_slice());
    }
}

#[test]
fn invalid_input_leaves_the_participant_unchanged() {
    let mut tdpf = Tdpf::new(model());
    let bad = [
        Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
        Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        },
    ];
    for f in bad {
        assert_eq!(tdpf.add_coupling_body(f), Err(Error::InvalidInput));
    }
    assert_eq!(tdpf.num_bodies(), 0);
    // One body for a two-body model is rejected at initialization.
    tdpf.add_coupling_body(frames()[0]).unwrap();
    let script = Script::reference(0.1, 0.2, 1, false);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let mut adapter = Adapter::new(&read("tdpf.xml"), "").unwrap();
    adapter.read_configuration_yaml(&read("tdpf.yaml")).unwrap();
    let partner = ScriptedPartner::new(script.clone(), trace.clone()).unwrap();
    assert_eq!(
        adapter.initialize(partner, &mut tdpf),
        Err(Error::InvalidInput)
    );
    assert!(trace.borrow().is_empty());
    tdpf.add_coupling_body(frames()[1]).unwrap();
    // A third body exceeds the model.
    assert_eq!(
        tdpf.add_coupling_body(frames()[1]),
        Err(Error::InvalidInput)
    );
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    adapter.initialize(partner, &mut tdpf).unwrap();
    // After initialization no body is added.
    assert_eq!(
        tdpf.add_coupling_body(frames()[0]),
        Err(Error::InvalidInput)
    );
    assert_eq!(tdpf.num_bodies(), 2);
    assert_eq!(tdpf.time(), 0.);
}

fn initialize(xml: &str, yaml: &str) -> Result<(), Error> {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(Script::reference(0.1, 0.2, 1, false), trace).unwrap();
    let mut tdpf = Tdpf::new(model());
    let mut adapter = Adapter::new(xml, "model_TDPF")?;
    adapter.read_configuration_yaml(yaml)?;
    for f in frames() {
        tdpf.add_coupling_body(f)?;
    }
    adapter.initialize(partner, &mut tdpf)
}

const XML_2D_FORCE: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<precice-configuration>
  <mesh name="BodyRefs" dimensions="3" />
  <participant name="Solid" />
  <participant name="Fluid">
    <provide-mesh name="BodyRefs" />
    <read-data name="Position" mesh="BodyRefs" />
    <write-data name="Force2D" mesh="BodyRefs" />
  </participant>
  <coupling-scheme:serial-explicit>
    <participants first="Solid" second="Fluid" />
    <time-window-size value="0.1" />
  </coupling-scheme:serial-explicit>
</precice-configuration>
"#;

fn refs_yaml(read: &str, write: &str) -> String {
    format!(
        "precice_adapter_config:
  participant_name: Fluid
  interfaces:
    - mesh_name: BodyRefs
      mesh_type: RIGID_BODY_REFS
      read_data:
        - name: Position
          type: {read}
      write_data:
        - name: {write}
          type: FORCES
"
    )
}

/// InitializeParticipant asserts a force of the mesh dimension (3), and
/// GENERIC data on a reference mesh, which the C++ accepts there and throws
/// on at the first exchange, is rejected at initialization.
#[test]
fn initialization_rejects_a_2d_force_and_generic_body_data() {
    assert_eq!(
        initialize(&read("tdpf.xml"), &refs_yaml("POSITIONS", "Force")),
        Ok(())
    );
    assert_eq!(
        initialize(XML_2D_FORCE, &refs_yaml("POSITIONS", "Force2D")),
        Err(Error::Interface)
    );
    assert_eq!(
        initialize(&read("tdpf.xml"), &refs_yaml("GENERIC", "Force")),
        Err(Error::Interface)
    );
}

/// Without a reference mesh no state is read, so the first evaluation uses
/// the initial frames at rest; checkpoints throw as in the C++.
#[test]
fn without_body_data_the_initial_frames_are_evaluated() {
    let (yaml, script) = case(3);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(script, trace).unwrap();
    let mut tdpf = Tdpf::new(model());
    let mut adapter = Adapter::new(&read("tdpf.xml"), "model_TDPF").unwrap();
    adapter.read_configuration_yaml(&read(yaml)).unwrap();
    for f in frames() {
        tdpf.add_coupling_body(f).unwrap();
    }
    adapter.initialize(partner, &mut tdpf).unwrap();
    assert_eq!(adapter.run(&mut tdpf, 1000), Err(Error::Solver));
    // The first step ran; the second found no refreshed states.
    assert_eq!(tdpf.time(), 0.1);
    let states = frames().map(|f| BodyState {
        position: f.position,
        rotation: f.rotation,
        ..BodyState::default()
    });
    let expected = model().evaluate(&states, 0.).unwrap();
    assert_eq!(tdpf.forces(), expected.as_slice());
    assert!(expected.iter().any(|f| f.force.norm() > 1.));
    assert_eq!(
        <Tdpf as Solver<ScriptedPartner>>::on_read_checkpoint(&mut tdpf, 0.),
        Err(Error::Solver)
    );
    assert_eq!(
        <Tdpf as Solver<ScriptedPartner>>::on_write_checkpoint(&mut tdpf, 0.),
        Err(Error::Solver)
    );
}

/// The state-space radiation integrates its first evaluation over the coupling
/// step (`OnDoStepDynamics(time, step)`), as [HydroModel::set_step] documents,
/// not over the 1 ms `kFallbackDt` of a model that never saw the step.
#[test]
fn state_space_radiation_integrates_over_the_coupling_step() {
    use chrono_rs::mbs_yaml::tdpf::RadiationMethod;
    let mut o = HydroOptions::default();
    o.radiation.method = RadiationMethod::StateSpace;
    let bytes = std::fs::read(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../data/fsi-tdpf/oswec/oswec.h5"
    ))
    .unwrap();
    let data = BemioData::read(&bytes, 2).unwrap();
    let ss_model = HydroModel::new(&data, 2, &o).unwrap();
    let dt = 0.05;
    let mut tdpf = Tdpf::new(ss_model.clone());
    for f in frames() {
        tdpf.add_coupling_body(f).unwrap();
    }
    let partner = ScriptedPartner::new(
        Script::reference(dt, 0.2, 1, false),
        Rc::new(RefCell::new(Vec::new())),
    )
    .unwrap();
    let mut adapter = Adapter::new(&read("tdpf.xml"), "model_TDPF").unwrap();
    adapter
        .read_configuration_yaml(&read("tdpf-vel.yaml"))
        .unwrap();
    adapter.initialize(partner, &mut tdpf).unwrap();
    // A step that is not positive and finite is refused with the time, the loads and the
    // radiation states unchanged: the window that follows evaluates as if they never happened.
    let (time, forces) = (tdpf.time(), tdpf.forces().to_vec());
    let model = tdpf.model().clone();
    for bad in [0., -0.05, f64::NAN, f64::INFINITY] {
        let mut probe = tdpf.clone();
        assert_eq!(
            <Tdpf as Solver<ScriptedPartner>>::advance(&mut probe, time, bad),
            Err(Error::Solver)
        );
        assert_eq!((probe.time(), probe.forces()), (time, forces.as_slice()));
        assert_eq!(
            format!("{:?}", probe.model().state_space()),
            format!("{:?}", model.state_space())
        );
    }
    assert!(adapter.step(&mut tdpf).unwrap());
    let states = tdpf.states().to_vec();
    assert!(states.iter().any(|s| s.velocity.norm() > 1e-3));
    let mut expected = ss_model.clone();
    assert!(expected.set_step(dt));
    let first = expected.evaluate(&states, 0.).unwrap();
    let mut fallback = ss_model;
    let wrong = fallback.evaluate(&states, 0.).unwrap();
    let gap = (0..2)
        .map(|b| (first[b].force - wrong[b].force).norm())
        .fold(0., f64::max);
    assert!(gap > 1., "the two intervals differ by {gap} N");
    assert_eq!(tdpf.forces(), first.as_slice());
}
