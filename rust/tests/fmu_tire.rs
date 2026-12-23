//! FMU_ForceElementTire against the compiled FMU (fmu-tire.sh): each row sets the spindle and
//! terrain inputs, calls DoStep and reads the wheel load and query point.
//!
//! With `compiled_quirks` every scene is compared. The default follows the documentation (contact
//! plane at `terrain_height`, bristles integrated over each step), which equals the compiled unit
//! only where the terrain height is 0 and every step is 1 ms: scenes 0 and 4. A shifted copy of
//! scene 0 pins the documented terrain height.
use chrono_rs::{
    fmi2::{
        tire::{ForceElementTire, TIRE_FILE},
        units::{Component, Model},
    },
    fmi3::{MachineState, Value},
};

const TABLE: &str = include_str!("fmu-tire.csv");
/// The same inputs through the real ChTMeasyTire with a terrain whose GetPoint passes through
/// terrain_height and with SetStepsize(h) before each Advance(h) (fmu-tire-plane.sh).
const PLANE: &str = include_str!("fmu-tire-plane.csv");
const TIRE: &str = include_str!("../../data/vehicle/fmi/handling_tire/TMeasyTire.json");
/// Wheel load force (N) and moment (N m), absolute: the tolerance of the tire-tmeasy replay.
const TOL_LOAD: f64 = 1e-9;
/// Load point and query point (m).
const TOL_POINT: f64 = 1e-13;

const INPUTS: [&str; 18] = [
    "wheel_state.pos.x",
    "wheel_state.pos.y",
    "wheel_state.pos.z",
    "wheel_state.rot.e0",
    "wheel_state.rot.e1",
    "wheel_state.rot.e2",
    "wheel_state.rot.e3",
    "wheel_state.lin_vel.x",
    "wheel_state.lin_vel.y",
    "wheel_state.lin_vel.z",
    "wheel_state.ang_vel.x",
    "wheel_state.ang_vel.y",
    "wheel_state.ang_vel.z",
    "terrain_height",
    "terrain_normal.x",
    "terrain_normal.y",
    "terrain_normal.z",
    "terrain_mu",
];
const OUTPUTS: [&str; 12] = [
    "wheel_load.point.x",
    "wheel_load.point.y",
    "wheel_load.point.z",
    "wheel_load.force.x",
    "wheel_load.force.y",
    "wheel_load.force.z",
    "wheel_load.moment.x",
    "wheel_load.moment.y",
    "wheel_load.moment.z",
    "query_point.x",
    "query_point.y",
    "query_point.z",
];

fn rows() -> Vec<Vec<f64>> {
    table(TABLE)
}

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn put<M: Model>(c: &mut Component<M>, name: &str, v: f64) -> Option<()> {
    let (ty, r) = c.reference(name)?;
    c.set(ty, r, Value::Real(v))
}

fn read<M: Model>(c: &Component<M>, name: &str) -> f64 {
    let (ty, r) = c.reference(name).unwrap();
    match c.get(ty, r) {
        Some(Value::Real(x)) => x,
        other => panic!("{name}: {other:?}"),
    }
}

fn unit(quirks: bool, step_size: f64) -> Component<ForceElementTire> {
    let mut m = ForceElementTire::new(vec![(TIRE_FILE.into(), TIRE.into())]).unwrap();
    m.compiled_quirks = quirks;
    let mut c = Component::new(m).unwrap();
    c.enter_initialization_mode().unwrap();
    put(&mut c, "step_size", step_size).unwrap();
    c.exit_initialization_mode().unwrap();
    c
}

/// Replay the scenes; the largest load and point errors and the sample count.
fn replay(quirks: bool, scenes: &[f64]) -> (f64, f64, usize) {
    replay_table(TABLE, quirks, scenes)
}

fn replay_table(text: &str, quirks: bool, scenes: &[f64]) -> (f64, f64, usize) {
    let (mut load, mut point, mut n) = (0f64, 0f64, 0);
    for &scene in scenes {
        let rows: Vec<_> = table(text).into_iter().filter(|r| r[0] == scene).collect();
        assert!(!rows.is_empty());
        let mut c = unit(quirks, rows[0][4]);
        for r in &rows {
            let (t, interval) = (r[2], r[3]);
            for (name, &v) in INPUTS.iter().zip(&r[5..23]) {
                put(&mut c, name, v).unwrap();
            }
            c.do_step(t, interval).unwrap();
            for (i, (name, &e)) in OUTPUTS.iter().zip(&r[23..35]).enumerate() {
                let a = read(&c, name);
                let err = (a - e).abs();
                let (tol, worst) = if (3..9).contains(&i) {
                    (TOL_LOAD, &mut load)
                } else {
                    (TOL_POINT, &mut point)
                };
                assert!(
                    err <= tol,
                    "scene {scene} k {} {name}: {a} vs {e} (quirks {quirks})",
                    r[1]
                );
                *worst = worst.max(err);
            }
            n += 1;
        }
    }
    (load, point, n)
}

#[test]
fn compiled_unit_matches_every_scene() {
    let (load, point, n) = replay(true, &[0., 1., 2., 3., 4., 5.]);
    assert_eq!(n, rows().len());
    println!("fmu-tire quirks: {n} steps, load {load:.1e} N, point {point:.1e} m");
}

#[test]
fn documented_unit_matches_where_both_agree() {
    let (load, point, n) = replay(false, &[0., 4.]);
    println!("fmu-tire default: {n} steps, load {load:.1e} N, point {point:.1e} m");
}

#[test]
fn documented_unit_matches_the_corrected_class() {
    // Every scene of the default against the real ChTMeasyTire with the contact plane at
    // terrain_height and the bristles integrated over each step, with the tolerances above.
    let (load, point, n) = replay_table(PLANE, false, &[0., 1., 2., 3., 4., 5.]);
    assert_eq!(n, table(PLANE).len());
    println!("fmu-tire-plane default: {n} steps, load {load:.1e} N, point {point:.1e} m");
}

#[test]
fn table_exercises_contact_and_separation() {
    let rows = rows();
    let in_contact = rows.iter().filter(|r| r[28] > 0.).count();
    let clear = rows.iter().filter(|r| r[28] == 0.).count();
    assert!(in_contact > 700 && clear > 100, "{in_contact} {clear}");
    // Every scene has both; in scenes 1 and 2 the clear steps are the wheel center below the
    // terrain height, which the compiled unit treats as no contact.
    for scene in [0., 1., 2.] {
        let of = |contact: bool| {
            rows.iter()
                .filter(|r| r[0] == scene && (r[28] > 0.) == contact)
                .count()
        };
        assert!(of(true) > 50 && of(false) > 5, "scene {scene}");
    }
    // Both slip directions and both lateral force signs appear.
    assert!(rows.iter().any(|r| r[26] > 100.) && rows.iter().any(|r| r[26] < -100.));
    assert!(rows.iter().any(|r| r[27] > 100.) && rows.iter().any(|r| r[27] < -100.));
}

#[test]
fn documented_terrain_and_steps_differ_from_the_compiled_unit() {
    // Scenes 1 and 2 differ by the terrain height, scene 3 only by the bristle step.
    for (scene, field, least) in [
        (1., "wheel_load.force.z", 100.),
        (2., "wheel_load.force.z", 100.),
        (3., "wheel_load.force.x", 1.),
    ] {
        let rows: Vec<_> = rows().into_iter().filter(|r| r[0] == scene).collect();
        let mut a = unit(false, rows[0][4]);
        let mut b = unit(true, rows[0][4]);
        let mut largest = 0f64;
        for r in &rows {
            for c in [&mut a, &mut b] {
                for (name, &v) in INPUTS.iter().zip(&r[5..23]) {
                    put(c, name, v).unwrap();
                }
                c.do_step(r[2], r[3]).unwrap();
            }
            largest = largest.max((read(&a, field) - read(&b, field)).abs());
        }
        assert!(largest > least, "scene {scene}: {largest}");
    }
}

#[test]
fn invalid_input_is_refused_with_the_state_unchanged() {
    let mut c = unit(true, 1e-3);
    // Every input starts at 0: a zero rotation and a zero normal are refused.
    assert!(c.do_step(0., 0.01).is_none());
    assert_eq!(c.time(), 0.);
    assert!(OUTPUTS.iter().all(|n| read(&c, n) == 0.));
    put(&mut c, "wheel_state.rot.e0", 1.).unwrap();
    assert!(c.do_step(0., 0.01).is_none());
    put(&mut c, "terrain_normal.z", 1.).unwrap();
    put(&mut c, "terrain_mu", 0.8).unwrap();
    put(&mut c, "wheel_state.pos.z", 0.45).unwrap();
    put(&mut c, "wheel_state.lin_vel.x", 5.).unwrap();
    put(&mut c, "wheel_state.ang_vel.y", 10.).unwrap();
    c.do_step(0., 0.01).unwrap();
    let before = OUTPUTS.map(|n| read(&c, n));
    let time = c.time();
    assert!(put(&mut c, "wheel_state.pos.z", f64::NAN).is_none());
    assert!(put(&mut c, "no_such_variable", 1.).is_none());
    assert_eq!(read(&c, "wheel_state.pos.z"), 0.45);
    // A terrain normal pointing down is refused by the road: the step fails and time stays.
    put(&mut c, "terrain_normal.z", -1.).unwrap();
    assert!(c.do_step(time, 0.01).is_none());
    assert_eq!(c.time(), time);
    assert_eq!(
        OUTPUTS[..9].iter().map(|n| read(&c, n)).collect::<Vec<_>>(),
        before[..9]
    );
    put(&mut c, "terrain_normal.z", 1.).unwrap();
    c.do_step(time, 0.01).unwrap();
    assert!(c.time() > time);
    // Determinism: a fresh unit fed the same inputs repeats the outputs.
    let mut d = unit(true, 1e-3);
    for (n, v) in [
        ("wheel_state.rot.e0", 1.),
        ("terrain_normal.z", 1.),
        ("terrain_mu", 0.8),
        ("wheel_state.pos.z", 0.45),
        ("wheel_state.lin_vel.x", 5.),
        ("wheel_state.ang_vel.y", 10.),
    ] {
        put(&mut d, n, v).unwrap();
    }
    d.do_step(0., 0.01).unwrap();
    assert_eq!(OUTPUTS.map(|n| read(&d, n)), before);
}

#[test]
fn bad_parameters_and_files_are_refused() {
    let mut m = ForceElementTire::new(vec![(TIRE_FILE.into(), TIRE.into())]).unwrap();
    assert!(m.set("step_size", Value::Real(0.)).is_none());
    assert!(m.set("step_size", Value::Real(-1e-3)).is_none());
    assert_eq!(m.step_size, 1e-3);
    // Missing file, and a tire that is not TMeasy.
    let mut c = Component::new(ForceElementTire::new(Vec::new()).unwrap()).unwrap();
    c.enter_initialization_mode().unwrap();
    assert!(c.exit_initialization_mode().is_none());
    assert_eq!(c.state(), MachineState::InitializationMode);
    let fiala = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json");
    let mut c =
        Component::new(ForceElementTire::new(vec![(TIRE_FILE.into(), fiala.into())]).unwrap())
            .unwrap();
    c.enter_initialization_mode().unwrap();
    assert!(c.exit_initialization_mode().is_none());
    // Too many or too large resources.
    assert!(ForceElementTire::new(vec![("a".into(), String::new()); 9]).is_none());
    assert!(ForceElementTire::new(vec![("a".into(), "x".repeat((1 << 20) + 1))]).is_none());
    // Stepping before initialization is refused.
    let mut c = Component::new(ForceElementTire::new(Vec::new()).unwrap()).unwrap();
    assert!(c.do_step(0., 0.01).is_none());
}

#[test]
fn variables_start_at_their_description_values() {
    let m = ForceElementTire::new(vec![(TIRE_FILE.into(), TIRE.into())]).unwrap();
    let table = m.table().unwrap();
    let c = Component::new(m).unwrap();
    for name in INPUTS.iter().chain(&OUTPUTS).chain(&["step_size"]) {
        assert_eq!(
            Some(&Value::Real(read(&c, name))),
            table.value(name),
            "{name}"
        );
    }
}

#[test]
fn documented_terrain_height_lifts_the_contact_plane() {
    // Scene 0 (level terrain at height 0) raised by d with terrain_height = d: the same load,
    // with the points raised by d.
    let d = 0.25;
    let rows: Vec<_> = rows().into_iter().filter(|r| r[0] == 0.).collect();
    let mut c = unit(false, rows[0][4]);
    let mut largest = 0f64;
    for r in &rows {
        for (name, &v) in INPUTS.iter().zip(&r[5..23]) {
            let v = match *name {
                "wheel_state.pos.z" => v + d,
                "terrain_height" => d,
                _ => v,
            };
            put(&mut c, name, v).unwrap();
        }
        c.do_step(r[2], r[3]).unwrap();
        for (i, (name, &e)) in OUTPUTS.iter().zip(&r[23..35]).enumerate() {
            let shift = if (i == 2 && r[28] > 0.) || i == 11 {
                d
            } else {
                0.
            };
            let err = (read(&c, name) - (e + shift)).abs();
            assert!(err <= TOL_LOAD, "k {} {name}", r[1]);
            largest = largest.max(err);
        }
    }
    println!(
        "fmu-tire shifted: {} steps, largest error {largest:.1e}",
        rows.len()
    );
}

#[test]
fn degenerate_normals_give_finite_loads_or_a_refusal() {
    // A vertical terrain normal, one along the axle and one nearly horizontal, in contact
    // range, in both modes: each step is refused with the time kept, or every output is finite.
    for quirks in [false, true] {
        for normal in [[1., 0., 0.], [0., 1., 0.], [1., 0., 1e-300], [0.6, 0., 0.8]] {
            let mut c = unit(quirks, 1e-3);
            let values = [
                0., 0., 0.448, 1., 0., 0., 0., 5., 0., 0., 0., 11., 0., 0.02, normal[0], normal[1],
                normal[2], 0.8,
            ];
            for (name, &v) in INPUTS.iter().zip(&values) {
                put(&mut c, name, v).unwrap();
            }
            let time = c.time();
            if c.do_step(0., 1e-3).is_some() {
                for name in OUTPUTS {
                    assert!(read(&c, name).is_finite(), "{normal:?} {quirks} {name}");
                }
            } else {
                assert_eq!(c.time(), time);
            }
        }
    }
}

/// The FMU entry points: exitInitializationModeIMPL is `Model::initialize` (CreateTire: the
/// tire file read at exit), doStepIMPL is `Model::advance`, whose `place` sets the spindle and
/// the LocalTerrain before each step (SynchronizeTire). The FmuComponent table is
/// `vehicle_units::force_element_tire`.
#[test]
fn model_hooks_are_the_fmu_entry_points() {
    let mut m = ForceElementTire::new(vec![(TIRE_FILE.into(), TIRE.into())]).unwrap();
    assert!(m.initialize().is_some());
    // Without the spindle and terrain inputs that the replay sets before each step, the step
    // is refused, directly and through the component.
    let mut time = 0.;
    assert!(m.advance(&mut time, 0., 1e-3).is_none());
    assert!(unit(false, 1e-3).do_step(0., 1e-3).is_none());
    let mut missing = ForceElementTire::new(Vec::new()).unwrap();
    assert!(missing.initialize().is_none(), "no tire file");
    assert!(chrono_rs::fmi2::vehicle_units::force_element_tire().is_ok());
}
