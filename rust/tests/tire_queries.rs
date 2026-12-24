// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Queries and settings of a mounted wheel and tire against the compiled
//! ChTire, ChForceElementTire, ChRigidTire and ChWheel
//! (src/tests/rust/tire-queries.sh).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    terrain::Terrain,
    vehicle_cosim::TerrainForce,
    wheel::{
        FialaTire, HandlingModel, Pac02Tire, RigidTire, Side, TMeasyModel, TMeasyTire,
        TMsimpleTire, WheelSpec, WheelState,
    },
};

/// Relative to the larger of 1 and the compiled value.
const TOLERANCE: f64 = 1e-10;
/// The C++ checkpoint and plot files hold six digits.
const FILE_DIGITS: f64 = 1e-5;
/// ChTriangleMeshConnected reads the OBJ coordinates in single precision.
const FLOAT_FILE: f64 = 1e-6;
const STEP: f64 = 2e-3;
const TIRE_STEP: f64 = 4e-4;
const TEMPLATES: [&str; 5] = [
    "TMeasyTire",
    "FialaTire",
    "Pac89Tire",
    "Pac02Tire",
    "TMsimpleTire",
];

fn data(file: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

fn tire(name: &str) -> String {
    data(&format!("hmmwv/tire/HMMWV_{name}.json"))
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("tire-queries.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// A spindle with the HMMWV wheel on the right side, 0.1 m inwards.
fn mount(gravity: f64) -> (System, usize, usize) {
    let mut world = System::new(-gravity * Vec3::Z);
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.8_f32)).unwrap();
    let mut body = Body::new(20., Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(0.5, 0.8, 0.5);
    let spindle = world.add_body(body);
    let spec = WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
    let wheel = world.add_wheel(spindle, spec, 0.1, None).unwrap();
    (world, spindle, wheel)
}

fn fitted(kind: usize) -> (System, usize, usize) {
    let text = tire(TEMPLATES[kind]);
    let (mut world, spindle, wheel) = mount(9.81);
    match kind {
        0 => {
            let model = TMeasyModel::from_json(&text).unwrap();
            world.fit_tmeasy(wheel, model).unwrap();
        }
        1 => {
            let (mut other, spindle, _) = mount(9.81);
            let spec = WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
            let model = FialaTire::from_json(&text).unwrap();
            let wheel = other.add_wheel(spindle, spec, 0.1, Some(model)).unwrap();
            return (other, spindle, wheel);
        }
        3 => {
            let tir = |name: &str| Some(data(name));
            let model = Pac02Tire::from_json_with(&text, true, tir).unwrap();
            world
                .fit_handling(wheel, HandlingModel::from(model), Side::Right)
                .unwrap();
        }
        _ => {
            let model = HandlingModel::from_json(&text).unwrap();
            world.fit_handling(wheel, model, Side::Right).unwrap();
        }
    }
    (world, spindle, wheel)
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn set_state(world: &mut System, spindle: usize, v: &[f64]) {
    let body = world.body_mut(spindle).unwrap();
    body.position = vec3(v);
    body.orientation = Quat::new(v[3], v[4], v[5], v[6]);
    body.velocity = vec3(&v[7..]);
    body.angular_velocity = vec3(&v[10..]);
}

#[test]
fn reports_and_states_match_the_compiled_tires() {
    let rows = rows();
    let mut worst = [0_f64; 5];
    for kind in 0..5 {
        let (mut world, spindle, wheel) = fitted(kind);
        assert_eq!(world.tire_template(wheel), Some(Some(TEMPLATES[kind])));
        assert_eq!(world.wheel_spindle(wheel), Some(spindle));
        assert_eq!(world.tire_step(wheel), Some(None));
        assert!(world.set_tire_step(wheel, Some(TIRE_STEP)));
        let mut contacts = 0;
        for row in rows.iter().filter(|r| r.len() == 35 && r[0] == kind as f64) {
            set_state(&mut world, spindle, &row[2..]);
            // ChWheel::GetState at the wheel centre, 0.1 m along the spindle Y axis: omega is the spin about the spindle Y axis.
            let state: WheelState = world.wheel_state(wheel).unwrap();
            let arm = 0.1 * Quat::new(row[5], row[6], row[7], row[8]).rotate(Vec3::Y);
            assert_eq!(state.angular_velocity, vec3(&row[12..]));
            let velocity = vec3(&row[9..]) + state.angular_velocity.cross(arm);
            assert!((state.position - vec3(&row[2..]) - arm).norm() < 1e-14);
            assert!((state.velocity - velocity).norm() < 1e-13);
            let q = state.orientation;
            assert!((q.conjugate() * Quat::new(row[5], row[6], row[7], row[8])).w > 1. - 1e-15);
            let omega = q.rotate(Vec3::Y).dot(state.angular_velocity);
            assert!((state.omega - omega).abs() < 1e-12);
            let r = world.tire_report(wheel).unwrap();
            assert_eq!(r.frame.is_some(), row[15] == 1., "step {}", row[1]);
            contacts += usize::from(r.frame.is_some());
            let f = r.frame.unwrap_or(Frame {
                position: Vec3::ZERO,
                rotation: Quat::new(0., 0., 0., 0.),
            });
            assert_eq!(world.step(STEP), Ok(()));
            let states = world.tire_states(wheel).unwrap();
            let found = [
                f.position.x,
                f.position.y,
                f.position.z,
                f.rotation.w,
                f.rotation.x,
                f.rotation.y,
                f.rotation.z,
                r.force.x,
                r.force.y,
                r.force.z,
                r.moment.x,
                r.moment.y,
                r.moment.z,
                r.deflection,
                r.omega,
                r.grip_saturation[0],
                r.grip_saturation[1],
                states[0],
                states[1],
            ];
            assert_eq!(r.normal_force, r.force.z);
            for (i, (a, b)) in found.iter().zip(&row[16..]).enumerate() {
                let error = (a - b).abs() / b.abs().max(1.);
                worst[kind] = worst[kind].max(error);
                assert!(
                    error <= TOLERANCE,
                    "{} step {} value {i}: {a} {b}",
                    TEMPLATES[kind],
                    row[1]
                );
            }
            // The checkpoint file after state 35.
            let file = rows.iter().find(|r| r.len() == 3 && r[0] == kind as f64);
            if let (35., Some(file)) = (row[1], file) {
                let text = world.tire_checkpoint(wheel, true).unwrap();
                let numbers: Vec<f64> = text
                    .split_whitespace()
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(numbers, file[1..]);
                assert!((states[0] - file[1]).abs() <= FILE_DIGITS * states[0].abs());
                let full = world.tire_checkpoint(wheel, false).unwrap();
                world.set_tire_states(wheel, [0.; 2]).unwrap();
                world.read_tire_checkpoint(wheel, &full).unwrap();
                assert_eq!(world.tire_states(wheel), Some(states));
            }
        }
        assert!((15..40).contains(&contacts), "{contacts}");
    }
    // The default force is zero, as the initializers of the C++ structure.
    let none = TerrainForce::default();
    assert_eq!([none.force, none.point, none.moment], [Vec3::ZERO; 3]);
    eprintln!("largest relative errors {worst:?}");
}

#[test]
fn tire_step_survives_a_checkpoint_and_rejects_bad_values() {
    let (mut world, spindle, wheel) = fitted(0);
    let state = rows().into_iter().find(|r| r.len() == 35 && r[1] == 5.);
    set_state(&mut world, spindle, &state.unwrap()[2..]);
    let mut plain = world.clone();
    assert!(world.set_tire_step(wheel, Some(TIRE_STEP)));
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(!world.set_tire_step(wheel, Some(bad)));
        assert_eq!(world.tire_step(wheel), Some(Some(TIRE_STEP)));
    }
    let saved = world.checkpoint().unwrap();
    assert_eq!(plain.checkpoint().unwrap().len() + 9, saved.len());
    let mut copy = System::from_checkpoint(&saved).unwrap();
    assert_eq!(copy.tire_step(wheel), Some(Some(TIRE_STEP)));
    assert_eq!(copy.checkpoint().unwrap(), saved);
    for w in [&mut world, &mut copy, &mut plain] {
        w.step(STEP).unwrap();
    }
    assert_eq!(world.tire_states(wheel), copy.tire_states(wheel));
    assert_ne!(world.tire_states(wheel), plain.tire_states(wheel));
    assert!(world.set_tire_step(wheel, None));
    assert_eq!(world.tire_step(wheel), Some(None));

    // Rejected states and texts keep the bristles.
    let kept = copy.tire_states(wheel);
    assert!(copy.set_tire_states(wheel, [f64::NAN, 0.]).is_none());
    for text in ["", "\n1 2", "1", "a 2", "1 inf"] {
        assert!(copy.read_tire_checkpoint(wheel, text).is_none(), "{text:?}");
    }
    assert_eq!(copy.tire_states(wheel), kept);
    copy.read_tire_checkpoint(wheel, "1e-4 -2e-4 rest\nmore")
        .unwrap();
    assert_eq!(copy.tire_states(wheel), Some([1e-4, -2e-4]));

    // A bare rim has no tire data.
    let (mut bare, spindle, rim) = mount(9.81);
    assert_eq!(bare.tire_template(rim), Some(None));
    assert_eq!(bare.wheel_spindle(rim), Some(spindle));
    assert!(bare.tire_report(rim).is_none() && bare.tire_states(rim).is_none());
    assert!(!bare.set_tire_step(rim, Some(1e-3)) && bare.tire_step(rim).is_none());
    assert!(bare.tire_checkpoint(rim, false).is_none());
    assert!(bare.wheel_spindle(9).is_none() && bare.tire_template(9).is_none());
}

#[test]
fn supplied_force_and_rigid_vertices() {
    let rows = rows();
    let state = rows.iter().find(|r| r.len() == 35 && r[1] == 7.).unwrap();
    let (mut world, spindle, wheel) = mount(0.);
    set_state(&mut world, spindle, &state[2..]);
    let force = TerrainForce {
        point: Vec3::new(0.3, 0.2, 0.1),
        force: Vec3::new(1000., -2000., 5000.),
        moment: Vec3::new(30., -40., 50.),
    };
    let bad = TerrainForce {
        moment: Vec3::new(f64::NAN, 0., 0.),
        ..force
    };
    assert!(world.apply_tire_force(wheel, bad).is_none());
    assert!(world.apply_tire_force(9, force).is_none());
    world.apply_tire_force(wheel, force).unwrap();
    world.step(1e-3).unwrap();
    let body = world.body(spindle).unwrap();
    let (v, w) = (body.velocity, body.angular_velocity);
    let want = rows.iter().find(|r| r.len() == 7).unwrap();
    for (a, b) in [v.x, v.y, v.z, w.x, w.y, w.z].into_iter().zip(&want[1..]) {
        assert!((a - b).abs() <= TOLERANCE * b.abs().max(1.), "{a} {b}");
    }

    let text = tire("RigidMeshTire_Coarse");
    let (mut world, spindle, _) = mount(9.81);
    let (model, mesh) = RigidTire::from_json(&text, |name| Some(data(name))).unwrap();
    let spec = WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
    let rigid = world
        .add_rigid_wheel(spindle, spec, 0.1, model, mesh)
        .unwrap();
    set_state(&mut world, spindle, &state[2..]);
    assert_eq!(world.tire_template(rigid), Some(Some("RigidTire")));
    assert!(world.tire_report(rigid).is_none());
    let found = world.rigid_tire_vertices(rigid).unwrap();
    let mut count = 0;
    for row in rows.iter().filter(|r| r.len() == 8) {
        let [p, v] = found[row[1] as usize];
        for (a, b) in [p.x, p.y, p.z, v.x, v.y, v.z].into_iter().zip(&row[2..]) {
            assert!((a - b).abs() <= FLOAT_FILE, "vertex {}: {a} {b}", row[1]);
        }
        count += 1;
    }
    assert_eq!(count, found.len().div_ceil(17));
    let (world, _, wheel) = fitted(0);
    assert!(world.rigid_tire_vertices(wheel).is_none());
    assert!(world.rigid_tire_slip(wheel).is_none());

    let spindle = world.wheel_spindle(wheel).unwrap();
    let (mut world, _, _) = mount(9.81);
    let (model, _) = RigidTire::from_json(&tire("RigidTire"), |_| None).unwrap();
    let spec = WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
    let rigid = world
        .add_rigid_wheel(spindle, spec, 0.1, model, None)
        .unwrap();
    let mut count = 0;
    for row in rows.iter().filter(|r| r.len() == 5) {
        let state = rows.iter().find(|r| r.len() == 35 && r[1] == row[1]);
        set_state(&mut world, spindle, &state.unwrap()[2..]);
        let slip = world.rigid_tire_slip(rigid).unwrap();
        for (a, b) in slip.iter().zip(&row[2..]) {
            assert!((a - b).abs() <= TOLERANCE * b.abs().max(1.), "{a} {b}");
        }
        count += 1;
    }
    assert!(count > 10);
    world.body_mut(spindle).unwrap().position.z = 5.;
    assert_eq!(world.rigid_tire_slip(rigid), Some([0.; 3]));
}

/// Compare the scripts token by token: text exactly, numbers to six digits.
fn same_script(found: &str, want: &str) {
    assert_eq!(found.lines().count(), want.lines().count());
    for (a, b) in found.lines().zip(want.lines()) {
        if a == b {
            continue;
        }
        let numbers = |l: &str| -> Vec<f64> {
            l.split('\t')
                .map(|x| x.parse().unwrap_or_else(|_| panic!("{l:?} in {a:?} {b:?}")))
                .collect()
        };
        for (x, y) in numbers(a).into_iter().zip(numbers(b)) {
            assert!((x - y).abs() <= FILE_DIGITS * y.abs().max(1e-9), "{a} {b}");
        }
    }
}

#[test]
fn plot_scripts() {
    let file = include_str!("tire-plots.txt");
    let section = |name: &str| {
        let head = format!("== {name}\n");
        let start = file.find(&head).unwrap() + head.len();
        let end = file[start..].find("== ").map_or(file.len(), |e| start + e);
        &file[start..end]
    };
    let fiala = FialaTire::from_json(&tire("FialaTire")).unwrap();
    let script = fiala.plot_script("HMMWV Fiala Tire", "HMMWV").unwrap();
    same_script(&script, section("Fiala"));
    let simple = TMsimpleTire::from_json(&tire("TMsimpleTire")).unwrap();
    same_script(
        &simple.plot_script("HMMWV", true).unwrap(),
        section("TMsimple"),
    );
    let closed = simple.plot_script("HMMWV", false).unwrap();
    assert!(closed.lines().all(|l| l.matches('\'').count() % 2 == 0));
    let easy = TMeasyModel::from_json(&tire("TMeasyTire")).unwrap();
    assert_eq!(easy.plot_script("HMMWV", true).unwrap(), section("TMeasy"));

    // The default TMeasy script plots the steady force of the model.
    let script = easy.plot_script("HMMWV", false).unwrap();
    let row = script.lines().find(|l| l.starts_with("0.1\t")).unwrap();
    let design = TMeasyTire::from_json(&tire("TMeasyTire")).unwrap();
    let load = design.nominal_load;
    let want = [
        easy.steady_force(0.1, 0., load),
        easy.steady_force(0.1, 0., 2. * load),
    ];
    let found: Vec<f64> = row.split('\t').map(|x| x.parse().unwrap()).collect();
    for (a, b) in found[1..].iter().zip(want) {
        assert!(b[0] > 0. && (a - b[0]).abs() <= FILE_DIGITS * b[0]);
    }
    let long = "x".repeat(2000);
    assert!(fiala.plot_script(&long, "").is_none());
    assert!(simple.plot_script(&long, false).is_none());
    assert!(easy.plot_script(&long, false).is_none());
}

#[test]
fn load_index_table() {
    // GetTireMaxLoad: ETRTO load index in N, the last entry above the table.
    let table = [0, 108, 279, 280].map(TMsimpleTire::max_load);
    assert_eq!(table, [45., 1000., 136000., 136000.].map(|kg| kg * 9.81));
}
