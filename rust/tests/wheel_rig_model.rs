//! The multibody model of ChWheelTestRig against src/tests/rust/wheel-rig-model.sh: the real rig with the sparse QR
//! solver, free runs of up to 0.6 s from `Initialize` in nine cases, and a rotational steering actuator.
use chrono_rs::{
    functions::{forward_derivative, sine},
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Smc, System},
    wheel::{
        HandlingModel, RigidTire, SteeringActuator, TMeasyModel, TerrainParamsGranular,
        TerrainParamsRigid, TerrainParamsScm, TerrainPatchSize, WheelAssembly, WheelRigMode,
        WheelRigModel, WheelRigSoil, WheelRigTerrain, WheelRigTire, WheelSpec, WheelTestRig,
    },
    wheeled::SuspensionSpec,
};
use std::rc::Rc;

const CSV: &str = include_str!("wheel-rig-model.csv");

fn data(name: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{name}")).unwrap()
}

fn rows(kind: f64, case: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind && r[1] == case)
        .collect()
}

/// The rows of a kind that has no case.
fn rows_of(kind: f64) -> Vec<Vec<f64>> {
    let line = |l: &str| {
        l.split(',')
            .map(|x| x.parse().unwrap())
            .collect::<Vec<f64>>()
    };
    let rows: Vec<_> = CSV.lines().map(line).filter(|r| r[0] == kind).collect();
    assert!(!rows.is_empty());
    rows
}

fn world() -> System {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    assert!(world.set_smc(Some(Smc::default())));
    world
}

fn assembly(case: usize) -> WheelAssembly {
    let tire = match case {
        1 | 5 => {
            let text = data("hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json");
            let (tire, mesh) = RigidTire::from_json(&text, |f| Some(data(f))).unwrap();
            WheelRigTire::Rigid(tire, mesh)
        }
        2 => {
            let text = data("hmmwv/tire/HMMWV_RigidTire.json");
            let (mut tire, mesh) = RigidTire::from_json(&text, |_| None).unwrap();
            tire.compiled_quirks = true;
            WheelRigTire::Rigid(tire, mesh)
        }
        4 => {
            let text = data("hmmwv/tire/HMMWV_TMsimpleTire.json");
            WheelRigTire::Handling(HandlingModel::from_json(&text).unwrap())
        }
        _ => {
            let text = data("hmmwv/tire/HMMWV_TMeasyTire.json");
            WheelRigTire::TMeasy(TMeasyModel::from_json(&text).unwrap())
        }
    };
    let suspension = match case {
        3 | 6 => Some("hmmwv/suspension/HMMWV_DoubleWishboneFront.json"),
        4 => Some("hmmwv/suspension/HMMWV_ThreeLinkIRS.json"),
        5 => Some("generic/suspension/MultiLink.json"),
        8 => Some("generic/suspension/SolidAxle.json"),
        _ => None,
    };
    WheelAssembly {
        wheel: WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap(),
        tire,
        tire_visual: None,
        suspension: suspension.map(|f| {
            SuspensionSpec::from_json(&data(f))
                .unwrap()
                .with_compiled_quirks()
        }),
        compiled_quirks: true,
    }
}

fn settings(case: usize) -> (WheelTestRig, WheelRigSoil, WheelRigMode) {
    let mut rig = WheelTestRig::new(true);
    let mut size = TerrainPatchSize {
        length: 6.,
        width: 4.,
        depth: 0.,
    };
    let soil = if case == 1 || case == 5 {
        size.width = 1.;
        assert!(rig.set_terrain(WheelRigTerrain::Scm, size));
        WheelRigSoil::Scm(TerrainParamsScm {
            k_phi: 1.5e6,
            cohesion: 1300.,
            friction_deg: 31.1,
            grid_spacing: 0.04,
            ..TerrainParamsScm::default()
        })
    } else {
        assert!(rig.set_terrain(WheelRigTerrain::Rigid, size));
        WheelRigSoil::Rigid(TerrainParamsRigid {
            mu: 0.7,
            ..TerrainParamsRigid::default()
        })
    };
    rig.normal_load = if case < 3 || case == 7 { 3500. } else { 9000. };
    match case {
        0 => {
            rig.camber = 0.05;
            assert!(rig.set_time_delay(0.02));
            assert!(rig.set_constant_longitudinal_slip(0.2, 2.));
            rig.set_slip_angle_function(Rc::new(|t| sine(t, 0.1, 1., 0., 0.)[0]));
        }
        1 => assert!(rig.set_constant_longitudinal_slip(0.3, 1.5)),
        2 => rig.camber = 0.1,
        3 => {
            rig.set_long_speed_function(Rc::new(|_| 2.));
            rig.set_ang_speed_function(Rc::new(|_| 4.4));
            rig.set_steering_angle_function(Rc::new(|t| sine(t, 0.15, 2., 0., 0.)[0]));
            assert!(rig.enable_steering_feedback(true, 0.05));
        }
        4 => {
            assert!(rig.set_constant_longitudinal_slip(-0.1, 2.));
            rig.set_steering_angle_function(Rc::new(|_| 0.1));
        }
        5 => {
            assert!(rig.set_time_delay(0.05));
            rig.set_long_speed_function(Rc::new(|t| 2. * t));
            rig.set_ang_speed_function(Rc::new(|t| 5. * t));
            rig.set_steering_actuator_function(Rc::new(|t| 0.06 * t));
        }
        7 => rig.camber = -0.1,
        _ => {}
    }
    let mode = match case {
        2 | 8 => WheelRigMode::Drop,
        6 | 7 => WheelRigMode::Suspend,
        _ => WheelRigMode::Test,
    };
    (rig, soil, mode)
}

/// Tolerances of each case in the order of [NAMES]: at most ten times the measured error of the row above it, and not
/// below 1e-12. The free wheel and the force element tires repeat the sparse QR solution to
/// the tolerance of the iterative solver; the rigid tires add the rounding of single precision contact points.
const TOLERANCES: [[f64; 14]; 9] = [
    // measured 5.6e-17, 0.0e+00, 0.0e+00, 6.2e-15, 5.1e-14, 1.7e-12, 9.3e-12 (Wasm), 2.5e-16, 0.0e+00, 1.1e-06, 2.2e-09, 4.0e-09, 1.8e-09, 2.2e-12
    [
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 9e-12, 5e-11, 1e-12, 1e-12, 6e-6, 2e-8, 2e-8, 9e-9,
        2e-11,
    ],
    // measured 5.6e-17, 0.0e+00, 0.0e+00, 7.2e-08, 4.4e-16, 2.8e-06, 5.9e-13, 6.7e-17, 0.0e+00, 2.4e-02, 1.5e-02, 2.8e-01, 1.5e-02, 2.4e-12
    [
        1e-12, 1e-12, 1e-12, 4e-7, 1e-12, 2e-5, 3e-12, 1e-12, 1e-12, 2e-1, 8e-2, 2e0, 8e-2, 2e-11,
    ],
    // measured 5.6e-17, 0.0e+00, 0.0e+00, 6.7e-16, 6.7e-16, 1.7e-13, 9.3e-13, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 7.1e-10, 1.2e-02, 0.0e+00
    [
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 9e-12, 1e-12, 1e-12, 1e-12, 1e-12, 7e-9, 1e-1,
        1e-12,
    ],
    // measured 1.3e-09, 2.9e-08, 0.0e+00, 7.2e-11, 1.3e-09, 1.0e-08, 6.4e-08, 2.9e-10, 6.8e-11, 1.0e-04, 1.7e-05, 4.9e-05, 2.1e-05, 6.1e-09
    [
        7e-9, 2e-7, 1e-12, 4e-10, 7e-9, 5e-8, 4e-7, 2e-9, 4e-10, 5e-4, 9e-5, 3e-4, 2e-4, 4e-8,
    ],
    // measured 2.1e-09, 0.0e+00, 0.0e+00, 7.4e-15, 2.1e-09, 1.1e-12, 3.3e-10, 2.0e-15, 0.0e+00, 1.1e-06, 9.3e-09, 4.8e-09, 2.1e-09, 9.9e-12
    [
        2e-8, 1e-12, 1e-12, 1e-12, 2e-8, 6e-12, 2e-9, 1e-12, 1e-12, 6e-6, 5e-8, 3e-8, 2e-8, 5e-11,
    ],
    // measured 1.0e-09, 0.0e+00, 0.0e+00, 5.0e-08, 2.0e-08, 4.0e-06, 3.0e-06, 2.1e-09, 0.0e+00, 2.2e-02, 2.3e-02, 1.1e-01, 2.3e-02, 5.9e-07
    [
        5e-9, 1e-12, 1e-12, 3e-7, 1e-7, 2e-5, 2e-5, 2e-8, 1e-12, 2e-1, 2e-1, 6e-1, 2e-1, 3e-6,
    ],
    // measured 0.0e+00, 0.0e+00, 0.0e+00, 6.7e-16, 2.1e-15, 3.3e-13, 2.1e-12, 1.1e-17, 0.0e+00, 0.0e+00, 0.0e+00, 1.4e-09, 5.9e-10, 0.0e+00
    [
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 2e-12, 2e-11, 1e-12, 1e-12, 1e-12, 1e-12, 7e-9, 3e-9,
        1e-12,
    ],
    // measured 5.6e-17, 0.0e+00, 0.0e+00, 7.0e-17, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00, 0.0e+00
    [
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12,
        1e-12,
    ],
    // measured 0.0e+00, 0.0e+00, 0.0e+00, 2.7e-14, 2.8e-14, 4.9e-12, 4.1e-11, 1.9e-16, 0.0e+00, 0.0e+00, 0.0e+00, 1.9e-08, 8.7e-09, 0.0e+00
    [
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 3e-11, 3e-10, 1e-12, 1e-12, 1e-12, 1e-12, 1e-7, 5e-8,
        1e-12,
    ],
];

/// What each tolerance covers.
const NAMES: [&str; 14] = [
    "setup",
    "map",
    "clock",
    "position",
    "rotation",
    "velocity",
    "spin",
    "steer",
    "offset",
    "carrier force",
    "wheel load",
    "tire force",
    "tire moment",
    "slips",
];

#[test]
fn rig_model_against_the_compiled_rig() {
    // Apply both sets of local shapes to the same moving body so the legacy dynamics stay comparable.
    let corrected = WheelTestRig::new(false)
        .visualization(chrono_rs::wheel::WheelRigLayout::Steerable)
        .unwrap();
    let center = corrected
        .shapes
        .iter()
        .find(|s| s.body == "rig_rack")
        .unwrap()
        .shape
        .frame
        .position;
    let mut worst = [[0_f64; 14]; 9];
    for (case, worst) in worst.iter_mut().enumerate() {
        let mut note = |i: usize, got: &[f64], want: &[f64]| {
            for (g, e) in got.iter().zip(want) {
                worst[i] = worst[i].max((g - e).abs());
            }
        };
        use chrono_rs::mbs_yaml::utils::VisualizationType;
        let (mut rig, soil, mode) = settings(case);
        rig.set_visualization_type(VisualizationType::None);
        let mounted = assembly(case);
        let mut m = WheelRigModel::new(world(), rig, &mounted, soil, mode, 0.5).unwrap();
        let visual = m.visualization().unwrap();
        assert_eq!(visual.tire, VisualizationType::None);
        assert_eq!(
            visual.suspension,
            mounted.has_suspension().then_some(VisualizationType::None)
        );
        let rack = visual.shapes.iter().find(|s| s.body == "rig_rack");
        assert_eq!(rack.is_some(), mounted.is_steerable());
        if let Some(rack) = rack {
            assert_eq!(rack.shape.frame.position.z, -0.4);
        }
        let s = &rows(0., case as f64)[0];
        let hub = m.hub().unwrap();
        let q = hub.rot;
        let (height, offset) = m.rig().terrain_location();
        let travel = m.loaded_travel();
        let map = m
            .rig()
            .steering_map()
            .map_or(0, |map| map.angle.table().len());
        note(0, &[m.rig().mass(), height, offset], &[s[3], s[6], s[7]]);
        note(
            0,
            &[hub.pos.x, hub.pos.y, hub.pos.z, q.w, q.x, q.y, q.z],
            &s[8..15],
        );
        note(0, &[travel.map_or(0., |t| t.travel)], &s[16..17]);
        // The compiled force is the one of the last assembly before the steering map.
        let support = travel.map_or(0., |t| t.force);
        assert!((support - s[17]).abs() <= 1e-4, "{support} vs {}", s[17]);
        assert_eq!(
            (map as f64, f64::from(m.rig().steering_input().is_some())),
            (s[18], s[19])
        );
        for (r, (c, a)) in rows(1., case as f64).iter().zip(
            m.rig()
                .steering_map()
                .map_or(&[][..], |map| map.angle.table()),
        ) {
            note(1, &[*c, *a], &r[2..4]);
        }
        let mut step = 0.;
        for r in rows(2., case as f64) {
            while step < r[2] {
                m.advance(2e-3).unwrap();
                step += 1.;
            }
            let hub = m.hub().unwrap();
            let out = m.outputs().unwrap();
            let rig = m.rig();
            if let Some(SteeringActuator::Linear { body, .. }) = m.steering_actuator() {
                let body = m.system().body(body).unwrap();
                let legacy = rack.unwrap().shape.frame.position;
                assert!((body.point_to_world(center) - body.position).norm() < 1e-12);
                assert!(((body.point_to_world(legacy) - body.position).norm() - 0.4).abs() < 1e-12);
            }
            assert_eq!(
                f64::from(rig.output_enabled()),
                r[4],
                "case {case} step {step}"
            );
            assert_eq!(
                f64::from(mode == WheelRigMode::Test && !rig.drop_active()),
                r[6]
            );
            note(2, &[m.system().time(), rig.time_delay()], &[r[3], r[5]]);
            let p = m.wheel_pos().unwrap();
            let c = m.pos().unwrap();
            let q = hub.rot;
            note(3, &[p.x, p.y, p.z], &r[7..10]);
            note(3, &[c.x, c.y, c.z, m.chassis_pos().unwrap().z], &r[20..24]);
            note(4, &[q.w, q.x, q.y, q.z], &r[10..14]);
            let (v, w) = (hub.lin_vel, hub.ang_vel_local);
            note(5, &[v.x, v.y, v.z], &r[14..17]);
            note(6, &[w.x, w.y, w.z], &r[17..20]);
            let steer = rig.steering_angle(out.hub_yaw.unwrap());
            note(7, &[out.steering_actuator.unwrap_or(0.), steer], &r[24..26]);
            note(8, &[rig.steering_correction()], &r[26..27]);
            note(9, &[out.lin_motor_force.unwrap_or(0.)], &r[27..28]);
            note(10, &[out.rot_motor_load.unwrap_or(0.)], &r[28..29]);
            let f = m.tire_force();
            let reported = m.report_wheel_force();
            let on = rig.output_enabled();
            assert_eq!(reported.force, if on { f.force } else { Vec3::ZERO });
            note(11, &[f.force.x, f.force.y, f.force.z], &r[29..32]);
            note(12, &[f.moment.x, f.moment.y, f.moment.z], &r[32..35]);
            let channels = rig.output_channels(&hub, &out);
            let channel = |name| channels.iter().find(|c| c.0 == name).map_or(0., |c| c.2);
            note(
                13,
                &[
                    channel("long_slip"),
                    channel("slip_angle"),
                    channel("camber_angle"),
                ],
                &r[36..39],
            );
            note(3, &[channel("suspension_travel")], &r[39..40]);
        }
        for (n, w) in NAMES.iter().zip(worst) {
            print!("{n} {w:.1e}; ");
        }
        println!();
    }
    for (case, (worst, tolerances)) in worst.iter().zip(&TOLERANCES).enumerate() {
        for (name, (w, t)) in NAMES.iter().zip(worst.iter().zip(tolerances)) {
            assert!(w <= t, "case {case} {name}: {w:e} above {t:e}");
        }
    }
}

#[test]
fn loads_outside_the_range_of_the_suspension() {
    for r in rows_of(5.) {
        let (mut rig, soil, mode) = settings(3);
        rig.normal_load = r[1];
        let m = WheelRigModel::new(world(), rig, &assembly(3), soil, mode, 0.5).unwrap();
        let (travel, hub) = (m.loaded_travel().unwrap(), m.hub().unwrap().pos);
        println!("load {}: {travel:?} against {r:?}", r[1]);
        assert!((travel.travel - r[2]).abs() < 1e-7);
        assert!((travel.force - r[3]).abs() < 1e-6 * r[3].abs());
        assert!((hub - Vec3::new(r[4], r[5], r[6])).norm() < 1e-7);
        let points = m
            .rig()
            .steering_map()
            .map_or(1, |map| map.angle.table().len());
        assert_eq!(points as f64, r[7]);
    }
}

// A cylinder that lies flat has no unique contact point: the compiled code picks another one for each of these cambers
// and then goes another way. All of them have no contact before the shapes overlap, and one at the first overlap.
#[test]
fn a_flat_cylinder_starts_with_one_contact() {
    let rows = rows_of(6.);
    for camber in [0., 1e-17, -1e-17, 4e-17, 1e-15] {
        let (mut rig, soil, mode) = settings(2);
        rig.camber = camber;
        let mut m = WheelRigModel::new(world(), rig, &assembly(2), soil, mode, 0.5).unwrap();
        let run: Vec<_> = rows.iter().filter(|r| r[1] == camber).collect();
        assert_eq!(run.len(), 48);
        for r in run {
            m.advance(1e-3).unwrap();
            let z = m.hub().unwrap().pos.z;
            if r[2] <= 46. {
                assert_eq!(m.system().contact_reports().len() as f64, r[3], "{r:?}");
            }
            // Measured: 1.1e-16 before the contact, 5e-7 after it.
            let bound = if r[2] < 46. { 1e-14 } else { 5e-6 };
            assert!((z - r[4]).abs() < bound, "{z} {r:?}");
        }
    }
}

#[test]
fn rotational_actuator_against_the_compiled_motor() {
    let mut world = world();
    world.gravity = Vec3::new(0., 0., -9.81);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let base = world.add_body(base);
    let mut arm = Body::new(2., Vec3::new(0.2, 0., 0.)).unwrap();
    arm.inertia = Vec3::new(0.02, 0.05, 0.04);
    let arm = world.add_body(arm);
    let at = Vec3::new(0.1, 0., 0.);
    let actuator = SteeringActuator::rotational(&mut world, base, arm, at, Vec3::Z, 1.).unwrap();
    let law = |t: f64| sine(t, 0.6, 1.5, 0., 0.)[0];
    let (mut step, mut held, mut worst) = (0, 0., 0_f64);
    for r in CSV.lines().filter(|l| l.starts_with("3,")) {
        let r: Vec<f64> = r.split(',').map(|x| x.parse().unwrap()).collect();
        while step < r[1] as usize {
            let t = world.time();
            assert!(actuator.command(&mut world, law(t), forward_derivative(law, t), held));
            world.step(2e-3).unwrap();
            held = law(world.time());
            step += 1;
        }
        let q: Quat = world.body(arm).unwrap().orientation;
        let angle = 2. * q.z.atan2(q.w);
        worst = worst.max((actuator.coordinate(&world).unwrap() - r[3]).abs());
        worst = worst.max((angle - r[4]).abs());
    }
    println!("rotational {worst:e}");
    assert!(worst <= 5e-11);
}

#[test]
fn invalid_input_is_refused() {
    let build = |case, edit: &dyn Fn(&mut WheelTestRig, &mut WheelRigSoil, &mut System)| {
        let (mut rig, mut soil, mode) = settings(case);
        let mut world = world();
        edit(&mut rig, &mut soil, &mut world);
        WheelRigModel::new(world, rig, &assembly(case), soil, mode, 0.5)
    };
    assert!(build(7, &|_, _, _| ()).is_some());
    assert!(build(7, &|r, _, _| r.gravity = f64::NAN).is_none());
    assert!(build(7, &|r, _, _| r.normal_load = f64::INFINITY).is_none());
    assert!(build(7, &|r, _, _| r.camber = 1.6).is_none());
    assert!(build(7, &|r, _, _| r.step_size = 0.).is_none());
    // The compiled rig dereferences a null terrain in Advance for the type NONE.
    let none = |r: &mut WheelTestRig, _: &mut WheelRigSoil, _: &mut System| {
        let size = TerrainPatchSize {
            length: 6.,
            width: 4.,
            depth: 0.,
        };
        assert!(r.set_terrain(WheelRigTerrain::None, size));
    };
    assert!(build(7, &none).is_none());
    // A soil of another type than the rig, a world with a body and a force element tire on SCM soil.
    let scm = |_: &mut WheelTestRig, s: &mut WheelRigSoil, _: &mut System| {
        *s = WheelRigSoil::Scm(TerrainParamsScm::default());
    };
    assert!(build(7, &scm).is_none());
    assert!(build(7, &|_, _, w| {
        w.add_body(Body::new(1., Vec3::ZERO).unwrap());
    })
    .is_none());
    assert!(build(2, &|_, s, _| {
        *s = WheelRigSoil::Rigid(TerrainParamsRigid {
            mu: -1.,
            ..TerrainParamsRigid::default()
        });
    })
    .is_none());

    let mut m = build(7, &|_, _, _| ()).unwrap();
    for step in [0., -1e-3, f64::NAN, f64::INFINITY, 1e9, 4.0965] {
        assert!(m.advance(step).is_none());
        assert_eq!(m.system().time(), 0.);
    }
    assert!(m.advance(1e-3).is_some());
    let mut rig = WheelTestRig::new(true);
    assert!(!rig.enable_steering_feedback(true, 0.));
    assert!(!rig.enable_steering_feedback(true, f64::NAN));
}

#[test]
fn terrain_defaults_of_the_header() {
    let line = CSV.lines().find(|l| l.starts_with("4,")).unwrap();
    let want: Vec<f64> = line
        .split(',')
        .skip(1)
        .map(|x| x.parse().unwrap())
        .collect();
    let r = TerrainParamsRigid::default();
    let s = TerrainParamsScm::default();
    let g = TerrainParamsGranular::default();
    let got = [
        f64::from(r.mu),
        f64::from(r.cr),
        f64::from(r.young),
        s.k_phi,
        s.k_c,
        s.n,
        s.cohesion,
        s.friction_deg,
        s.janosi,
        s.grid_spacing,
        f64::from(s.vis_mesh),
        g.radius,
        g.density,
        g.friction,
        g.cohesion,
        g.young,
    ];
    assert_eq!(want, got);
}

#[test]
fn linear_actuator_slides_a_rack() {
    let mut world = world();
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let base = world.add_body(base);
    let rack = world.add_body(Body::new(2., Vec3::new(0.1, 0., 0.3)).unwrap());
    let joints = world.joints.len();
    assert!(SteeringActuator::linear(&mut world, base, rack, Vec3::ZERO).is_none());
    assert!(SteeringActuator::linear(&mut world, base, 9, Vec3::Y).is_none());
    assert_eq!(world.joints.len(), joints);
    let actuator = SteeringActuator::linear(&mut world, base, rack, Vec3::Y).unwrap();
    assert_eq!(actuator.coordinate(&world), Some(0.));
    assert!(!actuator.command(&mut world, f64::NAN, 0., 0.));
    // A ramp of 0.5 m/s: the coordinate is the law at the end of each step.
    let mut worst = 0_f64;
    for _ in 0..50 {
        let t = world.time();
        assert!(actuator.command(&mut world, 0.5 * t, 0.5, 0.5 * t));
        world.step(1e-3).unwrap();
        worst = worst.max((actuator.coordinate(&world).unwrap() - 0.5 * world.time()).abs());
    }
    assert!(worst <= 1e-12, "{worst:e}");
}

#[test]
fn moving_granular_patch() {
    let table = include_str!("wheel-rig-granular.csv");
    for layers in [1, 2] {
        let mut rig = WheelTestRig::new(true);
        rig.step_size = 1e-4;
        rig.normal_load = 3500.;
        assert!(rig.set_terrain(
            WheelRigTerrain::Granular,
            TerrainPatchSize {
                length: 1.6,
                width: 0.35,
                depth: 0.1 * f64::from(layers - 1),
            }
        ));
        let soil = WheelRigSoil::Granular(TerrainParamsGranular {
            radius: 0.05,
            density: 2000.,
            friction: 0.75,
            cohesion: 10.,
            young: 1e6,
        });
        let mut model =
            WheelRigModel::new(world(), rig, &assembly(2), soil, WheelRigMode::Suspend, 0.1)
                .unwrap();
        let mut count = 0;
        for line in table.lines() {
            let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            if r[0] != f64::from(layers) {
                continue;
            }
            assert_eq!(r[1], f64::from(count));
            if count > 0 {
                model.advance(1e-4).unwrap();
            }
            let patch = model.granular_patch().unwrap();
            let first = model.system().body(patch.particle_bodies().start).unwrap();
            let load = model.tire_force();
            let mut got = vec![
                patch.particle_count() as f64,
                patch.patch_rear(),
                patch.patch_front(),
                patch.patch_left(),
                patch.patch_right(),
                patch.patch_bottom(),
                model.wheel_pos().unwrap().z,
            ];
            for x in [first.position, first.velocity, load.force, load.moment] {
                got.extend([x.x, x.y, x.z]);
            }
            // The first sphere is relocated at step 1. Load sums reach 46 kN
            // and differ by about 1.4e-11 N between the two solvers.
            assert_eq!(r.len(), got.len() + 2);
            for (i, (a, b)) in got.iter().zip(&r[2..]).enumerate() {
                let tol = if i < 13 { 1e-13 } else { 1e-10 };
                assert!(
                    (a - b).abs() <= tol,
                    "layers {layers}, step {count}, field {i}: {a} vs {b}"
                );
            }
            count += 1;
        }
        assert_eq!(count, 5);
    }
}

#[test]
fn granular_nsc_material_and_limits() {
    let build = |radius: f64, depth: f64, case| {
        let mut rig = WheelTestRig::new(true);
        rig.normal_load = 3500.;
        assert!(rig.set_terrain(
            WheelRigTerrain::Granular,
            TerrainPatchSize {
                length: 1.6,
                width: 0.35,
                depth,
            }
        ));
        let mut system = System::new(Vec3::ZERO);
        assert!(system.set_nsc(Some(chrono_rs::physics::Nsc::default())));
        let soil = WheelRigSoil::Granular(TerrainParamsGranular {
            radius,
            cohesion: 100.,
            ..TerrainParamsGranular::default()
        });
        WheelRigModel::new(
            system,
            rig,
            &assembly(case),
            soil,
            WheelRigMode::Suspend,
            0.1,
        )
    };
    let m = build(0.05, 0.1, 2).unwrap();
    let bed = m.granular_patch().unwrap();
    assert_eq!(bed.collision_envelope(), Some(0.05 * 0.05));
    let impulse = std::f64::consts::PI * 0.05 * 0.05 * 100. * 1e-3;
    assert_eq!(
        bed.contact_material().cohesion_impulse,
        f64::from(impulse as f32)
    );
    assert!(build(0., 0.1, 2).is_none());
    assert!(build(0.05, -0.1, 2).is_none());
    assert!(build(0.05, 0.1, 7).is_none()); // handling tire
    assert!(build(0.15, 0.1, 2).is_none()); // insufficient room to shift the bed
}
