//! ChWheelTestRig against src/tests/rust/wheel-test-rig.sh: the real rig with
//! the HMMWV wheel and Fiala tire on a rigid patch in five scenarios (TEST with
//! constant slip, slip angle and camber; TEST with given speed functions, a
//! settling time, no gravity and a rising drop; DROP; SUSPEND; TEST with a
//! normal load too small). The multibody model has its own replay in
//! wheel_rig_model.rs; here the replay feeds the recorded hub state and raw forces of each step to [WheelTestRig] and
//! compares what the rig computes from them: masses and terrain placement,
//! the drop and measurement phases, the time delay, the 21 output channels,
//! the patch end and the motor functions.
//!
//! Tolerances, declared before the comparison: values of the same floating
//! point operations agree to 1e-12 (absolute); the slip and camber angles go
//! through the hub Y axis, which Chrono takes from the rotation matrix and the
//! port from a quaternion rotation, and through atan: 1e-14 rad. The steering
//! angle of a wheel without a suspension is the hub yaw on the slip body, zero
//! up to the joint violation of the compiled run (1.9e-8 rad measured;
//! the replay passes no hub yaw, so the rig reports zero): 5e-8 rad.
use chrono_rs::functions::sine;
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::wheel::{
    test_rig_ramp, test_rig_rot_speed, HubState, RigOutputs, TerrainPatchSize, WheelRigMode,
    WheelRigTerrain, WheelTestRig,
};
use std::rc::Rc;

const CSV: &str = include_str!("wheel-test-rig.csv");
const TOL: f64 = 1e-12;
const ANGLE: f64 = 1e-14;
const STEER: f64 = 5e-8;

fn rows(tag: &str, case: usize) -> Vec<Vec<f64>> {
    CSV.lines()
        .filter(|l| l.starts_with(tag))
        .map(|l| {
            l.split(',')
                .skip(1)
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] as usize == case)
        .collect()
}

fn close(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b}");
}

fn mode(code: f64) -> WheelRigMode {
    [
        WheelRigMode::Suspend,
        WheelRigMode::Drop,
        WheelRigMode::Test,
    ][code as usize]
}

// The settings of each scenario of the generator.
fn configure(case: usize) -> (WheelTestRig, f64) {
    let mut rig = WheelTestRig::new(true);
    assert!(rig.set_terrain(
        WheelRigTerrain::Rigid,
        TerrainPatchSize {
            length: 1.6,
            width: 1.,
            depth: 0.
        }
    ));
    let mut drop = 0.5;
    match case {
        0 => {
            rig.normal_load = 3000.;
            rig.camber = 0.05;
            assert!(rig.set_time_delay(0.1));
            assert!(rig.set_constant_longitudinal_slip(0.2, 1.));
            rig.set_slip_angle_function(Rc::new(|t: f64| sine(t, 0.1, 1., 0., 0.)[0]));
        }
        1 => {
            rig.gravity = 0.;
            assert!(rig.set_settling_time(0.05));
            rig.set_long_speed_function(Rc::new(|_: f64| 0.5));
            rig.set_ang_speed_function(Rc::new(|t: f64| sine(t, -2., 0.5, 0., 0.)[0]));
            drop = -0.3;
        }
        2 => rig.normal_load = 2000.,
        3 => assert!(rig.set_constant_longitudinal_slip(-0.5, 2.)),
        4 => {
            rig.normal_load = 10.;
            assert!(rig.set_time_delay(0.02));
            rig.set_long_speed_function(Rc::new(|_: f64| -0.4));
        }
        _ => unreachable!(),
    }
    (rig, drop)
}

fn motor(v: f64) -> Option<f64> {
    (v > -1e299).then_some(v)
}

#[test]
fn rig_logic_replays_the_compiled_rig() {
    let mut counts = [0usize; 3];
    let mut transitions = 0;
    let mut worst = [0f64; 3];
    for case in 0..5 {
        let init = &rows("I,", case)[0];
        let (mut rig, drop) = configure(case);
        assert_eq!(rig.mass(), 0.);
        let radius = init[13];
        let (assembly, wheel) = (init[17], init[18]);
        let m = rig.mechanism(wheel, assembly, radius);
        close(rig.gravity, init[2], 0., "gravity");
        close(
            m.chassis_mass,
            init[4],
            TOL * init[4].abs().max(1.),
            "chassis mass",
        );
        close(m.carrier_mass, init[5], 0., "carrier mass");
        close(m.carrier_mass, init[6], 0., "slip mass");
        close(m.inertia, init[7], TOL, "carrier inertia");
        let hub0 = Vec3::new(init[10], init[11], init[12]);
        close(
            (hub0 - m.wheel_pos).norm(),
            0.,
            1e-15,
            "hub at the wheel frame",
        );
        assert!(rig.initialize(mode(init[1]), drop, hub0, radius));
        assert!(!rig.initialize(mode(init[1]), drop, hub0, radius));
        close(rig.mass(), init[3], TOL, "total mass");
        close(m.total_mass, init[3], TOL, "mechanism total mass");
        let (h, off) = rig.terrain_location();
        close(h, init[8], TOL, "terrain height");
        close(off, init[9], 0., "terrain offset");
        close(rig.settling_time(), init[14], 0., "settling time");
        close(rig.time_delay(), init[15], 0., "time delay");
        close(rig.patch_center_x(), init[16], TOL, "patch center");
        counts[0] += 1;
        for f in rows("F,", case) {
            let (x, slip, base) = (f[1], [0.2, 0., 0., -0.5][case], [1., 0., 0., 2.][case]);
            close(test_rig_ramp(base, x), f[2], TOL, "ramp");
            close(
                test_rig_rot_speed(slip, base, radius, x),
                f[3],
                TOL,
                "rot speed",
            );
            counts[2] += 1;
        }
        let mut hub_z = hub0.z;
        for r in rows("S,", case) {
            let (t0, t) = (r[2], r[3]);
            let ev = rig.advance(t0, hub_z).unwrap();
            transitions += usize::from(ev.drop_done) + usize::from(ev.output_enabled);
            let at = format!("case {case} step {}", r[1]);
            assert_eq!(rig.output_enabled(), r[4] != 0., "{at} output");
            close(rig.time_delay(), r[5], TOL, &format!("{at} delay"));
            assert_eq!(
                !rig.drop_active() && rig.drop_motor_speed(t).is_some(),
                r[6] != 0.,
                "{at} drop"
            );
            let hub = HubState {
                pos: Vec3::new(r[7], r[8], r[9]),
                rot: Quat::new(r[10], r[11], r[12], r[13]),
                lin_vel: Vec3::new(r[14], r[15], r[16]),
                ang_vel_local: Vec3::new(r[17], r[18], r[19]),
            };
            hub_z = hub.pos.z;
            let out = RigOutputs {
                wheel_force: Vec3::new(r[48], r[49], r[50]),
                wheel_moment: Vec3::new(r[51], r[52], r[53]),
                lin_motor_force: motor(r[42]).map(|_| r[46]),
                rot_motor_load: motor(r[43]).map(|_| r[47]),
                carrier_x: r[36],
                carrier_speed: r[35],
                steering_actuator: None,
                hub_yaw: None,
                suspension_travel: None,
            };
            let ch = rig.output_channels(&hub, &out);
            assert_eq!(ch.len(), 21);
            for (k, (name, _, v)) in ch.iter().enumerate() {
                let tol = match *name {
                    "slip_angle" | "camber_angle" => ANGLE,
                    "steering_angle" => STEER,
                    _ => TOL * r[20 + k].abs().max(1.),
                };
                close(*v, r[20 + k], tol, &format!("{at} {name}"));
                let w = &mut worst[if *name == "steering_angle" {
                    2
                } else {
                    usize::from(tol < TOL)
                }];
                *w = w.max((v - r[20 + k]).abs());
            }
            assert_eq!(
                rig.patch_end_reached(hub.pos.x),
                r[41] != 0.,
                "{at} patch end"
            );
            let check = |got: Option<f64>, want: f64, what: &str| match (got, motor(want)) {
                (Some(g), Some(w)) => close(g, w, TOL, &format!("{at} {what}")),
                (g, w) => assert_eq!(g.is_some(), w.is_some(), "{at} {what}"),
            };
            check(rig.carrier_speed(t), r[42], "carrier motor");
            check(rig.wheel_speed(t), r[43], "wheel motor");
            check(Some(rig.slip_angle_motion(t)), r[44], "slip lock");
            check(rig.drop_motor_speed(t), r[45], "drop motor");
            counts[1] += 1;
        }
    }
    assert_eq!(counts, [5, 580, 10]);
    eprintln!(
        "largest channel error: {:e} (values), {:e} (angles), {:e} (steering)",
        worst[0], worst[1], worst[2]
    );
    // Case 0 ends its drop and starts measuring; case 4 too; case 1 never.
    assert_eq!(transitions, 4);
}

#[test]
fn documented_defaults_and_rejections() {
    let rig = WheelTestRig::new(false);
    assert_eq!(
        (rig.gravity, rig.normal_load, rig.step_size),
        (9.81, 1000., 1e-3)
    );
    assert_eq!(WheelTestRig::new(true).gravity, 9.8);
    let mut rig = WheelTestRig::new(false);
    assert!(!rig.set_time_delay(f64::NAN) && rig.time_delay() == 0.);
    assert!(!rig.set_settling_time(f64::INFINITY) && rig.settling_time() == 0.);
    assert!(!rig.set_constant_longitudinal_slip(f64::NAN, 1.));
    let bad = TerrainPatchSize {
        length: f64::NAN,
        width: 1.,
        depth: 0.,
    };
    assert!(!rig.set_terrain(WheelRigTerrain::Granular, bad) && rig.settling_time() == 0.);
    assert!(rig.advance(0., 0.).is_none());
    assert!(!rig.initialize(WheelRigMode::Test, 0.1, Vec3::ZERO, 0.));
    assert!(!rig.initialize(WheelRigMode::Test, f64::NAN, Vec3::ZERO, 0.5));
    assert!(rig.initialize(WheelRigMode::Test, 0.1, Vec3::ZERO, 0.5));
    assert!(rig.advance(f64::NAN, 0.).is_none() && rig.drop_active());
    // The drop ends strictly below the contact height, and measurements start
    // strictly after the delay, which the drop time increased: one call later.
    let mut rig = WheelTestRig::new(false);
    assert!(rig.initialize(WheelRigMode::Test, 0.1, Vec3::new(0., 0., 1.), 0.5));
    let (h, _) = rig.terrain_location();
    assert_eq!(h, 1. - 0.5 - 0.01);
    let touch = h + 0.5;
    let ev = rig.advance(0.25, touch).unwrap();
    assert!(!ev.drop_done && rig.drop_active());
    let ev = rig.advance(0.25, touch - 1e-12).unwrap();
    assert!(ev.drop_done && !ev.output_enabled && rig.time_delay() == 0.25);
    assert_eq!(rig.carrier_speed(0.3), None);
    let ev = rig.advance(0.25, touch).unwrap();
    assert!(!ev.output_enabled && !rig.output_enabled());
    let ev = rig.advance(0.250001, touch).unwrap();
    assert!(ev.output_enabled && !ev.drop_done && rig.output_enabled());
    // A granular patch settles for 0.5 s by default.
    let mut g = WheelTestRig::new(false);
    assert!(g.set_terrain(
        WheelRigTerrain::Granular,
        TerrainPatchSize {
            length: 4.,
            width: 1.,
            depth: 0.2
        }
    ));
    assert_eq!(g.settling_time(), 0.5);
    let params = chrono_rs::wheel::TerrainParamsGranular {
        radius: 0.25,
        ..Default::default()
    };
    assert_eq!(g.suggested_collision_settings(&params), (0.0125, [4, 1, 1]));
    assert_eq!(rig.suggested_collision_settings(&params), (0.01, [1, 1, 1]));
    assert!(!g.patch_end_reached(1e9));
    // CalculateTerrainForce shifts body torques to the point.
    let (f, m) = chrono_rs::wheel::terrain_force_about(
        &[
            (Vec3::X, Vec3::Z, Vec3::ZERO),
            (Vec3::ZERO, Vec3::Y, Vec3::X),
        ],
        Vec3::ZERO,
    );
    assert_eq!((f, m), (Vec3::new(0., 1., 1.), Vec3::new(1., -1., 0.)));
}

// The C++ rig creates the carrier and wheel motors in Initialize (TEST mode,
// with a function set), and at the end of the drop gives each motor a
// DelayedFun that holds the function and the delay of that time. Later
// settings change neither.
#[test]
fn motors_and_functions_are_fixed_by_initialize_and_the_drop() {
    let hub = Vec3::new(0., 0.3, 0.6);
    // A speed function set after Initialize adds no motor.
    let mut rig = WheelTestRig::new(false);
    assert!(rig.initialize(WheelRigMode::Test, 0.5, hub, 0.47));
    rig.set_long_speed_function(Rc::new(|_: f64| 1.));
    rig.set_ang_speed_function(Rc::new(|_: f64| 2.));
    assert!(!rig.carrier_actuated());
    let touch = hub.z - 0.011;
    assert!(rig.advance(0.1, touch).unwrap().drop_done);
    assert_eq!((rig.carrier_speed(1.), rig.wheel_speed(1.)), (None, None));
    // Functions and delay are those of the end of the drop.
    let mut rig = WheelTestRig::new(false);
    rig.set_long_speed_function(Rc::new(|t: f64| t));
    rig.set_ang_speed_function(Rc::new(|t: f64| 2. * t));
    rig.set_slip_angle_function(Rc::new(|t: f64| 3. * t));
    assert!(rig.set_time_delay(0.1));
    assert!(rig.initialize(WheelRigMode::Test, 0.5, hub, 0.47));
    assert!(rig.carrier_actuated());
    assert!(rig.advance(0.2, touch).unwrap().drop_done);
    assert_eq!(rig.time_delay(), 0.30000000000000004);
    let before = (
        rig.carrier_speed(1.),
        rig.wheel_speed(1.),
        rig.slip_angle_motion(1.),
    );
    assert_eq!(before, (Some(0.7), Some(1.4), 3. * 0.7));
    assert!(rig.set_time_delay(0.5));
    rig.set_long_speed_function(Rc::new(|_: f64| -9.));
    rig.set_ang_speed_function(Rc::new(|_: f64| -9.));
    rig.set_slip_angle_function(Rc::new(|_: f64| -9.));
    let after = (
        rig.carrier_speed(1.),
        rig.wheel_speed(1.),
        rig.slip_angle_motion(1.),
    );
    assert_eq!(after, before);
    assert_eq!(rig.time_delay(), 0.5);
}

// Branches that the five recorded scenarios do not separate.
#[test]
fn branches_outside_the_recorded_scenarios() {
    // Camber turns the wheel frame about -X: the hub Y axis of case 0 (camber
    // 0.05 rad) at its first step, before any slip angle. The compiled run
    // (default ChSystemSMC solver) has 6.5e-4 rad of joint violation there; a
    // camber of the wrong sign is 0.1 rad away.
    let (rig, _) = configure(0);
    let m = rig.mechanism(18.8, 56.4, 0.47);
    let r = &rows("S,", 0)[0];
    let hub_y = Quat::new(r[10], r[11], r[12], r[13]).rotate(Vec3::Y);
    close(
        (hub_y - m.wheel_rot.rotate(Vec3::Y)).norm(),
        0.,
        2e-3,
        "camber",
    );
    // A chassis mass above zero but not above the wheel mass discards the load.
    let mut rig = WheelTestRig::new(false);
    rig.normal_load = 25. * rig.gravity;
    let m = rig.mechanism(10., 10., 0.5);
    assert!(!m.load_applied && m.chassis_mass == 10.);
    // The patch ends one radius before its boundary: the patch of 1.6 m
    // starts two radii (0.5 m) behind the wheel, so its center is at -0.2 m.
    let mut rig = WheelTestRig::new(false);
    assert!(rig.set_terrain(
        WheelRigTerrain::Rigid,
        TerrainPatchSize {
            length: 1.6,
            width: 1.,
            depth: 0.
        }
    ));
    assert!(rig.initialize(WheelRigMode::Test, 0.1, Vec3::new(0., 0., 1.), 0.5));
    close(rig.patch_center_x(), -0.2, 1e-15, "patch center");
    assert!(rig.patch_end_reached(0.11) && rig.patch_end_reached(-0.51));
    assert!(!rig.patch_end_reached(0.09) && !rig.patch_end_reached(-0.49));
    // The longitudinal slip uses hub speeds above 1e-4 m/s.
    let touch = 1. - 0.01 - 1e-12;
    assert!(rig.advance(0.25, touch).unwrap().drop_done);
    assert!(rig.advance(0.3, touch).unwrap().output_enabled);
    let hub = |vx: f64| HubState {
        pos: Vec3::new(0., 0., touch),
        rot: Quat::IDENTITY,
        lin_vel: Vec3::new(vx, 0., 0.),
        ang_vel_local: Vec3::ZERO,
    };
    assert_eq!(rig.longitudinal_slip(&hub(5e-4)), -1.);
    assert_eq!(rig.longitudinal_slip(&hub(1e-4)), 0.);
}

#[test]
fn rig_visualization() {
    use chrono_rs::{
        color::Color, mbs_yaml::utils::VisualizationType as V, render::model::Shape,
        utils::VisualGeometry, wheel::WheelRigLayout as Layout,
    };
    let mut rig = WheelTestRig::new(false);
    let plain = rig.visualization(Layout::Wheel).unwrap();
    assert_eq!(plain.tire, V::Primitives);
    assert_eq!(plain.suspension, None);
    assert_eq!(plain.chassis, None);
    assert_eq!(plain.wheel, V::None);
    assert_eq!(
        plain.shapes.iter().map(|s| s.body).collect::<Vec<_>>(),
        [
            "rig_ground",
            "rig_carrier",
            "rig_carrier",
            "rig_chassis",
            "rig_slip"
        ]
    );
    let geometry = |i: usize| match plain.shapes[i].shape.geometry {
        VisualGeometry::Primitive(shape) => shape,
        _ => panic!(),
    };
    let thin = 0.1 * (1. / 3.);
    assert_eq!(geometry(0), Shape::Box(Vec3::new(100., thin, thin)));
    assert_eq!(
        geometry(1),
        Shape::Cylinder {
            radius: 0.05,
            height: 0.4
        }
    );
    assert!((plain.shapes[1].shape.frame.rotation.rotate(Vec3::Z) + Vec3::X).norm() < 1e-14);
    assert_eq!(geometry(2), Shape::Box(Vec3::new(thin, thin, 2.)));
    assert_eq!(plain.shapes[2].shape.frame.position, -Vec3::Z);
    assert!((plain.shapes[3].shape.frame.rotation.rotate(Vec3::Z) + Vec3::Z).norm() < 1e-14);
    assert_eq!(geometry(4), Shape::Box(Vec3::new(0.4, 0.1, 0.4)));
    assert_eq!(plain.shapes[4].shape.frame.position, Vec3::ZERO);
    for (i, (r, g, b, roughness)) in [
        (0.42, 0.40, 0.37, 0.55),
        (0.56, 0.45, 0.35, 0.45),
        (0.56, 0.45, 0.35, 0.45),
        (0.63, 0.53, 0.43, 0.45),
        (0.35, 0.32, 0.29, 0.6),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(
            plain.shapes[i].shape.material.unwrap().diffuse,
            Color::new(r, g, b)
        );
        assert_eq!(plain.shapes[i].roughness, roughness);
    }
    for kind in V::ALL {
        rig.set_visualization_type(kind);
        let suspended = rig.visualization(Layout::Suspension).unwrap();
        assert_eq!(suspended.shapes.len(), 5);
        assert_eq!(suspended.shapes[4].body, "rig_chassis");
        assert_eq!(suspended.shapes[4].shape.frame.position.z, -0.4);
        let steering = rig.visualization(Layout::Steerable).unwrap();
        assert_eq!(
            (
                steering.chassis,
                steering.suspension,
                steering.wheel,
                steering.tire
            ),
            (Some(kind), Some(kind), V::None, kind)
        );
        let rack = &steering.shapes[5];
        assert_eq!(rack.body, "rig_rack");
        assert_eq!(rack.shape.frame.position, Vec3::ZERO);
        assert!(matches!(
            rack.shape.geometry,
            VisualGeometry::Primitive(Shape::Cylinder {
                radius: 0.025,
                height: 0.4
            })
        ));
        assert_eq!(
            rack.shape.material.unwrap().diffuse,
            Color::new(0.35, 0.32, 0.29)
        );
        assert_eq!(rack.roughness, 0.6);
        assert!((rack.shape.frame.rotation.rotate(Vec3::Z) - Vec3::Y).norm() < 1e-14);
    }
    let mut compiled = WheelTestRig::new(true);
    compiled.set_visualization_type(V::Mesh);
    assert!(compiled.initialize(WheelRigMode::Suspend, 0., Vec3::ZERO, 0.5));
    compiled.set_visualization_type(V::None);
    let fixed = compiled.visualization(Layout::Steerable).unwrap();
    assert_eq!(fixed.tire, V::Mesh);
    assert_eq!(fixed.shapes[5].shape.frame.position, -0.4 * Vec3::Z);
}
