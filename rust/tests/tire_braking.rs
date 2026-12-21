//! C++ ChTMeasyTire, ChLinkRevolute and ChLinkLockBrake on a free carrier.
//! Sample incoming tire motion, then compare loads, bristles and post-step dynamics.
use chrono_rs::{
    brake::{set_braking, SimpleBrakeSpec},
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, System},
    terrain::{DiscMethod, Terrain},
    wheel::{TMeasyTire, WheelSpec},
};

const RIM: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const TIRE: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
const BRAKE: &str = include_str!("../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json");

#[test]
fn sliding_braking_liftoff_and_landing() {
    let mut rows = include_str!("tire-braking.csv").lines();
    let mut peaks = [0_f64; 3];
    let cases = [
        (DiscMethod::Single, [187, 588, 738]),
        (DiscMethod::FourPoints, [189, 601, 753]),
        (DiscMethod::Envelope, [182, 614, 763]),
    ];
    for (kind, (method, transitions)) in cases.into_iter().enumerate() {
        let mut world = System::new(-9.81 * Vec3::Z);
        world.joint_solver = Solver::BarzilaiBorwein;
        *world.wheel_terrain_mut() = Terrain::flat(0., 0.75).unwrap();
        world
            .wheel_terrain_mut()
            .add_heightfield(
                Vec3::ZERO,
                1.,
                2.,
                3,
                vec![0., 0.125, 0.125, 0., 0.125, 0.125],
                0.375,
            )
            .unwrap();
        let point = Vec3::new(-0.82, 0., 0.455);
        let mut carrier = Body::new(325., point).unwrap();
        carrier.inertia = Vec3::new(200., 200., 200.);
        let mut spindle = Body::new(10., point).unwrap();
        spindle.inertia = Vec3::new(1.5, 1.5, 1.5);
        carrier.velocity = Vec3::new(4.75, 0.2, 0.);
        spindle.velocity = carrier.velocity;
        spindle.angular_velocity = 14. * Vec3::Y;
        let carrier = world.add_body(carrier);
        let spindle = world.add_body(spindle);
        let rim = WheelSpec::from_json(RIM).unwrap();
        let wheel = world
            .add_tmeasy_wheel(spindle, rim, 0., TMeasyTire::from_json(TIRE).unwrap())
            .unwrap();
        assert!(world.set_wheel_disc_method(wheel, method));
        // ChLinkRevolute(spindle, carrier) keeps the free axis on body 2.
        // Joint::revolute uses body A's axis to build its transverse rows.
        world
            .joints
            .push(Joint::revolute(carrier, spindle, point, -Vec3::Y, world.bodies()).unwrap());
        let brake = SimpleBrakeSpec::from_json(BRAKE)
            .unwrap()
            .install(&mut world, 0, false)
            .unwrap();
        let mut unloaded = 0;
        let mut changes = Vec::new();
        let mut touching = true;
        for step in 1..=800 {
            let braking = (51..=220).contains(&step);
            assert!(set_braking(
                &mut world,
                brake,
                if braking { 0.1 } else { 0. }
            ));
            let before = world.tmeasy_bristles(wheel).unwrap();
            let state = world.wheel_state(wheel).unwrap();
            let k = world.tmeasy_kinematics(wheel).unwrap();
            assert_eq!(world.tmeasy_bristles(wheel), Some(before));
            if touching != k.in_contact {
                changes.push(step);
                touching = k.in_contact;
            }
            let restart = matches!(step, 100 | 250 | 610).then(|| world.checkpoint().unwrap());
            world.step(0.001).unwrap();
            if let Some(snapshot) = restart {
                let mut copy = System::from_checkpoint(&snapshot).unwrap();
                assert_eq!(copy.tmeasy_kinematics(wheel), Some(k));
                copy.step(0.001).unwrap();
                assert_eq!(copy.checkpoint().unwrap(), world.checkpoint().unwrap());
            }
            let bristles = world.tmeasy_bristles(wheel).unwrap();
            if !touching {
                assert_eq!(bristles, [0.; 2]);
                assert_eq!(k.effective_radius, 0.4699);
                assert_eq!(k.omega, 0.);
            } else if state.depth == 0. {
                // Negative damped force suppresses the load without losing tread memory.
                assert!(k.depth > 0.);
                assert_eq!(state.force, Vec3::ZERO);
                assert_eq!(bristles, before);
                unloaded += 1;
            }
            if step % 10 != 0 && !matches!(step, 1 | 51 | 221) && !transitions.contains(&step) {
                continue;
            }
            let expected: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(expected.len(), 31);
            let mut data = vec![
                kind as f64,
                f64::from(step),
                world.drive_reaction(brake).unwrap().abs(),
                f64::from(touching),
                k.depth,
                k.effective_radius,
                k.omega,
                k.internal_slip,
                k.internal_angle,
                k.slip_angle,
                k.camber,
            ];
            for v in [state.force, state.moment] {
                data.extend([v.x, v.y, v.z]);
            }
            data.extend(bristles);
            let s = world.body(spindle).unwrap();
            for v in [
                s.position,
                s.velocity,
                s.angular_velocity,
                world.body(carrier).unwrap().angular_velocity,
            ] {
                data.extend([v.x, v.y, v.z]);
            }
            assert_eq!(data.len(), expected.len());
            for (i, (&a, &b)) in data.iter().zip(&expected).enumerate() {
                let group = match i {
                    11..=16 => 1,
                    17.. => 2,
                    _ => 0,
                };
                let err = (a - b).abs();
                peaks[group] = peaks[group].max(err);
                assert!(
                    err < [1e-9, 2e-6, 1e-9][group],
                    "{kind} step {step} column {i}: {a} vs {b}"
                );
            }
        }
        assert_eq!(changes, transitions);
        assert!(unloaded > 0);
        let bare = world.add_wheel(spindle, rim, 0., None).unwrap();
        assert_eq!(world.tmeasy_kinematics(bare), None);
        assert_eq!(world.tmeasy_kinematics(usize::MAX), None);
    }
    assert!(rows.next().is_none());
    println!("TMeasy peak errors for kinematics, wrench and dynamics {peaks:?}");
}

#[test]
fn low_speed_slip_uses_wheel_transport_until_the_tire_lifts() {
    let mut world = System::new(Vec3::ZERO);
    let tire = TMeasyTire::from_json(TIRE).unwrap();
    let depth = 0.03;
    let mut spindle = Body::new(10., (tire.radius - depth) * Vec3::Z).unwrap();
    spindle.velocity = Vec3::new(0.0001, -0.002, 0.);
    let id = world.add_body(spindle);
    let rim = WheelSpec::from_json(RIM).unwrap();
    let wheel = world.add_tmeasy_wheel(id, rim, 0., tire).unwrap();
    let stopped = world.tmeasy_kinematics(wheel).unwrap();
    assert!(stopped.in_contact);
    assert_eq!(stopped.slip_angle, 0.);
    assert!((stopped.internal_slip + 0.01).abs() < 1e-14);
    assert!((stopped.internal_angle + 0.2_f64.atan()).abs() < 1e-14);
    let body = world.body_mut(id).unwrap();
    body.velocity.x = -1.;
    body.angular_velocity = -3. * Vec3::Y;
    let reverse = world.tmeasy_kinematics(wheel).unwrap();
    let r = tire.radius - depth / 3.;
    assert!((reverse.internal_slip - (1. - 3. * r) / (3. * r + 0.01)).abs() < 1e-14);
    assert!((reverse.slip_angle + 0.002_f64.atan()).abs() < 1e-14);
    world.body_mut(id).unwrap().position = Vec3::Z;
    let clear = world.tmeasy_kinematics(wheel).unwrap();
    assert!(!clear.in_contact);
    assert_eq!(clear.internal_slip, 0.);
    assert_eq!(clear.effective_radius, tire.radius);
    assert_eq!(world.wheel_state(wheel).unwrap().omega, -3.);
}
