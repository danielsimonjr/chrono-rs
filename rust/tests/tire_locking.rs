//! C++ ChBrakeSimple::Synchronize on a free carrier with a lock-revolute hub.
//! Two lock/release cycles cross three friction boundaries under TMeasy loads.
use chrono_rs::{
    brake::{brake_speed, brake_state, set_braking, SimpleBrakeSpec},
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    terrain::Terrain,
    wheel::{TMeasyTire, WheelSpec},
};
use std::f64::consts::FRAC_PI_2;

const RIM: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const TIRE: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
const BRAKE: &str = include_str!("../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json");
const DT: f64 = 0.001;

fn hub() -> (System, usize) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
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
    let frame = Frame::new(point, Quat::from_axis_angle(Vec3::X, FRAC_PI_2));
    world
        .joints
        .push(Joint::lock_revolute(spindle, carrier, frame, world.bodies()).unwrap());
    let brake = SimpleBrakeSpec::from_json(BRAKE)
        .unwrap()
        .install(&mut world, 0, true)
        .unwrap();
    (world, brake)
}

fn pedal(step: i32) -> f64 {
    match step {
        1..=30 | 221..=330 | 431..=500 => 0.,
        31..=49 => 0.12,
        50 => 0.99,
        51..=220 => 1.,
        331..=430 => 0.995,
        _ => 0.05,
    }
}

#[test]
fn braking_lock_release_and_sliding() {
    let (mut world, brake) = hub();
    let (carrier, spindle) = (0, 1);
    let mut terrain = Terrain::flat(0., 0.375).unwrap();
    for (x, len, mu) in [
        (0.75, 1., 0.875),
        (-0.0625, 0.625, 0.25),
        (-1.375, 2., 0.75),
    ] {
        terrain
            .add_patch(Frame::new(x * Vec3::X, Quat::IDENTITY), len, 3., mu)
            .unwrap();
    }
    *world.wheel_terrain_mut() = terrain;
    let rim = WheelSpec::from_json(RIM).unwrap();
    let wheel = world
        .add_tmeasy_wheel(spindle, rim, 0., TMeasyTire::from_json(TIRE).unwrap())
        .unwrap();
    let mut rows = include_str!("tire-locking.csv").lines();
    let mut peaks = [0_f64; 3];
    let mut mu = 0.75;
    let mut switches = Vec::new();
    for step in 1..=800 {
        let old = matches!(step, 51 | 221 | 331 | 431).then(|| world.checkpoint().unwrap());
        let command = pedal(step);
        assert!(set_braking(&mut world, brake, command));
        let b = brake_state(&world, brake).unwrap();
        assert_eq!(b.locked, command > 0.99);
        let state = world.wheel_state(wheel).unwrap();
        let k = world.tmeasy_kinematics(wheel).unwrap();
        let incoming = world
            .wheel_terrain()
            .sample(state.position.x, state.position.y)
            .unwrap()
            .friction;
        let crossed = mu != incoming;
        if crossed {
            switches.push(step);
            mu = incoming;
        }
        world.step(DT).unwrap();
        if let Some(saved) = old {
            let mut replay = System::from_checkpoint(&saved).unwrap();
            assert!(set_braking(&mut replay, brake, command));
            replay.step(DT).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
        }
        let speed = brake_speed(&world, brake).unwrap();
        if b.locked {
            assert!(speed < 1e-9, "step {step} slip {speed}");
        }
        if !crossed && step % 10 != 0 && !matches!(step, 1 | 31 | 51 | 221 | 331 | 431 | 501) {
            continue;
        }
        let mut data = vec![
            0.,
            f64::from(step),
            b.capacity,
            f64::from(k.in_contact),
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
        data.extend(world.tmeasy_bristles(wheel).unwrap());
        let s = world.body(spindle).unwrap();
        for v in [
            s.position,
            s.velocity,
            s.angular_velocity,
            world.body(carrier).unwrap().angular_velocity,
        ] {
            data.extend([v.x, v.y, v.z]);
        }
        // Subtract the incoming tire moment from the axial momentum change.
        // This includes both the sliding torque and any hub locking reaction.
        let omega = s.angular_velocity.dot(s.orientation.rotate(Vec3::Y));
        let net = s.inertia.y * (omega - state.omega) / DT
            - state.moment.dot(state.orientation.rotate(Vec3::Y));
        data.extend([b.modulation, f64::from(b.locked), mu, speed, net]);
        if matches!(step, 51 | 331) {
            assert!(net.abs() > 10. * b.capacity);
            assert!((net - world.drive_reaction(brake).unwrap()).abs() < 1e-5);
        }
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(data.len(), 36);
        assert_eq!(expected.len(), 36);
        for (i, (&a, &e)) in data.iter().zip(&expected).enumerate() {
            let err = (a - e).abs();
            let group = match i {
                11..=16 => 1, // Tire wrench.
                35 => 2,      // Net hub torque.
                _ => 0,
            };
            peaks[group] = peaks[group].max(err);
            assert!(
                err < [1e-9, 1e-6, 1e-6][group],
                "step {step} field {i}: {a} vs {e}"
            );
        }
    }
    assert_eq!(switches, [94, 230, 486]);
    assert!(rows.next().is_none());
    println!("Locking peak errors (state, wrench, hub torque) {peaks:?}");
}

#[test]
fn rejects_invalid_or_ambiguous_commands_without_moving_markers() {
    let (mut world, brake) = hub();
    assert_eq!(brake_speed(&world, 0), None);
    assert_eq!(brake_speed(&world, brake), Some(14.));
    assert_eq!(brake_speed(&world, usize::MAX), None);
    world.step(DT).unwrap();
    world.joints.push(world.joints[0]);
    let before = world.checkpoint().unwrap();
    assert!(!set_braking(&mut world, brake, f64::NAN));
    assert!(!set_braking(&mut world, brake, 1.));
    assert_eq!(before, world.checkpoint().unwrap());
}

#[test]
fn transition_captures_the_current_offset_and_full_marker_orientation() {
    let (mut world, brake) = hub();
    let point = Vec3::new(0.3, -0.125, 0.1);
    let axis = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    world.joints[0] = Joint::lock_revolute(1, 0, Frame::new(point, axis), world.bodies()).unwrap();
    // Move the wheel relative to the carrier after installing the hub.
    let wheel = world.body_mut(1).unwrap();
    wheel.position.x += 0.05;
    wheel.orientation = Quat::from_axis_angle(Vec3::Y, 1.3);
    wheel.angular_velocity = Vec3::new(3., -4., 0.);
    assert_eq!(brake_speed(&world, brake), Some(5.));
    let initial = world.joints[0];
    assert!(set_braking(&mut world, brake, 0.99));
    assert_eq!(initial, world.joints[0]);
    assert!(set_braking(&mut world, brake, 1.));
    let captured = world.joints[0];
    assert_ne!(initial, captured);
    let Joint::Anchored {
        local_a,
        local_b,
        rotation: chrono_rs::joints::Rotation::LockRevolute { marker_a, marker_b },
        ..
    } = captured
    else {
        panic!("expected lock revolute")
    };
    let a = world.body(1).unwrap();
    let b = world.body(0).unwrap();
    assert!((a.point_to_world(local_a) - b.point_to_world(local_b)).norm() < 1e-14);
    let expected = a.orientation * marker_a;
    let actual = b.orientation * marker_b;
    for direction in [Vec3::X, Vec3::Y, Vec3::Z] {
        assert!((expected.rotate(direction) - actual.rotate(direction)).norm() < 1e-14);
    }
    world.body_mut(1).unwrap().position.y += 0.1;
    assert!(set_braking(&mut world, brake, 0.995));
    assert_eq!(world.joints[0], captured);
    assert!(set_braking(&mut world, brake, 0.99));
    assert_ne!(world.joints[0], captured);
}
