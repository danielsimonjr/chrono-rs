//! HMMWV front suspension in a steering and differential shaft-load sweep.
use chrono_rs::{
    axle::ReducedSpec,
    coupled::Couplings,
    joints::{Joint, Mode, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state, RackSpec},
    wheel::WheelSpec,
};

const DT: f64 = 0.0005;
const RACK: &str = include_str!("../../data/vehicle/hmmwv/steering/HMMWV_RackPinion.json");
const FRONT: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json");
const RIM: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");

#[test]
fn rack_travel_wheels_and_suspension_loads() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let mut base = Body::new(1200., Vec3::ZERO).unwrap();
    base.fixed = true;
    let chassis = world.add_body(base);
    let mount = Frame::new(Vec3::new(-0.25, 0., 0.054), Quat::IDENTITY);
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(&mut world, chassis, mount)
        .unwrap();
    // The generator joins each spindle with a ChLinkRevolute (vehicle-steering.sh:383), not the
    // ChLinkLockRevolute of ChDoubleWishboneReduced.
    let axle = ReducedSpec::from_json(FRONT)
        .unwrap()
        .install_with_hubs(
            &mut world,
            &mut train,
            &mut couplings,
            chassis,
            Vec3::ZERO,
            [0.; 2],
            Some(rack.link),
            false,
        )
        .unwrap();
    let rim = WheelSpec::from_json(RIM).unwrap();
    let wheels = axle
        .spindles
        .map(|s| world.add_wheel(s, rim, 0., None).unwrap());
    let mut rows = include_str!("vehicle-steering.csv").lines();
    let ties = axle.rods.map(|rods| rods[4]);
    assert!(world.distance_reaction(ties[0]).is_none());
    for step in 1..=320 {
        let u = (std::f64::consts::TAU * f64::from(step) / 320.).sin();
        let input = 0.08 * u * u * u;
        assert!(set_steering(&mut world, rack.actuator, input));
        let torques = if step <= 160 {
            [-30., -50.]
        } else {
            [10., 20.]
        };
        for (id, torque) in axle.shafts.into_iter().zip(torques) {
            train.shafts[id].torque = torque;
        }
        let old = axle.shafts.map(|id| train.shafts[id].speed);
        couplings.step(&mut world, &mut train, DT).unwrap();
        for (i, id) in axle.shafts.into_iter().enumerate() {
            let shaft = &train.shafts[id];
            let momentum_rate = shaft.inertia * (shaft.speed - old[i]) / DT;
            assert!(
                (momentum_rate - torques[i] - couplings.reactions[axle.couplings[i]]).abs() < 1e-9
            );
        }
        if step != 1 && step % 8 != 0 {
            continue;
        }
        let rack_y = steering_state(&world, rack.actuator).unwrap().displacement;
        let mut values = vec![f64::from(step), world.time(), input, rack_y];
        for (i, wheel) in wheels.into_iter().enumerate() {
            let state = world.wheel_state(wheel).unwrap();
            let p = state.position;
            let axis = state.orientation.rotate(Vec3::Y);
            let shock = world.spring_state(axle.shocks[i]).unwrap();
            let tie = world.distance_reaction(ties[i]).unwrap();
            let speed = train.shafts[axle.shafts[i]].speed;
            let reaction = couplings.reactions[axle.couplings[i]];
            // ChShaftBodyRotation reports the multiplier; its shaft row
            // coefficient is -1, so Rust's physical shaft torque is the negative.
            values.extend([
                p.x,
                p.y,
                p.z,
                (-axis.x).atan2(axis.y),
                shock.length,
                shock.force,
                tie,
                speed,
                -reaction,
            ]);
        }
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), values.len());
        for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
            let tolerance = match i {
                0..=2 => 1e-14,
                9 | 18 => 1e-4,  // shock force
                10 | 19 => 1e-3, // tie rod force
                12 | 21 => 1e-7, // shaft torque
                _ => 1e-9,
            };
            assert!(
                (actual - expected).abs() < tolerance,
                "step {step}, field {i}: {actual} vs {expected}"
            );
        }
        if step == 160 {
            let saved = couplings.checkpoint(&world, &train).unwrap();
            (couplings, world, train) = Couplings::restore(&saved).unwrap();
            assert!(world.distance_reaction(ties[0]).is_none());
        }
    }
    assert!(world.distance_reaction(rack.guide).is_none());
    assert!(rows.next().is_none());
}

#[test]
fn rod_and_limit_tension_signs_and_slack() {
    for (mode, x, load, expected) in [
        (Mode::Rod, 1., -4., -4.),
        (Mode::MinDistance, 1., -4., -4.),
        (Mode::MaxDistance, 1., 4., 4.),
        (Mode::MaxDistance, 0., 4., 0.),
    ] {
        let mut world = System::new(Vec3::ZERO);
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        world.add_body(base);
        world.add_body(Body::new(1., x * Vec3::X).unwrap());
        world.joints.push(Joint::Distance {
            a: 0,
            b: 1,
            length: 1.,
            mode,
        });
        world.body_mut(1).unwrap().apply_force(load * Vec3::X);
        world.step(DT).unwrap();
        assert!((world.distance_reaction(0).unwrap() - expected).abs() < 1e-10);
    }
}
