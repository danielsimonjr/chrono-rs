//! Simultaneous wheel locking in a coupled HMMWV powertrain and driveline.
use chrono_rs::{
    brake::{set_braking, SimpleBrakeSpec},
    coupled::{Coupling, Couplings},
    driveline::ShaftDriveline,
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, System},
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, Shaft},
};

const DT: f64 = 0.002;
const AXLES: [usize; 4] = [0, 1, 2, 3];
const ENGINE: &str = include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.json");
const AUTO: &str =
    include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json");
const BRAKE: &str = include_str!("../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json");

fn speed(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "speed {a} vs {b}");
}
fn torque(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-4, "torque {a} vs {b}");
}

fn exercise(solver: Solver, lock_differentials: bool) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = solver;
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let mut train = Train {
        shafts: vec![
            Shaft {
                inertia: 2.,
                angle: 0.,
                speed: 0.,
                torque: 0.,
                fixed: false
            };
            4
        ],
        ..Train::default()
    };
    let mut links = Couplings::default();
    let line = ShaftDriveline::hmmwv(&world, &mut train, &mut links, 0, &AXLES).unwrap();
    let p = ShaftPowertrainSpec::from_json(ENGINE, AUTO)
        .unwrap()
        .install(&world, &mut train, &mut links, 0, line.drive)
        .unwrap();
    let spec = SimpleBrakeSpec::from_json(BRAKE).unwrap();
    let wheels = AXLES.map(|shaft| {
        let center = Vec3::new(
            if shaft < 2 { 1. } else { -1. },
            if shaft % 2 == 0 { 1. } else { -1. },
            0.,
        );
        let mut spindle = Body::new(1., center).unwrap();
        spindle.inertia = Vec3::new(1., 1., 1.);
        let body = world.add_body(spindle);
        let hub = world.joints.len();
        world
            .joints
            .push(Joint::revolute(0, body, center, Vec3::Y, world.bodies()).unwrap());
        let coupling = links
            .add(
                Coupling::Rotation {
                    shaft,
                    body,
                    axis: -Vec3::Y,
                },
                &world,
                &train,
            )
            .unwrap();
        let brake = spec.install(&mut world, hub, true).unwrap();
        (body, coupling, brake)
    });
    assert!(p.set_controls(&mut train, 0.7, None, 0.));
    for _ in 0..100 {
        links.step(&mut world, &mut train, DT).unwrap();
    }
    let running = train.shafts[0].speed;
    assert!(running < -1e-7);
    speed(running, -0.2 * train.shafts[line.drive].speed);
    for (i, (body, coupling, brake)) in wheels.into_iter().enumerate() {
        speed(train.shafts[i].speed, running);
        speed(world.body(body).unwrap().angular_velocity.y, -running);
        assert!(links.reactions[coupling] > 0.);
        torque(links.reactions[coupling], links.reactions[wheels[0].1]);
        torque(world.drive_reaction(brake).unwrap(), 0.);
        assert!(set_braking(&mut world, brake, 1.));
    }
    if lock_differentials {
        for id in line.locks {
            let chrono_rs::shaft::Link::Clutch { modulation, .. } = &mut train.links[id] else {
                panic!()
            };
            *modulation = 1.;
        }
    }
    for step in 0..5 {
        let converter = &train.converters[p.converter.unwrap()];
        let turbine = converter.evaluate(&train.shafts).unwrap().torques[1];
        links.step(&mut world, &mut train, DT).unwrap();
        speed(train.shafts[line.drive].speed, 0.);
        speed(train.shafts[p.input].speed, 0.);
        assert!(train.shafts[p.motor].speed > 0.);
        let braking = world.drive_reaction(wheels[0].2).unwrap();
        assert!(braking < 0.);
        if step > 0 {
            // After stopping, four equal brake reactions balance turbine
            // torque amplified by first gear and the bevel gears.
            torque(braking, -turbine / (4. * 0.2 * 0.2));
        }
        for (i, (body, coupling, brake)) in wheels.into_iter().enumerate() {
            speed(train.shafts[i].speed, 0.);
            speed(world.body(body).unwrap().angular_velocity.y, 0.);
            torque(world.drive_reaction(brake).unwrap(), braking);
            // Unit spindle inertia. Only the stopping step changes spin.
            torque(
                links.reactions[coupling] + braking,
                if step == 0 { running / DT } else { 0. },
            );
        }
    }
    for (_, _, brake) in wheels {
        assert!(set_braking(&mut world, brake, 0.));
    }
    links.step(&mut world, &mut train, DT).unwrap();
    let released = train.shafts[0].speed;
    assert!(released < -1e-7);
    for (i, (body, coupling, brake)) in wheels.into_iter().enumerate() {
        speed(train.shafts[i].speed, released);
        speed(world.body(body).unwrap().angular_velocity.y, -released);
        torque(world.drive_reaction(brake).unwrap(), 0.);
        torque(links.reactions[coupling], -released / DT);
    }
}

#[test]
fn four_wheel_lock_and_release_psor() {
    exercise(Solver::Psor, false);
}

#[test]
fn four_wheel_lock_and_release_barzilai_borwein() {
    exercise(Solver::BarzilaiBorwein, false);
}

#[test]
fn locking_wheels_and_differentials_together() {
    exercise(Solver::Psor, true);
    exercise(Solver::BarzilaiBorwein, true);
}
