//! ArchiveOut and ArchiveIn of the shaft items and of their couplings to bodies. The port serializes a whole train with
//! `save_train` and `load` (ChShaft, ChShaftsGear, ChShaftsPlanetary, ChShaftsClutch, ChShaftsFreewheel, ChShaftsMotorPosition,
//! ChShaftsMotorSpeed, ChShaftsMotorLoad, ChShaftsAppliedTorque, ChShaftsTorsionSpring, ChShaftsTorsionSpringDamper, ChShaftsElasticGear,
//! ChShaftsThermalEngine and ChShaftsTorqueConverter), and a train coupled to bodies with `Couplings::checkpoint` and `Couplings::restore`
//! (ChShaftBodyRotation, ChShaftBodyTranslation, ChShaftsGearbox and ChShaftsGearboxAngled). A restored copy must equal the
//! original and then step bit for bit with it; a truncated or altered record is rejected.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    math::Vec3,
    physics::{Body, System},
    shaft::{
        checkpoint::{load, save_train, Train},
        converter::Converter,
        engine::Engine,
        ElasticGear, Link, MotorFunction, MotorMode, Shaft,
    },
};

const DT: f64 = 1e-3;

fn rotor(inertia: f64, speed: f64) -> Shaft {
    Shaft {
        inertia,
        speed,
        ..Shaft::default()
    }
}

/// One link of every kind, on twelve shafts that start apart in speed and angle.
fn train() -> Train {
    let mut t = Train::default();
    for i in 0..12 {
        let mut s = rotor(0.5 + 0.1 * i as f64, 0.3 * i as f64 - 1.);
        s.angle = 0.05 * i as f64;
        t.shafts.push(s);
    }
    t.shafts[11].fixed = true;
    let s = t.shafts.clone();
    t.links.push(Link::Gear {
        a: 0,
        b: 1,
        ratio: -2.,
    });
    t.add_phased_gear(1, 2, 0.5).unwrap();
    t.add_phased_planetary([2, 3, 4], [1., -0.4, -0.6]).unwrap();
    let clutch = t.add_controlled_clutch(4, 5).unwrap();
    assert!(t.set_clutch_torque_limit(clutch, 3.));
    t.links
        .push(Link::freewheel(5, 6, true, std::f64::consts::TAU / 24., 0.01, &s).unwrap());
    let law = MotorFunction::Ramp {
        intercept: 0.2,
        slope: 1.5,
    };
    for (a, mode) in [
        (6, MotorMode::Position),
        (7, MotorMode::Speed),
        (8, MotorMode::Torque),
    ] {
        t.add_driven_motor(a, 11, mode, law).unwrap();
    }
    t.links
        .push(Link::motor(9, 11, MotorMode::Torque, 0.7, None, &s).unwrap());
    t.links
        .push(Link::torsion_load(8, 9, 40., 0.3, &s).unwrap());
    // ChShaftsTorsionSpringDamper and ChShaftsElasticGear, the two shaft loads of ChShaftsLoads.
    t.links
        .push(Link::torsion(2, 7, 25., 0.2, 0.1, &s).unwrap());
    let teeth = ElasticGear {
        stiffness: 2e4,
        damping: 5.,
        radius_a: 0.05,
        ratio: -1.5,
        rest: 0.02,
        compiled_quirks: false,
    };
    t.links.push(Link::elastic_gear(3, 7, teeth, &s).unwrap());
    // The compiled variants have records of their own.
    let compiled = ElasticGear {
        compiled_quirks: true,
        ..teeth
    };
    t.links
        .push(Link::elastic_gear(4, 8, compiled, &s).unwrap());
    t.links
        .push(Link::freewheel_compiled(6, 5, false, 0.3, 0.02, &s).unwrap());
    let mut engine = Engine::new([10, 11]);
    assert!(engine.set_torque_curve(vec![[-10., 2.], [0., 6.], [10., 4.]]));
    assert!(engine.set_throttle(0.6));
    t.engines.push(engine);
    let mut converter = Converter::new([9, 10, 11]);
    assert!(converter.set_capacity_curve(vec![[0., 4.], [1., 8.]]));
    t.converters.push(converter);
    t
}

/// #922. Like the C++ Setup control, establish the extremum before moving the shaft.
/// A retreat across the last tooth must still trigger recovery after a restart.
#[test]
fn restart_keeps_the_freewheel_record_and_recovery() {
    for forward in [true, false] {
        let sign = if forward { 1. } else { -1. };
        for add in [Link::freewheel, Link::freewheel_compiled] {
            for (record, angle, tooth, gap) in [
                (2.375, 2.375, 2., 0.),
                (2.375, 2.125, 2., 0.),
                (2.375, 1.875, 2., -0.125),
                (0., -0.125, 0., -0.125),
            ] {
                let mut t = Train::default();
                t.shafts.extend([rotor(1., 0.); 2]);
                t.shafts[0].angle = sign * record;
                t.links.push(add(0, 1, forward, 1., 0., &t.shafts).unwrap());
                t.shafts[0].angle = sign * angle;
                let mut copy = load(&save_train(&t).unwrap()).unwrap();
                for train in [&mut t, &mut copy] {
                    let q = train.links[0].freewheel_query(&train.shafts).unwrap();
                    assert_eq!(q.max_reached, sign * record);
                    assert_eq!(q.teeth_vane, sign * tooth);
                    assert_eq!(q.violation, sign * gap);
                    train.step(DT).unwrap();
                    let speed = if gap < 0. { sign * 0.6 } else { 0. };
                    let a = train.shafts[0];
                    let b = train.shafts[1];
                    assert!((a.speed - b.speed - speed).abs() < 1e-10);
                    assert!((a.angle - b.angle - (sign * angle + DT * speed)).abs() < 1e-10);
                }
                assert_eq!(save_train(&copy).unwrap(), save_train(&t).unwrap());
            }
        }
    }
}

#[test]
fn every_shaft_item_survives_save_train_and_load() {
    let mut t = train();
    for _ in 0..40 {
        t.step(DT).unwrap();
    }
    let bytes = save_train(&t).unwrap();
    let mut copy = load(&bytes).unwrap();
    assert_eq!(format!("{copy:?}"), format!("{t:?}"));
    for _ in 0..60 {
        t.step(DT).unwrap();
        copy.step(DT).unwrap();
    }
    assert_eq!(save_train(&copy).unwrap(), save_train(&t).unwrap());
    // The ratchet record, the clutch history and the motor clocks moved on, so a restart from the old record differs.
    assert_ne!(save_train(&t).unwrap(), bytes);
    for cut in [0, 4, bytes.len() / 2, bytes.len() - 1] {
        assert!(load(&bytes[..cut]).is_none(), "truncated at {cut}");
    }
    let mut longer = bytes.clone();
    longer.push(0);
    assert!(load(&longer).is_none());
}

#[test]
fn shafts_coupled_to_bodies_survive_checkpoint_and_restore() {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut housing = Body::new(3., Vec3::new(0., 0., 1.)).unwrap();
    housing.angular_velocity = Vec3::new(0.2, -0.1, 0.4);
    world.add_body(housing);
    let mut slider = Body::new(1., Vec3::new(1., 0., 1.)).unwrap();
    slider.velocity = Vec3::new(0.3, 0., 0.);
    world.add_body(slider);
    let mut t = Train::default();
    t.shafts.extend([
        rotor(0.4, 1.),
        rotor(0.6, -2.),
        rotor(0.5, 0.5),
        rotor(0.2, 0.),
    ]);
    let mut links = Couplings::default();
    let couplings = [
        Coupling::Rotation {
            shaft: 0,
            body: 0,
            axis: Vec3::Z,
        },
        Coupling::Translation {
            shaft: 3,
            body: 1,
            axis: Vec3::X,
            point: Vec3::ZERO,
        },
        Coupling::Gearbox {
            a: 0,
            b: 1,
            body: 0,
            ratio: -3.,
            axis: Vec3::X,
            output_axis: None,
        },
        Coupling::Gearbox {
            a: 1,
            b: 2,
            body: 0,
            ratio: 2.,
            axis: Vec3::X,
            output_axis: Some(Vec3::Y),
        },
    ];
    for c in couplings {
        links.add(c, &world, &t).unwrap();
    }
    for _ in 0..30 {
        links.step(&mut world, &mut t, DT).unwrap();
    }
    let bytes = links.checkpoint(&world, &t).unwrap();
    let (mut copy, mut copy_world, mut copy_train) = Couplings::restore(&bytes).unwrap();
    assert_eq!(copy, links);
    for _ in 0..30 {
        links.step(&mut world, &mut t, DT).unwrap();
        copy.step(&mut copy_world, &mut copy_train, DT).unwrap();
    }
    assert_eq!(
        copy.checkpoint(&copy_world, &copy_train),
        links.checkpoint(&world, &t)
    );
    assert!(Couplings::restore(&bytes[..bytes.len() - 1]).is_none());
}
