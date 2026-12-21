//! Compare ChShaft speed clamping, acceleration, sleeping and load edits
//! against src/tests/rust/shaft-motion.sh (EulerImplicitLinearized).
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    Error, Link, Shaft,
};

const DT: f64 = 1. / 64.;

#[test]
fn motion_controls_match_cpp_and_survive_restarts() {
    let mut t = Train {
        shafts: vec![
            Shaft {
                inertia: 2.,
                angle: 0.25,
                speed: 0.375,
                ..Shaft::default()
            },
            Shaft::default(),
        ],
        ..Train::default()
    };
    assert_eq!(&save_train(&t).unwrap()[8..12], b"SHFT");
    let m = t.track_shaft(0).unwrap();
    m.acceleration = -3.;
    m.limit_speed = true;
    m.max_speed = 0.45;
    m.sleep_time = 3. / 64.;
    m.sleep_min_speed = 0.125;
    let mut count = 0;
    for line in include_str!("shaft-motion.csv").lines() {
        count += 1;
        let n = count;
        match n {
            9 => t.shafts[0].inertia = 0.5,
            16 => {
                t.shafts[0].speed = -5.;
                assert!(t.clamp_speed(0));
            }
            18 => t.track_shaft(0).unwrap().limit_speed = false,
            21 | 60 => assert!(t.force_to_rest(0)),
            29 | 36 | 57 => t.track_shaft(0).unwrap().sleeping = false,
            30 => t.track_shaft(0).unwrap().sleeping_allowed = false,
            33 => t.track_shaft(0).unwrap().sleeping = true,
            38 => t.shafts[0].fixed = true,
            41 => t.shafts[0].fixed = false,
            43 => {
                t.shafts[0].angle = -0.75;
                t.shafts[0].inertia = 1.;
                let m = t.track_shaft(0).unwrap();
                m.limit_speed = true;
                m.max_speed = 0.25;
            }
            48 => {
                t.track_shaft(0).unwrap().sleeping_allowed = true;
                t.shafts[0].speed = 0.125;
            }
            49 => t.shafts[0].speed = 0.0625,
            _ => {}
        }
        t.shafts[0].torque = match n {
            1..=8 => 8.,
            9..=20 => -6.,
            21..=25 | 48..=55 => 0.,
            26..=47 => 2.,
            _ => -4.,
        };
        let old = t.shafts[0];
        let acceleration = t.motion[&0].acceleration;
        let time = f64::from(n) * DT;
        t.step(DT).unwrap();
        let result = if matches!(n,19..=32|48..=55) {
            f64::from(t.try_sleeping(0, time).unwrap())
        } else {
            -1.
        };
        let s = t.shafts[0];
        let m = t.motion[&0];
        let actual = [
            f64::from(n),
            time,
            s.torque,
            s.inertia,
            s.angle,
            s.speed,
            m.acceleration,
            f64::from(s.fixed),
            f64::from(m.sleeping_allowed),
            f64::from(m.sleeping),
            f64::from(t.shaft_active(0).unwrap()),
            result,
            old.speed,
            acceleration,
            old.angle,
        ];
        let expected: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(actual.as_slice(), expected, "step {n}");
        let bytes = save_train(&t).unwrap();
        assert_eq!(&bytes[8..12], b"SHFM");
        t = load(&bytes).unwrap();
        assert_eq!(save_train(&t).unwrap(), bytes);
    }
    assert_eq!(count, 64);
}

#[test]
fn coupled_sleep_and_failed_steps_preserve_stored_motion() {
    let mut train = Train {
        shafts: vec![
            Shaft {
                speed: 2.,
                torque: 5.,
                ..Shaft::default()
            },
            Shaft {
                torque: 1.,
                ..Shaft::default()
            },
        ],
        links: vec![Link::Gear {
            a: 0,
            b: 1,
            ratio: 1.,
        }],
        ..Train::default()
    };
    train.track_shaft(0).unwrap().sleeping = true;
    train.step(DT).unwrap();
    assert_eq!(train.shafts[0].speed, 2.);
    assert!(train.shafts[1].speed.abs() < 1e-10);
    train.track_shaft(0).unwrap().sleeping = false;
    let bytes = save_train(&train).unwrap();
    assert_eq!(train.try_sleeping(0, f64::NAN), None);
    assert!(!train.force_to_rest(2));
    assert!(train.step(0.).is_err());
    assert_eq!(save_train(&train).unwrap(), bytes);
    train.step(DT).unwrap();
    assert!(train.shafts[1].speed > 1.);
    train.track_shaft(0).unwrap().sleep_time = -1.;
    assert_eq!(train.step(DT), Err(Error::InvalidShaft(0)));
    assert!(save_train(&train).is_none());
}

#[test]
fn unrepresentable_acceleration_after_solve_leaves_coupled_world_unchanged() {
    use chrono_rs::{
        coupled::{Coupling, Couplings},
        math::Vec3,
        physics::{Body, System},
    };
    let mut train = Train {
        shafts: vec![
            Shaft {
                inertia: 0.125,
                torque: 1e308,
                ..Shaft::default()
            },
            Shaft::default(),
        ],
        ..Train::default()
    };
    train.track_shaft(0).unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut links = Couplings::default();
    links
        .add(
            Coupling::Rotation {
                shaft: 1,
                body: 0,
                axis: Vec3::X,
            },
            &world,
            &train,
        )
        .unwrap();
    let bytes = links.checkpoint(&world, &train).unwrap();
    // Delta speed is representable, dividing it by the step is not.
    assert_eq!(
        links.step(&mut world, &mut train, 1e-300),
        Err(Error::Overflow)
    );
    assert_eq!(links.checkpoint(&world, &train).unwrap(), bytes);
}
