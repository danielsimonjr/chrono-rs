//! GCC/libstdc++ ChParticleEmitter with jitter, a moving rectangular outlet,
//! random direction and alignment, and three constant-size creators.
use chrono_rs::{
    distribution::Random,
    math::{Frame, Quat, Vec3},
    particle::{
        flow::{Flow, Rate},
        random::{Alignment, Position, Velocity},
        shape::{Family, Shape},
        Config, Emitter, FamilyMode, SourceMotion,
    },
};

const DT: f64 = 1. / 32.;

fn config(mass: bool) -> Config {
    let sphere = Family {
        shape: Shape::Sphere(1. / 64.),
        weight: 1.,
        density: 32768.,
        min_scale: 1.,
        max_scale: 1.,
    };
    let cube = Family {
        shape: Shape::Box(Vec3::new(1., 1., 1.) / 32.),
        ..sphere
    };
    Config {
        gravity: Vec3::ZERO,
        frame: Frame::IDENTITY,
        position: Position::Rectangle {
            width: 16.,
            height: 8.,
        },
        velocity: Velocity::Isotropic { min: 2., max: 2. },
        angular_velocity: Velocity::Constant(Vec3::new(0.25, 0.375, -0.125)),
        alignment: Alignment::Uniform,
        jitter: true,
        flow: Flow::chrono(
            if mass {
                Rate::Mass(12.)
            } else {
                Rate::Count(32.)
            },
            Some(32),
            None,
        )
        .unwrap(),
        trigger: None,
        remove: false,
        families: vec![
            sphere,
            Family {
                density: 8192.,
                weight: 2.,
                ..cube
            },
            cube,
        ],
        owner_velocity: Vec3::ZERO,
        owner_angular_velocity: Vec3::ZERO,
    }
}

fn owner(t: f64, inherit_speed: bool) -> SourceMotion {
    SourceMotion {
        frame: Frame::new(
            Vec3::new(4. * t, t * t, 0.625),
            Quat::from_axis_angle(Vec3::Z, t),
        ),
        velocity: Vec3::new(4., 2. * t, 0.),
        angular_velocity: Vec3::Z,
        inherit_speed,
    }
}

#[test]
fn mixed_births_match_chrono_including_both_jitter_terms() {
    let mut rows = include_str!("mixed-emitter.csv").lines();
    for case in 0..4 {
        let seed = if case < 2 { 19 } else { 314159 };
        let mass = case % 2 != 0;
        let mode = if mass {
            FamilyMode::Mass
        } else {
            FamilyMode::Count
        };
        let mut emitter = Emitter::from_families(config(mass), seed, mode).unwrap();
        let mut stream = Random::new(seed);
        let mut counts = [0; 3];
        for step in 1..=32 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            let motion = owner(emitter.time(), case < 2);
            let first = emitter.bodies().len();
            emitter.step_moving(DT, motion).unwrap();
            assert_eq!(
                row[..4],
                [
                    f64::from(case),
                    f64::from(seed),
                    f64::from(step),
                    f64::from(emitter.flow().count())
                ]
            );
            assert!((row[4] - emitter.flow().mass()).abs() < 1e-13);
            let births = &emitter.bodies()[first..];
            assert_eq!(row.len(), 5 + 17 * births.len());
            for (body, expected) in births.iter().zip(row[5..].as_chunks::<17>().0) {
                let v = |i: usize| Vec3::new(expected[i], expected[i + 1], expected[i + 2]);
                let family = if body.radius > 0. {
                    0
                } else if body.mass() == 0.25 {
                    1
                } else {
                    2
                };
                counts[family] += 1;
                assert!((body.mass() - expected[3]).abs() < 1e-14);
                // Two rectangle, four quaternion, one family, three direction
                // and two independent jitter draws, even on exact mix ties.
                let draw: [f64; 12] = std::array::from_fn(|_| stream.get());
                let arm = motion.frame.rotation.rotate(Vec3::new(
                    16. * draw[1] - 8.,
                    8. * draw[0] - 4.,
                    0.,
                ));
                assert!((motion.frame.position + arm - v(0)).norm() < 1e-13);
                let source_speed = motion.velocity + motion.angular_velocity.cross(arm);
                let jitter = (body.velocity * draw[10] - source_speed * draw[11]) * DT;
                // Gravity-free translation preserves the birth velocity.
                let birth = body.position - body.velocity * DT;
                assert!((birth - v(0) - jitter).norm() < 1e-13);
                assert!((birth - v(4)).norm() < 1e-13);
                assert!((body.velocity - v(7)).norm() < 1e-13);
                assert!((body.angular_velocity - v(10)).norm() < 1e-13);
                assert!((body.orientation.w - expected[13]).abs() < 1e-13);
                assert!((body.orientation.vector() - v(14)).norm() < 1e-13);
            }
        }
        assert_eq!(counts, if mass { [6, 23, 3] } else { [8, 16, 8] });
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_targets_and_failed_birth_preserve_stream_and_mix() {
    for weight in [0., -1., f64::NAN] {
        let mut c = config(true);
        c.families[2].weight = weight;
        assert!(Emitter::from_families(c, 1, FamilyMode::Count).is_none());
    }
    let mut e = Emitter::from_families(config(false), 19, FamilyMode::Mass).unwrap();
    e.step_moving(DT, owner(0., true)).unwrap();
    let mut control = e.clone();
    let mut invalid = owner(DT, true);
    invalid.angular_velocity.z = f64::MAX;
    assert!(e.step_moving(DT, invalid).is_none());
    assert_eq!(e.time(), DT);
    for _ in 0..8 {
        let motion = owner(control.time(), true);
        e.step_moving(DT, motion).unwrap();
        control.step_moving(DT, motion).unwrap();
        assert_eq!(e.flow().count(), control.flow().count());
        assert_eq!(e.flow().mass(), control.flow().mass());
        let a = e.bodies().last().unwrap();
        let b = control.bodies().last().unwrap();
        assert_eq!(a.mass(), b.mass());
        assert_eq!(a.position, b.position);
        assert_eq!(a.orientation, b.orientation);
    }
}

fn detector() -> Config {
    use chrono_rs::particle::event::Trigger;
    let mut c = config(false);
    let rotation = Quat::from_axis_angle(Vec3::X, -std::f64::consts::FRAC_PI_2);
    c.gravity = Vec3::new(0., -9.8, 0.);
    c.frame = Frame::new(0.75 * Vec3::Y, rotation);
    c.position = Position::Rectangle {
        width: 8.,
        height: 4.,
    };
    c.velocity = Velocity::Constant(Vec3::new(0.5, 0., -4.));
    c.angular_velocity = Velocity::Constant(Vec3::new(0.25, 0.125, 0.375));
    c.flow = Flow::chrono(Rate::Count(32.), Some(48), None).unwrap();
    c.trigger = Some(Trigger::Rectangle {
        frame: Frame::new(Vec3::ZERO, rotation),
        width: 5.,
        height: 2.,
    });
    c
}

#[test]
fn remove_before_observing_crossings_and_flush_new_particles_last() {
    use chrono_rs::particle::event::Trigger;
    let mut rows = include_str!("emitter-detector.csv").lines();
    for (case, margin) in [0.5, 0.1].into_iter().enumerate() {
        let mut emitter = Emitter::from_families(detector(), 19, FamilyMode::Count).unwrap();
        let outside = Trigger::Box {
            frame: Frame::IDENTITY,
            lengths: Vec3::new(6., 2., 3.),
            outside: true,
        };
        assert_eq!(emitter.removals(), None);
        assert!(!emitter.set_box_remover(outside, 0.));
        assert!(!emitter.set_box_remover(outside, f64::INFINITY));
        assert!(!emitter.set_box_remover(detector().trigger.unwrap(), margin));
        assert!(emitter.set_box_remover(outside, margin));
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            // Step 9 stages both a removal and a crossing before a failed birth.
            if step == 9 {
                let before = (emitter.events(), emitter.removals());
                let mut motion = owner(0., true);
                motion.angular_velocity.z = f64::MAX;
                assert!(emitter.step_moving(DT, motion).is_none());
                assert_eq!(before, (emitter.events(), emitter.removals()));
                assert_eq!(emitter.time(), 8. * DT);
                assert!(!emitter.set_box_remover(outside, margin));
            }
            emitter.step(DT).unwrap();
            let removed = emitter.removals().unwrap();
            let events = emitter.events();
            assert_eq!(row[..2], [case as f64, f64::from(step)]);
            assert_eq!(f64::from(emitter.flow().count()), row[2]);
            assert!((emitter.flow().mass() - row[3]).abs() < 1e-13);
            assert_eq!(f64::from(events.count), row[4]);
            assert!((events.mass - row[5]).abs() < 1e-13);
            assert_eq!(f64::from(removed.count), row[6]);
            assert!((removed.mass - row[7]).abs() < 1e-13);
            let survivors = emitter.bodies();
            assert_eq!(survivors.len() as f64, row[8]);
            assert_eq!(row.len(), 9 + 4 * survivors.len());
            for (b, r) in survivors.iter().zip(row[9..].as_chunks::<4>().0) {
                assert!((b.mass() - r[0]).abs() < 1e-14);
                assert!((b.position - Vec3::new(r[1], r[2], r[3])).norm() < 1e-13);
            }
        }
        assert_eq!(emitter.events().count, [14, 2][case]);
        assert_eq!(emitter.removals().unwrap().count, 48);
        assert!(emitter.bodies().is_empty());
    }
    assert!(rows.next().is_none());
}

#[test]
fn removed_slots_are_reusable_without_replenishing_the_reservoir() {
    use chrono_rs::particle::{event::Trigger, MAX_ACTIVE};
    let mut c = detector();
    let limit = MAX_ACTIVE as u32 + 2;
    c.flow = Flow::new(Rate::Count(32.), Some(limit), None).unwrap();
    let mut emitter = Emitter::from_families(c, 71, FamilyMode::Mass).unwrap();
    assert!(emitter.set_box_remover(
        Trigger::Box {
            frame: Frame::IDENTITY,
            lengths: Vec3::new(16., 16., 16.),
            outside: false,
        },
        1.
    ));
    for _ in 0..limit {
        emitter.step(DT).unwrap();
        assert_eq!(emitter.bodies().len(), 1);
    }
    emitter.step(DT).unwrap();
    assert!(emitter.bodies().is_empty());
    assert_eq!(emitter.flow().count(), limit);
    assert_eq!(emitter.removals().unwrap().count, limit);
    assert_eq!(emitter.events().count, 0);
}

#[test]
fn removal_precedes_a_simultaneous_crossing_and_margin_edges_are_open() {
    use chrono_rs::particle::event::Trigger;
    for (remove, margin, expected) in [(true, 0.5, 0), (false, 0.5, 1), (false, 0.25, 0)] {
        let mut c = detector();
        c.gravity = Vec3::ZERO;
        c.frame = Frame::new(0.75 * Vec3::Z, Quat::IDENTITY);
        c.position = Position::Point;
        c.jitter = false;
        c.velocity = Velocity::Constant(-4. * Vec3::Z);
        c.flow = Flow::new(Rate::Count(8.), Some(1), None).unwrap();
        c.trigger = Some(Trigger::Rectangle {
            frame: Frame::IDENTITY,
            width: 1.,
            height: 1.,
        });
        let mut e = Emitter::new(c, 42).unwrap();
        assert!(e.set_box_remover(
            Trigger::Box {
                frame: Frame::new(
                    if remove { -0.25 * Vec3::Z } else { Vec3::X },
                    Quat::IDENTITY
                ),
                lengths: Vec3::new(0.25, 0.25, 0.25),
                outside: false,
            },
            margin
        ));
        // Birth at 0.75; first observation at 0.25, then -0.25.
        for _ in 0..2 {
            e.step(0.125).unwrap();
            assert_eq!(e.events().count, 0);
        }
        e.step(0.125).unwrap();
        assert_eq!(e.events().count, expected);
        assert_eq!(e.removals().unwrap().count, u32::from(remove));
    }
}
