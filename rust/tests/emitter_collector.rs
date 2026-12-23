use chrono_rs::{
    math::{Frame, Quat, Vec3},
    particle::{
        event::Trigger,
        flow::{Flow, Rate},
        random::{Alignment, Position, Velocity},
        shape::{Family, Shape},
        Config, Emitter, FamilyMode, SourceMotion,
    },
    physics::{Body, Nsc},
};

fn emitter(mode: FamilyMode) -> Emitter {
    let config = Config {
        gravity: Vec3::ZERO,
        frame: Frame::IDENTITY,
        position: Position::Point,
        velocity: Velocity::Constant(Vec3::Z * -2.),
        angular_velocity: Velocity::Constant(Vec3::ZERO),
        alignment: Alignment::Fixed(Quat::IDENTITY),
        jitter: false,
        flow: Flow::chrono(Rate::Count(4.), Some(8), None).unwrap(),
        trigger: Some(Trigger::Rectangle {
            frame: Frame::new(Vec3::Z * 0.25, Quat::IDENTITY),
            width: 2.,
            height: 1.,
        }),
        remove: false,
        families: [1. / 32., 3. / 64.]
            .map(|r| Family {
                shape: Shape::Sphere(r),
                weight: 1.,
                density: 2048.,
                min_scale: 1.,
                max_scale: 1.,
            })
            .to_vec(),
        owner_velocity: Vec3::ZERO,
        owner_angular_velocity: Vec3::ZERO,
    };
    let mut e = Emitter::from_families(config, 19, mode).unwrap();
    // emitter-collector.sh suggests envelope 0 and margin 1/128 m to every new body.
    assert!(e.set_particle_collision(0., 1. / 128.));
    assert!(e.set_box_remover(
        Trigger::Box {
            frame: Frame::IDENTITY,
            lengths: Vec3::new(4., 2., 1.),
            outside: true
        },
        0.125
    ));
    let mut tray = Body::cuboid(64., Vec3::Z * (-0.125), Vec3::new(2., 1., 0.25)).unwrap();
    // emitter-collector.sh uses no envelope unless the case sets one.
    tray.collision_envelope = 0.;
    tray.velocity = Vec3::Z * 0.125;
    tray.mesh_box_margin = 1. / 128.;
    let law = Nsc {
        friction: 0.,
        restitution: 0.5,
        recovery: 1.,
        ..Default::default()
    };
    assert!(e.set_collector(tray, law));
    e
}

#[test]
fn collector_matches_chrono() {
    let mut rows = include_str!("emitter-collector.csv").lines();
    let x = [0.5, -0.5, 1.375, 0.25, -0.25, -1.375, 0.75, -0.75];
    for (case, mode) in [FamilyMode::Count, FamilyMode::Mass]
        .into_iter()
        .enumerate()
    {
        let mut e = emitter(mode);
        for step in 1..=160 {
            let owner = SourceMotion {
                frame: Frame::new(
                    Vec3::new(x[e.flow().count() as usize % 8], 0., 0.375),
                    Quat::IDENTITY,
                ),
                velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
                inherit_speed: true,
            };
            e.step_moving(1. / 64., owner).unwrap();
            let mut got = vec![
                case as f64,
                step as f64,
                e.flow().count() as f64,
                e.flow().mass(),
                e.events().count as f64,
                e.events().mass,
                e.removals().unwrap().count as f64,
            ];
            for s in e.family_stats() {
                got.extend([
                    s.emitted.count as f64,
                    s.emitted.mass,
                    s.active.count as f64,
                    s.active.mass,
                ]);
            }
            let (b, load) = e.collector().unwrap();
            for v in [
                b.position,
                b.velocity,
                b.angular_velocity,
                load.force,
                load.torque,
            ] {
                got.extend([v.x, v.y, v.z]);
            }
            assert_eq!(e.family_ids().len(), e.bodies().len());
            for (id, p) in e.family_ids().iter().zip(e.bodies()) {
                assert_eq!(*id, usize::from(p.mass() > 0.5));
            }
            let row = rows.next().unwrap();
            for (col, (value, expected)) in got.iter().zip(row.split(',')).enumerate() {
                let expected = expected.parse::<f64>().unwrap();
                assert!(
                    (value - expected).abs() <= 1e-12,
                    "case {case} step {step} column {col}: {value} vs {expected}"
                );
            }
            assert_eq!(row.split(',').count(), got.len());
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_collector_and_failed_step_are_atomic() {
    let mut e = emitter(FamilyMode::Count);
    let tray = e.collector().unwrap().0.clone();
    let mut fixed = tray.clone();
    fixed.fixed = true;
    assert!(!e.set_collector(fixed, Nsc::default()));
    assert!(!e.set_collector(
        tray.clone(),
        Nsc {
            friction: f64::NAN,
            ..Default::default()
        }
    ));
    let before = e.family_stats().to_vec();
    assert!(e.step(f64::MAX).is_none());
    assert_eq!(e.family_stats(), before);
    assert_eq!(e.collector().unwrap().0.position, tray.position);
    assert!(e.family_ids().is_empty());
    for (envelope, margin) in [(-1., 0.), (0., -1.), (f64::NAN, 0.), (0., f64::INFINITY)] {
        assert!(!e.set_particle_collision(envelope, margin));
    }
    e.step(1. / 64.).unwrap();
    assert!(!e.set_collector(tray, Nsc::default()));
    assert_eq!(e.family_ids(), [0]);
    // The rejected settings left the suggested ones of the generator.
    let particle = e.bodies().last().unwrap();
    assert_eq!(particle.collision_envelope, 0.);
    if particle.cuboid.is_some() {
        assert_eq!(particle.mesh_box_margin, 1. / 128.);
    }
    assert_eq!(e.time(), 1. / 64.);
}
