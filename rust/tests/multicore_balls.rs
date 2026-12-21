use chrono_rs::{
    math::Vec3,
    multicore_contact::spheres::{FixedBox, Partner, Settings, Sphere},
};

fn ball(position: Vec3) -> Sphere {
    Sphere {
        position,
        velocity: Vec3::ZERO,
        mass: 1.,
        radius: 0.15,
    }
}

fn scene(stacked: bool) -> Vec<Sphere> {
    let mut balls = Vec::new();
    for x in -2..=2 {
        for y in -2..=2 {
            balls.push(ball(Vec3::new(0.4 * f64::from(x), 0.4 * f64::from(y), 1.)));
        }
    }
    if stacked {
        balls.truncate(8);
        for i in 0..8 {
            balls.push(Sphere {
                mass: 2.,
                ..ball(balls[i].position + Vec3::Z * 0.31)
            });
        }
        balls.push(Sphere {
            velocity: Vec3::X,
            ..ball(Vec3::new(1.5, 0., 0.5))
        });
    }
    balls
}

fn walls() -> [FixedBox; 5] {
    [
        FixedBox {
            center: Vec3::new(0., 0., -0.1),
            half: Vec3::new(2., 2., 0.1),
        },
        FixedBox {
            center: Vec3::new(-2.1, 0., 0.5),
            half: Vec3::new(0.1, 2., 0.5),
        },
        FixedBox {
            center: Vec3::new(2.1, 0., 0.5),
            half: Vec3::new(0.1, 2., 0.5),
        },
        FixedBox {
            center: Vec3::new(0., -2.1, 0.5),
            half: Vec3::new(2., 0.1, 0.5),
        },
        FixedBox {
            center: Vec3::new(0., 2.1, 0.5),
            half: Vec3::new(2., 0.1, 0.5),
        },
    ]
}

#[test]
fn falling_grid_and_coupled_columns() {
    let settings = Settings::default();
    let mut rows = include_str!("multicore-balls.csv").lines();
    for scene_id in 0..2 {
        let mut balls = scene(scene_id == 1);
        let mut parallel = balls.clone();
        for step in 1..=384 {
            let expected: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let hits = settings.step(&mut balls, &walls(), 0.002, 1).unwrap();
            assert_eq!(
                hits,
                settings.step(&mut parallel, &walls(), 0.002, 8).unwrap()
            );
            assert_eq!(balls, parallel);
            assert_eq!(expected.len(), 22);
            assert_eq!(
                expected[..3],
                [f64::from(scene_id), f64::from(step), hits.len() as f64]
            );
            let total: f64 = hits.iter().map(|h| h.impulse).sum();
            assert!(
                (expected[3] - total).abs() < 1e-10,
                "step {step} impulse {total} vs {}",
                expected[3]
            );
            for (&id, pv) in [0, 8, balls.len() - 1]
                .iter()
                .zip(expected[4..].as_chunks::<6>().0)
            {
                let p = balls[id].position;
                let v = balls[id].velocity;
                for (a, b) in [p.x, p.y, p.z, v.x, v.y, v.z].iter().zip(pv) {
                    assert!(
                        (a - b).abs() < 1e-11,
                        "scene {scene_id} step {step} id {id}: {a} vs {b}"
                    );
                }
            }
        }
        for (i, b) in balls.iter().enumerate() {
            let z = if scene_id == 1 && (8..16).contains(&i) {
                0.45
            } else {
                0.15
            };
            assert!((b.position.z - z).abs() < 5e-6 && b.velocity.norm_squared() < 1e-12);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn oblique_impulse_strict_cutoff_and_failure_atomicity() {
    let settings = Settings {
        gravity: Vec3::ZERO,
        envelope: 0.,
        iterations: 192,
        ..Settings::default()
    };
    let mut balls = [
        Sphere {
            radius: 2.,
            velocity: Vec3::new(-3., -4., 0.),
            ..ball(Vec3::new(3., 4., 0.))
        },
        Sphere {
            radius: 3.,
            mass: 2.,
            ..ball(Vec3::ZERO)
        },
    ];
    let initial = balls;
    assert!(settings.step(&mut balls, &[], 0.1, 8).unwrap().is_empty());
    let hits = settings.step(&mut balls, &[], 0.1, 8).unwrap();
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].partner, Partner::Sphere(0));
    assert_eq!(hits[0].sphere, 1);
    assert!((hits[0].impulse - 10. / 1.5).abs() < 1e-12);
    assert!(
        (balls[0].velocity + balls[1].velocity * 2. - initial[0].velocity).norm_squared() < 1e-24
    );
    let before = balls;
    assert!(settings.step(&mut balls, &[], 0.1, 0).is_none());
    assert!(settings.step(&mut balls, &[], f64::MAX, 1).is_none());
    assert_eq!(balls, before);
    let mut dense = vec![ball(Vec3::ZERO); 800];
    let before = dense.clone();
    assert!(settings.step(&mut dense, &[], 0.1, 8).is_none());
    assert_eq!(dense, before);
}
