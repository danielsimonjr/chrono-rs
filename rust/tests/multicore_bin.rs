// Compare the original ChSystemMulticoreNSC simulated by multicore-bin.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    multicore_contact::{
        sliding::{Ball, Sliding, Wall},
        spheres::{FixedBox, Partner, Settings, Sphere},
    },
};
const DT: f64 = 0.001;
const BELT: Vec3 = Vec3::new(0.5, 0.125, 0.0625);
fn ball(position: Vec3) -> Ball {
    Ball {
        sphere: Sphere {
            position,
            velocity: Vec3::ZERO,
            mass: 1.,
            radius: 0.15,
        },
        angular_velocity: Vec3::ZERO,
    }
}
fn scene(moving: bool) -> (Vec<Ball>, Vec<Wall>) {
    let angle = if moving {
        0.
    } else {
        std::f64::consts::PI / 20.
    };
    let orientation = Quat::from_axis_angle(Vec3::Y, angle);
    let wall = |center: Vec3, half: Vec3| Wall {
        shape: FixedBox {
            center: orientation.rotate(center),
            half,
        },
        orientation,
        velocity: if moving { BELT } else { Vec3::ZERO },
    };
    let walls = vec![
        wall(Vec3::new(0., 0., -0.1), Vec3::new(2., 2., 0.1)),
        wall(Vec3::new(-2.1, 0., 0.5), Vec3::new(0.1, 2., 0.5)),
        wall(Vec3::new(2.1, 0., 0.5), Vec3::new(0.1, 2., 0.5)),
        wall(Vec3::new(0., -2.1, 0.5), Vec3::new(2., 0.1, 0.5)),
        wall(Vec3::new(0., 2.1, 0.5), Vec3::new(2., 0.1, 0.5)),
    ];
    let mut balls = Vec::new();
    if moving {
        balls.push(ball(0.15 * Vec3::Z));
        balls[0].angular_velocity = 0.5 * Vec3::Y;
        balls.push(ball(0.45 * Vec3::Z));
        balls[1].sphere.mass = 1.5;
        balls.push(ball(Vec3::new(1.85, 0., 0.15)));
        balls[2].sphere.velocity = 0.75 * Vec3::X;
    } else {
        for i in -2..=2 {
            for j in -2..=2 {
                balls.push(ball(Vec3::new(0.4 * f64::from(i), 0.4 * f64::from(j), 1.)));
            }
        }
    }
    (balls, walls)
}

fn csv_vec(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

#[test]
fn chrono_multicore_tilted_bin_and_prescribed_translation() {
    let mut csv = include_str!("multicore-bin.csv").lines();
    let solver = Sliding::default();
    for moving in [false, true] {
        let (mut balls, mut walls) = scene(moving);
        let (mut parallel, mut split) = (balls.clone(), walls.clone());
        let mut peaks = [0_f64; 5];
        for step in 1..=if moving { 128 } else { 512 } {
            let before = balls.clone();
            let result = solver.step(&mut balls, &mut walls, DT, 1).unwrap();
            assert_eq!(
                result,
                solver.step(&mut parallel, &mut split, DT, 8).unwrap()
            );
            assert_eq!(balls, parallel);
            assert_eq!(walls, split);
            assert!(result.residual.is_finite());
            assert_eq!(result.iterations == [0, 0], result.hits.is_empty());
            if moving {
                let expected = Vec3::new(0., 0., -0.1) + (step as f64 * DT) * BELT;
                assert!((walls[0].shape.center - expected).norm() < 1e-14);
            }
            let mut force = Vec3::ZERO;
            let mut torque = Vec3::ZERO;
            let center = if moving {
                BELT * ((step - 1) as f64 * DT)
            } else {
                Vec3::ZERO
            };
            let mut p = vec![Vec3::ZERO; balls.len()];
            let mut spin = vec![Vec3::ZERO; balls.len()];
            for h in &result.hits {
                let c = h.contact;
                let s = before[c.sphere].sphere;
                assert!(c.impulse >= 0.);
                let tangent = h.impulse - c.impulse * c.normal;
                assert!(tangent.norm() <= f64::from(0.4_f32) * c.impulse + 1e-13);
                p[c.sphere] += h.impulse;
                spin[c.sphere] -= s.radius * c.normal.cross(h.impulse);
                match c.partner {
                    Partner::Sphere(j) => {
                        p[j] -= h.impulse;
                        spin[j] -= before[j].sphere.radius * c.normal.cross(h.impulse);
                    }
                    Partner::Box(_) => {
                        let arm = s.position - (s.radius + c.gap) * c.normal - center;
                        force -= h.impulse / DT;
                        torque -= arm.cross(h.impulse) / DT;
                    }
                }
            }
            for (i, b) in balls.iter().enumerate() {
                let s = before[i].sphere;
                let dv = b.sphere.velocity - s.velocity - DT * solver.settings.gravity;
                let dw = b.angular_velocity - before[i].angular_velocity;
                assert!((dv * s.mass - p[i]).norm() < 1e-13);
                assert!((dw * (0.4 * s.mass * s.radius * s.radius) - spin[i]).norm() < 1e-13);
            }
            if !moving && step < 376 && step != 1 && step % 64 != 0 {
                continue;
            }
            let values = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(values.len(), 36);
            assert!(values.iter().all(|v| v.is_finite()));
            assert_eq!(
                values[..3],
                [
                    u8::from(moving) as f64,
                    step as f64,
                    result.hits.len() as f64
                ]
            );
            peaks[0] = peaks[0].max((force - csv_vec(&values, 3)).norm_inf());
            peaks[1] = peaks[1].max((torque - csv_vec(&values, 6)).norm_inf());
            for (probe, i) in [0, balls.len() / 2, balls.len() - 1]
                .into_iter()
                .enumerate()
            {
                let b = balls[i];
                for (k, v) in [b.sphere.position, b.sphere.velocity, b.angular_velocity]
                    .into_iter()
                    .enumerate()
                {
                    let diff = (v - csv_vec(&values, 9 + 9 * probe + 3 * k)).norm_inf();
                    peaks[k + 2] = peaks[k + 2].max(diff);
                }
            }
        }
        // C++ accumulates sparse products in a rotated body basis.
        // Dot-product rounding can select different best APGD iterates.
        // The C++ stop threshold is 1e-6 m/s at dt=1e-3 s.
        let limits = if moving {
            [1e-6, 1e-6, 1e-10, 1e-9, 1e-8]
        } else {
            [1e-3, 1e-3, 1e-9, 2e-7, 2e-7]
        };
        assert!(
            peaks.into_iter().zip(limits).all(|(p, t)| p < t),
            "moving={moving}, peak errors {peaks:?}"
        );
    }
    assert_eq!(csv.next(), None);
}

#[test]
fn two_spheres_along_y_hit_the_orthogonalization_fallback() {
    let solver = Sliding {
        normal_iterations: 0,
        settings: Settings {
            gravity: Vec3::ZERO,
            ..Settings::default()
        },
        tolerance: 1e-7,
        ..Sliding::default()
    };
    let mut balls = [ball(Vec3::ZERO), ball(0.3 * Vec3::Y)];
    balls[1].sphere.velocity = Vec3::X * 0.7 - Vec3::Y;
    let result = solver.step(&mut balls, &mut [], DT, 4).unwrap();
    assert_eq!(result.hits.len(), 1);
    let h = result.hits[0];
    // Equal mass pair at zero gap. Normal mobility 2, tangent mobility
    // 2*(1 + 5/2) = 7. Sticking impulse is inside the friction cone.
    assert!((h.impulse - Vec3::new(-0.1, 0.5, 0.)).norm() < 1e-8);
    assert_eq!(result.iterations[0], 0);
    assert!(result.iterations[1] > 0);
    assert!(result.residual < 2e-8);
}

#[test]
fn failure_does_not_advance_balls_or_boxes() {
    let (mut balls, mut walls) = scene(true);
    let initial = (balls.clone(), walls.clone());
    for bad in [
        Sliding {
            friction: -1.,
            ..Default::default()
        },
        Sliding {
            tolerance: f64::NAN,
            ..Default::default()
        },
        Sliding {
            normal_iterations: 1025,
            ..Default::default()
        },
    ] {
        assert!(bad.step(&mut balls, &mut walls, DT, 1).is_none());
    }
    assert!(Sliding::default()
        .step(&mut balls, &mut walls, DT, 9)
        .is_none());
    assert!(Sliding::default()
        .step(&mut balls, &mut walls, f64::MAX, 1)
        .is_none());
    walls[0].orientation = Quat::new(0., 0., 0., 0.);
    assert!(Sliding::default()
        .step(&mut balls, &mut walls, DT, 1)
        .is_none());
    walls[0] = initial.1[0];
    assert_eq!((balls, walls), initial);
}

#[test]
fn one_iteration_exposes_the_apgd_line_search_and_residual() {
    // Inverse mass 3. Backtracking doubles L from 1 to 2 to 4,
    // so the first trial accepted is 2/4, leaving 0.5 m/s closing.
    let mut b = ball(0.125 * Vec3::Z);
    b.sphere.radius = 0.125;
    b.sphere.mass = 1. / 3.;
    b.sphere.velocity = -2. * Vec3::Z;
    let mut floor = Wall {
        shape: FixedBox {
            center: -0.5 * Vec3::Z,
            half: Vec3::new(1., 1., 0.5),
        },
        orientation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
    };
    let solver = Sliding {
        settings: Settings {
            gravity: Vec3::ZERO,
            iterations: 1,
            ..Settings::default()
        },
        normal_iterations: 0,
        friction: 0.,
        ..Sliding::default()
    };
    let result = solver
        .step(
            core::slice::from_mut(&mut b),
            core::slice::from_mut(&mut floor),
            DT,
            1,
        )
        .unwrap();
    assert_eq!(result.iterations, [0, 1]);
    assert_eq!(result.hits[0].impulse, 0.5 * Vec3::Z);
    assert_eq!(b.sphere.velocity, -0.5 * Vec3::Z);
    assert!((result.residual - 0.5).abs() < 1e-14);
}
