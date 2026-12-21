// src/tests/rust/multicore-inertia.sh, actual ChSystemMulticoreNSC.
use chrono_rs::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
    multicore_contact::{
        sliding::{Ball, DynamicBox, Resistance, Sliding},
        spheres::{FixedBox, Partner, Settings, Sphere},
    },
};
const DT: f64 = 1. / 256.;
fn solver() -> Sliding {
    Sliding {
        normal_iterations: 4,
        friction: 0.45,
        settings: Settings {
            gravity: -10. * Vec3::Z,
            iterations: 8,
            ..Settings::default()
        },
        ..Sliding::default()
    }
}
fn scene(id: usize) -> (Vec<Ball>, DynamicBox, Option<Resistance>) {
    let q = Quat::new(9., 1., 2., -3.).normalized();
    let body = DynamicBox {
        shape: FixedBox {
            center: Vec3::new(0.125, -0.125, 0.25),
            half: Vec3::new(1.25, 1., 0.125),
        },
        orientation: q,
        velocity: Vec3::new(0.125, -0.125, 0.25),
        angular_velocity: Vec3::new(0.75, -0.375, 0.625),
        mass: 3.,
        inertia: Vec3::new(1.25, 1.5, 1.875),
        inertia_xy: Vec3::new(0.09375, -0.125, 0.0625),
    };
    let positions = [
        Vec3::new(-0.5, 0.25, if id == 0 { 3. } else { 0.625 }),
        Vec3::new(0.5, 0.25, 0.625),
        Vec3::new(0.25, -0.25, -0.625),
    ];
    let velocities = [
        Vec3::new(0.25, 0.125, -1.),
        Vec3::new(-0.25, 0., -0.75),
        Vec3::new(0., 0.125, 1.),
    ];
    let balls = (0..if id == 2 { 3 } else { 1 })
        .map(|j| Ball {
            sphere: Sphere {
                position: body.shape.center + q.rotate(positions[j]),
                velocity: body.velocity + q.rotate(velocities[j]),
                radius: 0.5,
                mass: 1. + 0.5 * j as f64,
            },
            angular_velocity: Vec3::new(0.5, 1., if j == 0 { 0.75 } else { -1. }),
        })
        .collect();
    let resistance = (id == 2).then_some(Resistance {
        rolling: 1. / 32.,
        spinning: 1. / 64.,
        iterations: 12,
    });
    (balls, body, resistance)
}

#[test]
fn full_tensor_gyro_and_coupled_glancing_impacts_match_chrono() {
    let solver = solver();
    let mut csv = include_str!("multicore-inertia.csv").lines();
    for id in 0..3 {
        let (mut balls, mut body, resistance) = scene(id);
        let (mut split, mut parallel) = (balls.clone(), body);
        let mut count = 0;
        let mut peaks = [0_f64; 3];
        for step in 1..=48 {
            let pre = balls.clone();
            let old = body;
            let result = solver
                .step_dynamic(&mut balls, &mut body, resistance, DT, 1)
                .unwrap();
            let more = solver
                .step_dynamic(&mut split, &mut parallel, resistance, DT, 8)
                .unwrap();
            assert_eq!(result, more);
            assert_eq!(balls, split);
            assert_eq!(body, parallel);
            let row = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert!(row.iter().all(|v| v.is_finite()));
            assert_eq!(row[..3], [id as f64, step as f64, result.hits.len() as f64]);
            let first = 22 + 9 * balls.len();
            assert_eq!(row.len(), first + 12 * result.hits.len());
            let vector = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            let mut dp = Vec3::ZERO;
            let mut dh = Vec3::ZERO;
            // Chrono bins contacts spatially; the native sweep uses
            // sphere index order. Each pair contributes at most one row.
            let mut expected = row[first..].as_chunks::<12>().0.to_vec();
            for h in result.hits {
                count += 1;
                let c = h.contact;
                let other = match c.partner {
                    Partner::Sphere(k) => k as f64,
                    Partner::Box(k) => -1. - k as f64,
                };
                let index = expected
                    .iter()
                    .position(|r| r[0] == c.sphere as f64 && r[1] == other)
                    .unwrap();
                let target = expected.swap_remove(index);
                peaks[0] = peaks[0].max((c.gap - target[2]).abs());
                for (i, v) in [c.normal, h.impulse, h.angular_impulse]
                    .into_iter()
                    .enumerate()
                {
                    let k = 3 + i * 3;
                    let diff = v - Vec3::new(target[k], target[k + 1], target[k + 2]);
                    peaks[0] = peaks[0].max(diff.norm_inf());
                }
                if let Partner::Box(_) = c.partner {
                    let point = pre[c.sphere].sphere.position - (0.5 + c.gap) * c.normal;
                    dp -= h.impulse;
                    dh -= (point - old.shape.center).cross(h.impulse) + h.angular_impulse;
                }
            }
            assert!(expected.is_empty());
            let inertia = Matrix33::symmetric(old.inertia, old.inertia_xy);
            let local = old.orientation.conjugate();
            let w = local.rotate(old.angular_velocity);
            let dw = local.rotate(body.angular_velocity) - w;
            let gyro = w.cross(inertia * w);
            assert!((inertia * dw + DT * gyro - local.rotate(dh)).norm() < 1e-13);
            let dv = body.velocity - old.velocity - DT * solver.settings.gravity;
            assert!((dv * old.mass - dp).norm() < 1e-13);
            let mut total = old.mass * dv;
            for (ball, previous) in balls.iter().zip(&pre) {
                total += ball.sphere.mass
                    * (ball.sphere.velocity
                        - previous.sphere.velocity
                        - DT * solver.settings.gravity);
            }
            assert!(total.norm() < 1e-13);
            peaks[1] = peaks[1]
                .max((dp / DT - vector(3)).norm_inf())
                .max((dh / DT - vector(6)).norm_inf());
            let q = body.orientation;
            peaks[2] = peaks[2].max((q.w - row[12]).abs());
            let mut check =
                |v: Vec3, offset: usize| peaks[2] = peaks[2].max((v - vector(offset)).norm_inf());
            check(body.shape.center, 9);
            check(q.vector(), 13);
            check(body.velocity, 16);
            check(body.angular_velocity, 19);
            for (i, b) in balls.iter().enumerate() {
                check(b.sphere.position, 22 + i * 9);
                check(b.sphere.velocity, 25 + i * 9);
                check(b.angular_velocity, 28 + i * 9);
            }
        }
        println!("scene={id} peaks {peaks:?}");
        assert_eq!(count, [0, 48, 186][id]);
        assert!(
            peaks[0] < 1e-10 && peaks[1] < 1e-8 && peaks[2] < 1e-10,
            "scene {id}, {peaks:?}"
        );
    }
    assert_eq!(csv.next(), None);
}

#[test]
fn scaled_gyro_has_the_same_free_motion_without_determinant_overflow() {
    let (balls, body, _) = scene(0);
    let trial = |scale: f64| {
        let mut b = body;
        b.inertia *= scale;
        b.inertia_xy *= scale;
        let contacts = solver()
            .step_dynamic(&mut balls.clone(), &mut b, None, DT, 1)
            .unwrap();
        assert!(contacts.hits.is_empty());
        b.angular_velocity
    };
    let expected = trial(1.);
    assert!((expected - body.angular_velocity).norm() > 1e-4);
    for scale in [1e150, 1e-150] {
        assert!((expected - trial(scale)).norm() < 1e-14);
    }
}

#[test]
fn invalid_inertia_and_failed_step_leave_the_coupled_scene_intact() {
    let (mut balls, body, resistance) = scene(2);
    let initial = balls.clone();
    for mut b in [
        DynamicBox { mass: 0., ..body },
        DynamicBox {
            inertia: Vec3::new(1., 1., 0.),
            ..body
        },
        DynamicBox {
            inertia: Vec3::splat(1.),
            inertia_xy: Vec3::new(0., 0., 1.),
            ..body
        },
        DynamicBox {
            inertia: Vec3::splat(1.),
            inertia_xy: Vec3::new(0.75, 0.75, -0.75),
            ..body
        },
        DynamicBox {
            inertia_xy: Vec3::new(f64::INFINITY, 0., 0.),
            ..body
        },
        DynamicBox {
            angular_velocity: Vec3::splat(f64::MAX),
            ..body
        },
    ] {
        let old = b;
        assert!(solver()
            .step_dynamic(&mut balls, &mut b, resistance, DT, 1)
            .is_none());
        assert_eq!(b, old);
        assert_eq!(balls, initial);
    }
    let mut b = body;
    assert!(solver()
        .step_dynamic(&mut balls, &mut b, resistance, f64::MAX, 1)
        .is_none());
    assert_eq!(b, body);
    assert_eq!(balls, initial);
}
