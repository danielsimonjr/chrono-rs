// Replay ChSystemMulticoreNSC in src/tests/rust/multicore-assembly.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
    multicore_contact::{
        sliding::{Ball, BoxHit, DynamicBox, Resistance, Sliding},
        spheres::{FixedBox, Partner, Settings, Sphere},
    },
};

const DT: f64 = 1. / 256.;
fn scene(id: usize) -> (Vec<DynamicBox>, Vec<Ball>, Option<Resistance>) {
    let mut boxes = Vec::new();
    for i in 0..if id == 2 { 3 } else { 2 } {
        let mut body = DynamicBox {
            shape: FixedBox {
                center: Vec3::ZERO,
                half: Vec3::new(1.25, 1., 0.125),
            },
            orientation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            mass: 3. - 0.5 * i as f64,
            inertia: Vec3::new(1.25 + 0.125 * i as f64, 1.5, 1.875),
            inertia_xy: Vec3::new(0.09375, -0.125, 0.0625),
        };
        if i == 0 {
            match id {
                0 => body.shape.half = Vec3::new(0.5, 0.5, 0.125),
                2 => body.angular_velocity = Vec3::new(0.125, -0.25, 0.5),
                3 => {
                    body.shape.half = Vec3::new(0.875, 0.125, 0.125);
                    body.orientation = Quat::new(16., 3., 0., 0.);
                    body.angular_velocity = Vec3::new(-0.125, 0., -0.25);
                }
                _ => {}
            }
        } else if i == 1 {
            body.shape.center = Vec3::new(0.125, -0.125, 0.4375);
            body.shape.half = Vec3::new(0.5, 0.375, 0.25);
            body.velocity = Vec3::new(-0.25, 0.125, -1.25);
            match id {
                0 => {
                    body.shape.center = Vec3::Z * 0.265625;
                    body.shape.half = Vec3::new(0.5, 0.5, 0.125);
                    body.orientation = Quat::new(8., 0., 0., 1.);
                }
                1 => {
                    body.orientation = Quat::new(32., 0., 1., 0.);
                    body.angular_velocity = Vec3::Y * 0.5;
                }
                2 => {
                    body.shape.center.z = 0.40625;
                    body.orientation = Quat::new(64., 1., -1., 1.);
                    body.angular_velocity = Vec3::new(0.25, -0.5, 0.625);
                }
                _ => {
                    body.shape.center = Vec3::new(0.125, -0.0625, 0.375);
                    body.shape.half = Vec3::new(0.125, 0.875, 0.125);
                    body.orientation = Quat::new(16., 0., -3., 1.);
                    body.angular_velocity = Vec3::new(0.25, -0.125, 0.5);
                }
            }
        } else {
            body.shape.half = Vec3::new(0.375, 0.5, 0.25);
            body.shape.center = Vec3::new(-0.25, 0.25, -0.40625);
            body.velocity = Vec3::new(0.125, 0., 1.25);
            body.angular_velocity = Vec3::new(0.375, 0.25, 0.);
            body.orientation = Quat::new(32., 0., -1., 1.);
        }
        body.orientation = body.orientation.normalized();
        boxes.push(body);
    }
    let mut balls = Vec::new();
    if id == 2 {
        balls.push(Ball {
            sphere: Sphere {
                position: Vec3::new(0.125, -0.125, 0.9375),
                velocity: Vec3::new(0., 0.125, -1.875),
                radius: 0.25,
                mass: 1.,
            },
            angular_velocity: Vec3::new(0.5, 1., 0.75),
        });
    }
    let resistance = (id == 2).then_some(Resistance {
        rolling: 1. / 32.,
        spinning: 1. / 64.,
        iterations: 12,
    });
    (boxes, balls, resistance)
}

fn solver() -> Sliding {
    Sliding {
        settings: Settings {
            gravity: -10. * Vec3::Z,
            iterations: 8,
            ..Settings::default()
        },
        normal_iterations: 4,
        friction: 0.45,
        ..Sliding::default()
    }
}

fn vec_at(r: &[f64], k: usize) -> Vec3 {
    Vec3::new(r[k], r[k + 1], r[k + 2])
}

#[test]
fn free_boxes_match_cpp_changing_manifolds_and_reaction_loads() {
    let mut rows = include_str!("multicore-assembly.csv").lines();
    let solver = solver();
    for id in 0..4 {
        let (mut boxes, mut balls, resistance) = scene(id);
        let mut count = 0;
        let mut peaks = [0_f64; 6];
        for step in 1..=48 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert!(row.iter().all(|x| x.is_finite()));
            let pre = boxes.clone();
            let initial = balls.clone();
            let mut split = pre.clone();
            let mut more = initial.clone();
            let result = solver
                .step_assembly(&mut balls, &mut boxes, resistance, DT, 1)
                .unwrap();
            let parallel = solver
                .step_assembly(&mut more, &mut split, resistance, DT, 8)
                .unwrap();
            assert_eq!(result, parallel);
            assert_eq!((&boxes, &balls), (&split, &more));
            let mut hits = result.box_hits;
            let mut centers: Vec<_> = pre.iter().map(|b| b.shape.center).collect();
            centers.extend(initial.iter().map(|b| b.sphere.position));
            // In the mixed fixture there is a single sphere, numbered
            // after all boxes by the C++ scene.
            for h in result.solution.hits {
                let c = h.contact;
                let Partner::Box(a) = c.partner else { panic!() };
                let s = initial[c.sphere].sphere;
                let p = s.position - s.radius * c.normal;
                hits.push(BoxHit {
                    boxes: [a, boxes.len() + c.sphere],
                    points: [p - c.gap * c.normal, p],
                    gap: c.gap,
                    normal: c.normal,
                    normal_impulse: c.impulse,
                    impulse: h.impulse,
                    angular_impulse: h.angular_impulse,
                });
            }
            assert_eq!(row[..3], [id as f64, step as f64, hits.len() as f64]);
            count += hits.len();
            let mut loads = vec![(Vec3::ZERO, Vec3::ZERO); centers.len()];
            let offset = 3 + 19 * boxes.len() + 15 * balls.len();
            assert_eq!(row.len(), offset + 18 * hits.len());
            let mut expected = row[offset..].as_chunks::<18>().0.to_vec();
            for h in hits {
                let [a, b] = h.boxes;
                // Spatial binning can permute contacts. Match each
                // physical pair by the closest unused witness.
                let distance = |v: &[f64; 18]| (h.points[0] - vec_at(v, 3)).norm_squared();
                let (k, _) = expected
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| v[0] == a as f64 && v[1] == b as f64)
                    .min_by(|(_, u), (_, v)| distance(u).total_cmp(&distance(v)))
                    .unwrap();
                let v = expected.swap_remove(k);
                peaks[0] = peaks[0]
                    .max((h.gap - v[2]).abs())
                    .max((h.points[0] - vec_at(&v, 3)).norm_inf())
                    .max((h.points[1] - vec_at(&v, 6)).norm_inf());
                let dn = (h.normal - vec_at(&v, 9)).norm_inf();
                peaks[1] = peaks[1].max(dn);
                peaks[2] = peaks[2].max(dn * v[2].abs());
                peaks[3] = peaks[3]
                    .max((h.impulse - vec_at(&v, 12)).norm_inf())
                    .max((h.angular_impulse - vec_at(&v, 15)).norm_inf());
                assert!((h.normal.norm() - 1.).abs() < 1e-13);
                assert!((h.impulse.dot(h.normal) - h.normal_impulse).abs() < 1e-13);
                for (i, p, sign) in [(a, h.points[0], -1.), (b, h.points[1], 1.)] {
                    loads[i].0 += sign * h.impulse;
                    loads[i].1 += sign * ((p - centers[i]).cross(h.impulse) + h.angular_impulse);
                }
            }
            let mut total = Vec3::ZERO;
            for (i, &(dp, dh)) in loads.iter().enumerate() {
                let k = 3 + 19 * i;
                peaks[4] = peaks[4]
                    .max((dp / DT - vec_at(&row, k)).norm_inf())
                    .max((dh / DT - vec_at(&row, k + 3)).norm_inf());
                let (p, v, w, j) = if i < boxes.len() {
                    let old = pre[i];
                    let b = boxes[i];
                    let q = b.orientation;
                    peaks[5] = peaks[5]
                        .max((q.w - row[k + 9]).abs())
                        .max((q.vector() - vec_at(&row, k + 10)).norm_inf());
                    let local = old.orientation.conjugate();
                    let inertia = Matrix33::symmetric(old.inertia, old.inertia_xy);
                    let spin = local.rotate(old.angular_velocity);
                    let dw = local.rotate(b.angular_velocity) - spin;
                    let change = inertia * dw + DT * spin.cross(inertia * spin);
                    assert!((change - local.rotate(dh)).norm() < 1e-13);
                    let impulse =
                        old.mass * (b.velocity - old.velocity - DT * solver.settings.gravity);
                    assert!((impulse - dp).norm() < 1e-13);
                    total += impulse;
                    (b.shape.center, b.velocity, b.angular_velocity, k + 13)
                } else {
                    let b = balls[0];
                    let impulse = b.sphere.velocity
                        - initial[0].sphere.velocity
                        - DT * solver.settings.gravity;
                    assert!((impulse - dp).norm() < 1e-13);
                    assert!(
                        (0.025 * (b.angular_velocity - initial[0].angular_velocity) - dh).norm()
                            < 1e-13
                    );
                    total += impulse;
                    (
                        b.sphere.position,
                        b.sphere.velocity,
                        b.angular_velocity,
                        k + 9,
                    )
                };
                peaks[5] = peaks[5]
                    .max((p - vec_at(&row, k + 6)).norm_inf())
                    .max((v - vec_at(&row, j)).norm_inf())
                    .max((w - vec_at(&row, j + 3)).norm_inf());
            }
            assert!(total.norm() < 1e-13);
        }
        println!("scene={id} peaks {peaks:?}");
        assert_eq!(count, [384, 108, 261, 42][id]);
        // PRIMS normalizes the world witness difference for edge pairs.
        // A 5e-11 m gap amplifies rounding. Check both the unit direction
        // and the resulting displacement at the actual reference gap.
        let bounds = [1e-10, 5e-5, 2e-14, 1e-9, 1e-6, 1e-9];
        assert!(
            peaks.into_iter().zip(bounds).all(|(e, b)| e < b),
            "scene={id} {peaks:?}"
        );
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn invalid_late_body_or_extreme_step_rolls_back_every_body() {
    let (mut boxes, mut balls, r) = scene(2);
    let before = balls.clone();
    let solver = solver();
    for (k, dt) in [DT, DT, f64::MAX].into_iter().enumerate() {
        let mut trial = boxes.clone();
        match k {
            0 => trial[2].inertia_xy = Vec3::splat(2.),
            1 => trial[2].shape.half.x = 0.,
            _ => {}
        }
        let initial = trial.clone();
        assert!(solver
            .step_assembly(&mut balls, &mut trial, r, dt, 2)
            .is_none());
        assert_eq!(initial, trial);
        assert_eq!(before, balls);
    }
    assert!(solver
        .step_assembly(&mut balls, &mut [], r, DT, 2)
        .is_none());
    boxes.resize(65, boxes[0]);
    assert!(solver
        .step_assembly(&mut balls, &mut boxes, r, DT, 2)
        .is_none());
    assert_eq!(balls, before);
}

#[test]
fn exact_edge_touch_has_a_defined_normal_and_cutoff_is_strict() {
    let (mut pair, _, _) = scene(0);
    pair[1].shape.center.z = 0.25;
    let tangent = solver()
        .step_assembly(&mut [], &mut pair.clone(), None, DT, 1)
        .unwrap();
    assert_eq!(tangent.box_hits.len(), 8);
    for hit in tangent.box_hits {
        assert_eq!(hit.gap, 0.);
        assert!((hit.points[0] - hit.points[1]).norm() < 1e-15);
        assert_eq!(hit.normal, Vec3::Z);
    }
    let mut s = solver();
    s.settings.envelope = 0.;
    assert!(s
        .step_assembly(&mut [], &mut pair.clone(), None, DT, 1)
        .unwrap()
        .box_hits
        .is_empty());
    pair[1].shape.center.z += 1. / 64.;
    s.settings.envelope = 1. / 128.;
    assert!(s
        .step_assembly(&mut [], &mut pair, None, DT, 1)
        .unwrap()
        .box_hits
        .is_empty());
}
