//! The constraint rows of every joint against the links of a compiled ChSystem.
use chrono_rs::{
    drive::Drive,
    joints::{Joint, Mode},
    math::{Frame, Quat, Vec3},
    physics::{Body, CompiledQuirks, System},
    rotation::AngleSequence,
    shaft::MotorFunction,
};
use std::f64::consts::PI;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn turn(axis: Vec3, angle: f64) -> Quat {
    Quat::from_axis_angle(axis, angle)
}

/// The joints of a scene of the generator, made at the poses of `bodies`.
fn joints(scene: usize, bodies: &[Body]) -> Vec<Joint> {
    let frame = Frame::new(
        v(0.5, 0.25, -0.125),
        turn(Vec3::X, 0.4) * turn(Vec3::Y, -0.3),
    );
    let p = frame.position;
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| frame.rotation.rotate(e));
    let distance = |mode| Joint::DistanceAt {
        a: 0,
        b: 1,
        local_a: v(0.25, -0.125, 0.375),
        local_b: v(0.75, 0.25, 0.),
        length: 1.5,
        mode,
    };
    let ramp = |intercept, slope| MotorFunction::Ramp { intercept, slope };
    let zero = MotorFunction::Constant(0.);
    let one = |joint: Option<Joint>| vec![joint.unwrap()];
    match scene {
        0 => vec![distance(Mode::Rod)],
        1 => vec![distance(Mode::MaxDistance)],
        2 => vec![distance(Mode::MinDistance)],
        3 | 4 => one(Joint::lock_spherical_frame(0, 1, frame, bodies)),
        5 => one(Joint::lock_revolute(0, 1, frame, bodies)),
        6 | 7 => {
            let Some(Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                ..
            }) = Joint::weld_at(0, 1, p, bodies)
            else {
                panic!()
            };
            let marker = |i: usize| bodies[i].orientation.conjugate() * frame.rotation;
            vec![Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: chrono_rs::joints::Rotation::LockFixed {
                    marker_a: marker(0),
                    marker_b: marker(1),
                },
            }]
        }
        8 => one(Joint::prismatic(0, 1, p, z, bodies)),
        9 => {
            let Some(Joint::Prismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
            }) = Joint::prismatic(0, 1, p, z, bodies)
            else {
                panic!()
            };
            vec![Joint::LimitedPrismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
                min: Some(-0.01),
                max: Some(0.02),
            }]
        }
        10 => one(Joint::screw(0, 1, p, z, 0.25, bodies)),
        11 => one(Joint::cylindrical(0, 1, p, z, bodies)),
        12 => one(Joint::planar(0, 1, p, z, bodies)),
        13 => one(Joint::point_line(0, 1, p, x, bodies)),
        14 => one(Joint::point_plane(0, 1, p, z, bodies)),
        15 => one(Joint::revolute_prismatic(0, 1, p, x, z, bodies)),
        16 => one(Joint::revolute_spherical(0, 1, p, z, p + x * 0.4, bodies)),
        17 => one(Joint::revolute_translational(0, 1, frame, 0.4, bodies)),
        18 => one(Joint::universal(0, 1, p, x, y, bodies)),
        19 => one(Joint::lin_actuator(
            0,
            1,
            p,
            v(1., 0.75, 0.25),
            ramp(0.1, 0.5),
            0.75,
            bodies,
        )),
        20 => one(Joint::motion_imposed(
            0,
            1,
            frame,
            frame,
            [ramp(0.02, 0.1), ramp(0., -0.2), ramp(0.01, 0.3)],
            [zero; 3],
            AngleSequence::CardanXyz,
            bodies,
        )),
        21 => one(Joint::rotation_speed(0, 1, frame, 2., 0.1, bodies)),
        22 => vec![
            Joint::prismatic(0, 1, p, z, bodies).unwrap(),
            Joint::Drive(Drive::linear_position(0, 1, p, z, ramp(0.02, 0.5), 0.6, bodies).unwrap()),
        ],
        23 => vec![
            distance(Mode::MaxDistance),
            Joint::lock_revolute(0, 1, frame, bodies).unwrap(),
            Joint::lock_spherical_frame(0, 1, frame, bodies).unwrap(),
            Joint::universal(0, 1, p, x, y, bodies).unwrap(),
        ],
        _ => panic!(),
    }
}

fn world(places: &[f64]) -> System {
    let mut s = System::new(Vec3::ZERO);
    for i in 0..2 {
        let mut b = Body::new(1.25 + i as f64, Vec3::ZERO).unwrap();
        b.inertia = v(0.75, 1.5, 2.25) + v(1., 1., 1.) * i as f64;
        s.add_body(b);
    }
    place(&mut s, places);
    s
}

fn place(s: &mut System, x: &[f64]) {
    for i in 0..2 {
        let q = &x[7 * i..];
        let b = s.body_mut(i).unwrap();
        b.position = v(q[0], q[1], q[2]);
        b.orientation = Quat::new(q[3], q[4], q[5], q[6]);
    }
}

/// One record of the generator.
struct Record {
    scene: usize,
    stage: usize,
    time: f64,
    counts: [usize; 3],
    x: Vec<f64>,
    v: Vec<f64>,
    c: Vec<f64>,
    ct: Vec<f64>,
    cq: Vec<Vec<f64>>,
    /// 0.75 C clamped, 2 Ct, L, L gathered, the two biases, the multipliers fetched with the factor 0.5.
    rest: Vec<Vec<f64>>,
}

fn table() -> Vec<Record> {
    let read = |line: &str| {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let n = r[3] as usize;
        assert_eq!(r.len(), 32 + 21 * n);
        let part = |k: usize| r[32 + k * n..32 + (k + 1) * n].to_vec();
        Record {
            scene: r[0] as usize,
            stage: r[1] as usize,
            time: r[2],
            counts: [3, 4, 5].map(|i| r[i] as usize),
            x: r[6..20].to_vec(),
            v: r[20..32].to_vec(),
            c: part(0),
            ct: part(1),
            cq: r[32 + 2 * n..32 + 14 * n]
                .chunks(12)
                .map(<[f64]>::to_vec)
                .collect(),
            rest: (14..21).map(part).collect(),
        }
    };
    include_str!("system-constraint-rows.csv")
        .lines()
        .map(read)
        .collect()
}

/// The system of each record, with its joints made at the first pose of the scene.
fn systems() -> Vec<(Record, System)> {
    let mut joints_of_scene = Vec::new();
    table()
        .into_iter()
        .map(|r| {
            let mut s = world(&r.x);
            if r.stage == 0 {
                joints_of_scene = joints(r.scene, s.bodies());
            }
            s.joints = joints_of_scene.clone();
            assert!(s.set_time(r.time));
            (r, s)
        })
        .collect()
}

/// Bound of the error against the record, relative to 1 + |value|; measured: 3.7e-15.
const TOLERANCE: f64 = 1e-14;
/// Values compared one by one.
const SAMPLES: usize = 4932;
/// Bound of the relative error of the momentum; measured: 6.9e-15.
const MOMENTUM: f64 = 5e-14;

fn near(name: &str, r: &Record, values: &[f64], expected: &[f64]) -> usize {
    assert_eq!(values.len(), expected.len(), "{name}, scene {}", r.scene);
    for (a, b) in values.iter().zip(expected) {
        let at = format!("{name}, scene {} stage {}", r.scene, r.stage);
        let error = (a - b).abs() / (1. + b.abs());
        assert!(error < TOLERANCE, "{at}: {a} instead of {b}, {error:e}");
    }
    values.len()
}

fn dense(jacobian: &[(usize, f64)]) -> Vec<f64> {
    let mut row = vec![0.; 12];
    for &(j, a) in jacobian {
        row[j] += a;
    }
    row
}

/// The scenes whose rows are the compiled ones, and the sign of each row: a universal joint has the opposite point rows.
fn signs(scene: usize) -> Option<Vec<f64>> {
    const UNIVERSAL: [f64; 4] = [-1., -1., -1., 1.];
    match scene {
        18 => Some(UNIVERSAL.to_vec()),
        23 => Some([&[1.; 9][..], &UNIVERSAL].concat()),
        8..=13 | 15 | 22 => None,
        _ => Some(vec![1.; 6]),
    }
}

#[test]
fn counts_match_every_link_type() {
    let mut scenes = 0;
    for (r, s) in systems() {
        assert_eq!(s.num_constraints().unwrap(), r.counts, "scene {}", r.scene);
        scenes += 1;
    }
    assert_eq!(scenes, 72);
}

#[test]
fn rows_and_vectors_match_the_compiled_links() {
    let mut samples = 0;
    for (r, mut s) in systems() {
        let Some(sign) = signs(r.scene) else { continue };
        // The compiled plane row of ChLinkRevoluteSpherical.
        s.set_compiled_quirks(CompiledQuirks {
            revolute_spherical_jacobian: true,
            ..Default::default()
        });
        let signed = |v: &[f64]| v.iter().zip(&sign).map(|(v, s)| v * s).collect::<Vec<_>>();
        let rows = s.load_constraint_jacobians().unwrap();
        let n = rows.len();
        for (row, (expected, sign)) in rows.iter().zip(r.cq.iter().zip(&sign)) {
            let expected: Vec<_> = expected.iter().map(|a| a * sign).collect();
            samples += near("Cq", &r, &dense(&row.jacobian), &expected);
        }
        let mut vector = |name, f: &dyn Fn(&mut [f64]), expected: &[f64]| {
            let mut q = vec![0.; expected.len()];
            f(&mut q);
            samples += near(name, &r, &q, expected);
        };
        vector(
            "C",
            &|q| s.load_constraint_c(q, 1., None).unwrap(),
            &signed(&r.c),
        );
        vector(
            "Ct",
            &|q| s.load_constraint_ct(q, 1.).unwrap(),
            &signed(&r.ct),
        );
        let clamped = |q: &mut [f64]| s.load_constraint_c(q, 0.75, Some(0.05)).unwrap();
        vector("clamped C", &clamped, &signed(&r.rest[0]));
        vector(
            "scaled Ct",
            &|q| s.load_constraint_ct(q, 2.).unwrap(),
            &signed(&r.rest[1]),
        );
        let l = &r.rest[2];
        let mut force = vec![0.; 12];
        for ((row, l), sign) in r.cq.iter().zip(l).zip(&sign) {
            force
                .iter_mut()
                .zip(row)
                .for_each(|(f, a)| *f += a * l * sign);
        }
        vector("Cq' L", &|q| s.load_residual_cql(q, l, 1.).unwrap(), &force);

        let zero = vec![0.; n];
        let mut d = s
            .int_to_descriptor(0, &r.v, &[0.; 12], 0, l, &zero)
            .unwrap();
        s.constraints_bi_load_c(&mut d, 0.75, Some(0.05)).unwrap();
        samples += near("bias of C", &r, &d.biases(), &signed(&r.rest[4]));
        s.constraints_bi_load_ct(&mut d, 2.).unwrap();
        samples += near("bias of Ct", &r, &d.biases(), &signed(&r.rest[5]));
        let (mut v, mut back) = (vec![0.; 12], zero.clone());
        s.int_from_descriptor(&d, 0, &mut v, 0, &mut back).unwrap();
        samples += near("v", &r, &v, &r.v) + near("L", &r, &back, l);

        s.state_scatter_reactions(l).unwrap();
        samples += near(
            "gathered L",
            &r,
            &s.state_gather_reactions().unwrap(),
            &r.rest[3],
        );
        s.constraints_fetch_reactions(&d, 0.5).unwrap();
        let fetched = s.state_gather_reactions().unwrap();
        // The universal, revolute-spherical and revolute-translational links leave the old multipliers in ChSystem.
        let stale = |i: usize| matches!(r.scene, 16..=18) || r.scene == 23 && i >= 9;
        for (i, (value, compiled)) in fetched.iter().zip(&r.rest[6]).enumerate() {
            assert_eq!(*value, 0.5 * l[i]);
            assert_eq!(*compiled, if stale(i) { l[i] } else { 0.5 * l[i] });
        }
        s.constraints_bi_reset(&mut d).unwrap();
        assert_eq!(d.biases(), zero);
    }
    assert_eq!(samples, SAMPLES);
}

/// The matrix `T` with `T a = b` in the least squares sense, for rows `a` of full rank.
fn transformation(a: &[Vec<f64>], b: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = a.len();
    let dot = |x: &[f64], y: &[f64]| x.iter().zip(y).map(|(x, y)| x * y).sum::<f64>();
    // Gauss-Jordan on [A A' | A B'].
    let mut m: Vec<Vec<f64>> = a
        .iter()
        .map(|r| a.iter().chain(b).map(|c| dot(r, c)).collect())
        .collect();
    for k in 0..n {
        let best = (k..n)
            .max_by(|&i, &j| m[i][k].abs().total_cmp(&m[j][k].abs()))
            .unwrap();
        m.swap(k, best);
        assert!(m[k][k].abs() > 1e-3, "dependent rows");
        let pivot = m[k].clone();
        for (i, row) in m.iter_mut().enumerate() {
            let f = if i == k {
                1. - 1. / pivot[k]
            } else {
                row[k] / pivot[k]
            };
            row.iter_mut().zip(&pivot).for_each(|(v, p)| *v -= f * p);
        }
    }
    (0..b.len())
        .map(|j| (0..n).map(|i| m[i][n + j]).collect())
        .collect()
}

/// The rows with other normals or another measure of the angle hold the same constraint: the compiled `Cq` gives them
/// through a regular matrix, and the same matrix gives `C` and `Ct`.
#[test]
fn rows_in_another_basis_hold_the_same_constraints() {
    let mut checked = 0;
    let settings = [false, true]
        .into_iter()
        .flat_map(|recovery| systems().into_iter().map(move |s| (s, recovery)));
    for ((r, mut s), recovery) in settings {
        if signs(r.scene).is_some() {
            continue;
        }
        if recovery {
            assert!(s.set_max_penetration_recovery_speed(Some(0.6)));
        }
        let rows = s.load_constraint_jacobians().unwrap();
        // Sine of the half angle and angle agree to first order only: compare all rows at the assembled pose, and the
        // point rows, which come first, at the others. A step without a recovery speed takes the force of a prismatic
        // joint at the mass center, which agrees at the assembled pose.
        let count = match r.scene {
            8 | 22 if r.stage > 0 && !recovery => 0,
            10 | 11 | 15 if r.stage > 0 => 2,
            12 if r.stage > 0 => 1,
            // The last two rows are the limits, equal to the compiled ones.
            9 => {
                for i in 5..7 {
                    near("Cq", &r, &dense(&rows[i].jacobian), &r.cq[i]);
                    near("C", &r, &[rows[i].gap], &[r.c[i]]);
                }
                5
            }
            _ => rows.len(),
        };
        let own: Vec<_> = rows[..count]
            .iter()
            .map(|row| dense(&row.jacobian))
            .collect();
        let map = transformation(&r.cq[..count], &own);
        // Regular: the inverse exists.
        transformation(&own, &r.cq[..count]);
        for ((row, own), t) in rows.iter().zip(&own).zip(&map) {
            let image = |column: &dyn Fn(usize) -> f64| -> f64 {
                t.iter().enumerate().map(|(i, t)| t * column(i)).sum()
            };
            let expected: Vec<f64> = (0..12).map(|j| image(&|i| r.cq[i][j])).collect();
            near("Cq", &r, own, &expected);
            near("C", &r, &[row.gap], &[image(&|i| r.c[i])]);
            near("Ct", &r, &[row.rate], &[image(&|i| r.ct[i])]);
            checked += 1;
        }
    }
    assert_eq!(checked, 146);
}

/// After a step the multipliers and the rows of the start give the change of momentum of both bodies.
#[test]
fn gathered_multipliers_carry_the_momentum_of_a_step() {
    let dt = 1. / 1024.;
    for (r, mut s) in systems() {
        for i in 0..2 {
            let b = s.body_mut(i).unwrap();
            b.velocity = v(0.25 + i as f64, -0.5, 0.125);
        }
        let before = s.clone();
        s.step(dt).unwrap();
        let l = s.state_gather_reactions().unwrap();
        let mut force = vec![0.; 12];
        before.load_residual_cql(&mut force, &l, 1.).unwrap();
        // A slack distance limit has no load.
        assert!(
            l.iter().any(|l| *l != 0.) || matches!(r.scene, 1 | 2),
            "scene {}",
            r.scene
        );
        for i in 0..2 {
            let (a, b) = (before.body(i).unwrap(), s.body(i).unwrap());
            let push = (b.velocity - a.velocity) * (a.mass() / dt);
            let w = a.direction_to_local(b.angular_velocity);
            let turn = v(w.x * a.inertia.x, w.y * a.inertia.y, w.z * a.inertia.z) * (1. / dt);
            let f = &force[6 * i..];
            let error = (push - v(f[0], f[1], f[2])).norm() + (turn - v(f[3], f[4], f[5])).norm();
            let size = 1. + push.norm() + turn.norm();
            assert!(
                error < MOMENTUM * size,
                "scene {} stage {}: {:e}",
                r.scene,
                r.stage,
                error / size
            );
        }
    }
}

#[test]
fn scattered_multipliers_give_the_loads_of_a_link() {
    for (r, mut s) in systems() {
        let l = &r.rest[2];
        s.state_scatter_reactions(l).unwrap();
        for (i, joint) in s.joints.clone().iter().enumerate() {
            let Some(loads) = s.link_reaction(i).map(|q| q.loads) else {
                continue;
            };
            let of_joint = |row: &chrono_rs::physics::ConstraintRow| row.joint == i;
            let rows = s.load_constraint_jacobians().unwrap();
            let own: Vec<f64> = rows
                .iter()
                .zip(l)
                .map(|(q, l)| if of_joint(q) { *l } else { 0. })
                .collect();
            let mut force = vec![0.; 12];
            s.load_residual_cql(&mut force, &own, 1.).unwrap();
            for (load, body) in loads.iter().zip(joint.bodies()) {
                let f = &force[6 * body..];
                let torque = s
                    .body(body)
                    .unwrap()
                    .direction_to_world(v(f[3], f[4], f[5]));
                assert!((load.force - v(f[0], f[1], f[2])).norm() < TOLERANCE);
                assert!((load.center_torque - torque).norm() < TOLERANCE);
            }
        }
    }
}

/// `Cq v` of a point joint is the speed of one point against the other, so its rate is the centripetal term of both arms,
/// and the bias of a driven joint also has the rate of `Ct`.
#[test]
fn products_and_bias_of_a_joint_match_their_formulas() {
    let (r, mut s) = systems().swap_remove(3 * 3 + 1);
    let point = v(0.5, 0.25, -0.125);
    s.joints = vec![Joint::spherical(0, 1, point, s.bodies()).unwrap()];
    let speed = [
        0.25, -0.5, 1., 0.75, 0.5, -1.25, -0.5, 0.125, 0.25, 1.5, -0.25, 0.5,
    ];
    s.state_scatter(&r.x, &speed, r.time).unwrap();
    let part = |i: usize| {
        let body = s.body(i).unwrap();
        let (w, arm) = (body.angular_velocity, point - body.position);
        (body.velocity + w.cross(arm), w.cross(w.cross(arm)))
    };
    let ((va, ca), (vb, cb)) = (part(0), part(1));
    let coordinates = |p: Vec3| [p.x, p.y, p.z];
    let mut q = [0.; 3];
    s.load_constraint_cqv(&mut q, &speed, 2.).unwrap();
    near("Cq v", &r, &q, &coordinates((va - vb) * 2.));
    let mut q = [0.; 3];
    s.load_constraint_bias(&mut q, 1., 1e-4, false).unwrap();
    // The error of the centered difference, h² w⁴ |arm| / 6, is 2e-8.
    let error = (v(q[0], q[1], q[2]) - (ca - cb)).norm();
    assert!((ca - cb).norm() > 0.1 && error < 1e-7, "{error:e}");

    // Bodies at rest: only `Ct` changes, with the acceleration of the imposed distance.
    let law = MotorFunction::Sine {
        amplitude: 0.125,
        frequency_hz: 1. / PI,
        phase: 0.5,
        shift: 0.,
    };
    let end = v(1., 0.75, 0.25);
    s.joints = vec![Joint::lin_actuator(0, 1, point, end, law, 0.75, s.bodies()).unwrap()];
    s.state_scatter(&r.x, &[0.; 12], 0.25).unwrap();
    let rows = s.load_constraint_jacobians().unwrap();
    let driven = rows.iter().position(|row| row.rate != 0.).unwrap();
    let mut q = vec![0.; rows.len()];
    s.load_constraint_bias(&mut q, 1., 1e-4, false).unwrap();
    let ratio = rows[driven].rate / (0.25 * 1_f64.cos());
    assert!((ratio.abs() - 1.).abs() < 1e-14, "{ratio}");
    let error = (q[driven] + ratio * 0.5 * 1_f64.sin()).abs();
    assert!(error < 1e-7, "{error:e}");
}

/// A joint between sleeping bodies keeps its multipliers through the steps that leave it out, and a removed one has no row.
#[test]
fn multipliers_follow_sleep_and_removal() {
    // Pairs of a fixed body and one that hangs beside it, from the place `first` on.
    let pairs = |first: usize, count: usize| {
        let mut s = System::new(v(0., 0., -9.8));
        for i in 0..count {
            let b = s.add_body(Body::new(1., v((first + i) as f64, 0., 0.)).unwrap());
            s.body_mut(b).unwrap().fixed = i % 2 == 0;
        }
        for a in (0..count).step_by(2) {
            let point = v((first + a) as f64, 0., 0.);
            let joint = Joint::spherical(a, a + 1, point, s.bodies()).unwrap();
            s.joints.push(joint);
        }
        s
    };
    let mut s = pairs(0, 4);
    // The second pair alone.
    let mut twin = pairs(2, 2);
    twin.step(1e-3).unwrap();
    s.step(1e-3).unwrap();
    let first = s.state_gather_reactions().unwrap();
    assert_eq!(first.len(), 6);
    assert!(first[2].abs() > 1. && first[5].abs() > 1.);
    s.body_mut(1).unwrap().sleep.asleep = true;
    s.body_mut(3).unwrap().velocity = v(0., 5., 0.);
    twin.body_mut(1).unwrap().velocity = v(0., 5., 0.);
    s.step(1e-3).unwrap();
    twin.step(1e-3).unwrap();
    assert!(s.load_constraint_jacobians().is_err());
    s.body_mut(1).unwrap().sleep.asleep = false;
    let second = s.state_gather_reactions().unwrap();
    assert_eq!(second[..3], first[..3]);
    // The awake pair has the multipliers of the same pair without the sleeping one.
    assert_eq!(second[3..], twin.state_gather_reactions().unwrap());
    assert_ne!(second[3..], first[3..]);
    assert!(s.remove_joint(0));
    assert_eq!(s.num_constraints().unwrap(), [3, 3, 0]);
    assert_eq!(s.state_gather_reactions().unwrap(), second[3..]);
}

#[test]
fn rejected_vectors_change_nothing() {
    let (r, mut s) = systems().swap_remove(3 * 5);
    s.state_scatter_reactions(&r.rest[2]).unwrap();
    let before = s.state_gather_reactions().unwrap();
    for bad in [
        vec![0.; 4],
        vec![0.; 6],
        vec![f64::NAN; 5],
        vec![f64::INFINITY; 5],
    ] {
        assert!(s.state_scatter_reactions(&bad).is_err());
        assert_eq!(s.state_gather_reactions().unwrap(), before);
        let mut out = bad.clone();
        assert!(s.load_constraint_c(&mut out, 1., None).is_err());
        assert!(s.load_constraint_ct(&mut out, 1.).is_err());
        // A longer slice is padding.
        assert!(
            bad.len() == 6
                || s.int_to_descriptor(0, &r.v, &[0.; 12], 0, &bad, &[0.; 5])
                    .is_err()
        );
    }
    let mut out = [0.25; 5];
    assert!(s.load_constraint_c(&mut out, f64::NAN, None).is_err());
    assert!(s.load_constraint_c(&mut out, 1., Some(-1.)).is_err());
    assert_eq!(out, [0.25; 5]);
    // A descriptor of another pose is refused.
    let mut d = s
        .int_to_descriptor(0, &r.v, &[0.; 12], 0, &r.rest[2], &[0.; 5])
        .unwrap();
    s.body_mut(0).unwrap().position.x += 0.1;
    assert!(s.constraints_bi_load_ct(&mut d, 1.).is_err());
    assert!(s.constraints_fetch_reactions(&d, 1.).is_err());
    assert_eq!(s.state_gather_reactions().unwrap(), before);
}

/// By default every multiplier is gathered, and a fetch scales all of them. With the compiled quirk the limits of a
/// ChLinkLock are gathered as zero (before #430) and the universal, revolute-spherical and revolute-translational
/// links keep their multipliers through a fetch (ChLinkUniversal.cpp:375).
#[test]
fn gathered_multipliers_follow_the_compiled_system_on_request() {
    let (mut limits, mut stale) = (0, 0);
    for (r, s) in systems() {
        let l = &r.rest[2];
        let zero = vec![0.; l.len()];
        let d = s
            .int_to_descriptor(0, &r.v, &[0.; 12], 0, l, &zero)
            .unwrap();
        for compiled in [false, true] {
            let mut s = s.clone();
            s.set_compiled_quirks(CompiledQuirks {
                gathered_multipliers: compiled,
                ..Default::default()
            });
            s.state_scatter_reactions(l).unwrap();
            let gathered = s.state_gather_reactions().unwrap();
            s.constraints_fetch_reactions(&d, 0.5).unwrap();
            let fetched = s.state_gather_reactions().unwrap();
            if compiled {
                let (mut old, mut scaled) = (r.rest[3].clone(), r.rest[6].clone());
                if r.scene == 9 {
                    old[5..].fill(0.);
                    scaled[5..].fill(0.);
                    limits += 1;
                }
                assert_eq!((gathered, fetched), (old, scaled), "{}", r.scene);
            } else {
                let half: Vec<f64> = l.iter().map(|l| 0.5 * l).collect();
                assert_eq!((&gathered, &fetched), (l, &half), "{}", r.scene);
                assert_eq!(gathered, r.rest[3]);
                stale += usize::from(fetched != r.rest[6]);
            }
        }
    }
    assert_eq!((limits, stale), (3, 12));
}

/// ChLinkUniversal on a frame that is not normalized keeps its old multipliers too (ChLinkUniversal.cpp:375).
#[test]
fn fetched_multipliers_of_a_universal_joint_on_markers_follow_the_option() {
    for compiled in [false, true] {
        let mut s = System::new(Vec3::ZERO);
        let ids = [0., 1.].map(|x| {
            let mut body = Body::new(1., v(1., 1., 1.)).unwrap();
            body.position = Vec3::X * x;
            s.add_body(body)
        });
        let [x, y] = [Vec3::new(1., 0.01, 0.), Vec3::Y];
        let joint = Joint::universal_compiled(ids[0], ids[1], Vec3::ZERO, x, y, s.bodies());
        s.joints = vec![joint.unwrap()];
        s.set_compiled_quirks(CompiledQuirks {
            gathered_multipliers: compiled,
            ..Default::default()
        });
        let l = [1., 2., 3., 4.];
        s.state_scatter_reactions(&l).unwrap();
        let d = s
            .int_to_descriptor(0, &[0.; 12], &[0.; 12], 0, &l, &[0.; 4])
            .unwrap();
        s.constraints_fetch_reactions(&d, 0.5).unwrap();
        let expected = if compiled { l } else { l.map(|l| 0.5 * l) };
        assert_eq!(s.state_gather_reactions().unwrap(), expected);
    }
}

#[test]
fn rotation_motor_gap_is_independent_of_speed() {
    // At identity the driven gap is -sin(offset/2), exactly -offset/2
    // to f64 precision here. HHT can scale this by more than 2^30.
    let offset = 2_f64.powi(-46);
    let scale = 2_f64.powi(30);
    for speed in [0., 1024., -1024.] {
        let mut s = System::new(Vec3::ZERO);
        for _ in 0..2 {
            s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        }
        let motor =
            Joint::rotation_speed(0, 1, Frame::IDENTITY, speed, offset, s.bodies()).unwrap();
        s.joints.push(motor);
        let mut c = [0.; 6];
        let mut ct = [0.; 6];
        s.load_constraint_c(&mut c, scale, None).unwrap();
        s.load_constraint_ct(&mut ct, 1.).unwrap();
        assert_eq!(c[5], -offset * scale / 2.);
        assert_eq!(ct[5], -speed / 2.);
    }
}

#[test]
fn imposed_translation_gap_is_independent_of_speed() {
    let offset = 2_f64.powi(-46);
    let scale = 2_f64.powi(30);
    for speed in [0., 1024., -1024.] {
        let mut s = System::new(Vec3::ZERO);
        for _ in 0..2 {
            s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        }
        let zero = MotorFunction::Constant(0.);
        let motion = MotorFunction::Ramp {
            intercept: offset,
            slope: speed,
        };
        s.joints.push(
            Joint::motion_imposed(
                0,
                1,
                Frame::IDENTITY,
                Frame::IDENTITY,
                [zero, zero, motion],
                [zero; 3],
                AngleSequence::CardanXyz,
                s.bodies(),
            )
            .unwrap(),
        );
        let mut c = [0.; 6];
        let mut ct = [0.; 6];
        s.load_constraint_c(&mut c, scale, None).unwrap();
        s.load_constraint_ct(&mut ct, 1.).unwrap();
        assert_eq!(c[2], -offset * scale);
        assert_eq!(ct[2], -speed);
    }
}
