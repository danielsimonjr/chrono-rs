//! ChJoint replayed against the compiled class (src/tests/rust/link-joint.sh): the eight kinematic joints and the four
//! bushings between two moving bodies, six poses each. The rows hold the inputs, so this file and link_joint.mjs run the
//! same cases. Then the documented axes of the force and the refused joints.
//!
//! Tolerance, relative above one: 5e-13 (measured 7.1e-14 native and Wasm).
use chrono_rs::{
    joints::{KinematicLink, LockBodyState, WrapperJoint},
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    mbs_yaml::description::{BushingData, JointType},
};

const TOL: f64 = 5e-13;
const KINDS: [JointType; 8] = [
    JointType::Lock,
    JointType::Spherical,
    JointType::Revolute,
    JointType::Prismatic,
    JointType::Cylindrical,
    JointType::Universal,
    JointType::PointLine,
    JointType::PointPlane,
];

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn frame(v: &[f64]) -> Frame {
    Frame {
        position: vec3(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}
fn body(v: &[f64]) -> LockBodyState {
    LockBodyState {
        velocity: vec3(&v[7..]),
        angular_velocity: vec3(&v[10..]),
        ..LockBodyState::at_rest(frame(v))
    }
}
fn bodies(row: &[f64]) -> [LockBodyState; 2] {
    [body(&row[1..]), body(&row[14..])]
}
fn data(v: &[f64]) -> BushingData {
    BushingData {
        k_lin: v[0],
        d_lin: v[1],
        k_rot: v[2],
        d_rot: v[3],
        k_lin_dof: v[4],
        d_lin_dof: v[5],
        k_rot_dof: v[6],
        d_rot_dof: v[7],
    }
}

/// The input row and the pose rows of each case, without the two leading fields.
fn cases() -> Vec<(Vec<f64>, Vec<Vec<f64>>)> {
    let mut out: Vec<(Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in include_str!("link-joint.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push((v[2..].to_vec(), Vec::new()));
        } else {
            out.last_mut().unwrap().1.push(v[2..].to_vec());
        }
    }
    assert_eq!(out.len(), 12);
    assert!(out.iter().all(|c| c.1.len() == 6));
    out
}

fn make(v: &[f64], start: [LockBodyState; 2]) -> WrapperJoint {
    let bushing = (v[1] == 1.).then(|| data(&v[2..]));
    if bushing.is_none() {
        assert_eq!(data(&v[2..]), BushingData::default());
    }
    let kind = KINDS[v[0] as usize];
    WrapperJoint::new(kind, "joint", start, frame(&v[10..]), bushing.as_ref()).unwrap()
}

fn step(joint: &mut WrapperJoint, row: &[f64]) -> Vec<f64> {
    joint.update(0.1 * row[0], bodies(row)).unwrap();
    let c = joint.constraint_violation();
    let sign = if (row[0] as usize).is_multiple_of(3) {
        -1.
    } else {
        1.
    };
    let l: Vec<f64> = (0..c.len())
        .map(|j| 20. * (j as f64 + 0.5) * sign)
        .collect();
    assert_eq!(joint.int_state_scatter_reactions(&l), joint.is_kinematic());
    let (p, f) = (joint.position(), joint.force());
    let mut v = vec![f64::from(joint.is_kinematic())];
    v.extend([p.x, p.y, p.z, f.x, f.y, f.z]);
    v.extend(c);
    v
}

#[test]
fn compiled_joints_match_chrono() {
    let mut worst = 0_f64;
    for (c, (input, rows)) in cases().iter().enumerate() {
        let mut joint = make(input, bodies(&rows[0]));
        joint.set_compiled_quirks(true);
        assert!(joint.compiled_quirks());
        for row in rows {
            let (got, want) = (step(&mut joint, row), &row[27..]);
            assert_eq!(got.len(), want.len());
            for (i, (g, w)) in got.iter().zip(want).enumerate() {
                let e = (g - w).abs() / w.abs().max(1.);
                assert!(
                    e <= TOL,
                    "case {c} step {} column {i}: {g} against {w}",
                    row[0]
                );
                worst = worst.max(e);
            }
        }
        // The same element behind the interface.
        assert_eq!(joint.as_link().is_some(), joint.is_kinematic());
        assert_eq!(joint.as_bushing().is_some(), !joint.is_kinematic());
        let universal = matches!(joint.as_link(), Some(KinematicLink::Universal(_)));
        assert_eq!(universal, input[..2] == [5., 0.]);
    }
    println!("worst {worst:.2e}");
    assert!(worst > 0.);
}

/// By default the force is in the axes of body 2: in world axes it is the load of the joint on that body.
#[test]
fn the_force_is_in_the_axes_of_body_2() {
    for (input, rows) in cases() {
        let mut joint = make(&input, bodies(&rows[0]));
        for row in &rows {
            step(&mut joint, row);
            let turn = bodies(row)[1].rotation;
            let l = joint.int_state_gather_reactions();
            let want = if let Some(mount) = joint.as_bushing() {
                let mount: &Bushing = mount;
                assert!(l.is_empty() && joint.int_load_residual_cql(&l, 1.).is_none());
                let mut compiled = joint.clone();
                compiled.set_compiled_quirks(true);
                turn.rotate(mount.local_b.rotation.rotate(compiled.force()))
            } else {
                vec3(&joint.int_load_residual_cql(&l, 1.).unwrap()[1])
            };
            let gap = (turn.rotate(joint.force()) - want).norm();
            assert!(gap < 1e-11, "{:?} {gap}", joint.kind());
        }
    }
}

#[test]
fn names_tags_and_types() {
    let strings = KINDS.map(WrapperJoint::type_string);
    assert_eq!(
        strings,
        [
            "lock",
            "spherical",
            "revolute",
            "prismatic",
            "cylindrical",
            "universal",
            "point-line",
            "point-plane"
        ]
    );
    let (input, rows) = &cases()[2];
    let mut joint = make(input, bodies(&rows[0]));
    assert_eq!((joint.name(), joint.tag()), ("joint", -1));
    joint.set_tag(7);
    assert_eq!((joint.tag(), joint.kind()), (7, JointType::Revolute));
    assert!(!joint.compiled_quirks());
}

#[test]
fn rejected_input_leaves_the_joint_unchanged() {
    let still = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut bad = still[0];
    bad.velocity.x = f64::NAN;
    let mut skewed = Frame::IDENTITY;
    skewed.rotation.w = 2.;
    let stiff = data(&[100., 1., 10., 1., 0., 0., 1., 1.]);
    let broken = BushingData {
        k_rot_dof: f64::INFINITY,
        ..stiff
    };
    for (i, kind) in KINDS.into_iter().enumerate() {
        // The sliding types have no bushing: ChJoint throws.
        let made = WrapperJoint::new(kind, "", still, Frame::IDENTITY, Some(&stiff));
        assert_eq!(made.is_some(), [0, 1, 2, 5].contains(&i));
        assert!(WrapperJoint::new(kind, "", still, skewed, None).is_none());
        assert!(WrapperJoint::new(kind, "", [bad, still[0]], Frame::IDENTITY, None).is_none());
        let elements = [
            WrapperJoint::new(kind, "", still, Frame::IDENTITY, None),
            made,
        ];
        for mut joint in elements.into_iter().flatten() {
            let before = joint.clone();
            assert!(joint.update(0., [still[0], bad]).is_none());
            assert!(joint.update(f64::NAN, still).is_none());
            assert!(!joint.int_state_scatter_reactions(&[0.; 9]));
            assert_eq!(joint, before);
        }
    }
    let revolute = JointType::Revolute;
    assert!(WrapperJoint::new(revolute, "", still, Frame::IDENTITY, Some(&broken)).is_none());
}
