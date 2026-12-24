//! Standalone ChFrame transforms, composition order and origin-dependent wrenches.
use chrono_rs::{
    math::{Frame, Quat, Vec3, Wrench},
    mbd_matrix::Matrix33,
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn append_pose(out: &mut Vec<f64>, f: Frame) {
    out.extend(xyz(f.position));
    out.extend(f.rotation.components());
}

#[test]
fn chrono_static_frames() {
    let rows = include_str!("core-frame.csv").lines();
    assert_eq!(rows.clone().count(), 8);
    for (case, row) in rows.enumerate() {
        let data: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(data.len(), 126);
        let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
        let frame = |i: usize| Frame {
            position: v(i),
            rotation: Quat::from_scalar_vector(data[i + 3], v(i + 4)),
        };
        let a = frame(0);
        let b = frame(7);
        let point = v(14);
        let wrench = Wrench {
            force: v(17),
            torque: v(20),
        };
        let matrix = a.rotation_matrix().unwrap();
        let (angle, axis) = a.rotation.angle_axis().unwrap();
        let mut out = matrix.0.as_flattened().to_vec();
        out.push(angle);
        out.extend(xyz(axis));
        append_pose(
            &mut out,
            Frame::from_rotation_matrix(a.position, matrix).unwrap(),
        );
        append_pose(
            &mut out,
            Frame::from_angle_axis(a.position, data[26], v(23)).unwrap(),
        );
        for value in [
            a * point,
            a.inverse_transform_point(point),
            a.transform_direction(point),
            a.inverse_transform_direction(point),
        ] {
            out.extend(xyz(value));
        }
        for w in [
            a.transform_wrench(wrench),
            a.inverse_transform_wrench(wrench),
        ] {
            out.extend(xyz(w.force));
            out.extend(xyz(w.torque));
        }
        for f in [
            a * b,
            a.then(b),
            a.inverse_transform_frame(b),
            a.inverse(),
            point * a,
            b.rotation * a,
        ] {
            append_pose(&mut out, f);
        }
        out.extend((a * b.rotation).components());
        out.extend([a == b, a.equals_within(b, 0.25)].map(|x| f64::from(u8::from(x))));
        assert_eq!(out.len(), data.len() - 27);
        for (j, (&x, &expected)) in out.iter().zip(&data[27..]).enumerate() {
            assert!(
                (x - expected).abs() < 1e-13,
                "case {case}, output {j}: {x} vs {expected}"
            );
        }
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-13, "{a:?} vs {b:?}");
}

#[test]
fn wrench_origin_and_power_are_consistent_across_a_chain() {
    let a = Frame::from_angle_axis(Vec3::new(2., -1., 4.), 0.47, Vec3::Y).unwrap();
    let b = Frame::from_angle_axis(Vec3::new(-3., 1., 2.), -1.23, Vec3::Z).unwrap();
    let pose = a * b;
    let point = Vec3::new(0.75, 1., -2.);
    let force = Vec3::new(1., -2., 0.5);
    let couple = Vec3::new(0.375, -1., 2.);
    let local = Wrench {
        force,
        torque: point.cross(force) + couple,
    };
    let world = pose.transform_wrench(local);
    near(world.force, pose.transform_direction(force));
    near(
        world.torque,
        (pose * point).cross(world.force) + pose.transform_direction(couple),
    );
    let chained = a.transform_wrench(b.transform_wrench(local));
    near(chained.force, world.force);
    near(chained.torque, world.torque);
    let back = pose.inverse_transform_wrench(world);
    near(back.force, force);
    near(back.torque, local.torque);
    // Same rigid velocity field expressed at the two origins.
    let omega = Vec3::new(2., 1., 0.5);
    let velocity = Vec3::new(-2., 1., 3.);
    let world_power = world.force.dot(velocity) + world.torque.dot(omega);
    let local_velocity = pose.inverse_transform_direction(velocity + omega.cross(pose.position));
    let local_power =
        force.dot(local_velocity) + local.torque.dot(pose.inverse_transform_direction(omega));
    assert!((world_power - local_power).abs() < 1e-13);
}

#[test]
fn relative_offsets_and_checked_rotation_inputs() {
    let p = Vec3::new(1e15, -1e15, 1e15);
    let a = Frame::from_angle_axis(p, -0.61, Vec3::X).unwrap();
    let delta = Vec3::new(0.25, -0.5, 0.125);
    let b = a.translated(delta);
    let relative = a.inverse_transform_frame(b);
    near(relative.position, a.inverse_transform_direction(delta));
    assert!((a * relative).equals_within(b, 1e-12));
    assert_eq!(a.then(b), b * a);
    assert!(!a.equals_within(a, 0.));
    assert!(!a.equals_within(
        Frame {
            rotation: -a.rotation,
            ..a
        },
        1e-10
    ));
    assert!(Frame::from_angle_axis(p, 1., Vec3::ZERO).is_none());
    assert!(Frame::from_angle_axis(Vec3::X * f64::MAX, f64::NAN, Vec3::Y).is_none());
    assert!(Frame::from_rotation_matrix(p, Matrix33::scale(-1.)).is_none());
    assert!(
        Frame::from_rotation_matrix(Vec3::new(f64::NAN, 0., 0.), Matrix33::scale(1.)).is_none()
    );
}
