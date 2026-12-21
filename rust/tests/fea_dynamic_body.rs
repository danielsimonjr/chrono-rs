//! A loaded ChBody constrained to three flexible tetrahedral supports.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{DynamicBody, FrameLink, StaticBody},
};

#[test]
fn implicit_body_motion_and_node_reactions_match_chrono() {
    const DT: f64 = 1. / 128.;
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.set_corotated(true);
    let mut links = Vec::new();
    for offset in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
            .map(|p| mesh.add_node(offset + p, p != Vec3::Z).unwrap());
        mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
        links.push((
            0,
            FrameLink {
                node: ids[3],
                frame: Frame::new(offset, Quat::IDENTITY),
                axes: [true; 3],
            },
        ));
    }
    let load = Vec3::new(1., 2., -0.5);
    let mut bodies = [DynamicBody {
        body: StaticBody {
            frame: Frame::new(Vec3::Z, Quat::IDENTITY),
            mass: 2.,
            force: load,
            torque: Vec3::ZERO,
        },
        inertia: Vec3::new(1., 2., 3.),
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }];
    let mut rows = include_str!("fea-dynamic-body.csv").lines();
    for step in 1..=32 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 51);
        assert_eq!(row[0], step as f64);
        let check = |column: usize, value: Vec3, tolerance: f64| {
            let expected = Vec3::new(row[column], row[column + 1], row[column + 2]);
            assert!(
                (value - expected).norm() < tolerance,
                "step {step}, column {column}: {value:?} vs {expected:?}"
            );
        };
        let incoming = bodies[0].body.frame;
        let velocity = bodies[0].velocity;
        let omega = bodies[0].angular_velocity;
        let arms =
            [3, 7, 11].map(|id| incoming.inverse_transform_point(mesh.node(id).unwrap().position));
        let reactions = mesh.step_chrono_bodies(DT, &mut bodies, &links).unwrap();
        assert_eq!(mesh.time(), row[1]);
        assert_eq!(reactions.len(), 3);
        let body = &bodies[0];
        let frame = body.body.frame;
        check(2, frame.position, 1e-11);
        assert!((frame.rotation.w - row[5]).abs() < 1e-11);
        check(6, frame.rotation.vector(), 1e-11);
        check(9, body.velocity, 1e-10);
        check(12, body.angular_velocity, 1e-10);

        // Chrono assembles each constraint Jacobian in the incoming frame.
        let momentum = |w: Vec3| Vec3::new(w.x, 2. * w.y, 3. * w.z);
        let mut force = load;
        let mut moment = -omega.cross(momentum(omega));
        for (i, (_, link)) in links.iter().enumerate() {
            let tip = mesh.node(link.node).unwrap();
            let local = incoming.rotation.conjugate().rotate(reactions[i]);
            check(15 + 3 * i, tip.position, 1e-11);
            check(24 + 3 * i, tip.velocity, 1e-10);
            check(33 + 3 * i, local, 1e-9);
            check(42 + 3 * i, reactions[i], 1e-9);
            force -= reactions[i];
            moment -= arms[i].cross(local);
        }
        assert!(((body.velocity - velocity) * 2. - force * DT).norm() < 1e-12);
        assert!((momentum(body.angular_velocity - omega) - moment * DT).norm() < 1e-12);
    }
    assert!(rows.next().is_none());
}
