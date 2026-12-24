//! Two rigid bodies transmit load through one free XYZ node.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{FrameLink, StaticBody},
};

const TOL: f64 = 1e-10;
const JOINT: Vec3 = Vec3::new(0., 2., 0.);
const CYCLE: Quat = Quat::new(0.5, 0.5, 0.5, 0.5);
type Attachment = (usize, FrameLink);

fn scene() -> (Mesh, [StaticBody; 2], Vec<Attachment>) {
    let mut mesh = Mesh::default();
    for p in [
        Vec3::ZERO,
        Vec3::X * 2.,
        Vec3::Y * 3.,
        JOINT + Vec3::Y * 2.,
        JOINT + Vec3::Z * 3.,
    ] {
        mesh.add_node(p, true).unwrap();
    }
    mesh.add_node_with_mass(JOINT + Vec3::Z * 0.25, false, 1.)
        .unwrap();
    mesh.step(0.125).unwrap();
    mesh.set_velocity(5, Vec3::Y).unwrap();
    mesh.set_load(5, Vec3::new(-1., 4., 2.)).unwrap();
    mesh.gravity = -Vec3::Z * 6.;

    let bodies = [
        StaticBody {
            // Normalization of this quaternion must also roll back on error.
            frame: Frame {
                position: -Vec3::X * 0.125,
                rotation: Quat::new(2., 0., 0., 0.),
            },
            mass: 3.,
            force: Vec3::new(-2., 7., 8.),
            torque: Vec3::new(36., -8., 12.),
        },
        StaticBody {
            frame: Frame::new(
                JOINT + Vec3::X * 0.125,
                CYCLE * Quat::from_axis_angle(Vec3::new(1., 2., -1.), 0.125),
            ),
            mass: 2.,
            force: Vec3::new(5., -3., 4.),
            torque: Vec3::new(6., -9., 4.),
        },
    ];
    // Each body has a 3-2-1 support. The second body's first support
    // is node 5, also attached to the first body at local (0, 2, 0).
    let link = |node, position, axes| FrameLink {
        node,
        frame: Frame::new(position, Quat::IDENTITY),
        axes,
    };
    let a = |node| link(node, Vec3::ZERO, [true; 3]);
    let b = |node| link(node, Vec3::X * 2., [false, true, true]);
    let c = |node| link(node, Vec3::Y * 3., [false, false, true]);
    let links = vec![
        (1, c(4)),
        (0, link(5, JOINT, [true; 3])),
        (1, a(5)),
        (0, b(1)),
        (1, b(3)),
        (0, c(2)),
        (0, a(0)),
    ];
    (mesh, bodies, links)
}

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 5. * TOL,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn interleaved_links_balance_each_body_and_the_shared_point_mass() {
    let (mut mesh, mut bodies, links) = scene();
    // Body 1 exerts (10,-3,-11) N on node 5. Including the point's
    // (-1,4,-4) N net load, body 0 must supply (-9,-1,15) N there.
    // Its lever of 2 Y accounts for (30,0,18) N m of body 0's moment.
    let expected = [
        Vec3::new(-3., 0., 0.),
        Vec3::new(-9., -1., 15.),
        Vec3::new(10., -3., -11.),
        Vec3::new(0., -3., 4.),
        Vec3::new(-2., 0., 3.),
        Vec3::new(0., 0., 2.),
        Vec3::new(7., 11., -31.),
    ];
    let initial = bodies;
    let (count, forces) = mesh
        .solve_static_bodies(&mut bodies, &links, 100, TOL)
        .unwrap();
    assert!(count > 1);
    assert_eq!(forces.len(), links.len());
    let tip = mesh.node(5).unwrap();
    close(tip.position, JOINT);
    assert_eq!(tip.velocity, Vec3::ZERO);
    assert_eq!(mesh.time(), 0.125);
    let mut point_force = tip.load + mesh.gravity * tip.mass;
    let mut force = initial.map(|b| b.force + mesh.gravity * b.mass);
    let mut torque = initial.map(|b| b.torque);
    for ((&(id, link), reaction), target) in links.iter().zip(forces).zip(expected) {
        close(reaction, target);
        let point = mesh.node(link.node).unwrap().position;
        let frame = bodies[id].frame;
        close(frame.transform_point(link.frame.position), point);
        force[id] -= reaction;
        torque[id] -= (point - frame.position).cross(reaction);
        if link.node == 5 {
            point_force += reaction;
        }
    }
    close(point_force, Vec3::ZERO);
    for (id, target) in [Frame::IDENTITY, Frame::new(JOINT, CYCLE)]
        .into_iter()
        .enumerate()
    {
        close(force[id], Vec3::ZERO);
        close(torque[id], Vec3::ZERO);
        close(bodies[id].frame.position, target.position);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            close(
                bodies[id].frame.rotation.rotate(axis),
                target.rotation.rotate(axis),
            );
        }
        let loads = |body: StaticBody| (body.mass, body.force, body.torque);
        assert_eq!(loads(bodies[id]), loads(initial[id]));
    }
}

fn rejected(mesh: &mut Mesh, bodies: &mut [StaticBody], links: &[Attachment], budget: usize) {
    let before = mesh.clone();
    let poses_and_loads = bodies.to_vec();
    assert!(mesh
        .solve_static_bodies(bodies, links, budget, TOL)
        .is_err());
    assert_eq!(&*bodies, poses_and_loads.as_slice());
    assert_eq!(mesh.time(), before.time());
    assert_eq!(mesh.gravity, before.gravity);
    for id in 0..6 {
        let a = mesh.node(id).unwrap();
        let b = before.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.mass, a.reference, a.fixed),
            (b.mass, b.reference, b.fixed)
        );
    }
}

#[test]
fn failure_in_the_second_body_preserves_all_poses_and_mesh_state() {
    let (mut mesh, mut bodies, links) = scene();
    rejected(&mut mesh, &mut [], &[], 100);
    rejected(&mut mesh, &mut bodies, &links, 1);
    bodies[1].mass = 0.;
    rejected(&mut mesh, &mut bodies, &links, 100);
    bodies[1].mass = 2.;
    // Removing the first entry leaves body 1 free to turn about local X.
    rejected(&mut mesh, &mut bodies, &links[1..], 100);
    for id in [2, usize::MAX] {
        let mut invalid = links.clone();
        invalid[4].0 = id;
        rejected(&mut mesh, &mut bodies, &invalid, 100);
    }
    // The same node can belong to two bodies, but a single body cannot
    // split its node's three constraints across two otherwise valid links.
    let mut split = links.clone();
    split[2].1.axes = [true, false, false];
    split.push((
        1,
        FrameLink {
            axes: [false, true, true],
            ..links[2].1
        },
    ));
    rejected(&mut mesh, &mut bodies, &split, 100);
    mesh.solve_static_bodies(&mut bodies, &links, 100, TOL)
        .unwrap();
    close(mesh.node(5).unwrap().position, JOINT);
}
