//! World reactions at body-local frame attachments in nonlinear equilibrium.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{FrameLink, StaticBody},
};

const TOL: f64 = 1e-10;
const CENTER: Vec3 = Vec3::new(2., -1., 0.5);
// Cyclic permutation of the axes X -> Y -> Z -> X.
const CYCLE: Quat = Quat::new(0.5, 0.5, 0.5, 0.5);

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 5. * TOL,
        "{actual:?} vs {expected:?}"
    );
}

fn supported_body() -> (Mesh, StaticBody, [FrameLink; 3]) {
    let mut mesh = Mesh::new(-Vec3::Z * 6.);
    for p in [CENTER, CENTER + Vec3::Y * 2., CENTER + Vec3::Z * 3.] {
        mesh.add_node(p, true).unwrap();
    }
    let body = StaticBody {
        frame: Frame::new(CENTER, CYCLE),
        mass: 2.,
        force: Vec3::new(5., -3., 4.),
        torque: Vec3::new(6., -9., 4.),
    };
    let links = [
        FrameLink {
            node: 0,
            frame: Frame::IDENTITY,
            axes: [true; 3],
        },
        FrameLink {
            node: 1,
            frame: Frame::new(Vec3::X * 2., CYCLE),
            axes: [true, true, false],
        },
        FrameLink {
            node: 2,
            frame: Frame::new(Vec3::Y * 3., CYCLE),
            axes: [false, true, false],
        },
    ];
    (mesh, body, links)
}

fn rejected(mesh: &mut Mesh, body: &mut StaticBody, links: &[FrameLink], budget: usize, tol: f64) {
    let before = mesh.clone();
    let loads = (body.mass, body.force, body.torque);
    let pose = body.frame;
    assert!(mesh.solve_static_body(body, links, budget, tol).is_err());
    assert_eq!(body.frame, pose);
    assert_eq!((body.mass, body.force, body.torque), loads);
    assert_eq!(mesh.time(), before.time());
    let mut id = 0;
    while let Some(b) = before.node(id) {
        let a = mesh.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.reference, a.mass, a.fixed),
            (b.reference, b.mass, b.fixed)
        );
        id += 1;
    }
    assert!(mesh.node(id).is_none());
}

#[test]
fn three_two_one_supports_balance_body_weight_and_torque_after_reorientation() {
    let (mut mesh, mut body, [a, b, c]) = supported_body();
    let links = [c, a, b];
    body.frame = Frame::new(
        CENTER + Vec3::new(0.125, -0.25, 0.0625),
        CYCLE * Quat::from_axis_angle(Vec3::new(1., 2., -1.), 0.125),
    );
    rejected(&mut mesh, &mut body, &links, 1, TOL);
    let (count, forces) = mesh.solve_static_body(&mut body, &links, 100, TOL).unwrap();
    assert!(count > 1);
    close(body.frame.position, CENTER);
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        close(body.frame.rotation.rotate(axis), CYCLE.rotate(axis));
    }
    // B can carry X and Z, C only X. Thus 2 Y × B + 3 Z × C equals
    // (6, -9, 4) and A carries the balance of the net (5, -3, -8) N.
    assert_eq!(forces.len(), 3);
    close(forces[0], Vec3::new(-3., 0., 0.));
    close(forces[1], Vec3::new(10., -3., -11.));
    close(forces[2], Vec3::new(-2., 0., 3.));
    let mut force = body.force + mesh.gravity * body.mass;
    let mut torque = body.torque;
    for (link, reaction) in links.iter().zip(forces) {
        let node = mesh.node(link.node).unwrap();
        assert_eq!(node.position, node.reference);
        close(
            body.frame.transform_point(link.frame.position),
            node.position,
        );
        force -= reaction;
        torque -= (node.position - body.frame.position).cross(reaction);
    }
    close(force, Vec3::ZERO);
    close(torque, Vec3::ZERO);
}

#[test]
fn bar_extension_at_a_movable_node_balances_the_applied_moment() {
    let mut mesh = Mesh::default();
    let tip = Vec3::Y * 3.;
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X * 2., true).unwrap();
    mesh.add_node(tip - Vec3::Z * 0.25, false).unwrap();
    mesh.add_node(tip - Vec3::Z * 1.25, true).unwrap();
    mesh.add_bar(3, 2, 1., 2., 16., 0.).unwrap();
    mesh.step(0.125).unwrap();
    mesh.set_velocity(2, Vec3::X).unwrap();
    let mut body = StaticBody {
        frame: Frame::IDENTITY,
        mass: 1.,
        force: Vec3::ZERO,
        torque: Vec3::X * 12.,
    };
    let links = [
        FrameLink {
            node: 0,
            frame: Frame::IDENTITY,
            axes: [true; 3],
        },
        FrameLink {
            node: 1,
            frame: Frame::new(Vec3::X * 2., Quat::IDENTITY),
            axes: [false, true, true],
        },
        FrameLink {
            node: 2,
            frame: Frame::new(tip, Quat::IDENTITY),
            axes: [true; 3],
        },
    ];
    rejected(&mut mesh, &mut body, &links[..2], 100, TOL);
    let (_, forces) = mesh.solve_static_body(&mut body, &links, 100, TOL).unwrap();
    // 12 N m at a 3 m arm requires 4 N, stretching the 16 N/m bar by 1/4 m.
    close(forces[0], -Vec3::Z * 4.);
    close(forces[1], Vec3::ZERO);
    close(forces[2], Vec3::Z * 4.);
    close(mesh.node(2).unwrap().position, tip);
    close(body.frame.transform_point(tip), tip);
    assert!((mesh.bar_state(0).unwrap().force - 4.).abs() < TOL);
    assert_eq!(mesh.node(2).unwrap().velocity, Vec3::ZERO);
    assert_eq!(mesh.time(), 0.125);
}

#[test]
fn missing_or_dependent_supports_and_invalid_inputs_leave_both_states_unchanged() {
    let (mut mesh, mut body, links) = supported_body();
    rejected(&mut mesh, &mut body, &[], 100, TOL);
    rejected(&mut mesh, &mut body, &links[..2], 100, TOL);
    // Six rows but no lever arm to resist a world Y torque.
    let mut singular = links;
    singular[2].axes = [false, false, true];
    rejected(&mut mesh, &mut body, &singular, 100, TOL);
    for node in [0, usize::MAX] {
        let mut invalid = links;
        invalid[2].node = node;
        rejected(&mut mesh, &mut body, &invalid, 100, TOL);
    }
    let mut invalid = links;
    invalid[2].axes = [false; 3];
    rejected(&mut mesh, &mut body, &invalid, 100, TOL);
    for mass in [0., -1., f64::INFINITY] {
        body.mass = mass;
        rejected(&mut mesh, &mut body, &links, 100, TOL);
    }
    body.mass = 2.;
    body.frame.rotation = Quat::new(0., 0., 0., 0.);
    rejected(&mut mesh, &mut body, &links, 100, TOL);
    body.frame.rotation = CYCLE;
    body.torque.x = f64::INFINITY;
    rejected(&mut mesh, &mut body, &links, 100, TOL);
    body.torque.x = 6.;
    body.force.z = f64::NEG_INFINITY;
    rejected(&mut mesh, &mut body, &links, 100, TOL);
    body.force.z = 4.;
    for (budget, tol) in [(0, TOL), (100, 0.), (100, f64::NAN)] {
        rejected(&mut mesh, &mut body, &links, budget, tol);
    }
}
