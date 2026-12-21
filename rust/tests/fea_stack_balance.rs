//! A closed, off-center impact exercises all three contact families at once.
use chrono_rs::{
    fea::{Mesh, Projection, RigidMesh, RigidTriangleHistory, SurfaceMaterial},
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

fn plate(scale: f64, z: f64, mass: f64) -> RigidMesh {
    RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.) * scale,
            Vec3::new(2., -1., 0.) * scale,
            Vec3::new(-1., 2., 0.) * scale,
        ],
        faces: vec![[0, 1, 2]],
        mass,
        inertia: Vec3::new(4., 4., 4.),
        position: Vec3::Z * z,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn momentum(mesh: &Mesh, plates: &[RigidMesh]) -> (Vec3, Vec3) {
    let mut linear = Vec3::ZERO;
    let mut angular = Vec3::ZERO;
    for i in 0..6 {
        let node = mesh.node(i).unwrap();
        let p = node.velocity * node.mass;
        linear += p;
        angular += node.position.cross(p);
    }
    for body in plates {
        let p = body.velocity * body.mass;
        linear += p;
        // The plates have isotropic inertia and store spin in local coordinates.
        angular +=
            body.position.cross(p) + body.rotation.rotate(body.angular_velocity * body.inertia.x);
    }
    (linear, angular)
}

fn impact(restitution: f64, threshold: f64) -> f64 {
    let mut mesh = Mesh::new(Vec3::ZERO);
    // Each layer is a free triangle. Offset the upper one to load the
    // interior of the lower face, so the reaction must distribute to its nodes.
    for (base, shift) in [(0, Vec3::ZERO), (3, Vec3::new(0.03125, 0.03125, 0.0625))] {
        for p in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25] {
            mesh.add_node(p + shift + Vec3::Z * 0.125, false).unwrap();
        }
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            mesh.add_bar(base + a, base + b, 0.25, 16., 400., 0.)
                .unwrap();
        }
    }

    let mut plates = [plate(2., -0.1875, 8.), plate(1., 0., 12.)];
    plates[0].velocity = Vec3::Z;
    let (initial_p, initial_l) = momentum(&mesh, &plates);
    let contacts = mesh
        .step_rigid_stack(
            1. / 128.,
            &mut plates,
            &[[0, 1, 2], [3, 4, 5]],
            [3. / 32., 1. / 32.],
            [1. / 64., 1. / 128.],
            &[SurfaceMaterial {
                friction: 0.,
                restitution,
            }; 3],
            threshold,
            Projection {
                stabilization: 0.75,
                max_recovery_speed: 1.,
                solver: ChronoPsor {
                    max_iterations: 12,
                    ..ChronoPsor::default()
                },
            },
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();

    assert!(contacts.pairs.iter().any(|hit| hit.force.norm() > 1e-6));
    assert!(contacts
        .surface
        .rigid
        .iter()
        .any(|(_, hit)| hit.force.norm() > 1e-6));
    assert!(contacts
        .surface
        .internal
        .iter()
        .any(|(_, f)| f.norm() > 1e-6));
    assert!(mesh.node(3).unwrap().velocity.z > 0.);
    assert!(plates[1].angular_velocity.norm() > 1e-6);

    // Normal impulses on these parallel faces are collinear. No exterior
    // force or couple acts, even when the iterative solve stops early.
    let (p, l) = momentum(&mesh, &plates);
    assert!((p - initial_p).norm() < 1e-11, "linear momentum: {p:?}");
    assert!((l - initial_l).norm() < 1e-11, "angular momentum: {l:?}");
    plates[0].velocity.z
}

#[test]
fn stacked_impact_balances_linear_and_angular_momentum() {
    // Only the bottom pair is closing at impact, at 1 m/s. ChContactNSC
    // tests the outgoing speed strictly against the bounce threshold.
    let settled = impact(0., 0.);
    assert_eq!(impact(0.25, 0.25), settled);
    assert!(impact(0.25, 0.249) < settled - 1e-3);
}
