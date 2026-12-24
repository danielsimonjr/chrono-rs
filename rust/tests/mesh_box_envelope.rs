//! A mesh sweep moves the physical sheet. NSC envelopes widen the search
//! while keeping the witnesses on the sheet and the original sharp box.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

const E: f64 = 1. / 256.;
const HALF: Vec3 = Vec3::new(0.25, 0.125, 0.1875);
const TOL: f64 = 1e-9;

fn scene(sweep: f64, gap: f64, tilt: bool) -> System {
    let face = TriangleMesh::from_obj("v -4 -4 0\nv 4 -4 0\nv 0 4 0\nf 1 2 3").unwrap();
    let mut sheet = Body::new(1., Vec3::ZERO).unwrap();
    // This scene uses no envelope unless a case sets one.
    sheet.collision_envelope = 0.;
    sheet.mesh = Some(CollisionMesh::new(face).unwrap());
    sheet.mesh_sweep_radius = sweep;
    sheet.fixed = true;

    // World Z in box coordinates is (8, 4, -1)/9 after the rotation.
    let support = if tilt { 43. / 144. } else { HALF.z };
    let mut block = Body::cuboid(2., (support + sweep + gap) * Vec3::Z, 2. * HALF).unwrap();
    // This scene uses no envelope and no margin unless a case sets one.
    (block.collision_envelope, block.mesh_box_margin) = (0., 0.);
    if tilt {
        block.orientation = Quat::new(2. / 3., 1. / 3., -2. / 3., 0.);
    }
    let mut world = System::new(Vec3::ZERO);
    world.set_spring_damper();
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.add_body(sheet);
    world.add_body(block);
    world
}

fn witnesses(world: &mut System, sweep: f64, gap: f64, tilt: bool) {
    let block = world.body(1).unwrap();
    let frame = Frame::new(block.position, block.orientation);
    let hits = world.contacts().unwrap();
    assert!(!hits.is_empty());
    let mut deepest = f64::INFINITY;
    for hit in hits {
        let c = hit.contact;
        assert_eq!((hit.a, hit.b), (0, 1));
        assert!((c.normal - Vec3::Z).norm() < TOL, "{c:?}");
        assert!((c.point_a.z - sweep).abs() < TOL, "{c:?}");
        assert!((c.point_b - c.point_a - c.depth * c.normal).norm() < TOL);
        let p = frame.inverse_transform_point(c.point_b);
        let outside = (p.x.abs() - HALF.x)
            .max(p.y.abs() - HALF.y)
            .max(p.z.abs() - HALF.z);
        assert!(outside.abs() < TOL, "off the sharp box: {p:?}");
        if tilt && (c.depth - gap).abs() < TOL {
            assert!((p - Vec3::new(-HALF.x, -HALF.y, HALF.z)).norm() < TOL);
        }
        deepest = deepest.min(c.depth);
    }
    assert!((deepest - gap).abs() < TOL, "{hits:?}");
}

#[test]
fn envelopes_preserve_sharp_face_and_corner_support() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        for sweep in [0., 4. * E] {
            for tilt in [false, true] {
                let mut world = scene(sweep, E, tilt);
                world.joint_solver = solver;
                world.body_mut(0).unwrap().collision_envelope = E / 2.;
                world.body_mut(1).unwrap().collision_envelope = 1.5 * E;
                assert!(world.contacts().unwrap().is_empty());
                assert!(world.set_nsc(Some(Nsc::default())));
                witnesses(&mut world, sweep, E, tilt);
            }
        }
    }
}

#[test]
fn mesh_sweep_produces_physical_overlap_and_inclusive_bb_tangency() {
    let sweep = 4. * E;
    for tilt in [false, true] {
        let mut world = scene(sweep, -E, tilt);
        witnesses(&mut world, sweep, -E, tilt);
        assert!(world.set_nsc(Some(Nsc::default())));
        for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
            world.joint_solver = solver;
            witnesses(&mut world, sweep, -E, tilt);
        }
    }
    let mut world = scene(sweep, 0., false);
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc::default())));
    witnesses(&mut world, sweep, 0., false);
}

#[test]
fn vertex_to_edge_uses_euclidean_distance_even_at_a_large_offset() {
    let mesh =
        CollisionMesh::new(TriangleMesh::from_obj("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3").unwrap())
            .unwrap();
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        for origin in [Vec3::ZERO, Vec3::new(1e6, -2e6, 3e6)] {
            let mut world = System::new(Vec3::ZERO);
            world.set_spring_damper();
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            world.joint_solver = solver;
            assert!(world.set_nsc(Some(Nsc::default())));
            let mut sheet = Body::new(1., origin).unwrap();
            // This scene uses no envelope unless a case sets one.
            sheet.collision_envelope = 0.;
            sheet.fixed = true;
            sheet.mesh = Some(mesh.clone());
            sheet.mesh_sweep_radius = 4. * E;
            world.add_body(sheet);
            let offset = Vec3::new(-3. * E, -4. * E, 0.);
            let position = origin + offset - Vec3::new(HALF.x, HALF.y, 0.);
            let mut block = Body::cuboid(1., position, 2. * HALF).unwrap();
            // This scene uses no envelope and no margin unless a case sets one.
            (block.collision_envelope, block.mesh_box_margin) = (0., 0.);
            block.collision_envelope = 0.5 * E;
            let id = world.add_body(block);
            // The expanded AABBs overlap but the actual gap exceeds the envelope.
            assert!(world.contacts().unwrap().is_empty());
            world.body_mut(id).unwrap().collision_envelope = 2. * E;
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 1);
            let c = hits[0].contact;
            assert!((c.depth - E).abs() < TOL);
            assert!((c.normal - offset.normalized()).norm() < TOL);
            assert!((c.point_b - origin - offset).norm() < TOL);
            assert!((c.point_a - origin - 0.8 * offset).norm() < TOL);
        }
    }
}

#[test]
fn penetrating_support_is_invariant_under_common_translation() {
    let probe = |shift: Vec3| {
        let mut world = scene(0., -E, false);
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc::default())));
        for id in 0..2 {
            world.body_mut(id).unwrap().position += shift;
        }
        world.contacts().unwrap()[0].contact
    };
    let delta = Vec3::new(1e6, -2e6, 3e6);
    let a = probe(Vec3::ZERO);
    let b = probe(delta);
    assert!((a.point_b - (b.point_b - delta)).norm() < TOL);
    assert_eq!(a.depth, b.depth);
    assert_eq!(a.normal, b.normal);
}
