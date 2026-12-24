//! ChBodyAuxRef collision shapes live in REF. Contact loads and point
//! velocities use the center of mass, even for frictionless spheres.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};
use std::f64::consts::FRAC_PI_2;

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} != {b:?}");
}

// World REF axes are Y, Z, X. In particular the cylinder axis and
// triangle normal both point along world X, while the COM is below REF in Y.
fn place(mut body: Body, origin: Vec3, offset: f64) -> Body {
    body.position = origin - Vec3::Y * offset;
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    body.reference_to_com = Frame::new(Vec3::X * offset, Quat::from_axis_angle(Vec3::X, FRAC_PI_2));
    body
}

fn sheet() -> Body {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.fixed = true;
    let face = TriangleMesh::from_obj("v -1 -1 0\nv 1 -1 0\nv 0 1 0\nf 1 2 3").unwrap();
    body.mesh = Some(CollisionMesh::new(face).unwrap());
    place(body, Vec3::ZERO, 10.)
}

#[test]
fn translated_and_rotated_primitives_update_the_sweep() {
    let mut sphere = Body::new(1., Vec3::ZERO).unwrap();
    sphere.radius = 1.;
    for shape in [
        sphere,
        Body::cuboid(1., Vec3::ZERO, Vec3::new(0.25, 0.5, 2.)).unwrap(),
        Body::capsule(1., Vec3::ZERO, 0.25, 1.5).unwrap(),
        Body::cylinder(1., Vec3::ZERO, 0.25, 2.).unwrap(),
    ] {
        let mut world = System::default();
        world.set_spring_damper();
        // This test checks the analytic contact path, not the Bullet default.
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        let mut probe = Body::new(1., Vec3::X * 1.125).unwrap();
        probe.radius = 0.25;
        world.add_body(place(shape, Vec3::ZERO, 8.));
        world.add_body(probe);
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 1);
        let hit = hits[0];
        let c = hit.contact;
        let sign = if hit.a == 0 { 1. } else { -1. };
        near(c.normal, Vec3::X * sign);
        near(if hit.a == 0 { c.point_a } else { c.point_b }, Vec3::X);
        assert!((c.depth + 0.125).abs() < 1e-12);

        world.body_mut(0).unwrap().reference_to_com = Frame::IDENTITY;
        assert!(world.contacts().unwrap().is_empty());
    }
}

#[test]
fn swept_mesh_pair_uses_both_reference_frames() {
    let mut floor = sheet();
    floor.mesh_sweep_radius = 1. / 32.;
    let mut probe = Body::new(1., Vec3::ZERO).unwrap();
    let tip =
        TriangleMesh::from_obj("v 0 0 0\nv -0.25 0.25 0.5\nv 0.25 0.25 0.5\nf 1 2 3").unwrap();
    probe.mesh = Some(CollisionMesh::new(tip).unwrap());
    probe.mesh_sweep_radius = 3. / 32.;
    let mut world = System::default();
    world.set_spring_damper();
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.add_body(floor);
    world.add_body(place(probe, Vec3::X * (3. / 32.), -6.));
    let hits = world.contacts().unwrap();
    assert_eq!(hits.len(), 1);
    let hit = hits[0];
    let c = hit.contact;
    let (lower, upper) = if hit.a == 0 {
        (c.point_a, c.point_b)
    } else {
        (c.point_b, c.point_a)
    };
    near(lower, Vec3::X / 32.);
    near(upper, Vec3::ZERO);
    assert!((c.depth + 1. / 32.).abs() < 1e-12);
}

#[test]
fn spinning_offset_sphere_drives_normal_force_and_com_moment() {
    let dt = 0.001;
    for solver in [
        None,
        Some(Solver::Psor),
        Some(Solver::BarzilaiBorweinContact),
    ] {
        let mut world = System::default();
        world.set_spring_damper();
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        world.contact_stiffness = 64.;
        world.contact_damping = 3.;
        let mut probe = place(Body::new(1., Vec3::ZERO).unwrap(), Vec3::X * 0.375, 2.);
        probe.radius = 0.5;
        probe.angular_velocity = Vec3::Z * 0.5;
        world.add_body(sheet());
        world.add_body(probe);
        let expected = if let Some(solver) = solver {
            world.joint_solver = solver;
            assert!(world.set_nsc(Some(Nsc {
                friction: 0.,
                recovery: 0.,
                restitution: 0.,
                ..Nsc::default()
            })));
            // A 1 m/s closing speed from spin alone, inverse effective
            // mass 1/m + lever^2 / Izz = 5, no rebound or recovery.
            0.2 / dt
        } else {
            // Linear penalty: 64 N/m times 1/8 m plus 3 Ns/m times 1 m/s.
            11.
        };
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 1);
        near(hits[0].contact.point_a, Vec3::ZERO);
        near(hits[0].contact.point_b, -Vec3::X * 0.125);
        world.step(dt).unwrap();
        let sphere = world.contact_load(1).unwrap();
        let wall = world.contact_load(0).unwrap();
        near(sphere.force, Vec3::X * expected);
        near(sphere.torque, -Vec3::Z * (2. * expected));
        near(wall.force, -sphere.force);
        near(wall.torque, Vec3::Z * (10. * expected));
        let body = world.body(1).unwrap();
        near(body.velocity, Vec3::X * (expected * dt));
        near(body.angular_velocity, Vec3::Z * (0.5 - 2. * expected * dt));
    }
}
