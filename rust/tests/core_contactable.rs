//! `System::contactable` against the historical C++ fixture recorded at `47d2a9b0d1`.
//! Row 2 checks both the pre-#502 velocity and the independent ChFrameMoving result.
//! src/tests/rust/core-contactable.sh checks the current implementation against ChFrameMoving.
use std::sync::Arc;

use chrono_rs::{
    collision::{CollisionShapeType, ShapeGeometry},
    fea::contact::{ContactError, ContactableType},
    geometry::{Capsule, CollisionMesh, Cuboid, Cylinder},
    math::{Frame, Quat, Vec3},
    physics::{Body, BodyContactable, System},
    surface::TriangleMesh,
};

/// Closed forms on values of magnitude up to 40. The largest difference is 2.2e-14.
const TOLERANCE: f64 = 1e-13;
const TABLE: &str = include_str!("core-contactable.csv");

const fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Position, rotation angle and axis, velocity, angular velocity in body axes, mass.
const BODIES: [(Vec3, f64, Vec3, Vec3, Vec3, f64); 5] = [
    (
        v(0.4, -1.1, 0.2),
        0.7,
        v(1., 2., -1.),
        v(0.3, 0., -0.1),
        v(0., 0.2, 0.4),
        5.,
    ),
    (
        v(-0.6, 0.9, 1.3),
        2.1,
        v(-2., 1., 3.),
        v(1.5, -0.7, 0.2),
        v(0.8, -1.9, 2.6),
        2.5,
    ),
    (
        v(0.1, 0.2, -0.3),
        -1.3,
        v(0., 1., 1.),
        v(-0.4, 0.6, 0.9),
        v(-3.1, 0.5, 1.2),
        0.75,
    ),
    (
        v(2., -3., 4.),
        0.4,
        v(1., 0., 0.),
        Vec3::ZERO,
        Vec3::ZERO,
        1.,
    ),
    (
        Vec3::ZERO,
        0.,
        v(0., 0., 1.),
        v(0., 1., 0.),
        v(1., 0., 0.),
        3.,
    ),
];

fn turn(angle: f64, axis: Vec3) -> Quat {
    let (s, c) = (0.5 * angle).sin_cos();
    let a = axis.normalized() * s;
    Quat::new(c, a.x, a.y, a.z)
}

fn world() -> System {
    let mut world = System::default();
    for (k, (position, angle, axis, velocity, omega, mass)) in BODIES.into_iter().enumerate() {
        let mut body = Body::new(mass, position).unwrap();
        body.orientation = turn(angle, axis);
        body.velocity = velocity;
        body.angular_velocity = body.orientation.rotate(omega);
        body.fixed = k == 0;
        body.sleep.asleep = k == 3;
        if k == 2 {
            body.reference_to_com =
                Frame::new(v(0.2, -0.1, 0.35), turn(0.6, v(1., -1., 2.))).inverse();
        }
        world.add_body(body);
    }
    world
}

fn xyz(d: &[f64]) -> Vec3 {
    v(d[0], d[1], d[2])
}

fn list(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn plane(d: &[f64]) -> [Vec3; 3] {
    [xyz(d), xyz(&d[3..]), xyz(&d[6..])]
}

/// The results of one row of the table, in its order.
fn results(c: BodyContactable<'_>, query: usize, d: &[f64]) -> Vec<f64> {
    match query {
        0 => {
            let frame = c.collision_model_frame();
            let q = frame.rotation;
            let mut out = vec![
                f64::from(c.contactable_type().code()),
                c.num_coords_pos() as f64,
                c.num_coords_vel() as f64,
                f64::from(u8::from(c.is_contact_active())),
                c.contactable_mass(),
            ];
            out.extend(list(frame.position));
            out.extend([q.w, q.x, q.y, q.z]);
            out.extend(c.state_block_pos());
            out.extend(c.state_block_vel());
            out
        }
        1 => c
            .increment_state(&c.state_block_pos(), &d[..6])
            .unwrap()
            .to_vec(),
        2 => {
            let (p, x, w) = (xyz(d), &d[3..10], &d[10..16]);
            [
                c.contact_point(p, x),
                c.with_compiled_quirks(true).contact_point_speed(p, x, w),
                c.contact_point_speed(p, x, w),
            ]
            .map(|r| list(r.unwrap()))
            .concat()
        }
        3 => list(c.contact_point_speed_abs(xyz(d)).unwrap()).to_vec(),
        4 => {
            let mut r = vec![0.5; 18];
            c.load_residual_f(xyz(d), xyz(&d[3..]), xyz(&d[6..]), &mut r)
                .unwrap();
            r
        }
        5 => {
            let mut q = vec![7.5; 9];
            let (f, t, p) = (xyz(d), xyz(&d[3..]), xyz(&d[6..]));
            c.compute_q(f, t, p, &d[9..16], &mut q, 2).unwrap();
            q
        }
        6 => {
            let j = c
                .jacobian_for_contact_part(xyz(&d[1..]), plane(&d[4..]), d[0] == 1.)
                .unwrap();
            [j.n, j.u, j.v].concat()
        }
        _ => {
            let j = c
                .jacobian_for_rolling_contact_part(plane(&d[1..]), d[0] == 1.)
                .unwrap();
            [j.n, j.u, j.v].concat()
        }
    }
}

const INPUTS: [usize; 8] = [0, 6, 16, 3, 9, 16, 13, 10];

#[test]
fn every_query_matches_the_compiled_body() {
    let world = world();
    let (mut count, mut worst, mut quirk) = ([0; 8], 0f64, 0f64);
    for line in TABLE.lines() {
        let d: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (body, query) = (d[0] as usize, d[1] as usize);
        let c = world.contactable(body).unwrap();
        assert_eq!(c.physics_item(), body);
        let (inputs, expected) = d[2..].split_at(INPUTS[query]);
        let got = results(c, query, inputs);
        assert_eq!(got.len(), expected.len(), "query {query}");
        for (a, b) in got.iter().zip(expected) {
            worst = worst.max((a - b).abs());
        }
        if query == 2 {
            let e = |k: usize| (expected[k] - expected[k + 3]).abs();
            quirk = quirk.max(e(3)).max(e(4)).max(e(5));
        }
        count[query] += 1;
    }
    assert_eq!(count, [5, 15, 15, 15, 9, 15, 30, 30]);
    // The historical speed differs significantly from the corrected result.
    assert!(quirk > 1., "{quirk}");
    println!("largest error {worst:e}");
    assert!(worst <= TOLERANCE, "{worst:e}");
}

#[test]
fn the_type_is_one_variable_of_six_dofs() {
    let world = world();
    let c = world.contactable(1).unwrap();
    assert_eq!(c.contactable_type(), ContactableType::One6);
    assert!(c.is_contact_active());
    assert!(!world.contactable(0).unwrap().is_contact_active());
    assert!(!world.contactable(3).unwrap().is_contact_active());
}

#[test]
fn user_data_stays_with_its_body() {
    let mut world = world();
    let body = world.body_mut(1).unwrap();
    assert!(!body.has_data());
    assert!(body.user_data::<String>().is_none());
    body.set_user_data(Some(Arc::new("soil".to_string())));
    assert!(body.has_data());
    assert_eq!(*body.user_data::<String>().unwrap(), "soil");
    assert!(body.user_data::<u32>().is_none());
    // The copy constructor of ChBody leaves the data out; a snapshot of the system keeps it, and a step too.
    assert!(!body.clone().has_data());
    let mut copy = world.clone();
    copy.step(1e-3).unwrap();
    assert_eq!(*copy.bodies()[1].user_data::<String>().unwrap(), "soil");
    world.body_mut(1).unwrap().set_user_data(None);
    assert!(!world.bodies()[1].has_data());
    assert!(copy.bodies()[1].has_data());
}

#[test]
fn the_collision_model_holds_the_shape_of_the_body() {
    let mut world = world();
    assert!(world.contactable(4).unwrap().collision_model().is_none());
    let set = |world: &mut System, edit: &dyn Fn(&mut Body)| {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.collision_envelope = 0.0625;
        body.family = 3;
        body.mask = 0xfff7;
        edit(&mut body);
        *world.body_mut(4).unwrap() = body;
        world.contactable(4).unwrap().collision_model()
    };
    let kind = |m: &chrono_rs::collision::CollisionModel| m.shape_instances()[0].shape.kind();
    let sphere = set(&mut world, &|b| b.radius = 0.5).unwrap();
    assert_eq!(kind(&sphere), CollisionShapeType::Sphere);
    assert_eq!(sphere.shape_instances()[0].shape.radius(), Some(0.5));
    assert_eq!(sphere.contactable(), Some(4));
    assert_eq!((sphere.family(), sphere.family_mask()), (3, 0x7ff7));
    assert_eq!((sphere.envelope(), sphere.safe_margin()), (0.0625, 0.01));
    let cuboid = set(&mut world, &|b| {
        b.cuboid = Cuboid::new(v(1., 2., 3.));
        b.mesh_box_margin = 0.03125;
    })
    .unwrap();
    assert_eq!(kind(&cuboid), CollisionShapeType::Box);
    assert_eq!(cuboid.bounding_box(true).max, v(0.5, 1., 1.5));
    assert_eq!(cuboid.safe_margin(), 0.03125);
    let capsule = set(&mut world, &|b| b.capsule = Capsule::new(0.25, 1.)).unwrap();
    assert_eq!(kind(&capsule), CollisionShapeType::Capsule);
    let cylinder = set(&mut world, &|b| {
        b.cylinder = Cylinder::new(0.25, 1.);
        b.mesh_cylinder_margin = 0.015625;
    })
    .unwrap();
    assert_eq!(kind(&cylinder), CollisionShapeType::Cylinder);
    assert_eq!(cylinder.safe_margin(), 0.015625);
    let mesh = set(&mut world, &|b| {
        let surface = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]);
        b.mesh = CollisionMesh::new(surface.unwrap());
        b.mesh_sweep_radius = 0.125;
    })
    .unwrap();
    assert_eq!(kind(&mesh), CollisionShapeType::TriangleMesh);
    let ShapeGeometry::TriangleMesh { mesh, radius, .. } =
        mesh.shape_instances()[0].shape.geometry()
    else {
        panic!("not a mesh");
    };
    assert_eq!((mesh.as_ref().unwrap().faces().len(), *radius), (1, 0.125));
    // ChCollisionModel has the families 0 to 14.
    let refused = set(&mut world, &|b| {
        b.radius = 0.5;
        b.family = 15;
    });
    assert!(refused.is_none());
}

#[test]
fn invalid_queries_are_rejected() {
    let world = world();
    assert!(world.contactable(5).is_none());
    let c = world.contactable(1).unwrap();
    let (x, w) = (c.state_block_pos(), c.state_block_vel());
    let nan = v(f64::NAN, 0., 0.);
    let huge = v(1e200, 1e200, 0.);
    assert_eq!(c.increment_state(&x[..6], &w), Err(ContactError::Length));
    assert_eq!(
        c.increment_state(&x, &[f64::NAN; 6]),
        Err(ContactError::NonFinite)
    );
    assert_eq!(c.contact_point(nan, &x), Err(ContactError::NonFinite));
    assert_eq!(c.contact_point(Vec3::X, &w), Err(ContactError::Length));
    let fast = [0., 0., 0., 1e200, 1e200, 1e200];
    assert_eq!(
        c.contact_point_speed(huge, &x, &fast),
        Err(ContactError::NonFinite)
    );
    assert_eq!(
        c.contact_point_speed(Vec3::X, &x, &x),
        Err(ContactError::Length)
    );
    assert_eq!(c.contact_point_speed_abs(nan), Err(ContactError::NonFinite));
    let axes = [Vec3::X, Vec3::Y, nan];
    assert!(c.jacobian_for_contact_part(Vec3::ZERO, axes, true).is_err());
    assert!(c.jacobian_for_rolling_contact_part(axes, true).is_err());
    // The second active body has offset 6: 11 entries are too short, and nothing is written.
    let mut r = vec![1.; 5];
    assert_eq!(
        c.load_residual_f(Vec3::X, Vec3::ZERO, Vec3::ZERO, &mut r),
        Err(ContactError::Index)
    );
    let mut r = vec![1.; 12];
    let two = world.contactable(2).unwrap();
    assert_eq!(
        two.load_residual_f(huge, Vec3::ZERO, huge, &mut r),
        Err(ContactError::NonFinite)
    );
    assert_eq!(
        two.load_residual_f(Vec3::X, Vec3::ZERO, Vec3::ZERO, &mut r[..11]),
        Err(ContactError::Index)
    );
    for inactive in [0, 3] {
        let c = world.contactable(inactive).unwrap();
        assert_eq!(
            c.load_residual_f(Vec3::X, Vec3::ZERO, Vec3::ZERO, &mut r),
            Err(ContactError::Index)
        );
    }
    assert_eq!(
        c.compute_q(Vec3::X, Vec3::ZERO, Vec3::ZERO, &x, &mut r, 7),
        Err(ContactError::Index)
    );
    assert_eq!(
        c.compute_q(Vec3::X, Vec3::ZERO, Vec3::ZERO, &x, &mut r, usize::MAX),
        Err(ContactError::Index)
    );
    assert_eq!(
        c.compute_q(huge, Vec3::ZERO, huge, &x, &mut r, 0),
        Err(ContactError::NonFinite)
    );
    assert_eq!(r, vec![1.; 12]);
}
