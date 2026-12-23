//! The inertia tensor of a ChBody and ChBody::ForceToRest. Reference: src/tests/rust/core-body-inertia.sh, which
//! writes rust/tests/core-body-inertia.csv and describes the two records: 0 GetInertiaXX, GetInertiaXY, GetInvInertia
//! and ComputeQInertia of four tensors, 1 five bodies with products of inertia (no shape, sphere, box, capsule,
//! cylinder) that spin, fall on a floor and are forced to rest before step 61. SI units.
//!
//! Tolerance, declared before the comparison: 1e-12 absolute for record 0 (values up to 24) and for the pose of
//! record 1, 1e-10 for its velocities and 1e-7 for its accelerations, which are velocity differences over 2e-3 s.
//! The bounds of the box are 1e-7, 1e-6 and 1e-3: the port keeps the principal axes, so the shape pose is a product of
//! two rotations and differs from the quaternion of C++ in the last bit. Bullet collides boxes in single precision,
//! where some distances then round to the neighbouring value (4e-11 m in the first step).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

const TABLE: &str = include_str!("core-body-inertia.csv");
const DIAGONAL: Vec3 = Vec3::new(0.05, 0.08, 0.06);
const PRODUCTS: Vec3 = Vec3::new(0.01, -0.02, 0.005);

fn rows(record: f64) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|row| row[0] == record)
        .collect()
}

#[test]
fn tensors_match_chrono() {
    let axis = Vec3::new(1., 2., 3.);
    let frame = Frame::new(Vec3::new(3., -1., 2.), Quat::from_axis_angle(axis, 0.7));
    let mut worst = 0f64;
    for row in rows(0.) {
        let (diagonal, products) = match row[1] as usize {
            0 => (Vec3::new(1., 2., 3.), Vec3::ZERO),
            3 => (Vec3::new(0.07, 0.09, 0.1), PRODUCTS),
            _ => (DIAGONAL, PRODUCTS),
        };
        let body = Body::from_local_inertia(1., frame, diagonal, products).unwrap();
        let t = body.inertia_tensor();
        let mut values = vec![t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]];
        values.extend(body.inverse_inertia_tensor().as_flattened());
        values.extend(body.quaternion_inertia().as_flattened());
        for (k, (value, expected)) in values.iter().zip(&row[2..33]).enumerate() {
            let error = (value - expected).abs();
            assert!(error <= 1e-12, "case {}, column {k}: {error:e}", row[1]);
            worst = worst.max(error);
        }
    }
    println!("tensors: largest error {worst:e}");
}

fn world() -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    let mut floor = Body::cuboid(1., Vec3::new(2., 0., -0.1), Vec3::new(8., 4., 0.2)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    for (id, z) in [0.3, 0.12, 0.21, 0.2, 0.14].into_iter().enumerate() {
        let position = Vec3::new(id as f64, 0., z);
        let turn = Quat::from_axis_angle(Vec3::new(1., 1., 0.), 0.4);
        let frame = Frame::new(position, turn);
        let mut body = Body::from_local_inertia(1.5, frame, DIAGONAL, PRODUCTS).unwrap();
        body.angular_velocity = Vec3::new(1., -2., 3.);
        let shape = match id {
            2 => Body::cuboid(1., Vec3::ZERO, Vec3::new(0.2, 0.25, 0.3)),
            3 => Body::capsule(1., Vec3::ZERO, 0.1, 0.2),
            4 => Body::cylinder(1., Vec3::ZERO, 0.1, 0.2),
            _ => Body::new(1., Vec3::ZERO),
        }
        .unwrap();
        body.radius = if id == 1 { 0.1 } else { 0. };
        body.cuboid = shape.cuboid;
        body.capsule = shape.capsule;
        body.cylinder = shape.cylinder;
        body.mesh_box_margin = shape.mesh_box_margin;
        body.mesh_cylinder_margin = shape.mesh_cylinder_margin;
        world.add_body(body);
    }
    world
}

#[test]
fn bodies_with_products_of_inertia_match_chrono() {
    let mut world = world();
    let table = rows(1.);
    assert_eq!(table.len(), 400);
    let mut worst = [[0f64; 3]; 2];
    for (k, row) in table.iter().enumerate() {
        let (step, id) = (k / 5 + 1, k % 5);
        assert_eq!(row[1..3], [step as f64, id as f64]);
        if id == 0 {
            if step == 61 {
                for i in 1..=5 {
                    let body = world.body_mut(i).unwrap();
                    let pose = (body.position, body.orientation);
                    body.force_to_rest();
                    assert_eq!((body.position, body.orientation), pose);
                    for v in [
                        body.velocity,
                        body.angular_velocity,
                        body.acceleration,
                        body.angular_acceleration,
                    ] {
                        assert_eq!(v, Vec3::ZERO);
                    }
                }
            }
            world.step(2e-3).unwrap();
        }
        let body = world.body(id + 1).unwrap();
        let frame = body.reference_moving_frame().frame;
        let mut q = frame.rotation;
        if q.w * row[6] + q.x * row[7] + q.y * row[8] + q.z * row[9] < 0. {
            q = Quat::new(-q.w, -q.x, -q.y, -q.z);
        }
        let (p, v, w) = (body.position, body.velocity, body.angular_velocity);
        let (a, dw) = (body.acceleration, body.angular_acceleration);
        let groups = [
            (vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z], 3, [1e-12, 1e-7]),
            (vec![v.x, v.y, v.z, w.x, w.y, w.z], 10, [1e-10, 1e-6]),
            (vec![a.x, a.y, a.z, dw.x, dw.y, dw.z], 16, [1e-7, 1e-3]),
        ];
        let kind = usize::from(id == 2);
        for (g, (values, start, tolerance)) in groups.into_iter().enumerate() {
            for (value, expected) in values.iter().zip(&row[start..]) {
                let error = (value - expected).abs();
                assert!(
                    error <= tolerance[kind],
                    "step {step}, body {id}, group {g}: {error:e}"
                );
                worst[kind][g] = worst[kind][g].max(error);
            }
        }
    }
    println!(
        "largest pose, velocity and acceleration error: {:?}, box {:?}",
        worst[0], worst[1]
    );
}
