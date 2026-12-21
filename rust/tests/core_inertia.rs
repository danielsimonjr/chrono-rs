use chrono_rs::{
    composite::{aggregate, from_components, Component, Tensor},
    math::{Frame, Quat, Vec3},
    physics::System,
};

fn components() -> [Component; 3] {
    [
        Component {
            frame: Frame::new(Vec3::new(0.5, -0.75, 1.25), Quat::new(0.8, 0.36, 0.48, 0.)),
            mass: 6.,
            inertia: [[3., 0.25, -0.5], [0.25, 4., 0.375], [-0.5, 0.375, 5.]],
            is_void: false,
        },
        Component {
            frame: Frame::new(Vec3::new(-0.5, 1., 0.25), Quat::new(0.5, 0.5, -0.5, 0.5)),
            mass: 2.,
            inertia: [
                [0.75, -0.0625, 0.125],
                [-0.0625, 0.9375, -0.03125],
                [0.125, -0.03125, 1.125],
            ],
            is_void: false,
        },
        Component {
            frame: Frame::new(Vec3::new(0.625, -0.5, 1.125), Quat::new(0.6, 0., 0., 0.8)),
            mass: 0.25,
            inertia: [[16., 1., -2.], [1., 20., 3.], [-2., 3., 24.]]
                .map(|row| row.map(|v| v / 1024.)),
            is_void: true,
        },
    ]
}

fn near(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (a, b) in actual.iter().zip(expected) {
        assert!((a - b).abs() < 1e-11, "{a} vs {b}");
    }
}

fn vector(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn entries(a: Tensor) -> [f64; 6] {
    assert_eq!([a[0][1], a[0][2], a[1][2]], [a[1][0], a[2][0], a[2][1]]);
    [a[0][0], a[1][1], a[2][2], a[0][1], a[0][2], a[1][2]]
}

#[test]
fn rotated_solids_and_void_match_chrono_under_offset_force() {
    let mut lines = include_str!("core-inertia.csv").lines();
    let force = Vec3::new(4., -3., 2.);
    let offset = Vec3::new(0.5, 0.25, -0.75);
    for count in 1..=3 {
        let properties = from_components(&components()[..count]).unwrap();
        let reference = properties.inertia_about(Vec3::ZERO).unwrap();
        let mut world = System::new(Vec3::ZERO);
        let id = world.add_body(properties.principal_body().unwrap());
        let moments = world.body(id).unwrap().inertia;
        for step in 1..=16 {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 39);
            assert_eq!(&row[..2], &[count as f64, step as f64]);
            near(&[properties.mass], &row[2..3]);
            near(&vector(properties.com), &row[3..6]);
            near(&entries(properties.inertia), &row[6..12]);
            near(&entries(reference), &row[12..18]);
            near(&vector(moments), &row[18..21]);

            let body = world.body_mut(id).unwrap();
            body.apply_force_at(force, body.position + offset);
            world.step(1. / 128.).unwrap();
            let body = world.body(id).unwrap();
            near(&vector(body.position), &row[21..24]);
            near(&vector(body.velocity), &row[24..27]);
            near(&vector(body.angular_velocity), &row[27..30]);
            near(&vector(body.angular_acceleration), &row[30..33]);
            near(
                &entries(aggregate(world.bodies()).unwrap().inertia),
                &row[33..],
            );
            if step == 1 {
                let torque = properties
                    .inertia
                    .map(|[x, y, z]| Vec3::new(x, y, z).dot(body.angular_acceleration));
                near(&torque, &vector(offset.cross(force)));
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn signed_products_and_large_origin_offset() {
    let mut parts = components();
    parts[0].frame = Frame::IDENTITY;
    let local = from_components(&parts[..1]).unwrap();
    assert_eq!(local.inertia, parts[0].inertia);
    let initial = from_components(&parts).unwrap();
    let offset = Vec3::new(1e12, -1e12, 1e12);
    for part in &mut parts {
        part.frame.position += offset;
    }
    let moved = from_components(&parts).unwrap();
    assert_eq!(moved.inertia, initial.inertia);
    assert_eq!(moved.com, initial.com + offset);
    assert_eq!(moved.inertia_about(moved.com), Some(moved.inertia));
}

#[test]
fn reject_invalid_local_tensor_frame_or_void() {
    let [part, ..] = components();
    assert!(from_components(&[]).is_none());
    for mass in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(from_components(&[Component { mass, ..part }]).is_none());
    }
    for (i, j, v) in [(0, 1, 0.5), (2, 2, -1.), (1, 1, f64::INFINITY)] {
        let mut invalid = part;
        invalid.inertia[i][j] = v;
        assert!(from_components(&[invalid]).is_none());
    }
    let mut invalid = part;
    invalid.inertia[0][1] = 5.;
    invalid.inertia[1][0] = 5.;
    assert!(from_components(&[invalid]).is_none());
    for q in [Quat::new(0., 0., 0., 0.), Quat::new(1., 0., f64::NAN, 0.)] {
        let mut invalid = part;
        invalid.frame.rotation = q;
        assert!(from_components(&[invalid]).is_none());
    }
    let hole = Component {
        is_void: true,
        ..part
    };
    assert!(from_components(&[part, hole]).is_none());
    assert!(from_components(&[part, Component { mass: 1., ..hole }]).is_none());
    assert!(from_components(&[part])
        .unwrap()
        .inertia_about(Vec3::X * f64::INFINITY)
        .is_none());
}
