//! Integration fixtures for ChPeridynamics::Fill, FillBox and FillSphere.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    peridynamics::{Fill, Shape},
};
use std::f64::consts::{FRAC_PI_2, PI};

fn fill() -> Fill {
    Fill {
        frame: Frame::new(
            Vec3::new(2., -3., 1.),
            Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
        ),
        spacing: 0.5,
        horizon_factor: 2.5,
        collision_factor: 0.375,
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-12, "{a:?} vs {b:?}");
}

#[test]
fn box_truncates_sample_counts_and_keeps_the_full_volume() {
    let cloud = fill()
        .generate(Shape::Box {
            lengths: Vec3::new(2.25, 1.5, 1.5),
            randomness: 0.,
            seed: 0,
        })
        .unwrap();
    assert_eq!(cloud.horizon, 1.25);
    assert_eq!(cloud.collision_radius, 0.1875);
    assert_eq!(cloud.nodes.len(), 36);
    for (i, node) in cloud.nodes.iter().enumerate() {
        // Four x cells leave a quarter meter at the positive end.
        // The frame maps local [x,y,z] to [2-y,-3+x,1+z].
        let (x, y, z) = (i / 9, i / 3 % 3, i % 3);
        near(
            node.position,
            Vec3::new(
                2.5 - 0.5 * y as f64,
                -3.875 + 0.5 * x as f64,
                0.5 + 0.5 * z as f64,
            ),
        );
        assert_eq!(node.boundary, x == 0 || x == 3 || y != 1 || z != 1);
        assert_eq!(node.volume, 2.25 * 1.5 * 1.5 / 36.);
        assert_eq!(node.velocity, Vec3::ZERO);
        assert!(!node.fixed);
    }
}

#[test]
fn sphere_clips_cell_centers_and_marks_the_outer_shell() {
    let cloud = fill().generate(Shape::Sphere { radius: 1. }).unwrap();
    // Eight centers at (±1/4, ±1/4, ±1/4) and 24 with one
    // coordinate at ±3/4. Any two large coordinates lie outside.
    assert_eq!(cloud.nodes.len(), 32);
    assert_eq!(cloud.nodes.iter().filter(|n| n.boundary).count(), 24);
    near(cloud.nodes[0].position, Vec3::new(2.25, -3.75, 0.75));
    near(cloud.nodes[31].position, Vec3::new(1.75, -2.25, 1.25));
    for node in &cloud.nodes {
        let radius = (node.position - fill().frame.position).norm();
        let squared = if node.boundary { 11. / 16. } else { 3. / 16. };
        assert!((radius * radius - squared).abs() < 1e-12);
        assert!((node.volume - 4. * PI / (3. * 32.)).abs() < 1e-14);
    }
}

#[test]
fn supplied_points_preserve_order_and_share_volume_without_boundary_inference() {
    let points = [Vec3::Y, Vec3::new(2., 3., 4.), -Vec3::X];
    let cloud = fill()
        .generate(Shape::Points {
            points: &points,
            volume: 1.5,
        })
        .unwrap();
    assert_eq!(cloud.nodes.len(), 3);
    for (node, world) in cloud.nodes.iter().zip([
        Vec3::new(1., -3., 1.),
        Vec3::new(-1., -1., 5.),
        Vec3::new(2., -4., 1.),
    ]) {
        near(node.position, world);
        assert_eq!(node.volume, 0.5);
        assert!(!node.boundary);
    }
}

#[test]
fn jitter_is_seeded_and_positive_in_local_coordinates() {
    let sample = |randomness, seed| {
        fill()
            .generate(Shape::Box {
                lengths: Vec3::new(1.5, 1.5, 1.5),
                randomness,
                seed,
            })
            .unwrap()
            .nodes
    };
    let regular = sample(0., 17);
    let jittered = sample(0.25, 17);
    assert_eq!(jittered, sample(0.25, 17));
    assert_ne!(jittered, sample(0.25, 18));
    assert_ne!(jittered, regular);
    for (p, q) in regular.iter().zip(jittered) {
        let local = fill()
            .frame
            .rotation
            .conjugate()
            .rotate(q.position - p.position);
        for delta in [local.x, local.y, local.z] {
            assert!((-1e-14..=0.125 + 1e-14).contains(&delta));
        }
        assert_eq!(p.volume, q.volume);
        assert_eq!(p.boundary, q.boundary);
    }
}

#[test]
fn limits_apply_to_generated_nodes_and_reject_degenerate_inputs() {
    let cuboid = |x| Shape::Box {
        lengths: Vec3::new(x, 25., 10.),
        randomness: 0.,
        seed: 0,
    };
    assert_eq!(fill().generate(cuboid(50.)).unwrap().nodes.len(), 100_000);
    assert!(fill().generate(cuboid(50.5)).is_err());
    assert!(fill().generate(cuboid(0.25)).is_err());
    assert!(fill().generate(Shape::Sphere { radius: 15. }).is_err());
    assert!(fill().generate(Shape::Sphere { radius: 0.1 }).is_err());
    assert!(fill()
        .generate(Shape::Points {
            points: &[],
            volume: 1.
        })
        .is_err());
    assert!(fill()
        .generate(Shape::Points {
            points: &[Vec3::X],
            volume: 0.
        })
        .is_err());
    assert!(fill()
        .generate(Shape::Box {
            lengths: Vec3::new(1., 1., 1.),
            randomness: 1.01,
            seed: 2
        })
        .is_err());
    for invalid in [
        Fill {
            spacing: 0.,
            ..fill()
        },
        Fill {
            horizon_factor: f64::INFINITY,
            ..fill()
        },
        Fill {
            collision_factor: -1.,
            ..fill()
        },
    ] {
        assert!(invalid.generate(Shape::Sphere { radius: 1. }).is_err());
    }
}

#[test]
fn world_transform_must_preserve_distinct_sites() {
    let points = [Vec3::ZERO, Vec3::X];
    let shape = Shape::Points {
        points: &points,
        volume: 1.,
    };
    assert!(fill().generate(shape).is_ok());
    // At 2^54, adding one meter to the translation rounds to the origin.
    let far = Fill {
        frame: Frame::new(2_f64.powi(54) * Vec3::X, Quat::IDENTITY),
        ..fill()
    };
    assert!(far.generate(shape).is_err());
}

/// Rows of src/tests/rust/peri-fill.sh: case, index, position, mass, volume,
/// horizon, collision radius, volume size and boundary flag.
fn reference() -> Vec<Vec<f64>> {
    include_str!("peri-fill.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn clouds_replay_the_compiled_fill_functions() {
    // Positions combine one rotation and one translation of magnitude 4 m.
    const POSITION: f64 = 1e-13;
    // Volumes and masses are one quotient each; allow a few ulps.
    const RELATIVE: f64 = 1e-14;
    let frame = Frame::new(
        Vec3::new(2., -3., 1.),
        Quat::from_axis_angle(Vec3::new(1., 2., 2.) * (1. / 3.), 0.7),
    );
    let boxed = |randomness| Shape::Box {
        lengths: Vec3::new(2.25, 1.5, 1.2),
        randomness,
        seed: 7,
    };
    let points = [
        Vec3::ZERO,
        Vec3::new(0.3, 0., 0.),
        Vec3::new(0., -0.25, 0.1),
        Vec3::new(0.2, 0.2, -0.4),
    ];
    let cases = [
        (
            Fill {
                spacing: 0.5,
                frame,
                horizon_factor: 2.5,
                collision_factor: 0.375,
            },
            boxed(0.),
            800.,
        ),
        (
            Fill {
                spacing: 0.5,
                frame,
                horizon_factor: 2.5,
                collision_factor: 0.375,
            },
            boxed(0.35),
            800.,
        ),
        (Fill::new(0.5), Shape::Sphere { radius: 1. }, 1200.),
        (
            Fill {
                spacing: 0.4,
                frame,
                horizon_factor: 1.75,
                collision_factor: 0.25,
            },
            Shape::Sphere { radius: 1.3 },
            950.,
        ),
        (
            Fill {
                spacing: 0.3,
                frame,
                horizon_factor: 1.5,
                collision_factor: 0.2,
            },
            Shape::Points {
                points: &points,
                volume: 0.024,
            },
            500.,
        ),
    ];
    let rows = reference();
    assert_eq!(rows.len(), 220);
    let mut checked = 0;
    for (id, (fill, shape, density)) in cases.into_iter().enumerate() {
        let cloud = fill.generate(shape).unwrap();
        let expected: Vec<_> = rows.iter().filter(|r| r[0] == id as f64).collect();
        assert_eq!(cloud.nodes.len(), expected.len(), "case {id}");
        for (node, row) in cloud.nodes.iter().zip(expected) {
            let p = Vec3::new(row[2], row[3], row[4]);
            assert!((node.position - p).norm() < POSITION, "case {id} {row:?}");
            let rel = |a: f64, b: f64| (a - b).abs() <= RELATIVE * b.abs();
            assert!(rel(density * node.volume, row[5]), "mass {id} {row:?}");
            assert!(rel(node.volume, row[6]), "volume {id} {row:?}");
            assert!(rel(cloud.horizon, row[7]) && rel(cloud.collision_radius, row[8]));
            assert_eq!(node.boundary, row[10] != 0., "boundary {id} {row:?}");
            checked += 1;
        }
    }
    assert_eq!(checked, 220);
}
