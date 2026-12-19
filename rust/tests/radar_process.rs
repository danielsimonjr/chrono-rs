//! Core-point radar clustering and unweighted cluster statistics.
use chrono_rs::{
    math::Vec3,
    radar::{process, Return},
};
use std::f64::consts::{FRAC_PI_2, PI};

fn echo(range: f64, body: usize, rcs: f64, velocity: Vec3) -> Return {
    Return {
        range,
        body: Some(body),
        rcs,
        velocity,
        radial_speed: velocity.x,
        ..Return::default()
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
}

#[test]
fn transitive_links_cross_body_ids_and_only_core_points_affect_statistics() {
    // The first eligible return (x=10) is a border point. The compact
    // group at x=2..3 therefore gets ID 1. The late bridge at x=12 joins
    // the x=11 and x=13 points, which are outside each other's radius.
    let scan = [
        echo(10., 1, 99., 100. * Vec3::X),
        echo(3., 1, 1., Vec3::Y),
        Return::default(),
        echo(14., 2, 80., -100. * Vec3::X),
        echo(11., 1, 1., 3. * Vec3::X),
        echo(13., 2, 5., 6. * Vec3::Y),
        echo(15., 2, 0., Vec3::ZERO),
        echo(12., 3, 2., -9. * Vec3::Z),
        echo(2.5, 4, 3., Vec3::Z),
        echo(2., 5, 7., Vec3::X),
        echo(21., 1, 1., Vec3::ZERO),
    ];
    let out = process(&scan, 1., 2).unwrap();
    assert_eq!(out.noise, 3);
    assert_eq!(out.clusters.len(), 2);
    let assignments: Vec<_> = out.points.iter().map(|p| (p.ray, p.cluster)).collect();
    assert_eq!(
        assignments,
        [
            (0, 0),
            (1, 1),
            (3, 0),
            (4, 2),
            (5, 2),
            (7, 2),
            (8, 1),
            (9, 1),
            (10, 0)
        ]
    );
    for p in &out.points {
        near(p.position, scan[p.ray].range * Vec3::X);
    }
    let a = &out.clusters[0];
    assert_eq!(a.count, 3);
    near(a.centroid, 2.5 * Vec3::X);
    near(a.velocity, Vec3::new(1., 1., 1.) / 3.);
    assert_eq!(a.amplitude, 11.);
    let b = &out.clusters[1];
    assert_eq!(b.count, 3);
    near(b.centroid, 12. * Vec3::X);
    near(b.velocity, Vec3::new(1., 2., -3.));
    assert_eq!(b.amplitude, 8.);
}

#[test]
fn clustering_uses_three_dimensional_sensor_coordinates_not_range_or_angles() {
    let sample = |azimuth, elevation| Return {
        azimuth,
        elevation,
        ..echo(4., 0, 1., Vec3::ZERO)
    };
    let scan = [
        sample(PI, 0.),
        sample(0., FRAC_PI_2),
        sample(-PI, 0.),
        sample(FRAC_PI_2, -FRAC_PI_2),
        sample(FRAC_PI_2, PI / 6.),
    ];
    let out = process(&scan, 0.01, 1).unwrap();
    assert_eq!(out.noise, 3);
    assert_eq!(out.clusters.len(), 1);
    near(out.clusters[0].centroid, -4. * Vec3::X);
    assert_eq!(out.clusters[0].count, 2);
    near(out.points[1].position, 4. * Vec3::Z);
    near(out.points[3].position, -4. * Vec3::Z);
    near(out.points[4].position, Vec3::new(0., 2. * 3_f64.sqrt(), 2.));
}

#[test]
fn coincident_returns_are_distinct_neighbors_but_never_count_themselves() {
    let hit = echo(2., 0, 0.25, Vec3::X);
    let sample = [hit; 3];
    let all = process(&sample, 0.1, 2).unwrap();
    assert_eq!(all.noise, 0);
    assert_eq!(all.clusters.len(), 1);
    assert_eq!(all.clusters[0].count, 3);
    assert_eq!(all.clusters[0].amplitude, 0.75);
    let none = process(&sample, 0.1, 3).unwrap();
    assert_eq!(none.noise, 3);
    assert!(none.clusters.is_empty());
    assert!(none.points.iter().all(|p| p.cluster == 0));
}

#[test]
fn empty_scans_and_silent_hits_produce_no_points_or_noise() {
    let scan = [Return::default(), echo(3., 4, 0., Vec3::Y)];
    assert_eq!(scan[0].position(), None);
    assert_eq!(scan[1].position(), Some(3. * Vec3::X));
    for samples in [&scan[..], &[]] {
        let out = process(samples, 1., 2).unwrap();
        assert_eq!(out.noise, 0);
        assert!(out.points.is_empty());
        assert!(out.clusters.is_empty());
    }
}

#[test]
fn malformed_returns_and_invalid_neighborhoods_are_rejected() {
    let hit = echo(2., 1, 1., Vec3::ZERO);
    for bad in [
        Return { range: 0., ..hit },
        Return { range: -1., ..hit },
        Return {
            range: f64::INFINITY,
            ..hit
        },
        Return {
            azimuth: PI + 0.01,
            ..hit
        },
        Return {
            elevation: -FRAC_PI_2 - 0.01,
            ..hit
        },
        Return {
            velocity: Vec3::new(0., 0., f64::NAN),
            ..hit
        },
        Return {
            radial_speed: f64::INFINITY,
            ..hit
        },
        Return { rcs: -0.01, ..hit },
        Return {
            rcs: f64::NAN,
            ..hit
        },
        Return {
            azimuth: f64::NAN,
            ..Return::default()
        },
    ] {
        assert!(process(&[hit, bad], 1., 1).is_none(), "{bad:?}");
    }
    assert!(process(&[hit], 1., 0).is_none());
    assert!(process(
        &[Return {
            rcs: 1.,
            ..Return::default()
        }],
        1.,
        1
    )
    .is_none());
    let huge = Return {
        rcs: f64::MAX,
        ..hit
    };
    assert!(process(&[huge, huge], 1., 1).is_none());
    for eps in [-1., 0., f64::INFINITY, f64::NAN] {
        assert!(process(&[hit], eps, 1).is_none());
    }
}
