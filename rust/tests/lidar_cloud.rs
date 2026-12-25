//! Clipping and seeded XYZI noise on flat single- or dual-echo scans.
use chrono_rs::{
    lidar::{point_cloud, Noise, Point, Return},
    math::Vec3,
};

fn echo(point: Vec3, intensity: f64) -> Return {
    Return {
        range: point.norm(),
        intensity,
        point,
        body: Some(7),
    }
}

fn noise() -> Noise {
    Noise {
        range: 0.1,
        horizontal: 0.02,
        vertical: 0.03,
        intensity: 0.25,
    }
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-12, "{a} vs {b}");
}

#[test]
fn clipping_includes_equality_and_keeps_flat_echo_indices_and_mixed_means() {
    let mixed = Return {
        body: None,
        ..echo(Vec3::new(-3., 4., 0.), 0.5)
    };
    let scan = [
        Return::default(),
        mixed,
        echo(Vec3::X, 0.49),
        echo(2. * Vec3::Z, 1.),
    ];
    let cloud = point_cloud(&scan, 0.5, Noise::default(), 42).unwrap();
    assert_eq!(cloud.next_seed, 42);
    assert_eq!(cloud.points.len(), 2);
    for (point, source) in cloud.points.iter().zip([1, 3]) {
        let expected = Point {
            source,
            position: scan[source].point,
            intensity: scan[source].intensity,
        };
        assert_eq!(*point, expected);
    }
    let all = point_cloud(&scan, 0., Noise::default(), 0).unwrap();
    assert_eq!(all.points.len(), 3);
    assert_eq!(all.points[0].source, 1);
}

#[test]
fn noise_stream_replays_across_chunks_without_consuming_clipped_echoes() {
    let scan = [
        echo(3. * Vec3::X, 0.75),
        Return::default(),
        echo(Vec3::Y, 0.125),
        echo(Vec3::new(-1., -2., 3.), 0.5),
        echo(2. * Vec3::Z, 0.9),
    ];
    let seed = u32::MAX;
    let full = point_cloud(&scan, 0.5, noise(), seed).unwrap();
    let left = point_cloud(&scan[..3], 0.5, noise(), seed).unwrap();
    let right = point_cloud(&scan[3..], 0.5, noise(), left.next_seed).unwrap();
    let compact = point_cloud(&[scan[0], scan[3], scan[4]], 0.5, noise(), seed).unwrap();
    assert_eq!(left.points.len(), 1);
    assert_eq!(right.points.len(), 2);
    assert_eq!(full.points.len(), 3);
    assert_eq!(compact.points.len(), 3);
    assert_eq!(right.next_seed, full.next_seed);
    assert_eq!(compact.next_seed, full.next_seed);
    assert_ne!(full.next_seed, seed);
    for (i, p) in full.points.iter().enumerate() {
        let (part, offset) = if i == 0 {
            (&left.points[0], 0)
        } else {
            (&right.points[i - 1], 3)
        };
        assert_eq!(p.source, part.source + offset);
        assert_eq!(p.position, part.position);
        assert_eq!(p.intensity, part.intensity);
        assert_eq!(p.position, compact.points[i].position);
        assert_eq!(p.intensity, compact.points[i].intensity);
    }
    let other = point_cloud(&scan, 0.5, noise(), 42).unwrap();
    assert_ne!(full.points[0].position, other.points[0].position);
    for empty in [&scan[1..3], &[]] {
        let cloud = point_cloud(empty, 0.5, noise(), seed).unwrap();
        assert!(cloud.points.is_empty());
        assert_eq!(cloud.next_seed, seed);
    }
}

#[test]
fn spherical_noise_axes_and_nonnegative_clamping_follow_the_cpu_filter() {
    let scan = [echo(3. * Vec3::X, 0.5); 128];
    let quiet = Noise::default();
    for horizontal in [true, false] {
        let angles = if horizontal {
            Noise {
                horizontal: 0.25,
                ..quiet
            }
        } else {
            Noise {
                vertical: 0.25,
                ..quiet
            }
        };
        let cloud = point_cloud(&scan, 0.5, angles, 1234).unwrap();
        let mut changed = false;
        for p in cloud.points {
            close(p.position.norm(), 3.);
            let (active, inactive) = if horizontal {
                (p.position.y, p.position.z)
            } else {
                (p.position.z, p.position.y)
            };
            changed |= active.abs() > 1e-6;
            close(inactive, 0.);
            close(p.intensity, 0.5);
        }
        assert!(changed);
    }
    // Every echo qualifies before noise. Values driven to zero remain
    // in the output, and intensities above one are not saturated.
    let wide = Noise {
        range: 30.,
        intensity: 5.,
        ..quiet
    };
    let cloud = point_cloud(&scan, 0.5, wide, 1234).unwrap();
    assert_eq!(cloud.points.len(), scan.len());
    assert!(cloud.points.iter().any(|p| p.position == Vec3::ZERO));
    assert!(cloud.points.iter().any(|p| p.intensity == 0.));
    assert!(cloud.points.iter().any(|p| p.intensity > 1.));
    for p in cloud.points {
        assert!(p.position.x >= 0. && p.intensity >= 0.);
        close(p.position.y, 0.);
        close(p.position.z, 0.);
    }
}

#[test]
fn malformed_inputs_fail_even_when_the_threshold_would_hide_them() {
    let hit = echo(Vec3::X, 0.25);
    for bad in [
        Return { range: -1., ..hit },
        Return {
            range: f64::NAN,
            ..hit
        },
        Return {
            intensity: -0.1,
            ..hit
        },
        Return {
            intensity: f64::INFINITY,
            ..hit
        },
        Return {
            point: Vec3::new(1., 0., f64::NAN),
            ..hit
        },
        Return {
            point: Vec3::ZERO,
            ..hit
        },
        Return { range: 0., ..hit },
    ] {
        assert!(
            point_cloud(&[hit, bad], 0.5, Noise::default(), 1).is_none(),
            "{bad:?}"
        );
    }
    for bad in [-0.01, f64::INFINITY, f64::NAN] {
        assert!(point_cloud(&[], bad, Noise::default(), 1).is_none());
        for invalid in [
            Noise {
                range: bad,
                ..noise()
            },
            Noise {
                horizontal: bad,
                ..noise()
            },
            Noise {
                vertical: bad,
                ..noise()
            },
            Noise {
                intensity: bad,
                ..noise()
            },
        ] {
            assert!(point_cloud(&[hit], 0., invalid, 1).is_none());
        }
    }
}

#[test]
fn zero_intensity_is_excluded_and_tiny_ranges_skip_noise() {
    let scan = [echo(Vec3::X, 0.), echo(1e-7 * Vec3::Z, 0.75)];
    let cloud = point_cloud(&scan, 0., noise(), 123).unwrap();
    assert_eq!(cloud.next_seed, 123);
    let [point] = cloud.points.as_slice() else {
        panic!("expected only the positive return")
    };
    assert_eq!(point.source, 1);
    assert_eq!(point.position, scan[1].point);
    assert_eq!(point.intensity, scan[1].intensity);
}
