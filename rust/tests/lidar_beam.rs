//! Multi-sample beams and ChFilterLidarReduce return modes.
use chrono_rs::{
    lidar::{Beam, BeamShape, Lidar, Return, ReturnMode, MAX_RAYS},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::{FRAC_PI_2, PI};

fn sensor(width: usize, fov: f64) -> Lidar {
    Lidar::new(width, 1, fov, 0., 0., 0.01, 20.).unwrap()
}

fn beam(mode: ReturnMode) -> Beam {
    Beam {
        sample_radius: 2,
        horizontal: 0.9,
        vertical: 0.9,
        shape: BeamShape::Rectangular,
        mode,
        compiled_quirks: false,
    }
}

fn target(world: &mut System, pose: Frame, yaw: f64, pitch: f64, range: f64) -> usize {
    let ray = Vec3::new(
        pitch.cos() * yaw.cos(),
        pitch.cos() * yaw.sin(),
        pitch.sin(),
    );
    let mut sphere = Body::new(1., pose.transform_point(ray * (range + 0.05))).unwrap();
    sphere.radius = 0.05;
    world.add_body(sphere)
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

fn check(hit: &Return, range: f64, intensity: f64, body: Option<usize>) {
    close(hit.range, range);
    close(hit.intensity, intensity);
    assert_eq!(hit.body, body);
    close((hit.point - range * Vec3::X).norm(), 0.);
}

#[test]
fn multiple_targets_use_the_range_kernel_and_project_onto_the_beam_axis() {
    let lidar = sensor(1, 0.);
    let pose = Frame::new(
        Vec3::new(1., 2., 3.),
        Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
    );
    let mut world = System::new(Vec3::ZERO);
    // Five of nine sub-rays hit. The four corners are misses.
    let first = target(&mut world, pose, -0.3, 0., 2.);
    target(&mut world, pose, 0., 0., 4.);
    let strongest = target(&mut world, pose, 0.3, 0., 4.02);
    target(&mut world, pose, 0., 0.3, 4.04);
    let last = target(&mut world, pose, 0., -0.3, 8.);
    let scan = |mode| lidar.scan_beam(&world, pose, None, beam(mode)).unwrap();
    let mean = scan(ReturnMode::Mean);
    assert_eq!(mean.len(), 1);
    check(&mean[0], 22.06 / 5., 5. / 9., None);
    check(&scan(ReturnMode::First)[0], 2., 1. / 9., Some(first));
    check(&scan(ReturnMode::Last)[0], 8., 1., Some(last));
    // The 5 cm triangular kernel contributes 0.6 from each adjacent hit.
    check(
        &scan(ReturnMode::Strongest)[0],
        4.02,
        2.2 / 9.,
        Some(strongest),
    );
    let dual = scan(ReturnMode::Dual);
    assert_eq!(dual.len(), 2);
    check(&dual[0], 4.02, 2.2 / 9., Some(strongest));
    check(&dual[1], 2., 1. / 9., Some(first));
}

#[test]
fn default_beam_matches_a_single_scan_and_dual_interleaves_by_beam() {
    let settings = Beam::default();
    assert_eq!(settings.sample_radius, 1);
    assert_eq!(settings.horizontal, 0.003);
    assert_eq!(settings.vertical, 0.003);
    assert_eq!(settings.shape, BeamShape::Rectangular);
    assert_eq!(settings.mode, ReturnMode::Mean);
    let lidar = sensor(3, 1.);
    let pose = Frame::IDENTITY;
    let mut world = System::new(Vec3::ZERO);
    target(&mut world, pose, -0.5, 0., 3.);
    let mount = target(&mut world, pose, 0., 0., 1.);
    target(&mut world, pose, 0., 0., 6.);
    let regular = lidar.scan(&world, pose, Some(mount)).unwrap();
    let single = lidar
        .scan_beam(&world, pose, Some(mount), settings)
        .unwrap();
    assert_eq!(regular, single);
    close(single[1].range, 6.);
    assert_eq!(single[2], Return::default());
    let dual = lidar
        .scan_beam(
            &world,
            pose,
            Some(mount),
            Beam {
                mode: ReturnMode::Dual,
                ..settings
            },
        )
        .unwrap();
    assert_eq!(dual.len(), 6);
    for (pair, expected) in dual.as_chunks::<2>().0.iter().zip(single) {
        assert_eq!(*pair, [expected; 2]);
    }
}

#[test]
fn zero_divergence_repeats_one_ray_without_inflating_the_intensity() {
    let mut world = System::new(Vec3::ZERO);
    let body = target(&mut world, Frame::IDENTITY, 0., 0., 4.);
    for shape in [BeamShape::Rectangular, BeamShape::Elliptical] {
        let beam = Beam {
            sample_radius: 3,
            horizontal: 0.,
            vertical: 0.,
            shape,
            mode: ReturnMode::Mean,
            compiled_quirks: false,
        };
        let scan = sensor(1, 0.)
            .scan_beam(&world, Frame::IDENTITY, None, beam)
            .unwrap();
        check(&scan[0], 4., 1., Some(body));
        let empty = sensor(1, 0.)
            .scan_beam(&world, Frame::IDENTITY, Some(body), beam)
            .unwrap();
        assert_eq!(empty, [Return::default()]);
    }
}

#[test]
fn invalid_divergence_and_oversized_ray_or_return_counts_are_rejected() {
    let world = System::new(Vec3::ZERO);
    let scan =
        |width, settings| sensor(width, 0.).scan_beam(&world, Frame::IDENTITY, None, settings);
    let base = Beam::default();
    for settings in [
        Beam {
            sample_radius: 0,
            ..base
        },
        Beam {
            sample_radius: usize::MAX,
            ..base
        },
        Beam {
            horizontal: -0.1,
            ..base
        },
        Beam {
            horizontal: PI + 0.01,
            ..base
        },
        Beam {
            vertical: f64::NAN,
            ..base
        },
        Beam {
            vertical: f64::INFINITY,
            ..base
        },
    ] {
        assert!(scan(1, settings).is_none());
    }
    assert!(scan(
        1,
        Beam {
            horizontal: PI,
            vertical: PI,
            ..base
        }
    )
    .is_some());
    assert!(scan(MAX_RAYS / 9 + 1, beam(ReturnMode::Mean)).is_none());
    assert!(scan(
        MAX_RAYS / 2 + 1,
        Beam {
            mode: ReturnMode::Dual,
            ..base
        }
    )
    .is_none());
}

#[test]
fn elliptical_ring_moves_corner_rays_inward() {
    let pose = Frame::IDENTITY;
    let mut world = System::new(Vec3::ZERO);
    let side = 0.3;
    let diagonal = side * std::f64::consts::FRAC_1_SQRT_2;
    let corner = target(&mut world, pose, side, side, 2.);
    let ring = target(&mut world, pose, diagonal, diagonal, 5.);
    for (shape, id, range) in [
        (BeamShape::Rectangular, corner, 2.),
        (BeamShape::Elliptical, ring, 5.),
    ] {
        let settings = Beam {
            shape,
            ..beam(ReturnMode::Mean)
        };
        let hits = sensor(1, 0.)
            .scan_beam(&world, pose, None, settings)
            .unwrap();
        check(&hits[0], range, 1. / 9., Some(id));
    }
}
