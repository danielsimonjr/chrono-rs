//! Pixel-centered radar geometry and relative velocities in the sensor frame.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    radar::Radar,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

fn sphere(position: Vec3, radius: f64) -> Body {
    let mut b = Body::new(1., position).unwrap();
    b.radius = radius;
    b
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-11, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
}

#[test]
fn full_sweep_misses_retain_center_angles_in_bottom_up_order() {
    let radar = Radar::new(4, 2, TAU, PI, 0., 20.).unwrap();
    let scan = radar
        .scan(
            &System::new(Vec3::ZERO),
            Frame::IDENTITY,
            Vec3::X,
            None,
            &[],
        )
        .unwrap();
    assert_eq!(scan.len(), 8);
    for (i, hit) in scan.iter().enumerate() {
        let theta = (2. * (i % 4) as f64 - 3.) * FRAC_PI_4;
        let phi = if i < 4 { -FRAC_PI_4 } else { FRAC_PI_4 };
        close(hit.azimuth, theta);
        close(hit.elevation, phi);
        let dir = Vec3::new(phi.cos() * theta.cos(), phi.cos() * theta.sin(), phi.sin());
        near(radar.direction(i % 4, i / 4).unwrap(), dir);
        assert_eq!(hit.body, None);
        assert_eq!(hit.range, 0.);
        assert_eq!(hit.rcs, 0.);
        assert_eq!(hit.velocity, Vec3::ZERO);
        assert_eq!(hit.radial_speed, 0.);
    }
    assert!(radar.direction(4, 0).is_none());
    assert!(radar.direction(0, 2).is_none());
}

#[test]
fn spinning_target_velocity_is_measured_at_the_surface_in_sensor_axes() {
    let pose = Frame::new(
        Vec3::new(1., -2., 3.),
        Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
    );
    let radar = Radar::new(1, 1, 0., 0., 0., 10.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut target = sphere(pose.position + Vec3::new(0.6, 5., 0.), 1.);
    target.velocity = Vec3::new(1., 8., 3.);
    target.angular_velocity = 5. * Vec3::Z;
    let id = world.add_body(target);
    let scan = radar
        .scan(&world, pose, Vec3::new(2., 1., 1.), None, &[2.5])
        .unwrap();
    let hit = &scan[0];
    assert_eq!(hit.body, Some(id));
    close(hit.range, 4.2);
    close(hit.rcs, 2.5 * 0.8);
    // The world-space lever (-0.6,-0.8,0) adds (4,-3,0) m/s.
    // Subtracting sensor motion leaves (3,4,2) before the frame change.
    near(hit.velocity, Vec3::new(4., -3., 2.));
    close(hit.radial_speed, 4.);
    close(hit.azimuth, 0.);
    close(hit.elevation, 0.);
}

#[test]
fn moving_sensor_sees_stationary_wall_and_resolves_off_axis_doppler() {
    let radar = Radar::new(3, 3, FRAC_PI_2, FRAC_PI_2, 0., 20.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut wall = Body::cuboid(1., 6. * Vec3::X, Vec3::new(2., 20., 20.)).unwrap();
    wall.fixed = true;
    let id = world.add_body(wall);
    let mount = world.add_body(sphere(2. * Vec3::X, 0.25));
    let speed = Vec3::new(3., 2., 1.);
    let scan = radar
        .scan(&world, Frame::IDENTITY, speed, Some(mount), &[])
        .unwrap();
    assert_eq!(scan.len(), 9);
    for (i, hit) in scan.iter().enumerate() {
        let ray = radar.direction(i % 3, i / 3).unwrap();
        assert_eq!(hit.body, Some(id));
        near(hit.velocity, -speed);
        close(hit.range, 5. / ray.x);
        close(hit.rcs, ray.x);
        close(hit.radial_speed, -speed.dot(ray));
    }
    // Zero backscatter still occludes the wall.
    let visible = radar
        .scan(&world, Frame::IDENTITY, speed, None, &[2., 0.])
        .unwrap();
    assert_eq!(visible[4].body, Some(mount));
    close(visible[4].range, 1.75);
    close(visible[4].rcs, 0.);
    close(visible[4].radial_speed, -3.);
    close(visible[0].rcs, 1.5);
}

#[test]
fn strict_range_limits_ignore_near_geometry_and_reject_hits_at_far() {
    let radar = Radar::new(1, 1, 1., 0., 1., 5.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.add_body(sphere(0.5 * Vec3::X, 0.25));
    let target = world.add_body(Body::capsule(1., 5.5 * Vec3::X, 0.5, 2.).unwrap());
    let scan = |world: &System| {
        radar
            .scan(world, Frame::IDENTITY, Vec3::ZERO, None, &[])
            .unwrap()
    };
    assert_eq!(scan(&world)[0].body, None);
    world.body_mut(target).unwrap().position.x -= 0.125;
    let hits = scan(&world);
    assert_eq!(hits[0].body, Some(target));
    close(hits[0].range, 4.875);
}

#[test]
fn invalid_settings_and_body_coefficients_fail_cleanly() {
    for (w, h, fov, vfov, near, far) in [
        (0, 1, 1., 1., 0., 10.),
        (1, 0, 1., 1., 0., 10.),
        (usize::MAX, 2, 1., 1., 0., 10.),
        ((1 << 21) + 1, 1, 1., 1., 0., 10.),
        (1, 1, -1., 0., 0., 10.),
        (1, 1, TAU + 0.1, 1., 0., 10.),
        (1, 1, 1., PI + 0.1, 0., 10.),
        (1, 1, 1., f64::NAN, 0., 10.),
        (1, 1, 1., 1., -1., 10.),
        (1, 1, 1., 1., 10., 10.),
        (1, 1, 1., 1., 0., f64::INFINITY),
    ] {
        assert!(Radar::new(w, h, fov, vfov, near, far).is_none());
    }
    let radar = Radar::new(1, 1, 0., 0., 0., 10.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.add_body(sphere(Vec3::X, 0.25));
    for bad in [&[0., 1.][..], &[-1.], &[f64::NAN], &[f64::INFINITY]] {
        assert!(radar
            .scan(&world, Frame::IDENTITY, Vec3::ZERO, None, bad)
            .is_none());
    }
    let bad_pose = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..Frame::IDENTITY
    };
    assert!(radar
        .scan(&world, bad_pose, Vec3::ZERO, None, &[])
        .is_none());
    assert!(radar
        .scan(
            &world,
            Frame::IDENTITY,
            Vec3::new(0., f64::NAN, 0.),
            None,
            &[]
        )
        .is_none());
}
