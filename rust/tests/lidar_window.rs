//! Host C++ raygen and box slabs from src/tests/rust/lidar-window.sh.
use chrono_rs::{
    lidar::{Beam, Lidar, LidarWindow, ReturnMode},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::PI;

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} vs {b}");
}

#[test]
fn demo_walls_at_column_emission_times() {
    let lidar = Lidar::new(9, 2, PI, -0.125, 0.125, 0., 100.).unwrap();
    let mut rows = include_str!("lidar-window.csv").lines();
    for mode in 0..3 {
        let rotating = mode == 1;
        let dt = if mode == 2 { 0.01 } else { 0.125 };
        let mut world = System::new(Vec3::ZERO);
        world.step(0.25).unwrap();
        for (i, position) in [
            Vec3::new(0., 0., -1.),
            Vec3::new(0., -10., -3.),
            Vec3::new(0., 10., -3.),
        ]
        .into_iter()
        .enumerate()
        {
            let size = if i == 0 {
                Vec3::new(100., 100., 1.)
            } else {
                Vec3::new(100., 1., 100.)
            };
            let mut wall = Body::cuboid(1., position, size).unwrap();
            wall.mask = 0;
            wall.fixed = i != 2;
            if i == 2 {
                wall.velocity = Vec3::Y * 4.;
            }
            world.add_body(wall);
        }
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        if rotating {
            body.velocity = Vec3::new(1., -2., 0.);
        }
        let id = world.add_body(body);
        let offset = Frame::new(Vec3::new(-4., 0., 1.), Quat::IDENTITY);
        let start = LidarWindow::capture(&world, offset, Some(id)).unwrap();
        world.step(dt).unwrap();
        if rotating {
            world.body_mut(id).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, 0.375);
            world.body_mut(2).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, -0.25);
        }
        let end = world.body(id).unwrap().collision_frame() * offset;
        let result = lidar
            .scan_window(&world, &start, end, Beam::default())
            .unwrap();
        assert_eq!(result.returns.len(), 18);
        assert_eq!(result.column_times.len(), 9);
        assert_eq!(result.column_times[0], 0.25, "first beam");
        assert_eq!(result.column_times[8], 0.25 + dt * 8. / 9., "last beam");
        for (i, h) in result.returns.iter().enumerate() {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|n| n.parse().unwrap())
                .collect();
            let col = i % 9;
            assert_eq!(
                row[..5],
                [
                    f64::from(mode),
                    (i / 9) as f64,
                    col as f64,
                    f64::from(col == 0),
                    f64::from(col == 8)
                ]
            );
            close(result.column_times[col], row[5], 2e-8);
            assert_eq!(h.body.map_or(-1., |b| b as f64), row[6]);
            close(h.range, row[7], 2e-5);
            close(h.intensity, row[8], 5e-7);
            assert_eq!(row.len(), 12);
            for (a, b) in [h.point.x, h.point.y, h.point.z].into_iter().zip(&row[9..]) {
                close(a, *b, 2e-5);
            }
        }
        if !rotating {
            close(result.returns[0].range, 9.5 / 0.125_f64.cos(), 1e-12);
            close(
                result.returns[8].range,
                (9.5 + if mode == 2 { 0.16 / 9. } else { 4. / 9. }) / 0.125_f64.cos(),
                1e-12,
            );
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn overlapping_windows_reuse_keys_and_share_times_between_echoes() {
    let mut world = System::new(Vec3::ZERO);
    let mut sphere = Body::new(1., Vec3::X * 3.).unwrap();
    sphere.radius = 1.;
    sphere.velocity = Vec3::X;
    world.add_body(sphere);
    let start = LidarWindow::capture(&world, Frame::IDENTITY, None).unwrap();
    let lidar = Lidar::new(4, 1, 0., 0., 0., 0., 5.).unwrap();
    let scan = |s: &System, end| {
        lidar.scan_window(
            s,
            &start,
            end,
            Beam {
                sample_radius: 2,
                horizontal: 0.,
                vertical: 0.,
                mode: ReturnMode::Dual,
                ..Beam::default()
            },
        )
    };
    assert!(scan(&world, Frame::IDENTITY).is_none());
    world.step(0.5).unwrap();
    let result = scan(&world, Frame::IDENTITY).unwrap();
    for (col, echoes) in result.returns.as_chunks::<2>().0.iter().enumerate() {
        assert_eq!(result.column_times[col], col as f64 / 8.);
        for echo in echoes {
            close(echo.range, 2. + result.column_times[col], 1e-12);
        }
    }
    assert!(scan(&world, Frame::new(Vec3::ZERO, Quat::new(-1., 0., 0., 0.))).is_none());
    world.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, PI);
    assert!(scan(&world, Frame::IDENTITY).is_none());
    assert!(LidarWindow::capture(&world, Frame::IDENTITY, Some(1)).is_none());
    world.body_mut(0).unwrap().orientation = Quat::IDENTITY;
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    assert!(scan(&world, Frame::IDENTITY).is_none());
}

#[test]
fn short_object_motion_uses_chrono_minimum_interval() {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::capsule(1., Vec3::X * 5., 1., 2.).unwrap();
    body.velocity = Vec3::X * 6.;
    world.add_body(body);
    let window = LidarWindow::capture(&world, Frame::IDENTITY, None).unwrap();
    world.step(0.005).unwrap();
    let scan = Lidar::new(2, 1, 0., 0., 0., 0., 20.)
        .unwrap()
        .scan_window(&world, &window, Frame::IDENTITY, Beam::default())
        .unwrap();
    assert_eq!(scan.column_times, [0., 0.0025]);
    close(scan.returns[1].range, 4.005, 1e-12);
}

#[test]
fn stationary_target_does_not_walk_at_large_coordinates() {
    let mut world = System::new(Vec3::ZERO);
    let sensor = Frame::new(Vec3::X * 1e15, Quat::IDENTITY);
    let mut target = Body::new(1., sensor.position + Vec3::X * 8.).unwrap();
    target.radius = 1.;
    world.add_body(target);
    let start = LidarWindow::capture(&world, sensor, None).unwrap();
    world.step(0.125).unwrap();
    let lidar = Lidar::new(3, 1, 0., 0., 0., 0., 10.).unwrap();
    let scan = lidar
        .scan_window(&world, &start, sensor, Beam::default())
        .unwrap();
    assert_eq!(scan.returns, lidar.scan(&world, sensor, None).unwrap());
    assert_eq!(scan.returns[1].range, 7.);
}
