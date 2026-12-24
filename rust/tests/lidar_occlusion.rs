//! ChVulkanRTScene and host tracing from src/tests/rust/lidar-occlusion.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    lidar::{Beam, Lidar, LidarWindow},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    surface::TriangleMesh,
};

fn panel(x: f64, y: f64, half_y: f64, half_z: f64, speed: f64) -> Body {
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for k in 0..3 {
        for j in 0..5 {
            vertices.push(Vec3::new(
                0.,
                half_y * (j as f64 * 0.5 - 1.),
                half_z * (k as f64 - 1.),
            ));
            if k < 2 && j < 4 {
                let i = 5 * k + j;
                faces.extend([[i, i + 1, i + 5], [i + 1, i + 6, i + 5]]);
            }
        }
    }
    let mut body = Body::new(1., Vec3::new(x, y, 0.)).unwrap();
    body.mesh = Some(CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap());
    body.velocity = Vec3::Y * speed;
    body
}

fn scan(near: f64, far: f64) -> Lidar {
    Lidar::new(21, 3, 1.125, -0.140625, 0.140625, near, far).unwrap()
}

#[test]
fn two_moving_panels_occlude_three_background_objects() {
    for reverse in [false, true] {
        let mut world = System::new(Vec3::ZERO);
        world.step(0.25).unwrap();
        let mut ball = Body::new(1., Vec3::new(5., -2., 0.)).unwrap();
        ball.radius = 0.625;
        let mut bodies = [
            panel(9., 0., 3.5, 1.5, 0.),
            panel(4.5, 0.875, 1., 0.75, -12.),
            Body::cuboid(1., Vec3::new(3., 1.25, 0.), Vec3::new(0.25, 0.5, 1.)).unwrap(),
            panel(2., -0.625, 0.25, 0.25, 10.),
            ball,
        ];
        if reverse {
            bodies.reverse();
        }
        let id = |i: usize| if reverse { 4 - i } else { i };
        for mut body in bodies {
            body.mask = 0;
            world.add_body(body);
        }
        let pose = Frame::IDENTITY;
        let host = scan(0., 7.);
        let initial = host.scan_host(&world, pose, None).unwrap();
        let start = LidarWindow::capture(&world, pose, None).unwrap();
        world.step(0.125).unwrap();
        for (i, angle) in [(1, -0.5), (3, 0.375)] {
            world.body_mut(id(i)).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, angle);
        }
        let window = scan(0., 10.5)
            .scan_window(&world, &start, pose, Beam::default())
            .unwrap();
        let end = host.scan_host(&world, pose, None).unwrap();
        let clipped = scan(2.875, 7.).scan_host(&world, pose, None).unwrap();
        let scans = [initial, window.returns, end, clipped];
        let mut rows = include_str!("lidar-occlusion.csv").lines();
        for (mode, hits) in scans.iter().enumerate() {
            let mut counts = [0; 6];
            assert_eq!(hits.len(), 63);
            for col in 0..21 {
                for row in 0..3 {
                    let data: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|x| x.parse().unwrap())
                        .collect();
                    assert_eq!(data.len(), 10);
                    assert_eq!(data[..3], [mode as f64, row as f64, col as f64]);
                    let time = match mode {
                        0 => 0.25,
                        1 => window.column_times[col],
                        _ => world.time(),
                    };
                    assert!((time - data[3]).abs() < 2e-8);
                    let h = hits[21 * row + col];
                    let label = h.body.map_or(-1., |i| id(i) as f64);
                    assert_eq!(label, data[4], "mode {mode}, row {row}, col {col}");
                    counts[(label + 1.) as usize] += 1;
                    let values = [h.range, h.intensity, h.point.x, h.point.y, h.point.z];
                    for (a, b) in values.into_iter().zip(&data[5..]) {
                        let tolerance = if mode == 1 { 1e-6 } else { 1e-12 };
                        assert!(
                            (a - b).abs() < tolerance,
                            "mode {mode}, row {row}, col {col}: {a} vs {b}"
                        );
                    }
                }
            }
            if mode == 1 {
                assert_eq!(counts, [16, 13, 12, 9, 9, 4]);
            }
        }
        assert!(rows.next().is_none());
        // A moving panel hides the box even below the host sensor's near clip.
        // Ordinary scans skip clipped hits and retain the visible box behind it.
        let ordinary = scan(2.875, 7.).scan(&world, pose, None).unwrap();
        assert!((0..63).any(|i| scans[2][i].body == Some(id(3))
            && scans[3][i].body.is_none()
            && ordinary[i].body == Some(id(2))));
    }
}

#[test]
fn host_clip_near_inclusive_and_configured_max_extended() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(panel(2., 0., 1., 1., 0.));
    world.add_body(panel(5., 0., 1., 1., 0.));
    let hit = |near, far, ignore| {
        Lidar::new(1, 1, 0., 0., 0., near, far)
            .unwrap()
            .scan_host(&world, Frame::IDENTITY, ignore)
            .map(|h| h[0].body)
    };
    assert_eq!(hit(2., 3., None), Some(Some(0)));
    assert_eq!(hit(2.5, 4., None), Some(None));
    assert_eq!(hit(2.5, 4., Some(0)), Some(Some(1)));
    assert_eq!(hit(0., f64::MAX, None), None);
}
