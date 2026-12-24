use chrono_rs::{
    math::{Frame, Quat, Vec3},
    path_view::{Camera, PathView},
};

#[test]
fn pause_step_and_reset_with_the_demo_poses() {
    let rows: Vec<Vec<f64>> = include_str!("irrlicht-paths.csv")
        .lines()
        .map(|row| row.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 101);
    let poses = rows
        .iter()
        .flat_map(|row| {
            assert_eq!(row.len(), 41);
            row[2..].as_chunks::<13>().0.iter().map(|r| Frame {
                position: Vec3::new(r[0], r[1], r[2]),
                rotation: Quat::new(r[3], r[4], r[5], r[6]),
            })
        })
        .collect();
    let mut view = PathView::new(poses, 3, 0.01).unwrap();
    let markers = [Vec3::new(0.5, -0.5, 0.), Vec3::Y * 0.5, Vec3::Y * 0.5];
    let initial = [0, 1, 2].map(|i| view.track(i, markers[i]));
    assert!(view.paused());
    assert!(!view.tick());
    for row in &rows {
        assert_eq!(view.index(), row[0] as usize);
        assert!((view.time() - row[1]).abs() < 2e-15);
        for (i, local) in markers.into_iter().enumerate() {
            let (p, projection) = view.track(i, local).unwrap();
            let screen = projection.unwrap();
            assert!(screen.visible);
            let j = 2 + i * 13;
            let r = &row[j..j + 13];
            for (actual, expected) in [
                p.x,
                p.y,
                p.z,
                screen.pixel[0],
                screen.pixel[1],
                screen.depth,
            ]
            .iter()
            .zip(&r[7..])
            {
                assert!(
                    (actual - expected).abs() < 1e-10,
                    "step {} body {i}: {actual} vs {expected}",
                    view.index()
                );
            }
        }
        if view.index() == 32 {
            view.set_paused(true);
            let stopped = view.track(1, markers[1]);
            assert!(!view.tick());
            assert_eq!(stopped, view.track(1, markers[1]));
            assert!(view.single_step());
            assert!(view.paused());
            assert_ne!(stopped, view.track(1, markers[1]));
        } else {
            view.set_paused(false);
            view.tick();
        }
    }
    assert!(view.paused());
    assert!(!view.single_step());
    view.reset();
    assert_eq!(view.time(), 0.);
    assert!(view.paused());
    assert_eq!(initial, [0, 1, 2].map(|i| view.track(i, markers[i])));
}

#[test]
fn frustum_and_camera_changes() {
    let mut view = PathView::new(vec![Frame::IDENTITY], 1, 1.).unwrap();
    assert!(view.pose(1).is_none());
    assert!(!view.set_camera(Camera {
        target: view.camera().eye,
        ..Camera::default()
    }));
    assert_eq!(view.camera(), Camera::default());
    let camera = Camera {
        eye: Vec3::ZERO,
        target: Vec3::Z,
        near: 0.5,
        far: 10.,
        ..Camera::default()
    };
    assert!(view.set_camera(camera));
    assert!(camera.project(-Vec3::Z).is_none());
    assert_eq!(camera.project(Vec3::Z).unwrap().pixel, [400., 300.]);
    assert!(!camera.project(Vec3::Z * 0.25).unwrap().visible);
    assert!(!camera.project(Vec3::Z * 11.).unwrap().visible);
    assert!(!camera.project(Vec3::new(3., 0., 1.)).unwrap().visible);
    assert!(camera.project(Vec3::new(0.25, 0., 1.)).unwrap().pixel[0] < 400.);
    assert!(PathView::new(vec![], 1, 1.).is_none());
    assert!(PathView::new(vec![Frame::IDENTITY], 2, 1.).is_none());
    assert!(PathView::new(vec![Frame::IDENTITY], 1, f64::NAN).is_none());
}
