//! The point cloud windows against sensor-window.csv of
//! src/tests/rust/sensor-graph.sh, and their images.
use chrono_rs::{
    lidar::MAX_RAYS,
    sensor::{CloudKind, CloudWindow},
};

fn kind(code: f64, clusters: f64) -> CloudKind {
    match code as u32 {
        0 => CloudKind::Lidar,
        1 => CloudKind::Radar,
        _ => CloudKind::Clusters(clusters as u32),
    }
}

// The vertices are equal. The matrices are closed forms: 1e-12 of the entry.
#[test]
fn windows_match_the_filters() {
    let text = include_str!("sensor-window.csv");
    let mut shown = CloudKind::Lidar;
    let (mut elements, mut drawn) = (Vec::new(), Vec::new());
    let mut counts = [0; 4];
    let mut worst = 0f64;
    for line in text.lines() {
        let v: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        counts[v[0] as usize] += 1;
        let f32s = |v: &[f64]| v.iter().map(|v| *v as f32).collect::<Vec<_>>();
        match v[0] as u32 {
            0 => {
                shown = kind(v[2], v[3]);
                (elements, drawn) = (Vec::new(), f32s(&v[5..9]));
            }
            1 => {
                let window = match shown {
                    CloudKind::Lidar => CloudWindow::lidar(drawn[0]),
                    _ => CloudWindow::radar(drawn[0], drawn[1], drawn[2], drawn[3]),
                };
                let window = window.unwrap();
                let size = [v[2] as u32, v[3] as u32];
                assert_eq!(window.size().unwrap_or([640, 480]), size);
                for (a, e) in window.matrix().iter().flatten().zip(&v[4..]) {
                    let error = (a - e).abs() / e.abs().max(1e-2);
                    worst = worst.max(error);
                    assert!(error < 1e-12, "{line}: {a}");
                }
                drawn = Vec::new();
            }
            2 => {
                let stride = shown.stride();
                elements.extend(f32s(&v[2..2 + stride]));
                drawn.extend(f32s(&v[2 + stride..]));
            }
            _ => {
                assert_eq!(drawn.len(), 6 * v[2] as usize);
                if shown == CloudKind::Clusters(0) {
                    assert_eq!(shown.vertices(&[1.; 8]).unwrap().count(), 0);
                } else {
                    let vertices = shown.vertices(&elements).unwrap();
                    assert_eq!(vertices.flatten().flatten().collect::<Vec<_>>(), drawn);
                }
            }
        }
    }
    assert_eq!(counts, [21, 21, 156, 21]);
    println!("largest error {worst:e}");
}

// The pixel of a point follows from the projection.
#[test]
fn points_fall_on_their_pixels() {
    let at = |image: &[u8], w: usize, x: usize, y: usize| -> [u8; 4] {
        *image[4 * (y * w + x)..].first_chunk().unwrap()
    };
    let lit = |image: &[u8]| image.chunks(4).filter(|p| p[..3] != [0; 3]).count();
    let black = [0, 0, 0, 255];
    // A quarter turn wide: a point at y = -x / 2 is a quarter of the image to
    // the right, and z = x / 2 a quarter up.
    let quarter = std::f32::consts::FRAC_PI_2;
    let radar = CloudWindow::radar(quarter, quarter, 0.5, 100.).unwrap();
    assert_eq!(radar.size(), Some([960, 960]));
    let near = [10., -4.8, 4.9, 0., 0., 0., 0.25, 0.];
    let image = radar.draw(CloudKind::Radar, &near, [40, 20]).unwrap();
    assert_eq!(at(&image, 40, 29, 14), [191, 64, 0, 255]);
    assert_eq!((lit(&image), at(&image, 40, 0, 0)), (1, black));
    // The last point covers the first, also from behind; a color stays below 1.
    let both = [near, [20., -9.6, 9.8, 0., 0., 0., 2., 0.]].concat();
    let image = radar.draw(CloudKind::Radar, &both, [40, 20]).unwrap();
    assert_eq!((lit(&image), at(&image, 40, 29, 14)), (1, [0, 255, 0, 255]));
    // Behind the radar, before the near and beyond the far plane, aside.
    for p in [
        [-10., 0., 0.],
        [0.4, 0., 0.],
        [101., 0., 0.],
        [10., 10.1, 0.],
        [10., 0., -10.1],
    ] {
        let point = [p[0], p[1], p[2], 0., 0., 0., 1., 0.];
        assert_eq!(
            lit(&radar.draw(CloudKind::Radar, &point, [40, 20]).unwrap()),
            0
        );
    }
    // Cluster 1 of 2 is half red, half green and a quarter blue.
    let point = [10., 0.1, 0.1, 0., 0., 0., 1., 1.];
    let image = radar
        .draw(CloudKind::Clusters(2), &point, [41, 21])
        .unwrap();
    assert_eq!(at(&image, 41, 20, 10), [128, 128, 64, 255]);
    assert_eq!(
        lit(&radar
            .draw(CloudKind::Clusters(0), &point, [40, 20])
            .unwrap()),
        0
    );
    // The lidar window: z of the sensor is up, seen from 30 degrees above, so
    // z = 10 m in a box of 20 m is 10 cos(30) / 40 above the middle.
    let lidar = CloudWindow::lidar(1.).unwrap();
    assert_eq!(lidar.size(), None);
    let image = lidar
        .draw(CloudKind::Lidar, &[0., 0., 10., 1.], [101, 100])
        .unwrap();
    assert_eq!(
        (lit(&image), at(&image, 101, 50, 71)),
        (1, [0, 255, 0, 255])
    );
    let image = lidar
        .draw(CloudKind::Lidar, &[0., 0., 24., 1.], [100, 100])
        .unwrap();
    assert_eq!(lit(&image), 0);
}

#[test]
fn invalid_windows_are_refused() {
    for zoom in [0., -1., f32::NAN, f32::INFINITY, 1e38] {
        assert!(CloudWindow::lidar(zoom).is_none(), "{zoom}");
    }
    let valid = [1., 0.5, 0.1, 100.];
    let radar = |[h, v, near, far]: [f32; 4]| CloudWindow::radar(h, v, near, far);
    assert!(radar(valid).is_some());
    for (i, bad) in [
        (0, 0.),
        (0, 3.15),
        (0, f32::NAN),
        (1, 0.),
        (1, 3.15),
        (1, 1e-4),
        (2, 0.),
        (2, 100.),
        (3, f32::INFINITY),
    ] {
        let mut v = valid;
        v[i] = bad;
        assert!(radar(v).is_none(), "{v:?}");
    }
    // The tallest window, and one of twice its height.
    let tallest = |h: f32| radar([h, 960. * h, 0.1, 100.]).map(|w| w.size().unwrap()[1]);
    assert_eq!(tallest(2f32.powi(-10)), Some(921_600));
    let rows = |rows: f32| radar([960. * 2f32.powi(-24), rows, 0.1, 100.]);
    assert_eq!(rows(1.).unwrap().size(), Some([960, 1 << 24]));
    assert!(rows(2.).is_none());
    let window = CloudWindow::lidar(1.).unwrap();
    for points in [&[][..], &[1.; 3], &[f32::NAN; 4], &[1.; 5]] {
        assert!(CloudKind::Lidar.vertices(points).is_none());
        assert!(window.draw(CloudKind::Lidar, points, [4, 4]).is_none());
    }
    assert!(CloudKind::Radar.vertices(&[1.; 4]).is_none());
    assert!(CloudKind::Clusters(0).vertices(&[1.; 4]).is_none());
    let point = [0., 0., 0., 1.];
    for size in [[0, 4], [4, 0], [MAX_RAYS + 1, 1], [usize::MAX, 2]] {
        assert!(window.draw(CloudKind::Lidar, &point, size).is_none());
    }
    assert!(window
        .draw(CloudKind::Lidar, &point, [MAX_RAYS, 1])
        .is_some());
}
