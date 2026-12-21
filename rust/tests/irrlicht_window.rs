use chrono_rs::{
    math::{Frame, Quat, Vec3},
    path_view::{Camera, Marker, PathView, ViewKey},
};

const MARKERS: [Marker; 3] = [
    Marker {
        body: 0,
        local: Vec3::new(0.5, -0.5, 0.),
        color: [255, 0, 0],
    },
    Marker {
        body: 1,
        local: Vec3::new(0., 0.5, 0.),
        color: [0, 255, 0],
    },
    Marker {
        body: 2,
        local: Vec3::new(0., 0.5, 0.),
        color: [0, 0, 255],
    },
];

#[test]
fn paths_window_keyboard_and_marker_pass() {
    let poses = include_str!("irrlicht-paths.csv")
        .lines()
        .flat_map(|line| {
            let values: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            [2, 15, 28].map(|i| {
                let v = &values[i..];
                Frame {
                    position: Vec3::new(v[0], v[1], v[2]),
                    rotation: Quat::new(v[3], v[4], v[5], v[6]),
                }
            })
        })
        .collect();
    let mut window = PathView::new(poses, 3, 0.01);
    let mut events = [0; 2];
    let rows = include_str!("irrlicht-window.csv").lines();
    assert_eq!(rows.clone().count(), 115);
    for line in rows {
        let row: Vec<i32> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 20);
        let view = window.as_mut().unwrap();
        let op = row[0];
        if op == 0 {
            view.tick();
        } else {
            let key = [
                ViewKey::Space,
                ViewKey::Step,
                ViewKey::Reset,
                ViewKey::Escape,
            ][op.unsigned_abs() as usize - 1];
            events[usize::from(op > 0)] += 1;
            assert_eq!(events, row[3..5]);
            if !view.key(key, op < 0) {
                assert_eq!(op, 4);
                assert_eq!(&row[5..], &[0; 15]);
                window = None;
                continue;
            }
        }
        assert_eq!(view.index(), row[1] as usize);
        assert_eq!(view.paused(), row[2] == 1);
        let frame = view.render_markers(&MARKERS, [0; 3]).unwrap();
        let mut expected = [0, 0, 0, 255].repeat(800 * 600);
        for (i, marker) in MARKERS.iter().enumerate() {
            let (x, y) = (row[5 + 2 * i], row[6 + 2 * i]);
            let j = 11 + 3 * i;
            assert_eq!(&row[j..j + 3], &[25, 25 * x, 25 * y]);
            for v in y - 2..=y + 2 {
                for u in x - 2..=x + 2 {
                    let k = 4 * (v * 800 + u) as usize;
                    expected[k..k + 3].copy_from_slice(&marker.color);
                }
            }
        }
        assert!(frame == expected, "marker pixels differ for {line}");
    }
    assert!(window.is_none());
    assert_eq!(events, [6, 6]);
}

#[test]
fn clip_overlay_hide_and_limit_marker_frames() {
    let mut view = PathView::new(vec![Frame::IDENTITY], 1, 0.01).unwrap();
    assert!(view.set_camera(Camera {
        eye: Vec3::ZERO,
        target: Vec3::Z,
        width: 4,
        height: 4,
        ..Camera::default()
    }));
    let red = Marker {
        local: Vec3::Z,
        ..MARKERS[0]
    };
    let blue = Marker {
        color: [0, 0, 255],
        ..red
    };
    let hidden = Marker {
        local: -Vec3::Z,
        ..red
    };
    assert_eq!(
        view.render_markers(&[red, blue, hidden], [1, 2, 3])
            .unwrap(),
        [0, 0, 255, 255].repeat(16)
    );
    assert_eq!(
        view.render_markers(&[hidden], [1, 2, 3]).unwrap(),
        [1, 2, 3, 255].repeat(16)
    );
    assert!(view.render_markers(&[MARKERS[1]], [0; 3]).is_none());
    assert!(view.render_markers(&vec![red; 16385], [0; 3]).is_none());
    assert!(view.set_camera(Camera {
        width: 4096,
        height: 4096,
        ..Camera::default()
    }));
    assert!(view.render_markers(&[], [0; 3]).is_none());
}
