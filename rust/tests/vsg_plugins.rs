//! Force networks, vibration modes and flexible bodies against the plugins of chrono_vsg, from
//! src/tests/rust/vsg-plugins.sh.
use chrono_rs::{
    color::{Color, Colormap},
    math::{Frame, Quat, Vec3},
    render::{
        fea::{circular_section, rectangular_section},
        plugins::{
            automatic_range, increment_pose, BeamData, Bond, Colors, FlexibleBody, FlexibleData,
            ForceNetwork, ModalView, NetworkSettings, Quantity, Shape,
        },
        Camera, Scene, Sun, View,
    },
};

fn rows() -> Vec<Vec<f64>> {
    let row = |line: &str| line.split(',').map(|v| v.parse().unwrap()).collect();
    include_str!("vsg-plugins.csv").lines().map(row).collect()
}

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(xyz(v), quat(&v[3..]))
}

fn single(v: &[f64]) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}

/// Largest difference of the axes of two rotations.
fn turn(a: Quat, b: Quat) -> f64 {
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let error = axes.map(|axis| (a.rotate(axis) - b.rotate(axis)).norm());
    error.into_iter().fold(0., f64::max)
}

#[test]
fn force_networks_match_chrono_vsg() {
    let rows = rows();
    let mut settings = NetworkSettings::default();
    let mut largest = 0f64;
    let mut count = 0;
    let mut bonds = vec![];
    for (i, r) in rows.iter().enumerate() {
        if r[0] == 0. {
            settings = NetworkSettings {
                lines: r[1] == 0.,
                colors: match r[2] as i32 {
                    -1 => Colors::Ramp(Color::new(0., 0., 1.), Color::new(1., 0., 0.)),
                    map => Colors::Map(Colormap::ALL[map as usize]),
                },
                range: [r[3], r[4]],
                radius: [r[5], r[6]],
            };
            bonds.clear();
        }
        if r[0] != 1. && r[0] != 2. {
            continue;
        }
        let color = single(&r[8..]);
        bonds.push(Bond {
            points: [single(&r[1..]), single(&r[4..])],
            value: r[7] as f32,
            color: (r[8] >= 0.).then(|| Color::new(color[0], color[1], color[2])),
            radius: (r[11] >= 0.).then_some(r[11] as f32),
        });
        // The last segment of a set: compare the whole set.
        if rows.get(i + 1).is_some_and(|next| next[0] == r[0]) {
            continue;
        }
        let expected = &rows[i + 1 - bonds.len()..=i];
        for (p, r) in settings.particles(&bonds).zip(expected) {
            let v = &r[12..];
            let color = if settings.lines {
                v
            } else {
                largest = largest
                    .max((p.frame.position - xyz(v)).norm())
                    .max((p.scale - xyz(&v[7..])).norm());
                // The quaternion of a segment without a length is the identity in both.
                largest = largest.max(turn(p.frame.rotation, quat(&v[3..])));
                &v[10..]
            };
            let c = [p.color.r, p.color.g, p.color.b];
            for (a, b) in c.into_iter().zip(color) {
                largest = largest.max((f64::from(a) - b).abs());
            }
            count += 1;
        }
    }
    println!("network: {count} segments, {largest:e}");
    assert!(count == 48 && largest < 5e-7);
}

#[test]
fn force_network_has_a_capacity() {
    let mut scene = Scene::default();
    let mut network = ForceNetwork::new(&mut scene, 2, 12).unwrap();
    let view = View::new(Camera::default(), [64, 64], Sun::default());
    let count = |scene: &Scene| scene.pack(&view).unwrap().instances.len() / 16;
    assert_eq!(count(&scene), 0);
    let bond = |x: f32| Bond {
        points: [[x, 0., 0.], [x, 0., 1.]],
        value: 0.5,
        color: None,
        radius: None,
    };
    let bonds = [0., 1., 2.].map(bond);
    assert!(network.set(&mut scene, &bonds) && network.set(&mut scene, &bonds));
    assert_eq!(network.counts(), (2, 1, 2));
    assert_eq!(count(&scene), 2);
    network.settings.lines = true;
    assert!(network.set(&mut scene, &bonds[..1]));
    assert_eq!((network.counts(), count(&scene)), ((1, 0, 2), 1));
    assert!(network.set_visible(&mut scene, false));
    assert_eq!(count(&scene), 0);
    // A segment that is not finite leaves the image as it was.
    assert!(!network.set(&mut scene, &[bond(f32::NAN)]));
    assert_eq!(network.counts(), (1, 0, 2));
}

#[test]
fn modal_motion_matches_chrono_vsg() {
    let rows = rows();
    let of = |kind: f64| rows.iter().filter(move |r| r[0] == kind);
    let shapes = of(3.).map(|r| Shape {
        frequency: r[2],
        real: r[3..15].to_vec(),
        imaginary: r[15..].to_vec(),
        damping: None,
    });
    let mut view = ModalView::new(shapes.collect()).unwrap();
    let start: Vec<_> = of(5.).map(|r| frame(&r[1..])).collect();
    let (mut count, mut largest) = (0, 0f64);
    for r in of(4.) {
        view.select(r[1] as usize);
        view.set_amplitude(r[2]);
        view.set_speed(r[3]);
        view.fixed_frequency = r[4] != 0.;
        let dx = view.increment(r[5]);
        for (k, d) in dx.as_chunks::<6>().0.iter().enumerate() {
            let pose = increment_pose(start[k], d).unwrap();
            let expected = frame(&r[6 + 7 * k..]);
            largest = largest.max((pose.position - expected.position).norm());
            largest = largest.max(turn(pose.rotation, expected.rotation));
            count += 1;
        }
    }
    println!("modes: {count} poses, {largest:e}");
    assert!(count == 24 && largest < 1e-14);

    // A shape has a unit norm, so the largest possible increment is the amplitude.
    let mut still = ModalView::new(vec![Shape {
        real: vec![0.; 6],
        ..Shape::default()
    }])
    .unwrap();
    still.select(9);
    assert!(still.mode() == 1 && still.increment(0.3) == vec![0.; 6]);
    assert!(ModalView::new(vec![]).is_none());
    let wrong = |real: Vec<f64>, imaginary: Vec<f64>| Shape {
        real,
        imaginary,
        frequency: 1.,
        damping: None,
    };
    assert!(ModalView::new(vec![wrong(vec![1.; 6], vec![1.; 5])]).is_none());
    assert!(ModalView::new(vec![wrong(vec![1.; 6], vec![]), wrong(vec![1.; 5], vec![])]).is_none());
    assert!(ModalView::new(vec![wrong(vec![f64::NAN; 6], vec![])]).is_none());
}

fn body(rows: &[Vec<f64>]) -> (FlexibleData, usize) {
    let head = rows.iter().find(|r| r[0] == 10.).unwrap();
    let mut data = FlexibleData {
        coordinates: head[3] as usize,
        ..FlexibleData::default()
    };
    for r in rows {
        let v = &r[1..];
        let ids = |n: usize| -> Vec<usize> { v[..n].iter().map(|&i| i as usize).collect() };
        match r[0] as i32 {
            11 => {
                data.positions.push(xyz(v));
                data.offsets.push(v[3] as usize);
            }
            12 => data.psi.extend(v),
            13 => data.surface.push(ids(3).try_into().unwrap()),
            14 => data
                .solids
                .push((ids(4).try_into().unwrap(), v[4..].to_vec())),
            15 => data.beams.push(BeamData {
                nodes: ids(2).try_into().unwrap(),
                rotation: quat(&v[2..]),
                stiffness: v[6..150].to_vec(),
                section: match v[150] as i32 {
                    0 => vec![],
                    1 => circular_section(v[151], v[152] as usize),
                    _ => rectangular_section(v[151], v[152]),
                },
            }),
            _ => {}
        }
    }
    data.offsets.push(head[2] as usize);
    (data, head[7] as usize)
}

#[test]
fn flexible_bodies_match_chrono_vsg() {
    let rows = rows();
    let (data, sections) = body(&rows);
    let coordinates = data.coordinates;
    let view = FlexibleBody::new(data.clone(), sections).unwrap();
    let expected: Vec<_> = rows.iter().filter(|r| r[0] == 18.).collect();
    assert_eq!(view.triangles().len(), expected.len());
    for (t, r) in view.triangles().iter().zip(expected) {
        assert_eq!(t.map(f64::from), r[1..4]);
    }
    let (mut position, mut value, mut states) = (0f64, 0f64, 0);
    let mut shown = None;
    let mut vertex = 0;
    for r in &rows {
        let v = &r[1..];
        match r[0] as i32 {
            16 => {
                let quantity = Quantity::ALL[v[0] as usize];
                shown = view.show(frame(&v[2..]), &v[9..9 + coordinates], quantity, v[1]);
                assert!(shown.is_some());
                vertex = 0;
                states += 1;
            }
            17 => {
                let s = shown.as_ref().unwrap();
                position = position.max((s.positions[vertex] - xyz(v)).norm());
                assert_eq!(s.values[vertex].is_some(), v[3] != 0.);
                let error = (s.values[vertex].unwrap_or_default() - v[4]).abs();
                value = value.max(error / (1. + v[4].abs()));
                vertex += 1;
            }
            19 => {
                let s = shown.as_ref().unwrap();
                assert_eq!(vertex, s.positions.len());
                let [low, high] = automatic_range(s.values.iter().copied().flatten());
                let error = (low - v[0]).abs().max((high - v[1]).abs());
                assert!(error < 1e-12 * (high - low), "range {low} {high}");
            }
            _ => {}
        }
    }
    println!("flexible body: {states} states, position {position:e} m, value {value:e}");
    assert!(states == 9 && position < 1e-13 && value < 1e-12);

    // Invalid data.
    let zero = vec![0.; coordinates];
    let show = |q: &[f64], scale: f64| view.show(Frame::IDENTITY, q, Quantity::None, scale);
    assert!(show(&zero, 1.).is_some());
    assert!(show(&zero[1..], 1.).is_none() && show(&zero, f64::NAN).is_none());
    assert!(FlexibleBody::new(data.clone(), 1).is_none());
    let mut wrong = data.clone();
    wrong.psi.pop();
    assert!(FlexibleBody::new(wrong, sections).is_none());
    let mut wrong = data.clone();
    wrong.surface[0][0] = 99;
    assert!(FlexibleBody::new(wrong, sections).is_none());
    let mut wrong = data;
    wrong.beams[0].nodes = [0, 1];
    assert!(FlexibleBody::new(wrong, sections).is_none());
    assert_eq!(automatic_range([]), [0., 1.]);
}
