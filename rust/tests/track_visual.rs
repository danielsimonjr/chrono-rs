//! The primitive visualization shapes of track assemblies against the visual models of the C++
//! bodies and links (src/tests/rust/track-visual.sh): seven assemblies, every body up to the third
//! shoe, the tensioner and the shocks. Tolerance: 1e-14 m for points and lengths (products and
//! rotations of coordinates below 1 m); colors are equal.
use chrono_rs::{
    driveline::track::{
        DoublePinTopology, RigDynamics, TrackAssemblyDescription, TrackAssemblyParts, TrackShoe,
        TrackTestRig, VisualLink, VisualPart, VisualSelection, VisualShape,
    },
    math::{Quat, Vec3},
};

const FILES: [&str; 7] = [
    "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "../../rust/tests/track-rig-rotational.json",
    "../../rust/tests/track-rig-rollers.json",
    "../../rust/tests/track-rig-double-two.json",
];

fn data(path: &str) -> Option<String> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{path}")).ok()
}

fn build(file: &str) -> (TrackAssemblyParts, RigDynamics) {
    let parts = TrackAssemblyDescription::from_json(&data(file).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let rig = TrackTestRig::new(&parts, true).unwrap();
    let rig = RigDynamics::new(&parts, rig, true).unwrap();
    (parts, rig)
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

#[test]
fn shapes_match_the_real_visual_models() {
    let rows: Vec<Vec<f64>> = include_str!("track-visual.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut kinds = [0; 5];
    let mut links = [0; 2];
    for (case, file) in FILES.iter().enumerate() {
        let (parts, rig) = build(file);
        let a = &rig.assembly;
        let v = a.visuals(&parts, VisualSelection::ALL).unwrap();
        let mine = |kind: f64| {
            let case = case as f64;
            rows.iter().filter(move |r| r[0] == kind && r[1] == case)
        };
        let end = a.shoes[3];
        let of = |body: usize| -> Vec<&VisualPart> {
            v.parts.iter().filter(|p| p.body == body).collect()
        };
        for body in 1..end {
            let count = mine(0.).filter(|r| r[2] == body as f64).count();
            assert_eq!(of(body).len(), count, "{file} body {body}");
        }
        let mut close = |a: Vec3, b: Vec3, r: &[f64]| {
            worst = worst.max((a - b).norm());
            assert!((a - b).norm() <= 1e-14, "{file} {r:?}: {a:?} {b:?}");
        };
        for r in mine(0.) {
            let part = of(r[2] as usize)[r[3] as usize];
            kinds[r[4] as usize] += 1;
            let (p, q) = (v3(&r[5..8]), Quat::new(r[8], r[9], r[10], r[11]));
            match &part.shape {
                VisualShape::Sphere { center, radius } => {
                    assert_eq!((r[4], *radius), (0., r[12]));
                    close(*center, p, r);
                }
                VisualShape::Box { frame, size } => {
                    assert_eq!(r[4], 1.);
                    close(frame.position, p, r);
                    close(*size, v3(&r[12..15]), r);
                    for axis in [Vec3::X, Vec3::Y] {
                        close(frame.rotation.rotate(axis), q.rotate(axis), r);
                    }
                }
                VisualShape::Cylinder { ends, radius } => {
                    assert_eq!(r[4], 2.);
                    assert!((radius - r[12]).abs() <= 1e-15);
                    let half = q.rotate(Vec3::Z) * (r[13] / 2.);
                    close(ends[0], p - half, r);
                    close(ends[1], p + half, r);
                }
                VisualShape::Outline { frame, pieces } => {
                    assert_eq!((r[4], *pieces as f64), (3., r[12]));
                    close(frame.position, p, r);
                    close(frame.rotation.rotate(Vec3::Y), q.rotate(Vec3::Y), r);
                }
                VisualShape::Mesh { vertices, faces } => {
                    assert_eq!(r[4], 4.);
                    assert_eq!([vertices.len() as f64, faces.len() as f64], r[12..14]);
                    let same = |c: &&Vec<f64>| c[2..4] == r[2..4];
                    for (v, c) in vertices.iter().zip(mine(1.).filter(same)) {
                        close(*v, v3(&c[5..8]), c);
                    }
                    for (f, c) in faces.iter().zip(mine(2.).filter(same)) {
                        assert_eq!(f.map(|i| i as f64), c[5..8]);
                    }
                }
            }
            let color = part.color.map(|c| c.map(f64::from));
            assert_eq!(color.is_some(), r[15] == 1., "{file} {r:?}");
            // The table prints the float colors with their double digits.
            assert!(color.is_none_or(|c| c == r[16..19]), "{file} {r:?}");
        }
        let drawn = |i: usize| match i {
            0 => v.tensioner,
            i => v.shocks[i - 1],
        };
        let count = (0..=a.arms.len()).filter(|&i| drawn(i).is_some()).count();
        assert_eq!(count, mine(3.).count(), "{file}");
        for r in mine(3.) {
            links[r[3] as usize] += 1;
            let want = if r[3] == 1. {
                VisualLink::Spring {
                    radius: r[4],
                    resolution: r[5] as usize,
                    turns: r[6],
                }
            } else {
                VisualLink::Segment
            };
            assert_eq!(drawn(r[2] as usize), Some(want));
        }
    }
    eprintln!("worst {worst:e}, shapes {kinds:?}, links {links:?}");
    assert!(kinds[1..].iter().all(|&n| n > 5) && links.iter().all(|&n| n > 5));
}

// Each switch draws its part alone, and none draws nothing.
#[test]
fn the_selection_draws_the_chosen_parts() {
    let (parts, rig) = build(FILES[5]);
    let a = &rig.assembly;
    let none = a.visuals(&parts, VisualSelection::default()).unwrap();
    assert!(none.parts.is_empty() && none.tensioner.is_none());
    assert!(none.shocks.iter().all(Option::is_none));
    let bodies = |select: VisualSelection| {
        let mut list: Vec<_> = a.visuals(&parts, select).unwrap().parts;
        list.dedup_by_key(|p| p.body);
        list.iter().map(|p| p.body).collect::<Vec<_>>()
    };
    let off = VisualSelection::default;
    let cases = [
        (
            VisualSelection {
                sprocket: true,
                ..off()
            },
            vec![a.sprocket],
        ),
        (
            VisualSelection {
                idler: true,
                ..off()
            },
            vec![a.carrier],
        ),
        (
            VisualSelection {
                suspension: true,
                ..off()
            },
            a.arms.clone(),
        ),
        (
            VisualSelection {
                idler_wheel: true,
                ..off()
            },
            vec![a.idler_wheel],
        ),
        (
            VisualSelection {
                road_wheel: true,
                ..off()
            },
            a.road_wheels.clone(),
        ),
        (
            VisualSelection {
                roller: true,
                ..off()
            },
            a.rollers.clone(),
        ),
        (
            VisualSelection {
                shoe: true,
                ..off()
            },
            a.shoes.clone(),
        ),
    ];
    for (select, want) in cases {
        assert_eq!(bodies(select), want, "{select:?}");
    }
    // Parts of another assembly are refused.
    let (marder, _) = build("Marder/track_assembly/assembly_sp_joints_shafts_0.json");
    assert!(a.visuals(&marder, VisualSelection::ALL).is_none());
}

// A single wheel draws one cylinder over its width.
#[test]
fn a_single_wheel_draws_one_cylinder() {
    let (parts, _) = build(FILES[0]);
    let mut wheel = parts.idler_wheel.clone();
    (wheel.double, wheel.gap) = (false, 0.);
    let [VisualShape::Cylinder { ends, radius }] = &wheel.visual_shapes()[..] else {
        panic!()
    };
    assert_eq!(*radius, wheel.radius);
    let y = wheel.width / 2.;
    assert_eq!(*ends, [Vec3::new(0., y, 0.), Vec3::new(0., -y, 0.)]);
}

// A sphere of the Visualization block comes first, then the boxes, then the cylinders. The other
// types are ignored, and a block without primitives draws nothing.
#[test]
fn the_primitives_of_a_shoe_are_grouped_by_type() {
    let shoe = "M113/track_shoe/M113_TrackShoeSinglePin.json";
    let with = |block: &str| {
        let read = |path: &str| {
            let text = data(path)?;
            if path != shoe {
                return Some(text);
            }
            let at = text.find("\"Visualization\"")?;
            Some(format!("{}\"Visualization\": {block} }}", &text[..at]))
        };
        TrackAssemblyDescription::from_json(&data(FILES[0]).unwrap())
            .unwrap()
            .load(read)
    };
    let list = r#"{ "Primitives": [
        { "Type": "CYLINDER", "Location": [0, 0, 1], "Axis": [0, 2, 0], "Radius": 0.1, "Length": 4 },
        { "Type": "HULL", "Filename": "x" },
        { "Type": "SPHERE", "Location": [1, 2, 3], "Radius": 0.5 } ] }"#;
    let parts = with(list).unwrap();
    let rig = TrackTestRig::new(&parts, true).unwrap();
    let a = RigDynamics::new(&parts, rig, true).unwrap().assembly;
    let shapes = a.visuals(&parts, VisualSelection::ALL).unwrap().parts;
    let mine: Vec<_> = shapes.iter().filter(|p| p.body == a.shoes[0]).collect();
    let [sphere, cylinder] = mine[..] else {
        panic!("{mine:?}")
    };
    let center = Vec3::new(1., 2., 3.);
    assert_eq!(
        sphere.shape,
        VisualShape::Sphere {
            center,
            radius: 0.5
        }
    );
    let ends = [Vec3::new(0., -2., 1.), Vec3::new(0., 2., 1.)];
    assert_eq!(cylinder.shape, VisualShape::Cylinder { ends, radius: 0.1 });
    assert_eq!(cylinder.color, Some([0.4, 0.1, 0.1]));
    assert!(with("{}").unwrap().shoe_primitives.is_empty());
    let bad = r#"{ "Primitives": [ { "Type": "SPHERE", "Location": [1, 2, 3], "Radius": -1 } ] }"#;
    assert!(with(bad).is_none());
}

// AddConnectorVisualization1 and 2 (DoublePinShoeSpec::connector_visual_shapes): per connector
// body two end caps of connector_width and a box; one body spans the shoe width with two
// connectors, each of two bodies carries one connector at its side.
#[test]
fn connector_shapes_follow_the_connector_width_and_topology() {
    for file in [FILES[1], FILES[6]] {
        let (parts, _) = build(file);
        let TrackShoe::DoublePin(shoe) = &parts.shoe else {
            panic!("{file}")
        };
        let (shapes, color) = shoe.connector_visual_shapes();
        let two = shoe.shoe.topology == DoublePinTopology::TwoConnectors;
        assert_eq!(shapes.len(), if two { 3 } else { 6 }, "{file}");
        assert_eq!(color.is_none(), two);
        for shape in &shapes {
            match shape {
                VisualShape::Cylinder {
                    ends: [a, b],
                    radius,
                } => {
                    assert!(((b.y - a.y) - shoe.connector_width).abs() < 1e-15);
                    assert_eq!(*radius, shoe.shoe.connector_radius);
                }
                VisualShape::Box { size, .. } => assert_eq!(size.y, shoe.connector_width),
                other => panic!("{other:?}"),
            }
        }
    }
}

// ChTrackShoeBandBushing::AddWebVisualization (BandShoe::web_visual_shapes) draws a web segment
// of BandShoe::web_segment length; ChTrackShoeBand::ToothMesh (BandShoe::tooth_mesh) gives the
// two faces of the profile and the tooth surface between them.
#[test]
fn web_and_tooth_shapes_of_the_band_shoe() {
    let (parts, _) = build(FILES[2]);
    let TrackShoe::Band(shoe) = &parts.shoe else {
        panic!()
    };
    let (_, _, length) = shoe.web_segment();
    let [web, hinge] = shoe.web_visual_shapes();
    let VisualShape::Box { size, .. } = web else {
        panic!("{web:?}")
    };
    assert_eq!(size.x, length);
    assert!(matches!(hinge, VisualShape::Cylinder { ends: [a, _], .. } if a.x == length / 2.));
    let Some(VisualShape::Mesh { vertices, faces }) = shoe.tooth_mesh(0.1) else {
        panic!()
    };
    let n = vertices.len() / 2 - 1;
    assert!(n > 1);
    assert_eq!(faces.len(), 4 * (n - 1));
    assert!(vertices[..n + 1]
        .iter()
        .all(|v| (v.y - (0.1 + shoe.tooth_width / 2.)).abs() < 1e-15));
    assert!(faces.iter().flatten().all(|&i| i < vertices.len()));
}

#[test]
fn missing_optional_idler_mesh_keeps_both_rims() {
    let text = data("M113/idler_wheel/M113_DoubleIdlerWheel_Left.json").unwrap();
    let missing = text.replace("vehicle/M113/meshes/Idler_L.obj", "missing-idler.obj");
    assert_ne!(text, missing);
    let wheel = chrono_rs::driveline::track::TrackWheel::from_json(&missing).unwrap();
    let shapes = wheel.visual_shapes();
    assert!(matches!(
        &shapes[..],
        [VisualShape::Cylinder { .. }, VisualShape::Cylinder { .. }]
    ));
}
