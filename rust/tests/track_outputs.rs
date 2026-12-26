//! What the parts of a tracked vehicle draw and write, against the real classes (src/tests/rust/track-outputs.sh):
//! `ChSprocket::CreateVisualizationMesh`, the band shoe tread files, colors, mass and web contact box, and the plot file
//! of `ChTrackTestRig`.
//!
//! Tolerances, declared before the comparison: 1e-15 m for the vertices and 1e-14 for the unit normals (largest errors
//! in the test bodies); indices, texts and masses are equal.
use chrono_rs::{
    driveline::track::{
        BandShoe, SprocketProfile, TestRigRoadDriver, TrackRigPlot, TrackShoe, TrackSprocket,
        MAX_GEAR_POINTS,
    },
    math::Vec3,
    vehicle_models,
};

const DATA: &str = include_str!("track-outputs.csv");
const NAME: &str = "M113_Tread";

fn rows(kind: &str) -> impl Iterator<Item = &'static str> + '_ {
    DATA.lines()
        .filter_map(move |l| l.split_once(',').filter(|r| r.0 == kind).map(|r| r.1))
}

fn numbers(kind: &str, case: usize) -> Vec<Vec<f64>> {
    rows(kind)
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == case as f64)
        .collect()
}

/// The lines of a text of a shoe, each with its end.
fn text(kind: &str, shoe: &str) -> String {
    rows(kind)
        .filter_map(|l| l.split_once(',').filter(|r| r.0 == shoe))
        .map(|r| format!("{}\n", r.1))
        .collect()
}

fn file(path: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/M113/");
    std::fs::read_to_string(format!("{root}{path}")).unwrap()
}

fn sprocket(case: usize) -> TrackSprocket {
    let json = match case {
        0 => file("sprocket/M113_SprocketSinglePin_Left.json"),
        1 => file("sprocket/M113_SprocketDoublePin_Left.json"),
        2 => file("sprocket/M113_SprocketBand_Left.json"),
        3 => vehicle_models::json("Marder_SprocketSinglePinLeft").unwrap(),
        _ => vehicle_models::json("M113_SprocketDoublePinLeft").unwrap(),
    };
    TrackSprocket::from_json(&json).unwrap()
}

fn band_shoe() -> BandShoe {
    BandShoe::from_json(&file("track_shoe/M113_TrackShoeBandBushing.json")).unwrap()
}

#[test]
fn the_gear_mesh_of_each_sprocket_equals_the_compiled_one() {
    for case in 0..5 {
        let head = numbers("0", case).remove(0);
        let mesh = sprocket(case)
            .visualization_mesh(head[1], head[2], head[3])
            .unwrap();
        assert_eq!(mesh.mesh.vertices().len() as f64, head[5], "case {case}");
        assert_eq!(mesh.mesh.faces().len() as f64, head[6]);
        assert_eq!(mesh.normals.len() as f64, head[7]);
        let largest = |kind: &str, got: &[Vec3]| {
            let expected = numbers(kind, case);
            assert_eq!(expected.len(), got.len());
            expected.iter().zip(got).fold(0f64, |w, (r, p)| {
                w.max((*p - Vec3::new(r[1], r[2], r[3])).norm())
            })
        };
        let vertices = largest("1", mesh.mesh.vertices());
        let normals = largest("3", &mesh.normals);
        println!("case {case}: vertices {vertices:e}, normals {normals:e}");
        assert!(vertices <= 1e-15 && normals <= 1e-14, "case {case}");
        let faces = numbers("2", case);
        for ((r, f), n) in faces
            .iter()
            .zip(mesh.mesh.faces())
            .zip(&mesh.normal_indices)
        {
            assert_eq!(r[1..4], f.map(|i| i as f64));
            assert_eq!(r[4..7], n.map(|i| i.unwrap() as f64));
        }
    }
}

#[test]
fn a_gear_mesh_needs_positive_bounded_sizes() {
    let gear = sprocket(0);
    let good = [0.15, 0.03, 0.05];
    for i in 0..3 {
        for bad in [0., -0.1, f64::NAN, f64::INFINITY] {
            let mut v = good;
            v[i] = bad;
            assert!(gear.visualization_mesh(v[0], v[1], v[2]).is_none(), "{v:?}");
        }
    }
    // The outline of 1.9 m: the point count passes the limit between these two steps.
    let points = |delta: f64| {
        gear.visualization_mesh(0.15, 0.03, delta)
            .map(|m| m.mesh.vertices().len() / 8)
    };
    let outline: f64 = gear
        .profile()
        .unwrap()
        .iter()
        .map(|p| p.length(false))
        .sum();
    assert!(points(outline / (MAX_GEAR_POINTS - 40) as f64).unwrap() <= MAX_GEAR_POINTS);
    assert!(points(outline / (MAX_GEAR_POINTS + 1) as f64).is_none());
    // A tooth arc that does not reach the addendum circle has no outline.
    let mut bad = gear;
    if let SprocketProfile::SinglePin { arc_radius, .. } = &mut bad.profile {
        *arc_radius = 0.01;
    }
    assert!(bad.profile().is_none() && bad.visualization_mesh(0.15, 0.03, 0.05).is_none());
}

#[test]
fn the_tread_files_of_a_band_shoe_equal_the_compiled_ones() {
    let shoe = band_shoe();
    assert_eq!(shoe.tread_wavefront().unwrap(), text("7", "0"));
    assert_eq!(shoe.tread_wavefront().unwrap(), text("7", "1"));
    assert_eq!(shoe.tread_povray(NAME).unwrap(), text("8", "1"));
    // The name of the JSON shoe has spaces, which no PovRay identifier has; the rest of its file is the same.
    let name = text("6", "0");
    let name = name.trim_end();
    assert_eq!(name, "M113 BandBushing TrackShoe");
    assert!(shoe.tread_povray(name).is_none());
    assert_eq!(text("8", "0").replace(name, NAME), text("8", "1"));
    assert_eq!(text("6", "1").trim_end(), NAME);
    assert_eq!(
        vehicle_models::tracked::tread_mesh_name("M113_TrackShoeBandBushing"),
        Some(NAME)
    );
    // A tooth arc shorter than half the flank has no profile.
    let mut bad = shoe;
    bad.tooth_arc_radius = 1e-3;
    assert!(bad.tread_wavefront().is_none() && bad.tread_povray(NAME).is_none());
}

#[test]
fn the_mass_web_box_and_colors_of_a_band_shoe_equal_the_compiled_ones() {
    let shoe = band_shoe();
    let web = shoe.web_contact_box();
    for r in (0..2).flat_map(|case| numbers("4", case)) {
        assert_eq!([shoe.tread_mass, shoe.web_mass], r[1..3]);
        assert_eq!(TrackShoe::Band(Box::new(shoe.clone())).mass(), r[3]);
        assert_eq!([web.center.x, web.center.y, web.center.z], r[4..7]);
        for (a, b) in [web.size.x, web.size.y, web.size.z].iter().zip(&r[7..10]) {
            assert!((a - b).abs() <= 1e-16);
        }
        // VehicleCollisionFamily::SHOE_FAMILY.
        assert_eq!(r[10], 6.);
    }
    let mut colors = 0;
    for line in rows("5") {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(BandShoe::color(r[0] as usize).map(f64::from), r[1..]);
        colors += 1;
    }
    assert_eq!(colors, 5);
}

#[test]
fn the_plot_file_of_a_track_rig_equals_the_compiled_one() {
    let mut plot = TrackRigPlot::new(0.0035).unwrap();
    let mut steps = 0;
    for line in rows("9") {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let points: Vec<Vec3> = r[2..]
            .chunks(3)
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        if plot.due(r[0], r[1] == 1.) {
            plot.collect(r[0], points[0], points[1], &points[2..]);
        }
        steps += 1;
    }
    assert_eq!(steps, 60);
    let expected: String = rows("10").map(|l| format!("{l}\n")).collect();
    assert_eq!(expected.lines().count(), 12);
    assert_eq!(plot.text(), expected);
    for bad in [-1e-9, f64::NAN, f64::INFINITY] {
        assert!(TrackRigPlot::new(bad).is_none());
    }
    // A row that would pass the limit is dropped.
    let far = vec![Vec3::new(1.23456, 2.34567, 3.45678); 1 << 16];
    let mut plot = TrackRigPlot::new(0.).unwrap();
    for _ in 0..20 {
        plot.collect(0., far[0], far[1], &far);
    }
    let len = plot.text().len();
    assert!(len <= TrackRigPlot::MAX_BYTES && len > TrackRigPlot::MAX_BYTES / 2);
}

#[test]
fn the_road_driver_has_the_compiled_message() {
    assert_eq!(
        rows("11").collect::<Vec<_>>(),
        [TestRigRoadDriver::INFO_MESSAGE]
    );
}
