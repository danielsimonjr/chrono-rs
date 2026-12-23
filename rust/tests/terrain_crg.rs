//! CRGTerrain (CRGTerrain.h) on OpenCRG roads of data/vehicle/terrain/crg_roads.
//! OpenCRG is not in the tree, so the compiled class cannot be built: every
//! check is a closed form or a property of the file itself (the recorded end
//! of the reference line, the long-section values, the circle radius).
use chrono_rs::{
    math::Vec3,
    terrain::{CrgRoad, CrgTerrain, CRG_NORMAL_DELTA},
};

const HALFROUND: &[u8] = include_bytes!("../../data/vehicle/terrain/crg_roads/halfround_10in.crg");
const CIRCLE: &[u8] = include_bytes!("../../data/vehicle/terrain/crg_roads/circle_50m_left.crg");
const BANKED: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_curved_banked_sloped.crg");
const STRAIGHT: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_straight.crg");
const MINIMAL: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_straight_minimalist.crg");
const DOUBLE: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_straight_double.crg");
const BANKED_ONLY: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_banked.crg");
const SLOPED: &[u8] = include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_sloped.crg");
const CURVED: &[u8] = include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_curved.crg");
const CURVED_MINIMAL: &[u8] =
    include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_curved_minimalist.crg");
const ARC: &[u8] = include_bytes!("../../data/vehicle/terrain/crg_roads/handmade_arc.crg");

/// Positions, uv round trips and interpolation: double arithmetic on
/// single-precision headings.
const TOL: f64 = 1e-9;

// Big-endian f32 records of a KRBI file, after the line of `$`.
fn records(bytes: &[u8], channels: usize) -> Vec<Vec<f64>> {
    let start = bytes.windows(9).position(|w| w == b"\n$$$$$$$$").unwrap() + 1;
    let start = start + bytes[start..].iter().position(|&b| b == b'\n').unwrap() + 1;
    bytes[start..]
        .chunks_exact(4 * channels)
        .map(|r| {
            r.as_chunks::<4>()
                .0
                .iter()
                .map(|c| f64::from(f32::from_be_bytes(*c)))
                .collect()
        })
        .collect()
}

#[test]
fn a_straight_road_maps_uv_to_xy_and_interpolates_the_long_sections() {
    let road = CrgRoad::parse(HALFROUND).unwrap();
    assert_eq!(road.u_range(), [0., 100.]);
    assert_eq!(road.v_range(), [-3., 3.]);
    assert_eq!(road.increments(), [0.01, 3.]);
    let rows = records(HALFROUND, 3);
    for (i, v) in [(0usize, -3.), (5012, 0.), (5020, 3.), (10000, 0.)] {
        let u = i as f64 * 0.01;
        let [x, y] = road.uv_to_xy(u, v);
        assert!((x - u).abs() < TOL && (y - v).abs() < TOL);
        let j = ((v + 3.) / 3.) as usize;
        assert_eq!(road.uv_to_z(u, v), rows[i][j]);
    }
    // Halfway between nodes and sections: the bilinear mean.
    let (u, v) = (50.125, 1.5);
    let i = 5012;
    let mean = 0.25 * (rows[i][1] + rows[i][2] + rows[i + 1][1] + rows[i + 1][2]);
    assert!((road.uv_to_z(u, v) - mean).abs() < 1e-12);
    // The 10 in (0.254 m) half round peaks on the line.
    let peak = (0..10001)
        .map(|i| road.uv_to_z(i as f64 * 0.01, 0.))
        .fold(0., f64::max);
    assert!((peak - 0.254).abs() < 1e-3, "{peak}");
    let [u, v] = road.xy_to_uv(42.3456, -1.25);
    assert!((u - 42.3456).abs() < TOL && (v + 1.25).abs() < TOL);
    assert!(!road.is_closed());
}

#[test]
fn a_circle_closes_with_the_recorded_end_and_keeps_its_radius() {
    let road = CrgRoad::parse(CIRCLE).unwrap();
    let [u0, u1] = road.u_range();
    assert_eq!([u0, u1], [0., 313.8]);
    // reference_line_end_x/y of the header.
    let [x, y] = road.uv_to_xy(u1, 0.);
    assert_eq!([x, y], [4.0017482788618354e-04, -1.9999961709593586e-01]);
    assert!(road.is_closed());
    // A left turn of radius 50 m: its centre is the mean of the nodes,
    // spread evenly around the whole circle.
    let nodes: Vec<[f64; 2]> = (0..1570)
        .map(|i| road.uv_to_xy(i as f64 * 0.2, 0.))
        .collect();
    let centre = [0, 1].map(|c| nodes.iter().map(|p| p[c]).sum::<f64>() / 1570.);
    // The polyline of 1570 chords of 0.2 m closes with one more: R = 49.97 m.
    let radius = nodes
        .iter()
        .map(|p| Vec3::new(p[0] - centre[0], p[1] - centre[1], 0.).norm())
        .sum::<f64>()
        / 1570.;
    assert!(
        (radius - 314. / std::f64::consts::TAU).abs() < 1e-3,
        "{radius}"
    );
    for k in 0..40 {
        let (u, v) = (k as f64 * 7.77, -6. + 0.3 * k as f64);
        let [x, y] = road.uv_to_xy(u, v);
        let r = Vec3::new(x - centre[0], y - centre[1], 0.).norm();
        // Chords of 0.2 m sag 0.1 mm; headings are f32.
        assert!((r - (radius - v)).abs() < 1e-3, "u {u} v {v}: radius {r}");
        let [uu, vv] = road.xy_to_uv(x, y);
        assert!(
            (uu - u).abs() < TOL && (vv - v).abs() < TOL,
            "{u} {v} -> {uu} {vv}"
        );
    }
}

// Rows of 8 LRFI fields after the line of `$`, as single-precision values
// (the R of LRFI); NaN for a placeholder.
fn text_records(bytes: &[u8]) -> Vec<Vec<f64>> {
    let text = std::str::from_utf8(bytes).unwrap();
    let data = &text[text.find("\n$$$$").unwrap() + 1..];
    data.lines()
        .skip(1)
        .map(|l| {
            (0..l.len() / 10)
                .map(|k| {
                    l[10 * k..10 * k + 10]
                        .trim()
                        .parse::<f32>()
                        .map_or(f64::NAN, f64::from)
                })
                .collect()
        })
        .collect()
}

#[test]
fn banking_and_slope_add_to_the_long_sections() {
    const V: [f64; 7] = [-1.5, -1.25, -1., 0., 1., 1.25, 1.5];
    // Banking: z = v b + section, b the record value at the node.
    let banked = CrgRoad::parse(BANKED_ONLY).unwrap();
    let rows = text_records(BANKED_ONLY);
    assert_eq!(rows.len(), 23);
    for (i, row) in rows.iter().enumerate() {
        for (j, &v) in V.iter().enumerate() {
            let z = banked.uv_to_z(i as f64, v);
            assert!(
                (z - (v * row[0] + row[j + 1])).abs() < 1e-15,
                "banked {i} {v}: {z}"
            );
        }
    }
    // Slope: the reference elevation integrates the slope of each segment
    // (the value of record k for segment k - 1 to k, about 0.011 (k - 1)).
    let sloped = CrgRoad::parse(SLOPED).unwrap();
    let rows = text_records(SLOPED);
    for (i, row) in rows.iter().enumerate() {
        let zref: f64 =
            rows[1..=i.max(1)].iter().map(|r| r[0]).sum::<f64>() * f64::from(u8::from(i > 0));
        for (j, &v) in V.iter().enumerate() {
            let z = sloped.uv_to_z(i as f64, v);
            assert!(
                (z - (zref + row[j + 1])).abs() < 1e-12,
                "sloped {i} {v}: {z} vs {zref}"
            );
        }
    }
    // Between nodes the elevation is linear and the section bilinear.
    let z = sloped.uv_to_z(10.25, -1.125);
    let zref = rows[1..=10].iter().map(|r| r[0]).sum::<f64>() + 0.25 * rows[11][0];
    let (a, b) = (&rows[10], &rows[11]);
    let section = 0.75 * 0.5 * (a[2] + a[3]) + 0.25 * 0.5 * (b[2] + b[3]);
    assert!((z - (zref + section)).abs() < 1e-12, "{z}");
    // All three channels and a curved line.
    let road = CrgRoad::parse(BANKED).unwrap();
    assert_eq!(road.u_range(), [0., 22.]);
    assert_eq!(road.uv_to_z(0., -1.5), 0.);
}

#[test]
fn minimalist_and_commented_files_decode_to_the_same_road() {
    let full = CrgRoad::parse(STRAIGHT).unwrap();
    assert_eq!(CrgRoad::parse(MINIMAL).unwrap(), full);
    // Sections "at v = X" without edges, and no end: the records give it.
    assert_eq!(
        CrgRoad::parse(CURVED_MINIMAL).unwrap(),
        CrgRoad::parse(CURVED).unwrap()
    );
    // `*missing*` takes the nearest valid value of its cross section: records
    // 7 and 8 of handmade_straight.crg.
    let f = |x: f32| f64::from(x);
    assert_eq!(
        [full.uv_to_z(7., -1.5), full.uv_to_z(7., 1.5)],
        [f(0.0111111), f(0.0222222)]
    );
    assert_eq!(full.uv_to_z(8., -1.5), f(0.0111111));
    // A Latin-1 byte in a comment.
    let mut latin = STRAIGHT.to_vec();
    let at = latin.iter().position(|&b| b == b'!').unwrap();
    latin.insert(at + 1, 0xfc);
    assert_eq!(CrgRoad::parse(&latin).unwrap(), full);
    // The f64 text format keeps more digits of the same road.
    let double = CrgRoad::parse(DOUBLE).unwrap();
    assert_eq!(double.u_range(), full.u_range());
    for k in 0..50 {
        let (u, v) = (k as f64 * 0.44, -1.5 + k as f64 * 0.06);
        assert!((double.uv_to_z(u, v) - full.uv_to_z(u, v)).abs() < 1e-7);
    }
}

#[test]
fn malformed_and_x_referenced_files_are_refused() {
    assert!(CrgRoad::parse(ARC).is_none());
    let text = std::str::from_utf8(STRAIGHT).unwrap();
    let bad = |from: &str, to: &str| {
        assert!(text.contains(from), "{from}");
        CrgRoad::parse(text.replacen(from, to, 1).as_bytes())
    };
    assert!(bad(
        "REFERENCE_LINE_INCREMENT = 1.0",
        "REFERENCE_LINE_INCREMENT = 0"
    )
    .is_none());
    assert!(bad(
        "REFERENCE_LINE_INCREMENT = 1.0",
        "REFERENCE_LINE_INCREMENT = nan"
    )
    .is_none());
    assert!(bad("REFERENCE_LINE_INCREMENT", "REFERENCE_LINE_INCREMENX").is_none());
    // Without an end, the records of a text file give it.
    assert_eq!(
        bad("REFERENCE_LINE_END_U", "REFERENCE_LINE_END_X").unwrap(),
        CrgRoad::parse(STRAIGHT).unwrap()
    );
    assert!(bad("#:LRFI", "#:XXXX").is_none());
    assert!(bad("$$$$$$$$10", "%%%%%%%%10").is_none());
    // Truncated data and a section that is not a number.
    assert!(CrgRoad::parse(&STRAIGHT[..STRAIGHT.len() - 30]).is_none());
    let end = text.rfind("0.0000000").unwrap();
    let mut broken = text.to_string();
    broken.replace_range(end..end + 9, "      nan");
    assert!(CrgRoad::parse(broken.as_bytes()).is_none());
    // The header and file size limits.
    let padded = |comment: usize, data: usize| {
        let at = text.find("$ROAD_CRG").unwrap();
        let mut t = format!(
            "{}{}\n{}",
            &text[..at],
            "*".repeat(comment - 1),
            &text[at..]
        );
        t.push_str(&" ".repeat(data));
        t
    };
    let header = text.find("\n$$$$").unwrap() + 1;
    let fit = chrono_rs::terrain::MAX_CRG_HEADER - header;
    assert_eq!(
        CrgRoad::parse(padded(fit, 0).as_bytes()).unwrap(),
        CrgRoad::parse(STRAIGHT).unwrap()
    );
    assert!(CrgRoad::parse(padded(fit + 1, 0).as_bytes()).is_none());
    let room = chrono_rs::terrain::MAX_CRG_BYTES - padded(2, 0).len();
    assert!(CrgRoad::parse(padded(2, room).as_bytes()).is_some());
    assert!(CrgRoad::parse(padded(2, room + 1).as_bytes()).is_none());
    // A road longer than the value limit is refused before reading.
    assert!(bad(
        "REFERENCE_LINE_END_U     = 22.0",
        "REFERENCE_LINE_END_U     = 1e9"
    )
    .is_none());
}

#[test]
fn terrain_queries_clamp_to_the_road_and_follow_the_c_plus_plus_normal() {
    let mut terrain = CrgTerrain::new(HALFROUND, "halfround_10in", false, true).unwrap();
    assert_eq!([terrain.length(), terrain.width()], [100., 6.]);
    // Beyond the edge the height of the edge.
    let edge = terrain.height(Vec3::new(50.03, 3., 0.));
    assert_eq!(terrain.height(Vec3::new(50.03, 9., 5.)), edge);
    let p = terrain.point(Vec3::new(50.03, 9., 5.));
    assert!((p - Vec3::new(50.03, 3., edge)).norm() < TOL);
    // The normal of the finite-difference plane.
    let at = Vec3::new(50.0, 0.4, 0.);
    let (z0, zf, zl) = (
        terrain.height(at),
        terrain.height(at + Vec3::new(CRG_NORMAL_DELTA, 0., 0.)),
        terrain.height(at + Vec3::new(0., CRG_NORMAL_DELTA, 0.)),
    );
    let d = CRG_NORMAL_DELTA;
    let expected = Vec3::new(-(zf - z0) * d, -(zl - z0) * d, d * d).normalized();
    assert!((terrain.normal(at).unwrap() - expected).norm() < 1e-15);
    assert_eq!(terrain.coefficient_friction(at), 0.8);
    assert!(!terrain.set_friction(f32::NAN));
    assert!(terrain.set_friction(0.6));
    assert_eq!(terrain.coefficient_friction(at), 0.6);
    terrain.register_friction_functor(Some(std::sync::Arc::new(|p: Vec3| p.x as f32 * 0.01)));
    assert_eq!(terrain.coefficient_friction(at), 0.5);
    let (start, rotation) = terrain.start_position();
    assert_eq!(start, Vec3::ZERO);
    assert_eq!(rotation, chrono_rs::math::Quat::IDENTITY);
    assert_eq!(terrain.start_heading(), 0.);
}

#[test]
fn curves_mesh_posts_and_exports_follow_generate_mesh() {
    let mut circle = CrgTerrain::new(CIRCLE, "circle_50m_left", false, false).unwrap();
    assert!(circle.is_closed());
    let centre = circle.center_line().unwrap();
    // floor(313.8 / 3) points, the last moved onto the first.
    assert_eq!(centre.points().len(), 104);
    assert_eq!(centre.point(103), centre.point(0));
    assert_eq!(centre.point(0).unwrap().z, 0.2);
    let left = circle.boundary_left().unwrap();
    assert_eq!(left.point(103), left.point(0));
    // The circle turns left: the left edge (v = 6) is inside, 6 m nearer the
    // centre than the line, the right edge outside.
    let nodes: Vec<[f64; 2]> = (0..1570)
        .map(|i| circle.road().uv_to_xy(i as f64 * 0.2, 0.))
        .collect();
    let [cx, cy] = [0, 1].map(|c| nodes.iter().map(|p| p[c]).sum::<f64>() / 1570.);
    let line = (nodes[0][0] - cx).hypot(nodes[0][1] - cy);
    let distance = |p: Vec3| (p.x - cx).hypot(p.y - cy);
    let right = circle.boundary_right().unwrap();
    for k in [0, 17, 60] {
        assert!((distance(left.point(k).unwrap()) - (line - 6.)).abs() < 1e-3);
        assert!((distance(right.point(k).unwrap()) - (line + 6.)).abs() < 1e-3);
    }
    // The compiled class swaps them (CRGTerrain.cpp:390, 394).
    let mut quirk = circle.clone();
    quirk.set_compiled_quirks(true);
    assert_eq!(quirk.boundary_left().unwrap().point(17), right.point(17));
    assert_eq!(quirk.boundary_right().unwrap().point(17), left.point(17));
    let mesh = circle.mesh().unwrap();
    assert_eq!(mesh.mesh.vertices().len(), 1570 * 61);
    // A closed road repeats its first row.
    assert_eq!(mesh.mesh.vertices()[1569 * 61 + 7], mesh.mesh.vertices()[7]);
    assert_eq!(mesh.mesh.faces()[0], [0, 61, 1]);
    assert_eq!(mesh.mesh.faces()[1], [1, 61, 62]);
    // Past the vertex limit of the Wavefront writer.
    assert!(circle.export_mesh_wavefront().is_none());
    assert_eq!(circle.export_curves_povray().unwrap().len(), 2);
    assert!(circle.posts().is_empty());
    assert!(circle.set_post_distance(25.));
    let posts = circle.posts();
    assert_eq!(posts.len(), 12);
    let c = Vec3::new(cx, cy, 0.5);
    let radius =
        (circle.road().uv_to_xy(0., 0.)[0] - cx).hypot(circle.road().uv_to_xy(0., 0.)[1] - cy);
    for [l, r] in posts {
        assert!(
            ((l - c).norm() - (radius - 6.1)).abs() < 1e-3
                && ((r - c).norm() - (radius + 6.1)).abs() < 1e-3
        );
    }
    assert!(circle.set_post_distance(1e9));
    assert!(!circle.set_post_distance(f64::NAN));
    let simple = CrgTerrain::new(HALFROUND, "halfround_10in", true, true).unwrap();
    assert_eq!(simple.mesh().unwrap().mesh.vertices().len(), 10001 * 5);
    // 80,000 triangles: past the Wavefront writer; the full mesh has 40,000.
    assert!(simple.export_mesh_wavefront().is_none());
    let full = CrgTerrain::new(HALFROUND, "halfround_10in", false, true).unwrap();
    let (name, obj) = full.export_mesh_wavefront().unwrap();
    assert_eq!(name, "halfround_10in_mesh.obj");
    assert_eq!(obj.lines().filter(|l| l.starts_with("v ")).count(), 30003);
    let (name, inc) = simple.export_mesh_povray().unwrap();
    assert_eq!(name, "halfround_10in_mesh.inc");
    assert!(inc.contains("halfround_10in_mesh"));
    let mut t = simple.clone();
    assert!(!t.set_texture(3, "a.png") && !t.set_texture(0, ""));
    assert!(t.set_texture(1, "normal.png"));
    assert_eq!(t.textures()[1].as_deref(), Some("normal.png"));
    assert_eq!(simple.visualization(), [true, true]);
}

#[test]
fn compiled_quirks_drop_the_mesh_of_simplify_mesh_without_visualization() {
    // CRGTerrain.cpp:160 fills the five simplified sections only with mesh
    // visualization; :459 uses them whenever the mesh is simplified.
    let mut t = CrgTerrain::new(HALFROUND, "halfround_10in", true, false).unwrap();
    assert_eq!(t.visualization(), [false, false]);
    assert_eq!(t.mesh().unwrap().mesh.vertices().len(), 10001 * 3);
    t.set_compiled_quirks(true);
    assert!(t.compiled_quirks() && t.mesh().is_none() && t.export_mesh_povray().is_none());
    let mut both = CrgTerrain::new(HALFROUND, "halfround_10in", true, true).unwrap();
    both.set_compiled_quirks(true);
    assert_eq!(both.mesh().unwrap().mesh.vertices().len(), 10001 * 5);
}
