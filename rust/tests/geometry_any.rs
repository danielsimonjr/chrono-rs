//! `ChGeometry` calls of every class, the geometry and cam archives,
//! `ChPropertyT::SetSize` and the surface bases against compiled C++
//! (src/tests/rust/geometry-any.sh).
use chrono_rs::{
    bspline::{surface_basis, Basis},
    cam::{Cam, Follower},
    chrono_archive::FunctionLibrary,
    functions::{self, ScalarFunction},
    geometry::{Aabb, AnyGeometry, GeometryKind, IntAabb, Sphere, GEOMETRY_CLASSES},
    line_path::Piece,
    math::Vec3,
    surface::{MeshProperty, PropertyKind, Triangle},
};

// Compiled values up to the rounding of the shared evaluations; the archives
// keep 16 digits.
const TOL: f64 = 1e-14;

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("geometry-any.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn archives() -> Vec<(&'static str, &'static str)> {
    include_str!("geometry-archive.txt")
        .lines()
        .map(|l| l.split_once('\t').unwrap())
        .collect()
}

fn archive(name: &str) -> &'static str {
    archives().iter().find(|a| a.0 == name).unwrap().1
}

/// Structural characters, names and numbers in document order.
fn tokens(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut word = String::new();
    let mut quoted = false;
    for c in text.chars().chain([' ']) {
        if quoted || c == '"' || !(c.is_whitespace() || "{}[],:".contains(c)) {
            quoted ^= c == '"';
            word.push(c);
            continue;
        }
        if !word.is_empty() {
            let w = std::mem::take(&mut word);
            out.push(w.parse::<f64>().map_or(w, |x| format!("{x:e}")));
        }
        if !c.is_whitespace() {
            out.push(c.into());
        }
    }
    out
}

fn compare(got: &[f64], want: &[f64], what: &str, worst: &mut f64) {
    assert_eq!(got.len(), want.len(), "{what}");
    for (k, (a, b)) in got.iter().zip(want).enumerate() {
        let err = if a == b {
            0.
        } else {
            (a - b).abs() / b.abs().max(1.)
        };
        *worst = worst.max(err);
        assert!(err <= TOL, "{what} value {k}: {a} != {b}");
    }
}

#[test]
fn geometry_calls_match_cpp() {
    let archives = archives();
    let (mut worst, mut full) = (0., 0);
    let data = rows(0.);
    assert_eq!(data.len(), 24 + 14);
    for r in &data {
        let class = GEOMETRY_CLASSES[r[1] as usize];
        let g = if r[2] == 0. {
            AnyGeometry::empty(class).unwrap()
        } else {
            full += 1;
            AnyGeometry::from_archive(archives[full - 1].1).expect(class)
        };
        assert_eq!(g.class_name(), class);
        let kind = GeometryKind::ALL[r[3] as usize];
        assert_eq!((g.kind(), kind.code()), (kind, r[3] as u32), "{class}");
        let g = match g {
            // C++ had SetComplexity(45), which only a cam keeps.
            AnyGeometry::Cam(mut cam) => {
                assert_eq!(cam.complexity(), 10);
                assert!(cam.set_complexity(45));
                AnyGeometry::Cam(cam)
            }
            g => g,
        };
        let flag = |b: Option<bool>| b.map_or(-1., |b| f64::from(u8::from(b)));
        let b = g.bounding_box();
        let mut got = vec![f64::from(g.manifold_dimension()), flag(g.is_closed())];
        got.extend(g.is_periodic().map(flag));
        got.push(g.complexity().map_or(-1., |n| n as f64));
        got.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
        got.push(g.bounding_radius().unwrap_or(-1.));
        compare(&got, &r[4..17], class, &mut worst);
        let uvw = Vec3::new(0.2, 0.4, 0.9);
        if r[17] == 1. {
            // ChBox::Evaluate scales by half of each length (ChBox.cpp:33):
            // the compiled quirk gives that, the default the whole length.
            let scale = if class == "ChBox" { 2. } else { 1. };
            let p = g.evaluate(uvw).expect(class);
            let want = [r[18] * scale, r[19] * scale, r[20] * scale];
            compare(&[p.x, p.y, p.z], &want, class, &mut worst);
            let p = g.evaluate_quirks(uvw, true).expect(class);
            compare(&[p.x, p.y, p.z], &r[18..21], class, &mut worst);
        }
    }
    assert_eq!(full, 14);
    eprintln!(
        "geometry-any: {} geometries, largest error {worst:e}",
        data.len()
    );
}

#[test]
fn geometry_archives_match_cpp() {
    let mut count = 0;
    for (name, text) in archives() {
        let written = match name {
            "aabb" => Aabb::from_archive(text).unwrap().to_archive(),
            "int-aabb" => IntAabb::from_archive(text).unwrap().to_archive(),
            _ if name.starts_with("cam") => continue,
            _ => AnyGeometry::from_archive(text).unwrap().to_archive(),
        };
        let written = written.unwrap();
        let mut want = tokens(text);
        let mut got = tokens(&written);
        if name.ends_with("aabb") {
            // The document name is the caller's.
            (want[1], got[1]) = (String::new(), String::new());
        }
        assert_eq!(got, want, "{name}");
        count += 1;
    }
    assert_eq!(count, 14 + 4 + 2 + 1);
    let closed = |name| AnyGeometry::from_archive(archive(name)).unwrap();
    for name in ["closed-bspline", "closed-nurbs", "closed-path"] {
        assert_eq!(closed(name).is_closed(), Some(true), "{name}");
    }
    // A closed spline returns to its start.
    let spline = closed("closed-bspline");
    let ends = [0., 1.].map(|u| spline.evaluate(Vec3::new(u, 0., 0.)).unwrap());
    assert!((ends[0] - ends[1]).norm() < 1e-15);
    let AnyGeometry::Path(Some(path), _) = closed("item11") else {
        panic!("path");
    };
    assert_eq!(path.end_times_raw(), [0.125, 0.625, 2.625]);
    assert_eq!(path.elements().len(), 3);
    let AnyGeometry::Mesh(Some(mesh)) = closed("mesh") else {
        panic!("mesh");
    };
    assert_eq!((mesh.vertices().len(), mesh.faces().len()), (6, 2));
    let aabb = Aabb::from_archive(archive("aabb")).unwrap();
    assert_eq!(
        (aabb.min, aabb.max),
        (Vec3::new(1., 2., 3.), Vec3::new(4., 5.5, 6.))
    );
    let grid = IntAabb::from_archive(archive("int-aabb")).unwrap();
    assert_eq!((grid.min, grid.max), ([-1, 2, 3], [4, 5, 6]));
    // Every default constructor with an archive here survives a round trip.
    for class in GEOMETRY_CLASSES {
        let g = AnyGeometry::empty(class).unwrap();
        let line = g.as_line().is_some() && !matches!(class, "ChLinePoly");
        let own = matches!(class, "ChLinePoly" | "ChLineBezier" | "ChSurfaceNurbs")
            || class == "ChTriangleMeshSoup"
            || class.contains("Cam");
        let Some(text) = g.to_archive() else {
            assert!(own, "{class}");
            continue;
        };
        assert!(!own && (line || g.is_closed() != Some(true)), "{class}");
        let copy = AnyGeometry::from_archive(&text).unwrap();
        assert_eq!(copy.class_name(), class);
        assert_eq!(copy.to_archive().unwrap(), text);
        assert_eq!(copy.bounding_radius(), g.bounding_radius());
    }
}

struct Sequence;
impl ScalarFunction for Sequence {
    fn value(&self, _x: f64) -> f64 {
        1.
    }
    fn weight(&self, x: f64) -> f64 {
        if x < 3. {
            0.5
        } else {
            2.
        }
    }
}

#[test]
fn cam_getters_and_archives_match_cpp() {
    let mut worst = 0.;
    let data = rows(1.);
    assert_eq!(data.len(), 5);
    for (k, r) in data.iter().enumerate() {
        let text = archive(&format!("cam{k}"));
        let (cam, law) = Cam::from_archive(text).unwrap();
        let mut library = FunctionLibrary::default();
        library.load("law", &law, &[]).unwrap();
        let s = cam
            .evaluate(0.3, |x| library.sample("law", x).unwrap())
            .unwrap();
        let kind = match cam.follower() {
            Follower::TranslatingInline { .. } => 0.,
            Follower::TranslatingOffset { .. } => 1.,
            Follower::TranslatingFlat { .. } => 2.,
            Follower::OscillatingRoller { .. } => 3.,
            Follower::OscillatingFlat { .. } => 4.,
        };
        let bit = |b: bool| f64::from(u8::from(b));
        let mut got = vec![kind, cam.base_radius(), cam.origin()[0], cam.origin()[1]];
        got.extend([cam.phase(), bit(cam.is_negative()), bit(cam.is_internal())]);
        got.extend([cam.complexity() as f64, bit(cam.is_closed())]);
        got.extend([s.point.x, s.point.y, s.point.z]);
        got.extend([0., 0.2, 0.6, 1.].map(|u| cam.weight(u, &Sequence).unwrap()));
        compare(&got, &r[1..], &format!("cam {k}"), &mut worst);
        // Setters and Initialize on a default cam give the same one.
        let class = GEOMETRY_CLASSES[16 + k];
        let mut other = Cam::empty(class.strip_prefix("ChLineCam").unwrap()).unwrap();
        assert_eq!((other.base_radius(), other.is_closed()), (0., true));
        assert_eq!(other.evaluate(0.3, functions::constant), None);
        assert!(other.initialize(cam.follower()));
        assert!(other.set_origin(cam.origin()) && other.set_phase(cam.phase()));
        other.set_negative(cam.is_negative());
        other.set_internal(cam.is_internal());
        assert!(other.set_complexity(45));
        assert_eq!(other, cam);
        // The archive of the cam with the library's own law text.
        let written = cam
            .to_archive(&library.to_json("law", &[]).unwrap())
            .unwrap();
        assert_eq!(Cam::from_archive(&written).unwrap().0, cam);
        let (mut got, mut want) = (tokens(&written), tokens(text));
        got.sort();
        want.sort();
        assert_eq!(got, want);
    }
    eprintln!("geometry-any: {} cams, largest error {worst:e}", data.len());
}

#[test]
fn property_sizes_match_cpp() {
    let kinds = [
        (PropertyKind::Scalar, vec![1.5, 2.5]),
        (PropertyKind::Vector, vec![1., 2., 3., 4., 5., 6.]),
        (
            PropertyKind::Quaternion,
            vec![1., 2., 3., 4., 5., 6., 7., 8.],
        ),
        (PropertyKind::Color, vec![0.5, 0.25, 0., 0., 0.125, 1.]),
    ];
    let data = rows(2.);
    assert_eq!(data.len(), 4);
    for (r, (kind, values)) in data.iter().zip(kinds) {
        let mut p = MeshProperty {
            name: "p".into(),
            kind,
            min: 0.,
            max: 1.,
            data: values,
        };
        let original = p.clone();
        let mut got = Vec::new();
        for n in [1, 4] {
            assert!(p.set_size(n, true));
            got.push(p.len() as f64);
            got.extend(&p.data);
        }
        assert_eq!(got, r[2..]);
        // Documented: all previous data is reset.
        assert!(p.set_size(2, false));
        let fill = if kind == PropertyKind::Color { 1. } else { 0. };
        assert_eq!(p.data, vec![fill; 2 * kind.width()]);
        assert!(!p.set_size((1 << 20) + 1, false) && p.len() == 2);
        assert_eq!(original.len(), 2);
        assert!(p.set_size(0, false) && p.is_empty());
    }
}

#[test]
fn surface_bases_match_cpp() {
    let ku = Basis::new(2, 4, Some(vec![0., 0., 0., 0.5, 2., 2., 2.])).unwrap();
    let kv = Basis::new(2, 4, Some(vec![-1., -1., -1., 0.25, 1., 1., 1.])).unwrap();
    let w = [
        1., 0.5, 2., 1., 3., 1., 0.25, 1., 1., 2., 1., 0.75, 0.5, 1., 1., 2.,
    ];
    let data = rows(3.);
    assert_eq!(data.len(), 30);
    let mut worst = 0.;
    for r in &data {
        let weights = (r[1] == 1.).then_some(&w[..]);
        for order in 0..3 {
            let b = surface_basis([&ku, &kv], [r[2], r[3]], weights, order).unwrap();
            assert_eq!(b.first.map(|i| i as f64), r[4..6]);
            assert_eq!((b.size, b.rows.len()), ([3, 3], [1, 3, 6][order]));
            let got: Vec<f64> = b.rows.into_iter().flatten().collect();
            compare(&got, &r[6..6 + got.len()], "surface basis", &mut worst);
        }
    }
    eprintln!(
        "geometry-any: {} surface bases, largest error {worst:e}",
        data.len()
    );
    let mut bad = w;
    bad[3] = 0.;
    let at = [0.5, 0.5];
    assert!(surface_basis([&ku, &kv], at, Some(&bad), 0).is_none());
    assert!(surface_basis([&ku, &kv], at, Some(&w[1..]), 0).is_none());
    assert!(surface_basis([&ku, &kv], at, None, 3).is_none());
    assert!(surface_basis([&ku, &kv], [f64::NAN, 0.5], None, 0).is_none());
}

#[test]
fn invalid_archives_and_calls_are_rejected() {
    let sphere = archive("item0");
    let radius = |text: &str| match AnyGeometry::from_archive(text) {
        Some(AnyGeometry::Sphere(s)) => s.map(Sphere::radius),
        _ => None,
    };
    assert_eq!(radius(sphere), Some(0.3));
    for (from, to) in [
        ("0.3", "-0.3"),
        ("0.3", "1e999"),
        ("SPHERE", "BOX"),
        ("\"rad\"", "\"radius\""),
        ("_version_ChSphere\": 0", "_version_ChSphere\": 1"),
        ("}}", ",\"extra\": 1}}"),
        ("}}", "}, \"other\": {}}"),
        ("}}", "}"),
    ] {
        let text = sphere.replace(' ', "").replace(&from.replace(' ', ""), to);
        assert_ne!(text, sphere.replace(' ', ""), "{from}");
        assert!(AnyGeometry::from_archive(&text).is_none(), "{from} -> {to}");
    }
    let path = archive("item11");
    // The second vector of a document has no class version, and object IDs differ.
    assert!(AnyGeometry::from_archive(&path.replace("1000000002", "1000000001")).is_none());
    assert!(AnyGeometry::from_archive(&path.replace("2.625", "2.5")).is_none());
    assert!(AnyGeometry::from_archive(&archive("item8").replace(
        "\"p2\": {",
        "\"p2\": {\"_version_N6chrono9ChVector3IdEE\": 0,"
    ))
    .is_none());
    assert!(Aabb::from_archive(archive("int-aabb")).is_none());
    assert!(IntAabb::from_archive(&archive("int-aabb").replace(": 5", ": 5.5")).is_none());
    assert!(AnyGeometry::empty("ChLine").is_none());
    let triangle = AnyGeometry::empty("ChTriangle").unwrap();
    assert!(triangle.evaluate(Vec3::ZERO).is_none() && triangle.complexity().is_none());
    let segment = AnyGeometry::Piece(
        Piece::Segment {
            start: Vec3::ZERO,
            end: Vec3::X,
        },
        false,
    );
    assert!(segment.evaluate(Vec3::new(f64::NAN, 0., 0.)).is_none());

    let text = archive("cam0");
    let (mut cam, law) = Cam::from_archive(text).unwrap();
    let before = cam;
    assert!(!cam.initialize(Follower::TranslatingFlat { base_radius: 0. }));
    assert!(!cam.set_origin([f64::NAN, 0.]) && !cam.set_phase(f64::INFINITY));
    assert_eq!(cam, before);
    assert!(cam.weight(1.5, &Sequence).is_none());
    assert!(cam
        .to_archive("{\"function\": {\"_type\": \"ChLineArc\"}}")
        .is_none());
    assert!(cam.to_archive(&law).is_some());
    assert!(Cam::from_archive(&text.replace("TRANSLATING_INLINE", "TRANSLATING_FLAT")).is_none());
}

/// ChLineCam::ArchiveIn (ChLineCam.cpp:75) reads every member as it is: a
/// base radius of 0, the base radius that an oscillating cam stores with
/// fewer digits, and any complexity (ChLine.h:56).
#[test]
fn cam_archives_read_what_cpp_reads() {
    let (_, law) = Cam::from_archive(archive("cam0")).unwrap();
    for kind in [
        "TranslatingInline",
        "TranslatingOffset",
        "TranslatingFlat",
        "OscillatingRoller",
        "OscillatingFlat",
    ] {
        let empty = Cam::empty(kind).unwrap();
        let text = empty.to_archive(&law).unwrap();
        let (back, _) = Cam::from_archive(&text).expect(kind);
        assert_eq!(back, empty, "{kind}");
        assert_eq!(back.to_archive(&law).unwrap(), text, "{kind}");
    }
    let short = archive("cam3").replace("1.909814848577445", "1.90981");
    let (cam, _) = Cam::from_archive(&short).unwrap();
    assert_eq!(cam.base_radius(), 1.90981);
    assert!(cam.to_archive(&law).unwrap().contains("\"Rb\":1.90981,"));
    let (mut cam, _) =
        Cam::from_archive(&archive("cam0").replace("\"complexityU\": 45", "\"complexityU\": -3"))
            .unwrap();
    assert_eq!(cam.complexity(), -3);
    assert!(cam.set_complexity(0) && cam.complexity() == 0);
}

/// ChGeometry::InflateBoundingBox (ChGeometry.cpp:56) takes the smaller of
/// the maxima, so compiled C++ gives a non-empty triangle soup a maximum of
/// -DBL_MAX on each axis and an infinite radius. The default gives the box of
/// the corners.
#[test]
fn soup_bounding_box_with_compiled_quirks() {
    let mut g = AnyGeometry::empty("ChTriangleMeshSoup").unwrap();
    assert!(g.bounding_box_quirks(true).is_inverted());
    if let AnyGeometry::Soup(soup) = &mut g {
        assert!(soup.add_triangle(Triangle([Vec3::ZERO, Vec3::X, Vec3::Y])));
    }
    let b = g.bounding_box();
    assert_eq!((b.min, b.max), (Vec3::ZERO, Vec3::new(1., 1., 0.)));
    assert_eq!(g.bounding_radius(), Some(0.5_f64.sqrt()));
    let c = g.bounding_box_quirks(true);
    assert_eq!(
        (c.min, c.max),
        (Vec3::ZERO, Vec3::new(-f64::MAX, -f64::MAX, -f64::MAX))
    );
    assert_eq!(g.bounding_radius_quirks(true), None);
    // Other classes do not change.
    let sphere = AnyGeometry::empty("ChSphere").unwrap();
    assert_eq!(sphere.bounding_box_quirks(true), sphere.bounding_box());
}

/// C++ stores the `closed` member of every ChLine and reads any arc radius:
/// a segment, an arc or an empty path archived with `closed: true`, and an
/// arc of radius 0 or -1, read back and write the same text.
#[test]
fn closed_lines_and_any_arc_radius_read_back() {
    for class in ["ChLineSegment", "ChLineArc", "ChLinePath"] {
        let open = AnyGeometry::empty(class).unwrap().to_archive().unwrap();
        assert!(open.contains("\"closed\":false"), "{open}");
        let text = open.replacen("\"closed\":false", "\"closed\":true", 1);
        let g = AnyGeometry::from_archive(&text).expect(class);
        assert_eq!(g.is_closed(), Some(true), "{class}");
        assert_eq!(g.to_archive().unwrap(), text, "{class}");
    }
    let arc = AnyGeometry::empty("ChLineArc")
        .unwrap()
        .to_archive()
        .unwrap();
    let radius = arc
        .split("\"radius\":")
        .nth(1)
        .unwrap()
        .split(',')
        .next()
        .unwrap();
    for value in ["0", "-1"] {
        let text = arc.replacen(
            &format!("\"radius\":{radius}"),
            &format!("\"radius\":{value}"),
            1,
        );
        let g = AnyGeometry::from_archive(&text).expect(value);
        assert_eq!(g.to_archive().unwrap(), text);
    }
}
