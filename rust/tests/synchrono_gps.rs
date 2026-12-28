//! SynGPSTools against the C++ class (synchrono-gps.csv,
//! src/tests/rust/synchrono-gps.sh): points on a sloped terrain and the knots
//! and control points of the Bezier paths of both CurveFromGPS overloads.
use chrono_rs::curve::BezierCurve;
use chrono_rs::math::Vec3;
use chrono_rs::synchrono::gps::{GpsCoord, GpsTools};

const CSV: &str = include_str!("synchrono-gps.csv");
/// Points: the same closed form, 1e-11 relative to the size of the value
/// (Cartesian points reach 1.8e7 m). Curves: the spline solve of
/// ChBezierCurve in a different order, 1e-11 m on paths of about 100 m.
const POINT_TOL: f64 = 1e-11;
const CURVE_TOL: f64 = 1e-11;

fn slope(p: Vec3) -> f64 {
    0.5 + 0.01 * p.x - 0.02 * p.y + 1e-9 * p.z
}

fn tools() -> GpsTools {
    GpsTools::new(GpsCoord::new(43.0731, -89.4012, 260.)).unwrap()
}

fn path() -> Vec<GpsCoord> {
    [
        (43.0731, -89.4012),
        (43.0736, -89.4005),
        (43.0742, -89.4011),
        (43.0738, -89.4020),
    ]
    .map(|(lat, lon)| GpsCoord::new(lat, lon, 0.))
    .to_vec()
}

fn curves() -> Vec<BezierCurve> {
    let t = tools();
    let mut loop_ = path();
    loop_.push(GpsCoord::new(43.0731 + 4e-7, -89.4012, 0.));
    let mut lifted = path();
    lifted.push(GpsCoord::new(43.0731, -89.4012, 5.));
    let two = format!(
        "4 2\n{}",
        path()
            .iter()
            .map(|g| format!("{:?} {:?}\n", g.lat, g.lon))
            .collect::<String>()
    );
    let close = format!("5 2{}{} -89.4012", &two[3..], 43.0731 + 4e-7);
    let nine = "3 9\n0 0 0 -1 0 0 1 0 0\n10 5 1 9 5 1 11 5 1\n20 0 2 19 0 2 21 0 2";
    vec![
        t.curve_from_gps(&path(), 0.25, false, &slope).unwrap(),
        t.curve_from_gps(&path(), 0.25, true, &slope).unwrap(),
        t.curve_from_gps(&loop_, 0., true, &slope).unwrap(),
        t.curve_from_gps(&lifted, 0., true, &slope).unwrap(),
        t.curve_from_text(&two, 1., true, false, &slope).unwrap(),
        t.curve_from_text("3 3\n0 0 0\n10 5 1\n20 0 2\n", 1., true, false, &slope)
            .unwrap(),
        t.curve_from_text(nine, 1., true, false, &slope).unwrap(),
        t.curve_from_text(&close, 0., true, false, &slope).unwrap(),
    ]
}

#[test]
fn gps_tools_match_the_cpp_class() {
    let t = tools();
    let curves = curves();
    let (mut point_err, mut curve_err) = (0f64, 0f64);
    let mut rows = 0;
    for row in CSV.lines() {
        let (kind, rest) = row.split_once(',').unwrap();
        let f: Vec<f64> = rest.split(',').map(|x| x.parse().unwrap()).collect();
        match kind {
            "point" => {
                let p = t
                    .to_cartesian(GpsCoord::new(f[0], f[1], f[2]), f[3], &slope)
                    .unwrap();
                for (a, b) in [p.x, p.y, p.z].iter().zip(&f[4..]) {
                    let e = (a - b).abs() / b.abs().max(1.);
                    assert!(e <= POINT_TOL, "{row}: {a}");
                    point_err = point_err.max(e);
                }
            }
            "count" => {
                let curve = &curves[f[0] as usize];
                assert_eq!(curve.knots().len(), f[1] as usize, "{row}");
                assert_eq!(curve.is_closed(), f[2] == 1., "{row}");
            }
            "crossing" => {
                let local = GpsTools::new(GpsCoord::new(f[0], f[1], 0.)).unwrap();
                let p = local
                    .to_cartesian(GpsCoord::new(f[0], f[2], 0.), 0., &|p| {
                        assert!((p.x - f[3]).abs() < 1e-5);
                        p.x
                    })
                    .unwrap();
                assert!(
                    (p.x - f[3]).abs() < 1e-5 && p.y == 0. && p.z == p.x,
                    "{row}"
                );
            }
            // GPScoord::lat_rad and lon_rad: the same product, exactly.
            "radians" => {
                let g = GpsCoord::new(f[0], f[1], 0.);
                assert_eq!([g.lat_rad(), g.lon_rad()], [f[2], f[3]], "{row}");
            }
            "curve" => {
                let [p, a, b] = curves[f[0] as usize].knots()[f[1] as usize];
                for (x, y) in [p, a, b].iter().flat_map(|v| [v.x, v.y, v.z]).zip(&f[2..]) {
                    let e = (x - y).abs();
                    assert!(e <= CURVE_TOL, "{row}: {x}");
                    curve_err = curve_err.max(e);
                }
            }
            _ => panic!("{row}"),
        }
        rows += 1;
    }
    assert_eq!(rows, 67);
    assert_eq!(curves[2].knots(), curves[7].knots());
    assert_eq!(curves[3].knots().len(), 5);
    for curve in &curves[1..6] {
        let [a, _, out] = curve.knots()[0];
        let [b, incoming, _] = *curve.knots().last().unwrap();
        assert!(((out - a) - (b - incoming)).norm_squared() < 1e-20);
    }
    println!("synchrono-gps: {rows} rows, largest point error {point_err:e} (relative), curve error {curve_err:e} m");
}

#[test]
fn bezier_files_close_by_default() {
    let flat = |_: Vec3| 0.;
    let text = "3 3\n0 0 0\n10 5 1\n20 0 2\n";
    let t = tools();
    assert_eq!(
        t.curve_from_text(text, 0., true, false, &flat)
            .unwrap()
            .knots()
            .len(),
        4
    );
    assert_eq!(
        t.curve_from_text(text, 0., true, true, &flat)
            .unwrap()
            .knots()
            .len(),
        3
    );
}

#[test]
fn legacy_projection_and_lifted_endpoint() {
    let legacy = tools().with_compiled_quirks(true);
    let p = legacy
        .to_cartesian(GpsCoord::new(-12.5, 130.25, 0.), 0.5, &slope)
        .unwrap();
    assert!((p.x - 17_841_388.887_895_78).abs() < 1e-6);
    let mut lifted = path();
    lifted.push(GpsCoord::new(43.0731, -89.4012, 5.));
    let old = legacy.curve_from_gps(&lifted, 0., true, &slope).unwrap();
    assert!(!old.is_closed());
    assert_eq!(old.knots().len(), 6);
}

#[test]
fn invalid_input_is_rejected() {
    let flat = |_: Vec3| 0.;
    assert!(GpsTools::new(GpsCoord::new(f64::NAN, 0., 0.)).is_none());
    let t = tools();
    assert!(t
        .to_cartesian(GpsCoord::new(43., f64::INFINITY, 0.), 0., &flat)
        .is_none());
    assert!(t
        .to_cartesian(GpsCoord::new(43., -89., 0.), f64::NAN, &flat)
        .is_none());
    assert!(t
        .to_cartesian(GpsCoord::new(43., -89., 0.), 0., &|_| f64::NAN)
        .is_none());
    assert!(t.curve_from_gps(&[], 0., true, &flat).is_none());
    for text in [
        "",
        "4\n",
        "3 2\n43 -89\n43.01\n43 -89\n",
        "3 2\n43 -89\n43.01 x\n43 -89\n",
        "3 2\n43 -89\n43.01 0.5abc\n43 -89\n",
        "3 2\n43 -89\n43.01 inf\n43 -89\n",
        "2 9\n0 0 0 0 0 0 0 0 0\n1 1 1 1 1 1 1 1",
        "2 2\n43 -89\n",
        "2 2\n43 x\n43 -89\n",
        "2 4\n0 0 0 0\n1 1 1 1\n",
    ] {
        assert!(
            t.curve_from_text(text, 0., true, false, &flat).is_none(),
            "{text:?}"
        );
    }
    assert_eq!(t, tools());
}

#[test]
fn signed_half_turns_and_closed_archive_round_trip() {
    for (origin, target) in [(-172., 8.), (8., -172.)] {
        let gps = GpsTools::new(GpsCoord::new(0., origin, 0.)).unwrap();
        let p = gps
            .to_cartesian(GpsCoord::new(0., target, 0.), 0., &|_| 0.)
            .unwrap();
        assert!(p.x * origin < 0.);
    }
    let route = BezierCurve::parse("3 3\n0 0 0\n10 5 1\n20 0 2\n\n", true).unwrap();
    let copy = BezierCurve::parse(&route.to_text(), true).unwrap();
    assert_eq!(copy.knots(), route.knots());
    for legacy in [false, true] {
        for input in [
            "2 2\n43 -89\n43 inf",
            "2 2\n43 -89\nNaN 10",
            "3 3\n0 0 0\n\n1 0 0\n2 0 0",
        ] {
            assert!(tools()
                .curve_from_text(input, 0., false, legacy, &|_| panic!(
                    "terrain called before validation"
                ))
                .is_none());
        }
    }
}
