//! CRGTerrain (CRGTerrain.h) and its OpenCRG road against the compiled C
//! library and class: terrain-crg.csv from src/tests/rust/terrain-crg.sh,
//! replayed in row order (crgEvalxy2uv keeps a search history), with the
//! compiled quirks on. Then the documented behaviour where it differs, the
//! rejections and the input limits.
use chrono_rs::{
    math::Vec3,
    terrain::{CrgRoad, CrgTerrain, CRG_NORMAL_DELTA},
};
use std::collections::BTreeMap;

/// Every value: the same double arithmetic on the same single-precision
/// grid and glibc libm. The largest error measured is reported below.
const TOL: f64 = 1e-11;

/// The 41 files of data/vehicle/terrain/crg_roads in name order (roads 0-40).
pub const FILES: [&str; 41] = [
    "Barber",
    "Horstwalde",
    "Nuerburgring",
    "RoadCourse",
    "RoadCourse_D",
    "circle_100m_left",
    "circle_100m_right",
    "circle_50m_left",
    "circle_50m_right",
    "detrended_rms_course_1in",
    "detrended_rms_course_1p5in",
    "detrended_rms_course_2in",
    "detrended_rms_course_3in",
    "detrended_rms_course_4in",
    "halfround_10in",
    "halfround_12in",
    "halfround_14in",
    "halfround_16in",
    "halfround_18in",
    "halfround_20in",
    "halfround_22in",
    "halfround_24in",
    "halfround_26in",
    "halfround_28in",
    "halfround_2in",
    "halfround_30in",
    "halfround_4in",
    "halfround_6in",
    "halfround_8in",
    "handmade_arc",
    "handmade_banked",
    "handmade_circle",
    "handmade_curved",
    "handmade_curved_banked_sloped",
    "handmade_curved_minimalist",
    "handmade_sloped",
    "handmade_sloped_opts",
    "handmade_straight",
    "handmade_straight_double",
    "handmade_straight_minimalist",
    "handmade_vtest",
];

const STRAIGHT_ROAD: &str =
    "$ROAD_CRG                                          ! crg road parameters";

/// Roads 41-56: a base file and replacements of first occurrences, as
/// VARIANTS of terrain-crg.sh.
fn variants() -> Vec<(&'static str, Vec<(&'static str, String)>)> {
    let modes = |u: &str, v: &str, offsets: bool| {
        let mut e = vec![
            ("BORDER_MODE_U = 2", format!("BORDER_MODE_U = {u}")),
            ("BORDER_MODE_V = 2", format!("BORDER_MODE_V = {v}")),
        ];
        if offsets {
            e.insert(
                1,
                ("BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25".into()),
            );
            e.push(("BORDER_OFFSET_V = 0.0", "BORDER_OFFSET_V = -0.125".into()));
        }
        e
    };
    let opts = |text: &str| vec![(STRAIGHT_ROAD, format!("$ROAD_CRG_OPTS\n{text}$\n$ROAD_CRG"))];
    vec![
        ("handmade_sloped_opts", modes("1", "1", true)),
        ("handmade_sloped_opts", modes("3", "3", true)),
        ("handmade_sloped_opts", modes("4", "4", true)),
        ("handmade_sloped_opts", modes("0", "0", false)),
        (
            "handmade_sloped_opts",
            vec![
                ("BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25".into()),
                (
                    "REFLINE_CONTINUATION = 0",
                    "REFLINE_CONTINUATION = 0\n  BORDER_SMOOTH_UBEG = 2.5\n  BORDER_SMOOTH_UEND = 4.0"
                        .into(),
                ),
            ],
        ),
        (
            "handmade_straight",
            opts("BORDER_MODE_U = 4\nBORDER_MODE_V = 3\nBORDER_OFFSET_V = 0.5\n"),
        ),
        ("handmade_straight", opts("BORDER_MODE_U = 3\nBORDER_MODE_V = 4\n")),
        (
            "handmade_straight",
            opts("BORDER_MODE_U = 0\nBORDER_MODE_V = 1\nBORDER_OFFSET_V = 0.5\n"),
        ),
        (
            "circle_50m_left",
            vec![(
                "refline_continuation =   1.0000000000000000e+00",
                "refline_continuation =   1.0000000000000000e+00\nborder_mode_u = 1".into(),
            )],
        ),
        ("handmade_circle", opts("REFLINE_CONTINUATION = 1\n")),
        (
            "handmade_straight",
            vec![(
                "REFERENCE_LINE_END_PHI   = 0.0",
                "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_START_S   = 0.02\n\
                 REFERENCE_LINE_START_B   = 0.05\nREFERENCE_LINE_START_Z   = 1.5"
                    .into(),
            )],
        ),
        (
            "handmade_sloped",
            vec![(
                "REFERENCE_LINE_END_PHI   = 0.0",
                "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_Z     = 0.4".into(),
            )],
        ),
        (
            "handmade_curved",
            vec![(
                "REFERENCE_LINE_END_PHI   = 0.0",
                "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_X     = 21.5\n\
                 REFERENCE_LINE_END_Y     = 2.0"
                    .into(),
            )],
        ),
        (
            "handmade_straight",
            vec![(
                STRAIGHT_ROAD,
                "$ROAD_CRG_MODS\nGRID_NAN_OFFSET = 0.1\n$\n$ROAD_CRG".into(),
            )],
        ),
        (
            "handmade_circle",
            vec![
                (
                    STRAIGHT_ROAD,
                    "$ROAD_CRG_OPTS\nWARN_CURV_GLOBAL = 1\n$\n$ROAD_CRG".into(),
                ),
                (
                    "LONG_SECTION_V_LEFT      = 1.50",
                    "LONG_SECTION_V_LEFT      = 40.0".into(),
                ),
            ],
        ),
        ("handmade_circle", opts("WARN_CURV_LOCAL = 1\n")),
    ]
}

fn file(name: &str) -> Vec<u8> {
    let path = format!(
        "{}/../data/vehicle/terrain/crg_roads/{name}.crg",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

// Replace the first occurrence of `from` (in the text header of a binary
// file too).
fn replace(bytes: &[u8], from: &str, to: &str) -> Vec<u8> {
    let at = bytes
        .windows(from.len())
        .position(|w| w == from.as_bytes())
        .unwrap_or_else(|| panic!("{from}"));
    [&bytes[..at], to.as_bytes(), &bytes[at + from.len()..]].concat()
}

/// The bytes and name of road `r` of the table.
pub fn road_bytes(r: usize) -> (Vec<u8>, String) {
    if r < FILES.len() {
        return (file(FILES[r]), FILES[r].to_string());
    }
    let (base, edits) = &variants()[r - FILES.len()];
    let mut bytes = file(base);
    for (from, to) in edits {
        bytes = replace(&bytes, from, to);
    }
    (bytes, format!("variant_{r}"))
}

#[derive(Default)]
struct Errors(BTreeMap<u32, f64>);

impl Errors {
    fn check(&mut self, kind: u32, got: f64, want: f64, what: &str) {
        if got.is_nan() && want.is_nan() {
            return;
        }
        let e = (got - want).abs();
        let slot = self.0.entry(kind).or_default();
        *slot = slot.max(if e.is_nan() { f64::INFINITY } else { e });
        assert!(e <= TOL, "{what}: {got} vs {want} (error {e:e})");
    }

    fn all(&mut self, kind: u32, got: &[f64], want: &[f64], what: &str) {
        assert_eq!(got.len(), want.len(), "{what}");
        for (k, (&g, &w)) in got.iter().zip(want).enumerate() {
            self.check(kind, g, w, &format!("{what} [{k}]"));
        }
    }
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

#[test]
fn replay_matches_the_compiled_library_and_class() {
    let csv = include_str!("terrain-crg.csv");
    let mut errors = Errors::default();
    let (mut road, mut terrain): (Option<CrgRoad>, Option<CrgTerrain>) = (None, None);
    let mut current = usize::MAX;
    let mut counts = BTreeMap::<u32, usize>::new();
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|t| t.parse().unwrap()).collect();
        let (r, kind) = (row[0] as usize, row[1] as u32);
        let v = &row[2..];
        *counts.entry(kind).or_default() += 1;
        let what = format!("road {r} kind {kind}: {line}");
        if r != current {
            current = r;
            terrain = None;
            let (bytes, _) = road_bytes(r);
            road = CrgRoad::parse_with(&bytes, true);
        }
        match kind {
            0 => {
                assert_eq!(road.is_some(), v[0] == 1., "{what}");
                if let Some(road) = &road {
                    let (closed, lo, hi) = road.closed_track();
                    let got = [
                        &road.u_range()[..],
                        &road.v_range(),
                        &road.increments(),
                        &[flag(closed), lo, hi],
                    ]
                    .concat();
                    errors.all(0, &got, &v[1..], &what);
                }
            }
            1 => {
                let road = road.as_ref().unwrap();
                let (u, w) = (v[0], v[1]);
                let [x, y] = road.uv_to_xy(u, w);
                let z = road.uv_to_z(u, w);
                let [phi, curv] = road.uv_to_pk(u, w);
                let got = [1., x, y, flag(z.is_some()), z.unwrap_or(0.), 1., phi, curv];
                errors.all(1, &got, &v[2..], &what);
            }
            2 => {
                let road = road.as_ref().unwrap();
                let [u, w] = road.xy_to_uv(v[0], v[1]);
                errors.all(2, &[1., u, w], &v[2..], &what);
            }
            10 => {
                let (bytes, name) = road_bytes(r);
                let base = CrgRoad::parse_with(&bytes, true).unwrap();
                let mut t = CrgTerrain::from_road(base, &name, v[0] == 1., v[1] == 1.);
                t.set_compiled_quirks(true);
                assert!(t.set_post_distance(v[2]));
                let (p, q) = t.start_position();
                let got = [
                    t.length(),
                    t.width(),
                    flag(t.is_closed()),
                    t.start_heading(),
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    t.road().increments()[0],
                    t.road().increments()[1],
                ];
                errors.all(10, &got, &v[3..], &what);
                terrain = Some(t);
            }
            13 => {
                let t = terrain.as_ref().unwrap();
                let grid = t.mesh_vertices();
                if v.len() == 2 {
                    let (n, f) = grid.as_ref().map_or((0, 0), |(p, _, nv)| {
                        (p.len(), 2 * (p.len() / nv - 1) * (nv - 1))
                    });
                    assert_eq!([n as f64, f as f64], v, "{what}");
                } else {
                    let (vertices, uv, _) = grid.unwrap();
                    let k = v[0] as usize;
                    let p = vertices[k];
                    let got = [p.x, p.y, p.z, uv[k][0], uv[k][1]];
                    errors.all(13, &got, &v[1..], &what);
                }
            }
            12 => {
                let t = terrain.as_ref().unwrap();
                let points = t.curve_input(v[0] as usize).unwrap();
                assert_eq!(points.len() as f64, v[1], "{what}");
                let p = points[v[2] as usize];
                errors.all(12, &[p.x, p.y, p.z], &v[3..], &what);
            }
            14 => {
                let t = terrain.as_ref().unwrap();
                let [l, rr] = t.posts()[v[0] as usize];
                errors.all(14, &[l.x, l.y, l.z, rr.x, rr.y, rr.z], &v[1..], &what);
            }
            15 => {
                let t = terrain.as_ref().unwrap();
                let g = t.ground().unwrap();
                assert_eq!(g.name(), "ground");
                let got = [flag(g.fixed), 0., g.position.x, g.position.y, g.position.z];
                errors.all(15, &got, v, &what);
            }
            11 => {
                let t = terrain.as_ref().unwrap();
                let loc = Vec3::new(v[0], v[1], v[2]);
                let h = t.height(loc);
                let p = t.point(loc);
                let n = t
                    .normal(loc)
                    .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
                let f = f64::from(t.coefficient_friction(loc));
                let got = [h, p.x, p.y, p.z, n.x, n.y, n.z, f];
                errors.all(11, &got, &v[3..], &what);
            }
            _ => panic!("{what}"),
        }
    }
    for (kind, e) in &errors.0 {
        println!(
            "terrain-crg.csv kind {kind}: {} rows, largest error {e:.3e}",
            counts[kind]
        );
    }
    assert_eq!(counts[&0], FILES.len() + variants().len());
}

fn straight() -> Vec<u8> {
    file("handmade_straight")
}

fn edit(from: &str, to: &str) -> Vec<u8> {
    replace(&straight(), from, to)
}

#[test]
fn the_documented_checks_differ_from_the_compiled_ones() {
    // crgLoader.c:2663: compiled, a closed track with border_mode_u = 1 is
    // refused (road 49); documented, refline_continuation = 1 on a road that
    // does not close is.
    let (closed, _) = road_bytes(49);
    assert!(CrgRoad::parse_with(&closed, true).is_none());
    assert!(CrgRoad::parse(&closed).is_some());
    let open = edit(
        STRAIGHT_ROAD,
        "$ROAD_CRG_OPTS\nREFLINE_CONTINUATION = 1\n$\n$ROAD_CRG",
    );
    assert!(CrgRoad::parse_with(&open, true).is_some());
    assert!(CrgRoad::parse(&open).is_none());
    // crgLoader.c:2905: a lone grid_nan_offset (road 54).
    let (offset, _) = road_bytes(54);
    assert!(CrgRoad::parse_with(&offset, true).is_none());
    assert!(CrgRoad::parse(&offset).is_some());
    // crgLoader.c:2696: the local curvature test is the global one.
    let (global, _) = road_bytes(55);
    let local = replace(&global, "WARN_CURV_GLOBAL", "WARN_CURV_LOCAL");
    assert!(CrgRoad::parse(&global).is_none() && CrgRoad::parse(&local).is_none());
}

#[test]
fn documented_closed_tracks_continue_past_the_seam() {
    // crgEvalxy2uv.c:386 tests border_mode_u instead of
    // refline_continuation: compiled, past the end of a closed track u
    // grows along the end heading; documented, it starts again from the
    // start, so u stays in the closed range.
    let bytes = file("circle_50m_left");
    let compiled = CrgRoad::parse_with(&bytes, true).unwrap();
    let road = CrgRoad::parse(&bytes).unwrap();
    let (closed, lo, hi) = road.closed_track();
    assert!(closed && lo < 0. && hi > road.u_range()[1]);
    // Walking towards the start, 0.4 m left of the line (the search history
    // then starts near the end): in the closed range just before the start
    // (u in [-0.08, 0]), compiled u lands past the closed end; documented,
    // at the point itself.
    for k in (-20..=0).step_by(4) {
        let u0 = f64::from(k) * 0.01;
        let [x, y] = road.uv_to_xy(u0, 0.4);
        let [u, _] = compiled.xy_to_uv(x, y);
        let [u2, v2] = road.xy_to_uv(x, y);
        if k >= -8 {
            assert!(u > hi, "{u} {hi}");
            assert!(
                (u2 - u0).abs() < 1e-9 && (v2 - 0.4).abs() < 1e-9,
                "{u2} {v2}"
            );
        }
    }
    // A new search history finds the start in both.
    compiled.reset_history();
    let [x, y] = road.uv_to_xy(-0.08, 0.4);
    assert!((compiled.xy_to_uv(x, y)[0] + 0.08).abs() < 1e-9);
    road.reset_history();
}

#[test]
fn heights_follow_the_options_and_grid_nans() {
    // Missing values stay NaN (no modifiers are applied): records 7 and 8
    // of handmade_straight.crg.
    let road = CrgRoad::parse(&straight()).unwrap();
    assert!(road.uv_to_z(7., -1.5).unwrap().is_nan());
    assert!(road.uv_to_z(6.5, -1.4).unwrap().is_nan());
    // A NaN neighbour spoils a node value too (NaN times a zero fraction).
    assert!(road.uv_to_z(7., 1.).unwrap().is_nan());
    assert_eq!(road.uv_to_z(7., 0.5).unwrap(), f64::from(0.0111111f32));
    // A text field that is not a number is a missing value.
    let text = String::from_utf8(straight()).unwrap();
    let end = text.rfind("0.0000000").unwrap();
    let mut broken = text.clone();
    broken.replace_range(end..end + 9, "      nan");
    let road = CrgRoad::parse(broken.as_bytes()).unwrap();
    assert!(road.uv_to_z(22., 1.5).unwrap().is_nan());
    // Heights are single precision, even in a double precision file.
    let double = CrgRoad::parse(&file("handmade_straight_double")).unwrap();
    let single = CrgRoad::parse(&straight()).unwrap();
    assert_eq!(
        double.uv_to_z(3., 0.).unwrap(),
        single.uv_to_z(3., 0.).unwrap()
    );
    // The minimalist file has no edges: its sections start at v = 0.
    let minimal = CrgRoad::parse(&file("handmade_straight_minimalist")).unwrap();
    assert_eq!(minimal.v_range(), [0., 3.]);
    assert_eq!(
        minimal.uv_to_z(4., 1.5).unwrap(),
        single.uv_to_z(4., 0.).unwrap()
    );
    // border_mode_u = 0 refuses beyond the ends (road 44).
    let (none, _) = road_bytes(44);
    let road = CrgRoad::parse(&none).unwrap();
    assert!(road.uv_to_z(-0.1, 0.).is_none() && road.uv_to_z(22.1, 0.).is_none());
    assert!(road.uv_to_z(11., 1.6).is_none() && road.uv_to_z(11., 1.).is_some());
    // Roadside posts 0.1 m outside the edges, where crgEvaluv2z refuses:
    // their centres are 0.5 m above 0, as compiled. The clamped GetHeight
    // and GetPoint stay on the road.
    let mut t = CrgTerrain::from_road(road, "none", false, true);
    assert!(t.set_post_distance(10.));
    let posts = t.posts();
    assert_eq!(posts.len(), 2);
    assert!(posts.iter().all(|[l, r]| l.z == 0.5 && r.z == 0.5));
    let h = t.height(Vec3::new(11., 5., 0.));
    assert!(h != 0. && h == t.road().uv_to_z(11., 1.5).unwrap());
    // A long section 1e300 m to the left: no mesh rather than an overflow.
    let far = replace(
        &file("handmade_curved"),
        "D:long section at v =  1.500,m",
        "D:long section at v =  1e300,m",
    );
    let t = CrgTerrain::from_road(CrgRoad::parse(&far).unwrap(), "far", false, true);
    assert!(t.mesh_vertices().is_none() && t.mesh().is_none());
}

#[test]
fn verbose_and_ground_follow_the_compiled_class() {
    let mut t = CrgTerrain::new(&file("halfround_10in"), "halfround_10in", false, true).unwrap();
    // EnableVerbose: off for a new terrain (crgMsgSetLevel(None)).
    assert!(!t.verbose());
    t.enable_verbose(true);
    assert!(t.verbose());
    t.enable_verbose(false);
    assert!(!t.verbose());
    // GetGround: fixed, named "ground", at the origin, no collision shape.
    let g = t.ground().unwrap();
    assert!(g.fixed && g.name() == "ground" && g.position == Vec3::ZERO);
    assert!(g.radius == 0. && g.cuboid.is_none() && g.mesh.is_none());
    assert!(g.capsule.is_none() && g.cylinder.is_none());
}

#[test]
fn malformed_included_and_x_referenced_files_are_refused() {
    let bad = |from: &str, to: &str| CrgRoad::parse(&edit(from, to));
    for inc in ["0", "-1", "nan", "inf"] {
        assert!(bad(
            "REFERENCE_LINE_INCREMENT = 1.0",
            &format!("REFERENCE_LINE_INCREMENT = {inc}")
        )
        .is_none());
    }
    assert!(bad(
        "LONG_SECTION_V_INCREMENT = 0.50",
        "LONG_SECTION_V_INCREMENT = 0"
    )
    .is_none());
    // An unknown key is ignored: the increment keeps its default of 0.01.
    let road = bad("REFERENCE_LINE_INCREMENT", "REFERENCE_LINE_INCREMENX").unwrap();
    assert_eq!(road.increments()[0], 0.01);
    // The end of a text road comes from its records.
    let road = bad(
        "REFERENCE_LINE_END_U     = 22.0",
        "REFERENCE_LINE_END_U     = 1e9",
    )
    .unwrap();
    assert_eq!(road.u_range(), [0., 22.]);
    // No data line, no long section, mixed section kinds, an include and
    // reference line x and y channels.
    assert!(bad("$$$$$$$$10", "%%%%%%%%10").is_none());
    assert!(bad("D:long section 1,m", "D:long section 1,mm").is_some());
    assert!(bad("D:long section 1,m", "D:long section 1,cm").is_none());
    assert!(bad("D:long section 7,m", "D:long section at v = 9,m").is_none());
    assert!(bad(STRAIGHT_ROAD, "$ROAD_CRG_FILE\nother.crg\n$\n$ROAD_CRG").is_none());
    assert!(bad(
        "D:long section 1,m",
        "D:reference line x,m\nD:reference line y,m\nD:long section 1,m"
    )
    .is_none());
    // One record.
    let text = String::from_utf8(straight()).unwrap();
    let data = text.find("\n$$$$").unwrap() + 1;
    let first = data + text[data..].find('\n').unwrap() + 1;
    let one = &text.as_bytes()[..first + 81];
    assert!(CrgRoad::parse(one).is_none());
    assert!(CrgRoad::parse(&text.as_bytes()[..first + 162]).is_some());
    // A huge increment: no unbounded curve or post lists.
    let road = bad(
        "REFERENCE_LINE_INCREMENT = 1.0",
        "REFERENCE_LINE_INCREMENT = 1e300",
    )
    .unwrap();
    let mut t = CrgTerrain::from_road(road, "huge", false, true);
    assert!(t.set_post_distance(50.));
    assert!(t.posts().is_empty() && t.curve_input(0).is_none() && t.center_line().is_none());
    assert!(t.mesh_vertices().is_some_and(|m| m.0.len() == 23 * 7));
    // A binary road shorter than its end u says.
    let barber = file("halfround_10in");
    assert!(CrgRoad::parse(&barber[..barber.len() - 200]).is_none());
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
    assert!(CrgRoad::parse(padded(fit, 0).as_bytes()).is_some());
    assert!(CrgRoad::parse(padded(fit + 1, 0).as_bytes()).is_none());
    let room = chrono_rs::terrain::MAX_CRG_BYTES - padded(2, 0).len();
    assert!(CrgRoad::parse(padded(2, room).as_bytes()).is_some());
    assert!(CrgRoad::parse(padded(2, room + 1).as_bytes()).is_none());
}

#[test]
fn mutated_files_never_panic() {
    // Byte edits of a text and a binary road: every query runs on what is
    // read, and refusals are fine.
    let mut state = 0x9e3779b97f4a7c15u64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    let sources = [
        straight(),
        file("handmade_curved_banked_sloped"),
        file("halfround_10in"),
    ];
    for k in 0..300 {
        let mut bytes = sources[k % 3].clone();
        let header = bytes
            .windows(4)
            .position(|w| w == b"$$$$")
            .unwrap_or(bytes.len());
        for _ in 0..1 + next() % 4 {
            let at = (next() as usize) % header.max(1);
            bytes[at] = b"0123456789.-+eE $!*=\n\rnNaA:"[(next() % 27) as usize];
        }
        if let Some(road) = CrgRoad::parse(&bytes) {
            let t = CrgTerrain::from_road(road, "m", k % 2 == 0, true);
            for q in [-50., -1., 0., 3.3, 11., 1e3, f64::NAN, f64::INFINITY] {
                let loc = Vec3::new(q, 0.37 * q, 0.);
                let _ = (t.height(loc), t.point(loc), t.normal(loc));
                let _ = (
                    t.road().uv_to_xy(q, q),
                    t.road().uv_to_z(q, -q),
                    t.road().uv_to_pk(q, 1.),
                );
            }
            let _ = (
                t.mesh_vertices().map(|m| m.0.len()),
                t.curve_input(0),
                t.posts(),
            );
        }
    }
}

#[test]
fn terrain_queries_clamp_to_the_road_and_follow_the_c_plus_plus_normal() {
    let mut terrain =
        CrgTerrain::new(&file("halfround_10in"), "halfround_10in", false, true).unwrap();
    assert_eq!([terrain.length(), terrain.width()], [100., 6.]);
    // Beyond the edge the height of the edge.
    let edge = terrain.height(Vec3::new(50.03, 3., 0.));
    assert_eq!(terrain.height(Vec3::new(50.03, 9., 5.)), edge);
    let p = terrain.point(Vec3::new(50.03, 9., 5.));
    assert!((p - Vec3::new(50.03, 3., edge)).norm() < 1e-12);
    // The normal of the finite-difference plane.
    let at = Vec3::new(50.0, 0.4, 0.);
    let (z0, zf, zl) = (
        terrain.height(at),
        terrain.height(at + Vec3::new(CRG_NORMAL_DELTA, 0., 0.)),
        terrain.height(at + Vec3::new(0., CRG_NORMAL_DELTA, 0.)),
    );
    let d = CRG_NORMAL_DELTA;
    let expected = Vec3::new(-(zf - z0) * d, -(zl - z0) * d, d * d).normalized();
    // The class takes (50 + d) - 50, which rounds d: 1.6e-14 apart here on
    // the steep side of the half round.
    let got = terrain.normal(at).unwrap();
    assert!((got - expected).norm() < 1e-13, "{got:?} {expected:?}");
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
    let mut circle =
        CrgTerrain::new(&file("circle_50m_left"), "circle_50m_left", false, false).unwrap();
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
    let simple = CrgTerrain::new(&file("halfround_10in"), "halfround_10in", true, true).unwrap();
    assert_eq!(simple.mesh().unwrap().mesh.vertices().len(), 10001 * 5);
    // 80,000 triangles: past the Wavefront writer; the full mesh has 40,000.
    assert!(simple.export_mesh_wavefront().is_none());
    let full = CrgTerrain::new(&file("halfround_10in"), "halfround_10in", false, true).unwrap();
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
    let mut t = CrgTerrain::new(&file("halfround_10in"), "halfround_10in", true, false).unwrap();
    assert_eq!(t.visualization(), [false, false]);
    assert_eq!(t.mesh().unwrap().mesh.vertices().len(), 10001 * 3);
    t.set_compiled_quirks(true);
    assert!(t.compiled_quirks() && t.mesh().is_none() && t.export_mesh_povray().is_none());
    let mut both = CrgTerrain::new(&file("halfround_10in"), "halfround_10in", true, true).unwrap();
    both.set_compiled_quirks(true);
    assert_eq!(both.mesh().unwrap().mesh.vertices().len(), 10001 * 5);
}
