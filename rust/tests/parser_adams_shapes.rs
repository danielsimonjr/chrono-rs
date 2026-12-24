//! Replays rust/tests/parser-adams-shapes.csv, written by
//! src/tests/rust/parser-adams-shapes.sh from the compiled ChParserAdams: the
//! visual shapes of the GRAPHICS records, the lengths of GetBodyList and
//! GetJointList, GetBody and GetJoint, the sorted PrintReport text and the
//! console text, through `adams::report::run_program` with compiled_quirks.
//! Numbers agree to 1e-11; a rotation is compared up to the sign of its
//! quaternion (the C++ shape frame comes from a rotation matrix).
use chrono_rs::adams::report::{self, Settings, VisType};
use chrono_rs::adams::{Model, Shape};

const FIXTURE: &str = include_str!("parser-adams-shapes.csv");
const DECK: &str = include_str!("parser-adams-shapes.adm");
const TOLERANCE: f64 = 1e-11;

fn data(name: &str) -> String {
    let dir = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../data/testing/joints/adams_models"
    );
    std::fs::read_to_string(format!("{dir}/test_{name}.adm")).unwrap()
}

/// The deck and settings lines of each case, in the order of the generator.
fn cases() -> Vec<(String, &'static str)> {
    let mut out = vec![];
    for stem in ["Revolute", "Spherical"] {
        for n in 1..=2 {
            out.push((data(&format!("{stem}_Case0{n}")), ""));
        }
    }
    for stem in ["Prismatic", "Cylindrical", "Universal"] {
        for n in 1..=3 {
            out.push((data(&format!("{stem}_Case0{n}")), ""));
        }
    }
    out.push((DECK.to_owned(), "verbose,1\n"));
    out.push((DECK.to_owned(), "visualization,none\n"));
    out
}

fn want(case: usize) -> Vec<&'static str> {
    let prefix = format!("{case},");
    FIXTURE
        .lines()
        .filter_map(|l| l.strip_prefix(prefix.as_str()))
        .collect()
}

fn program(case: usize, settings: &str, deck: &str, quirks: bool) -> String {
    let mut p = format!("{settings}quirks,{}\nshapes\nlists\n", quirks as u8);
    for row in want(case) {
        if let Some(rest) = row.strip_prefix("getbody,") {
            p.push_str(&format!("get,{}\n", rest.split(',').next().unwrap()));
        }
    }
    p.push_str("report\nconsole\ndeck\n");
    p.push_str(deck);
    p
}

/// Largest difference; panics on any other mismatch.
fn compare(case: usize, mine: &str, want: &[&str]) -> f64 {
    let mine: Vec<&str> = mine.lines().collect();
    assert_eq!(mine.len(), want.len(), "case {case}:\n{}", mine.join("\n"));
    let mut largest = 0f64;
    for (a, b) in mine.iter().zip(want) {
        if !b.starts_with("shape,") {
            assert_eq!(a, b, "case {case}");
            continue;
        }
        let fa: Vec<&str> = a.split(',').collect();
        let fb: Vec<&str> = b.split(',').collect();
        assert_eq!(
            (fa.len(), &fa[..3]),
            (fb.len(), &fb[..3]),
            "case {case}: {a} vs {b}"
        );
        let na: Vec<f64> = fa[3..].iter().map(|x| x.parse().unwrap()).collect();
        let nb: Vec<f64> = fb[3..].iter().map(|x| x.parse().unwrap()).collect();
        let error = |sign: f64| {
            (0..na.len())
                .map(|k| (if k >= 6 { sign * na[k] } else { na[k] } - nb[k]).abs())
                .fold(0., f64::max)
        };
        let e = error(1.).min(error(-1.));
        assert!(e <= TOLERANCE, "case {case}: {a} vs {b}");
        largest = largest.max(e);
    }
    largest
}

#[test]
fn shapes_lists_and_report_equal_cpp() {
    let mut largest = 0f64;
    let mut rows = 0;
    for (case, (deck, settings)) in cases().iter().enumerate() {
        let want = want(case);
        let mine = report::run_program(&program(case, settings, deck, true)).unwrap();
        largest = largest.max(compare(case, &mine, &want));
        rows += want.len();
    }
    assert_eq!(rows, FIXTURE.lines().count());
    println!("{rows} rows, largest error {largest:e}");
}

/// The replay fails when one number of a shape, one list length or one
/// report line changes.
#[test]
fn replay_detects_changes() {
    let (deck, settings) = &cases()[13];
    let want: Vec<String> = want(13).iter().map(|s| s.to_string()).collect();
    let mine = report::run_program(&program(13, settings, deck, true)).unwrap();
    for i in 0..want.len() {
        let mut other = want.clone();
        other[i] = if other[i].starts_with("shape,") {
            let mut f: Vec<String> = other[i].split(',').map(str::to_owned).collect();
            let v: f64 = f[5].parse().unwrap();
            f[5] = format!("{}", v + 1e-6);
            f.join(",")
        } else {
            format!("{}0", other[i])
        };
        let other: Vec<&str> = other.iter().map(String::as_str).collect();
        assert!(
            std::panic::catch_unwind(|| compare(13, &mine, &other)).is_err(),
            "row {i}"
        );
    }
}

/// By default a cylinder starts at its CM marker and a box at its CORNER
/// marker, as ADAMS places them, and a COR box is drawn; the compiled parser
/// centres both on the marker and skips the COR box.
#[test]
fn documented_shapes_differ_from_compiled_ones() {
    let model = Model::parse(DECK).unwrap();
    let settings = Settings::default();
    let doc = report::visual_shapes(&model, &settings, false);
    let compiled = report::visual_shapes(&model, &settings, true);
    assert_eq!(doc.len(), 5);
    for (d, c) in doc.iter().zip(&compiled) {
        let offset = match d.shape {
            Shape::Cylinder { length, .. } => chrono_rs::math::Vec3::new(0., 0., length / 2.),
            Shape::Box { size } => size / 2.,
            Shape::Ellipsoid { .. } => chrono_rs::math::Vec3::ZERO,
        };
        assert!((d.frame.position - c.frame.transform_point(offset)).norm() < 1e-15);
    }
    // The box of the deck runs from x = 0 to 4 along the pendulum (its marker Z axis is the
    // world X axis, its X axis the world Y axis): its center is (2, 0.1, 0.2).
    let Shape::Box { size } = doc[4].shape else {
        panic!("a box")
    };
    assert_eq!(size.z, 4.);
    assert!(
        (doc[4].frame.position - chrono_rs::math::Vec3::new(2., 0.1, 0.2)).norm() < 1e-14,
        "{:?}",
        doc[4].frame
    );
    let cor = Model::parse(&data("Prismatic_Case02")).unwrap();
    let boxes = |quirks| {
        report::visual_shapes(&cor, &settings, quirks)
            .iter()
            .filter(|s| matches!(s.shape, Shape::Box { .. }))
            .count()
    };
    assert_eq!((boxes(false), boxes(true)), (1, 0));
    // The default reads COR as CORNER and draws the box, so it reports no unexpected
    // token; compiled_quirks prints the two lines of ChParserAdams.cpp:607.
    assert_eq!(report::console(&cor, &settings, false), "");
    assert_eq!(report::console(&cor, &settings, true).lines().count(), 2);
    let mut none = settings;
    none.set_visualization_type(VisType::None);
    assert!(report::visual_shapes(&model, &none, false).is_empty());
    assert_eq!(report::console(&cor, &none, true), "");
    none.set_verbose(true);
    assert!(none.verbose);
}

/// GetBody and GetJoint find the items by identifier; the lists hold every
/// part and joint unless compiled_quirks, as the C++ never fills them.
#[test]
fn lookups_and_lists() {
    let model = Model::parse(DECK).unwrap();
    assert_eq!(model.get_body("02").unwrap().mass, 1.);
    assert!(model.get_body("2").is_none());
    assert_eq!(
        report::joint_type(model.get_joint("1").unwrap().kind),
        "REVOLUTE"
    );
    assert!(model.get_joint("01").is_none());
    assert_eq!(
        (model.body_list(false).len(), model.joint_list(false).len()),
        (2, 1)
    );
    assert_eq!(
        (model.body_list(true).len(), model.joint_list(true).len()),
        (0, 0)
    );
    // Malformed drawn records are refused; other GRAPHICS kinds are ignored.
    for (a, b) in [
        (", XS = 0.1", ", XS = -0.1"),
        (", XS = 0.1", ", XS = 0.1\n, XSCALE = 0.2"),
        (", CORNER = 0203", ", CORNER = 0999"),
        (", CORNER = 0203", ", CORNER = 0203\n, COR = 0203"),
        (", Y = 0.4", ", W = 0.4"),
    ] {
        assert!(DECK.contains(a), "{a}");
        assert!(Model::parse(&DECK.replacen(a, b, 1)).is_none(), "{b}");
    }
    assert!(Model::parse(&DECK.replacen(", SPDP", ", OUTLINE", 1)).is_some());
    for bad in [
        "visualization,all",
        "verbose,2",
        "quirks,x",
        "get",
        "nothing",
    ] {
        assert!(
            report::run_program(&format!("{bad}\ndeck\n{DECK}")).is_err(),
            "{bad}"
        );
    }
    assert!(report::run_program("shapes\n").is_err());
    // A program of exactly MAX_PROGRAM_LENGTH bytes runs; one byte more is refused.
    let exact = format!(
        "{}{}",
        "visualization,none\n".repeat(5),
        vec!["lists"; 174747].join("\n")
    );
    assert_eq!(exact.len(), report::MAX_PROGRAM_LENGTH);
    assert!(report::run_program(&format!("{exact}\ndeck\n{DECK}")).is_ok());
    let over = vec!["lists"; 174763].join("\n");
    assert_eq!(over.len(), report::MAX_PROGRAM_LENGTH + 1);
    assert!(report::run_program(&format!("{over}\ndeck\n{DECK}")).is_err());
}
