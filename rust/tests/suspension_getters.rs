//! The data getters of the 23 JSON suspension classes (SuspensionSpec::getter), replayed against the values that
//! suspension-getters.sh prints from the chrono_vehicle classes read with ReadSuspensionJSON. Every row must be
//! answered. Row layout: see src/tests/rust/suspension-getters.sh.
use chrono_rs::{axle::Getter, math::Vec3, wheeled::SuspensionSpec};

// Tolerances, declared before the comparison. The numbers are copied from the files and printed with 17 digits: they
// agree to the last bit but for a conversion (degrees, the SAE rates). The functors evaluate the same closed forms and
// curve interpolations (1e-9 relative).
const NUMBER: f64 = 1e-12;
const FUNCTOR: f64 = 1e-9;
/// Offsets from the rest length (m) and speeds (m/s) of the force samples, as in the generator.
const FORCE_SAMPLES: [[f64; 2]; 7] = [
    [-0.05, -0.5],
    [0., 0.],
    [0.05, 0.7],
    [0.15, 1.5],
    [-0.2, -2.],
    [0.3, 3.],
    [0.6, 0.2],
];
/// Angles (rad) and speeds (rad/s) of the torque samples.
const TORQUE_SAMPLES: [[f64; 2]; 4] = [[-0.2, -1.], [0., 0.], [0.1, 0.5], [0.3, 2.]];

/// The case order of suspension-getters.sh.
const FILES: [&str; 26] = [
    "generic/suspension/RigidSuspension.json",
    "generic/suspension/RigidPinnedAxle.json",
    "citybus/suspension/CityBus_LeafspringAxle.json",
    "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json",
    "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
    "generic/suspension/DeDionAxle.json",
    "generic/suspension/ToeBarDeDionAxle.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json",
    "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json",
    "gclass/suspension/G500_FrontAxle.json",
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "generic/suspension/SolidAxle.json",
    "generic/suspension/HendricksonPRIMAXX.json",
    "generic/suspension/DoubleWishbone.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json",
    "generic/suspension/MacPhersonStrut.json",
    "generic/suspension/MultiLink.json",
    "generic/suspension/ThreeLinkIRS.json",
    "generic/suspension/SemiTrailingArm.json",
    "gator/json/Gator_SingleWishboneFront.json",
];

fn data(name: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{name}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

/// The texts of the variants of suspension-getters-variants.tsv (cases 26 and up), in the order of first appearance:
/// the source file with each (old, new) row applied in turn to the first occurrence of old, as the generator does.
fn variants() -> Vec<(String, String)> {
    let table = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/suspension-getters-variants.tsv"
    ))
    .unwrap();
    let mut out: Vec<(String, String)> = Vec::new();
    for line in table.lines() {
        let [name, source, old, new] = line.split('\t').collect::<Vec<_>>()[..] else {
            panic!("variant row {line}");
        };
        if !out.iter().any(|(n, _)| n == name) {
            out.push((name.to_string(), data(source)));
        }
        let text = &mut out.iter_mut().find(|(n, _)| n == name).unwrap().1;
        assert!(text.contains(old), "variant {name}: text not found: {old}");
        *text = text.replacen(old, new, 1);
    }
    out
}

/// The names and texts of every case: FILES, then the variants.
fn cases() -> Vec<(String, String)> {
    let mut all: Vec<(String, String)> = FILES.iter().map(|f| (f.to_string(), data(f))).collect();
    all.extend(variants());
    all
}

/// The rest-length getter whose value the generator passes to a force functor.
fn rest_getter(name: &str, spec: &SuspensionSpec) -> String {
    let element = name
        .trim_start_matches("get")
        .trim_end_matches("ForceFunctor")
        .trim_end_matches("ForceCallback");
    // DoubleWishboneReduced has only getSpringRestLength.
    let element = if matches!(spec, SuspensionSpec::Reduced(_)) {
        "Spring"
    } else {
        element
    };
    format!("get{element}RestLength")
}

#[test]
fn every_getter_matches_chrono() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/suspension-getters.csv"
    ))
    .unwrap();
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split(',').collect()).collect();
    let cases = cases();
    let specs: Vec<SuspensionSpec> = cases
        .iter()
        // The C++ CSV holds what the compiled readers store (SAELeafspringAxle.cpp:167-168).
        .map(|(f, text)| {
            SuspensionSpec::from_json(text)
                .unwrap_or_else(|| panic!("{f}"))
                .with_compiled_quirks()
        })
        .collect();
    let mut worst = [0f64; 2];
    let close = |a: f64, b: f64, tol: f64, worst: &mut f64, what: &str| {
        let e = (a - b).abs() / b.abs().max(1.);
        *worst = worst.max(e);
        assert!(e <= tol, "{what}: {a} vs {b}");
    };
    for row in &rows {
        let case: usize = row[0].parse().unwrap();
        let (name, values) = (row[1], &row[2..]);
        let what = format!("{} {name}", cases[case].0);
        let got = specs[case]
            .getter(name)
            .unwrap_or_else(|| panic!("{what} unanswered"));
        let numbers: Vec<f64> = values
            .iter()
            .filter(|v| **v != "none")
            .map(|v| v.parse().unwrap())
            .collect();
        match got {
            Getter::Number(v) => {
                assert_eq!(numbers.len(), 1, "{what}");
                close(v, numbers[0], NUMBER, &mut worst[0], &what)
            }
            Getter::Flag(v) => {
                assert_eq!(numbers.len(), 1, "{what}");
                assert_eq!(f64::from(u8::from(v)), numbers[0], "{what}")
            }
            Getter::Vector(v) => {
                assert_eq!(numbers.len(), 3, "{what}");
                for (a, b) in [v.x, v.y, v.z].into_iter().zip(&numbers) {
                    close(a, *b, NUMBER, &mut worst[0], &what);
                }
            }
            Getter::Bushing(b) => match b {
                None => assert_eq!(values, &["none"], "{what}"),
                Some(b) => {
                    assert_eq!(numbers.len(), b.len(), "{what}");
                    for (a, c) in b.iter().zip(&numbers) {
                        close(*a, *c, NUMBER, &mut worst[0], &what);
                    }
                }
            },
            ref f @ Getter::Force(_) => {
                let rest_name = rest_getter(name, &specs[case]);
                let rest: f64 = rows
                    .iter()
                    .find(|r| r[0] == row[0] && r[1] == rest_name)
                    .unwrap()[2]
                    .parse()
                    .unwrap();
                assert_eq!(numbers.len(), FORCE_SAMPLES.len(), "{what}");
                for ([dx, v], c) in FORCE_SAMPLES.iter().zip(&numbers) {
                    close(
                        f.sample(rest + dx, *v).unwrap(),
                        *c,
                        FUNCTOR,
                        &mut worst[1],
                        &what,
                    );
                }
            }
            ref t @ Getter::Torque { .. } => {
                assert_eq!(numbers.len(), TORQUE_SAMPLES.len(), "{what}");
                for ([x, v], c) in TORQUE_SAMPLES.iter().zip(&numbers) {
                    close(t.sample(*x, *v).unwrap(), *c, FUNCTOR, &mut worst[1], &what);
                }
            }
        }
    }
    // SAELeafspringAxle.cpp:167-168 and SAEToeBarLeafspringAxle.cpp:208-209 store "Leafspring Bushing Data" in the
    // shackle bushing. By default the data belong to the leaf spring joints: getLeafspringBushingData gives the values
    // that the compiled getShackleBushingData reports.
    let mut stored = 0;
    for row in rows
        .iter()
        .filter(|r| r[1] == "getShackleBushingData" && r[2] != "none")
    {
        let (name, text) = &cases[row[0].parse::<usize>().unwrap()];
        let spec = SuspensionSpec::from_json(text).unwrap();
        let Some(Getter::Bushing(Some(leaf))) = spec.getter("getLeafspringBushingData") else {
            continue;
        };
        stored += 1;
        for (a, b) in leaf.iter().zip(&row[2..]) {
            let what = format!("{name} documented leaf spring bushing");
            close(*a, b.parse().unwrap(), NUMBER, &mut worst[0], &what);
        }
        assert_ne!(
            spec.getter("getShackleBushingData"),
            Some(Getter::Bushing(Some(leaf))),
            "{name}"
        );
    }
    assert_eq!(stored, 2);
    // Every case is answered, the variants included.
    let last: usize = rows.last().unwrap()[0].parse().unwrap();
    assert_eq!(last + 1, cases.len());
    println!(
        "{} rows; worst relative error: values {:.2e}, functors {:.2e}",
        rows.len(),
        worst[0],
        worst[1]
    );
}

#[test]
fn names_the_class_does_not_declare_are_refused() {
    let double = SuspensionSpec::from_json(&data(FILES[18])).unwrap();
    let reduced = SuspensionSpec::from_json(&data(FILES[20])).unwrap();
    for name in [
        "",
        "get",
        "getUCA",
        "getUCAInertia",
        "getUprightInertia",
        "getSpindleCOM",
        "getAxleTubeMass",
        "getuCAMass",
    ] {
        assert_eq!(double.getter(name), None, "{name}");
    }
    // The reduced double wishbone reports one inertia vector for its upright, and no shock rest length.
    assert_eq!(reduced.getter("getUprightInertiaMoments"), None);
    assert_eq!(reduced.getter("getShockRestLength"), None);
    assert!(matches!(
        reduced.getter("getUprightInertia"),
        Some(Getter::Vector(_))
    ));
    assert_eq!(Getter::Number(1.).sample(0., 0.), None);
    assert_eq!(Getter::Vector(Vec3::ZERO).sample(0., 0.), None);
}
