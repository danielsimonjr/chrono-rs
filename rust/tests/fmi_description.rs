//! Replays `fmi-description.csv` (src/tests/rust/fmi-description.sh): the model
//! descriptions that fmu-forge writes for two probe components of
//! `FmuChronoComponentBase` (FMI 2 and FMI 3) and for the Chrono::Vehicle FMUs,
//! and the probes that the C++ refuses. Every row is text and compares exactly,
//! once from the exporter and once through the written XML and the reader.
use chrono_rs::{
    fmi2::{driver, units::Model, vehicle_units},
    fmi3::{
        Causality as C, Description, Exporter, Family, Initial, Value, Variability as V, Version,
    },
};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("fmi-description.csv");

/// Split one CSV line with double-quoted fields.
pub fn fields(line: &str) -> Vec<String> {
    let mut out = vec![String::new()];
    let (mut quoted, mut chars) = (false, line.chars().peekable());
    while let Some(c) = chars.next() {
        match (c, quoted) {
            ('"', true) if chars.peek() == Some(&'"') => {
                chars.next();
                out.last_mut().unwrap().push('"');
            }
            ('"', _) => quoted = !quoted,
            (',', false) => out.push(String::new()),
            (c, _) => out.last_mut().unwrap().push(c),
        }
    }
    out
}

fn fixtures() -> BTreeMap<String, Vec<Vec<String>>> {
    let mut map: BTreeMap<String, Vec<Vec<String>>> = BTreeMap::new();
    for line in TABLE.lines() {
        let mut row = fields(line);
        let name = row.remove(0);
        map.entry(name).or_default().push(row);
    }
    map
}

fn probe(version: Version, case: &str) -> Result<Exporter, String> {
    let model_exchange = version == Version::Fmi2;
    let mut e = Exporter::new(version, "probe", "probe-guid", true, model_exchange);
    let auto = if version == Version::Fmi2 {
        Some(Initial::None)
    } else {
        None
    };
    let exact = Some(Initial::Exact);
    let full = |e: &mut Exporter| -> Result<(), String> {
        e.add(
            "mass",
            Value::Real(2.5),
            "kg",
            "mass",
            C::Parameter,
            V::Fixed,
            None,
        )?;
        e.add(
            "count",
            Value::Integer(3),
            "1",
            "count",
            C::Parameter,
            V::Fixed,
            None,
        )?;
        e.add(
            "flag",
            Value::Boolean(true),
            "1",
            "flag",
            C::Input,
            V::Discrete,
            None,
        )?;
        e.add(
            "file",
            Value::Text("a,b \"q\"".into()),
            "1",
            "file, quoted",
            C::Parameter,
            V::Fixed,
            None,
        )?;
        e.add_family(
            &Family::Vector([1., 2., 3.]),
            "force",
            "N",
            "",
            "force",
            C::Input,
            V::Continuous,
            auto,
        )?;
        e.add_family(
            &Family::Quaternion([1., 0., 0., 0.]),
            "q",
            "1",
            "",
            "rotation",
            C::Output,
            V::Continuous,
            exact,
        )?;
        e.add_family(
            &Family::Coordsys([4., 5., 6.], [1., 0., 0., 0.]),
            "frame",
            "m",
            "",
            "frame",
            C::Output,
            V::Continuous,
            exact,
        )?;
        let frame = Family::FrameMoving([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 4]);
        e.add_family(
            &frame,
            "ref",
            "m",
            "m/s",
            "reference",
            C::Input,
            V::Continuous,
            auto,
        )?;
        e.add(
            "x",
            Value::Real(0.5),
            "m",
            "state",
            C::Local,
            V::Continuous,
            None,
        )?;
        if version == Version::Fmi2 {
            e.add(
                "der(x)",
                Value::Real(0.),
                "m/s",
                "rate",
                C::Local,
                V::Continuous,
                None,
            )?;
        }
        e.add_family(
            &Family::Vector([0.; 3]),
            "v",
            "m/s",
            "",
            "speed",
            C::Local,
            V::Continuous,
            auto,
        )?;
        if version == Version::Fmi2 {
            e.add_family(
                &Family::Vector([0.; 3]),
                "a",
                "m/s2",
                "",
                "acceleration",
                C::Local,
                V::Continuous,
                auto,
            )?;
        }
        e.add(
            "out",
            Value::Real(0.),
            "N",
            "output",
            C::Output,
            V::Continuous,
            None,
        )?;
        e.add(
            "calc",
            Value::Real(7.),
            "m",
            "calculated",
            C::CalculatedParameter,
            V::Fixed,
            None,
        )?;
        if version == Version::Fmi2 {
            e.declare_derivative("der(x)", "x", &["v"])?;
            e.declare_derivative("a", "v", &["x", "force"])?;
            e.declare_dependencies("out", &["mass", "q"])?;
            e.declare_dependencies("out", &["x"])?;
        } else {
            e.declare_dependencies("out", &["mass", "ref"])?;
            e.declare_dependencies("v", &["x"])?;
        }
        e.declare_dependencies("calc", &["mass"])
    };
    let one =
        |e: &mut Exporter, name: &str, value: Value, unit: &str, c: C, v: V, i: Option<Initial>| {
            e.add(name, value, unit, "", c, v, i).map(|_| ())
        };
    let result = match case.split_once('-').map(|(_, c)| c).unwrap_or("") {
        "probe" => full(&mut e),
        "integer-continuous" => one(
            &mut e,
            "n",
            Value::Integer(3),
            "1",
            C::Local,
            V::Continuous,
            None,
        ),
        "input-exact" => one(
            &mut e,
            "u",
            Value::Real(0.5),
            "1",
            C::Input,
            V::Continuous,
            exact,
        ),
        "input-approx" => one(
            &mut e,
            "u",
            Value::Real(0.5),
            "1",
            C::Input,
            V::Continuous,
            Some(Initial::Approx),
        ),
        "constant-parameter" => one(
            &mut e,
            "c",
            Value::Real(0.5),
            "1",
            C::Parameter,
            V::Constant,
            None,
        ),
        "continuous-parameter" => one(
            &mut e,
            "c",
            Value::Real(0.5),
            "1",
            C::Parameter,
            V::Continuous,
            None,
        ),
        "unknown-unit" => one(
            &mut e,
            "c",
            Value::Real(0.5),
            "furlong",
            C::Local,
            V::Continuous,
            None,
        ),
        "duplicate" => one(
            &mut e,
            "time",
            Value::Real(0.5),
            "s",
            C::Local,
            V::Continuous,
            None,
        ),
        "csys-derivative" => full(&mut e).and_then(|_| e.declare_derivative("frame", "frame", &[])),
        "output-without-dependencies" => one(
            &mut e,
            "o",
            Value::Real(0.),
            "1",
            C::Output,
            V::Continuous,
            None,
        ),
        "missing-dependency" => {
            full(&mut e).and_then(|_| e.declare_dependencies("out", &["nothing"]))
        }
        "family-default-initial" => e.add_family(
            &Family::Vector([0.; 3]),
            "w",
            "m/s",
            "",
            "speed",
            C::Local,
            V::Continuous,
            Some(Initial::None),
        ),
        "derivative" => {
            e.compiled_quirks = true;
            (|| {
                one(
                    &mut e,
                    "x",
                    Value::Real(0.5),
                    "m",
                    C::Local,
                    V::Continuous,
                    None,
                )?;
                one(
                    &mut e,
                    "der(x)",
                    Value::Real(0.),
                    "m/s",
                    C::Local,
                    V::Continuous,
                    None,
                )?;
                e.declare_dependencies("x", &[])?;
                e.declare_dependencies("der(x)", &["x"])?;
                e.declare_derivative("der(x)", "x", &["x"])
            })()
        }
        other => panic!("unknown probe {other}"),
    };
    result.and_then(|_| e.description()).map(|_| e)
}

fn resources() -> Vec<(String, String)> {
    vec![(
        driver::PATH_FILE.into(),
        include_str!("../../data/vehicle/paths/ISO_double_lane_change.txt").into(),
    )]
}

fn exporter(name: &str) -> Result<Exporter, String> {
    match name {
        n if n.starts_with("fmi2-") => probe(Version::Fmi2, n),
        n if n.starts_with("fmi3-") => probe(Version::Fmi3, n),
        "FMU2cs_PathFollowerDriver" => driver::PathFollowerCosim::new(resources()).unwrap().table(),
        "FMU2me_PathFollowerDriver" => driver::PathFollowerModex::new(resources()).unwrap().table(),
        other => vehicle_units::table(other).ok_or_else(|| format!("no unit {other}"))?,
    }
}

fn compare(name: &str, expected: &[Vec<String>], actual: &[Vec<String>], via: &str) {
    assert_eq!(
        expected.len(),
        actual.len(),
        "{name} ({via}): row count\n{actual:#?}"
    );
    for (e, a) in expected.iter().zip(actual) {
        assert_eq!(e, a, "{name} ({via})");
    }
}

#[test]
fn descriptions_match_fmu_forge() {
    let table = fixtures();
    assert_eq!(table.len(), 23, "fixture count");
    let mut rows = 0;
    for (name, expected) in &table {
        rows += expected.len();
        let built = exporter(name);
        if expected == &[vec!["reject".to_owned()]] {
            assert!(built.is_err(), "{name}: the C++ refuses this description");
            continue;
        }
        let e = built.unwrap_or_else(|err| panic!("{name}: {err}"));
        compare(name, expected, &e.description().unwrap().rows(), "exporter");
        let read = Description::parse(&e.to_xml().unwrap()).unwrap();
        compare(name, expected, &read.rows(), "written and read");
    }
    assert!(rows > 500, "{rows} rows");
}

#[test]
fn fmi3_derivatives_follow_the_standard_without_quirks() {
    let mut e = Exporter::new(Version::Fmi3, "m", "", false, true);
    e.add_family(
        &Family::Vector([0.; 3]),
        "p",
        "m",
        "",
        "p",
        C::Local,
        V::Continuous,
        None,
    )
    .unwrap();
    e.add_family(
        &Family::Vector([0.; 3]),
        "v",
        "m/s",
        "",
        "v",
        C::Local,
        V::Continuous,
        None,
    )
    .unwrap();
    e.declare_dependencies("p", &[]).unwrap();
    e.declare_dependencies("v", &[]).unwrap();
    e.declare_derivative("v", "p", &["v"]).unwrap();
    let d = e.description().unwrap();
    // p.x..p.z are 1..3, v.x..v.z are 4..6.
    assert_eq!(
        d.derivatives,
        vec![(4, vec![4, 5, 6]), (5, vec![4, 5, 6]), (6, vec![4, 5, 6])]
    );
    assert_eq!(d.variable("v.y").unwrap().derivative, Some(2));
    // A quaternion state needs a quaternion derivative.
    let before = e.description().unwrap();
    assert!(e.declare_derivative("v", "time", &[]).is_err());
    assert_eq!(
        e.description().unwrap(),
        before,
        "a refused declaration changes nothing"
    );
    e.compiled_quirks = true;
    assert!(e.declare_derivative("v", "p", &[]).is_err());
}

#[test]
fn rejected_additions_leave_the_exporter_unchanged() {
    let mut e = Exporter::new(Version::Fmi2, "m", "", true, false);
    e.add("a", Value::Real(1.), "m", "", C::Local, V::Continuous, None)
        .unwrap();
    let before = e.description().unwrap();
    // A family whose third member fails is removed as a whole.
    e.add(
        "f.z",
        Value::Real(0.),
        "m",
        "",
        C::Local,
        V::Continuous,
        None,
    )
    .unwrap();
    let mid = e.description().unwrap();
    assert!(e
        .add_family(
            &Family::Vector([0.; 3]),
            "f",
            "N",
            "",
            "",
            C::Local,
            V::Continuous,
            None
        )
        .is_err());
    assert_eq!(e.description().unwrap(), mid);
    assert!(!mid.units.contains_key("N"));
    assert!(e
        .add(
            "b",
            Value::Integer(1),
            "1",
            "",
            C::Local,
            V::Continuous,
            None
        )
        .is_err());
    assert!(e
        .add("a", Value::Real(1.), "m", "", C::Local, V::Continuous, None)
        .is_err());
    assert_ne!(before, mid);
}

#[test]
fn reader_refuses_broken_descriptions() {
    let good = probe(Version::Fmi2, "fmi2-probe")
        .unwrap()
        .to_xml()
        .unwrap();
    assert!(Description::parse(&good).is_ok());
    for (from, to) in [
        ("fmiVersion=\"2.0\"", "fmiVersion=\"1.0\""),
        ("<Real", "<Float128"),
        ("causality=\"input\"", "causality=\"sideways\""),
        ("dependencies=\"", "dependencies=\"9999 "),
        ("valueReference=\"1\"", "valueReference=\"x\""),
    ] {
        assert!(good.contains(from), "{from}");
        assert!(
            Description::parse(&good.replacen(from, to, 1)).is_err(),
            "{to}"
        );
    }
    let big = format!("{}{}", good, " ".repeat(chrono_rs::fmi3::MAX_TEXT));
    assert!(Description::parse(&big).is_err());
}

/// A description of 10,000 variables whose initial unknown depends 600,000 times on the
/// last variable stays within MAX_TEXT; reading it must not scan the variables for each
/// reference.
#[test]
fn long_dependency_lists_read_quickly() {
    let mut xml = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<fmiModelDescription fmiVersion=\"3.0\" modelName=\"m\" instantiationToken=\"t\">\n<CoSimulation modelIdentifier=\"m\"/>\n<ModelVariables>\n",
    );
    for i in 0..10_000 {
        xml.push_str(&format!(
            "<Float64 name=\"v{i}\" valueReference=\"{i}\" causality=\"output\" variability=\"continuous\"/>\n"
        ));
    }
    xml.push_str("</ModelVariables>\n<ModelStructure>\n<Output valueReference=\"0\"/>\n<InitialUnknown valueReference=\"0\" dependencies=\"");
    xml.push_str(&"9999 ".repeat(600_000));
    xml.push_str("\"/>\n</ModelStructure>\n</fmiModelDescription>\n");
    assert!(xml.len() < chrono_rs::fmi3::MAX_TEXT);
    // Each of the 600,000 references is one lookup in the ordered set of the 10,000 value references.
    let parsed = chrono_rs::fmi3::Description::parse(&xml).unwrap();
    assert_eq!(parsed.variables.len(), 10_000);
    assert_eq!(parsed.initial_unknowns.len(), 1);
    let (reference, dependencies) = &parsed.initial_unknowns[0];
    assert_eq!(*reference, 0);
    assert_eq!(dependencies.len(), 600_000);
    assert!(dependencies.iter().all(|&d| d == 9999));
}

#[test]
fn accessors_and_text_rows_hold_their_values() {
    use chrono_rs::fmi3::{FamilyKind, MachineState as S, Type, Variable};
    let mut e = Exporter::new(Version::Fmi3, "probe", "token", true, false);
    assert_eq!(e.version(), Version::Fmi3);
    assert_eq!(
        Exporter::new(Version::Fmi2, "probe", "", true, false).version(),
        Version::Fmi2
    );
    assert_eq!((e.len(), e.is_empty()), (1, false), "the time variable");
    e.add(
        "gain, scaled",
        Value::Real(2.5),
        "1",
        "a \"quoted\", text",
        C::Parameter,
        V::Fixed,
        None,
    )
    .unwrap();
    assert_eq!(e.len(), 2);
    assert_eq!(e.value("gain, scaled"), Some(&Value::Real(2.5)));
    assert_eq!(e.value("time"), Some(&Value::Real(0.)));
    assert_eq!(e.value("missing"), None);
    let pos = Family::from_values(FamilyKind::Vector, &[1., 2., 3.]).unwrap();
    e.add_family(
        &pos,
        "pos",
        "m",
        "m/s",
        "position",
        C::Output,
        V::Continuous,
        Some(Initial::Exact),
    )
    .unwrap();
    // Unit names up to 64 bytes.
    assert!(e
        .add_unit(&"u".repeat(64), [0, 1, 0, 0, 0, 0, 0, 0])
        .is_ok());
    assert!(e.add_unit(&"u".repeat(65), [0; 8]).is_err());
    let d = e.description().unwrap();
    // Family members are found by name; a missing member or a non-family is None.
    let refs = d.family_references(FamilyKind::Vector, "pos").unwrap();
    assert_eq!(
        refs,
        ["pos.x", "pos.y", "pos.z"].map(|n| d.variable(n).unwrap().value_reference)
    );
    assert_eq!(
        d.family_references(FamilyKind::Vector, "gain, scaled"),
        None
    );
    assert_eq!(d.family_references(FamilyKind::Quaternion, "pos"), None);
    // Text rows: comma-separated, a field with a comma or a quote in CSV quotes.
    let text = d.rows_text();
    assert!(text.starts_with("model,3.0,probe,1,0\n"), "{text}");
    assert!(text.contains(",\"gain, scaled\","), "{text}");
    assert!(text.contains(",\"a \"\"quoted\"\", text\"\n"), "{text}");
    assert_eq!(text.lines().count(), d.rows().len());
    // FMI 3 initialization mode: only variables with initial = exact are settable.
    let variable = |initial| Variable {
        name: "v".into(),
        value_reference: 1,
        ty: Type::Float64,
        causality: C::Local,
        variability: V::Continuous,
        initial,
        unit: "1".into(),
        description: String::new(),
        start: None,
        derivative: None,
    };
    assert!(variable(Initial::Exact).is_set_allowed(Version::Fmi3, S::InitializationMode));
    assert!(!variable(Initial::Calculated).is_set_allowed(Version::Fmi3, S::InitializationMode));
    assert!(!variable(Initial::Approx).is_set_allowed(Version::Fmi3, S::InitializationMode));
    // Attribute names are case-sensitive.
    assert_eq!(Initial::parse("exact"), Some(Initial::Exact));
    assert_eq!(Initial::parse("Exact"), None);
    assert_eq!(C::parse("Input"), None);
}

#[test]
fn written_xml_escapes_indents_and_reads_back() {
    use chrono_rs::fmi3::Type;
    let mut e = Exporter::new(Version::Fmi3, "probe", "token", true, false);
    e.add(
        "k",
        Value::Real(1.5),
        "1",
        "a < b & c > d",
        C::Parameter,
        V::Tunable,
        None,
    )
    .unwrap();
    e.add(
        "n",
        Value::Integer(3),
        "1",
        "count",
        C::Parameter,
        V::Fixed,
        None,
    )
    .unwrap();
    // set_value moves the start written at export.
    e.set_value("k", Value::Real(2.25)).unwrap();
    let d = e.description().unwrap();
    assert_eq!(d.variable("k").unwrap().start.as_deref(), Some("2.25"));
    let xml = e.to_xml().unwrap();
    assert_eq!(xml, d.to_xml());
    assert!(!xml.contains('\r'));
    assert!(xml.contains("a &lt; b &amp; c &gt; d"), "{xml}");
    assert!(
        xml.contains("\n\t<ModelVariables>\n") && xml.contains("\n\t</ModelVariables>\n"),
        "{xml}"
    );
    assert!(xml.ends_with("\n</fmiModelDescription>\n"), "{xml}");
    assert_eq!(Description::parse(&xml).unwrap().rows(), d.rows());
    // The closing tag may end the text without a newline.
    assert_eq!(Description::parse(xml.trim_end()).unwrap().rows(), d.rows());
    // Numbers may carry blanks, as std::stoi reads them.
    let blank = xml.replacen("valueReference=\"1\"", "valueReference=\" 1 \"", 1);
    assert_ne!(blank, xml);
    assert_eq!(Description::parse(&blank).unwrap().rows(), d.rows());
    // An FMI 3 variable without variability is discrete unless it is a float.
    let bare = xml
        .replace(" variability=\"fixed\"", "")
        .replace(" variability=\"tunable\"", "");
    let r = Description::parse(&bare).unwrap();
    assert_eq!(
        r.variable("n").map(|v| (v.ty, v.variability)),
        Some((Type::Int32, V::Discrete))
    );
    assert_eq!(r.variable("k").unwrap().variability, V::Continuous);
    // A truncated document is refused.
    assert!(Description::parse(&xml[..xml.len() - 2]).is_err());
}
