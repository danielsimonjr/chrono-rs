//! The exporter program of FmuChronoComponentBase (fmi2 and fmi3 ChFmuForgeExport.h):
//! the probes of fmi-description.csv (the descriptions that fmu-forge writes) built from
//! the line program of `exporter_from_program`, with the families (`variables_vec`),
//! `addDerivative` and `addDependencies`, and the probes that the C++ refuses.
use chrono_rs::fmi3::{exporter_from_program, Exporter, FamilyKind, Version};

const TABLE: &str = include_str!("fmi-description.csv");

/// The rows of one fixture as CSV lines without the fixture name.
fn fixture(name: &str) -> String {
    TABLE
        .lines()
        .filter_map(|l| l.strip_prefix(&format!("{name},")))
        .map(|l| format!("{l}\n"))
        .collect()
}

/// The probe of fmi-description.sh as a program.
fn probe(version: u8) -> String {
    let (two, auto) = (version == 2, if version == 2 { "none" } else { "" });
    let mut p = vec![
        format!("exporter\t{version}\tprobe\tprobe-guid\t1\t{}\t0", u8::from(two)),
        "add\tmass\treal\t2.5\tkg\tmass\tparameter\tfixed\t".into(),
        "add\tcount\tinteger\t3\t1\tcount\tparameter\tfixed\t".into(),
        "add\tflag\tboolean\t1\t1\tflag\tinput\tdiscrete\t".into(),
        "add\tfile\tstring\ta,b \"q\"\t1\tfile, quoted\tparameter\tfixed\t".into(),
        format!("family\tvec\tforce\t1 2 3\tN\t\tforce\tinput\tcontinuous\t{auto}"),
        "family\tquat\tq\t1 0 0 0\t1\t\trotation\toutput\tcontinuous\texact".into(),
        "family\tcsys\tframe\t4 5 6 1 0 0 0\tm\t\tframe\toutput\tcontinuous\texact".into(),
        format!("family\tframemoving\tref\t0 0 0 1 0 0 0 0 0 0 0 0 0 0\tm\tm/s\treference\tinput\tcontinuous\t{auto}"),
        "add\tx\treal\t0.5\tm\tstate\tlocal\tcontinuous\t".into(),
    ];
    if two {
        p.push("add\tder(x)\treal\t0\tm/s\trate\tlocal\tcontinuous\t".into());
    }
    p.push(format!(
        "family\tvec\tv\t0 0 0\tm/s\t\tspeed\tlocal\tcontinuous\t{auto}"
    ));
    if two {
        p.push(format!(
            "family\tvec\ta\t0 0 0\tm/s2\t\tacceleration\tlocal\tcontinuous\t{auto}"
        ));
    }
    p.push("add\tout\treal\t0\tN\toutput\toutput\tcontinuous\t".into());
    p.push("add\tcalc\treal\t7\tm\tcalculated\tcalculatedParameter\tfixed\t".into());
    if two {
        p.extend([
            "derivative\tder(x)\tx\tv".into(),
            "derivative\ta\tv\tx force".into(),
            "dependencies\tout\tmass q".into(),
            "dependencies\tout\tx".into(),
        ]);
    } else {
        p.extend([
            "dependencies\tout\tmass ref".into(),
            "dependencies\tv\tx".into(),
        ]);
    }
    p.push("dependencies\tcalc\tmass".into());
    p.join("\n")
}

#[test]
fn probes_equal_the_fmu_forge_descriptions() {
    for version in [2, 3] {
        let rows = exporter_from_program(&probe(version)).unwrap();
        assert_eq!(
            rows,
            fixture(&format!("fmi{version}-probe")),
            "fmi{version}"
        );
    }
    // addDerivative expands the families of the derivative and of the state.
    let rows = exporter_from_program(&probe(2)).unwrap();
    assert!(rows.lines().any(|l| l.starts_with("derivative,")));
}

#[test]
fn refused_probes_give_the_cpp_messages() {
    for (case, line) in [
        ("fmi2-csys-derivative", "derivative\tframe\tframe\t"),
        ("fmi2-missing-dependency", "dependencies\tout\tnothing"),
    ] {
        // The C++ refuses the probe (one row "reject"); the program too, and the probe
        // without the line is accepted.
        let program = format!("{}\n{line}", probe(2));
        assert_eq!(fixture(case), "reject\n", "{case}");
        assert!(exporter_from_program(&program).is_err(), "{case}");
        assert!(exporter_from_program(&probe(2)).is_ok());
    }
    // The compiled FMI 3 addDerivative refuses every declaration (fmi3-derivative).
    let derivative = "exporter\t3\tprobe\tprobe-guid\t1\t0\t1\n\
        add\tx\treal\t0.5\tm\t\tlocal\tcontinuous\t\n\
        add\tder(x)\treal\t0\tm/s\t\tlocal\tcontinuous\t\n\
        dependencies\tx\t\ndependencies\tder(x)\tx\nderivative\tder(x)\tx\tx";
    assert!(fixture("fmi3-derivative").starts_with("reject"));
    assert!(exporter_from_program(derivative).is_err());
    assert!(exporter_from_program(&derivative.replace("\t1\t0\t1\n", "\t1\t0\t0\n")).is_ok());
    for bad in [
        "",
        "exporter\t4\tp\tt\t1\t0\t0",
        "exporter\t2\tp\tt\t1\t0\t0\nadd\tm\treal\tnan\tkg\t\tparameter\tfixed\t",
        "exporter\t2\tp\tt\t1\t0\t0\nfamily\tvec\tf\t1 2\tN\t\t\tinput\tcontinuous\t",
        "exporter\t2\tp\tt\t1\t0\t0\nbogus",
    ] {
        assert!(exporter_from_program(bad).is_err(), "{bad:?}");
    }
    let many = format!(
        "exporter\t2\tp\tt\t1\t0\t0\n{}",
        "dependencies\ttime\t\n".repeat(100_000)
    );
    assert!(exporter_from_program(&many).is_err());
}

/// The families of an exporter (`variables_vec`): each family name keeps its kind.
#[test]
fn families_keep_their_kinds() {
    let mut e = Exporter::new(Version::Fmi2, "p", "t", true, false);
    let program = probe(2);
    assert!(exporter_from_program(&program).is_ok());
    e.add_family(
        &chrono_rs::fmi3::Family::Vector([0.; 3]),
        "w",
        "m/s",
        "",
        "",
        chrono_rs::fmi3::Causality::Local,
        chrono_rs::fmi3::Variability::Continuous,
        Some(chrono_rs::fmi3::Initial::None),
    )
    .unwrap();
    assert_eq!(e.families().get("w"), Some(&FamilyKind::Vector));
}

/// FmuVariable (`fmi3::Variable`): the variables of the FMI 2 probe description with the
/// value references, types, causality, variability, initial and units of the fmu-forge
/// rows (fmi2-probe of fmi-description.csv).
#[test]
fn variables_of_the_probe_equal_the_fmu_forge_rows() {
    use chrono_rs::fmi3::{Causality, Description, Initial, Type, Variability, Variable};
    let rows = exporter_from_program(&probe(2)).unwrap();
    let xml_rows: Vec<&str> = rows.lines().filter(|l| l.starts_with("var,")).collect();
    let mut e = Exporter::new(Version::Fmi2, "probe", "probe-guid", true, true);
    e.add(
        "mass",
        chrono_rs::fmi3::Value::Real(2.5),
        "kg",
        "mass",
        Causality::Parameter,
        Variability::Fixed,
        None,
    )
    .unwrap();
    let d: Description = e.description().unwrap();
    let mass: &Variable = d.variable("mass").unwrap();
    assert_eq!(
        (
            mass.ty,
            mass.causality,
            mass.variability,
            mass.initial,
            mass.unit.as_str()
        ),
        (
            Type::Float64,
            Causality::Parameter,
            Variability::Fixed,
            Initial::Exact,
            "kg"
        )
    );
    // The mass row of the compiled probe: index 1, value reference, Real, parameter, fixed, exact.
    let row = xml_rows
        .iter()
        .find(|l| l.split(',').nth(2) == Some("mass"))
        .unwrap();
    let f: Vec<&str> = row.split(',').collect();
    assert_eq!(f[3], mass.value_reference.to_string());
    assert_eq!(&f[4..9], ["Real", "parameter", "fixed", "exact", "kg"]);
}

/// The program lines `derivative` and `dependencies` are Exporter::declare_derivative and
/// Exporter::declare_dependencies.
#[test]
fn program_declarations_are_the_exporter_declarations() {
    use chrono_rs::fmi3::{Causality, Family, Initial, Value, Variability};
    let mut e = Exporter::new(Version::Fmi2, "p", "t", true, true);
    let local = |e: &mut Exporter, name: &str| {
        e.add(
            name,
            Value::Real(0.),
            "m",
            "",
            Causality::Local,
            Variability::Continuous,
            None,
        )
        .unwrap();
    };
    local(&mut e, "x");
    local(&mut e, "der(x)");
    e.add_family(
        &Family::Vector([0.; 3]),
        "v",
        "m",
        "",
        "",
        Causality::Output,
        Variability::Continuous,
        Some(Initial::None),
    )
    .unwrap();
    e.declare_derivative("der(x)", "x", &["v"]).unwrap();
    e.declare_dependencies("v", &["x"]).unwrap();
    let program = "exporter\t2\tp\tt\t1\t1\t0\n\
        add\tx\treal\t0\tm\t\tlocal\tcontinuous\t\n\
        add\tder(x)\treal\t0\tm\t\tlocal\tcontinuous\t\n\
        family\tvec\tv\t0 0 0\tm\t\t\toutput\tcontinuous\tnone\n\
        derivative\tder(x)\tx\tv\n\
        dependencies\tv\tx";
    assert_eq!(
        exporter_from_program(program).unwrap(),
        e.description().unwrap().rows_text()
    );
    // A rejected declaration keeps the exporter.
    let before = e.description().unwrap().rows_text();
    assert!(e.declare_dependencies("v", &["nothing"]).is_err());
    assert!(e.declare_derivative("nothing", "x", &[]).is_err());
    assert_eq!(e.description().unwrap().rows_text(), before);
}
