//! Replay of tests/fmi-winch.csv (src/tests/rust/fmi-winch.sh): the real ChExternalFmu over a unit with an
//! integer, a text and a vector, against [ExternalFmu] over `fmi3::winch` in FMI 2.0 and 3.0.
//!
//! Tolerance, declared before the comparison: 1e-14 of max(1, |value|) for the reals; texts, integers and
//! counts exactly.
use chrono_rs::fmi2::units::Component;
use chrono_rs::fmi3::external::{Check, ExternalFmu, Input};
use chrono_rs::fmi3::winch::Winch;
use chrono_rs::fmi3::{Exporter, Family, FamilyKind, Version};
use chrono_rs::fmi_output::{write_members, Entry, Member};

const TOL: f64 = 1e-14;

fn rows(kind: f64, version: f64) -> Vec<Vec<f64>> {
    include_str!("fmi-winch.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect::<Vec<_>>())
        .filter(|r| r[0] == kind && r[1] == version)
        .map(|r| r[2..].to_vec())
        .collect()
}

fn text(codes: &[f64]) -> String {
    codes.iter().map(|&c| c as u8 as char).collect()
}

fn unit(version: f64, verbose: bool) -> ExternalFmu {
    let v = if version == 2. {
        Version::Fmi2
    } else {
        Version::Fmi3
    };
    let unit = Component::new(Winch::new(v)).unwrap();
    ExternalFmu::load_from("winch.fmu", verbose, Box::new(unit)).unwrap()
}

fn vector(fmu: &ExternalFmu) -> Vec<f64> {
    let family = fmu.get_family(FamilyKind::Vector, "offset").unwrap();
    family.values()
}

#[test]
fn texts_and_lists_match_chrono() {
    for v in [2., 3.] {
        let fmu = unit(v, true);
        let kinds = [Check::State, Check::Real, Check::Int, Check::Input];
        for (r, kind) in rows(1., v).iter().zip(kinds) {
            assert_eq!(fmu.list(kind).join("\n") + "\n", text(&r[1..]));
        }
        assert_eq!(fmu.log(), text(&rows(2., v)[0]));
        assert_eq!(fmu.variables_text(), text(&rows(3., v)[0]));
        // Without SetVerbose, Load prints nothing.
        assert_eq!(unit(v, false).log(), "");
    }
}

#[test]
fn steps_match_chrono() {
    let mut count = 0;
    let mut worst = 0f64;
    for v in [2., 3.] {
        let mut fmu = unit(v, false);
        fmu.set_initial_condition("x", -0.25).unwrap();
        fmu.set_int_parameter_value("gear", 4).unwrap();
        fmu.set_string_parameter_value("label", "drum").unwrap();
        fmu.set_real_input(
            "u",
            Input::Function(Box::new(|t| 2. * (5. * t).sin() + 0.3)),
        )
        .unwrap();
        fmu.initialize().unwrap();
        for r in rows(4., v) {
            fmu.step(0.01).unwrap();
            let mut values = vec![fmu.states()[0], fmu.get_real_variable("der(x)").unwrap()];
            for n in ["gear", "turns"] {
                values.push(fmu.get_int_variable(n).unwrap() as f64);
            }
            values.push(fmu.get_real_variable("u").unwrap());
            values.extend(vector(&fmu));
            assert_eq!(values.len(), r.len() - 1);
            for (x, e) in values.iter().zip(&r[1..]) {
                worst = worst.max((x - e).abs() / e.abs().max(1.));
                count += 1;
            }
            match r[0] as i32 {
                3 => fmu.set_family("offset", &Family::Vector([0.1, -0.7, 1.3])),
                6 => fmu.set_int_variable("gear", -2.9),
                9 => fmu.set_family("offset", &Family::Vector([-5., 1e-3, 0.25])),
                _ => Some(()),
            }
            .unwrap();
        }
        for r in rows(5., v) {
            fmu.set_int_variable("gear", r[0]).unwrap();
            assert_eq!(fmu.get_int_variable("gear"), Some(r[1] as i64));
        }
    }
    println!("fmi-winch: {count} values, largest relative error {worst:e}");
    assert_eq!(count, 192);
    assert!(worst <= TOL, "{worst:e}");
}

#[test]
fn debug_logging_follows_the_call_or_the_compiled_wrapper() {
    let categories = ["logEvents".to_owned(), "logStatus".to_owned()];
    for v in [2., 3.] {
        // Compiled: a call with `false` never reaches the unit, so the messages stay on.
        let mut fmu = unit(v, false);
        fmu.compiled_quirks = true;
        assert_eq!(fmu.debug_logging(), None);
        let mut calls = 0.;
        for r in rows(6., v) {
            fmu.set_debug_logging(r[0] == 1., &categories).unwrap();
            calls += r[0];
            assert_eq!(calls, r[1]);
            assert_eq!(fmu.debug_logging(), Some(&categories[..]));
        }
        let last = fmu.debug_logging().unwrap().join("\n") + "\n";
        assert_eq!(last, text(&rows(7., v)[0]));
        // As declared: `false` stops the messages.
        fmu.compiled_quirks = false;
        fmu.set_debug_logging(false, &[]).unwrap();
        assert_eq!(fmu.debug_logging(), None);
    }
}

#[test]
fn refused_calls_keep_the_unit() {
    for v in [2., 3.] {
        let mut fmu = unit(v, false);
        fmu.initialize().unwrap();
        fmu.set_family("offset", &Family::Vector([1., 2., 3.]))
            .unwrap();
        for value in [2147483648., -2147483649., f64::NAN, f64::INFINITY, 1e300] {
            assert!(fmu.set_int_variable("gear", value).is_none());
        }
        for name in ["x", "nope", "label", "turns"] {
            assert!(fmu.set_int_variable(name, 1.).is_none(), "{name}");
        }
        for name in ["x", "nope", "label"] {
            assert!(fmu.get_int_variable(name).is_none(), "{name}");
        }
        assert!(fmu.get_family(FamilyKind::Vector, "nope").is_none());
        assert!(fmu.get_family(FamilyKind::Quaternion, "offset").is_none());
        for bad in [f64::NAN, f64::INFINITY] {
            let value = Family::Vector([7., 8., bad]);
            assert!(fmu.set_family("offset", &value).is_none());
        }
        assert!(fmu.set_family("nope", &Family::Vector([0.; 3])).is_none());
        assert_eq!(vector(&fmu), [1., 2., 3.]);
        assert_eq!(fmu.get_int_variable("gear"), Some(3));
    }
}

/// Rows 8: ChOutputFMU::out_ref writes the members of a shared object for its first pointer only.
#[test]
fn shared_objects_get_their_variables_once() {
    let row = include_str!("fmi-winch.csv").lines().last().unwrap();
    let codes: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
    assert_eq!(codes[0], 8.);
    let real = |n: &str, x: f64| Entry::new(n, Member::Real(x));
    let leaf = |id: u32| Member::Shared(id, vec![real("a", 1.), real("b", 2.)]);
    let holder = vec![
        real("before", 3.),
        Entry::new("leaf", leaf(1)),
        real("after", 4.),
    ];
    let entries = [
        Entry::new("one", leaf(1)),
        Entry::new("again", leaf(1)),
        Entry::new("two", leaf(2)),
        Entry::new("none", Member::Shared(0, vec![])),
        Entry::new("holder", Member::Object(holder)),
    ];
    let mut exporter = Exporter::new(Version::Fmi2, "unit", "", true, false);
    let names = write_members(&mut exporter, &entries).unwrap();
    assert_eq!(names.join("\n") + "\n", text(&codes[1..]));
}
