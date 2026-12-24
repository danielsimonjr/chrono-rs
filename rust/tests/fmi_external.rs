//! Replay of tests/fmi-external.csv (src/tests/rust/fmi-external.sh): the real ChExternalFmu
//! loading the Van der Pol model-exchange FMUs of the Chrono::FMI demos (FMI 2.0 and 3.0) in a
//! ChSystemSMC, against [ExternalFmu] over the Rust units of `fmi3::vdp`.
//!
//! Tolerance, declared before the comparison: 1e-13 of max(1, |value|) for the states, the
//! variables and the time; the explicit Euler step and the derivatives are the same
//! floating-point operations in both. One value is not compared: `der(v)` after
//! `Initialize`, which the C++ unit leaves uninitialized (`double a;` of vdpFMU.h, set only
//! by the first post-step callback) and which reads as -4e32 and 3e223 in the reference.
use chrono_rs::fmi2::units::Component;
use chrono_rs::fmi3::external::{Check, ExternalFmu, Input};
use chrono_rs::fmi3::vdp::VanDerPol;
use chrono_rs::fmi3::{Family, FamilyKind, Version};
use std::f64::consts::TAU;

const TOL: f64 = 1e-13;

fn rows() -> Vec<Vec<String>> {
    include_str!("fmi-external.csv")
        .lines()
        .map(|l| l.split(',').map(str::to_owned).collect())
        .collect()
}

fn unit(version: u32, quirks: bool) -> ExternalFmu {
    let v = if version == 2 {
        Version::Fmi2
    } else {
        Version::Fmi3
    };
    let mut fmu = ExternalFmu::load(Box::new(Component::new(VanDerPol::new(v)).unwrap())).unwrap();
    fmu.compiled_quirks = quirks;
    fmu
}

fn kind(name: &str) -> Check {
    match name {
        "states" | "state" => Check::State,
        "inputs" | "input" => Check::Input,
        "real" => Check::Real,
        "int" => Check::Int,
        _ => Check::String,
    }
}

#[test]
fn lists_and_checks_match_chrono() {
    let rows = rows();
    for version in [2u32, 3] {
        let v = version.to_string();
        let fmu = unit(version, true);
        let num: usize = rows.iter().find(|r| r[0] == "num" && r[1] == v).unwrap()[2]
            .parse()
            .unwrap();
        assert_eq!(fmu.num_states(), num);
        for k in ["states", "real", "int", "inputs"] {
            let expected: Vec<String> = rows
                .iter()
                .filter(|r| r[0] == "list" && r[1] == v && r[2] == k)
                .map(|r| r[3].clone())
                .collect();
            assert_eq!(fmu.list(kind(k)), expected, "FMI {version} {k}");
        }
        let mut checks = 0;
        for r in rows.iter().filter(|r| r[0] == "check" && r[1] == v) {
            assert_eq!(
                fmu.check(kind(&r[2]), &r[3]).is_ok(),
                r[4] == "1",
                "FMI {version} {} {}",
                r[2],
                r[3]
            );
            checks += 1;
        }
        assert_eq!(checks, 35);
        // Documented: string parameters of an FMI 3 unit get the checks of FMI 2
        // (ChFmu3Wrapper::checkParamString returns true for every name as compiled).
        let documented = unit(version, false);
        for n in ["mu", "x", "nope", "u"] {
            assert!(documented.check(Check::String, n).is_err());
        }
    }
    let fmu = unit(3, false);
    assert_eq!(
        fmu.check(Check::State, "nope").unwrap_err(),
        "[ChFmu3Wrapper::checkState] variable 'nope' does not exist"
    );
    assert_eq!(
        unit(2, false).check(Check::Real, "x").unwrap_err(),
        "[ChFmu2Wrapper::checkParam] illegal to set variable 'x'"
    );
}

/// Scene `index` of the generator, set up as the C++ does.
fn scene(index: u32) -> (ExternalFmu, f64, usize, u32) {
    match index {
        0 => {
            let mut fmu = unit(2, true);
            fmu.set_initial_condition("x", 2.5).unwrap();
            fmu.set_real_parameter_value("mu", 1.5).unwrap();
            fmu.set_real_input("u", Input::Function(Box::new(f64::sin)))
                .unwrap();
            (fmu, 0.01, 1000, 2)
        }
        1 => {
            let mut fmu = unit(3, true);
            fmu.set_initial_condition("x", -1.).unwrap();
            fmu.set_initial_condition("v", 0.5).unwrap();
            fmu.set_real_parameter_value("mu", 0.3).unwrap();
            // ChFunctionSine(0.8, 0.25, 0.4): 0.8 sin(2π 0.25 t + 0.4).
            let rate = TAU * 0.25;
            fmu.set_real_input(
                "u",
                Input::ChFunction(Box::new(move |t: f64| 0.8 * (rate * t + 0.4).sin())),
            )
            .unwrap();
            (fmu, 0.02, 400, 3)
        }
        2 => (unit(2, true), 0.005, 300, 2),
        _ => {
            // Repeated setters keep the first value; a std::function input wins over a ChFunction.
            let mut fmu = unit(2, false);
            fmu.set_initial_condition("x", 1.).unwrap();
            fmu.set_initial_condition("x", -0.5).unwrap();
            fmu.set_real_parameter_value("mu", 2.).unwrap();
            fmu.set_real_parameter_value("mu", 0.4).unwrap();
            let rate = TAU * 0.1;
            fmu.set_real_input(
                "u",
                Input::ChFunction(Box::new(move |t: f64| 0.3 * (rate * t).sin())),
            )
            .unwrap();
            fmu.set_real_input("u", Input::Function(Box::new(f64::cos)))
                .unwrap();
            fmu.set_real_input("u", Input::Function(Box::new(f64::sin)))
                .unwrap();
            (fmu, 0.01, 50, 2)
        }
    }
}

#[test]
fn steps_match_chrono() {
    let rows = rows();
    let mut worst = 0f64;
    let mut count = 0;
    for index in 0..4u32 {
        let (mut fmu, dt, steps, version) = scene(index);
        fmu.initialize().unwrap();
        let mine: Vec<Vec<f64>> = rows
            .iter()
            .filter(|r| r[0] == "step" && r[1] == version.to_string() && r[2] == index.to_string())
            .map(|r| r[3..].iter().map(|x| x.parse().unwrap()).collect())
            .collect();
        assert_eq!(mine.len(), steps + 1);
        for (k, r) in mine.iter().enumerate() {
            if index == 2 && k == 101 {
                fmu.set_real_variable("u", 0.7).unwrap();
            }
            let y = if k == 0 {
                fmu.initial_states().unwrap()
            } else {
                fmu.step(dt).unwrap();
                fmu.states().to_vec()
            };
            let mut got = vec![k as f64, fmu.time(), y[0], y[1]];
            for n in ["x", "v", "der(x)", "der(v)", "u"] {
                got.push(fmu.get_real_variable(n).unwrap());
            }
            for (i, (g, e)) in got.iter().zip(r).enumerate() {
                if k == 0 && i == 7 {
                    assert_eq!(*g, 0., "der(v) starts at 0 here");
                    continue;
                }
                let err = (g - e).abs() / e.abs().max(1.);
                worst = worst.max(err);
                assert!(err <= TOL, "scene {index} step {k} column {i}: {g} vs {e}");
            }
            count += 1;
        }
        // Every setter is refused after Initialize, with the FMU unchanged.
        let before = (
            fmu.states().to_vec(),
            fmu.time(),
            fmu.get_real_variable("mu"),
        );
        assert!(fmu.set_initial_condition("x", 1.).is_err());
        assert!(fmu.set_real_parameter_value("mu", 1.).is_err());
        assert!(fmu
            .set_real_input("u", Input::Function(Box::new(|_| 0.)))
            .is_err());
        assert!(fmu.set_int_parameter_value("mu", 1).is_err());
        assert!(fmu.set_string_parameter_value("mu", "a").is_err());
        assert!(fmu.initialize().is_err());
        assert_eq!(
            before,
            (
                fmu.states().to_vec(),
                fmu.time(),
                fmu.get_real_variable("mu")
            )
        );
    }
    for r in rows.iter().filter(|r| r[0] == "reject") {
        assert_eq!(
            r[3], "1",
            "the C++ refuses setter {} after Initialize",
            r[2]
        );
    }
    eprintln!("fmi-external: {count} samples, largest relative error {worst:.1e}");
}

#[test]
fn invalid_calls_are_refused() {
    let mut fmu = unit(2, false);
    // Before Initialize: no step; unknown and misclassified names and nonfinite values are
    // refused without recording anything.
    assert!(fmu.step(0.01).is_none());
    assert!(fmu.set_initial_condition("mu", 1.).is_err());
    assert!(fmu.set_initial_condition("x", f64::NAN).is_err());
    assert!(fmu.set_real_parameter_value("der(v)", 1.).is_err());
    assert!(fmu
        .set_real_input("x", Input::Function(Box::new(|_| 1.)))
        .is_err());
    assert!(fmu.set_int_parameter_value("mu", 2).is_err());
    fmu.initialize().unwrap();
    assert_eq!(fmu.states(), [2., 0.]);
    assert_eq!(fmu.get_real_variable("mu"), Some(1.));
    // Nonpositive or nonfinite steps are refused with the state unchanged.
    for dt in [0., -0.1, f64::NAN, f64::INFINITY] {
        assert!(fmu.step(dt).is_none());
        assert_eq!((fmu.states(), fmu.time()), (&[2., 0.][..], 0.));
    }
    // The FMU applies its access rules after initialization: the fixed parameter is refused.
    assert!(fmu.set_real_variable("mu", 3.).is_none());
    assert!(fmu.set_real_variable("u", f64::NAN).is_none());
    assert!(fmu.set_int_variable("u", 1.).is_none());
    assert_eq!(fmu.get_int_variable("mu"), None);
    assert!(fmu.get_family(FamilyKind::Vector, "q").is_none());
    assert!(fmu
        .set_family(
            "q",
            &Family::from_values(FamilyKind::Vector, &[1., 2., 3.]).unwrap()
        )
        .is_none());
    assert_eq!(fmu.get_real_variable("mu"), Some(1.));
}

#[test]
fn repeated_setters_keep_the_first_value() {
    // As the C++ unordered_map::insert, in both modes (scene 3 of the reference).
    for quirks in [false, true] {
        let mut fmu = unit(2, quirks);
        fmu.set_initial_condition("x", 1.).unwrap();
        fmu.set_initial_condition("x", -0.5).unwrap();
        fmu.set_real_parameter_value("mu", 2.).unwrap();
        fmu.set_real_parameter_value("mu", 0.4).unwrap();
        fmu.set_real_input("u", Input::ChFunction(Box::new(|_: f64| 0.3)))
            .unwrap();
        fmu.set_real_input("u", Input::Function(Box::new(|_| 0.1)))
            .unwrap();
        fmu.set_real_input("u", Input::Function(Box::new(|_| 0.2)))
            .unwrap();
        fmu.initialize().unwrap();
        fmu.step(0.1).unwrap();
        assert_eq!(fmu.states()[0], 1.);
        assert_eq!(fmu.get_real_variable("mu"), Some(2.));
        assert_eq!(fmu.get_real_variable("u"), Some(0.1));
        assert_eq!(fmu.states()[1], 0.1 * (-1. + 0.1));
    }
}

#[test]
fn refused_update_restores_the_states() {
    // An input that turns nonfinite makes the update at the end of the step fail: the step is
    // refused with the states, the time and the next step as before.
    for version in [2, 3] {
        let mut fmu = unit(version, false);
        fmu.set_real_input(
            "u",
            Input::Function(Box::new(|t| if t > 0.035 { f64::NAN } else { t.sin() })),
        )
        .unwrap();
        fmu.initialize().unwrap();
        for _ in 0..3 {
            fmu.step(0.01).unwrap();
        }
        let (states, time) = (fmu.states().to_vec(), fmu.time());
        assert!(fmu.step(0.01).is_none());
        assert_eq!(fmu.states(), states.as_slice());
        assert_eq!(fmu.time(), time);
        assert_eq!(fmu.get_real_variable("x"), Some(states[0]));
        assert!(fmu.step(0.01).is_none());
        assert_eq!(fmu.states(), states.as_slice());
    }
}

/// The structure of the demo units (vdpFMU.cpp:105-108 of both versions):
/// der(x) depends on v; der(v) on x, v and mu, as a derivative and as a
/// declared dependency. The input u is not listed, as in the C++.
#[test]
fn derivative_dependencies_match_the_demo_units() {
    use chrono_rs::fmi2::units::Model;
    for v in [Version::Fmi2, Version::Fmi3] {
        let d = VanDerPol::new(v).table().unwrap().description().unwrap();
        let r = |n: &str| d.reference(n).unwrap();
        let deps = |of: &str| -> Vec<u32> {
            let mut list = d
                .derivatives
                .iter()
                .find(|(x, _)| *x == r(of))
                .unwrap_or_else(|| panic!("{of} is not a derivative"))
                .1
                .clone();
            list.sort();
            list
        };
        let mut xvmu = vec![r("x"), r("v"), r("mu")];
        xvmu.sort();
        assert_eq!(deps("der(v)"), xvmu, "{v:?}");
        assert_eq!(deps("der(x)"), vec![r("v")], "{v:?}");
        let mut unknown = d
            .initial_unknowns
            .iter()
            .find(|(x, _)| *x == r("der(v)"))
            .map(|(_, l)| l.clone())
            .unwrap_or_default();
        unknown.sort();
        if v == Version::Fmi2 {
            assert_eq!(unknown, xvmu);
        }
    }
}
