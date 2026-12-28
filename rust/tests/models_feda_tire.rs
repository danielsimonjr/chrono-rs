//! FEDA_Pac02Tire against the corrected class and the archived 47d2a9b0d1 build.
//! models-feda-tire-corrected.csv uses all four files and adds twelve rows
//! from equivalent TIR and JSON definitions with pressure and camber terms.
//! Generator:
//! src/tests/rust/models-feda-tire.sh, rig columns in
//! src/tests/rust/tire-handling-rig.h.
//!
//! models-feda-tire-pressure.csv: the TIR file that the class loads at each
//! pressure, at the three thresholds and the next double on each side; -1
//! where the compiled class throws (the 70 psi file, whose
//! `[DEFLECTION_LOAD_CURVE]` ends with a blank line that
//! ChPac02Tire.cpp:1451-1478 passes to std::stod). The port as compiled
//! refuses the same file; the documented port skips the blank line.
//!
//! models-feda-tire.csv: the sweep of the class with the 40, 60 and 95 psi
//! files (variants 0 to 2). The friction ellipsis of ChPac02Tire.cpp:256-269
//! divides 0 by 0 at zero combined slip: the C++ forces are NaN in 16 rows of
//! each variant (finite flag 0, steps 7 to 21 and 61), while the class still
//! integrates its bristles there. The documented port leaves the force
//! unreduced in these rows and steps through them; with `compiled_quirks` it
//! refuses the NaN wrench and the step, so its bristles stand still. The
//! documented port drops none of the camber of the contact, which the
//! compiled `ChPac02Tire::Synchronize` drops (rust/src/wheel/pac02.rs, item 1).
//! So every column is compared with the documented port, which matches the
//! rows after the NaN rows too, except the force and moment of the rows with
//! camber (from step 108), which are compared with the port as compiled: the
//! camber changes the force law only, and the refused steps the bristles only.
//! Each choice is shown to fail where the other one is taken.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1,
//! |value|), and for a force or a moment also relative to the vertical load,
//! as models_tires.rs.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    vehicle_models::{self, feda},
    wheel::{Pac02Tire, Side, WheelSpec},
};

const TOLERANCE: f64 = 1e-12;
/// Inflation pressures of the sweep variants [Pa]: 0 (40 psi file), the 60
/// psi of the FEDA wrapper and 100 psi (95 psi file).
const PRESSURES: [f64; 3] = [0., feda::WRAPPER_TIRE_PRESSURE, 100. * 6894.76];
/// The first row with camber, from which the compiled port is compared.
const CAMBERED: f64 = 108.;
const LOAD: usize = 14;

fn tire(pressure: f64, compiled_quirks: bool) -> Option<Pac02Tire> {
    let tir = |file: &str| vehicle_models::tir(file).map(str::to_owned);
    Pac02Tire::from_json_with(&feda::pac02_json(pressure)?, compiled_quirks, tir)
}

fn mount(pressure: f64, compiled_quirks: bool) -> System {
    mount_tire(tire(pressure, compiled_quirks).unwrap())
}

fn mount_tire(tire: Pac02Tire) -> System {
    mount_with_gravity(tire, -9.81)
}

fn mount_with_gravity(tire: Pac02Tire, gravity: f64) -> System {
    let rim = WheelSpec {
        mass: 1.,
        inertia: Vec3::new(1., 1., 1.),
        radius: 0.,
        width: 0.,
    };
    let mut world = System::new(Vec3::new(0., 0., gravity));
    let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
    world
        .add_handling_wheel(id, rim, 0., tire, Side::Left)
        .unwrap();
    world
}

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

// The columns 11 to 25 of the rig for one row, or None where the port refuses
// the wrench (and the step).
fn row_values(world: &mut System, row: &[f64]) -> Option<Vec<f64>> {
    let [dt, height, camber, vx, vy, vz, spin, mu] = [2, 3, 4, 5, 6, 7, 8, 9].map(|i| row[i]);
    let body = world.body_mut(0).unwrap();
    body.position = Vec3::Z * height;
    body.orientation = Quat::from_axis_angle(Vec3::X, camber);
    body.velocity = Vec3::new(vx, vy, vz);
    body.angular_velocity = body.orientation.rotate(spin * Vec3::Y);
    assert!(world.set_wheel_road(0, Vec3::ZERO, Vec3::Z, mu));
    let state = world.wheel_state(0);
    let k = world.handling_kinematics(0);
    let stepped = world.step(dt).is_ok();
    assert_eq!(stepped, state.is_some());
    let (state, k) = (state?, k.unwrap());
    let b = world.handling_bristles(0).unwrap();
    let loaded = state.force.z > 0.;
    let mut v = vec![
        if loaded { state.depth } else { 0. },
        state.force.x,
        state.force.y,
        state.force.z,
        state.moment.x,
        state.moment.y,
        state.moment.z,
        b[0],
        b[1],
        k.effective_radius,
    ];
    if loaded {
        v.extend([
            k.longitudinal_slip,
            k.slip_angle,
            k.camber,
            k.internal_slip,
            k.internal_angle,
        ]);
    } else {
        v.extend([0.; 5]);
    }
    Some(v)
}

// The largest error of a row, relative as declared.
fn error(actual: &[f64], row: &[f64]) -> f64 {
    actual
        .iter()
        .enumerate()
        .map(|(i, a)| {
            let e = row[11 + i];
            let load = if (12..18).contains(&(11 + i)) {
                row[LOAD]
            } else {
                0.
            };
            (a - e).abs() / e.abs().max(load).max(1.)
        })
        .fold(0., f64::max)
}

#[test]
fn feda_pac02_sweep_matches_historical_cpp() {
    let rows = table(include_str!("models-feda-tire.csv"));
    assert_eq!(rows.len(), 3 * 173);
    let mut worst = 0_f64;
    for (variant, &pressure) in PRESSURES.iter().enumerate() {
        let mut documented = mount(pressure, false);
        let mut compiled = mount(pressure, true);
        let (mut nan_rows, mut other_mode_gaps) = (0, [0; 2]);
        for row in rows.iter().filter(|r| r[0] == variant as f64) {
            assert_eq!(row.len(), 26);
            let d = row_values(&mut documented, row);
            let c = row_values(&mut compiled, row);
            if row[10] == 0. {
                // C++ NaN: the documented force is finite, the compiled port refuses it.
                nan_rows += 1;
                let d = d.unwrap();
                assert!(d.iter().all(|x| x.is_finite()), "step {}", row[1]);
                assert!(c.is_none(), "step {}", row[1]);
                continue;
            }
            // The documented port for every column, but the wrench of a cambered row from the port as compiled.
            let (d, c) = (d.unwrap(), c.unwrap());
            let mut used = d.clone();
            if row[1] >= CAMBERED {
                used[1..7].copy_from_slice(&c[1..7]);
            }
            let err = error(&used, row);
            worst = worst.max(err);
            assert!(
                err < TOLERANCE,
                "variant {variant} step {}: {err:e}",
                row[1]
            );
            // Rows where the other choice fails: the documented wrench with camber, the compiled bristles
            // after the NaN rows.
            if row[1] >= CAMBERED && error(&d, row) > TOLERANCE {
                other_mode_gaps[1] += 1;
            }
            if error(&c, row) > TOLERANCE {
                other_mode_gaps[0] += 1;
            }
        }
        assert_eq!(nan_rows, 16);
        // The compiled port differs from C++ after the NaN rows, the documented wrench in the cambered rows.
        assert!(
            other_mode_gaps[0] > 30 && other_mode_gaps[1] >= 14,
            "{other_mode_gaps:?}"
        );
    }
    eprintln!("{} rows, largest relative error {worst:e}", rows.len());
}

#[test]
fn feda_pac02_files_follow_the_pressure() {
    let rows = table(include_str!("models-feda-tire-pressure.csv"));
    assert_eq!(rows.len(), 16);
    let mut throws = 0;
    for row in &rows {
        let (pressure, index) = (row[0], row[1]);
        if index < 0. {
            // The compiled class throws in Initialize: the port as compiled refuses the 70 psi file, the
            // documented port skips its blank line.
            throws += 1;
            assert_eq!(feda::pac02_file(pressure), Some(2), "{pressure}");
            assert!(tire(pressure, true).is_none(), "{pressure}");
            let t = tire(pressure, false).unwrap();
            assert_eq!((t.mass, t.inertia), (55.4, Vec3::new(6.39, 11.31, 6.39)));
        } else {
            assert_eq!(
                feda::pac02_file(pressure),
                Some(index as usize),
                "{pressure}"
            );
            let t = tire(pressure, true).unwrap();
            assert_eq!((t.mass, t.inertia), (55.4, Vec3::new(6.39, 11.31, 6.39)));
        }
    }
    assert_eq!(throws, 4);
    assert!(feda::pac02_json(f64::NAN).is_none() && feda::pac02_file(f64::NEG_INFINITY).is_none());
    // The description of the table is that of the constructor default, 0 Pa.
    assert_eq!(
        feda::pac02_json(0.).unwrap(),
        vehicle_models::json("FEDA_Pac02Tire").unwrap()
    );
}

/// ChPac02Tire::LoadVerticalTable (ChPac02Tire.cpp:1451-1478) skips comment
/// lines and passes every other line of `[DEFLECTION_LOAD_CURVE]` to
/// `std::stod`, which throws on the blank last line of the 70 psi file. The
/// documented port skips a blank line: the tire equals the one read from the
/// same file without that line, whose load curve has three data rows.
/// With `compiled_quirks` the port refuses the file, as the class throws.
#[test]
fn blank_line_of_the_load_curve_is_skipped_unless_compiled() {
    let file = feda::PAC02_TIR[2];
    let text = vehicle_models::tir(file).unwrap();
    let blank = "0.044635983\t30091.32229\r\n\r\n";
    assert_eq!(text.matches(blank).count(), 1);
    let without = text.replace(blank, "0.044635983\t30091.32229\r\n");
    let read = |text: &str, compiled_quirks: bool| {
        Pac02Tire::from_json_with(
            &feda::pac02_json(0.).unwrap(),
            compiled_quirks,
            |_: &str| Some(text.to_owned()),
        )
    };
    let documented = read(text, false).unwrap();
    assert_eq!(Some(documented), read(&without, false));
    assert!(read(text, true).is_none());
    assert!(read(&without, true).is_some());
}

const PROBE: &str = include_str!("pac02-pressure.tir");
const DIRECT: &str = include_str!("pac02-pressure.json");

fn probe(text: &str, historical: bool) -> Option<Pac02Tire> {
    Pac02Tire::from_tir(text, 10., Vec3::new(1., 1., 1.), 0.8, historical)
}

#[test]
fn current_cpp_sweeps_use_all_four_files_and_the_pressure_probe() {
    let rows = table(include_str!("models-feda-tire-corrected.csv"));
    let mut worst = 0_f64;
    assert_eq!(rows.len(), 704);
    let mut replay = |variant, case| {
        let mut world = mount_tire(case);
        let selection = rows.iter().filter(|r| r[0] == variant as f64);
        let mut n = 0;
        for row in selection {
            assert_eq!((row.len(), row[1], row[10]), (26, n as f64, 1.));
            let actual = row_values(&mut world, row).unwrap();
            assert!(actual.iter().all(|x| x.is_finite()));
            let err = error(&actual, row);
            assert!(err < TOLERANCE, "variant {variant}, step {n}: {err:e}");
            worst = worst.max(err);
            n += 1;
        }
        assert_eq!(n, if variant == 4 { 12 } else { 173 });
    };
    for (variant, pressure) in PRESSURES.into_iter().chain([70. * 6894.76]).enumerate() {
        replay(variant, tire(pressure, false).unwrap());
    }
    replay(4, probe(PROBE, false).unwrap());
    replay(4, Pac02Tire::from_json(DIRECT).unwrap());
    eprintln!(
        "{} corrected rows, largest relative error {worst:e}",
        rows.len()
    );
}

#[test]
fn pressure_fields_and_camber_coefficient_are_retained_only_when_present() {
    let t = probe(PROBE, false).unwrap();
    assert_eq!((t.pressure, t.nominal_pressure), (300000., 200000.));
    let direct = Pac02Tire::from_json(DIRECT).unwrap();
    assert_eq!(t.coefficients, direct.coefficients);
    let pair = "IP = 300\nIP_NOM = 200";
    let reversed = PROBE.replace(pair, "IP_NOM = 200\nIP = 300");
    assert_eq!(t, probe(&reversed, false).unwrap());
    let annotated = PROBE.replace(pair, "IP = 300$current\nIP_NOM = 200$reference");
    assert_eq!(t, probe(&annotated, false).unwrap());
    let historical = probe(&annotated, true).unwrap();
    assert_eq!(
        (historical.pressure, historical.nominal_pressure),
        (30000., 20000.)
    );
    let p = &t.coefficients;
    assert_eq!([p.PDX1, p.PDX2, p.PDX3, p.PEX1], [1., -0.05, 25., 0.1]);
    assert_eq!([p.PPX3, p.PPY4, p.QSY1, p.QPFZ1], [0.3, 0.8, 0.01, 0.5]);
    for keys in ["", "IP = 300", "IP_NOM = 200"] {
        let c = probe(&PROBE.replace(pair, keys), false)
            .unwrap()
            .coefficients;
        assert_eq!(
            [
                c.PPX1, c.PPX2, c.PPX3, c.PPX4, c.PPY1, c.PPY2, c.PPY3, c.PPY4, c.QSY1, c.QSY2,
                c.QSY8, c.QPFZ1
            ],
            [0.; 12]
        );
    }
    for field in ["", "PDX3 = 0"] {
        assert_eq!(
            probe(&PROBE.replace("PDX3 = 25", field), false)
                .unwrap()
                .coefficients
                .PDX3,
            0.
        );
    }
    let old = probe(PROBE, true).unwrap().coefficients;
    assert_eq!([old.PDX3, old.QPFZ1, old.QSY1], [0.; 3]);
    for value in ["0", "-1"] {
        assert!(probe(&PROBE.replace("IP = 300", &format!("IP = {value}")), false).is_none());
        let direct = DIRECT.replace(
            r#""Inflation Pressure": 300000"#,
            &format!(r#""Inflation Pressure": {value}"#),
        );
        assert!(Pac02Tire::from_json(&direct).is_none());
    }
    for invalid in [
        PROBE.replace("IP_NOM = 200", "IP_NOM = 0"),
        PROBE.replace("LIP = 1.25", "LIP = 0"),
    ] {
        assert!(probe(&invalid, false).is_none());
    }
}

#[test]
fn both_curve_readers_skip_blank_lines_and_reject_malformed_pairs() {
    let curve = "{pen fz}\n0 0\n0.025 5000\n0.05 10000";
    let data = format!("{PROBE}[BOTTOMING_CURVE]\n{curve}\n[DEFLECTION_LOAD_CURVE]\n{curve}");
    let spaced = data.replace("0.025 5000\n", "0.025 5000$load\n \t\r\n");
    let t = probe(&data, false).unwrap();
    assert_eq!(t.bottoming.len(), 3);
    assert_eq!(t, probe(&spaced, false).unwrap());
    for section in ["BOTTOMING_CURVE", "DEFLECTION_LOAD_CURVE"] {
        let malformed = format!("{PROBE}[{section}]\n0 0\n1 2 garbage\n");
        assert!(probe(&malformed, false).is_none());
    }
}

#[test]
fn zero_gravity_suppresses_only_the_speed_terms() {
    let mut normal = mount(0., false);
    let mut zero = mount_with_gravity(tire(0., false).unwrap(), 0.);
    for vx in [0., 4.] {
        let row = [0., 0., 0.001, 0.4737, 0., vx, 0., 0., 0., 0.8];
        let values = row_values(&mut zero, &row).unwrap();
        assert!(values[3] > 0. && values.iter().all(|x| x.is_finite()));
        assert_eq!(values, row_values(&mut normal, &row).unwrap());
    }
    let mut t = probe(PROBE, false).unwrap();
    t.coefficients.QSY3 = 0.02;
    t.coefficients.QSY4 = 0.003;
    let mut world = mount_with_gravity(t, 0.);
    let rows = table(include_str!("models-feda-tire-corrected.csv"));
    let control = &rows[692];
    assert_eq!(control[0], 4.);
    assert!(error(&row_values(&mut world, control).unwrap(), control) < TOLERANCE);
}

#[test]
fn combined_slip_approaches_zero_at_a_vanishing_peak() {
    let row = [0., 0., 0.001, 0.475, 0., 4., 0.6, 0., 10., 0.8];
    for peak in [0., 1e-12] {
        for lateral in [true, false] {
            let mut tire = probe(PROBE, false).unwrap();
            if lateral {
                tire.coefficients.PDY1 = peak;
            } else {
                tire.coefficients.PDX1 = peak;
                tire.coefficients.PDX2 = 0.;
            }
            let index = if lateral { 1 } else { 2 };
            let combined = row_values(&mut mount_tire(tire.clone()), &row).unwrap();
            tire.use_mode = 3;
            let raw = row_values(&mut mount_tire(tire), &row).unwrap();
            assert!(raw[index].abs() > 1.);
            assert!(combined[index].abs() < 1e-6);
        }
    }
}

#[test]
fn both_readers_apply_the_cpp_rolling_resistance_fallback() {
    for (value, expected) in [("0", 0.01), ("-0.05", 0.01), ("0.03", 0.03)] {
        let tir = PROBE.replace("QSY1 = 0.01", &format!("QSY1 = {value}"));
        let direct = DIRECT.replace(r#""QSY1": 0.01"#, &format!(r#""QSY1": {value}"#));
        assert_eq!(probe(&tir, false).unwrap().coefficients.QSY1, expected);
        assert_eq!(
            Pac02Tire::from_json(&direct).unwrap().coefficients.QSY1,
            expected
        );
    }
}

#[test]
fn combined_slip_with_zero_stiffness_and_offsets() {
    let mut t = probe(PROBE, false).unwrap();
    t.coefficients.PKX1 = 0.;
    t.coefficients.PKY1 = 0.;
    t.coefficients.PVX1 = 0.125;
    t.coefficients.PVY1 = 0.125;
    // Effective radius 0.46875 m gives exact zero longitudinal slip at 8 rad/s.
    for (spin, vy) in [(8., 0.), (8., 0.6), (8., -0.6), (6., 0.), (10., 0.)] {
        let row = [0., 0., 0.001, 0.40625, 0., 3.75, vy, 0., spin, 0.8];
        let values = row_values(&mut mount_tire(t.clone()), &row).unwrap();
        let offset = values[3] * 0.125;
        assert!(offset > 1.);
        assert_eq!(values[1], if vy == 0. { offset } else { 0. });
        assert_eq!(values[2], if spin == 8. { -offset } else { 0. });
    }
}
