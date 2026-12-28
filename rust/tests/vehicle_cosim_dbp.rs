//! ChVehicleCosimDBPRigImposedSlip and ChVehicleCosimDBPRigImposedAngVel against
//! vehicle-cosim-dbp.csv and vehicle-cosim-dbp-corrected.csv (src/tests/rust/vehicle-cosim-dbp.sh): imposed speeds and
//! slip for every actuation, sign of speed and slip, zero radius and both
//! ramping intervals (S rows); motor functions and their compiled Clone (F rows);
//! actuation names (A rows); and 1000 steps of the imposed-angular-speed rig on
//! a free chassis with its drawbar-pull and slip filters (G rows).
use chrono_rs::vehicle_cosim::*;

// Closed-form values and running means of at most 100 terms.
const TOL: f64 = 1e-11;

fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= TOL
}

fn num(s: &str) -> f64 {
    match s {
        "nan" | "-nan" => f64::NAN,
        _ => s.parse().unwrap(),
    }
}

const LEGACY: &str = include_str!("vehicle-cosim-dbp.csv");
const CORRECTED: &str = include_str!("vehicle-cosim-dbp-corrected.csv");

fn rows(csv: &str, kind: &str) -> Vec<Vec<String>> {
    csv.lines()
        .filter(|l| l.starts_with(kind))
        .map(|l| l.split(',').skip(1).map(String::from).collect())
        .collect()
}

fn actuation(code: &str) -> ImposedSlipActuation {
    match code {
        "0" => ImposedSlipActuation::SetLinVel,
        "1" => ImposedSlipActuation::SetAngVel,
        _ => ImposedSlipActuation::Unknown,
    }
}

fn check_function(id: &str, rig: &DbpRig) -> usize {
    let f = rig.motor_function();
    let csv = if rig.compiled_quirks {
        LEGACY
    } else {
        CORRECTED
    };
    let mut n = 0;
    for r in rows(csv, "F,").into_iter().filter(|r| r[0] == id) {
        let t = num(&r[1]);
        let c = if rig.compiled_quirks {
            f.clone_compiled()
        } else {
            f
        };
        let got = [f.value(t), f.derivative(t), c.value(t), c.derivative(t)];
        for (g, w) in got.iter().zip(&r[2..6]) {
            assert!(same(*g, num(w)), "function {id} t {t}: {g} vs {w}");
        }
        n += 1;
    }
    n
}

#[test]
fn imposed_slip_speeds_slip_and_functions() {
    for (csv, legacy, count) in [(LEGACY, true, 54), (CORRECTED, false, 32)] {
        let mut checked = 0;
        for r in rows(csv, "S,") {
            let id: usize = r[0].parse().unwrap();
            let (base, slip, radius) = (num(&r[2]), num(&r[3]), num(&r[4]));
            let act = actuation(&r[1]);
            let kind = DbpRigKind::ImposedSlip {
                actuation: act,
                base_vel: base,
                slip,
            };
            let mut rig = DbpRig::new(kind).unwrap();
            if id % 2 == 1 {
                assert!(rig.set_ramping_intervals(0.1, 0.3));
            }
            let singular = radius <= 0. || act == ImposedSlipActuation::SetLinVel && slip == 1.;
            if singular {
                // Documented default: refused, rig unchanged.
                assert!(rig.initialize(radius, 1e-3).is_err());
                assert_eq!(rig.ang_vel(), 0.);
            }
            rig.compiled_quirks = legacy;
            rig.initialize(radius, 1e-3).unwrap();
            let lin = rig.initial_carrier_speed();
            let got = [rig.ang_vel(), lin, rig.slip(lin), rig.time_delay()];
            for (g, w) in got.iter().zip(&r[5..9]) {
                assert!(same(*g, num(w)), "rig {id}: {got:?} vs {:?}", &r[5..9]);
            }
            assert_eq!(
                rig.linear_motor_function().unwrap().max_value.to_bits(),
                lin.to_bits()
            );
            assert_eq!(check_function(&r[0], &rig), 21);
            checked += 1;
        }
        assert_eq!(checked, count);
        for r in rows(csv, "A,") {
            let a = ImposedSlipActuation::from_name(&r[0]);
            assert_eq!(r[1], (a as i32).to_string());
            assert_eq!(a.as_str(), r[2]);
        }
    }
}

#[test]
fn imposed_ang_vel_filters_and_force_ramp() {
    for (csv, legacy, runs) in [(LEGACY, true, 2), (CORRECTED, false, 3)] {
        for (k, id) in ["100", "101", "102"].into_iter().take(runs).enumerate() {
            let mut rig = DbpRig::new(DbpRigKind::ImposedAngVel {
                ang_vel: 3.0,
                force_rate: 40.0,
            })
            .unwrap();
            rig.compiled_quirks = legacy;
            if k == 1 {
                assert!(rig.set_ramping_intervals(0.05, 0.1));
            } else if k == 2 {
                assert!(rig.set_ramping_intervals(0.3, 0.6));
            }
            rig.initialize(0.5, 1e-3).unwrap();
            assert!(rig.linear_motor_function().is_none());
            assert_eq!(check_function(id, &rig), 21);
            let g: Vec<_> = rows(csv, "G,").into_iter().filter(|r| r[0] == id).collect();
            assert_eq!(g.len(), 1000);
            let mut worst = 0.0_f64;
            for r in &g {
                let [time, lin, ang, slip, fslip, dbp, fdbp] =
                    [2, 3, 4, 5, 6, 7, 8].map(|i| num(&r[i]));
                let raw = rig.raw_dbp(0., time);
                assert!(same(raw, dbp), "{id} t {time}: dbp {raw} vs {dbp}");
                assert!(rig.advance(lin, raw));
                assert_eq!(rig.ang_vel(), ang);
                for (got, want) in [
                    (rig.slip(lin), slip),
                    (rig.filtered_slip(), fslip),
                    (rig.filtered_dbp(), fdbp),
                ] {
                    assert!(same(got, want), "{id} t {time}: {got} vs {want}");
                    worst = worst.max((got - want).abs());
                }
            }
            assert!(worst <= TOL);
        }
    }
    // As documented, the force grows once the speed ramp is over.
    let mut rig = DbpRig::new(DbpRigKind::ImposedAngVel {
        ang_vel: 3.0,
        force_rate: 40.0,
    })
    .unwrap();
    assert!(rig.set_ramping_intervals(0.05, 0.1));
    rig.initialize(0.5, 1e-3).unwrap();
    assert_eq!(rig.raw_dbp(0., 0.15), 0.);
    assert!((rig.raw_dbp(0., 0.25) - 4.).abs() < 1e-12);
    rig.compiled_quirks = true;
    assert_eq!(rig.raw_dbp(0., 0.25), 0.);
}

#[test]
fn rejected_settings_leave_the_rig_unchanged() {
    for ramp in [0.5, 2.] {
        let mut rig = DbpRig::new(DbpRigKind::ImposedAngVel {
            ang_vel: f64::MAX,
            force_rate: 40.,
        })
        .unwrap();
        assert!(rig.set_ramping_intervals(0., ramp));
        let initial = rig.ang_vel();
        assert!(rig.initialize(0.5, 1e-3).is_err());
        assert_eq!(rig.ang_vel(), initial);
        assert!(!rig.advance(0., 0.));
        assert!(rig.set_ramping_intervals(0., 0.));
        rig.initialize(0.5, 1e-3).unwrap();
        assert_eq!(rig.ang_vel(), f64::MAX);
    }
    let slip = |base, slip| DbpRigKind::ImposedSlip {
        actuation: ImposedSlipActuation::SetAngVel,
        base_vel: base,
        slip,
    };
    assert!(DbpRig::new(slip(f64::NAN, 0.)).is_none());
    assert!(DbpRig::new(slip(1., f64::INFINITY)).is_none());
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (ang_vel, force_rate) in [(invalid, 40.), (-3., invalid)] {
            let kind = DbpRigKind::ImposedAngVel {
                ang_vel,
                force_rate,
            };
            assert!(DbpRig::new(kind).is_none());
        }
    }
    let mut rig = DbpRig::new(slip(2., 0.25)).unwrap();
    assert!(!rig.advance(1., 1.));
    assert!(!rig.set_ramping_intervals(-0.1, 0.5));
    assert!(!rig.set_ramping_intervals(0.1, f64::INFINITY));
    assert_eq!(rig.time_delay(), 0.7);
    // A window below half a step is a modulo by zero in ChRunningAverage.
    rig.dbp_filter_window = 4e-4;
    assert!(rig.initialize(0.5, 1e-3).is_err());
    rig.dbp_filter_window = 6e-4;
    assert!(rig.initialize(0.5, 0.).is_err());
    assert!(rig.initialize(f64::NAN, 1e-3).is_err());
    // A window of 10^7 steps would hold 80 MB of samples per filter: refused.
    rig.slip_filter_window = 1e4;
    assert!(rig.initialize(0.5, 1e-3).is_err());
    rig.slip_filter_window = 0.1;
    assert_eq!(rig.ang_vel(), 0.);
    rig.initialize(0.5, 1e-3).unwrap();
    assert_eq!(rig.ang_vel(), 2.);
    // One-sample DBP window: the filtered value is the last sample.
    assert!(rig.advance(0.5, 7.));
    assert!(rig.advance(0.5, -3.));
    assert_eq!(rig.filtered_dbp(), -3.);
    assert_eq!(rig.slip(0.75), 0.25);
    assert_eq!(rig.last_inputs(), (0.5, -3.));
    // A new initialization empties the filters.
    rig.initialize(0.5, 1e-3).unwrap();
    assert_eq!((rig.filtered_dbp(), rig.filtered_slip()), (0., 0.));
    // GetSlip is zero for a wheel speed of at most 1e-4 rad/s.
    for (speed, want) in [(2e-4, 1.), (1e-4, 0.)] {
        let mut slow = DbpRig::new(slip(speed, 0.)).unwrap();
        slow.initialize(0.5, 1e-3).unwrap();
        assert_eq!(slow.slip(0.), want);
    }
}

#[test]
fn imposed_slip_boundaries_and_retry() {
    use ImposedSlipActuation::{SetAngVel, SetLinVel};
    let make = |actuation, base_vel, slip| {
        DbpRig::new(DbpRigKind::ImposedSlip {
            actuation,
            base_vel,
            slip,
        })
        .unwrap()
    };
    for act in [SetLinVel, SetAngVel] {
        let mut rig = make(act, -2., -0.2);
        for radius in [-1., 0., f64::INFINITY, f64::NAN] {
            assert!(rig.initialize(radius, 1e-3).is_err());
            assert_eq!(rig.ang_vel(), 0.);
        }
        rig.initialize(0.5, 1e-3).unwrap();
        let speed = rig.ang_vel();
        assert!(speed.is_finite());
        assert!(rig.initialize(0., 1e-3).is_err());
        assert_eq!(rig.ang_vel(), speed);
        assert!(make(act, f64::MAX, 0.25).initialize(0.5, 1e-3).is_err());
    }
    for base in [0., 2.] {
        assert!(make(SetLinVel, base, 1.).initialize(0.5, 1e-3).is_err());
        let mut rig = make(SetAngVel, base, 1.);
        rig.initialize(0.5, 1e-3).unwrap();
        assert_eq!(rig.initial_carrier_speed(), 0.);
        assert_eq!(rig.slip(0.), if base == 0. { 0. } else { 1. });
    }
    assert_eq!(rig_slip(1., 2., 0.), 0.);
}

#[test]
fn ramp_functions_at_their_limits() {
    let f = RampToConstant::new(2., 0.2, 0.);
    assert_eq!(
        (f.value(0.2), f.value(0.2000001), f.derivative(0.2)),
        (0., 2., 0.)
    );
    let r = RampFunction {
        rate: -3.,
        delay: 1.,
    };
    assert_eq!(
        (
            r.value(1.),
            r.value(2.),
            r.derivative(1.),
            r.derivative(1.5)
        ),
        (0., -3., 0., -3.)
    );
    assert_eq!(
        ImposedSlipActuation::from_name("UNKNOWN"),
        ImposedSlipActuation::Unknown
    );
}
