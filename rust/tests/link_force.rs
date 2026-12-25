//! ChLinkForce and the ChLinkLimit force terms replayed against the Chrono C++ classes.
//! Tolerance: 1e-11 absolute. The terms are closed-form sums of a few products.
use chrono_rs::{
    links::{LinkForce, LinkLimit},
    loads::Modulation,
};

const TOL: f64 = 1e-11;

fn ramp(intercept: f64, slope: f64) -> Modulation {
    Modulation::Ramp { intercept, slope }
}
fn sine(amplitude: f64, frequency_hz: f64, phase: f64, shift: f64) -> Modulation {
    Modulation::Sine {
        amplitude,
        frequency_hz,
        phase,
        shift,
    }
}
fn step(start: f64, from: f64, end: f64, to: f64) -> Modulation {
    Modulation::SineStep {
        start,
        end,
        from,
        to,
    }
}

fn force(config: usize) -> LinkForce {
    let mut f = LinkForce::new();
    f.set_active(config != 3);
    assert!(f.set_actuator_force_torque(3.));
    assert!(f.set_spring_coefficient(10.));
    assert!(f.set_damping_coefficient(2.));
    if config == 1 {
        assert!(f.set_actuator_modulation(ramp(0.25, 0.5)));
        assert!(f.set_spring_modulation(ramp(1., 2.)));
        assert!(f.set_damper_modulation(sine(0.5, 0.75, 0.1, 1.5)));
    }
    if config == 2 {
        assert!(f.set_actuator_modulation(step(0.5, -1., 2., 2.)));
        assert!(f.set_spring_modulation(step(-1., 0.5, 1., 3.)));
        assert!(f.set_damper_modulation(Modulation::Constant(0.25)));
    }
    f
}

fn limit(setup: usize) -> LinkLimit {
    let mut l = LinkLimit::new();
    match setup {
        0 => l.set_active(true),
        1 => {
            assert!(l.set_max_cushion(0.5));
            assert!(l.set_min_cushion(0.25));
            assert!(l.set_spring_coefficient_max(800.));
            assert!(l.set_damping_coefficient_max(40.));
            assert!(l.set_spring_coefficient_min(1200.));
            assert!(l.set_damping_coefficient_min(60.));
            l.set_active(true);
        }
        2 => {
            l.set_penalty(true);
            assert!(l.set_max(2.));
            assert!(l.set_min(-2.));
            assert!(l.set_max_cushion(5.));
            assert!(l.set_min_cushion(1.5));
            assert!(l.set_spring_modulation_max(ramp(1., 0.5)));
            assert!(l.set_damper_modulation_min(sine(0.5, 1., 0., 1.)));
            assert!(l.set_spring_modulation_min(step(0., 0.5, 1., 2.)));
            l.set_active(true);
        }
        3 => {
            assert!(l.set_max_cushion(0.3));
            assert!(l.set_min_cushion(0.2));
            assert!(l.set_max(-3.));
            assert!(l.set_min(4.));
            assert!(l.set_max_cushion(0.3));
            assert!(l.set_min_cushion(0.2));
            l.set_active(true);
        }
        4 => {
            assert!(l.set_max_cushion(0.5));
            assert!(l.set_min_cushion(0.5));
            l.set_upper_constraint_active(false);
        }
        5 => {
            assert!(l.set_max_cushion(5e-8));
            assert!(l.set_min_cushion(5e-8));
            assert!(l.set_max(1.));
            assert!(l.set_min(-1.));
            l.set_active(true);
            l.set_lower_constraint_active(false);
        }
        6 => {
            assert!(l.set_max(1.2));
            assert!(l.set_max_cushion(0.3));
            assert!(l.set_polar_angle_modulation_max(sine(0.2, 0.5, 0.1, 1.)));
            assert!(l.set_spring_modulation_max(ramp(1., 0.5)));
            l.set_active(true);
        }
        7 => {
            assert!(l.set_max(1.5));
            assert!(l.set_max_cushion(1.4));
            assert!(l.set_polar_angle_modulation_max(sine(0.2, 0.5, 0.1, 0.5)));
            assert!(l.set_damping_coefficient_max(10.));
            l.set_active(true);
        }
        _ => unreachable!(),
    }
    l
}

thread_local!(static WORST: std::cell::Cell<f64> = const { std::cell::Cell::new(0.) });

fn close(label: &str, actual: f64, expected: f64) {
    WORST.set(WORST.get().max((actual - expected).abs()));
    assert!(
        (actual - expected).abs() <= TOL,
        "{label}: {actual} vs {expected}"
    );
}

#[test]
fn force_and_limit_terms_match_chrono() {
    let mut forces = 0;
    let mut limits = 0;
    for (n, line) in include_str!("link-force.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let at = |what: &str| format!("row {n} {what}");
        if row[0] == 0. {
            assert_eq!(row.len(), 9);
            let f = force(row[1] as usize);
            let (x, v, t) = (row[2], row[3], row[4]);
            close(
                &at("actuator"),
                f.current_actuator_force_torque(x, v, t).unwrap(),
                row[5],
            );
            close(
                &at("spring"),
                f.current_spring_coefficient(x, v, t).unwrap(),
                row[6],
            );
            close(
                &at("damper"),
                f.current_damping_coefficient(x, v, t).unwrap(),
                row[7],
            );
            close(&at("total"), f.force_torque(x, v, t).unwrap(), row[8]);
            forces += 1;
        } else {
            assert_eq!(row.len(), 18);
            let l = limit(row[1] as usize);
            let (x, v) = (row[2], row[3]);
            close(&at("min"), l.min(), row[4]);
            close(&at("max"), l.max(), row[5]);
            close(&at("min cushion"), l.min_cushion(), row[6]);
            close(&at("max cushion"), l.max_cushion(), row[7]);
            assert_eq!(
                [
                    l.is_active(),
                    l.is_penalty(),
                    l.lower_constraint_active(),
                    l.upper_constraint_active()
                ]
                .map(f64::from),
                [row[8], row[9], row[10], row[11]]
            );
            close(&at("violation"), l.violation(x).unwrap(), row[12]);
            close(&at("force"), l.force_torque(x, v).unwrap(), row[13]);
            close(&at("polar max 0"), l.polar_angle_max(0.).unwrap(), row[14]);
            close(
                &at("polar max 0.7"),
                l.polar_angle_max(0.7).unwrap(),
                row[15],
            );
            close(
                &at("polar force 0"),
                l.polar_force(x, v, 0.).unwrap(),
                row[16],
            );
            close(
                &at("polar force 0.7"),
                l.polar_force(x, v, 0.7).unwrap(),
                row[17],
            );
            limits += 1;
        }
    }
    assert_eq!(forces, 4 * 5 * 3 * 3);
    assert_eq!(limits, 8 * 3 * (65 + 4));
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("link-force native worst error {:e}", WORST.get());
    }
}

#[test]
fn cushions_push_back_and_stay_one_sided() {
    // Analytic: depth 0.25 into the upper cushion, K = 1000, R = 100.
    let mut l = LinkLimit::new();
    l.set_active(true);
    assert!(l.set_max_cushion(0.5));
    assert_eq!(l.force_torque(0.75, 0.), Some(-250.));
    assert_eq!(l.force_torque(0.75, 1.), Some(-350.));
    assert_eq!(l.force_torque(0.75, -10.), Some(0.));
    assert_eq!(l.force_torque(0.5, 0.), Some(0.));
    // The modulation is sampled at the depth divided by the cushion thickness.
    assert!(l.set_spring_modulation_max(ramp(0., 1.)));
    close(
        "sampled",
        l.force_torque(0.9, 0.).unwrap(),
        -0.4 * 1000. * 0.8,
    );
    // A hard stop leaves nothing to cushion beyond the bound.
    assert_eq!(l.force_torque(1.2, 0.), Some(0.));
    // Penalty mode lifts the bound; the normalised coordinate saturates at one.
    l.set_penalty(true);
    close("saturated", l.force_torque(1.2, 0.).unwrap(), -0.7 * 1000.);
}

#[test]
fn rejected_input_leaves_state_unchanged() {
    let mut f = force(1);
    let before = f;
    assert!(!f.set_spring_coefficient(f64::NAN));
    assert!(!f.set_damper_modulation(Modulation::Constant(f64::INFINITY)));
    assert!(!f.set_actuator_modulation(step(1., 0., 1., 1.)));
    assert_eq!(f, before);
    assert_eq!(f.force_torque(f64::NAN, 0., 0.), None);
    let mut l = limit(1);
    let before = l;
    assert!(!l.set_max(f64::NAN));
    assert!(!l.set_min_cushion(f64::INFINITY));
    assert!(!l.set_polar_angle_modulation_max(sine(1., f64::NAN, 0., 0.)));
    assert_eq!(l, before);
    assert_eq!(l.force_torque(0., f64::NAN), None);
    assert_eq!(l.violation(f64::INFINITY), None);
    assert_eq!(l.polar_force(0., 0., f64::NAN), None);
}

#[test]
fn getters_read_back_the_settings_of_each_configuration() {
    // ChLinkForce::GetActuatorForceTorque, GetSpringCoefficient, GetDampingCoefficient and the three modulation
    // getters return the stored members; IsActive the flag.
    let f = force(1);
    assert!(f.is_active());
    assert!(!force(3).is_active());
    assert_eq!(f.actuator_force_torque(), 3.);
    assert_eq!(f.spring_coefficient(), 10.);
    assert_eq!(f.damping_coefficient(), 2.);
    assert_eq!(f.actuator_modulation(), ramp(0.25, 0.5));
    assert_eq!(f.spring_modulation(), ramp(1., 2.));
    assert_eq!(f.damper_modulation(), sine(0.5, 0.75, 0.1, 1.5));
    // The defaults of a new term: constant one for every modulation.
    let fresh = LinkForce::new();
    assert_eq!(fresh.actuator_modulation(), Modulation::Constant(1.));
    assert_eq!(fresh.spring_modulation().pack(), [0., 1., 0., 0., 0.]);
    // ChLinkLimit coefficient and modulation getters, defaults K = 1000 and R = 100.
    let l = limit(1);
    assert_eq!(l.spring_coefficient_max(), 800.);
    assert_eq!(l.spring_coefficient_min(), 1200.);
    assert_eq!(l.damping_coefficient_max(), 40.);
    assert_eq!(l.damping_coefficient_min(), 60.);
    let l = limit(2);
    assert_eq!(l.spring_coefficient_max(), 1000.);
    assert_eq!(l.damping_coefficient_min(), 100.);
    assert_eq!(l.spring_modulation_max(), ramp(1., 0.5));
    assert_eq!(l.spring_modulation_min(), step(0., 0.5, 1., 2.));
    assert_eq!(l.damper_modulation_max(), Modulation::Constant(1.));
    assert_eq!(l.damper_modulation_min(), sine(0.5, 1., 0., 1.));
    assert_eq!(
        limit(6).polar_angle_modulation_max(),
        sine(0.2, 0.5, 0.1, 1.)
    );
    // Copies are values: a changed copy leaves the original as it was (ChLinkForce and ChLinkLimit copy constructors).
    let mut copy = f;
    assert!(copy.set_spring_coefficient(5.));
    assert_eq!(f.spring_coefficient(), 10.);
}

#[test]
fn the_flat_record_of_each_modulation_keeps_the_order_of_its_parameters() {
    // `Modulation::pack` is the record of the getters; `Modulation::unpack` reads it back.
    let sine = Modulation::Sine {
        amplitude: 1.,
        frequency_hz: 2.,
        phase: 3.,
        shift: 4.,
    };
    let step = Modulation::SineStep {
        start: 1.,
        end: 2.,
        from: 3.,
        to: 4.,
    };
    let ramp = Modulation::Ramp {
        intercept: 1.,
        slope: 2.,
    };
    for (law, record) in [
        (Modulation::Constant(1.), [0., 1., 0., 0., 0.]),
        (ramp, [1., 1., 2., 0., 0.]),
        (sine, [2., 1., 2., 3., 4.]),
        (step, [3., 1., 2., 3., 4.]),
    ] {
        assert_eq!(law.pack(), record);
        let [kind, a, b, c, d] = record;
        assert_eq!(Modulation::unpack(kind, [a, b, c, d]), Some(law));
    }
}
