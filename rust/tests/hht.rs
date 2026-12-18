//! Hilber–Hughes–Taylor integration of a damped, coupled linear system.
use chrono_rs::{linear::LinearError, newmark::Newmark};

const K: [f64; 4] = [14., -4., -4., 8.];
const M: [f64; 4] = [2., 0.5, 0.5, 1.5];
const DT: f64 = 0.125;
const X0: [f64; 2] = [0.3, -0.2];
const V0: [f64; 2] = [-1., 0.4];
const F0: [f64; 2] = [3., -1.];
const LOADS: [[f64; 2]; 4] = [[-7., 5.], [0., 0.], [4., 2.], [-1., 9.]];

fn hht(alpha: f64) -> Result<Newmark, LinearError> {
    Newmark::with_hht(K.to_vec(), M.to_vec(), 0.4, 0.1, DT, alpha)
}

fn near(value: f64, expected: f64) {
    assert!((value - expected).abs() < 1e-12, "{value} vs {expected}");
}

fn same_state(a: &Newmark, b: &Newmark) {
    assert_eq!(a.time(), b.time());
    assert_eq!(a.displacement(), b.displacement());
    assert_eq!(a.velocity(), b.velocity());
    assert_eq!(a.acceleration(), b.acceleration());
}

// Compute net non-inertial forces directly. Physical damping is
// C = 0.4 M + 0.1 K = [[2.2, -0.2], [-0.2, 1.4]].
fn net(s: &Newmark, f: [f64; 2]) -> [f64; 2] {
    let x = s.displacement();
    let v = s.velocity();
    [
        f[0] - 14. * x[0] + 4. * x[1] - 2.2 * v[0] + 0.2 * v[1],
        f[1] + 4. * x[0] - 8. * x[1] + 0.2 * v[0] - 1.4 * v[1],
    ]
}

fn inertia(s: &Newmark) -> [f64; 2] {
    let a = s.acceleration();
    [2. * a[0] + 0.5 * a[1], 0.5 * a[0] + 1.5 * a[1]]
}

#[test]
fn coupled_steps_satisfy_weighted_equilibrium_and_newmark_kinematics() {
    for alpha in [-0.2, -1. / 3.] {
        let mut s = hht(alpha).unwrap();
        s.initialize(&X0, &V0, &F0).unwrap();
        let gamma = 0.5 - alpha;
        let beta = (1. - alpha).powi(2) / 4.;
        let mut previous = net(&s, F0);
        for (ma, r) in inertia(&s).into_iter().zip(previous) {
            near(ma, r);
        }
        for load in LOADS {
            let old = s.clone();
            s.step(&load).unwrap();
            let current = net(&s, load);
            let ma = inertia(&s);
            near(s.time(), old.time() + DT);
            for i in 0..2 {
                // Only the net force is weighted. The inertial term uses a_(n+1).
                near(ma[i], (1. + alpha) * current[i] - alpha * previous[i]);
                let da = s.acceleration()[i] - old.acceleration()[i];
                near(
                    s.velocity()[i] - old.velocity()[i],
                    DT * (old.acceleration()[i] + gamma * da),
                );
                near(
                    s.displacement()[i] - old.displacement()[i],
                    DT * old.velocity()[i] + DT * DT * (0.5 * old.acceleration()[i] + beta * da),
                );
            }
            previous = current;
        }
    }
}

#[test]
fn zero_algorithmic_damping_exactly_matches_average_acceleration() {
    let mut standard = Newmark::new(K.to_vec(), M.to_vec(), 0.4, 0.1, DT).unwrap();
    let mut zero = hht(0.).unwrap();
    standard.initialize(&X0, &V0, &F0).unwrap();
    zero.initialize(&X0, &V0, &F0).unwrap();
    same_state(&standard, &zero);
    for load in LOADS.iter().cycle().take(100) {
        standard.step(load).unwrap();
        zero.step(load).unwrap();
        same_state(&standard, &zero);
    }
}

#[test]
fn rejected_steps_and_resets_preserve_load_history_for_retry() {
    // Small effective mass makes a finite, extreme load overflow during
    // the solve, after both predictor and force staging have taken place.
    let mut s = Newmark::with_hht(vec![8.], vec![0.1], 0.4, 0.1, DT, -0.25).unwrap();
    s.initialize(&[0.2], &[-0.3], &[2.]).unwrap();
    s.step(&[5.]).unwrap();
    let mut reference = s.clone();
    assert_eq!(s.step(&[]), Err(LinearError::InvalidInput));
    assert_eq!(s.step(&[f64::NAN]), Err(LinearError::InvalidInput));
    assert_eq!(s.step(&[f64::MAX]), Err(LinearError::NumericalBreakdown));
    same_state(&s, &reference);
    s.step(&[-3.]).unwrap();
    reference.step(&[-3.]).unwrap();
    same_state(&s, &reference);
    assert_eq!(
        s.initialize(&[f64::MAX], &[1.], &[77.]),
        Err(LinearError::NumericalBreakdown)
    );
    same_state(&s, &reference);
    s.step(&[4.]).unwrap();
    reference.step(&[4.]).unwrap();
    same_state(&s, &reference);
}

#[test]
fn reinitialization_replaces_the_old_force_and_resets_time() {
    let mut reused = hht(-0.2).unwrap();
    reused.step(&[20., -40.]).unwrap();
    let mut fresh = hht(-0.2).unwrap();
    for system in [&mut fresh, &mut reused] {
        system.initialize(&X0, &V0, &F0).unwrap();
        assert_eq!(system.time(), 0.);
        system.step(&LOADS[0]).unwrap();
    }
    same_state(&fresh, &reused);
}

#[test]
fn accepts_closed_stability_interval_only() {
    for alpha in [-1. / 3., -0.25, 0.] {
        assert!(hht(alpha).is_ok());
    }
    for alpha in [
        -1. / 3. - f64::EPSILON,
        f64::EPSILON,
        f64::NAN,
        f64::NEG_INFINITY,
        f64::INFINITY,
    ] {
        assert!(matches!(hht(alpha), Err(LinearError::InvalidInput)));
    }
}
