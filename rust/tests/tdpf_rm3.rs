use chrono_rs::tdpf::rm3::{Rm3, Rm3Config, Rm3Step};
use std::f64::consts::PI;

const TOP: f64 = 4. * PI * 8. * 100. / 3.;
const DAMPED: Rm3Config = Rm3Config {
    amplitude: 0.75,
    period: 6.25,
    phase: 0.25,
    damping: 350000.,
};

fn near(x: f64, y: f64, tol: f64) {
    assert!((x - y).abs() <= tol, "{x} vs {y}, tolerance {tol}");
}

// The TSDA and bearing are evaluated by HHT at both ends of the step.
// Relative acceleration of plate and top is zero. Verify each body's
// vertical equation, without lumping the top inertia into the plate.
fn balance(d: Rm3Step, damping: f64) {
    let (s, e) = (d.start, d.end);
    let [a, b] = e.acceleration;
    let force = |i: usize| d.hydrostatic[i] + d.excitation[i] + d.radiation[i];
    let pto = 0.8 * d.pto_force - 0.2 * damping * (s.velocity[0] - s.velocity[1]);
    let bearing = 0.8 * e.bearing_force + 0.2 * s.bearing_force;
    near(
        d.pto_force,
        -damping * (e.velocity[0] - e.velocity[1]),
        1e-9,
    );
    near(TOP * (9.81 + b), bearing, 1e-9);
    near(
        725834. * (9.81 + a) + 1232838. * a - 142145.6 * b,
        force(0) + pto,
        1e-7,
    );
    near(
        886691. * (9.81 + b) + 8918842. * b - 142055.7 * a,
        force(1) - pto - bearing,
        1e-7,
    );
}

#[test]
fn two_body_heave_and_signed_reactions_match_chrono() {
    let mut lines = include_str!("tdpf-rm3.csv").lines();
    for (scene, c, dt, n) in [
        (0, Rm3Config::default(), 0.01, 2400),
        (1, DAMPED, 0.025, 1000),
    ] {
        let mut pair = Rm3::new(c).unwrap();
        let initial = pair.state();
        let mut energy = 0.;
        let mut peaks = [0_f64; 2];
        for i in 1..=n {
            let before = pair.state();
            let d = pair.step(dt).unwrap();
            let e = d.end;
            assert_eq!(d.start, before);
            assert_eq!(pair.state(), e);
            balance(d, c.damping);
            energy -= dt * d.pto_force * (e.velocity[0] - e.velocity[1]);
            for (peak, force) in peaks.iter_mut().zip(d.cross_radiation) {
                *peak = peak.max(force.abs());
            }
            if i > 8 && i % 20 != 0 {
                continue;
            }
            let r: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 20);
            assert_eq!(&r[..2], &[scene as f64, i as f64]);
            near(e.time, r[2], 1e-12);
            for j in 0..2 {
                let k = 3 + j * 7;
                near(e.position[j], r[k], 1e-10);
                near(e.velocity[j], r[k + 1], 1e-10);
                near(e.acceleration[j], r[k + 2], 1e-10);
                near(d.hydrostatic[j], r[k + 3], 1e-5);
                near(d.excitation[j], r[k + 4], 1e-6);
                near(d.radiation[j], r[k + 5], 1e-5);
                near(d.cross_radiation[j], r[k + 6], 1e-5);
            }
            near(e.stroke(), r[17], 1e-10);
            near(d.pto_force, r[18], 1e-5);
            near(e.bearing_force, r[19], 1e-4);
        }
        assert!(peaks.iter().all(|x| *x > 1.));
        assert_eq!(energy > 0., scene == 1);
        pair.reset();
        assert_eq!(pair.state(), initial);
        assert_eq!(pair.step(dt), Rm3::new(c).unwrap().step(dt));
    }
    assert!(lines.next().is_none());
}

#[test]
fn invalid_steps_preserve_both_histories() {
    for c in [
        Rm3Config {
            damping: -1.,
            ..DAMPED
        },
        Rm3Config {
            period: 0.,
            ..DAMPED
        },
        Rm3Config {
            amplitude: f64::INFINITY,
            ..DAMPED
        },
        Rm3Config {
            phase: f64::NAN,
            ..DAMPED
        },
    ] {
        assert!(Rm3::new(c).is_none());
    }
    let mut pair = Rm3::new(DAMPED).unwrap();
    let mut control = Rm3::new(DAMPED).unwrap();
    for dt in [0., -1., f64::NAN, f64::MAX] {
        pair.step(0.01).unwrap();
        control.step(0.01).unwrap();
        assert!(pair.step(dt).is_none());
        assert_eq!(pair.state(), control.state());
        assert_eq!(pair.step(0.013).unwrap(), control.step(0.013).unwrap());
    }
}
