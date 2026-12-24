//! Compare a native ordinary-ratio differential with the explicit three
//! coefficients in the CSV produced by web/differential.mjs.
use chrono_rs::shaft::{step, Link, Shaft};
use std::{env, fs};

fn main() {
    let csv =
        fs::read_to_string(env::args_os().nth(1).expect("expected differential.csv")).unwrap();
    let mut records = csv.lines().skip(1);
    let mut shafts = [(2., 24.), (1., -2.), (1., -6.)].map(|(inertia, torque)| Shaft {
        inertia,
        torque,
        angle: 0.,
        speed: 0.,
        fixed: false,
    });
    // With the carrier fixed, the two wheels counter-rotate. The ordinary
    // ratio gives [2, -1, -1], negating the multiplier but preserving torques.
    let differential = Link::planetary_ordinary(0, 1, 2, -1.).unwrap();
    let dt = 0.005;
    for i in 1..=500 {
        let clutch = Link::Clutch {
            a: 1,
            b: 2,
            capacity: 6.,
            modulation: if (201..=400).contains(&i) { 1. } else { 0. },
        };
        let reactions = step(&mut shafts, &[differential, clutch], dt).unwrap();
        let [carrier, left, right] = shafts.map(|s| s.speed);
        let [tc, tl, tr] = differential.planetary_torques(reactions[0]).unwrap();
        let slip = left - right;
        let expected = [
            dt * f64::from(i),
            carrier,
            left,
            right,
            slip,
            tc,
            tl,
            tr,
            reactions[1],
            -slip * reactions[1],
        ];
        let mut fields = records.next().expect("missing simulation step").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            if j == 1 {
                fields.next().expect("missing phase");
            }
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            assert!(
                (measured - value).abs() < 1e-7,
                "step {i}, value {j}: {measured} vs {value}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(records.next().is_none());
}
