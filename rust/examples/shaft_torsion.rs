//! Replay the two-inertia free oscillation from web/shaft-torsion.mjs.
//! Separate physical damper losses from backward Euler dissipation.
#[path = "support/standalone.rs"]
mod resume;
use chrono_rs::shaft::Link;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected shaft-torsion.csv")).unwrap();
    let mut train = resume::restore(&bytes).expect("invalid shaft checkpoint");
    let Link::Torsion { stiffness, .. } = train.links[0] else {
        panic!("expected torsion link");
    };
    let mut rows = csv.lines().skip(1);
    let dt = 0.001;
    let mut physical = 0.;
    let mut numerical = 0.;
    let mut initial = 0.;
    for i in 0..=3000 {
        let state = train.links[0].torsion_state(&train.shafts).unwrap();
        let a = train.shafts[0];
        let b = train.shafts[1];
        let total =
            state.energy + 0.5 * (a.inertia * a.speed.powi(2) + b.inertia * b.speed.powi(2));
        if i == 0 {
            initial = total;
        }
        assert!((total + physical + numerical - initial).abs() <= 1e-9 * initial.max(1.));
        if i % 10 == 0 {
            let values = [
                f64::from(i) * dt,
                a.angle,
                b.angle,
                a.speed,
                b.speed,
                state.twist,
                state.rate,
                state.torque,
                state.energy,
                state.loss_power,
            ];
            let mut fields = rows.next().expect("missing oscillator sample").split(',');
            for expected in values {
                let measured: f64 = fields.next().unwrap().parse().unwrap();
                assert!(
                    (expected - measured).abs() < 1e-8,
                    "step {i}: {expected} vs {measured}"
                );
            }
            assert!(fields.next().is_none());
        }
        if i == 3000 {
            break;
        }
        train.step(dt).unwrap();
        let next = train.links[0].torsion_state(&train.shafts).unwrap();
        physical += dt * next.loss_power;
        // Each quadratic energy contributes half the squared update
        // weighted by the corresponding inertia or spring stiffness.
        numerical += 0.5
            * (a.inertia * (train.shafts[0].speed - a.speed).powi(2)
                + b.inertia * (train.shafts[1].speed - b.speed).powi(2)
                + stiffness * (next.twist - state.twist).powi(2));
    }
    assert!(rows.next().is_none());
    println!("301 samples, damper loss {physical:.8} J, integration loss {numerical:.8} J");
}
