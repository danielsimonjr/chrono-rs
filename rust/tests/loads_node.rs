//! Replay ChLoadNodeXYZNodeXYZSpring and ChLoadNodeXYZNodeXYZBushing ComputeQ and ChLoadNodeXYZForceAbs GetForce
//! from `loads-node.csv` (src/tests/rust/loads-node.sh): coincident nodes, a length below the smallest normal
//! double, the bushing defaults, ramp, constant and sine laws, and four modulations at five times. A reversed sine
//! step (x2 < x1), which ChFunctionSineStep evaluates as a jump at x1, is rejected by `functions::sine_step`.
use chrono_rs::{
    loads::{node_force, node_pair_loads, Modulation, NodeBushing, NodeSpring},
    math::Vec3,
};

/// Closed form in the C++ operation order: 1e-11 relative to the larger of 1 N and the load (springs reach 4e7 N).
const TOLERANCE: f64 = 1e-11;

fn law(code: f64, p: &[f64]) -> Modulation {
    match code as i32 {
        0 => Modulation::Constant(p[0]),
        1 => Modulation::Ramp {
            intercept: p[0],
            slope: p[1],
        },
        2 => Modulation::Sine {
            amplitude: p[0],
            frequency_hz: p[1],
            phase: p[2],
            shift: p[3],
        },
        _ => Modulation::SineStep {
            start: p[0],
            from: p[1],
            end: p[2],
            to: p[3],
        },
    }
}

fn evaluate(r: &[f64]) -> [Vec3; 2] {
    let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
    let (p, relative, rate) = (&r[1..13], v(13) - v(16), v(19) - v(22));
    match r[0] as i32 {
        0 => {
            let spring = NodeSpring {
                stiffness: p[0],
                damping: p[1],
                rest_length: p[2],
            };
            node_pair_loads(spring.force(relative, rate).unwrap())
        }
        1 => {
            let bushing = NodeBushing {
                force: [0, 1, 2].map(|i| law(p[3 * i], &[p[3 * i + 1], p[3 * i + 2], 0., 0.])),
                damping: Vec3::new(p[9], p[10], p[11]),
            };
            node_pair_loads(bushing.force(relative, rate).unwrap())
        }
        _ => [
            node_force(v(1), law(p[3], &p[4..8]), r[25]).unwrap(),
            Vec3::ZERO,
        ],
    }
}

#[test]
fn replay_compute_q() {
    let rows: Vec<Vec<f64>> = include_str!("loads-node.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 67);
    let mut worst = 0f64;
    let mut kinds = [0; 3];
    for r in &rows {
        assert_eq!(r.len(), 32);
        kinds[r[0] as usize] += 1;
        if r[0] == 2. && r[4] == 3. && r[7] < r[5] {
            // The compiled jump: y1 = 2 up to x1 = 0.5, y2 = 3 above it. The port rejects the reversed step.
            let expected = if r[25] <= 0.5 { 2. } else { 3. };
            assert_eq!([r[26], r[27]], [-4. * expected, expected]);
            let v = Vec3::new(r[1], r[2], r[3]);
            let law = Modulation::SineStep {
                start: r[5],
                from: r[6],
                end: r[7],
                to: r[8],
            };
            assert!(node_force(v, law, r[25]).is_none());
            continue;
        }
        let [a, b] = evaluate(r);
        for (actual, at) in [(a, 26), (b, 29)] {
            let expected = Vec3::new(r[at], r[at + 1], r[at + 2]);
            let error = (actual - expected).norm() / expected.norm().max(1.);
            assert!(error <= TOLERANCE, "{r:?}: {actual:?}");
            worst = worst.max(error);
        }
    }
    assert_eq!(kinds, [24, 18, 25]);
    println!(
        "loads-node: {} rows, largest relative error {worst:e}",
        rows.len()
    );
}

#[test]
fn rejections() {
    let spring = NodeSpring {
        stiffness: 1.,
        damping: 0.,
        rest_length: 0.,
    };
    assert!(NodeSpring {
        damping: f64::NAN,
        ..spring
    }
    .force(Vec3::X, Vec3::ZERO)
    .is_none());
    assert!(NodeSpring {
        rest_length: -1.,
        ..spring
    }
    .force(Vec3::X, Vec3::ZERO)
    .is_none());
    assert!(spring
        .force(Vec3::new(f64::INFINITY, 0., 0.), Vec3::ZERO)
        .is_none());
    let bushing = NodeBushing {
        damping: Vec3::new(f64::NAN, 0., 0.),
        ..NodeBushing::default()
    };
    assert!(bushing.force(Vec3::ZERO, Vec3::ZERO).is_none());
    assert_eq!(
        NodeBushing::default().force(Vec3::X, Vec3::Y),
        Some(Vec3::ZERO)
    );
    assert!(node_force(Vec3::X, Modulation::Constant(1.), f64::NAN).is_none());
    assert!(node_force(Vec3::new(f64::MAX, 0., 0.), Modulation::Constant(4.), 0.).is_none());
}
