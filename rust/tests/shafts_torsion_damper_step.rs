//! ChShaftsTorsionSpringDamper stepped in a compiled ChSystemNSC (src/tests/rust/shafts-torsion-damper-step.sh,
//! linearized implicit Euler with the numerical K and R of the stiff load) against `shaft::step` with
//! `Link::torsion_damper_compiled`: a spring with a rest phase, a pure damper, a fixed shaft B with a stored speed of
//! 2 rad/s, and a stiff spring.
//!
//! The compiled step `(M + dt R + dt² K) v = M v0 + dt Q(x0, v0 + 1e-8 e_B)` takes R and K from forward differences
//! over 1e-8, whose rounding the port does not repeat. Each step therefore starts from the compiled state, and the
//! tolerance, declared before the comparison, is the effect of that rounding, as in shafts_elastic_gear_step.rs with
//! radius and ratio 1: `Q` carries an error of about `eps (k (|θa| + |rest| + |θb|) + c (|ωa| + |ωb|))`, the
//! quotients that error over 1e-8, and the speeds 8 times `dt (that) (|ωa| + |ωb| + 1) / min(J)`; the angles `dt`
//! times the speed bound. `GetTorque` is a function of the compiled state alone: it must agree to `64 eps` times the
//! size of its terms, which only the evaluation at the speed of B plus 1e-8 does. Free running from the start, the
//! train follows the compiled system to `FREE_TOLERANCE` in scenes 0 to 2; in the stiff scene 3 (`dt² k / J` = 0.25)
//! the rounding of the compiled K, some 1e-9 of it, moves a free run by 3e-6 within six steps, so only the steps from
//! the compiled states are compared there.
use chrono_rs::shaft::{self, Link, Shaft};

const CSV: &str = include_str!("shafts-torsion-damper-step.csv");
const DT: f64 = 1e-3;
const DELTA: f64 = 1e-8;
const INERTIA: [f64; 2] = [0.5, 0.2];
/// Free running accumulates the rounding of the compiled differences: 1e-6 relative to the larger of one and the value.
const FREE_TOLERANCE: f64 = 1e-6;

/// Stiffness, damping and rest phase of a scene.
fn spring(scene: usize) -> [f64; 3] {
    match scene {
        1 => [0., 20., 0.],
        3 => [5e4, 0.5, -0.3],
        _ => [400., 3., 0.05],
    }
}

fn shafts(scene: usize, angles: [f64; 2], speeds: [f64; 2]) -> Vec<Shaft> {
    (0..2)
        .map(|i| Shaft {
            inertia: INERTIA[i],
            angle: angles[i],
            speed: speeds[i],
            torque: if i == 0 { 2. } else { 0. },
            fixed: scene == 2 && i == 1,
        })
        .collect()
}

fn link(scene: usize, start: &[Shaft]) -> Link {
    let [k, c, rest] = spring(scene);
    Link::torsion_damper_compiled(0, 1, k, c, rest, start).unwrap()
}

#[test]
fn the_compiled_torsion_damper_steps_as_the_compiled_system() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 800);
    let mut worst = [0f64; 3];
    for scene in 0..4 {
        let [k, c, rest] = spring(scene);
        let start = shafts(scene, [0., 0.], [3., if scene == 2 { 2. } else { -1. }]);
        let link = link(scene, &start);
        let (mut angles, mut speeds): ([f64; 2], [f64; 2]) =
            ([0., 0.], [start[0].speed, start[1].speed]);
        let mut free = start.clone();
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let q_error = f64::EPSILON
                * (k * (angles[0].abs() + rest.abs() + angles[1].abs())
                    + c * (speeds[0].abs() + speeds[1].abs()));
            let speed_bound =
                8. * DT * (q_error / DELTA) * (speeds[0].abs() + speeds[1].abs() + 1.) / 0.2;
            let mut s = shafts(scene, angles, speeds);
            shaft::step(&mut s, &[link], DT).unwrap();
            let actual = [s[0].angle, s[0].speed, s[1].angle, s[1].speed];
            for (i, (a, e)) in actual.iter().zip(&v[3..7]).enumerate() {
                let bound = if i % 2 == 0 {
                    DT * speed_bound + 4. * f64::EPSILON * e.abs()
                } else {
                    speed_bound
                };
                worst[i % 2] = worst[i % 2].max((a - e).abs() / bound);
                assert!(
                    (a - e).abs() < bound,
                    "scene {scene} step {} field {i}: {a} vs {e}",
                    v[1]
                );
            }
            shaft::step(&mut free, &[link], DT).unwrap();
            let running = [free[0].angle, free[0].speed, free[1].angle, free[1].speed];
            for (a, e) in running.iter().zip(&v[3..7]).filter(|_| scene < 3) {
                let error = (a - e).abs() / e.abs().max(1.);
                assert!(
                    error < FREE_TOLERANCE,
                    "free scene {scene} step {}: {a} vs {e}",
                    v[1]
                );
            }
            // GetTorque at the compiled state: the torque on A.
            let state = shafts(scene, [v[3], v[5]], [v[4], v[6]]);
            let torque = link.compliant_gear_state(&state).unwrap().torques[0];
            let terms = k * (v[3].abs() + rest.abs() + v[5].abs()) + c * (v[4].abs() + v[6].abs());
            let torque_bound = 64. * f64::EPSILON * terms;
            worst[2] = worst[2].max((torque - v[7]).abs() / torque_bound);
            assert!(
                (torque - v[7]).abs() < torque_bound,
                "scene {scene} step {}: torque {torque} vs {}",
                v[1],
                v[7]
            );
            (angles, speeds) = ([v[3], v[5]], [v[4], v[6]]);
        }
    }
    println!(
        "shafts-torsion-damper-step: 800 steps, angles within {:.3}, speeds within {:.3} and torques within {:.3} of the bound",
        worst[0], worst[1], worst[2]
    );
}

/// The documented torsion link steps a different law (the damper once, a fixed shaft at rest), so it misses the compiled
/// first step of the damper scene by far more than the bound; and the compiled link is refused for bad coefficients.
#[test]
fn the_documented_link_differs_and_bad_coefficients_are_refused() {
    let start = shafts(1, [0., 0.], [3., -1.]);
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let documented = Link::torsion(0, 1, 0., 20., 0., &start).unwrap();
    let mut s = start.clone();
    shaft::step(&mut s, &[documented], DT).unwrap();
    let first = rows.iter().find(|v| v[0] == 1. && v[1] == 1.).unwrap();
    assert!((s[0].speed - first[4]).abs() > 1e-3);
    for [k, c, rest] in [
        [-1., 1., 0.],
        [1., f64::NAN, 0.],
        [1., 1., f64::INFINITY],
        [0., 0., 0.],
    ] {
        assert!(Link::torsion_damper_compiled(0, 1, k, c, rest, &start).is_none());
    }
    assert!(Link::torsion_damper_compiled(0, 0, 1., 1., 0., &start).is_none());
    assert!(Link::torsion_damper_compiled(0, 2, 1., 1., 0., &start).is_none());
}
