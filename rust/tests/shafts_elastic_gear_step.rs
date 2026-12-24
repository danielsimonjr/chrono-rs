//! ChShaftsElasticGear stepped in a compiled ChSystemNSC (src/tests/rust/shafts-elastic-gear-step.sh, linearized
//! implicit Euler with the numerical K and R of the stiff load) against `shaft::step` with
//! [ElasticGear::compiled_quirks]: an outer gear with a rest phase, a pure damper, a fixed shaft B with a stored speed
//! of 2 rad/s, and an inner gear.
//!
//! The compiled step `(M + dt R + dt² K) v = M v0 + dt Q(x0, v0 + 1e-8 e_B)` takes R and K from forward differences
//! over 1e-8, whose rounding the port does not repeat. Each step therefore starts from the compiled state, and the
//! tolerance, declared before the comparison, is the effect of that rounding: `Q` carries an error of about
//! `eps Ra max(1, 1/|ratio|) (k Ra (|θa| + |rest| + |θb / ratio|) + d Ra (|ωa| + |ωb / ratio|))`, the quotients that
//! error over 1e-8, and the speeds 8 times `dt (that) (|ωa| + |ωb| + 1) / min(J)`; the angles `dt` times the speed bound
//! (they follow from the new speeds). `GetContactForce` is a function of the compiled state alone: it must agree to
//! `64 eps` times the size of its terms, `k Ra (|θa| + |rest| + |θb / ratio|) + d Ra (|ωa| + |ωb / ratio|)` (at most
//! 2e-10 N here), which only the evaluation at the speed of B plus 1e-8 does (at the state it differs by 3e-8 to 5e-7 N).
use chrono_rs::shaft::{self, checkpoint, ElasticGear, Link, Shaft};

const CSV: &str = include_str!("shafts-elastic-gear-step.csv");
const DT: f64 = 1e-3;
const DELTA: f64 = 1e-8;
const INERTIA: [f64; 2] = [0.5, 0.2];

fn gear(scene: usize, compiled_quirks: bool) -> ElasticGear {
    let (stiffness, damping) = match scene {
        1 => (0., 200.),
        3 => (2e5, 10.),
        _ => (1e5, 50.),
    };
    let rb = if scene == 3 { 0.3 } else { 0.25 };
    ElasticGear {
        stiffness,
        damping,
        radius_a: 0.1,
        ratio: ElasticGear::ratio_from_radii(0.1, rb, scene == 3).unwrap(),
        rest: if scene == 1 { 0. } else { 0.05 },
        compiled_quirks,
    }
}

/// The shafts of a scene at the given angles and speeds.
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

#[test]
fn compiled_quirks_step_as_the_compiled_system() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 800);
    let mut worst = [0f64; 3];
    let (mut largest, mut widest) = (0f64, 0f64);
    for scene in 0..4 {
        let g = gear(scene, true);
        // The link captures nothing from the shafts: the rest phase is on A and zero on B.
        let start = shafts(scene, [0., 0.], [3., if scene == 2 { 2. } else { -1. }]);
        let link = Link::elastic_gear(0, 1, g, &start).unwrap();
        let (mut angles, mut speeds): ([f64; 2], [f64; 2]) =
            ([0., 0.], [start[0].speed, start[1].speed]);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let inverse = 1. / g.ratio;
            let q_error = f64::EPSILON
                * g.radius_a
                * inverse.abs().max(1.)
                * (g.stiffness
                    * g.radius_a
                    * (angles[0].abs() + g.rest.abs() + (inverse * angles[1]).abs())
                    + g.damping * g.radius_a * (speeds[0].abs() + (inverse * speeds[1]).abs()));
            let speed_bound =
                8. * DT * (q_error / DELTA) * (speeds[0].abs() + speeds[1].abs() + 1.) / 0.2;
            let mut s = shafts(scene, angles, speeds);
            shaft::step(&mut s, &[link], DT).unwrap();
            let expected = [v[3], v[4], v[5], v[6]];
            let actual = [s[0].angle, s[0].speed, s[1].angle, s[1].speed];
            for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
                let bound = if i % 2 == 0 {
                    DT * speed_bound + 4. * f64::EPSILON * e.abs()
                } else {
                    speed_bound
                };
                worst[i % 2] = worst[i % 2].max((a - e).abs() / bound);
                if i % 2 == 1 {
                    (largest, widest) = (largest.max((a - e).abs()), widest.max(bound));
                }
                assert!(
                    (a - e).abs() < bound,
                    "scene {scene} step {} field {i}: {a} vs {e}",
                    v[1]
                );
            }
            // GetContactForce at the compiled state.
            let state = shafts(scene, [v[3], v[5]], [v[4], v[6]]);
            let force = g
                .contact_force(link.compliant_gear_state(&state).unwrap())
                .unwrap();
            let terms =
                g.stiffness * g.radius_a * (v[3].abs() + g.rest.abs() + (inverse * v[5]).abs())
                    + g.damping * g.radius_a * (v[4].abs() + (inverse * v[6]).abs());
            let force_bound = 64. * f64::EPSILON * terms;
            worst[2] = worst[2].max((force - v[7]).abs() / force_bound);
            assert!(
                (force - v[7]).abs() < force_bound,
                "scene {scene} step {}: force {force} vs {}",
                v[1],
                v[7]
            );
            (angles, speeds) = ([v[3], v[5]], [v[4], v[6]]);
        }
    }
    println!(
        "shafts-elastic-gear-step: 800 steps, angles within {:.3} and speeds within {:.3} of the bound (largest speed error {largest:.2e} rad/s, largest bound {widest:.2e} rad/s), contact force within {:.3} of the bound",
        worst[0], worst[1], worst[2]
    );
}

/// Without the quirks the damper acts once, as one Newton iteration of the implicit Euler method, a fixed shaft is at
/// rest for the step of the gear, and the force is at the state, where a fixed shaft turns at its stored speed. A closed form for the first step of the outer gear: with
/// `T = k s + c (ωb - r ωa)`, the speeds solve `J (ω - ω0) = dt (τ + (r, -1) T(ω))` with `s = s0 + dt (ωb - r ωa)`.
#[test]
fn documented_step_is_one_newton_iteration() {
    let g = gear(0, false);
    let start = shafts(0, [0., 0.], [3., -1.]);
    let link = Link::elastic_gear(0, 1, g, &start).unwrap();
    let mut s = start.clone();
    shaft::step(&mut s, &[link], DT).unwrap();
    let r = g.ratio;
    let lever = g.radius_a / r;
    let (k, c) = (g.stiffness * lever * lever, g.damping * lever * lever);
    let s0 = 0. - r * (0. - g.rest);
    // Two linear equations in (ωa, ωb).
    let e = DT * (k * DT + c);
    let (a11, a12, b1) = (
        0.5 + DT * r * r * (k * DT + c),
        -r * e,
        0.5 * 3. + DT * 2. + DT * r * k * s0,
    );
    let (a21, a22, b2) = (-r * e, 0.2 + e, -0.2 - DT * k * s0);
    let det = a11 * a22 - a12 * a21;
    let (wa, wb) = ((b1 * a22 - a12 * b2) / det, (a11 * b2 - a21 * b1) / det);
    assert!(
        (s[0].speed - wa).abs() < 1e-12 && (s[1].speed - wb).abs() < 1e-12,
        "{s:?} vs {wa} {wb}"
    );
    // A fixed shaft with a stored speed: the gear ignores the speed, and the shaft keeps it.
    let fixed = shafts(2, [0., 0.], [3., 2.]);
    let mut moving = fixed.clone();
    moving[1].speed = 0.;
    let (mut x, mut y) = (fixed.clone(), moving.clone());
    shaft::step(&mut x, &[link], DT).unwrap();
    shaft::step(&mut y, &[link], DT).unwrap();
    assert_eq!(x[0].speed, y[0].speed);
    assert_eq!((x[1].angle, x[1].speed), (0., 2.));
    // The documented force is at the state, with the stored speed of B (ChShaft::GetPosDt).
    let state = link.compliant_gear_state(&x).unwrap();
    assert_eq!(state.rate, 2. - r * x[0].speed);
}

#[test]
fn pure_damper_and_rejections() {
    let start = shafts(1, [0., 0.], [3., -1.]);
    let damper = gear(1, false);
    let link = Link::elastic_gear(0, 1, damper, &start).unwrap();
    let mut s = start.clone();
    assert!(shaft::step(&mut s, &[link], DT).is_ok());
    for bad in [
        ElasticGear {
            stiffness: 0.,
            damping: 0.,
            ..damper
        },
        ElasticGear {
            stiffness: -1.,
            ..damper
        },
        ElasticGear {
            damping: f64::NAN,
            ..damper
        },
        ElasticGear {
            ratio: 0.,
            ..damper
        },
        ElasticGear {
            radius_a: 0.,
            ..damper
        },
    ] {
        assert!(Link::elastic_gear(0, 1, bad, &start).is_none(), "{bad:?}");
    }
    assert!(Link::elastic_gear(0, 0, damper, &start).is_none());
    // The generic compliant gear, and the gear chains and networks built from it, keep a positive stiffness.
    assert!(Link::compliant_gear(0, 1, 0.4, 0., 1., &start).is_none());
    assert!(Link::elastic_gear(0, 2, damper, &start).is_none());
}

#[test]
fn free_running_compiled_quirks_follow_the_compiled_system() {
    const FREE_TOLERANCE: f64 = 1e-6;
    let mut worst = 0f64;
    for scene in 0..4 {
        let g = gear(scene, true);
        let mut s = shafts(scene, [0., 0.], [3., if scene == 2 { 2. } else { -1. }]);
        let link = Link::elastic_gear(0, 1, g, &s).unwrap();
        for v in CSV.lines().map(|l| {
            l.split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        }) {
            if v[0] as usize != scene {
                continue;
            }
            shaft::step(&mut s, &[link], DT).unwrap();
            for (a, e) in [s[0].angle, s[0].speed, s[1].angle, s[1].speed]
                .iter()
                .zip(&v[3..7])
            {
                let error = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(error);
                assert!(
                    error < FREE_TOLERANCE,
                    "scene {scene} step {}: {a} vs {e}",
                    v[1]
                );
            }
        }
    }
    println!("shafts-elastic-gear-step free running: largest relative error {worst:e}");
}

#[test]
fn checkpoint_keeps_the_quirks_and_the_pure_damper() {
    let s = shafts(2, [0.1, 0.], [3., 2.]);
    let links = [
        Link::elastic_gear(0, 1, gear(2, true), &s).unwrap(),
        Link::elastic_gear(0, 1, gear(1, false), &s).unwrap(),
    ];
    let bytes = checkpoint::save(&s, &links, &[0., 0.]).unwrap();
    let train = checkpoint::load(&bytes).unwrap();
    assert_eq!(format!("{:?}", train.links), format!("{links:?}"));
    assert_eq!(train.shafts, s);
    // Stepping the restored train matches stepping the original.
    let (mut x, mut y) = (s.clone(), train.shafts.clone());
    shaft::step(&mut x, &links, DT).unwrap();
    shaft::step(&mut y, &train.links, DT).unwrap();
    assert_eq!(x, y);
}

/// A fixed shaft keeps its stored speed after a step, as a fixed ChShaft does (the fixed B of scene 2 stays at 2 rad/s in
/// the compiled table). The torsion load reads it at every step, as ChShaftsTorsionSpring does through
/// `ChShaftsCouple::GetRelativePosDt` (ChShaftsCouple.h:67), and the compiled elastic gear reads it (engines, converters
/// and the linear clutch law read it too: shafts_fixed_speed.rs replays them against the compiled classes). For each
/// other link of this list, whose step sees a fixed shaft at rest, a stored speed of 2 rad/s leaves the free shaft and
/// the reactions exactly as at rest.
#[test]
fn a_stored_speed_of_a_fixed_shaft_moves_no_other_link() {
    let links = |s: &[Shaft]| {
        vec![
            Link::torsion(0, 1, 50., 2., 0.1, s).unwrap(),
            Link::torsion_load(0, 1, 30., 1., s).unwrap(),
            Link::Gear {
                a: 0,
                b: 1,
                ratio: 0.5,
            },
            Link::Clutch {
                a: 0,
                b: 1,
                capacity: 0.3,
                modulation: 1.,
            },
            Link::freewheel(0, 1, true, 0.2, 0., s).unwrap(),
            Link::motor(0, 1, shaft::MotorMode::Speed, 1.5, Some(4.), s).unwrap(),
            Link::elastic_gear(0, 1, gear(0, false), s).unwrap(),
        ]
    };
    let start = |speed| shafts(2, [0.05, 0.1], [3., speed]);
    for i in 0..7 {
        let (mut moving, mut resting) = (start(2.), start(0.));
        let (mut a, mut b) = (vec![links(&moving)[i]], vec![links(&resting)[i]]);
        for _ in 0..3 {
            let x = shaft::advance(&mut moving, &mut a, DT).unwrap();
            let y = shaft::advance(&mut resting, &mut b, DT).unwrap();
            if i == 1 {
                // The damping of 1 N·m·s/rad sees a relative speed lower by 2 rad/s at every step.
                assert!(x[0] - y[0] > 1.9, "{x:?} vs {y:?}");
            } else {
                assert_eq!(x, y, "link {i}");
                assert_eq!(moving[0], resting[0], "link {i}");
            }
            assert_eq!(
                (moving[1].angle, moving[1].speed, resting[1].speed),
                (0.1, 2., 0.),
                "link {i}"
            );
        }
    }
}
