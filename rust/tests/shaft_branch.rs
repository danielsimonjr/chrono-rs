//! Compare the direct-solver ChShaftsClutch with two shared input gears.
use chrono_rs::shaft::{GearMesh, GearNetwork, Shaft};

fn shaft(inertia: f64) -> Shaft {
    Shaft {
        inertia,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn scene() -> GearNetwork {
    GearNetwork::new(
        [2., 1., 1.5, 0.75].map(shaft).to_vec(),
        &[
            (
                0,
                1,
                GearMesh {
                    ratio: -2.,
                    stiffness: 800.,
                    damping: 4.,
                },
            ),
            (
                0,
                2,
                GearMesh {
                    ratio: 0.75,
                    stiffness: 1200.,
                    damping: 7.,
                },
            ),
        ],
        [2, 3],
        12.,
        -0.2,
    )
    .unwrap()
}

#[test]
fn engagement_overload_and_reversal() {
    let mut graph = scene();
    let mut transitions = vec![];
    let mut steps = 0;
    for (i, line) in include_str!("shaft-branch.csv").lines().enumerate() {
        let data: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        steps = i + 1;
        assert_eq!(data.len(), 37);
        assert_eq!(data[0], steps as f64);
        let previous = graph.report();
        let before = [0, 1].map(|j| graph.gear(j).unwrap().0);
        let r = graph.step(1. / 128., &data[2..6], data[1]).unwrap();
        if previous.slipping != r.slipping {
            transitions.push(i + 1);
        }
        let mut values = Vec::new();
        let mut loads = data[2..6].to_vec();
        let clutch = if r.slipping {
            assert_eq!(r.reactions[0].abs(), 12. * data[1]);
            r.reactions[0]
        } else {
            assert!((r.angle - previous.angle).abs() < 1e-14);
            0.8 * r.reactions[0] + 0.2 * previous.reactions[0]
        };
        loads[2] += clutch;
        loads[3] -= clutch;
        for (s, acc) in graph.shafts().iter().zip(graph.acceleration()) {
            values.extend([s.angle, s.speed, *acc]);
        }
        for j in [0, 1] {
            let (g, [a, b]) = graph.gear(j).unwrap();
            values.extend([g.tooth_torque, a, b, g.energy, g.loss_power]);
            // HHT weights physical tooth torques, not reported reactions.
            for (side, id) in [0, j + 1].into_iter().enumerate() {
                loads[id] += 0.8 * g.torques[side] + 0.2 * before[j].torques[side];
            }
        }
        values.extend([
            f64::from(r.slipping),
            r.angle,
            r.speed,
            r.reactions[0],
            r.reactions[1],
            r.kinetic,
            r.applied_work,
            r.damping_loss,
            r.clutch_work,
        ]);
        for ((s, acc), torque) in graph.shafts().iter().zip(graph.acceleration()).zip(loads) {
            assert!((s.inertia * acc - torque).abs() < 1e-10);
        }
        assert_eq!(values.len(), 31);
        for (k, (&x, &y)) in values.iter().zip(&data[6..]).enumerate() {
            assert!(
                (x - y).abs() < 1e-9,
                "step {steps} field {}: {x} vs {y}",
                k + 6
            );
        }
    }
    assert_eq!(steps, 128);
    assert_eq!(transitions, [1, 20, 62, 102]);
    let r = graph.report();
    assert!(r.damping_loss > 0.4 && r.clutch_work < -0.7 && r.applied_work > 7.);
}

#[test]
fn a_failed_step_preserves_overload_history() {
    let mut s = shaft(1.);
    s.fixed = true;
    let mut g = GearNetwork::new(vec![s, shaft(2.)], &[], [0, 1], 1., 0.).unwrap();
    let dt = 0.01;
    for _ in 0..2 {
        let state = g.step(dt, &[0., 4.], 1.).unwrap();
        assert!(!state.slipping);
        assert!((state.reactions[0] - 4.).abs() < 1e-12);
    }
    let saved = g.report();
    for (h, torque, m) in [
        (dt, f64::MAX, 1.),
        (dt, f64::NAN, 0.),
        (0., 0., 1.),
        (dt, 0., 1.1),
    ] {
        assert!(g.step(h, &[0., torque], m).is_none());
        assert_eq!(g.report(), saved);
    }
    let report = g.step(dt, &[0., 4.], 1.).unwrap();
    assert!(report.slipping);
    assert_eq!(report.reactions, [1., -1.]);
    assert_eq!(g.shafts()[0].speed, 0.);
    assert!(g.shafts()[1].speed > 0.);
    assert!(g.gear(0).is_none());
    for indices in [[0, 1], [1, 1], [1, 2], [2, 1]] {
        assert!(GearNetwork::new(vec![s, s], &[], indices, 1., 0.).is_none());
    }
}

#[test]
fn isolated_clutch_conserves_momentum_and_accounts_for_slip_work() {
    let mut first = shaft(2.);
    first.speed = 1.;
    let mut graph = GearNetwork::new(vec![first, shaft(1.)], &[], [0, 1], 1., 0.).unwrap();
    // Start at the second sample to exclude the initial jump from zero torque.
    let before = graph.step(0.01, &[0.; 2], 1.).unwrap();
    let after = graph.step(0.01, &[0.; 2], 1.).unwrap();
    assert_eq!(after.reactions, [-1., 1.]);
    let momentum = graph
        .shafts()
        .iter()
        .map(|s| s.speed * s.inertia)
        .sum::<f64>();
    assert!((momentum - 2.).abs() < 1e-14);
    assert!(
        (after.kinetic - before.kinetic - (after.clutch_work - before.clutch_work)).abs() < 1e-14
    );
}
