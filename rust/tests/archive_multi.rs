//! Grounded and chained PSOR, BB, ADMM and APGD trajectories from archive-multi.sh.
use chrono_rs::chrono_archive::{Simulation, SystemArchive};

const DT: f64 = 1. / 128.;
const INITIAL: [&str; 5] = [
    include_str!("archive-multi-0.json"),
    include_str!("archive-multi-1.json"),
    include_str!("archive-multi-2.json"),
    include_str!("archive-multi-3.json"),
    include_str!("archive-multi-4.json"),
];
const RESUME: [&str; 5] = [
    include_str!("archive-multi-resume-0.json"),
    include_str!("archive-multi-resume-1.json"),
    include_str!("archive-multi-resume-2.json"),
    include_str!("archive-multi-resume-3.json"),
    include_str!("archive-multi-resume-4.json"),
];

const PSOR: [&str; 5] = [
    include_str!("archive-psor-0.json"),
    include_str!("archive-psor-1.json"),
    include_str!("archive-psor-2.json"),
    include_str!("archive-psor-3.json"),
    include_str!("archive-psor-4.json"),
];
const PSOR_RESUME: [&str; 5] = [
    include_str!("archive-psor-resume-0.json"),
    include_str!("archive-psor-resume-1.json"),
    include_str!("archive-psor-resume-2.json"),
    include_str!("archive-psor-resume-3.json"),
    include_str!("archive-psor-resume-4.json"),
];

const CHAIN: [&str; 4] = [
    include_str!("archive-chain-0.json"),
    include_str!("archive-chain-1.json"),
    include_str!("archive-chain-2.json"),
    include_str!("archive-chain-3.json"),
];
const CHAIN_RESUME: [&str; 4] = [
    include_str!("archive-chain-resume-0.json"),
    include_str!("archive-chain-resume-1.json"),
    include_str!("archive-chain-resume-2.json"),
    include_str!("archive-chain-resume-3.json"),
];

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize, csv: &str) {
    let line = case * 8 + case.min(3) * 4 + if restart { step + 3 } else { step - 1 };
    let row = csv
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    assert_eq!(row.len(), 32);
    assert_eq!(
        row[..4],
        [case as f64, f64::from(restart), step as f64, sim.time()]
    );
    for (i, fields) in row[4..].as_chunks::<14>().0.iter().enumerate() {
        let body = &sim.bodies()[1 + i];
        let p = body.position;
        let q = body.orientation;
        let v = body.velocity;
        let w = body.angular_velocity;
        for (field, (actual, expected)) in [
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            sim.torque(i).unwrap(),
        ]
        .into_iter()
        .zip(fields)
        .enumerate()
        {
            assert!((actual-expected).abs()<1e-10,"case {case} restart {restart} step {step} rotor {i} field {field}: {actual} vs {expected}");
        }
    }
}

#[test]
fn both_rotors_share_one_solve_and_restart() {
    assert_eq!(include_str!("archive-multi.csv").lines().count(), 52);
    replay(
        "multi",
        &INITIAL,
        &RESUME,
        include_str!("archive-multi.csv"),
        3,
    );
}

#[test]
fn motors_on_moving_carriers_restart() {
    assert_eq!(include_str!("archive-chain.csv").lines().count(), 48);
    replay(
        "chain",
        &CHAIN,
        &CHAIN_RESUME,
        include_str!("archive-chain.csv"),
        4,
    );
}

#[test]
fn custom_psor_settings_and_short_sweep_history() {
    let csv = include_str!("archive-psor.csv");
    assert_eq!(csv.lines().count(), 52);
    replay("psor", &PSOR, &PSOR_RESUME, csv, 3);
    // Identical two-sweep motors until a previous reaction is available.
    // The fourth case starts cold. The fifth reuses the previous impulse.
    let [mut cold, mut warm] =
        [3, 4].map(|i| SystemArchive::parse(PSOR[i]).unwrap().simulation().unwrap());
    for sim in [&mut cold, &mut warm] {
        sim.step(DT).unwrap();
    }
    assert_eq!(cold.torque(0), warm.torque(0));
    for sim in [&mut cold, &mut warm] {
        sim.step(DT).unwrap();
    }
    assert!((cold.torque(0).unwrap() - warm.torque(0).unwrap()).abs() > 9.);
}

#[test]
fn custom_psor_requires_a_bounded_global_budget() {
    for (field, before, after) in [
        ("m_max_iterations", "96", "50001"),
        ("m_omega", "1.125", "2"),
        ("m_shlambda", "1", "1.25"),
        ("verbose", "false", "true"),
    ] {
        let token = |value: &str| format!("\"{field}\"\t: {value}");
        let bad = PSOR[0].replace(&token(before), &token(after));
        assert_ne!(bad, PSOR[0]);
        assert!(SystemArchive::parse(&bad).is_none());
    }
}

fn replay(name: &str, initial: &[&str], resume: &[&str], csv: &str, converged: usize) {
    for (case, text) in initial.iter().enumerate() {
        let mut sim = SystemArchive::parse(text).unwrap().simulation().unwrap();
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, case, false, step, csv);
            if step != 4 {
                continue;
            }
            let saved = sim.checkpoint_json();
            if case >= converged {
                // Both short budgets leave inconsistent velocities.
                assert!(saved.is_none());
                assert!(SystemArchive::from_checkpoint(resume[case]).is_none());
                continue;
            }
            let saved = saved.unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_MULTI_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir)
                        .join(format!("archive-{name}-resume-{case}.json")),
                    &saved,
                )
                .unwrap();
            }
            for checkpoint in [resume[case], &saved] {
                assert!(SystemArchive::parse(checkpoint).is_none());
                let mut restored = SystemArchive::from_checkpoint(checkpoint)
                    .unwrap()
                    .simulation()
                    .unwrap();
                assert_eq!(restored.torque(0), Some(0.));
                assert_eq!(restored.torque(1), Some(0.));
                for i in 5..=8 {
                    restored.step(DT).unwrap();
                    compare(&restored, case, true, i, csv);
                }
                assert!(restored.checkpoint_json().is_some());
            }
        }
    }
}

#[test]
fn motor_count_limits_iteration_budget() {
    for id in [0, 2] {
        let rejected = INITIAL[id].replace(
            "\"m_max_iterations\"\t: 128",
            "\"m_max_iterations\"\t: 5001",
        );
        assert_ne!(rejected, INITIAL[id]);
        assert!(SystemArchive::parse(&rejected).is_none());
    }
}

#[test]
fn second_command_overflow_preserves_both_rotors() {
    let text = INITIAL[0].replace(
        "\"m_ang_coeff\"\t: 12",
        &format!("\"m_ang_coeff\"\t: {}", f64::MAX),
    );
    let mut sim = SystemArchive::parse(&text).unwrap().simulation().unwrap();
    // Both speed ramps are sampled at zero first. Only the second ramp
    // becomes nonfinite on the next step.
    sim.step(2.).unwrap();
    let state = |s: &Simulation| {
        [0, 1].map(|i| {
            let b = &s.bodies()[i + 1];
            (
                b.position,
                b.orientation,
                b.velocity,
                b.angular_velocity,
                s.torque(i),
            )
        })
    };
    let before = state(&sim);
    assert!(sim.step(2.).is_none());
    assert_eq!(sim.time(), 2.);
    assert_eq!(state(&sim), before);
}

#[test]
fn grounded_tree_requires_one_path_to_each_rotor() {
    // Redirecting the first link from the support to the outer rotor
    // leaves a two-link cycle, with no path to the fixed body.
    for (s, checkpoint) in [(CHAIN[0], false), (CHAIN_RESUME[0], true)] {
        let cycle = s.replace(
            "\"_reference_ID\"\t: 1000000001",
            "\"_reference_ID\"\t: 1000000003",
        );
        assert_ne!(s, cycle);
        if checkpoint {
            assert!(SystemArchive::from_checkpoint(&cycle).is_none());
        } else {
            assert!(SystemArchive::parse(&cycle)
                .and_then(|a| a.simulation())
                .is_none());
        }
    }
}

#[test]
fn centered_chain_transmits_torque_to_moving_carrier() {
    for (case, direction) in [(0, 1.), (3, -1.)] {
        let mut sim = SystemArchive::parse(CHAIN[case])
            .unwrap()
            .simulation()
            .unwrap();
        for _ in 0..8 {
            let initial = [1, 2].map(|i| sim.bodies()[i].angular_velocity.z);
            sim.step(DT).unwrap();
            let [carrier, output] = [1, 2].map(|i| sim.bodies()[i].angular_velocity.z);
            let first = (carrier - initial[0]) / DT;
            let second = 0.25 * (output - initial[1]) / DT;
            assert!((sim.torque(1).unwrap() - direction * second).abs() < 1e-10);
            assert!((sim.torque(0).unwrap() - (first + second)).abs() < 1e-10);
        }
    }
}
