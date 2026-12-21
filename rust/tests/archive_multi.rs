//! Global BB, ADMM and APGD trajectories from archive-multi.sh.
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

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize) {
    let line = case * 8 + case.min(3) * 4 + if restart { step + 3 } else { step - 1 };
    let row = include_str!("archive-multi.csv")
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
    for (case, text) in INITIAL.iter().enumerate() {
        let mut sim = SystemArchive::parse(text).unwrap().simulation().unwrap();
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, case, false, step);
            if step != 4 {
                continue;
            }
            let saved = sim.checkpoint_json();
            if case >= 3 {
                // Both short budgets leave inconsistent velocities.
                assert!(saved.is_none());
                assert!(SystemArchive::from_checkpoint(RESUME[case]).is_none());
                continue;
            }
            let saved = saved.unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_MULTI_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir).join(format!("archive-multi-resume-{case}.json")),
                    &saved,
                )
                .unwrap();
            }
            for checkpoint in [RESUME[case], &saved] {
                assert!(SystemArchive::parse(checkpoint).is_none());
                let mut restored = SystemArchive::from_checkpoint(checkpoint)
                    .unwrap()
                    .simulation()
                    .unwrap();
                assert_eq!(restored.torque(0), Some(0.));
                assert_eq!(restored.torque(1), Some(0.));
                for i in 5..=8 {
                    restored.step(DT).unwrap();
                    compare(&restored, case, true, i);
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
