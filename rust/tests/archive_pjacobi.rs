use chrono_rs::chrono_archive::{Simulation, SystemArchive};

const DT: f64 = 1. / 128.;
const INITIAL: [&str; 3] = [
    include_str!("archive-pjacobi-0.json"),
    include_str!("archive-pjacobi-1.json"),
    include_str!("archive-pjacobi-2.json"),
];
const RESUME: [&str; 2] = [
    include_str!("archive-pjacobi-resume-0.json"),
    include_str!("archive-pjacobi-resume-1.json"),
];

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize) {
    let line = 12 * case + if restart { 8 + step - 5 } else { step - 1 };
    let row: Vec<f64> = include_str!("archive-pjacobi.csv")
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse().unwrap())
        .collect();
    assert_eq!(row.len(), 32);
    assert_eq!(
        row[..4],
        [
            case as f64,
            u8::from(restart) as f64,
            step as f64,
            sim.time()
        ]
    );
    let mut state = Vec::new();
    for b in &sim.bodies()[1..] {
        let p = b.position;
        let q = b.orientation;
        let v = b.velocity;
        let w = b.angular_velocity;
        state.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    state.extend([sim.torque(0).unwrap(), sim.torque(1).unwrap()]);
    assert_eq!(state.len(), 28);
    for (field, (x, y)) in state.into_iter().zip(&row[4..]).enumerate() {
        assert!(
            (x - y).abs() < 1e-10,
            "case {case} restart {restart} step {step} field {field}: {x} vs {y}"
        );
    }
}

#[test]
fn live_and_restarted_jacobi_against_cpp() {
    assert_eq!(include_str!("archive-pjacobi.csv").lines().count(), 32);
    for (id, text) in INITIAL.iter().enumerate() {
        let mut sim = SystemArchive::parse(text).unwrap().simulation().unwrap();
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, id, false, step);
            if step == 4 {
                let saved = sim.checkpoint_json();
                if id == 2 {
                    // Two sweeps leave the center and command out of tolerance.
                    assert!(saved.is_none());
                    continue;
                }
                let saved = saved.unwrap();
                if let Some(dir) = std::env::var_os("ARCHIVE_PJACOBI_OUT") {
                    std::fs::write(
                        std::path::PathBuf::from(dir)
                            .join(format!("archive-pjacobi-resume-{id}.json")),
                        &saved,
                    )
                    .unwrap();
                }
                for checkpoint in [RESUME[id], &saved] {
                    assert!(SystemArchive::parse(checkpoint).is_none());
                    let mut restored = SystemArchive::from_checkpoint(checkpoint)
                        .unwrap()
                        .simulation()
                        .unwrap();
                    assert_eq!(restored.time(), 4. * DT);
                    assert_eq!(restored.torque(0), Some(0.));
                    assert!(restored.checkpoint_json().is_none());
                    for i in 5..=8 {
                        restored.step(DT).unwrap();
                        compare(&restored, id, true, i);
                    }
                }
            }
        }
    }
}

#[test]
fn pre_596_archive_replay_retains_historical_motor_reactions() {
    let mut sim = SystemArchive::parse(INITIAL[1])
        .unwrap()
        .simulation()
        .unwrap();
    // Original warm C++ run, before the correction to the initial impulse.
    for torque in [96., 72., 48., 24., 0., -24., -48., -72.] {
        sim.step_legacy_pjacobi(DT).unwrap();
        assert!((sim.torque(0).unwrap() - torque).abs() < 1e-10);
        assert!((sim.torque(1).unwrap() - 2. * torque).abs() < 1e-10);
    }
}

#[test]
fn warm_reactions_survive_rollback_without_accumulating() {
    let mut sim = SystemArchive::parse(INITIAL[1])
        .unwrap()
        .simulation()
        .unwrap();
    sim.step(DT).unwrap();
    let saved = sim.checkpoint_json().unwrap();
    assert!((sim.torque(0).unwrap() - 96.).abs() < 1e-10);
    assert!(sim.step(-DT).is_none());
    assert_eq!(sim.checkpoint_json().unwrap(), saved);
    let mut resumed = SystemArchive::from_checkpoint(&saved)
        .unwrap()
        .simulation()
        .unwrap();
    sim.step(2. * DT).unwrap();
    resumed.step(2. * DT).unwrap();
    assert!((sim.torque(0).unwrap() - resumed.torque(0).unwrap()).abs() < 1e-10);
}

#[test]
fn reject_unsupported_sweeps_and_model_types() {
    for (key, old, new) in [
        ("m_tolerance", "0", "0.001"),
        ("m_omega", "0.75", "2"),
        ("m_max_iterations", "28", "50001"),
        ("solver_type", "\"PJACOBI\"", "\"PSOR\""),
    ] {
        let bad = INITIAL[0].replace(
            &format!("\"{key}\"\t: {old}"),
            &format!("\"{key}\"\t: {new}"),
        );
        assert_ne!(bad, INITIAL[0]);
        assert!(SystemArchive::parse(&bad).is_none());
    }
    for model in [
        include_str!("archive-angle-0.json"),
        include_str!("archive-anchor-0.json"),
    ] {
        assert!(SystemArchive::parse(model).is_some());
        let bad = model
            .replace("ChSolverPSOR", "ChSolverPJacobi")
            .replace("\"PSOR\"", "\"PJACOBI\"");
        assert!(SystemArchive::parse(&bad).is_none());
    }
}
