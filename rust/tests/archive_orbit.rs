//! ChSystemNSC::DoStepDynamics on archived single-motor settings.
use chrono_rs::chrono_archive::{Simulation, SystemArchive, SystemSettingsArchive};

const DT: f64 = 1. / 128.;
const INITIAL: [&str; 8] = [
    include_str!("archive-orbit-0.json"),
    include_str!("archive-orbit-1.json"),
    include_str!("archive-orbit-2.json"),
    include_str!("archive-orbit-3.json"),
    include_str!("archive-orbit-4.json"),
    include_str!("archive-orbit-5.json"),
    include_str!("archive-orbit-6.json"),
    include_str!("archive-orbit-7.json"),
];
const RESUME: [&str; 8] = [
    include_str!("archive-orbit-resume-0.json"),
    include_str!("archive-orbit-resume-1.json"),
    include_str!("archive-orbit-resume-2.json"),
    include_str!("archive-orbit-resume-3.json"),
    include_str!("archive-orbit-resume-4.json"),
    include_str!("archive-orbit-resume-5.json"),
    include_str!("archive-orbit-resume-6.json"),
    include_str!("archive-orbit-resume-7.json"),
];

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize) {
    let line = 8 * case + 4 * case.min(6) + if restart { 8 + step - 5 } else { step - 1 };
    let row: Vec<f64> = include_str!("archive-orbit.csv")
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse().unwrap())
        .collect();
    assert_eq!(row.len(), 18);
    assert_eq!(
        row[..4],
        [
            case as f64,
            u8::from(restart) as f64,
            step as f64,
            sim.time()
        ]
    );
    let b = &sim.bodies()[1 - case % 2];
    assert!(!b.fixed);
    let p = b.position;
    let q = b.orientation;
    let v = b.velocity;
    let w = b.angular_velocity;
    let state = [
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
        sim.torque(0).unwrap(),
    ];
    for (field, (x, y)) in state.into_iter().zip(&row[4..]).enumerate() {
        // The unpreconditioned warm BB line search is sensitive to roundoff.
        let tolerance = if case == 1 && field == 13 {
            1e-8
        } else {
            1e-10
        };
        assert!(
            (x - y).abs() < tolerance,
            "case {case} restart {restart} step {step} field {field}: {x} vs {y}"
        );
    }
}

#[test]
fn live_and_restored_orbits_against_cpp() {
    assert_eq!(include_str!("archive-orbit.csv").lines().count(), 88);
    for (id, text) in INITIAL.iter().enumerate() {
        let mut sim = SystemArchive::parse(text).unwrap().simulation().unwrap();
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, id, false, step);
            if step != 4 {
                continue;
            }
            // Displaced APGD runs reproduce the C++ stalls. Neither side
            // can resume these using the consistent checkpoint reader.
            let saved = sim.checkpoint_json();
            if id >= 6 {
                assert!(saved.is_none());
                assert!(SystemArchive::from_checkpoint(RESUME[id]).is_none());
                continue;
            }
            let saved = saved.unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_ORBIT_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir).join(format!("archive-orbit-resume-{id}.json")),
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
                let end = restored.checkpoint_json().unwrap();
                assert!(SystemArchive::from_checkpoint(&end).is_some());
            }
        }
    }
}

#[test]
fn enforce_budgets_and_accept_multi_motor_solvers() {
    for (idx, from, to) in [
        (0, "\"n_armijo\"\t: 5", "\"n_armijo\"\t: 1001"),
        (2, "\"rho_b\"\t: 1e-04", "\"rho_b\"\t: 0"),
        (
            4,
            "\"m_max_iterations\"\t: 128",
            "\"m_max_iterations\"\t: 10001",
        ),
    ] {
        let bad = INITIAL[idx].replace(from, to);
        assert_ne!(bad, INITIAL[idx]);
        assert!(SystemArchive::parse(&bad).is_none());
    }
    for text in [
        include_str!("archive-settings-0.json"),
        include_str!("archive-settings-1.json"),
        include_str!("archive-settings-2.json"),
    ] {
        // Remove the optional settings-only sibling records before
        // simulating both motors in the common solver.
        let (model, _) = text.split_once(",\n\t\"solver_ref\"").unwrap();
        let doc = format!("{model}}}");
        assert!(SystemSettingsArchive::from_json(&doc).is_some());
        assert!(SystemArchive::parse(&doc)
            .unwrap()
            .simulation()
            .unwrap()
            .step(DT)
            .is_some());
    }
}
