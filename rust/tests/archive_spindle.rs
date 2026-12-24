//! Archived rotation motors with CYLINDRICAL, OLDHAM and FREE spindles, from archive-spindle.sh.
use chrono_rs::chrono_archive::{MotorKind, Simulation, SystemArchive};

const DT: f64 = 1. / 128.;
const INITIAL: [&str; 10] = [
    include_str!("archive-spindle-0.json"),
    include_str!("archive-spindle-1.json"),
    include_str!("archive-spindle-2.json"),
    include_str!("archive-spindle-3.json"),
    include_str!("archive-spindle-4.json"),
    include_str!("archive-spindle-5.json"),
    include_str!("archive-spindle-6.json"),
    include_str!("archive-spindle-7.json"),
    include_str!("archive-spindle-8.json"),
    include_str!("archive-spindle-9.json"),
];
const RESUME: [&str; 10] = [
    include_str!("archive-spindle-resume-0.json"),
    include_str!("archive-spindle-resume-1.json"),
    include_str!("archive-spindle-resume-2.json"),
    include_str!("archive-spindle-resume-3.json"),
    include_str!("archive-spindle-resume-4.json"),
    include_str!("archive-spindle-resume-5.json"),
    include_str!("archive-spindle-resume-6.json"),
    include_str!("archive-spindle-resume-7.json"),
    include_str!("archive-spindle-resume-8.json"),
    include_str!("archive-spindle-resume-9.json"),
];

/// A number of the first motor record.
fn field(text: &str, key: &str) -> f64 {
    let at = text.find(&format!("\"{key}\"")).unwrap();
    let value = text[at..].split_once(':').unwrap().1;
    let end = value.find([',', '}']).unwrap();
    value[..end].trim().parse().unwrap()
}

/// Largest errors of the state and of the torque, force and moment.
fn compare(sim: &Simulation, row: &[f64], worst: &mut [f64; 2]) {
    assert_eq!(row.len(), 39);
    assert_eq!(sim.time(), row[3]);
    let mut note = |slot: usize, bound: f64, actual: f64, expected: f64| {
        let error = (actual - expected).abs();
        worst[slot] = worst[slot].max(error);
        assert!(error <= bound, "{:?}: {actual} {expected}", &row[..3]);
    };
    let bodies = [&sim.bodies()[1], sim.bodies().last().unwrap()];
    for (body, expected) in bodies.into_iter().zip(row[4..30].chunks(13)) {
        let (p, q, v, w) = (
            body.position,
            body.orientation,
            body.velocity,
            body.angular_velocity,
        );
        let state = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ];
        for (actual, expected) in state.into_iter().zip(expected) {
            note(0, 1e-12, actual, *expected);
        }
    }
    note(1, 1e-9, sim.torque(0).unwrap(), row[30]);
    if let Some(state) = sim.torque_motor_state(0) {
        note(0, 1e-12, state.angle, row[31]);
        note(0, 1e-12, state.speed, row[32]);
        let (f, t) = (state.reaction.force, state.reaction.torque);
        for (actual, expected) in [f.x, f.y, f.z, t.x, t.y, t.z].into_iter().zip(&row[33..]) {
            note(1, 1e-9, actual, *expected);
        }
    }
}

#[test]
fn every_spindle_matches_chrono_before_and_after_a_restart() {
    let rows: Vec<Vec<f64>> = include_str!("archive-spindle.csv")
        .lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 240);
    let mut worst = [0.; 2];
    for (case, rows) in rows.chunks(24).enumerate() {
        let archive = SystemArchive::parse(INITIAL[case]).unwrap();
        let kinds = [MotorKind::Speed, MotorKind::Angle, MotorKind::Torque];
        assert_eq!(archive.motor_kind(0), Some(kinds[case % 9 / 3]));
        let mut sim = archive.simulation().unwrap();
        for row in &rows[..8] {
            sim.step(DT).unwrap();
            compare(&sim, row, &mut worst);
        }
        let saved = sim.checkpoint_json().unwrap();
        let (angle, expected) = (field(&saved, "mrot"), field(RESUME[case], "mrot"));
        assert!(
            (angle - expected).abs() < 1e-12,
            "{case}: {angle} {expected}"
        );
        for row in &rows[8..16] {
            sim.step(DT).unwrap();
            compare(&sim, row, &mut worst);
        }
        for text in [RESUME[case], &saved] {
            let archive = SystemArchive::from_checkpoint(text).unwrap();
            // A restored archive exports and loads again.
            let again = SystemArchive::from_checkpoint(&archive.to_json().unwrap()).unwrap();
            let mut sim = again.simulation().unwrap();
            for row in &rows[16..] {
                sim.step(DT).unwrap();
                compare(&sim, row, &mut worst);
            }
        }
    }
    println!("state {:e}, reaction {:e}", worst[0], worst[1]);
}

#[test]
fn inconsistent_spindles_and_states_are_rejected() {
    let compact = |s: &str| s.split_whitespace().collect::<String>();
    let edit = |s: &str, from: &str, to: &str| {
        let text = compact(s);
        let edited = text.replacen(from, to, 1);
        assert_ne!(edited, text);
        edited
    };
    // A mask that SetSpindleConstraint cannot make: only one tilt is locked.
    for (from, to) in [
        (r#""c_rx":true"#, r#""c_rx":false"#),
        (r#""c_y":true"#, r#""c_y":false"#),
    ] {
        assert!(SystemArchive::parse(&edit(INITIAL[0], from, to)).is_none());
    }
    // The saved motion slides along the axis, so a revolute spindle cannot have made it.
    assert!(
        SystemArchive::from_checkpoint(&edit(RESUME[0], r#""c_z":false"#, r#""c_z":true"#))
            .is_none()
    );
    // The saved offset of a speed motor is zero or the recovered twist.
    for case in [0, 2] {
        let wrong = edit(RESUME[case], r#""rot_offset":0"#, r#""rot_offset":0.0625"#);
        assert!(SystemArchive::from_checkpoint(&wrong).is_none());
    }
}

/// Restarts check the saved motion against the rows that the spindle keeps, and only against those. The incoming pose
/// comes from the saved velocity, so a changed velocity alone is a different past and not a contradiction.
#[test]
fn restarts_check_the_rows_of_the_spindle() {
    // Move the marker of the ground along X, which has a component across the oblique axis.
    let shift = |case: usize| {
        let text = RESUME[case].split_whitespace().collect::<String>();
        let pose = text.find(r#""m_frame2""#).unwrap();
        let start = pose + text[pose..].find(r#""x":"#).unwrap() + 4;
        let end = start + text[start..].find(',').unwrap();
        let x = text[start..end].parse::<f64>().unwrap() + 1e-6;
        SystemArchive::from_checkpoint(&format!("{}{x:e}{}", &text[..start], &text[end..]))
    };
    // CYLINDRICAL holds this direction. OLDHAM and FREE leave it open.
    for (case, open) in [(0, false), (1, true), (2, true), (3, false), (4, true)] {
        assert_eq!(shift(case).is_some(), open, "case {case}");
    }
    // The motor row refuses a command that cannot have made the saved spin.
    for (case, slope) in [(1, "24"), (4, "2.5"), (5, "2.5")] {
        let text = RESUME[case].split_whitespace().collect::<String>();
        let key = format!("\"m_ang_coeff\":{slope}");
        let edited = text.replacen(&key, &format!("{key}001"), 1);
        assert_ne!(edited, text);
        // 24001 or 2.5001.
        assert!(
            SystemArchive::from_checkpoint(&edited).is_none(),
            "case {case}"
        );
    }
}
