//! Resume angle and mixed motor systems saved by ChArchiveOutJSON.
use chrono_rs::chrono_archive::SystemArchive;
#[path = "common/archive_angle.rs"]
mod fixture;
#[path = "common/archive_restart.rs"]
mod replay;
use fixture::{DT, MODELS};

const SAVED: [&str; 4] = [
    include_str!("archive-restart-0.json"),
    include_str!("archive-restart-1.json"),
    include_str!("archive-restart-2.json"),
    include_str!("archive-restart-3.json"),
];

#[test]
fn cpp_restart_and_repeated_live_exports() {
    replay::check_series(MODELS, SAVED, include_str!("archive-restart.csv"));
}

#[test]
fn restart_checks_the_signed_command_at_the_preceding_pose() {
    let checkpoint = SAVED[1].split_whitespace().collect::<String>();
    for (old, changed) in [
        (r#""rot_offset":0.0625"#, r#""rot_offset":0"#),
        (r#""m_ang_coeff":1.5"#, r#""m_ang_coeff":-1.5"#),
        (r#""m_y0":6.283185307179586"#, r#""m_y0":0"#),
        (
            r#""max_penetration_recovery_speed":0.375"#,
            r#""max_penetration_recovery_speed":0.6"#,
        ),
        (r#""mrot":-0."#, r#""mrot":0."#),
    ] {
        let altered = checkpoint.replacen(old, changed, 1);
        assert_ne!(checkpoint, altered);
        assert!(
            SystemArchive::from_checkpoint(&altered).is_none(),
            "accepted {changed}"
        );
    }
}

#[test]
fn variable_dt_and_ambiguous_turns() {
    let mut sim = SystemArchive::from_checkpoint(SAVED[2])
        .unwrap()
        .simulation()
        .unwrap();
    sim.step(DT / 2.).unwrap();
    let mut next = SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap())
        .unwrap()
        .simulation()
        .unwrap();
    sim.step(DT * 2.).unwrap();
    next.step(DT * 2.).unwrap();
    assert_eq!(sim.time(), next.time());
    for i in 0..2 {
        assert!((sim.torque(i).unwrap() - next.torque(i).unwrap()).abs() < 1e-10);
    }
    // A whole step over half a turn cannot be matched to Chrono's
    // nearest-turn counter, including after further short steps.
    let mut fast = SystemArchive::parse(MODELS[3])
        .unwrap()
        .simulation()
        .unwrap();
    fast.step(0.5).unwrap();
    assert!(fast.checkpoint_json().is_none());
    fast.step(DT).unwrap();
    assert!(fast.checkpoint_json().is_none());
}
