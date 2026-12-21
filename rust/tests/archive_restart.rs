//! Resume angle and mixed motor systems saved by ChArchiveOutJSON.
use chrono_rs::chrono_archive::{MotorKind, Simulation, SystemArchive};
#[path = "common/archive_angle.rs"]
mod fixture;
use fixture::{check_step, DT, MODELS};

const SAVED: [&str; 4] = [
    include_str!("archive-restart-0.json"),
    include_str!("archive-restart-1.json"),
    include_str!("archive-restart-2.json"),
    include_str!("archive-restart-3.json"),
];

fn fields(json: &str, key: &str) -> Vec<f64> {
    json.split(&format!(r#""{key}":"#))
        .skip(1)
        .map(|tail| tail.split([',', '}']).next().unwrap().parse().unwrap())
        .collect()
}

fn resume(text: &str, step: i32, case: usize) -> Simulation {
    assert!(SystemArchive::parse(text).is_none());
    let mut model = SystemArchive::from_checkpoint(text).unwrap();
    let json = model.to_json().unwrap();
    assert_eq!(
        SystemArchive::from_checkpoint(&json)
            .unwrap()
            .to_json()
            .unwrap(),
        json
    );
    let original = SystemArchive::parse(MODELS[case]).unwrap();
    let offsets = fields(&original.to_json().unwrap(), "rot_offset");
    let saved_offsets = fields(&json, "rot_offset");
    let angles = fields(&json, "mrot");
    assert_eq!(model.body_ids(), original.body_ids());
    for i in 0..model.motor_count() {
        let ids = original.motor_ids(i).unwrap();
        assert_eq!(model.motor_ids(i), Some(ids));
        assert!(!model.set_constant(ids[3], -1.));
        match model.motor_kind(i).unwrap() {
            MotorKind::Speed => assert_eq!(saved_offsets[i], angles[i]),
            MotorKind::Angle => assert_eq!(saved_offsets[i], offsets[i]),
        }
        if case == 3 {
            assert!(angles[i] < -std::f64::consts::TAU);
        }
    }
    let sim = model.simulation().unwrap();
    assert_eq!(sim.time(), f64::from(step) * DT);
    assert!(sim.checkpoint_json().is_none());
    for i in 0..model.motor_count() {
        assert_eq!(sim.torque(i), Some(0.));
    }
    sim
}

#[test]
fn cpp_restart_and_repeated_live_exports() {
    let mut rows = include_str!("archive-restart.csv").lines();
    for (case, text) in SAVED.iter().enumerate() {
        let mut resumed = resume(text, 112, case);
        let mut continuous = SystemArchive::parse(MODELS[case])
            .unwrap()
            .simulation()
            .unwrap();
        for _ in 0..112 {
            continuous.step(DT).unwrap();
        }
        let mut live = resume(&continuous.checkpoint_json().unwrap(), 112, case);
        for step in 113..=124 {
            for model in [&mut resumed, &mut continuous] {
                model.step(DT).unwrap();
                check_step(model, case, step, &mut rows.clone());
            }
            live.step(DT).unwrap();
            check_step(&live, case, step, &mut rows);
            if step == 118 {
                let saved = live.checkpoint_json().unwrap();
                assert!(live.step(f64::NAN).is_none());
                assert_eq!(live.checkpoint_json().unwrap(), saved);
                live = resume(&saved, step, case);
            }
        }
    }
    assert!(rows.next().is_none());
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
