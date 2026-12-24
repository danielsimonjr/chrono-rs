//! Replay C++ rotor snapshots and compare two generations of live checkpoints.
use super::fixture::{check_step, DT};
use chrono_rs::chrono_archive::{MotorKind, Simulation, SystemArchive};

fn fields(json: &str, key: &str) -> Vec<f64> {
    json.split(&format!(r#""{key}":"#))
        .skip(1)
        .map(|tail| tail.split([',', '}']).next().unwrap().parse().unwrap())
        .collect()
}

fn resume(text: &str, step: i32, case: usize, initial: &str) -> Simulation {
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
    let original = SystemArchive::parse(initial).unwrap();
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
            MotorKind::Torque => unreachable!("these fixtures prescribe angle or speed"),
        }
        if case == 3 || (case == 1 && model.motor_kind(i) == Some(MotorKind::Speed)) {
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

pub fn check_series(models: [&str; 4], saved: [&str; 4], csv: &str) {
    let mut rows = csv.lines();
    for (case, (initial, text)) in models.into_iter().zip(saved).enumerate() {
        let mut resumed = resume(text, 112, case, initial);
        let mut continuous = SystemArchive::parse(initial).unwrap().simulation().unwrap();
        for _ in 0..112 {
            continuous.step(DT).unwrap();
        }
        let mut live = resume(&continuous.checkpoint_json().unwrap(), 112, case, initial);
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
                live = resume(&saved, step, case, initial);
            }
        }
    }
    assert!(rows.next().is_none());
}
