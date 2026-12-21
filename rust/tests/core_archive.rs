//! Replay the JSON archives saved and loaded by the C++ archive demo.
use chrono_rs::{chrono_archive::SystemArchive, math::Vec3};
use std::f64::consts::PI;

const DT: f64 = 1. / 128.;
const ARCHIVES: [&str; 6] = [
    include_str!("core-archive-0.json"),
    include_str!("core-archive-1.json"),
    include_str!("core-archive-2.json"),
    include_str!("core-archive-3.json"),
    include_str!("core-archive-4.json"),
    include_str!("core-archive-5.json"),
];

#[test]
fn cpp_system_after_json_roundtrip() {
    let csv = include_str!("core-archive.csv");
    assert_eq!(csv.lines().count(), 112);
    let mut rows = csv.lines();
    for (case, src) in ARCHIVES.into_iter().enumerate() {
        let model = SystemArchive::parse(src).unwrap_or_else(|| panic!("read {case}"));
        let json = model.to_json().unwrap();
        let restored = SystemArchive::parse(&json).unwrap();
        assert_eq!(restored.to_json().unwrap(), json);
        assert_eq!(restored.body_ids(), model.body_ids());
        let count = if matches!(case, 2 | 3) { 2 } else { 1 };
        assert_eq!(model.motor_count(), count);
        assert_eq!(restored.body_ids().len(), count + 1);
        let law = restored.motor_ids(0).unwrap()[3];
        for i in 0..model.motor_count() {
            let ids = restored.motor_ids(i).unwrap();
            assert_eq!(model.motor_ids(i), Some(ids));
            assert_eq!(ids[1], model.body_ids()[0]);
            assert_eq!(ids[2], model.body_ids()[i + 1]);
            assert_eq!(ids[3], law);
        }
        if case < 3 {
            let speed = [PI, -1.75, 2.25][case];
            assert_eq!(restored.sample(law, 0.5), Some([speed, 0., 0., 0.]));
        }
        let mut system = restored.simulation().unwrap();
        for step in 1..=8 {
            // ChLinkMotorRotationSpeed samples the command at the incoming
            // clock. The shared ramp stops both rotors on step 5 and reverses.
            let time = f64::from(step - 1) * DT;
            assert_eq!(system.time(), time);
            let command = match case {
                0 => PI,
                1 => -1.75,
                2 => 2.25,
                3 => 1. - 32. * time,
                4 => 2. * (16. * PI * time - 0.25).sin() + 0.375,
                5 => 4. - time,
                _ => unreachable!(),
            };
            assert!((restored.sample(law, time).unwrap()[0] - command).abs() < 1e-12);
            system.step(DT).unwrap();
            assert_eq!(system.time(), time + DT);
            let axis = if matches!(case, 1 | 4) {
                Vec3::X
            } else {
                Vec3::Z
            };
            for rotor in &system.bodies()[1..] {
                let relative = system.bodies()[0].angular_velocity - rotor.angular_velocity;
                assert!(
                    (relative - axis * command).norm() < 1e-10,
                    "case {case} step {step}"
                );
            }
            for (j, body) in system.bodies().iter().enumerate() {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 19);
                assert_eq!(
                    row[..4],
                    [case as f64, f64::from(step), j as f64, system.time()]
                );
                let p = body.position;
                let q = body.orientation;
                let v = body.velocity;
                let w = body.angular_velocity;
                let data = [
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
                    system.torque(0).unwrap(),
                    system.torque(1).unwrap_or(0.),
                ];
                for (k, (a, b)) in data.iter().zip(&row[4..]).enumerate() {
                    assert!(
                        (a - b).abs() < 1e-10,
                        "case {case} step {step} body {j} field {k}: {a} vs {b}"
                    );
                }
            }
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn singular_second_motor_preserves_the_last_successful_step() {
    // Replace only the second speed command by the shared constant divided
    // by 1 - 128t. It starts finite and fails after the first loaded step.
    let src = ARCHIVES[2].split_whitespace().collect::<String>();
    let modified = src.replacen(
        r#""m_func":{"_type":"ChFunctionConst","_reference_ID":1000000005}"#,
        r#""m_func":{
            "_type":"ChFunctionOperator","_object_ID":10,"_version_ChFunctionOperator":0,
            "operation_type":"DIV",
            "m_first_fun":{"_type":"ChFunctionConst","_reference_ID":1000000005},
            "m_second_fun":{"_type":"ChFunctionRamp","_object_ID":11,
                "_version_ChFunctionRamp":0,"m_y0":1,"m_ang_coeff":-128}
        }"#,
        1,
    );
    let model = SystemArchive::parse(&modified).unwrap();
    assert_eq!(model.motor_ids(1).unwrap()[3], 10);
    assert_eq!(model.sample(10, 0.).unwrap()[0], 2.25);
    assert!(model.sample(10, DT).is_none());
    let mut system = model.simulation().unwrap();
    system.step(DT).unwrap();
    let frames: Vec<_> = system
        .bodies()
        .iter()
        .map(|body| body.moving_frame())
        .collect();
    let torques = [0, 1].map(|i| system.torque(i).unwrap());
    assert!(torques.iter().all(|t| t.abs() > 1.));
    assert!(system.step(DT).is_none());
    assert_eq!(system.time(), DT);
    assert_eq!(system.bodies().len(), frames.len());
    for (body, frame) in system.bodies().iter().zip(frames) {
        assert_eq!(body.moving_frame(), frame);
    }
    assert_eq!([0, 1].map(|i| system.torque(i).unwrap()), torques);
}

#[test]
fn edits_are_shared_and_independent_of_live_simulation() {
    let mut model = SystemArchive::parse(ARCHIVES[2]).unwrap();
    let [motor, base, first, id] = model.motor_ids(0).unwrap();
    assert_eq!(model.motor_ids(1).unwrap()[3], id);
    let before = model.to_json().unwrap();
    let mut original = model.simulation().unwrap();
    for bad in [motor, base, first, 0, u32::MAX] {
        assert!(!model.set_constant(bad, 1.));
    }
    assert!(!model.set_constant(id, f64::NAN));
    assert_eq!(before, model.to_json().unwrap());
    assert!(model.set_constant(id, -3.));
    let edited = SystemArchive::parse(&model.to_json().unwrap()).unwrap();
    let mut updated = edited.simulation().unwrap();
    original.step(1. / 128.).unwrap();
    updated.step(1. / 128.).unwrap();
    for i in 1..=2 {
        assert!((original.bodies()[i].angular_velocity.z + 2.25).abs() < 1e-12);
        assert!((updated.bodies()[i].angular_velocity.z - 3.).abs() < 1e-12);
    }
}

#[test]
fn marker_quaternions_must_agree_in_sign() {
    let s = ARCHIVES[0].split_whitespace().collect::<String>();
    let (before, second) = s.split_once(r#""m_frame2":"#).unwrap();
    let flip = |frame: &str| frame.replacen(r#""e0":1,"#, r#""e0":-1,"#, 1);
    let opposed = format!(r#"{before}"m_frame2":{}"#, flip(second));
    // Chrono uses the signed relative quaternion for the motor Jacobian.
    assert!(SystemArchive::parse(&opposed).is_none());
    let (head, first) = opposed.split_once(r#""m_frame1":"#).unwrap();
    let matching = format!(r#"{head}"m_frame1":{}"#, flip(first));
    assert!(SystemArchive::parse(&matching).is_some());
}

#[test]
fn reject_unsupported_versions_records_and_references() {
    let s = ARCHIVES[0].split_whitespace().collect::<String>();
    for (pattern, invalid) in [
        (r#""_version_ChSystemNSC":0"#, r#""_version_ChSystemNSC":1"#),
        (r#""_version_ChBody":0,"#, ""),
        ("_version_ChFunctionConst", "_version_UnknownLaw"),
        (r#""_object_ID":1000000002"#, r#""_object_ID":1000000001"#),
        (r#""_reference_ID":1000000001"#, r#""_reference_ID":123"#),
        (
            r#""_reference_ID":1000000001"#,
            r#""_reference_ID":1000000004"#,
        ),
        (
            r#""_reference_ID":1000000002"#,
            r#""_reference_ID":1000000001"#,
        ),
        (r#""collide":false"#, r#""collide":true"#),
        ("ChSolverPSOR", "ChSolverAPGD"),
        (r#""mass":1"#, r#""mass":-1"#),
        (r#""c_z":true"#, r#""c_z":false"#),
        (r#""m_constant":"#, r#""m_constant":1,"m_constant":"#),
        (r#""stepcount":0"#, r#""stepcount":1"#),
    ] {
        let broken = s.replacen(pattern, invalid, 1);
        assert_ne!(broken, s, "invalid test setup {pattern}");
        assert!(
            SystemArchive::parse(&broken).is_none(),
            "accepted {invalid}"
        );
    }
}

#[test]
fn require_versions_on_first_class_occurrence_and_bound_rewrites() {
    let src = ARCHIVES[0].split_whitespace().collect::<String>();
    let moved = src.replacen(r#""_version_ChBody":0,"#, "", 1).replacen(
        r#""sys":{"#,
        r#""sys":{"_version_ChBody":0,"#,
        1,
    );
    assert_ne!(moved, src);
    assert!(SystemArchive::parse(&moved).is_none());
    let oversized = src.replacen("_obj_1", &r"\n".repeat(800_000), 1);
    assert!(oversized.len() < 4 * 1024 * 1024);
    assert!(SystemArchive::parse(&oversized).is_none());
}
