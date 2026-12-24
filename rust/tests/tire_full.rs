//! Full TMeasyTire JSON and measured-curve comparisons from tire-full.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{TMeasyModel, TMeasyTire, WheelSpec},
};

const FULL: &str = include_str!("../../data/vehicle/VW_microbus/json/van_TMeasyTireFull.json");
const ESTIMATED: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
const RIM: &str = r#"{"Type":"Wheel","Template":"Wheel","Mass":1,"Inertia":[1,1,1]}"#;

fn vertical(section: &str) -> String {
    let (start, rest) = FULL.split_once("\"Vertical\":").unwrap();
    let (_, end) = rest.split_once("\"Longitudinal\":").unwrap();
    format!(r#"{start}"Vertical":{section},"Longitudinal":{end}"#)
}

fn cases() -> [String; 3] {
    [
        FULL.to_owned(),
        vertical(r#"{"Nominal Vertical Force [N]":1900,"Maximum Vertical Force [N]":5700,
            "Vertical Tire Stiffness [N/m]":165000,"Tire Vertical Damping [Ns/m]":1801.74}"#),
        vertical(r#"{"Nominal Vertical Force [N]":1900,"Tire Vertical Damping [Ns/m]":1801.74,
            "Tire Spring Curve Data":[[0,0],[0.01,1100],[0.023,2450],[0.034,3900],[0.057,7020],[0.069,9040]],
            "Tire Bottoming Radius [m]":0.34,"Tire Bottoming Stiffness [N/m]":500000}"#)
            .replace("0.178, 0.19","0.165, 0.19"),
    ]
}

#[test]
fn prescribed_spindle_motion_matches_full_parameter_tmeasy() {
    let mut rows = include_str!("tire-full.csv").lines();
    let mut peak = [0_f64; 3];
    for (case, json) in cases().into_iter().enumerate() {
        let model = TMeasyModel::from_json(&json).unwrap();
        assert!(model.is_full());
        assert_eq!(model.vertical().nominal_load, 1900.);
        let mut world = System::new(Vec3::ZERO);
        let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
        let rim = WheelSpec::from_json(RIM).unwrap();
        let wheel = if case == 1 {
            let wheel = world.add_wheel(id, rim, 0., None).unwrap();
            assert!(world.tmeasy_model(wheel).is_none());
            world.fit_tmeasy(wheel, model.clone()).unwrap();
            wheel
        } else {
            world.add_tmeasy_wheel(id, rim, 0., model.clone()).unwrap()
        };
        assert_eq!(world.body(id).unwrap().mass(), 30.8);
        for step in 0..48 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 22);
            assert_eq!(&row[..2], &[case as f64, f64::from(step)]);
            let body = world.body_mut(id).unwrap();
            body.position = row[3] * Vec3::Z;
            body.orientation = Quat::from_axis_angle(Vec3::X, row[4]);
            let incoming = Vec3::new(row[5], row[6], row[7]);
            body.velocity = incoming;
            body.angular_velocity = body.orientation.rotate(row[8] * Vec3::Y);
            assert!(world.set_wheel_road(wheel, Vec3::ZERO, Vec3::Z, row[9]));
            let saved = world.checkpoint().unwrap();
            let k = world.tmeasy_kinematics(wheel).unwrap();
            let s = world.wheel_state(wheel).unwrap();
            let reported = world.tmeasy_reported_slip(wheel).unwrap();
            assert!((reported - row[11]).abs() < 1e-12);
            assert_eq!(world.checkpoint().unwrap(), saved);
            world = System::from_checkpoint(&saved).unwrap();
            assert_eq!(world.tmeasy_model(wheel), Some(&model));
            assert_eq!(world.wheel_state(wheel), Some(s));
            assert_eq!(world.tmeasy_reported_slip(wheel), Some(reported));
            assert_eq!(world.tmeasy_kinematics(wheel), Some(k));
            world.step(row[2]).unwrap();
            let f = s.force;
            let m = s.moment;
            let b = world.tmeasy_bristles(wheel).unwrap();
            let body = world.body(id).unwrap();
            assert!(((body.velocity - incoming) * body.mass() - f * row[2]).norm() < 1e-10);
            let actual = [
                k.effective_radius,
                k.longitudinal_slip,
                k.internal_slip,
                s.depth,
                f.x,
                f.y,
                f.z,
                m.x,
                m.y,
                m.z,
                b[0],
                b[1],
            ];
            for (i, (&value, &target)) in actual.iter().zip(&row[10..]).enumerate() {
                if i == 1 && !k.in_contact {
                    // ChTire projects onto the last contact frame when airborne.
                    // Preserve that raw value in the trace. Our public convention
                    // is zero when there is no valid ground contact frame.
                    assert_eq!(value, 0.);
                    assert_eq!(target != 0., matches!(step, 32 | 40));
                    continue;
                }
                let group = if i < 4 {
                    0
                } else if i < 10 {
                    1
                } else {
                    2
                };
                let error = (value - target).abs();
                peak[group] = peak[group].max(error);
                assert!(
                    error < [1e-12, 1e-9, 1e-13][group],
                    "case {case} step {step} field {i}: {value} vs {target}"
                );
            }
            match step {
                10 => assert!(k.in_contact && f == Vec3::ZERO),
                12 => assert!(!k.in_contact && b == [0.; 2]),
                44 => assert!(f.z > model.vertical().maximum_load),
                _ => {}
            }
        }
    }
    assert!(rows.next().is_none());
    println!("Full TMeasy peak errors (slip and geometry, wrench, bristles) {peak:?}");
}

#[test]
fn parameters_take_precedence_over_load_index_and_pressure() {
    let model = TMeasyModel::from_json(FULL).unwrap();
    assert!(TMeasyTire::from_json(FULL).is_none());
    let v = model.vertical();
    assert_eq!(v.bottom_radius, 0.396);
    assert_eq!(v.maximum_load, 6650.);
    assert_eq!(v.damping, 1801.74);
    for (x, y) in [(0.03, 2900.), (0.06, 6000.)] {
        assert!((v.stiffness[0] * x + v.stiffness[1] * x * x - y).abs() < 1e-10);
    }
    let renamed = FULL
        .replace("Vertical Tire Damping", "Tire Vertical Damping")
        .replace("200000", "180000")
        .replace("\"Load Index\": 86", "\"Load Index\": 12");
    assert_eq!(TMeasyModel::from_json(&renamed), Some(model));
    let linear = TMeasyModel::from_json(&cases()[1]).unwrap().vertical();
    assert_eq!(linear.stiffness, [165000., 0.]);
    assert_eq!(linear.bottom_stiffness, 825000.);
    assert_eq!(linear.bottom_radius, 0.1778 + 0.01);
    assert_eq!(linear.maximum_load, 5700.);
    let estimate = TMeasyTire::from_json(ESTIMATED).unwrap();
    let model = TMeasyModel::from_json(ESTIMATED).unwrap();
    assert!(!model.is_full());
    assert_eq!(model, TMeasyModel::from(estimate));
}

#[test]
fn invalid_full_parameters_never_fall_back_to_an_estimate() {
    for bad in [
        FULL.replace("1900", "-1900"),
        FULL.replace("1801.74", "-1"),
        FULL.replace("0.06, 6000", "0.03, 6000"),
        FULL.replace("0.06, 6000", "0.06, 6000, 9"),
        FULL.replace("0.178, 0.19", "0.178"),
        FULL.replace("0.66667, 0.66667", "0.1, 0.1"),
        FULL.replace("0.16337, 0.20355", "0, 0"),
        FULL.replace("1801.74", "1801.74, \"Tire Vertical Damping [Ns/m]\": 0"),
        FULL.replace("0.396", "-0.396"),
        FULL.replace("500000", "1e400"),
    ] {
        assert_ne!(bad, FULL);
        assert!(TMeasyModel::from_json(&bad).is_none());
    }
}
