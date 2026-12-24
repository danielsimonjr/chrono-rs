//! Rolling chassis replay from src/tests/rust/fmi-drive.sh BUILD OUT --vehicle.
use chrono_rs::fmi2::{vehicle_variables, Phase, VehicleDrive};

fn outputs(d: &VehicleDrive) -> Vec<f64> {
    (39..106).map(|id| d.get_real(id).unwrap()).collect()
}

#[test]
fn steering_reversal_with_asymmetric_world_loads() {
    let mut d = VehicleDrive::instantiate_vehicle();
    // FMU_WheeledVehicle.h:69-70: a co-simulation unit without model exchange.
    assert!(d.is_cosimulation_available() && !d.is_modelexchange_available());
    let names = vehicle_variables();
    assert_eq!(names.len(), 106);
    assert_eq!(names[3], "wheel_FL.point.x");
    assert_eq!(names[38], "wheel_RR.moment.z");
    assert_eq!(names[39], "driveshaft_speed");
    assert_eq!(names[53], "ref_frame.rot_dt.e3");
    assert_eq!(names[105], "wheel_RR.ang_vel.z");
    let initial = outputs(&d);
    d.setup_experiment(0., Some(0.088)).unwrap();
    d.enter_initialization_mode().unwrap();
    d.exit_initialization_mode().unwrap();
    assert_eq!(outputs(&d), initial);

    let rows = include_str!("fmi-vehicle.csv").lines();
    assert_eq!(rows.clone().count(), 64);
    for (i, line) in rows.enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), names.len());
        let inputs: Vec<_> = (1..39).map(|id| (id, row[id as usize])).collect();
        d.set_real(&inputs).unwrap();
        d.do_step(d.time(), if i % 4 == 3 { 0.0025 } else { 0.001 })
            .unwrap();
        assert!((d.time() - row[0]).abs() < 1e-14);
        for (id, &expected) in row.iter().enumerate().skip(1) {
            let actual = d.get_real(id as u32).unwrap();
            assert!(
                (actual - expected).abs() < 1e-10,
                "step {i} {}: {actual} vs {expected}",
                names[id]
            );
        }
    }
    assert!(d.get_real(39).unwrap() < -1.); // drive reversed
    assert!(d.get_real(40).unwrap() > 0.); // chassis translated
    assert!(d.get_real(60).unwrap() > 0.006); // front wheel yawed
    d.terminate().unwrap();
    d.reset();
    assert_eq!(d.phase(), Phase::Instantiated);
    assert_eq!(outputs(&d), initial);
}

#[test]
fn held_loads_use_one_sample_and_rejected_steps_roll_back() {
    let mut d = VehicleDrive::instantiate_vehicle();
    assert!(d.get_real(106).is_none());
    assert!(d.set_real(&[(1, 5.), (2, -1.01)]).is_none());
    assert_eq!(d.get_real(1), Some(0.));
    assert!(d.set_real(&[(39, 0.)]).is_none());
    d.enter_initialization_mode().unwrap();
    d.exit_initialization_mode().unwrap();
    d.set_real(&[
        (1, 60.),
        (2, 1.),
        (3, 1.5),
        (4, 0.875),
        (6, 350.),
        (8, 2000.),
    ])
    .unwrap();
    let mut split = d.clone();
    d.do_step(0., 0.0025).unwrap();
    for h in [0.001, 0.001, 0.0005] {
        split.do_step(split.time(), h).unwrap();
    }
    // Sampling an absolute point after every substep changes the lever arm.
    assert_ne!(outputs(&d), outputs(&split));
    let mut split = d.clone();
    let before = outputs(&d);
    d.set_real(&[(3, f64::MAX)]).unwrap();
    assert!(d.do_step(d.time(), 0.001).is_none());
    assert_eq!(d.time(), 0.0025);
    assert_eq!(outputs(&d), before);
    d.set_real(&[(3, 1.5)]).unwrap();
    d.do_step(d.time(), 0.001).unwrap();
    split.do_step(split.time(), 0.001).unwrap();
    assert_eq!(outputs(&d), outputs(&split));
}
