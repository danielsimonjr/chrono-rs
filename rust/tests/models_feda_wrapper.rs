//! Constructor defaults, selections and wrapper forwarding in FEDA.cpp.
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    vehicle_core::DriverCommands,
    vehicle_models::{
        feda::WRAPPER_TIRE_PRESSURE,
        wrapper::{BrakeType, TireKind, VehicleModel},
    },
};

#[test]
fn feda_wrapper() {
    let mut model = VehicleModel::new("FEDA").unwrap();
    let parts = model.parts().unwrap();
    assert_eq!(parts.vehicle, "FEDA_Vehicle");
    assert_eq!(parts.engine, Some("FEDA_EngineSimpleMap"));
    assert_eq!(
        parts.transmission,
        Some("FEDA_AutomaticTransmissionSimpleMap")
    );
    assert_eq!(parts.tire, "FEDA_RigidTire");
    assert_eq!(model.options().tire_pressure, WRAPPER_TIRE_PRESSURE);
    assert_eq!(model.feda_settings(), Some((1, 1)));
    assert!(!model.set_ride_height(3));
    assert!(!model.set_damper_mode(0));
    assert_eq!(model.feda_settings(), Some((1, 1)));
    for (height, mode, brake) in [
        (1, 1, BrakeType::Simple),
        (0, 2, BrakeType::Shafts),
        (2, 3, BrakeType::Simple),
    ] {
        assert!(model.set_ride_height(height));
        assert!(model.set_damper_mode(mode));
        model.set_brake_type(brake);
        model.set_tire_type(TireKind::TMeasy);
        let mut car = model.initialize().unwrap();
        assert!(car.mass().unwrap() > 0.);
        let n = (0..car.world.spring_count())
            .filter_map(|i| car.world.spring_states(i))
            .filter(|state| state.len() == 2)
            .count();
        assert_eq!(n, if mode == 1 { 4 } else { 0 });
        for axle in 0..2 {
            for side in 0..2 {
                assert!(car
                    .vehicle
                    .shock_query(&car.world, axle, side)
                    .unwrap()
                    .force
                    .is_finite());
                assert!(
                    car.vehicle
                        .spring_query(&car.world, axle, side)
                        .unwrap()
                        .length
                        > 0.
                );
            }
        }
        car.synchronize(&DriverCommands::default()).unwrap();
        car.advance(1e-3).unwrap();
        assert!(car.ref_frame().is_some());
    }
}

#[test]
fn feda_options_and_visuals() {
    use chrono_rs::{
        math::{Frame, Quat, Vec3},
        mbs_yaml::utils::VisualizationType::Primitives,
        physics::contact_material::ContactMethod,
        terrain::DiscMethod,
        vehicle_models::wrapper::{
            ChassisCollision, EngineKind, TransmissionKind, VehicleVisualization,
        },
    };
    let mut model = VehicleModel::new("FEDA").unwrap();
    model.set_contact_method(ContactMethod::Smc);
    model.set_chassis_fixed(true);
    model.set_chassis_collision_type(ChassisCollision::Primitives);
    model.set_engine_type(EngineKind::SimpleMap);
    model.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    model.set_tire_type(TireKind::TMeasy);
    model.set_tire_collision_type(DiscMethod::FourPoints);
    assert!(model.set_tire_pressure(400000.));
    assert!(model.set_tire_step_size(0.0005));
    assert!(model.set_init_position(Frame {
        position: Vec3::new(1., 2., 1.),
        rotation: Quat::IDENTITY
    }));
    assert!(model.set_init_fwd_vel(2.));
    assert!(model.set_init_wheel_ang_vel([4.; 4]));
    assert!(model.set_aerodynamic_drag(0.5, 3., 1.2));
    let mut car = model.initialize().unwrap();
    assert!(car.world.body(car.chassis_body()).unwrap().fixed);
    car.lock_axle_differential(None, true).unwrap();
    let vis = VehicleVisualization {
        chassis: Primitives,
        suspension: Primitives,
        steering: Primitives,
        wheel: Primitives,
        tire: Primitives,
        ..Default::default()
    };
    let shapes = model.visual_shapes(&car.world, &car.vehicle, vis).unwrap();
    assert!(!shapes.bodies.is_empty());
    assert!(car.vehicle.constraint_violations(&car.world).is_some());
}

// Variant 3 of models-powertrain.sh prescribes the FEDA driveshaft speed.
// Keep the wrapper installed and synchronize without integrating the chassis.
#[test]
fn feda_installed_transmission_matches_cpp() {
    use chrono_rs::powertrain::DriveMode;
    let modes = [DriveMode::Forward, DriveMode::Neutral, DriveMode::Reverse];
    for (csv, count) in [
        (include_str!("models-powertrain.csv"), 356),
        (include_str!("models-powertrain-shift.csv"), 48),
    ] {
        let mut model = VehicleModel::new("FEDA").unwrap();
        model.set_tire_type(TireKind::TMeasy);
        let mut car = model.initialize().unwrap();
        let drive = car.vehicle.car.line.drive;
        let mut driver = DriverCommands::default();
        let mut seen = 0;
        for line in csv.lines().filter(|s| s.starts_with("3,")) {
            let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            assert_eq!(row.len(), 10);
            assert_eq!(row[1], f64::from(seen));
            let mode = modes[row[2] as usize];
            car.vehicle.set_drive_mode(&mut car.train, mode).unwrap();
            car.train.shafts[drive].speed = row[4];
            assert!(driver.set_throttle(row[3]));
            car.synchronize(&driver).unwrap();
            let q = car.vehicle.simple_powertrain().unwrap().queries();
            assert_eq!(q.gear, row[5] as i32, "{line}");
            let actual = [
                q.gear_ratio,
                q.motorshaft_speed,
                q.motorshaft_torque,
                q.driveshaft_torque,
            ];
            for (a, &b) in actual.into_iter().zip(&row[6..]) {
                assert!(
                    (a - b).abs() < 1e-11 * b.abs().max(1.),
                    "{a} vs {b} in {line}"
                );
            }
            seen += 1;
        }
        assert_eq!(seen, count);
    }
}

#[test]
fn tire_collision_on_every_feda_wheel() {
    use chrono_rs::{
        coupled::Couplings, math::Vec3, physics::System, shaft::checkpoint::Train,
        terrain::DiscMethod,
    };

    for tire in [TireKind::TMeasy, TireKind::TMsimple, TireKind::Pac02] {
        for selected in [
            None,
            Some(DiscMethod::Single),
            Some(DiscMethod::FourPoints),
            Some(DiscMethod::Envelope),
        ] {
            for archived in [false, true] {
                let mut model = VehicleModel::new("FEDA").unwrap();
                model.set_tire_type(tire);
                model.set_compiled_quirks(archived);
                if let Some(method) = selected {
                    model.set_tire_collision_type(method);
                }
                let expected = if archived && tire == TireKind::TMeasy {
                    DiscMethod::Single
                } else {
                    selected.unwrap_or(DiscMethod::Single)
                };
                let check = |world: &System, wheels: Vec<usize>| {
                    assert_eq!(wheels.len(), 4);
                    for wheel in wheels {
                        assert_eq!(world.wheel_disc_method(wheel), Some(expected));
                    }
                };
                let owned = model.initialize().unwrap();
                check(&owned.world, owned.vehicle.wheels().collect());
                let mut world = System::new(-9.81 * Vec3::Z);
                let (mut train, mut links) = (Train::default(), Couplings::default());
                let external = model
                    .initialize_in(&mut world, &mut train, &mut links)
                    .unwrap();
                check(&world, external.wheels().collect());
            }
        }
    }
}

#[test]
fn feda_rolling_gear_changes() {
    use chrono_rs::{
        math::{Frame, Quat, Vec3},
        physics::BbContactSettings,
        terrain::Terrain,
    };

    let mut model = VehicleModel::new("FEDA").unwrap();
    // The C++ rolling start gives the chassis the specified translation.
    model.set_compiled_quirks(true);
    model.set_tire_type(TireKind::TMeasy);
    assert!(model.set_init_position(Frame::new(Vec3::new(0., 0., 0.48), Quat::IDENTITY)));
    assert!(model.set_init_fwd_vel(6.));
    assert!(model.set_init_wheel_ang_vel([12.; 4]));
    let mut car = model.initialize().unwrap();
    assert!(car.world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 1500,
        ..Default::default()
    }));
    *car.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut driver = DriverCommands::default();

    // Absolute bounds by column, from the two replays documented in README.md.
    let bounds = [
        0., 1e-14, 0.00021, 0.00022, 0.00072, 0.0041, 0.027, 0.027, 0.027, 0.027, 0., 0.33, 4.1,
        1e-9,
    ];
    let trace = include_str!("models-feda-rolling.csv");
    assert_eq!(trace.lines().count(), 101);
    for (i, line) in trace.lines().enumerate() {
        let reference: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let q = car.vehicle.simple_powertrain().unwrap().queries();
        let p = car.ref_frame().unwrap().frame.position;
        let [fl, fr, rl, rr] = car.vehicle.spindle_omegas(&car.train).unwrap();
        let actual = [
            i as f64,
            car.world.time(),
            p.x,
            p.y,
            p.z,
            car.vehicle.speed(&car.world).unwrap(),
            fl,
            fr,
            rl,
            rr,
            q.gear as f64,
            q.motorshaft_speed,
            q.driveshaft_torque,
            car.mass().unwrap(),
        ];
        assert_eq!(reference.len(), actual.len());
        assert_eq!(
            reference[10],
            match i {
                0..=1 | 3..=8 => 1.,
                2 | 9..=24 => 2.,
                _ => 3.,
            }
        );
        for (col, value) in actual.into_iter().enumerate() {
            assert!(
                (value - reference[col]).abs() <= bounds[col],
                "step {i} column {col}: {value} vs C++ {} (limit {})",
                reference[col],
                bounds[col]
            );
        }
        if i < 100 {
            assert!(driver.set_throttle(if i < 50 { 0.4 } else { 0.8 }));
            car.synchronize(&driver).unwrap();
            car.advance(1e-3).unwrap();
        }
    }
}
