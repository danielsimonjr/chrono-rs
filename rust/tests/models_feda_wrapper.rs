//! Constructor defaults, selections and wrapper forwarding in FEDA.cpp.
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
