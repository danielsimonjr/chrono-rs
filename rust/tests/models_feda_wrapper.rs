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
