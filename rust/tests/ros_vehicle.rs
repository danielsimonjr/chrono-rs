//! Replay ChROSHandler, LaserScan CDR, DriverInputs callback and ChDriver setters.
use chrono_rs::{
    driving::Simulation,
    lidar::{Lidar, Return},
    math::{Frame, Vec3},
    physics::{Body, System},
    ros::{BridgeError, ScanConfig, VehicleBridge},
    vehicle::Vehicle,
};

fn config() -> ScanConfig {
    ScanConfig {
        frame_id: "front/lidar".into(),
        width: 5,
        horizontal_fov: 2.3,
        max_distance: 80.5,
        sensor_rate: 200.,
        publish_rate: 0.,
    }
}

#[test]
fn handler_order_and_exact_scan_packets() {
    let mut rows = include_str!("ros-vehicle.csv").lines();
    for case in 0..2 {
        let (scan, driver) = if case == 0 {
            (
                ScanConfig {
                    publish_rate: 100.,
                    ..config()
                },
                75.,
            )
        } else {
            (
                ScanConfig {
                    frame_id: "μ".into(),
                    ..config()
                },
                0.,
            )
        };
        let mut bridge = VehicleBridge::new(scan, driver).unwrap();
        let mut id = None;
        for step in 1..=24 {
            let mut fields = rows.next().unwrap().split(',');
            let h: Vec<f64> = fields
                .by_ref()
                .take(12)
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(h[..2], [case as f64, step as f64]);
            if h[4] == 1. && id.is_none() {
                id = Some(bridge.subscribe().unwrap());
            }
            if h[4] == 0. {
                if let Some(old) = id.take() {
                    bridge.unsubscribe(old).unwrap();
                }
            }
            for k in 0..h[6] as i32 {
                bridge
                    .publish_driver(
                        (step - 12) as f64 * 0.125 + k as f64,
                        (step % 6) as f64 * 0.25 - k as f64,
                        (step % 4) as f64 * 0.5 - k as f64,
                    )
                    .unwrap();
            }
            let row: [Return; 5] = std::array::from_fn(|j| Return {
                range: if j == 0 {
                    0.
                } else {
                    0.1 * step as f64 + 0.25 * j as f64
                },
                intensity: j as f64 / 8.,
                ..Return::default()
            });
            let state = bridge
                .update(h[2], h[3], (h[5] == 1.).then_some(&row))
                .unwrap();
            let inputs = state.inputs;
            assert_eq!(
                h[7..],
                [
                    state.scan_ticks as f64,
                    state.driver_ticks as f64,
                    inputs.steering,
                    inputs.throttle,
                    inputs.brake
                ]
            );
            let expected: Vec<u8> = fields.map(|v| v.parse().unwrap()).collect();
            assert_eq!(state.published, !expected.is_empty());
            if let Some(id) = id {
                let bytes = bridge.receive(id).unwrap();
                assert_eq!(bytes.as_deref().unwrap_or_default(), expected);
                assert!(bridge.receive(id).unwrap().is_none());
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn real_lidar_two_subscribers_vehicle_control_and_shutdown() {
    let mut scene = System::default();
    let mut sphere = Body::new(1., Vec3::X * 5.).unwrap();
    sphere.radius = 1.;
    scene.add_body(sphere);
    let row = Lidar::new(5, 1, 2.3, 0., 0., 0., 80.5)
        .unwrap()
        .scan(&scene, Frame::IDENTITY, None)
        .unwrap();
    let mut vehicle = Simulation::default();
    vehicle.vehicle = Vehicle::new(Vec3::ZERO, 0., 5.).unwrap();
    let mut bridge = VehicleBridge::new(config(), 0.).unwrap();
    assert!(!bridge.update(0., 0., Some(&row)).unwrap().published);
    let fast = bridge.subscribe().unwrap();
    let slow = bridge.subscribe().unwrap();
    assert!(bridge.receive(fast).unwrap().is_none());
    bridge.publish_driver(2., 0.5, 0.).unwrap();
    assert!(bridge.publish_driver(0., f64::NAN, 0.).is_err());
    assert!(bridge.update(0., 1., Some(&row[..4])).is_err());
    for step in 1..=8 {
        let state = bridge.update(step as f64, 0.001, Some(&row)).unwrap();
        assert_eq!(state.driver_ticks, step + 1);
        assert_eq!(state.inputs.steering, 1.);
        vehicle.step(0.001, Some(state.inputs)).unwrap();
        let cdr = bridge.receive(fast).unwrap().unwrap();
        assert_eq!(cdr[4..8], (step as u32).to_le_bytes());
        // Encapsulation, stamp, string size and 12-byte frame, metadata, count.
        assert_eq!(cdr[68..72], 4_f32.to_le_bytes());
    }
    assert_ne!(vehicle.vehicle.yaw_rate, 0.);
    for step in 4_u32..=8 {
        assert_eq!(
            bridge.receive(slow).unwrap().unwrap()[4..8],
            step.to_le_bytes()
        );
    }
    assert!(bridge.receive(slow).unwrap().is_none());
    bridge.unsubscribe(slow).unwrap();
    assert_eq!(bridge.receive(slow), Err(BridgeError::InvalidSubscription));
    for _ in 0..7 {
        bridge.subscribe().unwrap();
    }
    assert_eq!(bridge.subscribe(), Err(BridgeError::Capacity));
    bridge.shutdown();
    assert_eq!(bridge.receive(fast), Err(BridgeError::Closed));
    assert_eq!(bridge.update(1., 0., None), Err(BridgeError::Closed));
    assert_eq!(bridge.publish_driver(0., 0., 0.), Err(BridgeError::Closed));
}

#[test]
fn a_full_turn_lidar_field_of_view_is_accepted_as_chrono_stores_it() {
    // ChLidarSensor keeps the field of view as a float, so one full turn
    // reaches the handler as 6.2831854820251465, a little above TAU.
    let turn = std::f64::consts::TAU as f32 as f64;
    assert_eq!(turn, 6.2831854820251465);
    for (fov, accepted) in [
        (turn, true),
        (std::f64::consts::TAU, true),
        (6.2831858, false),
        (-1e-9, false),
    ] {
        let scan = ScanConfig {
            horizontal_fov: fov,
            ..config()
        };
        assert_eq!(VehicleBridge::new(scan, 0.).is_some(), accepted, "{fov}");
    }
}
