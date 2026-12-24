use chrono_rs::{
    curve::BezierCurve,
    driver::{DriverInputs, PathFollower},
    driving::{Driver, Simulation},
    math::Vec3,
    vehicle::Vehicle,
};

#[test]
fn iso_double_lane_change() {
    let mut sim = Simulation::default();
    sim.vehicle = Vehicle::new(Vec3::new(-50., -125., 0.1), 0., 6.).unwrap();
    let path = BezierCurve::parse(
        include_str!("../../data/vehicle/paths/ISO_double_lane_change.txt"),
        false,
    )
    .unwrap();
    sim.driver = Some(Driver::Follower(
        PathFollower::new(path, 6., 5., [0.5, 0., 0.], [0.4, 0., 0.]).unwrap(),
    ));
    let mut peak = f64::NEG_INFINITY;
    // The path ends at x = 56. Beyond it the 5 m sentinel passes the end knot
    // and ChPathSteeringControllerPID steers on the along-track distance.
    while sim.vehicle.position.x + 5. < 56. {
        sim.step(0.01, None).unwrap();
        peak = peak.max(sim.vehicle.position.y);
    }
    assert!(sim.last_inputs().unwrap().steering.abs() < 0.001);
    let p = sim.vehicle.position;
    assert!((peak + 121.).abs() < 0.6, "peak {peak}, position {p:?}");
    assert!(p.x > 45. && (p.y + 125.).abs() < 0.1, "{p:?}");
    assert!((sim.vehicle.speed() - 6.).abs() < 0.5);
}

#[test]
fn failed_step_preserves_driver_and_car() {
    let mut s = Simulation::default();
    let curve = BezierCurve::new(vec![Vec3::ZERO, Vec3::X * 100.], false).unwrap();
    let mut follower = PathFollower::new(curve, 3., 5., [0.5, 0., 0.], [0.4, 0., 0.]).unwrap();
    follower.set_startup(0.5, 0.);
    s.driver = Some(Driver::Follower(follower));
    assert!(s.step(2., None).is_err());
    assert_eq!(s.vehicle.time, 0.);
    assert!(s.last_inputs().is_none());
    s.step(0.01, None).unwrap();
    assert_eq!(s.last_inputs().unwrap().brake, 1.);
    let input = DriverInputs {
        throttle: 0.75,
        ..Default::default()
    };
    s.step(0.01, Some(input)).unwrap();
    assert_eq!(s.last_inputs(), Some(input));
}
