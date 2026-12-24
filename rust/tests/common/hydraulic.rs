use chrono_rs::{
    hydraulic::{Actuator, State, Throttle},
    math::Vec3,
    physics::{Body, System},
};

pub const DT: f64 = 1. / 32768.;

pub fn setup(throttle: bool) -> System {
    let mut world = System::new(-Vec3::Z * 2.);
    let mut a = Body::new(500., Vec3::ZERO).unwrap();
    let mut b = Body::new(400., Vec3::new(0.5, 0.25, 0.)).unwrap();
    a.inertia = Vec3::new(12., 15., 20.);
    b.inertia = a.inertia;
    a.velocity = Vec3::new(-0.01, 0.0625, 0.125);
    b.velocity = Vec3::new(0.01, -0.0625, -0.125);
    a.angular_velocity = Vec3::new(-0.125, 0.0625, 0.03125);
    b.angular_velocity = Vec3::new(0.125, -0.03125, -0.0625);
    world.add_body(a);
    world.add_body(b);
    let actuator = Actuator {
        throttle: throttle.then(Throttle::default),
        ..Default::default()
    };
    assert_eq!(
        world.add_hydraulic(
            0,
            1,
            Vec3::new(0.125, 0.25, 0.0625),
            Vec3::new(-0.125, 0., 0.0625),
            actuator,
            State::default()
        ),
        Some(0)
    );
    world
}

pub fn measure(world: &System) -> Vec<f64> {
    let (state, stroke, speed, response) = world.hydraulic_state(0).unwrap();
    let mut values = vec![state.spool];
    values.extend(state.pressure);
    values.extend([stroke, speed, response.force]);
    for id in [0, 1] {
        let b = world.body(id).unwrap();
        let applied = world.applied_load(id).unwrap();
        let p = b.position;
        let q = b.orientation;
        values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        for v in [
            b.velocity,
            b.angular_velocity,
            applied.force,
            applied.torque,
        ] {
            values.extend([v.x, v.y, v.z]);
        }
    }
    values
}
