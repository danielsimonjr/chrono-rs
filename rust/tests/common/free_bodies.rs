use chrono_rs::{
    math::Vec3,
    physics::{Body, Spring, System},
};

pub fn world(model: i32) -> System {
    let mut sys = System::new(Vec3::new(0.125, -3.5, 0.75));
    for i in 0..3 {
        let k = f64::from(i);
        let mut b = Body::new(1.25 + k, Vec3::new(1.25 * k, 0.125, -0.75)).unwrap();
        b.fixed = i == 1;
        b.inertia = Vec3::new(0.75 + k, 1.5 + k, 2.25 + k);
        b.use_gyro_torque = model & 1 != 0;
        b.limit_speed = i == 2 && model & 1 != 0;
        b.max_linear_speed = 1.25;
        b.max_angular_speed = 0.75;
        sys.add_body(b);
    }
    if model & 2 != 0 {
        sys.add_link(Spring {
            a: 0,
            b: 2,
            local_a: Vec3::new(0.25, 0.125, 0.),
            local_b: Vec3::new(0., -0.125, 0.25),
            rest_length: 1.375,
            stiffness: 12.,
            damping: 2.,
        })
        .unwrap();
    }
    sys
}
