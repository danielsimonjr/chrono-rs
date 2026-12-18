use super::WORLD;
use crate::{
    math::Vec3,
    powertrain::{Cvt, DriveMode, SimpleEngine},
    sensor, tire,
};

fn component(v: Vec3, i: usize) -> f64 {
    [v.x, v.y, v.z].get(i).copied().unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn coordinates(
    inverse: bool,
    x: f64,
    y: f64,
    z: f64,
    lon: f64,
    lat: f64,
    alt: f64,
    i: usize,
) -> f64 {
    let r = Vec3::new(lon, lat, alt);
    let p = Vec3::new(x, y, z);
    component(
        if inverse {
            sensor::gps_to_cartesian(p, r)
        } else {
            sensor::cartesian_to_gps(p, r)
        },
        i,
    )
}

#[no_mangle]
pub extern "C" fn imu(
    id: usize,
    x: f64,
    y: f64,
    z: f64,
    ax: f64,
    ay: f64,
    az: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    i: usize,
) -> f64 {
    WORLD.with_borrow(|w| {
        let Some(b) = w.body(id) else { return f64::NAN };
        if i < 3 {
            component(
                sensor::accelerometer(
                    b,
                    Vec3::new(x, y, z),
                    Vec3::new(ax, ay, az),
                    Vec3::new(rx, ry, rz),
                    w.gravity,
                ),
                i,
            )
        } else {
            component(sensor::gyroscope(b), i - 3)
        }
    })
}

#[no_mangle]
pub extern "C" fn tire_contact(
    depth: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    omega: f64,
    mu: f64,
    i: usize,
) -> f64 {
    tire::hmmwv_contact(depth, vx, vy, vz, omega, mu)
        .get(i)
        .copied()
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn drive(
    torque: f64,
    power: f64,
    speed: f64,
    s0: f64,
    r0: f64,
    s1: f64,
    r1: f64,
    efficiency: f64,
    shaft: f64,
    throttle: f64,
    mode: i32,
    i: usize,
) -> f64 {
    let Some(engine) = SimpleEngine::new(torque, power, speed) else {
        return f64::NAN;
    };
    let Some(cvt) = Cvt::new(s0, r0, s1, r1, efficiency) else {
        return f64::NAN;
    };
    let mode = match mode {
        0 => DriveMode::Neutral,
        1 => DriveMode::Forward,
        -1 => DriveMode::Reverse,
        _ => return f64::NAN,
    };
    let d = cvt.drive(&engine, shaft, throttle, mode);
    [d.ratio, d.motor_speed, d.motor_torque, d.shaft_torque]
        .get(i)
        .copied()
        .unwrap_or(f64::NAN)
}
