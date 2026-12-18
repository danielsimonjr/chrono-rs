use super::{geometry::DATA, WORLD};
use crate::{
    lidar::Lidar,
    math::{Frame, Quat, Vec3},
    noise::{Noise, Sampler},
    sensor,
};
use std::cell::RefCell;

#[no_mangle]
pub extern "C" fn rpm(id: usize, axis: usize) -> f64 {
    WORLD.with_borrow(|s| {
        s.body(id)
            .and_then(|body| {
                let v = sensor::tachometer(body);
                [v.x, v.y, v.z].get(axis).copied()
            })
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn scan(
    width: usize,
    height: usize,
    fov: f64,
    low: f64,
    high: f64,
    near: f64,
    far: f64,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    mount: i32,
) -> usize {
    let Some(lidar) = Lidar::new(width, height, fov, low, high, near, far) else {
        return 0;
    };
    let rotation = Quat::new(w, qx, qy, qz);
    if !rotation.norm().is_finite() || rotation.norm() == 0. {
        return 0;
    }
    let offset = Frame::new(Vec3::new(x, y, z), rotation);
    WORLD.with_borrow(|s| {
        let id = usize::try_from(mount).ok();
        let pose = if mount == -2 {
            super::driving::vehicle_pose() * offset
        } else if let Some(i) = id {
            let Some(body) = s.body(i) else { return 0 };
            Frame::new(body.position, body.orientation) * offset
        } else {
            offset
        };
        let Some(hits) = lidar.scan(s, pose, id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            if data.try_reserve_exact(hits.len() * 6).is_err() {
                return 0;
            }
            for h in hits {
                data.extend([
                    h.range,
                    h.intensity,
                    h.body.map_or(-1., |i| i as f64),
                    h.point.x,
                    h.point.y,
                    h.point.z,
                ]);
            }
            data.len()
        })
    })
}

thread_local! {
    static STREAM:RefCell<Option<Sampler>>=const {RefCell::new(None)};
}

#[no_mangle]
pub extern "C" fn sampler_init(
    rate: f64,
    lag: f64,
    seed: u32,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    sx: f64,
    sy: f64,
    sz: f64,
    bias: f64,
    tau: f64,
    sigma: f64,
    walk_rate: f64,
    max_v: f64,
    max_a: f64,
) -> bool {
    let mean = Vec3::new(x, y, z);
    let stdev = Vec3::new(sx, sy, sz);
    let noise = match kind {
        0 => Ok(Noise::default()),
        1 => Noise::normal(seed, mean, stdev),
        2 => Noise::drift(seed, mean, stdev, bias, tau),
        3 => Noise::random_walk(seed, sigma, walk_rate, max_v, max_a),
        _ => return false,
    };
    let Ok(sampler) = noise.and_then(|n| Sampler::new(rate, lag, n)) else {
        return false;
    };
    STREAM.with(|s| s.replace(Some(sampler)));
    true
}

#[no_mangle]
pub extern "C" fn sampler_update(time: f64, x: f64, y: f64, z: f64) -> i32 {
    STREAM.with_borrow_mut(|s| {
        let Some(stream) = s else { return -1 };
        match stream.update(time, Vec3::new(x, y, z)) {
            Err(_) => -1,
            Ok(None) => 0,
            Ok(Some(sample)) => DATA.with_borrow_mut(|d| {
                let v = sample.value;
                d.clear();
                d.extend([sample.time, v.x, v.y, v.z]);
                4
            }),
        }
    })
}
