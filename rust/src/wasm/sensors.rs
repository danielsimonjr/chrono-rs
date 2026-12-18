use super::{geometry::DATA, WORLD};
use crate::{
    camera::{DepthCamera, Label, Lens},
    lidar::Lidar,
    math::{Frame, Quat, Vec3},
    noise::{Noise, Sampler},
    physics::System,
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

/// Resolve a world (-1), vehicle (-2), or body-relative sensor frame.
/// Exclude the mounting body from ray intersections.
fn sensor_pose(
    system: &System,
    mount: i32,
    position: Vec3,
    rotation: Quat,
) -> Option<(Frame, Option<usize>)> {
    let norm = rotation.norm();
    if !position.is_finite() || !norm.is_finite() || norm < f64::MIN_POSITIVE {
        return None;
    }
    let offset = Frame::new(position, rotation);
    match mount {
        -1 => Some((offset, None)),
        -2 => Some((super::driving::vehicle_pose() * offset, None)),
        _ => {
            let id = usize::try_from(mount).ok()?;
            let body = system.body(id)?;
            Some((
                Frame::new(body.position, body.orientation) * offset,
                Some(id),
            ))
        }
    }
}

/// Write one depth value per pixel in row-major order.
#[no_mangle]
pub extern "C" fn depth_camera(
    width: usize,
    height: usize,
    fov: f64,
    near: f64,
    max_depth: f64,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    mount: i32,
) -> usize {
    capture(
        [width, height],
        [fov, near, max_depth],
        (lens, [k1, k2, k3]),
        Vec3::new(x, y, z),
        Quat::new(w, qx, qy, qz),
        mount,
        false,
    )
}

/// Read one class and instance ID pair per body. Write one pair per pixel.
#[no_mangle]
pub extern "C" fn segmentation_camera(
    width: usize,
    height: usize,
    fov: f64,
    near: f64,
    max_depth: f64,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    mount: i32,
) -> usize {
    capture(
        [width, height],
        [fov, near, max_depth],
        (lens, [k1, k2, k3]),
        Vec3::new(x, y, z),
        Quat::new(w, qx, qy, qz),
        mount,
        true,
    )
}

fn capture(
    [width, height]: [usize; 2],
    [fov, near, max_depth]: [f64; 3],
    (lens, coefficients): (i32, [f64; 3]),
    position: Vec3,
    rotation: Quat,
    mount: i32,
    segment: bool,
) -> usize {
    let lens = match lens {
        0 => Lens::Pinhole,
        1 => Lens::Fov,
        2 => Lens::Radial(coefficients),
        _ => return 0,
    };
    let Some(camera) = DepthCamera::new(width, height, fov, near, max_depth, lens) else {
        return 0;
    };
    WORLD.with_borrow(|s| {
        let Some((pose, id)) = sensor_pose(s, mount, position, rotation) else {
            return 0;
        };
        if segment {
            let Some(labels) = body_labels(s.bodies().len()) else {
                return 0;
            };
            let Some(pixels) = camera.segment(s, pose, id, &labels) else {
                return 0;
            };
            return DATA.with_borrow_mut(|data| {
                data.clear();
                if data.try_reserve_exact(pixels.len() * 2).is_err() {
                    return 0;
                }
                for label in pixels {
                    data.extend([f64::from(label.class_id), f64::from(label.instance_id)]);
                }
                data.len()
            });
        }
        let Some(depths) = camera.capture(s, pose, id) else {
            return 0;
        };
        let count = depths.len();
        DATA.with(|data| data.replace(depths));
        count
    })
}

fn body_labels(count: usize) -> Option<Vec<Label>> {
    DATA.with_borrow(|data| {
        if data.len() != 2 * count
            || data
                .iter()
                .any(|&id| !(0.0..=f64::from(u16::MAX)).contains(&id) || id.fract() != 0.)
        {
            return None;
        }
        let mut labels = Vec::new();
        labels.try_reserve_exact(count).ok()?;
        labels.extend(data.chunks_exact(2).map(|pair| Label {
            class_id: pair[0] as u16,
            instance_id: pair[1] as u16,
        }));
        Some(labels)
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
    WORLD.with_borrow(|s| {
        let Some((pose, id)) = sensor_pose(s, mount, Vec3::new(x, y, z), Quat::new(w, qx, qy, qz))
        else {
            return 0;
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
