use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    camera::{DepthCamera, Label, Lens, Lighting},
    lidar::{Beam, BeamShape, Lidar, LidarWindow, ReturnMode, MAX_RAYS},
    math::{Frame, Quat, Vec3},
    noise::{Noise, Sampler},
    physics::System,
    radar::{Radar, Return},
    sensor,
    sensor::Formulas,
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
/// Return pose, body to exclude from ray intersections, and world velocity
/// at the sensor origin due to the motion of its mount.
pub(super) fn sensor_pose(
    system: &System,
    mount: i32,
    position: Vec3,
    rotation: Quat,
) -> Option<(Frame, Option<usize>, Vec3)> {
    let norm = rotation.norm();
    if !position.is_finite() || !norm.is_finite() || norm < f64::MIN_POSITIVE {
        return None;
    }
    let offset = Frame::new(position, rotation);
    match mount {
        -1 => Some((offset, None, Vec3::ZERO)),
        -2 => {
            let (pose, velocity) = super::driving::vehicle_sensor(offset);
            Some((pose, None, velocity))
        }
        _ => {
            let id = usize::try_from(mount).ok()?;
            let body = system.body(id)?;
            let pose = Frame::new(body.position, body.orientation);
            let velocity =
                body.velocity + body.angular_velocity.cross(pose.rotation.rotate(position));
            Some((pose * offset, Some(id), velocity))
        }
    }
}

enum Image {
    Depth,
    Segmentation,
    Normal,
    Surface,
    Color,
}

// All camera outputs take the same projection and mount parameters.
macro_rules! camera_export {
    ($name:ident, $image:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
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
                Image::$image,
            )
        }
    };
}

camera_export!(depth_camera, Depth);
camera_export!(segmentation_camera, Segmentation);
camera_export!(normal_camera, Normal);
camera_export!(surface_camera, Surface);
camera_export!(color_camera, Color);

/// Copy the returned RGBA bytes before reusing the shared input buffer.
#[no_mangle]
pub extern "C" fn color_camera_buffer() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}

pub(super) fn decode_lens(lens: i32, coefficients: [f64; 3]) -> Option<Lens> {
    Some(match lens {
        0 => Lens::Pinhole,
        1 => Lens::Fov,
        2 => Lens::Radial(coefficients),
        _ => return None,
    })
}

fn capture(
    [width, height]: [usize; 2],
    [fov, near, max_depth]: [f64; 3],
    (lens, coefficients): (i32, [f64; 3]),
    position: Vec3,
    rotation: Quat,
    mount: i32,
    image: Image,
) -> usize {
    let camera = decode_lens(lens, coefficients)
        .and_then(|lens| DepthCamera::new(width, height, fov, near, max_depth, lens));
    let Some(camera) = camera else {
        return 0;
    };
    WORLD
        .with_borrow(|s| {
            let (pose, id, _) = sensor_pose(s, mount, position, rotation)?;
            let labels = || body_labels(s.bodies().len());
            match image {
                Image::Depth => {
                    let depths = camera.capture(s, pose, id)?;
                    let count = depths.len();
                    DATA.with(|data| data.replace(depths));
                    Some(count)
                }
                Image::Segmentation => {
                    let pixels = camera.segment(s, pose, id, &labels()?)?;
                    write_rows(pixels, |label| {
                        [label.class_id.into(), label.instance_id.into()]
                    })
                }
                Image::Normal => {
                    let normals = camera.normals(s, pose, id)?;
                    write_rows(normals, |n| [n.x, n.y, n.z])
                }
                Image::Color => INPUT.with_borrow_mut(|bytes| {
                    // RGB triples start with the background, then one per body.
                    let (palette, tail) = bytes.as_chunks::<3>();
                    if !tail.is_empty() {
                        return None;
                    }
                    let (&background, colors) = palette.split_first()?;
                    let [x, y, z, ambient]: [f64; 4] =
                        DATA.with_borrow(|data| data.as_slice().try_into().ok())?;
                    let lighting = Lighting {
                        direction: Vec3::new(x, y, z),
                        ambient,
                        background,
                    };
                    *bytes = camera.rgba(s, pose, id, colors, lighting)?;
                    Some(bytes.len())
                }),
                Image::Surface => {
                    let labels = labels()?;
                    // Emit directly to the ABI buffer instead of allocating a second image.
                    write_image(width.checked_mul(height)?.checked_mul(6)?, |data| {
                        camera.for_each_surface(s, pose, id, &labels, |pixel| {
                            let n = pixel.normal;
                            data.extend([
                                pixel.depth,
                                n.x,
                                n.y,
                                n.z,
                                f64::from(pixel.label.class_id),
                                f64::from(pixel.label.instance_id),
                            ]);
                        })
                    })
                }
            }
        })
        .unwrap_or(0)
}

// Reuse the shared buffer and pack each pixel or lidar hit directly into it.
pub(super) fn write_rows<T, const N: usize>(
    rows: Vec<T>,
    pack: impl Fn(T) -> [f64; N],
) -> Option<usize> {
    write_image(rows.len().checked_mul(N)?, |data| {
        for row in rows {
            data.extend(pack(row));
        }
        Some(())
    })
}

fn write_image(size: usize, emit: impl FnOnce(&mut Vec<f64>) -> Option<()>) -> Option<usize> {
    DATA.with_borrow_mut(|data| {
        data.try_reserve_exact(size.saturating_sub(data.len()))
            .ok()?;
        data.clear();
        if emit(data).is_none() || data.len() != size {
            data.clear();
            return None;
        }
        Some(size)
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
        labels.extend(data.as_chunks::<2>().0.iter().map(|pair| Label {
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
    lidar_scan(
        [width, height],
        [fov, low, high, near, far],
        Vec3::new(x, y, z),
        Quat::new(w, qx, qy, qz),
        mount,
        None,
    )
}

/// Single-ray host renderer output. The near test follows closest-hit selection.
#[no_mangle]
pub extern "C" fn scan_host(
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
    WORLD
        .with_borrow(|s| {
            let lidar = Lidar::new(width, height, fov, low, high, near, far)?;
            let (pose, id, _) =
                sensor_pose(s, mount, Vec3::new(x, y, z), Quat::new(w, qx, qy, qz))?;
            write_lidar(lidar.scan_host(s, pose, id)?)
        })
        .unwrap_or(0)
}

/// Multi-sample lidar with the same six-value return layout as scan.
/// A mixed-body mean uses body -1 and a nonzero range.
#[no_mangle]
pub extern "C" fn scan_beam(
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
    sample_radius: usize,
    horizontal: f64,
    vertical: f64,
    shape: i32,
    mode: i32,
) -> usize {
    let Some(beam) = decode_beam(sample_radius, horizontal, vertical, shape, mode) else {
        return 0;
    };
    lidar_scan(
        [width, height],
        [fov, low, high, near, far],
        Vec3::new(x, y, z),
        Quat::new(w, qx, qy, qz),
        mount,
        Some(beam),
    )
}

/// The beam to trace, and the formulas and the mode for `Formulas::fill`. Modes
/// from 5 on select the formulas of CUDA.
pub(super) fn decode_beam(
    sample_radius: usize,
    horizontal: f64,
    vertical: f64,
    shape: i32,
    mode: i32,
) -> Option<(Beam, Formulas, ReturnMode)> {
    let shape = match shape {
        0 => BeamShape::Rectangular,
        1 => BeamShape::Elliptical,
        _ => return None,
    };
    let formulas = if mode < 5 {
        Formulas::Cpu
    } else {
        Formulas::Cuda
    };
    let mode = match mode % 5 {
        _ if mode > 9 => return None,
        0 => ReturnMode::Mean,
        1 => ReturnMode::First,
        2 => ReturnMode::Last,
        3 => ReturnMode::Strongest,
        4 => ReturnMode::Dual,
        _ => return None,
    };
    let beam = Beam {
        sample_radius,
        horizontal,
        vertical,
        shape,
        mode,
    };
    Some((formulas.beam(beam), formulas, mode))
}

// The JS caller keeps the window in its own buffer, so multiple sensors
// can collect overlapping windows without a singleton or a handle registry.
fn pack_frame(out: &mut Vec<f64>, frame: Frame) {
    let Frame {
        position: p,
        rotation: q,
    } = frame;
    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

fn read_window(system: &System, ignore: Option<usize>) -> Option<LidarWindow> {
    DATA.with_borrow(|data| {
        let (&time, keys) = data.split_first()?;
        let (rows, extra) = keys.as_chunks::<7>();
        if !time.is_finite()
            || time < 0.
            || !extra.is_empty()
            || rows.len() != system.bodies().len() + 1
        {
            return None;
        }
        let frame = |&[x, y, z, w, i, j, k]: &[f64; 7]| {
            let position = Vec3::new(x, y, z);
            let rotation = Quat::new(w, i, j, k);
            (position.is_finite() && (rotation.norm() - 1.).abs() < 1e-10)
                .then_some(Frame { position, rotation })
        };
        let mut frames = Vec::new();
        frames.try_reserve_exact(rows.len() - 1).ok()?;
        for row in &rows[1..] {
            frames.push(frame(row)?);
        }
        Some(LidarWindow {
            time,
            ignore,
            pose: frame(&rows[0])?,
            frames,
        })
    })
}

/// Capture an opening key, or read it back and emit column times followed
/// by six values per echo. Both operations leave the simulation unchanged.
#[no_mangle]
pub extern "C" fn scan_window(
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
    sample_radius: usize,
    horizontal: f64,
    vertical: f64,
    shape: i32,
    mode: i32,
    opening: bool,
) -> usize {
    WORLD
        .with_borrow(|world| {
            let lidar = Lidar::new(width, height, fov, low, high, near, far)?;
            let (beam, formulas, mode) =
                decode_beam(sample_radius, horizontal, vertical, shape, mode)?;
            let (pose, id, _) =
                sensor_pose(world, mount, Vec3::new(x, y, z), Quat::new(w, qx, qy, qz))?;
            if opening {
                let start = LidarWindow::capture(world, pose, id)?;
                return write_image(start.frames.len().checked_mul(7)?.checked_add(8)?, |data| {
                    data.push(start.time);
                    pack_frame(data, start.pose);
                    for f in start.frames {
                        pack_frame(data, f);
                    }
                    Some(())
                });
            }
            let start = read_window(world, id)?;
            let mut scan = lidar.scan_window(world, &start, pose, beam)?;
            formulas.fill(&lidar, mode, &mut scan.returns)?;
            write_image(width + 6 * scan.returns.len(), |data| {
                data.extend(scan.column_times);
                for hit in scan.returns {
                    data.extend(pack_lidar(hit));
                }
                Some(())
            })
        })
        .unwrap_or(0)
}

fn lidar_scan(
    [width, height]: [usize; 2],
    [fov, low, high, near, far]: [f64; 5],
    position: Vec3,
    rotation: Quat,
    mount: i32,
    beam: Option<(Beam, Formulas, ReturnMode)>,
) -> usize {
    let Some(lidar) = Lidar::new(width, height, fov, low, high, near, far) else {
        return 0;
    };
    WORLD
        .with_borrow(|s| {
            let (pose, id, _) = sensor_pose(s, mount, position, rotation)?;
            let Some((beam, formulas, mode)) = beam else {
                return write_lidar(lidar.scan(s, pose, id)?);
            };
            let mut hits = lidar.scan_beam(s, pose, id, beam)?;
            formulas.fill(&lidar, mode, &mut hits)?;
            write_lidar(hits)
        })
        .unwrap_or(0)
}

fn write_lidar(hits: Vec<crate::lidar::Return>) -> Option<usize> {
    write_rows(hits, pack_lidar)
}

pub(super) fn pack_lidar(h: crate::lidar::Return) -> [f64; 6] {
    [
        h.range,
        h.intensity,
        h.body.map_or(-1., |i| i as f64),
        h.point.x,
        h.point.y,
        h.point.z,
    ]
}

pub(super) fn pack_radar(h: Return) -> [f64; 9] {
    [
        h.range,
        h.azimuth,
        h.elevation,
        h.velocity.x,
        h.velocity.y,
        h.velocity.z,
        h.rcs,
        h.body.map_or(-1., |i| i as f64),
        h.radial_speed,
    ]
}

/// Supply world velocity for an unmounted radar. Mounted radars inherit
/// the velocity at their attachment point and require zero velocity inputs.
/// DATA contains zero or one backscatter value per body on input.
#[no_mangle]
pub extern "C" fn radar(
    width: usize,
    height: usize,
    fov: f64,
    vertical_fov: f64,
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
    vx: f64,
    vy: f64,
    vz: f64,
) -> usize {
    let Some(radar) = Radar::new(width, height, fov, vertical_fov, near, far) else {
        return 0;
    };
    let input = Vec3::new(vx, vy, vz);
    if !input.is_finite() || (mount != -1 && input != Vec3::ZERO) {
        return 0;
    }
    WORLD
        .with_borrow(|system| {
            let (pose, id, inherited) =
                sensor_pose(system, mount, Vec3::new(x, y, z), Quat::new(w, qx, qy, qz))?;
            let hits = DATA.with_borrow(|scatter| {
                if !scatter.is_empty() && scatter.len() != system.bodies().len() {
                    return None;
                }
                radar.scan(system, pose, inherited + input, id, scatter)
            })?;
            write_rows(hits, pack_radar)
        })
        .unwrap_or(0)
}

// Saved scans need not refer to the current world. Convert only the body
// index here and let the native processor validate the floating-point fields.
fn read_snapshot<T>(
    width: usize,
    body_column: usize,
    unpack: impl Fn(&[f64], Option<usize>) -> T,
) -> Option<Vec<T>> {
    DATA.with_borrow(|data| {
        if data.len() > width * MAX_RAYS || !data.len().is_multiple_of(width) {
            return None;
        }
        let mut returns = Vec::new();
        returns.try_reserve_exact(data.len() / width).ok()?;
        for row in data.chunks_exact(width) {
            let body = match row[body_column] {
                -1. => None,
                id if (0.0..=f64::from(u32::MAX)).contains(&id) && id.fract() == 0. => {
                    Some(id as usize)
                }
                _ => return None,
            };
            returns.push(unpack(row, body));
        }
        Some(returns)
    })
}

/// Filter a saved lidar scan. Write the next seed followed by one source
/// index, XYZ position and intensity per retained point.
#[no_mangle]
pub extern "C" fn lidar_cloud(
    threshold: f64,
    range: f64,
    horizontal: f64,
    vertical: f64,
    intensity: f64,
    seed: u32,
    cuda: bool,
) -> usize {
    let formulas = if cuda { Formulas::Cuda } else { Formulas::Cpu };
    let noise = crate::lidar::Noise {
        range,
        horizontal,
        vertical,
        intensity,
    };
    let Some(cloud) =
        read_lidar().and_then(|returns| formulas.point_cloud(&returns, threshold, noise, seed))
    else {
        return 0;
    };
    write_image(1 + 5 * cloud.points.len(), |data| {
        data.push(f64::from(cloud.next_seed));
        for point in cloud.points {
            let p = point.position;
            data.extend([point.source as f64, p.x, p.y, p.z, point.intensity]);
        }
        Some(())
    })
    .unwrap_or(0)
}

fn read_lidar() -> Option<Vec<crate::lidar::Return>> {
    read_snapshot(6, 2, |row, body| crate::lidar::Return {
        range: row[0],
        intensity: row[1],
        body,
        point: Vec3::new(row[3], row[4], row[5]),
    })
}

/// Replace low-intensity returns at the original beam angles.
#[no_mangle]
pub extern "C" fn lidar_clip(
    width: usize,
    height: usize,
    fov: f64,
    low: f64,
    high: f64,
    threshold: f64,
    default_range: f64,
) -> usize {
    let Some(lidar) = Lidar::new(width, height, fov, low, high, 0., f64::MAX) else {
        return 0;
    };
    read_lidar()
        .and_then(|scan| lidar.clip(&scan, threshold, default_range))
        .and_then(write_lidar)
        .unwrap_or(0)
}

/// Process a snapshot from radar(), independent of the current scene.
#[no_mangle]
pub extern "C" fn radar_process(epsilon: f64, min_neighbors: usize) -> usize {
    let Some(result) = read_snapshot(9, 7, |row, body| Return {
        range: row[0],
        azimuth: row[1],
        elevation: row[2],
        velocity: Vec3::new(row[3], row[4], row[5]),
        rcs: row[6],
        body,
        radial_speed: row[8],
    })
    .and_then(|returns| crate::radar::process(&returns, epsilon, min_neighbors)) else {
        return 0;
    };
    let points = result.points.len();
    let clusters = result.clusters.len();
    write_image(3 + 5 * points + 8 * clusters, |data| {
        data.extend([points as f64, clusters as f64, result.noise as f64]);
        for point in result.points {
            let p = point.position;
            data.extend([point.ray as f64, p.x, p.y, p.z, point.cluster as f64]);
        }
        for cluster in result.clusters {
            let p = cluster.centroid;
            let v = cluster.velocity;
            data.extend([
                cluster.count as f64,
                p.x,
                p.y,
                p.z,
                v.x,
                v.y,
                v.z,
                cluster.amplitude,
            ]);
        }
        Some(())
    })
    .unwrap_or(0)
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
