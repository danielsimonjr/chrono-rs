use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    camera::{DepthCamera, Label, Lens, Lighting},
    lidar::{Beam, BeamShape, Lidar, LidarWindow, ReturnMode},
    math::{Frame, Quat, Vec3},
    physics::System,
    radar::{mount_velocity, CompiledRadar, Radar, Return},
    sensor,
    sensor::{dynamic::Axis, DynamicSensor, DynamicsManager, Formulas, NoiseModel},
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
            let velocity = mount_velocity(
                None,
                body.velocity,
                body.angular_velocity,
                body.orientation,
                offset,
            );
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
    // The rows of normals and surfaces take 24 and 48 bytes a pixel in the
    // output: 2^20 pixels keep a call below 96 MiB.
    let limit = match image {
        Image::Normal | Image::Surface => 1 << 20,
        _ => 1 << 21,
    };
    if width.checked_mul(height).is_none_or(|n| n > limit) {
        return 0;
    }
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

/// The most returns of one lidar or radar call in Wasm: 2^19. The returns (48 bytes each) and their rows in DATA
/// (six numbers each) then take 48 MiB; at the native limit of 2^21 rays a call took 194 MiB.
pub(super) const MAX_WASM_RETURNS: usize = 1 << 19;

/// Whether a grid of `width` by `height` beams with `per_beam` returns each fits [MAX_WASM_RETURNS].
pub(super) fn wasm_returns(width: usize, height: usize, per_beam: usize) -> bool {
    width
        .checked_mul(height)
        .and_then(|n| n.checked_mul(per_beam))
        .is_some_and(|n| n <= MAX_WASM_RETURNS)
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
            wasm_returns(width, height, 1).then_some(())?;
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

/// 0 for the documented radar, 1 for OptiX and 2 for Vulkan.
pub(super) fn compiled_radar(code: u32) -> Option<Option<CompiledRadar>> {
    match code {
        0 => Some(None),
        1 => Some(Some(CompiledRadar::Optix)),
        2 => Some(Some(CompiledRadar::Vulkan)),
        _ => None,
    }
}

/// The beam to trace, and the formulas and the mode for `Formulas::fill`. Modes
/// from 5 on select the formulas of CUDA, and shapes from 2 on
/// [Beam::compiled_quirks].
pub(super) fn decode_beam(
    sample_radius: usize,
    horizontal: f64,
    vertical: f64,
    shape: i32,
    mode: i32,
) -> Option<(Beam, Formulas, ReturnMode)> {
    let (shape, compiled_quirks) = match shape {
        0 => (BeamShape::Rectangular, false),
        1 => (BeamShape::Elliptical, false),
        2 => (BeamShape::Rectangular, true),
        3 => (BeamShape::Elliptical, true),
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
        compiled_quirks,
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
            wasm_returns(width, height, beam.mode.returns_per_beam()).then_some(())?;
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
    let per_beam = beam.as_ref().map_or(1, |(b, ..)| b.mode.returns_per_beam());
    if !wasm_returns(width, height, per_beam) {
        return 0;
    }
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
/// DATA contains zero or one backscatter value per body on input. `quirks`
/// 1 and 2 select [CompiledRadar::Optix] and [CompiledRadar::Vulkan].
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
    quirks: u32,
) -> usize {
    if !wasm_returns(width, height, 1) {
        return 0;
    }
    let Some(mut radar) = Radar::new(width, height, fov, vertical_fov, near, far) else {
        return 0;
    };
    let Some(compiled) = compiled_radar(quirks) else {
        return 0;
    };
    radar.compiled_quirks = compiled;
    let input = Vec3::new(vx, vy, vz);
    if !input.is_finite() || (mount != -1 && input != Vec3::ZERO) {
        return 0;
    }
    WORLD
        .with_borrow(|system| {
            let offset = Frame::new(Vec3::new(x, y, z), Quat::new(w, qx, qy, qz));
            let (pose, id, mut inherited) =
                sensor_pose(system, mount, offset.position, offset.rotation)?;
            if let (Some(body), Some(_)) = (id.and_then(|i| system.body(i)), compiled) {
                let (v, w) = (body.velocity, body.angular_velocity);
                inherited = mount_velocity(compiled, v, w, body.orientation, offset);
            }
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
        if data.len() > width * MAX_WASM_RETURNS || !data.len().is_multiple_of(width) {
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

/// Process a snapshot from radar() like ChFilterRadarProcess, independent of
/// the current scene. Write the clustered, invalid and cluster counts, then
/// one source index, XYZ position, XYZ velocity, amplitude and cluster number
/// per clustered return, then one count, centroid, mean velocity and
/// amplitude per cluster.
///
/// At most [RADAR_INPUT] returns, as for radar_dbscan: one call stays below
/// 96 MiB of Wasm memory. `compiled` 1 selects the compiled range test of
/// the kd-tree, 0 the inclusive one; another value returns 0.
#[no_mangle]
pub extern "C" fn radar_process(epsilon: f64, min_neighbors: usize, compiled: u32) -> usize {
    if compiled > 1 || DATA.with_borrow(|data| data.len() > 9 * RADAR_INPUT) {
        return 0;
    }
    let Some(result) = read_snapshot(9, 7, |row, body| Return {
        range: row[0],
        azimuth: row[1],
        elevation: row[2],
        velocity: Vec3::new(row[3], row[4], row[5]),
        rcs: row[6],
        body,
        radial_speed: row[8],
    })
    .and_then(|returns| {
        crate::radar::process_with(&returns, epsilon, min_neighbors, compiled == 1)
    }) else {
        return 0;
    };
    let points = result.points.len();
    let clusters = result.clusters.len();
    write_image(3 + 9 * points + 8 * clusters, |data| {
        data.extend([points as f64, result.invalid as f64, clusters as f64]);
        for point in result.points {
            let (p, v) = (point.position, point.velocity);
            data.extend([
                point.ray as f64,
                p.x,
                p.y,
                p.z,
                v.x,
                v.y,
                v.z,
                point.amplitude,
                point.cluster as f64,
            ]);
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

/// Returns or points that one call of radar_process or radar_dbscan takes.
const RADAR_INPUT: usize = 1 << 18;

/// DBSCAN of Dbscan.cpp on the f32 points in the data buffer, three values
/// each. Write the cluster count, then the size and the point indices of
/// each cluster in member order. At most [RADAR_INPUT] points. `compiled` 1
/// selects the compiled range test of the kd-tree, 0 the inclusive one;
/// another value returns 0.
#[no_mangle]
pub extern "C" fn radar_dbscan(epsilon: f64, minimum: u32, compiled: u32) -> usize {
    let Some(clusters) = DATA.with_borrow(|data| {
        if compiled > 1 || data.len() > 3 * RADAR_INPUT || !data.len().is_multiple_of(3) {
            return None;
        }
        let mut points = Vec::new();
        points.try_reserve_exact(data.len() / 3).ok()?;
        points.extend(data.as_chunks::<3>().0.iter().map(|p| p.map(|c| c as f32)));
        crate::radar::dbscan_with(&points, epsilon as f32, minimum, compiled == 1)
    }) else {
        return 0;
    };
    let size = 1 + clusters.iter().map(|c| 1 + c.len()).sum::<usize>();
    write_image(size, |data| {
        data.push(clusters.len() as f64);
        for members in &clusters {
            data.push(members.len() as f64);
            data.extend(members.iter().map(|&m| f64::from(m)));
        }
        Some(())
    })
    .unwrap_or(0)
}

thread_local! {
    static DYNAMICS: RefCell<DynamicsManager> = RefCell::new(DynamicsManager::new());
}

/// Empty the ChDynamicsManager of this instance.
#[no_mangle]
pub extern "C" fn dynamics_reset() {
    DYNAMICS.with_borrow_mut(|m| *m = DynamicsManager::new());
}

thread_local! {
    static NOISE: RefCell<Vec<NoiseModel>> = const { RefCell::new(Vec::new()) };
}

/// The most noise models of [noise_add].
const NOISE_MODELS: usize = 1024;

// A noise model from its code and parameters, as documented at [dynamics_add].
// `Some(None)` is the code 0 without parameters.
fn noise_model(noise: u32, seed: u32, quirks: bool, p: &[f64]) -> Option<Option<NoiseModel>> {
    let at = |i: usize| Vec3::new(p[i], p[i + 1], p[i + 2]);
    Some(match (noise, p.len()) {
        (0, 0) => None,
        (1, 6) => Some(NoiseModel::normal(seed, at(0), at(3))?),
        (2, 9) => Some(NoiseModel::normal_drift(
            seed,
            p[0],
            at(1),
            at(4),
            p[7],
            p[8],
        )?),
        (3, 5) => Some(if quirks {
            NoiseModel::random_walks_compiled
        } else {
            NoiseModel::random_walks
        }(
            seed, p[0] as f32, p[1] as f32, p[2] as f32, p[3], p[4]
        )?),
        _ => return None,
    })
}

/// Add a noise model of ChNoiseModel with the codes and the parameters in DATA
/// of [dynamics_add]. Returns its index, or -1 with the models unchanged.
#[no_mangle]
pub extern "C" fn noise_add(noise: u32, seed: u32, quirks: bool) -> i32 {
    let model = DATA.with_borrow(|p| noise_model(noise, seed, quirks, p));
    NOISE.with_borrow_mut(|models| match model {
        Some(model) if models.len() < NOISE_MODELS => {
            models.push(model.unwrap_or_else(NoiseModel::none));
            models.len() as i32 - 1
        }
        _ => -1,
    })
}

/// ChNoiseModel::AddNoise of a model on a vector between two times in seconds.
/// DATA receives the vector with noise. Returns 3, or 0 for an unknown model
/// or a value that is not finite.
#[no_mangle]
pub extern "C" fn noise_apply(id: usize, x: f64, y: f64, z: f64, last: f32, time: f32) -> usize {
    let data = Vec3::new(x, y, z);
    if !data.is_finite() {
        return 0;
    }
    let value =
        NOISE.with_borrow_mut(|models| models.get_mut(id)?.add_noise_interval(data, last, time));
    value.map_or(0, |v| {
        DATA.with_borrow_mut(|d| *d = vec![v.x, v.y, v.z]);
        3
    })
}

/// Add a dynamic sensor. `kind`: 0 GPS, 1 accelerometer, 2 gyroscope,
/// 3 magnetometer, 4 tachometer about axis 0, 1 or 2. `noise`: 0 none,
/// 1 normal, 2 normal drift, 3 random walks. DATA holds the offset position
/// and wxyz rotation, the GPS reference and the noise parameters: mean xyz
/// and standard deviation xyz; update rate, mean xyz, standard deviation xyz,
/// drift bias and time constant; or mean, sigma, update rate, maximum speed
/// and acceleration. `quirks` also lets the walk take an update rate of
/// zero, as compiled. Returns the sensor index or -1.
#[no_mangle]
pub extern "C" fn dynamics_add(
    kind: u32,
    axis: u32,
    parent: usize,
    rate: f32,
    time: f64,
    window: f32,
    lag: f32,
    quirks: bool,
    noise: u32,
    seed: u32,
) -> i32 {
    let sensor = dynamic_sensor(
        kind,
        axis,
        parent,
        [rate, window, lag],
        time,
        quirks,
        noise,
        seed,
        true,
    );
    sensor.map_or(-1, |s| {
        DYNAMICS.with_borrow_mut(|m| m.add(s).map_or(-1, |i| i as i32))
    })
}

/// The dynamic sensor of [dynamics_add] from its codes and DATA; without
/// `access`, its list holds only the update filter, as the C++ constructor
/// leaves it.
#[allow(clippy::too_many_arguments)]
pub(super) fn dynamic_sensor(
    kind: u32,
    axis: u32,
    parent: usize,
    [rate, window, lag]: [f32; 3],
    time: f64,
    quirks: bool,
    noise: u32,
    seed: u32,
    access: bool,
) -> Option<DynamicSensor> {
    DATA.with_borrow(|d| {
        let at = |i: usize| Vec3::new(d[i], d[i + 1], d[i + 2]);
        let model = noise_model(noise, seed, quirks, d.get(10..)?)?;
        let reference = at(7);
        let kind = match (kind, axis) {
            (0, _) => sensor::dynamic::Kind::Gps { reference },
            (1, _) => sensor::dynamic::Kind::Accelerometer,
            (2, _) => sensor::dynamic::Kind::Gyroscope,
            (3, _) => sensor::dynamic::Kind::Magnetometer { reference },
            (4, 0) => sensor::dynamic::Kind::Tachometer { axis: Axis::X },
            (4, 1) => sensor::dynamic::Kind::Tachometer { axis: Axis::Y },
            (4, 2) => sensor::dynamic::Kind::Tachometer { axis: Axis::Z },
            _ => return None,
        };
        let rotation = Quat::new(d[3], d[4], d[5], d[6]);
        let offset = Frame {
            position: at(0),
            rotation,
        };
        let mut s = if access {
            DynamicSensor::new(kind, parent, rate, offset, model, time)?
        } else {
            DynamicSensor::without_access(kind, parent, rate, offset, model, time)?
        };
        (s.set_collection_window(window) && s.set_lag(lag)).then_some(())?;
        s.set_compiled_quirks(quirks);
        Some(s)
    })
}

/// Add a dynamic sensor from the text of a ChSensorUtilsJSON file in INPUT.
/// DATA holds the offset position and wxyz rotation. A non-empty
/// `template` text after a NUL in INPUT selects the typed reader. Returns the
/// sensor index, -1 for an invalid file and -2 for an unsupported template,
/// noise model or filter.
#[no_mangle]
pub extern "C" fn dynamics_add_json(parent: usize, time: f64, seed: u32, quirks: bool) -> i32 {
    let offset = DATA.with_borrow(|d| {
        (d.len() == 7).then(|| Frame {
            position: Vec3::new(d[0], d[1], d[2]),
            rotation: Quat::new(d[3], d[4], d[5], d[6]),
        })
    });
    let result = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).map_err(|_| sensor::json::JsonError::Syntax)?;
        let (text, template) = text
            .split_once('\0')
            .map_or((text, None), |(t, n)| (t, Some(n)));
        let offset = offset.ok_or(sensor::json::JsonError::Invalid("offset"))?;
        let s = sensor::json::read_sensor_json(text, template, parent, offset, seed, time)?;
        if has_filter_list(text) {
            sensor::json::check_filter_list_json(text, s.kind())?;
        }
        Ok(s)
    });
    match result {
        Ok(mut s) => {
            s.set_compiled_quirks(quirks);
            DYNAMICS.with_borrow_mut(|m| m.add(s).map_or(-1, |i| i as i32))
        }
        Err(sensor::json::JsonError::Unsupported(_)) => -2,
        Err(_) => -1,
    }
}

/// True when the sensor file has a top-level `Filters` member, the list
/// that ReadFilterListJSON reads. A `"Filters"` text inside a value is not
/// a list.
fn has_filter_list(text: &str) -> bool {
    crate::json::Value::parse(text).is_some_and(|d| d.get("Filters").is_some())
}

/// Read the camera, lidar or radar file in INPUT with ReadCameraSensorJSON,
/// ReadLidarSensorJSON or ReadRadarSensorJSON and its filter list. A
/// non-empty template text after a NUL selects the typed reader. `quirks`
/// 1 keeps the compiled key and return mode branches of the readers, 0 the
/// documented ones. Writes: template (0 camera, 1 lidar, 2 radar), update
/// rate, lag and collection window (NaN when not set), the settings
/// (camera: width, height, field of view, supersample factor, lens 0 or 1;
/// lidar: width, height, field of view, min and max elevation, near, far,
/// sample radius, vertical and horizontal divergence, return mode 0
/// strongest to 4 dual as `LidarReturnMode`; radar: width, height, field of
/// view, vertical field of view, near, far), then the filter count and for
/// each filter its index in `sensor::json::FILTER_NAMES`, its argument count, the
/// arguments and 1 when it has a name or path. Returns the size, or 0 for
/// a rejected file; the file is at most `MAX_TEXT` bytes and the list at
/// most `MAX_FILTERS` filters.
#[no_mangle]
pub extern "C" fn sensor_json_read(quirks: u32) -> usize {
    use sensor::json::OpticalKind;
    if quirks > 1 {
        return 0;
    }
    let read = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let (text, template) = text.split_once('\0').map_or((text, None), |(t, n)| {
            (t, Some(n).filter(|n| !n.is_empty()))
        });
        let s = sensor::json::read_optical_sensor_json(text, template, quirks == 1).ok()?;
        let filters = if has_filter_list(text) {
            sensor::json::read_filter_list_json(text).ok()?
        } else {
            Vec::new()
        };
        Some((s, filters))
    });
    let Some((s, filters)) = read else {
        return 0;
    };
    let mode = |m| f64::from(sensor::json::return_mode_code(m));
    let mut values = vec![
        0.,
        s.update_rate.into(),
        s.lag.map_or(f64::NAN, f64::from),
        s.collection_window.map_or(f64::NAN, f64::from),
    ];
    match s.kind {
        OpticalKind::Camera(c) => values.extend([
            c.width.into(),
            c.height.into(),
            c.h_fov.into(),
            c.supersample.into(),
            f64::from(u8::from(c.lens == sensor::json::LensModel::FovLens)),
        ]),
        OpticalKind::Lidar(l, b) => {
            values[0] = 1.;
            values.extend([
                l.width as f64,
                l.height as f64,
                l.h_fov,
                l.min_elevation,
                l.max_elevation,
                l.near,
                l.far,
                b.sample_radius as f64,
                b.vertical,
                b.horizontal,
                mode(b.mode),
            ]);
        }
        OpticalKind::Radar(r) => {
            values[0] = 2.;
            values.extend([
                r.width as f64,
                r.height as f64,
                r.fov,
                r.vertical_fov,
                r.near,
                r.far,
            ]);
        }
    }
    values.push(filters.len() as f64);
    for f in &filters {
        let args = f.arguments();
        values.extend([f.index() as f64, args.len() as f64]);
        values.extend(args);
        values.push(f64::from(u8::from(!f.text().is_empty())));
    }
    write_image(values.len(), |data| {
        data.extend(values);
        Some(())
    })
    .unwrap_or(0)
}

/// Sensor settings: kind, axis, parent, rate, lag, window, launch count,
/// reference xyz, then the noise parameters of `NoiseModel::parameters`
/// (-1 without a model). Returns the count, or 0.
#[no_mangle]
pub extern "C" fn dynamics_describe(index: usize) -> i32 {
    let Some(values) = DYNAMICS.with_borrow(|m| {
        let s = m.sensor(index)?;
        let (kind, axis, reference) = match s.kind() {
            sensor::dynamic::Kind::Gps { reference } => (0., 0., reference),
            sensor::dynamic::Kind::Accelerometer => (1., 0., Vec3::ZERO),
            sensor::dynamic::Kind::Gyroscope => (2., 0., Vec3::ZERO),
            sensor::dynamic::Kind::Magnetometer { reference } => (3., 0., reference),
            sensor::dynamic::Kind::Tachometer { axis } => (4., axis as u8 as f64, Vec3::ZERO),
        };
        let mut v = vec![kind, axis, s.parent() as f64];
        v.extend([s.update_rate(), s.lag(), s.collection_window()].map(f64::from));
        v.extend([
            f64::from(s.num_launches()),
            reference.x,
            reference.y,
            reference.z,
        ]);
        v.extend(s.noise().map_or(vec![-1.], |n| n.parameters()));
        Some(v)
    }) else {
        return 0;
    };
    let n = values.len() as i32;
    DATA.with_borrow_mut(|d| *d = values);
    n
}

/// The largest image in bytes that [sensor_save] encodes: 1024 x 1024 RGBA8.
/// The encoder holds the image, the filtered rows, the compressed data and the
/// file at once, and the allocator does not reuse all of it on the next call.
pub const SAVE_BYTES: usize = 1 << 22;
/// The most rows of a PNG image of [sensor_save]. A filter byte starts each
/// row, so a taller image of [SAVE_BYTES] would double the filtered data.
pub const SAVE_ROWS: usize = 1 << 20;
/// The largest number of values of a CSV file of [sensor_save]: 2^18 points of
/// four values. Each value takes 8 bytes in DATA and up to 14 in the text.
pub const SAVE_VALUES: usize = 1 << 20;

/// The name of frame `number` of a save filter over its path in INPUT. With
/// `directory` the path is one of ChFilterSave. `extension` 0 png, 1 bin, 2 csv.
/// Returns the length of the name or -1, with INPUT unchanged.
#[no_mangle]
pub extern "C" fn sensor_frame_name(number: u32, extension: u32, directory: bool) -> i32 {
    use crate::sensor::save::{data_path, frame_name};
    let name = INPUT.with_borrow(|bytes| {
        let extension = ["png", "bin", "csv"].get(extension as usize)?;
        let path = data_path(std::str::from_utf8(bytes).ok()?, directory)?;
        Some(frame_name(&path, number.into(), extension))
    });
    let Some(name) = name else { return -1 };
    let length = name.len() as i32;
    INPUT.set(name.into_bytes());
    length
}

/// The file of a save filter, written over INPUT. `kind` 0: PNG of the
/// INPUT pixels with 1 to 4 channels (ChFilterSave), `flip` writes the last
/// row first; 1: RGBA16 dump of INPUT as little-endian `u16`; 2: depth dump
/// of INPUT as little-endian `f32`; 3: CSV of DATA in rows of `channels`
/// single precision values (ChFilterSavePtCloud, ChFilterRadarSavePC).
/// Returns the file size or -1, with INPUT unchanged. INPUT holds at most
/// [SAVE_BYTES] in at most [SAVE_ROWS] rows and DATA at most [SAVE_VALUES], so
/// that repeated calls stay below 96 MiB of Wasm memory.
#[no_mangle]
pub extern "C" fn sensor_save(
    kind: u32,
    width: usize,
    height: usize,
    channels: usize,
    flip: bool,
) -> i32 {
    use crate::sensor::save;
    // Each kind checks the buffer that it reads.
    let size = if kind == 3 {
        DATA.with_borrow(Vec::len) <= SAVE_VALUES
    } else {
        INPUT.with_borrow(Vec::len) <= SAVE_BYTES && (kind != 0 || height <= SAVE_ROWS)
    };
    if !size {
        return -1;
    }
    let file = INPUT.with_borrow(|bytes| match kind {
        0 => save::png(bytes, width, height, channels, flip),
        1 => {
            let words: Vec<u16> = bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&b| u16::from_le_bytes(b))
                .collect();
            (bytes.len() % 2 == 0).then_some(())?;
            save::rgba16_binary(width, height, &words)
        }
        2 => {
            let floats: Vec<f32> = bytes
                .as_chunks::<4>()
                .0
                .iter()
                .map(|&b| f32::from_le_bytes(b))
                .collect();
            (bytes.len() % 4 == 0).then_some(())?;
            save::float_binary(width, height, &floats)
        }
        3 => DATA.with_borrow(|d| {
            (channels > 0 && d.len() % channels == 0).then_some(())?;
            let mut text = crate::chrono_io::csv::CsvWriter::new(",")?;
            for row in d.chunks_exact(channels) {
                for &v in row {
                    text.real32(v as f32)?;
                }
                text.endl()?;
            }
            Some(text.as_text().as_bytes().to_vec())
        }),
        _ => None,
    });
    match file.filter(|f| f.len() < i32::MAX as usize) {
        Some(f) => {
            let n = f.len() as i32;
            INPUT.with_borrow_mut(|b| *b = f);
            n
        }
        None => -1,
    }
}

/// The most bodies of one [dynamics_update] call. A body takes several hundred bytes, so 2^15 bodies stay below
/// 16 MiB beside the shared buffer.
const MAX_DYNAMIC_BODIES: usize = 1 << 15;

/// Run `UpdateSensors` at `time`. DATA holds 19 values per body: position,
/// wxyz rotation, velocity, angular velocity, acceleration and angular
/// acceleration, all in world axes; at most [MAX_DYNAMIC_BODIES] bodies.
#[no_mangle]
pub extern "C" fn dynamics_update(time: f64, gx: f64, gy: f64, gz: f64) -> bool {
    let Some(bodies) = sensor_bodies() else {
        return false;
    };
    DYNAMICS.with_borrow_mut(|m| m.update(time, Vec3::new(gx, gy, gz), &bodies).is_some())
}

/// The bodies of [dynamics_update] from DATA.
pub(super) fn sensor_bodies() -> Option<Vec<crate::physics::Body>> {
    DATA.with_borrow(|d| {
        if d.len() % 19 != 0
            || d.len() / 19 > MAX_DYNAMIC_BODIES
            || !d.iter().all(|v| v.is_finite())
        {
            return None;
        }
        d.as_chunks::<19>()
            .0
            .iter()
            .map(|r| {
                let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
                let mut b = crate::physics::Body::new(1., v(0)).ok()?;
                b.orientation = Quat::new(r[3], r[4], r[5], r[6]);
                b.velocity = v(7);
                b.angular_velocity = v(10);
                b.acceleration = v(13);
                b.angular_acceleration = v(16);
                Some(b)
            })
            .collect::<Option<Vec<_>>>()
    })
}

/// `GetMostRecentBuffer` of a sensor at `time`: launch count, time stamp,
/// one if data was delivered, and four values. Returns 7, or 0.
#[no_mangle]
pub extern "C" fn dynamics_buffer(index: usize, time: f64) -> i32 {
    if !time.is_finite() {
        return 0;
    }
    let Some(r) = DYNAMICS.with_borrow_mut(|m| m.most_recent_buffer(index, time)) else {
        return 0;
    };
    let values = r.values.unwrap_or([0.; 4]);
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend([
            f64::from(r.launched),
            f64::from(r.time_stamp),
            f64::from(u8::from(r.values.is_some())),
        ]);
        d.extend(values);
    });
    7
}
