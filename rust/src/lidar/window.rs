//! Two-key scans following ChOptixEngine, ChOptixGeometry and lidar_raygen.cu.
//! A complete horizontal sweep spans the requested azimuth interval, but
//! its last column fires one column interval before the end of the window.
use super::{ray, reduce, Beam, Frame, Lidar, Quat, Return, Scene, Shape, System, Vec3};
use crate::rays::{blend, key_interval, valid_rotation, Inverse};

/// Poses at the start of a collection window. Keep body indices and shapes
/// unchanged during collection. The final scene supplies the shared geometry.
#[derive(Clone, Debug)]
pub struct LidarWindow {
    pub(crate) time: f64,
    pub(crate) pose: Frame,
    pub(crate) ignore: Option<usize>,
    pub(crate) frames: Vec<Frame>,
}

/// Returns use the same layout as [Lidar::scan_beam]. Each point is relative
/// to the sensor at emission. Rows and echoes share one time per column.
#[derive(Clone, Debug)]
pub struct WindowScan {
    pub column_times: Vec<f64>,
    pub returns: Vec<Return>,
}

impl LidarWindow {
    /// Record world-space sensor and collision poses without advancing time.
    pub fn capture(system: &System, pose: Frame, ignore: Option<usize>) -> Option<Self> {
        if !pose.position.is_finite()
            || !valid_rotation(pose.rotation)
            || ignore.is_some_and(|i| system.body(i).is_none())
        {
            return None;
        }
        let mut frames = Vec::new();
        frames.try_reserve_exact(system.bodies().len()).ok()?;
        for body in system.bodies() {
            if !body.position.is_finite() || !valid_rotation(body.orientation) {
                return None;
            }
            let frame = body.collision_frame();
            if !frame.position.is_finite() || !valid_rotation(frame.rotation) {
                return None;
            }
            frames.push(frame);
        }
        Some(Self {
            time: system.time(),
            pose: Frame::new(pose.position, pose.rotation),
            ignore,
            frames,
        })
    }
}

fn trace(
    scene: &Scene,
    transforms: &[Inverse],
    local: Vec3,
    near: f64,
    mut far: f64,
) -> Option<Return> {
    let direction = scene.rotation.rotate(local).normalized();
    let mut hit = Return::default();
    for ((id, shape), &inverse) in scene.shapes.iter().zip(transforms) {
        let d = inverse.apply(direction);
        let scale = d.norm();
        if !scale.is_normal() {
            return None;
        }
        if let Some((distance, _, normal)) =
            shape.trace::<true>(d / scale, near * scale, far * scale)
        {
            let range = distance / scale;
            if range > near && range < far {
                hit = Return {
                    range,
                    intensity: direction.dot(inverse.normal(normal)).abs().min(1.),
                    body: Some(*id),
                    point: local * range,
                };
                far = range;
            }
        }
    }
    Some(hit)
}

impl Lidar {
    /// Trace a positive-duration collection window. Sampling uses the two
    /// endpoint poses, ignoring intermediate changes. Supply the final sensor
    /// pose in world coordinates. Singular interpolated transforms fail.
    pub fn scan_window(
        &self,
        system: &System,
        start: &LidarWindow,
        pose: Frame,
        beam: Beam,
    ) -> Option<WindowScan> {
        let end = LidarWindow::capture(system, pose, start.ignore)?;
        let dt = end.time - start.time;
        if !dt.is_finite() || dt <= 0. || start.frames.len() != end.frames.len() {
            return None;
        }
        let size = self.width * self.height;
        let offsets = beam.offsets(size)?;
        let echoes = beam.mode.returns_per_beam();
        let mut samples = Vec::new();
        samples.try_reserve_exact(offsets.len()).ok()?;
        let mut returns = Vec::new();
        returns.try_reserve_exact(size * echoes).ok()?;
        returns.resize(size * echoes, Return::default());
        let mut column_times = Vec::new();
        column_times.try_reserve_exact(self.width).ok()?;
        let mut scene = Scene::new(system, pose, start.ignore)?;
        let mut transforms = Vec::new();
        transforms.try_reserve_exact(scene.shapes.len()).ok()?;
        // Sensor endpoints retain their original times.
        let interval = key_interval(start.time, end.time);
        let pad = interval != dt;
        for column in 0..self.width {
            let u = column as f64 / self.width as f64;
            column_times.push(start.time + dt * u);
            scene.rotation = blend(start.pose.rotation, end.pose.rotation, u)?;
            let t = u * (dt / interval);
            transforms.clear();
            for (id, shape) in &mut scene.shapes {
                let (a, b) = (start.frames[*id], end.frames[*id]);
                let transform = Inverse::at(a.rotation, b.rotation, t)?;
                // Interpolate relative keys before rounding away the small
                // displacement between large world coordinates. The object
                // reaches fraction t rather than u when its keys are padded.
                let from = start.pose.position - a.position;
                let to = end.pose.position - b.position;
                let mut offset = from * (1. - u) + to * u;
                if pad {
                    offset += (b.position - a.position) * (u - t);
                }
                let local = transform.apply(offset);
                if !local.is_finite() {
                    return None;
                }
                // Trace in the original, unscaled object coordinate system.
                match shape {
                    Shape::Sphere { center, .. } => *center = -local,
                    Shape::Box {
                        origin, inverse, ..
                    }
                    | Shape::Cylinder {
                        origin, inverse, ..
                    }
                    | Shape::Mesh {
                        origin, inverse, ..
                    } => {
                        *origin = local;
                        *inverse = Quat::IDENTITY;
                    }
                }
                transforms.push(transform);
            }
            for row in 0..self.height {
                let (az, el) = self.angles(column, row);
                let axis = ray(az, el);
                let i = (row * self.width + column) * echoes;
                if offsets.len() == 1 && echoes == 1 {
                    returns[i] = trace(&scene, &transforms, axis, self.near, self.far)?;
                    continue;
                }
                samples.clear();
                for &(theta, phi) in &offsets {
                    samples.push(trace(
                        &scene,
                        &transforms,
                        ray(az + theta, el + phi),
                        self.near,
                        self.far,
                    )?);
                }
                let reduced = reduce::reduce(&samples, beam.mode, axis)?;
                returns[i..i + echoes].copy_from_slice(&reduced[..echoes]);
            }
        }
        Some(WindowScan {
            column_times,
            returns,
        })
    }
}
