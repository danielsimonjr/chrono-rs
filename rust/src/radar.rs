//! Instantaneous radar following Chrono's radar_raygen.cu and radar_shader.cuh.
//! Angles in radians use X forward, Y left and Z up in the sensor frame.

use crate::{
    lidar::{ray, valid_grid, Scene, MAX_RAYS},
    math::{Frame, Quat, Vec3},
    physics::System,
};
use std::f64::consts::{FRAC_PI_2, PI};

mod dbscan;

pub use dbscan::{run as dbscan, run_with as dbscan_with, CHECK_LIMIT, VISIT_LIMIT};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Return {
    /// Slant range in metres. A miss retains only the pixel angles.
    pub range: f64,
    pub azimuth: f64,
    pub elevation: f64,
    /// Relative velocity of the hit surface in sensor coordinates (m/s).
    pub velocity: Vec3,
    /// Backscatter coefficient times the absolute incidence cosine.
    pub rcs: f64,
    pub body: Option<usize>,
    /// Projection of relative velocity along the beam, positive when receding.
    pub radial_speed: f64,
}

impl Return {
    fn valid(&self) -> bool {
        (-PI..=PI).contains(&self.azimuth)
            && (-FRAC_PI_2..=FRAC_PI_2).contains(&self.elevation)
            && self.velocity.is_finite()
            && self.radial_speed.is_finite()
            && match self.body {
                Some(_) => {
                    self.range.is_finite()
                        && self.range > 0.
                        && self.rcs.is_finite()
                        && self.rcs >= 0.
                }
                None => {
                    self.range == 0.
                        && self.rcs == 0.
                        && self.velocity == Vec3::ZERO
                        && self.radial_speed == 0.
                }
            }
    }

    /// Cartesian hit in the sensor frame, including hits with zero backscatter.
    pub fn position(&self) -> Option<Vec3> {
        self.body?;
        self.valid()
            .then(|| ray(self.azimuth, self.elevation) * self.range)
    }
}

/// A clustered return of ChFilterRadarProcess (`RadarXYZReturn`), with
/// the f32 values of the C++ widened to f64.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Index of the return in the input scan, which the C++ does not keep.
    pub ray: usize,
    /// Position in the sensor frame in metres.
    pub position: Vec3,
    /// Doppler velocity of the return in m/s.
    pub velocity: Vec3,
    /// Backscatter amplitude of the return.
    pub amplitude: f64,
    /// One-based cluster number, the `objectId` of the output.
    pub cluster: usize,
}

/// One entry of `centroids`, `avg_velocity` and `amplitudes` of the radar
/// buffer, in sensor coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cluster {
    pub count: usize,
    /// Unweighted mean position of the core members in metres.
    pub centroid: Vec3,
    /// Unweighted mean Doppler velocity of the core members in m/s.
    pub velocity: Vec3,
    /// Sum of the member amplitudes.
    pub amplitude: f64,
}

/// The output buffer of ChFilterRadarProcess (`RadarBufferT`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Processed {
    /// The clustered returns, cluster by cluster in member order
    /// (`Beam_return_count` entries).
    pub points: Vec<Point>,
    /// One entry per cluster (`Num_clusters`).
    pub clusters: Vec<Cluster>,
    /// Sampled positive returns outside every cluster (`invalid_returns`).
    pub invalid: usize,
}

/// Bins above this size keep a random tenth (`ChFilterRadarProcess.cpp:74`).
pub const SAMPLE_THRESHOLD: usize = 10_000;

/// `ChFilterRadarProcess::Apply` on the CPU path, in f32 as compiled, with
/// the epsilon (m) and the neighbor count that the C++ fixes at 1 and 1.
///
/// The returns with a positive amplitude are binned by body in increasing
/// order and kept in scan order within a bin. A bin above
/// [SAMPLE_THRESHOLD] returns is shuffled by `std::shuffle` with a fresh
/// `std::default_random_engine` and cut to `size * 0.1` returns. Both are
/// those of libstdc++ (GCC): `minstd_rand0` and its shuffle algorithm. A
/// C++ build with libc++ or MSVC keeps other returns. The DBSCAN
/// of Dbscan.cpp then groups the binned points across bodies; a core point
/// needs `min_neighbors` other points within `epsilon`. Only core points
/// are kept, numbered by cluster. Sums run in f32 in member order.
///
/// Inputs are rounded to f32. Where the tree of the DBSCAN passes
/// [VISIT_LIMIT], a grid gives the same clusters with the members of each
/// cluster in input order, so the f32 sums can differ in the last bits.
/// Returns `None` for an invalid return, a value that does not fit f32, a
/// non-finite statistic, invalid settings or a grid that passes
/// [CHECK_LIMIT].
///
/// The DBSCAN range is inclusive on both sides of a splitting plane of its
/// kd-tree; [process_with] with `compiled_quirks` gives the compiled tree
/// (see [dbscan_with]).
pub fn process(returns: &[Return], epsilon: f64, min_neighbors: usize) -> Option<Processed> {
    process_with(returns, epsilon, min_neighbors, false)
}

/// [process], with the compiled range test of Kdtree.cpp:156 when
/// `compiled_quirks` is true.
pub fn process_with(
    returns: &[Return],
    epsilon: f64,
    min_neighbors: usize,
    compiled_quirks: bool,
) -> Option<Processed> {
    let eps = epsilon as f32;
    if returns.len() > MAX_RAYS
        || !(1..=MAX_RAYS).contains(&min_neighbors)
        || !eps.is_finite()
        || eps <= 0.
    {
        return None;
    }
    // RadarToXYZ in float with correctly rounded cosf and sinf.
    let f32_of = |x: f64| Some(x as f32).filter(|v| v.is_finite());
    let cos = |x: f32| (f64::from(x)).cos() as f32;
    let sin = |x: f32| (f64::from(x)).sin() as f32;
    let mut binned = Vec::new();
    for (ray, hit) in returns.iter().enumerate() {
        if !hit.valid() {
            return None;
        }
        let amplitude = f32_of(hit.rcs)?;
        let (Some(body), true) = (hit.body, amplitude > 0.) else {
            continue;
        };
        let (range, azimuth, elevation) =
            (f32_of(hit.range)?, hit.azimuth as f32, hit.elevation as f32);
        let v = hit.velocity;
        let proj = range * cos(elevation);
        binned.try_reserve(1).ok()?;
        binned.push((
            body,
            ray,
            [
                proj * cos(azimuth),
                proj * sin(azimuth),
                range * sin(elevation),
            ],
            [f32_of(v.x)?, f32_of(v.y)?, f32_of(v.z)?],
            amplitude,
        ));
    }
    binned.sort_by_key(|b| b.0);
    let mut kept = Vec::new();
    kept.try_reserve_exact(binned.len()).ok()?;
    for bin in binned.chunk_by_mut(|a, b| a.0 == b.0) {
        if bin.len() > SAMPLE_THRESHOLD {
            crate::noise::Minstd0::new(1).shuffle(bin)?;
            let keep = (bin.len() as f64 * 0.1) as usize;
            kept.extend_from_slice(&bin[..keep]);
        } else {
            kept.extend_from_slice(bin);
        }
    }
    let positions: Vec<[f32; 3]> = kept.iter().map(|b| b.2).collect();
    let groups = dbscan::run_with(
        &positions,
        eps,
        u32::try_from(min_neighbors).ok()?,
        compiled_quirks,
    )?;
    let mut points = Vec::new();
    points
        .try_reserve_exact(groups.iter().map(Vec::len).sum())
        .ok()?;
    let mut clusters = Vec::new();
    clusters.try_reserve_exact(groups.len()).ok()?;
    let widen = |v: [f32; 3]| Vec3::new(v[0].into(), v[1].into(), v[2].into());
    for (i, members) in groups.iter().enumerate() {
        let (mut centroid, mut velocity, mut amplitude) = ([0f32; 3], [0f32; 3], 0f32);
        for &m in members {
            let (_, ray, p, v, a) = kept[m as usize];
            for k in 0..3 {
                centroid[k] += p[k];
                velocity[k] += v[k];
            }
            amplitude += a;
            points.push(Point {
                ray,
                position: widen(p),
                velocity: widen(v),
                amplitude: a.into(),
                cluster: i + 1,
            });
        }
        let inverse = 1. / members.len() as f32;
        let (centroid, velocity) = (centroid.map(|c| c * inverse), velocity.map(|c| c * inverse));
        if !(centroid.iter().chain(&velocity).all(|c| c.is_finite()) && amplitude.is_finite()) {
            return None;
        }
        clusters.push(Cluster {
            count: members.len(),
            centroid: widen(centroid),
            velocity: widen(velocity),
            amplitude: amplitude.into(),
        });
    }
    Some(Processed {
        invalid: kept.len() - points.len(),
        points,
        clusters,
    })
}

/// The velocities of a compiled back-end of ChRadarSensor, for
/// [Radar::compiled_quirks]. Both report a target at rest with the velocity
/// zero, also for a moving radar. OptiX tests the velocity of the hit point
/// (`radar_raygen.cu:66-72`), Vulkan the speed and the spin of the body
/// (`ChFilterVulkanRTRender.cpp:3691`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompiledRadar {
    /// `ChOptixEngine.cpp:784-788` takes the world angular velocity of the body
    /// times the offset in body axes and turns it by the offset rotation.
    Optix,
    /// `ChFilterVulkanRTRender.cpp:3670` takes the velocity of the body only.
    Vulkan,
}

/// The world velocity in m/s of a radar at `offset` on a body with the world
/// velocity `velocity`, the world angular velocity `spin` in rad/s and the
/// rotation `rotation`. `None` gives the velocity of the origin of the radar.
pub fn mount_velocity(
    compiled: Option<CompiledRadar>,
    velocity: Vec3,
    spin: Vec3,
    rotation: Quat,
    offset: Frame,
) -> Vec3 {
    match compiled {
        None => velocity + spin.cross(rotation.rotate(offset.position)),
        Some(CompiledRadar::Optix) => {
            velocity + offset.rotation.rotate(spin.cross(offset.position))
        }
        Some(CompiledRadar::Vulkan) => velocity,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Radar {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) fov: f64,
    pub(crate) vertical_fov: f64,
    pub(crate) near: f64,
    pub(crate) far: f64,
    /// `None` reports every velocity relative to the radar. A back-end gives
    /// the velocity zero to a target at rest, as that back-end of Chrono does.
    pub compiled_quirks: Option<CompiledRadar>,
}

impl Radar {
    /// Full angular spans about the forward axis and exclusive clipping
    /// distances in metres. A zero span repeats the corresponding angle.
    pub fn new(
        width: usize,
        height: usize,
        fov: f64,
        vertical_fov: f64,
        near: f64,
        far: f64,
    ) -> Option<Self> {
        if !valid_grid(width, height, fov, near, far) || !(0.0..=PI).contains(&vertical_fov) {
            return None;
        }
        Some(Self {
            width,
            height,
            fov,
            vertical_fov,
            near,
            far,
            compiled_quirks: None,
        })
    }

    /// Columns and rows of rays.
    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// `GetHFOV` in radians.
    pub fn h_fov(&self) -> f64 {
        self.fov
    }

    /// `GetVFOV` in radians.
    pub fn v_fov(&self) -> f64 {
        self.vertical_fov
    }

    /// `GetMaxDistance` in metres.
    pub fn far(&self) -> f64 {
        self.far
    }

    /// `GetClipNear` in metres.
    pub fn near(&self) -> f64 {
        self.near
    }

    /// The velocity of a return from a target with the world velocity
    /// `target` at the hit point, relative to the radar with the world velocity
    /// `velocity`. `body` holds the world velocity and the world spin of the
    /// target body. A compiled back-end gives a target at rest the velocity
    /// zero: OptiX when the f32 velocity of the hit point is zero
    /// (`radar_raygen.cu:66-72`), Vulkan when the speed and the spin of the
    /// body are at most 1e-6 (`CH_VKRT_EPS`, `ChFilterVulkanRTRender.cpp:3691`).
    pub(crate) fn relative(&self, target: Vec3, velocity: Vec3, body: (Vec3, Vec3)) -> Vec3 {
        let at_rest = match self.compiled_quirks {
            None => false,
            Some(CompiledRadar::Optix) => [target.x, target.y, target.z]
                .iter()
                .all(|&v| v as f32 == 0.),
            Some(CompiledRadar::Vulkan) => body.0.norm() <= 1e-6 && body.1.norm() <= 1e-6,
        };
        if at_rest {
            Vec3::ZERO
        } else {
            target - velocity
        }
    }

    pub(crate) fn ray(&self, column: usize, row: usize) -> (f64, f64, Vec3) {
        let azimuth = ((column as f64 + 0.5) / self.width as f64 - 0.5) * self.fov;
        let elevation = ((row as f64 + 0.5) / self.height as f64 - 0.5) * self.vertical_fov;
        (azimuth, elevation, ray(azimuth, elevation))
    }

    /// Unit direction through a pixel center, before sensor rotation.
    pub fn direction(&self, column: usize, row: usize) -> Option<Vec3> {
        (column < self.width && row < self.height).then(|| self.ray(column, row).2)
    }

    /// Trace one snapshot in row-major order, starting at the lowest elevation
    /// and azimuth. Supply the sensor origin's world velocity and optionally
    /// exclude its mounting body. Empty backscatter means unity for all bodies.
    pub fn scan(
        &self,
        system: &System,
        pose: Frame,
        velocity: Vec3,
        ignore: Option<usize>,
        backscatter: &[f64],
    ) -> Option<Vec<Return>> {
        let bodies = system.bodies();
        if !velocity.is_finite()
            || ignore.is_some_and(|id| id >= bodies.len())
            || (!backscatter.is_empty() && backscatter.len() != bodies.len())
            || backscatter.iter().any(|k| !k.is_finite() || *k < 0.)
        {
            return None;
        }
        let scene = Scene::new(system, pose, ignore)?;
        let rotation = pose.rotation.normalized();
        let mut returns = Vec::new();
        returns.try_reserve_exact(self.width * self.height).ok()?;
        for row in 0..self.height {
            for column in 0..self.width {
                let (azimuth, elevation, ray) = self.ray(column, row);
                let hit = scene.trace(ray, self.near, self.far);
                let mut sample = Return {
                    azimuth,
                    elevation,
                    ..Return::default()
                };
                if let Some(id) = hit.body {
                    let body = &bodies[id];
                    // Work relative to the sensor origin to avoid adding a small
                    // range to a large world position and subtracting it again.
                    let arm = rotation.rotate(hit.point) - (body.position - pose.position);
                    let target = body.velocity + body.angular_velocity.cross(arm);
                    let motion = (body.velocity, body.angular_velocity);
                    let relative = self.relative(target, velocity, motion);
                    sample.velocity = rotation.conjugate().rotate(relative);
                    sample.radial_speed = sample.velocity.dot(ray);
                    if !sample.velocity.is_finite() || !sample.radial_speed.is_finite() {
                        return None;
                    }
                    sample.body = Some(id);
                    sample.range = hit.range;
                    sample.rcs = hit.intensity * backscatter.get(id).copied().unwrap_or(1.);
                }
                returns.push(sample);
            }
        }
        Some(returns)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Body;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

    fn sphere(position: Vec3) -> Body {
        let mut body = Body::new(1., position).unwrap();
        body.radius = 1.;
        body
    }

    #[test]
    fn pixel_centers_and_miss_angles_agree() {
        let radar = Radar::new(2, 2, TAU, PI, 0., 9.).unwrap();
        let misses = radar
            .scan(&System::default(), Frame::IDENTITY, Vec3::ZERO, None, &[])
            .unwrap();
        for (i, miss) in misses.into_iter().enumerate() {
            let y = if i % 2 == 0 { -1. } else { 1. };
            let z = if i < 2 { -1. } else { 1. };
            assert_eq!(
                miss,
                Return {
                    azimuth: y * FRAC_PI_2,
                    elevation: z * FRAC_PI_4,
                    ..Return::default()
                }
            );
            let expected = Vec3::new(0., y, z).normalized();
            assert!((radar.direction(i % 2, i / 2).unwrap() - expected).norm() < 1e-14);
        }
        assert!(radar.direction(2, 1).is_none());
        assert!(radar.direction(0, 2).is_none());
    }

    #[test]
    fn moving_sensor_sees_stationary_target_and_can_ignore_mount() {
        let mut system = System::default();
        let mount = system.add_body(sphere(Vec3::X));
        let target = system.add_body(sphere(Vec3::new(1., 5., 0.)));
        let pose = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let radar = Radar::new(1, 1, TAU, PI, 0., 5.).unwrap();
        let hit = radar
            .scan(&system, pose, Vec3::new(1., 2., 3.), Some(mount), &[])
            .unwrap()[0];
        assert_eq!(hit.body, Some(target));
        assert!((hit.range - 4.).abs() < 1e-13);
        assert!((hit.velocity - Vec3::new(-2., 1., -3.)).norm() < 1e-13);
        assert!((hit.radial_speed + 2.).abs() < 1e-13);
        assert!((hit.rcs - 1.).abs() < 1e-13);
    }

    #[test]
    fn off_center_hit_uses_spin_and_incidence() {
        let mut body = sphere(Vec3::new(5., 0.6, 0.));
        body.angular_velocity = 5. * Vec3::Z;
        body.velocity = Vec3::new(2., 3., 0.);
        let mut system = System::default();
        system.add_body(body);
        let radar = Radar::new(1, 1, 0., 0., 0., 6.).unwrap();
        let hit = radar
            .scan(&system, Frame::IDENTITY, Vec3::X + Vec3::Y, None, &[2.])
            .unwrap()[0];
        assert!((hit.range - 4.2).abs() < 1e-13);
        assert!((hit.velocity - Vec3::new(4., -2., 0.)).norm() < 1e-13);
        assert!((hit.radial_speed - 4.).abs() < 1e-13);
        assert!((hit.rcs - 1.6).abs() < 1e-13);
    }

    #[test]
    fn radial_speed_projects_onto_each_beam() {
        let mut system = System::default();
        let mut body = sphere(5. * Vec3::Y);
        body.velocity = Vec3::new(7., 3., 1.);
        system.add_body(body);
        let radar = Radar::new(2, 1, TAU, 0., 0., 6.).unwrap();
        let hits = radar
            .scan(&system, Frame::IDENTITY, Vec3::ZERO, None, &[])
            .unwrap();
        assert_eq!(hits[0].body, None);
        assert_eq!(hits[1].body, Some(0));
        assert!((hits[1].radial_speed - 3.).abs() < 1e-13);
    }

    #[test]
    fn exclusive_far_clip_and_invalid_inputs() {
        let mut system = System::default();
        system.add_body(sphere(5. * Vec3::X));
        let radar = Radar::new(1, 1, 0., 0., 0., 4.).unwrap();
        let scan = |values: &[f64]| radar.scan(&system, Frame::IDENTITY, Vec3::ZERO, None, values);
        assert_eq!(scan(&[]).unwrap(), [Return::default()]);
        for values in [&[-1.][..], &[f64::NAN], &[1., 2.]] {
            assert!(scan(values).is_none());
        }
        for (w, h) in [(0, 1), (usize::MAX, 2), (MAX_RAYS, 2)] {
            assert!(Radar::new(w, h, 0., 0., 0., 1.).is_none());
        }
        assert!(Radar::new(1, 1, 0., PI + 0.01, 0., 1.).is_none());
        assert!(Radar::new(1, 1, 0., 0., 1., 1.).is_none());
        assert!(Radar::new(1, 1, f64::NAN, 0., 0., 1.).is_none());
    }

    // A body at the origin turned by 90 degrees about Z and spinning at 2 rad/s
    // about Z, with a radar at 1 m along its X axis turned by 90 degrees about X.
    #[test]
    fn the_compiled_back_ends_give_their_mount_velocities() {
        let rotation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        let offset = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::X, FRAC_PI_2));
        let (v, w) = (Vec3::new(0.5, 0., 0.), Vec3::new(0., 0., 2.));
        let close = |a: Vec3, b: Vec3| (a - b).norm() < 1e-15;
        // The arm is world Y, so the spin adds -2 along world X.
        assert!(close(
            mount_velocity(None, v, w, rotation, offset),
            Vec3::new(-1.5, 0., 0.)
        ));
        // w x offset is +2 along Y, which the offset rotation turns to +Z.
        let optix = mount_velocity(Some(CompiledRadar::Optix), v, w, rotation, offset);
        assert!(close(optix, Vec3::new(0.5, 0., 2.)), "{optix:?}");
        assert_eq!(
            mount_velocity(Some(CompiledRadar::Vulkan), v, w, rotation, offset),
            v
        );
    }

    #[test]
    fn the_compiled_back_ends_report_targets_at_rest_without_velocity() {
        let mut system = System::default();
        system.add_body(sphere(Vec3::new(10., 0., 0.)));
        let mut radar = Radar::new(1, 1, 0., 0., 0., 100.).unwrap();
        let velocity = Vec3::new(3., 0., 0.);
        let scan = |radar: &Radar, system: &System| {
            radar
                .scan(system, Frame::IDENTITY, velocity, None, &[])
                .unwrap()[0]
        };
        assert_eq!(scan(&radar, &system).radial_speed, -3.);
        for quirks in [CompiledRadar::Optix, CompiledRadar::Vulkan] {
            radar.compiled_quirks = Some(quirks);
            let hit = scan(&radar, &system);
            assert_eq!(
                (hit.range, hit.velocity, hit.radial_speed),
                (9., Vec3::ZERO, 0.)
            );
        }
        // A moving target keeps its relative velocity.
        system.body_mut(0).unwrap().velocity = Vec3::new(1., 0., 0.);
        assert_eq!(scan(&radar, &system).radial_speed, -2.);
    }

    // radar_raygen.cu:66-72 tests the velocity of the hit point, and
    // ChFilterVulkanRTRender.cpp:3691 the speed and the spin of the body
    // against CH_VKRT_EPS = 1e-6.
    #[test]
    fn each_compiled_back_end_has_its_own_test_of_rest() {
        let mut system = System::default();
        system.add_body(sphere(Vec3::new(10., 0., 0.)));
        let mut radar = Radar::new(1, 1, 0., 0., 0., 100.).unwrap();
        let velocity = Vec3::new(3., 0., 0.);
        let speed = |radar: &Radar, system: &System| {
            radar
                .scan(system, Frame::IDENTITY, velocity, None, &[])
                .unwrap()[0]
                .radial_speed
        };
        // The spin cancels the velocity at the hit point (9, 0, 0).
        let body = system.body_mut(0).unwrap();
        body.velocity = Vec3::new(0., 2., 0.);
        body.angular_velocity = Vec3::new(0., 0., 2.);
        let expected = [(None, -3.), (Some(CompiledRadar::Optix), 0.)];
        for (quirks, radial) in expected
            .into_iter()
            .chain([(Some(CompiledRadar::Vulkan), -3.)])
        {
            radar.compiled_quirks = quirks;
            assert_eq!(speed(&radar, &system), radial, "{quirks:?}");
        }
        // A body slower than 1e-6 m/s is at rest for Vulkan only.
        let body = system.body_mut(0).unwrap();
        body.velocity = Vec3::new(5e-7, 0., 0.);
        body.angular_velocity = Vec3::new(0., 0., 9e-7);
        for (quirks, radial) in expected
            .into_iter()
            .chain([(Some(CompiledRadar::Vulkan), 0.)])
        {
            radar.compiled_quirks = quirks;
            let at_rest = radial == 0. && quirks != Some(CompiledRadar::Optix);
            let s = speed(&radar, &system);
            assert!(
                if at_rest {
                    s == 0.
                } else {
                    (s + 3. - 5e-7).abs() < 1e-12
                },
                "{quirks:?} {s}"
            );
        }
    }
}
