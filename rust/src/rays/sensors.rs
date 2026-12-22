//! The CPU form of the lidar, the radar and the geometric cameras on a scene.
//! `device.rs` packs the same rays for the shader.
use super::{Random, Ray, Scene, Shot};
use crate::{
    camera::{DepthCamera, Label, SurfacePixel},
    lidar::{self, Beam, Lidar},
    math::Vec3,
    radar::{self, Radar},
};

/// The ray of a lidar or a radar ends at this multiple of the maximum distance
/// of the sensor, as in `lidar_raygen.cu` and `radar_raygen.cu`. Nothing clips
/// a hit between the maximum distance and this end.
pub const TRACE_FACTOR: f64 = 1.5;

pub(super) fn buffer<T>(size: usize) -> Option<Vec<T>> {
    let mut data = Vec::new();
    data.try_reserve_exact(size).ok()?;
    Some(data)
}

impl Shot {
    /// World ray along a direction in the sensor frame, at a fraction of the
    /// exposure. Returns `None` when the two sensor rotations cancel.
    pub fn ray(&self, u: f64, local: Vec3, near: f64, far: f64) -> Option<Ray> {
        let (origin, rotation) = self.pose(u)?;
        Some(Ray {
            origin,
            direction: rotation.rotate(local).normalized(),
            time: self.time[0] + u * (self.time[1] - self.time[0]),
            near,
            far,
            ignore: self.ignore,
        })
    }

    /// The fraction of the exposure at which a pixel fires. A shot of zero
    /// duration has no motion.
    pub(super) fn sample(&self, seed: u32, pixel: usize) -> f64 {
        if self.time[1] > self.time[0] {
            Random::new(seed, pixel as u32).uniform()
        } else {
            0.
        }
    }
}

impl Lidar {
    /// Trace a scene in f64. The columns fire one after the other, from the
    /// start to the end of the exposure, as in `lidar_raygen.cu`. A ray ends at
    /// [TRACE_FACTOR] times the far distance. The layout
    /// of the returns is the one of [Lidar::scan_beam].
    pub fn scan_scene(&self, scene: &Scene, shot: &Shot, beam: Beam) -> Option<Vec<lidar::Return>> {
        if !shot.valid() {
            return None;
        }
        let size = self.width * self.height;
        let offsets = beam.offsets(size)?;
        let mut samples = buffer(size * offsets.len())?;
        for row in 0..self.height {
            for column in 0..self.width {
                let (azimuth, elevation) = self.angles(column, row);
                let u = column as f64 / self.width as f64;
                for &(theta, phi) in &offsets {
                    let local = lidar::ray(azimuth + theta, elevation + phi);
                    let ray = shot.ray(u, local, self.near, TRACE_FACTOR * self.far)?;
                    samples.push(scene.nearest(&ray).map_or_else(Default::default, |hit| {
                        let o = &scene.objects()[hit.object];
                        // A surface without a normal reflects nothing.
                        let intensity = scene.surface(&ray, &hit).map_or(0., |s| {
                            let gain = scene.materials()[s.material].lidar_intensity;
                            gain * s.normal.dot(ray.direction).abs().min(1.)
                        });
                        lidar::Return {
                            range: hit.range,
                            intensity,
                            body: o.body,
                            point: Vec3::ZERO,
                        }
                    }));
                }
            }
        }
        self.reduce(&samples, beam)
    }

    // One group of samples for each beam, in scan order.
    pub(super) fn reduce(
        &self,
        samples: &[lidar::Return],
        beam: Beam,
    ) -> Option<Vec<lidar::Return>> {
        let size = self.width * self.height;
        let echoes = beam.mode.returns_per_beam();
        let mut returns = buffer(size * echoes)?;
        for (i, group) in samples.chunks_exact(samples.len() / size).enumerate() {
            let (azimuth, elevation) = self.angles(i % self.width, i / self.width);
            let axis = lidar::ray(azimuth, elevation);
            if let ([sample], 1) = (group, echoes) {
                returns.push(lidar::Return {
                    point: axis * sample.range,
                    ..*sample
                });
            } else {
                let reduced = lidar::reduce::reduce(group, beam.mode, axis)?;
                returns.extend_from_slice(&reduced[..echoes]);
            }
        }
        Some(returns)
    }
}

/// What a radar or a geometric camera reads from the nearest surface. The normal
/// is zero for a surface that has none.
#[derive(Clone, Copy, Debug)]
pub(super) struct Sight {
    pub range: f64,
    pub object: usize,
    pub normal: Vec3,
    pub material: usize,
}

impl Scene {
    fn sight(&self, ray: &Ray) -> Option<Sight> {
        let hit = self.nearest(ray)?;
        let surface = self.surface(ray, &hit);
        Some(Sight {
            range: hit.range,
            object: hit.object,
            normal: surface.map_or(Vec3::ZERO, |s| s.normal),
            material: surface.map_or(self.objects()[hit.object].material, |s| s.material),
        })
    }
}

impl Radar {
    /// Trace a scene in f64, one column after the other as in
    /// `radar_raygen.cu`, to [TRACE_FACTOR] times the far distance. `velocity` is the world velocity of the sensor.
    /// The velocity of a return is relative to the sensor, also for a target
    /// at rest.
    pub fn scan_scene(
        &self,
        scene: &Scene,
        shot: &Shot,
        velocity: Vec3,
    ) -> Option<Vec<radar::Return>> {
        if !shot.valid() || !velocity.is_finite() {
            return None;
        }
        let mut returns = buffer(self.width * self.height)?;
        for pixel in 0..self.width * self.height {
            let (_, ray) = self.pixel(shot, pixel)?;
            returns.push(self.shade(scene, shot, velocity, pixel, scene.sight(&ray))?);
        }
        Some(returns)
    }

    /// The fraction of the exposure and the world ray of a pixel.
    pub(super) fn pixel(&self, shot: &Shot, pixel: usize) -> Option<(f64, Ray)> {
        let (column, row) = (pixel % self.width, pixel / self.width);
        let u = column as f64 / self.width as f64;
        let local = self.ray(column, row).2;
        Some((u, shot.ray(u, local, self.near, TRACE_FACTOR * self.far)?))
    }

    pub(super) fn shade(
        &self,
        scene: &Scene,
        shot: &Shot,
        velocity: Vec3,
        pixel: usize,
        sight: Option<Sight>,
    ) -> Option<radar::Return> {
        let (azimuth, elevation, axis) = self.ray(pixel % self.width, pixel / self.width);
        let mut sample = radar::Return {
            azimuth,
            elevation,
            ..Default::default()
        };
        if let Some(sight) = sight {
            let (u, ray) = self.pixel(shot, pixel)?;
            let o = &scene.objects()[sight.object];
            let at_rest = o.velocity == Vec3::ZERO && o.spin == Vec3::ZERO;
            let target = scene.velocity(&ray, sight.object, sight.range);
            let relative = self.relative(target, velocity, at_rest);
            let gain = scene.materials()[sight.material].radar_backscatter;
            sample.range = sight.range;
            sample.velocity = shot.pose(u)?.1.conjugate().rotate(relative);
            sample.radial_speed = sample.velocity.dot(axis);
            sample.rcs = gain * sight.normal.dot(ray.direction).abs().min(1.);
            sample.body = scene.objects()[sight.object].body;
            if !sample.velocity.is_finite() || !sample.radial_speed.is_finite() {
                return None;
            }
        }
        Some(sample)
    }
}

impl DepthCamera {
    /// Depth, normal and label of each pixel of a scene in f64. During an
    /// exposure with a duration, each pixel fires at a random time from
    /// `seed`, as in the shaders of the depth, normal and segmentation
    /// cameras. The body of an object without a normal has a zero normal.
    pub fn surfaces_scene(
        &self,
        scene: &Scene,
        shot: &Shot,
        seed: u32,
    ) -> Option<Vec<SurfacePixel>> {
        if !shot.valid() {
            return None;
        }
        let mut image = buffer(self.width * self.height)?;
        for pixel in 0..self.width * self.height {
            let (u, local) = self.pixel(shot, seed, pixel)?;
            let ray = shot.ray(u, local, self.near, self.max_depth)?;
            image.push(self.shade(scene, scene.sight(&ray)));
        }
        Some(image)
    }

    /// The fraction of the exposure and the direction of a pixel.
    pub(super) fn pixel(&self, shot: &Shot, seed: u32, pixel: usize) -> Option<(f64, Vec3)> {
        let direction = self.direction(pixel % self.width, pixel / self.width)?;
        Some((shot.sample(seed, pixel), direction))
    }

    pub(super) fn shade(&self, scene: &Scene, sight: Option<Sight>) -> SurfacePixel {
        match sight {
            None => SurfacePixel {
                depth: self.max_depth,
                normal: Vec3::ZERO,
                label: Label::default(),
            },
            Some(sight) => SurfacePixel {
                depth: sight.range,
                normal: sight.normal,
                label: scene.materials()[sight.material].label,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::Frame,
        rays::{Geometry, Material, Object},
    };

    // A wall whose face is `distance` metres ahead of the sensor.
    fn wall(distance: f64) -> Scene {
        let pose = Frame {
            position: Vec3::new(distance + 1., 0., 0.),
            ..Frame::IDENTITY
        };
        let half = Vec3::new(1., 50., 50.);
        Scene::new(
            vec![Object::new(Geometry::Box { half }, pose)],
            vec![Material::default()],
            [0.; 2],
        )
        .unwrap()
    }

    // lidar_raygen.cu:61 and 141 and radar_raygen.cu:62 trace to 1.5 times the
    // maximum distance and clip nothing after that.
    #[test]
    fn lidar_and_radar_trace_one_and_a_half_times_the_maximum_distance() {
        let shot = Shot::still(Frame::IDENTITY, 0., None);
        let lidar = Lidar::new(1, 1, 0., 0., 0., 1e-3, 100.).unwrap();
        let radar = Radar::new(1, 1, 0., 0., 1e-3, 100.).unwrap();
        for (distance, hit) in [(120., true), (149.9, true), (150.1, false)] {
            let scene = wall(distance);
            let r = lidar.scan_scene(&scene, &shot, Beam::default()).unwrap()[0].range;
            assert_eq!(r > 0., hit, "lidar at {distance}");
            if hit {
                assert!((r - distance).abs() < 1e-9);
            }
            let r = radar.scan_scene(&scene, &shot, Vec3::ZERO).unwrap()[0].range;
            assert_eq!(r > 0., hit, "radar at {distance}");
        }
    }
}
