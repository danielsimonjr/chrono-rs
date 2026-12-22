//! The CPU form of the lidar, the radar and the geometric cameras on a scene.
//! `device.rs` packs the same rays for the shader.
use super::{Random, Ray, Scene, Shot};
use crate::{
    camera::{DepthCamera, Label, SurfacePixel},
    lidar::{self, Beam, Lidar},
    math::Vec3,
    radar::{self, Radar},
};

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
    /// start to the end of the exposure, as in `lidar_raygen.cu`. The layout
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
                    let ray = shot.ray(u, local, self.near, self.far)?;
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

impl Radar {
    /// Trace a scene in f64, one column after the other as in
    /// `radar_raygen.cu`. `velocity` is the world velocity of the sensor.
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
        for row in 0..self.height {
            for column in 0..self.width {
                let local = self.ray(column, row).2;
                let u = column as f64 / self.width as f64;
                let ray = shot.ray(u, local, self.near, self.far)?;
                let mut found = None;
                if let Some(hit) = scene.nearest(&ray) {
                    let o = &scene.objects()[hit.object];
                    let relative = scene.velocity(&ray, &hit) - velocity;
                    let rcs = scene.surface(&ray, &hit).map_or(0., |s| {
                        let gain = scene.materials()[s.material].radar_backscatter;
                        gain * s.normal.dot(ray.direction).abs().min(1.)
                    });
                    let velocity = shot.pose(u)?.1.conjugate().rotate(relative);
                    found = Some((hit.range, velocity, rcs, o.body));
                }
                returns.push(self.sample(column, row, found)?);
            }
        }
        Some(returns)
    }

    // Range, velocity in the sensor frame, cross section and body of a hit.
    pub(super) fn sample(
        &self,
        column: usize,
        row: usize,
        hit: Option<(f64, Vec3, f64, Option<usize>)>,
    ) -> Option<radar::Return> {
        let (azimuth, elevation, ray) = self.ray(column, row);
        let mut sample = radar::Return {
            azimuth,
            elevation,
            ..Default::default()
        };
        if let Some((range, velocity, rcs, body)) = hit {
            sample.range = range;
            sample.velocity = velocity;
            sample.radial_speed = velocity.dot(ray);
            sample.rcs = rcs;
            sample.body = body;
            if !velocity.is_finite() || !sample.radial_speed.is_finite() {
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
        for row in 0..self.height {
            for column in 0..self.width {
                let u = shot.sample(seed, row * self.width + column);
                let ray = shot.ray(u, self.direction(column, row)?, self.near, self.max_depth)?;
                image.push(match scene.nearest(&ray) {
                    None => self.background(),
                    Some(hit) => {
                        let surface = scene.surface(&ray, &hit);
                        let o = &scene.objects()[hit.object];
                        let material = surface.map_or(o.material, |s| s.material);
                        SurfacePixel {
                            depth: hit.range,
                            normal: surface.map_or(Vec3::ZERO, |s| s.normal),
                            label: scene.materials()[material].label,
                        }
                    }
                });
            }
        }
        Some(image)
    }

    pub(super) fn background(&self) -> SurfacePixel {
        SurfacePixel {
            depth: self.max_depth,
            normal: Vec3::ZERO,
            label: Label::default(),
        }
    }
}
