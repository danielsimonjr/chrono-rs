//! Ideal single-sample CPU LiDAR following `src/chrono_sensor/optix/shaders/`
//! (`lidar_raygen.cu`, `lidar_shader.cuh`, `sphere.cu` and `box.cu`).
//! A scan samples rigid collision shapes at one instant with unit reflectivity.
//! Coordinates are X forward, Y left, Z up. Angles are in radians.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::System,
};
use std::f64::consts::{FRAC_PI_2, TAU};

/// Bound storage for the row-major output, including on wasm32.
pub const MAX_RAYS: usize = 1 << 21;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Return {
    /// Distance in metres, or zero for a miss.
    pub range: f64,
    /// Absolute cosine of the incidence angle, or zero for a miss.
    pub intensity: f64,
    pub body: Option<usize>,
    /// Sensor-local hit coordinates, or the origin for a miss.
    pub point: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct Lidar {
    width: usize,
    height: usize,
    h_fov: f64,
    min_elevation: f64,
    max_elevation: f64,
    near: f64,
    far: f64,
}

impl Lidar {
    /// Near and far are the actual, exclusive ray clipping distances in
    /// metres. Use zero horizontal field of view for a single forward column.
    pub fn new(
        width: usize,
        height: usize,
        h_fov: f64,
        min_elevation: f64,
        max_elevation: f64,
        near: f64,
        far: f64,
    ) -> Option<Self> {
        if !(1..=MAX_RAYS).contains(&width.checked_mul(height)?)
            || !(0.0..=TAU).contains(&h_fov)
            || !(-FRAC_PI_2..=FRAC_PI_2).contains(&min_elevation)
            || !(min_elevation..=FRAC_PI_2).contains(&max_elevation)
            || !far.is_finite()
            || !(0.0..far).contains(&near)
        {
            return None;
        }
        Some(Self {
            width,
            height,
            h_fov,
            min_elevation,
            max_elevation,
            near,
            far,
        })
    }

    /// Unit ray in sensor coordinates. Chrono includes both angular endpoints
    /// and uses the lower endpoint on an axis with only one sample.
    pub fn direction(&self, column: usize, row: usize) -> Option<Vec3> {
        if column >= self.width || row >= self.height {
            return None;
        }
        let u = column as f64 / (self.width - 1).max(1) as f64;
        let v = row as f64 / (self.height - 1).max(1) as f64;
        let (s, c) = (u * self.h_fov - 0.5 * self.h_fov).sin_cos();
        let (z, xy) =
            (self.min_elevation + v * (self.max_elevation - self.min_elevation)).sin_cos();
        Some(Vec3::new(xy * c, xy * s, z))
    }

    /// Trace the closest visible surface for each pixel at a world-space
    /// sensor pose. Optionally skip the mounting body. Output is indexed by
    /// `row * width + column`, starting at minimum elevation and azimuth.
    /// Returns None for invalid geometry or failed buffer allocation.
    pub fn scan(&self, system: &System, pose: Frame, ignore: Option<usize>) -> Option<Vec<Return>> {
        if !pose.position.is_finite() || !pose.rotation.is_finite() || pose.rotation.norm() <= 0. {
            return None;
        }
        let rotation = pose.rotation.normalized();
        // Precompute the origin in each shape's local frame once per scan.
        let mut shapes = Vec::new();
        for (id, body) in system.bodies().iter().enumerate() {
            if Some(id) == ignore || (body.radius == 0. && body.cuboid.is_none()) {
                continue;
            }
            if !body.position.is_finite() || !body.radius.is_finite() || body.radius < 0. {
                return None;
            }
            let center = body.position - pose.position;
            let shape = if let Some(cuboid) = body.cuboid {
                if body.radius != 0.
                    || !body.orientation.is_finite()
                    || body.orientation.norm() <= 0.
                {
                    return None;
                }
                let inverse = body.orientation.normalized().conjugate();
                Shape::Box {
                    origin: inverse.rotate(-center),
                    inverse,
                    half: cuboid.lengths() * 0.5,
                }
            } else {
                Shape::Sphere {
                    center,
                    radius: body.radius,
                }
            };
            shapes.push((id, shape));
        }
        let mut points = Vec::new();
        points.try_reserve_exact(self.width * self.height).ok()?;
        for row in 0..self.height {
            for column in 0..self.width {
                let local = self.direction(column, row)?;
                let direction = rotation.rotate(local).normalized();
                let mut hit = Return::default();
                let mut far = self.far;
                for &(id, shape) in &shapes {
                    if let Some((range, intensity)) = shape.trace(direction, self.near, far) {
                        far = range;
                        hit = Return {
                            range,
                            intensity: intensity.min(1.),
                            body: Some(id),
                            point: local * range,
                        };
                    }
                }
                points.push(hit);
            }
        }
        Some(points)
    }
}

#[derive(Clone, Copy)]
enum Shape {
    Sphere {
        center: Vec3,
        radius: f64,
    },
    Box {
        origin: Vec3,
        inverse: Quat,
        half: Vec3,
    },
}

impl Shape {
    fn trace(self, direction: Vec3, near: f64, far: f64) -> Option<(f64, f64)> {
        match self {
            Self::Sphere { center, radius } => {
                // Project onto a unit ray to avoid subtracting large squared
                // ranges for small, distant targets. Tangencies are misses.
                let projection = direction.dot(center);
                let chord_sq = radius * radius - center.cross(direction).norm_squared();
                if chord_sq <= 0. {
                    return None;
                }
                let chord = chord_sq.sqrt();
                let entry = projection - chord;
                let range = if entry > near {
                    entry
                } else {
                    projection + chord
                };
                (range > near && range < far).then_some((range, chord / radius))
            }
            Self::Box {
                origin,
                inverse,
                half,
            } => {
                let d = inverse.rotate(direction);
                let mut entry = (f64::NEG_INFINITY, 0.);
                let mut exit = (f64::INFINITY, 0.);
                // Track which slab limits each endpoint. Its unit normal
                // selects one component of the ray for the intensity.
                for (o, v, h) in [
                    (origin.x, d.x, half.x),
                    (origin.y, d.y, half.y),
                    (origin.z, d.z, half.z),
                ] {
                    if v == 0. {
                        if o.abs() > h {
                            return None;
                        }
                        continue;
                    }
                    let a = (-h - o) / v;
                    let b = (h - o) / v;
                    if a.min(b) > entry.0 {
                        entry = (a.min(b), v.abs());
                    }
                    if a.max(b) < exit.0 {
                        exit = (a.max(b), v.abs());
                    }
                    if entry.0 > exit.0 {
                        return None;
                    }
                }
                let hit = if entry.0 > near { entry } else { exit };
                (hit.0 > near && hit.0 < far).then_some(hit)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Body;
    use std::f64::consts::{FRAC_PI_4, PI};

    fn scanner(near: f64, far: f64) -> Lidar {
        Lidar::new(1, 1, 0., 0., 0., near, far).unwrap()
    }

    fn sphere(center: Vec3, radius: f64) -> Body {
        let mut b = Body::new(1., center).unwrap();
        b.radius = radius;
        b
    }

    #[test]
    fn single_sample_shader_directions_and_row_order() {
        let lidar = Lidar::new(3, 2, PI, 0., FRAC_PI_2, 0., 10.).unwrap();
        let mut system = System::default();
        for (id, axis) in [-Vec3::Y, Vec3::X, Vec3::Y, Vec3::Z]
            .into_iter()
            .enumerate()
        {
            assert!((lidar.direction(id % 3, id / 3).unwrap() - axis).norm() < 1e-12);
            system.add_body(sphere(5. * axis, 1.));
        }
        let hits = lidar.scan(&system, Frame::IDENTITY, None).unwrap();
        let ids: Vec<_> = hits.iter().map(|h| h.body.unwrap()).collect();
        assert_eq!(ids, [0, 1, 2, 3, 3, 3]);
        let single = Lidar::new(1, 1, PI, 0., FRAC_PI_2, 0., 10.).unwrap();
        assert!((single.direction(0, 0).unwrap() + Vec3::Y).norm() < 1e-12);
        assert!(single.direction(1, 0).is_none());
    }

    #[test]
    fn nearest_surface_ignore_and_strict_clipping() {
        let mut system = System::default();
        system.add_body(sphere(8. * Vec3::X, 1.));
        system.add_body(sphere(4. * Vec3::X, 1.));
        let read = |near, far, skip| {
            scanner(near, far)
                .scan(&system, Frame::IDENTITY, skip)
                .unwrap()[0]
        };
        assert_eq!(read(0., 10., None).range, 3.);
        assert_eq!(read(0., 10., Some(1)).range, 7.);
        assert_eq!(read(3., 10., None).range, 5.);
        assert_eq!(read(0., 3., None), Return::default());
    }

    #[test]
    fn rotated_pose_and_box_incidence() {
        let mut system = System::default();
        let mut b = Body::cuboid(1., Vec3::new(1., 5., 0.), Vec3::new(2., 4., 2.)).unwrap();
        b.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_4);
        system.add_body(b);
        let pose = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let hit = scanner(0., 10.).scan(&system, pose, None).unwrap()[0];
        assert!((hit.point - (5. - 2_f64.sqrt()) * Vec3::X).norm() < 1e-12);
        assert!((hit.intensity - FRAC_PI_4.cos()).abs() < 1e-12);
    }

    #[test]
    fn parallel_slab_and_inside_box() {
        let mut system = System::default();
        system.add_body(Body::cuboid(1., Vec3::ZERO, Vec3::new(4., 2., 2.)).unwrap());
        let lidar = scanner(0., 10.);
        assert_eq!(
            lidar.scan(&system, Frame::IDENTITY, None).unwrap()[0].range,
            2.
        );
        let outside = Frame::new(Vec3::Y * 2., Quat::IDENTITY);
        assert_eq!(
            lidar.scan(&system, outside, None).unwrap()[0],
            Return::default()
        );
    }

    #[test]
    fn rejects_invalid_scan_geometry() {
        assert!(Lidar::new(0, 2, PI, 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(usize::MAX, 2, PI, 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(2, 2, PI, 1., -1., 0., 10.).is_none());
        assert!(Lidar::new(2, 2, PI, 0., 0., 10., 10.).is_none());
    }
}
