//! Single-ray and finite-beam CPU LiDAR following `src/chrono_sensor/optix/shaders/`
//! (`lidar_raygen.cu`, `lidar_shader.cuh`, `sphere.cu` and `box.cu`).
//! Rigid collision shapes have unit reflectivity. Use `Lidar::scan_window` for motion.
//! Coordinates are X forward, Y left, Z up. Angles are in radians.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::System,
    rays::valid_rotation,
};
use std::{
    collections::{btree_map::Entry, BTreeMap},
    f64::consts::{FRAC_PI_2, TAU},
    sync::Arc,
};

mod beam;
pub(crate) mod cloud;
mod mesh;
mod noise;
pub use cloud::{point_cloud, Cloud, Point};
pub use noise::Noise;
pub(crate) mod reduce;
mod window;
pub use beam::{Beam, BeamShape, ReturnMode};
pub use window::{LidarWindow, WindowScan};

/// Unit direction for an azimuth about +Z from +X and an elevation from the XY plane.
pub(crate) fn ray(azimuth: f64, elevation: f64) -> Vec3 {
    let (s, c) = azimuth.sin_cos();
    let (z, xy) = elevation.sin_cos();
    Vec3::new(xy * c, xy * s, z)
}

/// Bound storage for the row-major output, including on wasm32.
pub const MAX_RAYS: usize = 1 << 21;

/// The largest horizontal field of view in radians: one turn rounded to f32, 6.2831854820251465, which is 1.75e-7 rad
/// above TAU. ChLidarSensor and ChRadarSensor store the field of view as a float, so the one turn 6.28318530718 of the
/// files in `data/sensor/json` reaches the ray generation (lidar_raygen.cu:39) as this value.
pub const MAX_H_FOV: f64 = TAU as f32 as f64;

/// Shared bounds of a ray grid: a bounded ray count, a horizontal field of
/// view up to [MAX_H_FOV], and a finite far distance beyond the near distance.
pub(crate) fn valid_grid(width: usize, height: usize, h_fov: f64, near: f64, far: f64) -> bool {
    width
        .checked_mul(height)
        .is_some_and(|rays| (1..=MAX_RAYS).contains(&rays))
        && (0.0..=MAX_H_FOV).contains(&h_fov)
        && far.is_finite()
        && (0.0..far).contains(&near)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Return {
    /// Distance in metres, or zero for a miss.
    pub range: f64,
    /// Absolute incidence cosine for a single ray, or reduced beam intensity.
    pub intensity: f64,
    /// None for a miss or a mean spanning several bodies. Check range for a miss.
    pub body: Option<usize>,
    /// Sensor-local point on the nominal beam axis, or the origin for a miss.
    pub point: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lidar {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) h_fov: f64,
    pub(crate) min_elevation: f64,
    pub(crate) max_elevation: f64,
    pub(crate) near: f64,
    pub(crate) far: f64,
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
        if !valid_grid(width, height, h_fov, near, far)
            || !(-FRAC_PI_2..=FRAC_PI_2).contains(&min_elevation)
            || !(min_elevation..=FRAC_PI_2).contains(&max_elevation)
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

    /// Columns and rows of beams.
    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// `GetHFOV` in radians.
    pub fn h_fov(&self) -> f64 {
        self.h_fov
    }

    /// `GetMaxVertAngle` in radians.
    pub fn max_elevation(&self) -> f64 {
        self.max_elevation
    }

    /// `GetMinVertAngle` in radians.
    pub fn min_elevation(&self) -> f64 {
        self.min_elevation
    }

    /// `GetMaxDistance` in metres.
    pub fn far(&self) -> f64 {
        self.far
    }

    /// `GetClipNear` in metres.
    pub fn near(&self) -> f64 {
        self.near
    }

    /// Unit ray in sensor coordinates. Chrono includes both angular endpoints
    /// and uses the lower endpoint on an axis with only one sample.
    pub fn direction(&self, column: usize, row: usize) -> Option<Vec3> {
        if column >= self.width || row >= self.height {
            return None;
        }
        let (azimuth, elevation) = self.angles(column, row);
        Some(ray(azimuth, elevation))
    }

    /// Nominal azimuth and elevation of a beam in radians.
    pub fn angles(&self, column: usize, row: usize) -> (f64, f64) {
        let u = column as f64 / (self.width - 1).max(1) as f64;
        let v = row as f64 / (self.height - 1).max(1) as f64;
        (
            u * self.h_fov - 0.5 * self.h_fov,
            self.min_elevation + v * (self.max_elevation - self.min_elevation),
        )
    }

    /// Trace a finite beam around each nominal direction. The output is in
    /// scan order. Dual mode interleaves strongest then first per beam.
    /// Both the total number of rays and the return count must fit MAX_RAYS.
    pub fn scan_beam(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        beam: Beam,
    ) -> Option<Vec<Return>> {
        let size = self.width * self.height;
        let offsets = beam.offsets(size)?;
        let echoes = beam.mode.returns_per_beam();
        if offsets.len() == 1 && echoes == 1 {
            return self.scan(system, pose, ignore);
        }
        let scene = Scene::new(system, pose, ignore)?;
        let mut samples = Vec::new();
        samples.try_reserve_exact(offsets.len()).ok()?;
        let mut points = Vec::new();
        points.try_reserve_exact(size * echoes).ok()?;
        for row in 0..self.height {
            for column in 0..self.width {
                let (azimuth, elevation) = self.angles(column, row);
                let axis = ray(azimuth, elevation);
                samples.clear();
                for &(theta, phi) in &offsets {
                    let direction = ray(azimuth + theta, elevation + phi);
                    samples.push(scene.trace(direction, self.near, self.far));
                }
                let reduced = reduce::reduce(&samples, beam.mode, axis)?;
                points.extend_from_slice(&reduced[..echoes]);
            }
        }
        Some(points)
    }

    /// Single-ray snapshot with Chrono's Vulkan host LiDAR clipping and output
    /// conventions. Here `far` is the configured sensor maximum. The renderer
    /// traces up to 1.5 times that range and then rejects a closest surface
    /// closer than `near`. Such a surface still occludes objects behind it.
    ///
    /// Uses the same two-sided collision geometry as [Self::scan]. Angular
    /// settings, distances and intensity follow the host's float sensor buffers.
    /// Body IDs are the corresponding indices in `system`.
    pub fn scan_host(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
    ) -> Option<Vec<Return>> {
        let near = self.near as f32;
        let max = self.far as f32;
        if !max.is_finite() || near >= max {
            return None;
        }
        let scene = Scene::new(system, pose, ignore)?;
        let mut points = Vec::new();
        points.try_reserve_exact(self.width * self.height).ok()?;
        let fov = f64::from(self.h_fov as f32);
        let low = self.min_elevation as f32;
        let span = f64::from(self.max_elevation as f32 - low);
        for row in 0..self.height {
            let v = row as f64 / (self.height - 1).max(1) as f64;
            let el = f64::from(low) + v * span;
            for column in 0..self.width {
                let u = column as f64 / (self.width - 1).max(1) as f64;
                let direction = ray(u * fov - 0.5 * fov, el);
                let mut hit = scene.trace(direction, 1e-6, 1.5 * f64::from(max));
                if hit.range < f64::from(near) {
                    hit = Return::default();
                } else {
                    hit.range = f64::from(hit.range as f32);
                    if !hit.range.is_finite() {
                        return None;
                    }
                    hit.intensity = f64::from(hit.intensity as f32);
                    hit.point = direction * hit.range;
                }
                points.push(hit);
            }
        }
        Some(points)
    }

    /// Trace the closest visible surface for each pixel at a world-space
    /// sensor pose. Optionally skip the mounting body. Output is indexed by
    /// `row * width + column`, starting at minimum elevation and azimuth.
    /// Returns None for invalid geometry, a visible body with several shapes ([crate::physics::Body::set_collision_model])
    /// or failed buffer allocation.
    pub fn scan(&self, system: &System, pose: Frame, ignore: Option<usize>) -> Option<Vec<Return>> {
        let scene = Scene::new(system, pose, ignore)?;
        let mut points = Vec::new();
        points.try_reserve_exact(self.width * self.height).ok()?;
        for row in 0..self.height {
            for column in 0..self.width {
                points.push(scene.trace(self.direction(column, row)?, self.near, self.far));
            }
        }
        Some(points)
    }
}

/// Snapshot of visible collision shapes relative to a sensor's origin.
pub(crate) struct Scene {
    rotation: Quat,
    shapes: Vec<(usize, Shape)>,
}

impl Scene {
    pub(crate) fn new(system: &System, pose: Frame, ignore: Option<usize>) -> Option<Self> {
        if !pose.position.is_finite() || !valid_rotation(pose.rotation) {
            return None;
        }
        let rotation = pose.rotation.normalized();
        // Precompute the origin in each shape's local frame once per scan.
        let mut shapes = Vec::new();
        let mut meshes = BTreeMap::new();
        for (id, body) in system.bodies().iter().enumerate() {
            let oriented = body.cuboid.is_some()
                || body.capsule.is_some()
                || body.cylinder.is_some()
                || body.mesh.is_some();
            if Some(id) == ignore || body.is_removed() {
                continue;
            }
            // A list of shapes has no traced form here.
            if body.shapes.is_some() {
                return None;
            }
            if body.radius == 0. && !oriented {
                continue;
            }
            if !body.position.is_finite() || !body.radius.is_finite() || body.radius < 0. {
                return None;
            }
            // Sensors see the collision geometry in REF. Radar still uses
            // the center of mass to evaluate the velocity at a hit point.
            if body.reference_to_com != Frame::IDENTITY {
                body.validate().ok()?;
            }
            let frame = body.collision_frame();
            let center = frame.position - pose.position;
            if !center.is_finite() {
                return None;
            }
            let shape = if oriented {
                if body.radius != 0. || !valid_rotation(body.orientation) {
                    return None;
                }
                let inverse = frame.rotation.conjugate();
                let origin = inverse.rotate(-center);
                if !origin.is_finite() {
                    return None;
                }
                match (body.cuboid, body.capsule, body.cylinder, &body.mesh) {
                    (Some(cuboid), None, None, None) => Shape::Box {
                        origin,
                        inverse,
                        half: cuboid.lengths() * 0.5,
                    },
                    (None, Some(capsule), None, None) if capsule.height() == 0. => Shape::Sphere {
                        center,
                        radius: capsule.radius(),
                    },
                    (None, Some(capsule), None, None) => Shape::Cylinder {
                        origin,
                        inverse,
                        half_height: capsule.height() * 0.5,
                        radius: capsule.radius(),
                        ends: Endcaps::Hemispheres,
                    },
                    (None, None, Some(cylinder), None) => Shape::Cylinder {
                        origin,
                        inverse,
                        half_height: cylinder.height() * 0.5,
                        radius: cylinder.radius(),
                        ends: Endcaps::Disks,
                    },
                    (None, None, None, Some(surface)) => {
                        // CollisionMesh clones share immutable data. The source
                        // buffers stay alive for the lifetime of the scene.
                        let tree = match meshes.entry(surface.vertices().as_ptr()) {
                            Entry::Occupied(entry) => Arc::clone(entry.get()),
                            Entry::Vacant(entry) => {
                                Arc::clone(entry.insert(Arc::new(mesh::Tree::new(surface)?)))
                            }
                        };
                        Shape::Mesh {
                            origin,
                            inverse,
                            tree,
                        }
                    }
                    _ => return None,
                }
            } else {
                Shape::Sphere {
                    center,
                    radius: body.radius,
                }
            };
            shapes.try_reserve(1).ok()?;
            shapes.push((id, shape));
        }
        Some(Self { rotation, shapes })
    }

    /// Trace a sensor-local unit direction between exclusive clipping planes.
    pub(crate) fn trace(&self, local: Vec3, near: f64, far: f64) -> Return {
        self.nearest::<false>(local, near, far).0
    }

    /// Pair the closest hit with its outward world-space unit normal.
    /// Two-sided meshes retain face winding, even when seen from behind.
    /// A miss has no surface and returns the zero vector.
    pub(crate) fn trace_surface(&self, local: Vec3, near: f64, far: f64) -> (Return, Vec3) {
        self.nearest::<true>(local, near, far)
    }

    #[inline]
    fn nearest<const SURFACE: bool>(&self, local: Vec3, near: f64, mut far: f64) -> (Return, Vec3) {
        let direction = self.rotation.rotate(local).normalized();
        let mut hit = Return::default();
        let mut normal = Vec3::ZERO;
        for (id, shape) in &self.shapes {
            if let Some((range, intensity, surface)) = shape.trace::<SURFACE>(direction, near, far)
            {
                far = range;
                normal = surface;
                hit = Return {
                    range,
                    intensity: intensity.min(1.),
                    body: Some(*id),
                    point: local * range,
                };
            }
        }
        (hit, normal)
    }
}

enum Shape {
    Mesh {
        origin: Vec3,
        inverse: Quat,
        tree: Arc<mesh::Tree>,
    },
    Sphere {
        center: Vec3,
        radius: f64,
    },
    Box {
        origin: Vec3,
        inverse: Quat,
        half: Vec3,
    },
    Cylinder {
        origin: Vec3,
        inverse: Quat,
        half_height: f64,
        radius: f64,
        ends: Endcaps,
    },
}

#[derive(Clone, Copy)]
pub(crate) enum Endcaps {
    Disks,
    Hemispheres,
}

// Project onto a unit ray to avoid subtracting large squared ranges for
// small, distant targets. Tangencies are misses.
pub(crate) fn chord(center: Vec3, radius: f64, direction: Vec3) -> Option<(f64, f64)> {
    let half_squared = radius * radius - center.cross(direction).norm_squared();
    (half_squared > 0.).then(|| (direction.dot(center), half_squared.sqrt()))
}

// Recover the outward radial direction from its signed chord offset and
// perpendicular displacement. Subtracting the center from the hit point
// can lose the entire radius for a small target at long range.
pub(crate) fn radial_normal(axis: Vec3, center: Vec3, offset: f64) -> Vec3 {
    (axis * offset - axis.cross(center.cross(axis))).normalized()
}

pub(crate) fn cylinder_hit<const SURFACE: bool>(
    origin: Vec3,
    d: Vec3,
    half_height: f64,
    radius: f64,
    ends: Endcaps,
    near: f64,
    far: f64,
) -> Option<(f64, f64, Vec3)> {
    let mut nearest = far;
    let mut hit = None;
    let mut record = |range: f64, intensity: f64, axis: Vec3, center: Vec3, offset: f64| {
        if range > near && range < nearest {
            nearest = range;
            let normal = if SURFACE {
                radial_normal(axis, center, offset)
            } else {
                Vec3::ZERO
            };
            hit = Some((range, intensity, normal));
        }
    };
    // Project onto the local XY plane for the cylindrical wall.
    // Convert projected chord distances back to full ray distances.
    let radial = Vec3::new(d.x, d.y, 0.);
    let speed = radial.norm();
    if speed > 0. {
        let center = Vec3::new(-origin.x, -origin.y, 0.);
        let axis = radial / speed;
        if let Some((along, half)) = chord(center, radius, axis) {
            for offset in [-half, half] {
                let range = (along + offset) / speed;
                if (origin.z + d.z * range).abs() <= half_height {
                    record(range, speed * half / radius, axis, center, offset);
                }
            }
        }
    }
    // Local Z is the cylinder axis. Either disk can be the first visible
    // surface after clipping. An exact rim tie keeps the wall normal.
    if let Endcaps::Disks = ends {
        if d.z == 0. {
            return hit;
        }
        // Test the entry face first even if both ranges round to the same value.
        let entry = -d.z.signum();
        for sign in [entry, -entry] {
            let range = (sign * half_height - origin.z) / d.z;
            if range > near && range < nearest {
                let x = origin.x + d.x * range;
                let y = origin.y + d.y * range;
                if crate::math::hypot(x, y) <= radius {
                    return Some((range, d.z.abs(), sign * Vec3::Z));
                }
            }
        }
        return hit;
    }
    // Test both roots of each sphere. Only its outer hemisphere
    // belongs to the capsule, including for a ray starting inside.
    for sign in [-1., 1.] {
        let center = sign * half_height * Vec3::Z - origin;
        if let Some((along, half)) = chord(center, radius, d) {
            for offset in [-half, half] {
                let range = along + offset;
                if sign * (origin.z + d.z * range) >= half_height {
                    record(range, half / radius, d, center, offset);
                }
            }
        }
    }
    hit
}

// Return the limiting slab axis and the signed ray component. Its sign
// identifies the outward face even when the clipped ray exits the box.
#[inline]
pub(crate) fn box_hit(origin: Vec3, d: Vec3, half: Vec3, near: f64) -> Option<(f64, f64, usize)> {
    let mut entry = (f64::NEG_INFINITY, 0., 0);
    let mut exit = (f64::INFINITY, 0., 0);
    // Track which slab limits each endpoint. Its unit normal
    // selects one component of the ray for the intensity.
    for (axis, (o, v, h)) in [
        (origin.x, d.x, half.x),
        (origin.y, d.y, half.y),
        (origin.z, d.z, half.z),
    ]
    .into_iter()
    .enumerate()
    {
        if v == 0. {
            if o.abs() > h {
                return None;
            }
            continue;
        }
        let a = (-h - o) / v;
        let b = (h - o) / v;
        if a.min(b) > entry.0 {
            entry = (a.min(b), -v, axis);
        }
        if a.max(b) < exit.0 {
            exit = (a.max(b), v, axis);
        }
        if entry.0 > exit.0 {
            return None;
        }
    }
    let hit = if entry.0 > near { entry } else { exit };
    Some(hit)
}

/// Signed first intersection along an unclipped line in the primitive's local
/// frame. The direction must have unit length. SCM queries start at the
/// body's center height, so the entry can be behind the reference point.
pub(crate) fn line_entry(
    shape: crate::geometry::Primitive,
    origin: Vec3,
    direction: Vec3,
) -> Option<f64> {
    use crate::geometry::Primitive;
    let near = f64::NEG_INFINITY;
    let sphere = |radius| chord(-origin, radius, direction).map(|(t, half)| t - half);
    let (height, radius, ends) = match shape {
        Primitive::Sphere(s) => return sphere(s.radius()),
        Primitive::Cuboid(b) => {
            return Some(box_hit(origin, direction, b.lengths() * 0.5, near)?.0)
        }
        Primitive::Capsule(c) if c.height() == 0. => return sphere(c.radius()),
        Primitive::Capsule(c) => (c.height(), c.radius(), Endcaps::Hemispheres),
        Primitive::Cylinder(c) => (c.height(), c.radius(), Endcaps::Disks),
    };
    cylinder_hit::<false>(
        origin,
        direction,
        height * 0.5,
        radius,
        ends,
        near,
        f64::INFINITY,
    )
    .map(|(range, _, _)| range)
}

impl Shape {
    // Carry the normal along with the winning range. A colour or normal
    // capture visits a mesh index only once per pixel.
    fn trace<const SURFACE: bool>(
        &self,
        direction: Vec3,
        near: f64,
        far: f64,
    ) -> Option<(f64, f64, Vec3)> {
        let world = |inverse: Quat, normal: Vec3| {
            if SURFACE {
                inverse.conjugate().rotate(normal).normalized()
            } else {
                Vec3::ZERO
            }
        };
        match *self {
            Self::Mesh {
                origin,
                inverse,
                ref tree,
            } => {
                let d = inverse.rotate(direction);
                let (range, normal) = tree.trace(origin, d, near, far)?;
                Some((range, d.dot(normal).abs(), world(inverse, normal)))
            }
            Self::Sphere { center, radius } => {
                let (projection, chord) = chord(center, radius, direction)?;
                let offset = if projection - chord > near {
                    -chord
                } else {
                    chord
                };
                let range = projection + offset;
                if !(range > near && range < far) {
                    return None;
                }
                let normal = if SURFACE {
                    radial_normal(direction, center, offset)
                } else {
                    Vec3::ZERO
                };
                Some((range, chord / radius, normal))
            }
            Self::Cylinder {
                origin,
                inverse,
                half_height,
                radius,
                ends,
            } => {
                let d = inverse.rotate(direction).normalized();
                let (range, intensity, normal) =
                    cylinder_hit::<SURFACE>(origin, d, half_height, radius, ends, near, far)?;
                Some((range, intensity, world(inverse, normal)))
            }
            Self::Box {
                origin,
                inverse,
                half,
            } => {
                let d = inverse.rotate(direction);
                let (range, component, axis) = box_hit(origin, d, half, near)?;
                if !(range > near && range < far) {
                    return None;
                }
                let face = [Vec3::X, Vec3::Y, Vec3::Z][axis] * component.signum();
                Some((range, component.abs(), world(inverse, face)))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Body;
    use std::f64::consts::{FRAC_PI_4, PI, TAU};

    fn scanner(near: f64, far: f64) -> Lidar {
        Lidar::new(1, 1, 0., 0., 0., near, far).unwrap()
    }

    fn sphere(center: Vec3, radius: f64) -> Body {
        let mut b = Body::new(1., center).unwrap();
        b.radius = radius;
        b
    }

    #[test]
    fn field_of_view_reaches_one_turn_in_f32() {
        // The float of the C++: 6.2831854820251465, 1.75e-7 rad above TAU.
        assert_eq!(MAX_H_FOV, 6.2831854820251465);
        assert_eq!(MAX_H_FOV - TAU, 1.7484556025237907e-7);
        let full = Lidar::new(5, 1, MAX_H_FOV, 0., 0., 0., 10.).unwrap();
        // Both endpoints are included, so the first and last columns are half the stored field apart from forward.
        assert_eq!(full.angles(0, 0).0, -0.5 * MAX_H_FOV);
        assert_eq!(full.angles(4, 0).0, 0.5 * MAX_H_FOV);
        assert!(Lidar::new(5, 1, TAU, 0., 0., 0., 10.).is_some());
        assert!(Lidar::new(5, 1, MAX_H_FOV.next_up(), 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(5, 1, -0., 0., 0., 0., 10.).is_some());
        assert!(Lidar::new(5, 1, (-0.0f64).next_down(), 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(5, 1, f64::NAN, 0., 0., 0., 10.).is_none());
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
    fn offset_sphere_follows_the_rotating_body() {
        let mut system = System::default();
        let mut b = sphere(Vec3::new(5., 3., 0.), 1.);
        b.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        b.reference_to_com = Frame::new(-3. * Vec3::X, Quat::IDENTITY);
        let id = system.add_body(b);
        let lidar = scanner(0., 10.);
        let hit = lidar.scan(&system, Frame::IDENTITY, None).unwrap()[0];
        assert_eq!(hit.body, Some(id));
        assert!((hit.range - 4.).abs() < 1e-12);
        system.body_mut(id).unwrap().orientation = Quat::IDENTITY;
        assert_eq!(
            lidar.scan(&system, Frame::IDENTITY, None).unwrap()[0],
            Return::default()
        );
        system.body_mut(id).unwrap().reference_to_com.rotation = Quat::new(0., 0., 0., 0.);
        assert!(lidar.scan(&system, Frame::IDENTITY, None).is_none());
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
    fn capsule_wall_caps_and_seams() {
        let mut system = System::default();
        let id = system.add_body(Body::capsule(1., 5. * Vec3::X, 1., 2.).unwrap());
        let read = |height, rotation| {
            let pose = Frame::new(Vec3::Z * height, rotation);
            scanner(0., 10.).scan(&system, pose, None).unwrap()[0]
        };
        // Tilt the ray to strike the cylindrical wall at its midplane.
        let angle = 0.125_f64.atan();
        let wall = read(-0.5, Quat::from_axis_angle(Vec3::Y, -angle));
        assert_eq!(wall.body, Some(id));
        assert!((wall.range - 4. / angle.cos()).abs() < 1e-12);
        assert!((wall.intensity - angle.cos()).abs() < 1e-12);
        for sign in [-1., 1.] {
            let cap = read(1.6 * sign, Quat::IDENTITY);
            assert!((cap.range - 4.2).abs() < 1e-12);
            assert!((cap.intensity - 0.8).abs() < 1e-12);
            assert_eq!(read(sign, Quat::IDENTITY).range, 4.);
            assert_eq!(read(2. * sign, Quat::IDENTITY), Return::default());
        }
    }

    #[test]
    fn rotated_capsule_excludes_internal_hemispheres() {
        let mut system = System::default();
        let mut body = Body::capsule(1., 5. * Vec3::X, 1., 4.).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        system.add_body(body);
        let read = |x, near| {
            let pose = Frame::new(Vec3::X * x, Quat::IDENTITY);
            scanner(near, 10.).scan(&system, pose, None).unwrap()[0]
        };
        assert!((read(0., 0.).range - 2.).abs() < 1e-12);
        assert!((read(0., 2.5).range - 8.).abs() < 1e-12);
        let inside = read(5., 0.);
        assert!((inside.range - 3.).abs() < 1e-12);
        assert!((inside.intensity - 1.).abs() < 1e-12);
    }

    #[test]
    fn zero_height_capsule_matches_sphere_and_rejects_conflicting_shapes() {
        let mut system = System::default();
        let center = Vec3::new(4., 0.5, 0.);
        let id = system.add_body(Body::capsule(1., center, 1., 0.).unwrap());
        let sphere_id = system.add_body(sphere(center, 1.));
        let lidar = scanner(0., 10.);
        let cap = lidar
            .scan(&system, Frame::IDENTITY, Some(sphere_id))
            .unwrap()[0];
        let ball = lidar.scan(&system, Frame::IDENTITY, Some(id)).unwrap()[0];
        assert_eq!(cap.body, Some(id));
        assert_eq!(cap.point, ball.point);
        assert_eq!(cap.intensity, ball.intensity);
        system.body_mut(id).unwrap().radius = 1.;
        assert!(lidar.scan(&system, Frame::IDENTITY, None).is_none());
    }

    fn check_surface(scene: &Scene, local: Vec3, near: f64, expected: Vec3) {
        let (hit, normal) = scene.trace_surface(local, near, 1e18);
        assert_eq!(hit, scene.trace(local, near, 1e18));
        assert!((normal - expected).norm() < 1e-12, "{normal:?}");
        let direction = scene.rotation.rotate(local);
        assert!((normal.dot(direction).abs() - hit.intensity).abs() < 1e-12);
    }

    #[test]
    fn rotated_cylinder_wall_and_disk_agree_across_sensors() {
        use crate::{
            camera::{DepthCamera, Label, Lens},
            radar::Radar,
        };
        let camera = DepthCamera::new(1, 1, FRAC_PI_2, 0., 10., Lens::Pinhole).unwrap();
        let radar = Radar::new(1, 1, 0., 0., 0., 10.).unwrap();
        let label = Label {
            class_id: 3,
            instance_id: 7,
        };
        let rotation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_4);
        // The long cylinder presents its curved wall. Shortening the same
        // solid makes the ray enter through the flat local -Z disk.
        for (height, axis, distance) in [(4., Vec3::X, 1.), (1., Vec3::Z, 0.5)] {
            let mut system = System::default();
            let mut cylinder = Body::cylinder(1., 5. * Vec3::X, 1., height).unwrap();
            cylinder.orientation = rotation;
            cylinder.velocity = 2. * Vec3::X;
            let id = system.add_body(cylinder);
            let pose = Frame::IDENTITY;
            let hit = scanner(0., 10.).scan(&system, pose, None).unwrap()[0];
            assert_eq!(hit.body, Some(id));
            assert!((hit.range - (5. - distance * 2_f64.sqrt())).abs() < 1e-12);
            assert!((hit.intensity - FRAC_PI_4.cos()).abs() < 1e-12);
            let pixel = camera.surfaces(&system, pose, None, &[label]).unwrap()[0];
            assert_eq!(pixel.label, label);
            assert_eq!(pixel.depth, hit.range);
            assert!((pixel.normal - rotation.rotate(-axis)).norm() < 1e-12);
            let echo = radar.scan(&system, pose, Vec3::ZERO, None, &[3.]).unwrap()[0];
            assert_eq!(echo.range, hit.range);
            assert_eq!(echo.rcs, 3. * hit.intensity);
            assert_eq!(echo.radial_speed, 2.);
        }
    }

    #[test]
    fn cylinder_inside_exits_and_strict_ray_limits() {
        let mut system = System::default();
        system.add_body(Body::cylinder(1., Vec3::ZERO, 1., 4.).unwrap());
        let inside = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        for axis in [Vec3::Z, -Vec3::Z, Vec3::Y, -Vec3::Y] {
            let distance = if axis.z == 0. { 1. } else { 2. };
            assert_eq!(inside.trace(axis, 0., 10.).range, distance);
            check_surface(&inside, axis, 0., axis);
            let pose = Frame::new(-5. * axis, Quat::IDENTITY);
            let scene = Scene::new(&system, pose, None).unwrap();
            let (entry, exit) = (5. - distance, 5. + distance);
            assert_eq!(scene.trace(axis, 0., entry), Return::default());
            assert_eq!(scene.trace(axis, 0., 10.).range, entry);
            assert_eq!(scene.trace(axis, entry, 10.).range, exit);
            assert_eq!(scene.trace(axis, exit, 10.), Return::default());
            check_surface(&scene, axis, 0., -axis);
            check_surface(&scene, axis, entry, axis);
        }
    }

    #[test]
    fn cylinder_rim_tangency_and_finite_extents() {
        let mut system = System::default();
        system.add_body(Body::cylinder(1., Vec3::ZERO, 1., 4.).unwrap());
        let from = |p| Scene::new(&system, Frame::new(p, Quat::IDENTITY), None).unwrap();
        let rim = from(Vec3::new(-4., 0., 6.));
        let direction = Vec3::new(0.6, 0., -0.8);
        assert_eq!(rim.trace(direction, 0., 10.).range, 5.);
        check_surface(&rim, direction, 0., -Vec3::X);
        let tangent = from(Vec3::new(-4., 1., 0.));
        assert_eq!(tangent.trace(Vec3::X, 0., 10.), Return::default());
        for sign in [-1., 1.] {
            let above = from(Vec3::new(-4., 0., sign * 2.001));
            assert_eq!(above.trace(Vec3::X, 0., 10.), Return::default());
            let outside = from(Vec3::new(1.001, 0., sign * 5.));
            assert_eq!(outside.trace(-sign * Vec3::Z, 0., 10.), Return::default());
            let disk = from(Vec3::new(0.999, 0., sign * 5.));
            assert_eq!(disk.trace(-sign * Vec3::Z, 0., 10.).range, 3.);
            let distant = from(sign * 1e17 * Vec3::Z);
            check_surface(&distant, -sign * Vec3::Z, 0., sign * Vec3::Z);
        }
    }

    #[test]
    fn cylinder_conflicts_are_rejected_unless_hidden() {
        let mut system = System::default();
        let id = system.add_body(Body::cylinder(1., 3. * Vec3::X, 1., 2.).unwrap());
        let behind = system.add_body(sphere(7. * Vec3::X, 1.));
        let scan = |s: &System, ignore| scanner(0., 10.).scan(s, Frame::IDENTITY, ignore);
        assert_eq!(scan(&system, None).unwrap()[0].body, Some(id));
        system.body_mut(id).unwrap().capsule = crate::geometry::Capsule::new(1., 2.);
        assert!(scan(&system, None).is_none());
        assert_eq!(scan(&system, Some(id)).unwrap()[0].body, Some(behind));
    }

    #[test]
    fn sphere_normals_preserve_distant_chords_and_nearest_body() {
        let mut system = System::default();
        system.add_body(sphere(Vec3::new(1e17, 0.6, 0.), 1.));
        let scene = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        check_surface(&scene, Vec3::X, 0., Vec3::new(-0.8, -0.6, 0.));
        system.add_body(sphere(4. * Vec3::X, 1.));
        let scene = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        check_surface(&scene, Vec3::X, 0., -Vec3::X);
        check_surface(&scene, Vec3::X, 3., Vec3::X);
        assert_eq!(
            scene.trace_surface(Vec3::Y, 0., 10.),
            (Return::default(), Vec3::ZERO)
        );
    }

    #[test]
    fn box_normals_use_world_frame_for_both_faces() {
        let mut system = System::default();
        let mut body = Body::cuboid(1., 5. * Vec3::Y, Vec3::new(2., 4., 2.)).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_4);
        let axis = body.orientation.rotate(Vec3::X);
        system.add_body(body);
        let pose = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let scene = Scene::new(&system, pose, None).unwrap();
        check_surface(&scene, Vec3::X, 0., -axis);
        check_surface(&scene, Vec3::X, 5., axis);
    }

    #[test]
    fn capsule_normals_cover_wall_caps_and_inside_exits() {
        let mut system = System::default();
        let mut body = Body::capsule(1., Vec3::ZERO, 1., 2.).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        system.add_body(body);
        let inside = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        check_surface(&inside, Vec3::Y, 0., Vec3::Y);
        check_surface(&inside, -Vec3::X, 0., -Vec3::X);
        let pose = Frame::new(Vec3::new(1.6, -5., 0.), Quat::IDENTITY);
        let scene = Scene::new(&system, pose, None).unwrap();
        check_surface(&scene, Vec3::Y, 0., Vec3::new(0.6, -0.8, 0.));
        check_surface(&scene, Vec3::Y, 5., Vec3::new(0.6, 0.8, 0.));
    }

    #[test]
    fn distant_capsule_wall_and_cap_preserve_radial_normals() {
        let mut system = System::default();
        system.add_body(Body::capsule(1., 1e17 * Vec3::X, 1., 2.).unwrap());
        let wall = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        check_surface(&wall, Vec3::X, 0., -Vec3::X);
        let pose = Frame::new(1.6 * Vec3::Z, Quat::IDENTITY);
        let cap = Scene::new(&system, pose, None).unwrap();
        check_surface(&cap, Vec3::X, 0., Vec3::new(-0.8, 0., 0.6));
    }

    #[test]
    fn scene_rejects_invalid_pose_and_shape_rotation_norms() {
        let mut system = System::default();
        let id = system.add_body(Body::cuboid(1., 4. * Vec3::X, Vec3::new(2., 2., 2.)).unwrap());
        for rotation in [
            Quat::new(0., 0., 0., 0.),
            Quat::new(0., f64::from_bits(1), 0., 0.),
            Quat::new(f64::MAX, f64::MAX, 0., 0.),
            Quat::new(f64::NAN, 0., 0., 0.),
        ] {
            let pose = Frame {
                position: Vec3::ZERO,
                rotation,
            };
            assert!(Scene::new(&system, pose, Some(id)).is_none());
            system.body_mut(id).unwrap().orientation = rotation;
            assert!(Scene::new(&system, Frame::IDENTITY, None).is_none());
        }
    }

    #[test]
    fn scene_retains_geometry_until_rebuilt() {
        let mut system = System::default();
        let id = system.add_body(sphere(4. * Vec3::X, 1.));
        let scene = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        system.body_mut(id).unwrap().position = 6. * Vec3::Y;
        assert_eq!(scene.trace(Vec3::X, 0., 10.).point, 3. * Vec3::X);
        assert_eq!(scene.trace(Vec3::Y, 0., 10.), Return::default());
        let moved = Scene::new(&system, Frame::IDENTITY, None).unwrap();
        assert_eq!(moved.trace(Vec3::Y, 0., 10.).range, 5.);
    }

    #[test]
    fn rejects_invalid_scan_geometry() {
        assert!(Lidar::new(0, 2, PI, 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(usize::MAX, 2, PI, 0., 0., 0., 10.).is_none());
        assert!(Lidar::new(2, 2, PI, 1., -1., 0., 10.).is_none());
        assert!(Lidar::new(2, 2, PI, 0., 0., 10., 10.).is_none());
    }
}
