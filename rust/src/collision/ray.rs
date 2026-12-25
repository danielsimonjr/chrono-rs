// Copyright (c) 2021 projectchrono.org. BSD license, see LICENSE.
//! Ray test of the multicore collision system: `ChRayTest::Check` in
//! ChRayTest.cpp, a 3D digital differential analyser over the broadphase
//! grid with analytic sphere, box, cylinder, capsule and triangle tests, and
//! `ChCollisionSystemMulticore::RayHit`. Lengths are in meters; the grid and
//! the global shape poses are those of the last [`CollisionSystem::run`].

use super::broadphase::{axes, hash_index, hash_min};
use super::mpr::normalize;
use super::prims::{point_in_triangle, rotate, rotate_t, triangle_normal};
use super::system::{CollisionOutcome, CollisionSystem, ShapeType};
use crate::math::{Quat, Vec3};

/// Most rays of one [`ray_hits`] call.
pub const MAX_RAYS: usize = 1 << 16;
/// Most grid bins that one [`ray_hits`] call may visit: rays times the sum
/// of the bins per axis.
pub const MAX_RAY_BIN_STEPS: u64 = 1 << 26;
/// Most shape tests one [`ray_hits`] call may need: rays times the shape–bin entries of the
/// grid, as a ray tests every entry of each bin it walks through.
pub const MAX_RAY_SHAPE_TESTS: u64 = 1 << 28;

/// `ChRayTest::RayHitInfo` with the body of the hit shape: hit shape and
/// body, the point, the normal of the shape there, the distance from the
/// ray start and its fraction of the ray length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit {
    pub shape: usize,
    pub body: usize,
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f64,
    pub fraction: f64,
}

/// The counters of a `ChRayTest`, which run on over its rays: grid bins
/// visited (`num_bin_tests`) and shapes tested in them (`num_shape_tests`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RayCounts {
    pub bins: u64,
    pub shapes: u64,
}

fn length2(v: Vec3) -> f64 {
    v.dot(v)
}

fn axis(v: Vec3, i: usize) -> f64 {
    [v.x, v.y, v.z][i]
}

fn set(v: &mut Vec3, i: usize, x: f64) {
    match i {
        0 => v.x = x,
        1 => v.y = x,
        _ => v.z = x,
    }
}

fn sphere_ray(pos: Vec3, radius: f64, start: Vec3, end: Vec3, n: &mut Vec3, d2: &mut f64) -> bool {
    let vec = start - pos;
    let ray = end - start;
    let vv = length2(vec);
    let a = length2(ray);
    let b = vec.dot(ray);
    let c = vv - radius * radius;
    if c <= 0. {
        *n = if vv > 0. {
            vec / vv.sqrt()
        } else {
            Vec3::new(0., 0., 1.)
        };
        *d2 = 0.;
        return true;
    } else if b > 0. {
        return false;
    }
    let discr = b * b - a * c;
    if discr < 0. {
        return false;
    }
    let t = -(b + discr.sqrt()) / a;
    if t >= 1. {
        return false;
    }
    let dist2 = a * (t * t);
    if dist2 > *d2 {
        return false;
    }
    *n = normalize(vec + t * ray);
    *d2 = dist2;
    true
}

// aabb_ray: entry parameter, location and normal of a ray against a box
// centered at the origin.
fn aabb_ray(h: Vec3, start: Vec3, end: Vec3) -> Option<(f64, Vec3, Vec3)> {
    let ray = end - start;
    let mut outside = false;
    let mut t = 0.;
    let (mut i, mut j, mut k) = (0usize, 1usize, 2usize);
    while i < 3 {
        let (s, r, hi) = (axis(start, i), axis(ray, i), axis(h, i));
        let (loc_i, nrm_i);
        if s < -hi {
            if r <= 0. {
                return None;
            }
            nrm_i = -1.;
            loc_i = -hi;
        } else if s > hi {
            if r >= 0. {
                return None;
            }
            nrm_i = 1.;
            loc_i = hi;
        } else {
            // for (int i = 0, j = 1, k = 2; i < 3; j = k, k = i++)
            (j, k, i) = (k, i, i + 1);
            continue;
        }
        t = (loc_i - s) / r;
        if t > 1. {
            outside = true;
            (j, k, i) = (k, i, i + 1);
            continue;
        }
        let loc_j = axis(start, j) + axis(ray, j) * t;
        let loc_k = axis(start, k) + axis(ray, k) * t;
        let (hj, hk) = (axis(h, j), axis(h, k));
        if loc_j >= -hj && loc_j <= hj && loc_k >= -hk && loc_k <= hk {
            let (mut normal, mut loc) = (Vec3::ZERO, Vec3::ZERO);
            set(&mut normal, i, nrm_i);
            set(&mut loc, i, loc_i);
            set(&mut loc, j, loc_j);
            set(&mut loc, k, loc_k);
            return Some((t, loc, normal));
        }
        outside = true;
        (j, k, i) = (k, i, i + 1);
    }
    if outside {
        None
    } else {
        Some((t, start, -ray / length2(ray).sqrt()))
    }
}

#[allow(clippy::too_many_arguments)]
fn box_ray(
    pos: Vec3,
    rot: Quat,
    h: Vec3,
    start: Vec3,
    end: Vec3,
    n: &mut Vec3,
    d2: &mut f64,
) -> bool {
    let start_b = rotate_t(start - pos, rot);
    let end_b = rotate_t(end - pos, rot);
    if let Some((_, loc, normal)) = aabb_ray(h, start_b, end_b) {
        let dist2 = length2(loc - start_b);
        if dist2 < *d2 {
            *n = rotate(normal, rot);
            *d2 = dist2;
            return true;
        }
    }
    false
}

// cylsurf_ray in the frame of a cylinder along local Y.
fn cylsurf_ray(radius: f64, hlen: f64, start: Vec3, end: Vec3, n: &mut Vec3, d2: &mut f64) -> bool {
    let ray = end - start;
    let len2 = length2(ray);
    if ray.y * ray.y > 0.9999 * len2 {
        return false;
    }
    let a = ray.x * ray.x + ray.z * ray.z;
    let b = start.x * ray.x + start.z * ray.z;
    let c = start.x * start.x + start.z * start.z - radius * radius;
    let disc = b * b - a * c;
    if disc < 0. {
        return false;
    }
    let t = -(b + disc.sqrt()) / a;
    let dist2 = t * t * len2;
    if t < 0. || t > 1. || dist2 > *d2 {
        return false;
    }
    let u = start.y + t * ray.y;
    if u > hlen || u < -hlen {
        return false;
    }
    *n = Vec3::new(start.x + t * ray.x, 0., start.z + t * ray.z);
    *d2 = dist2;
    true
}

// disk_ray in the frame of a cylinder along local Y. It leaves the normal
// written when the ray points away from the cap, as the C++ code does.
fn disk_ray(
    cap: f64,
    radius: f64,
    hlen: f64,
    start: Vec3,
    end: Vec3,
    n: &mut Vec3,
    d2: &mut f64,
) -> bool {
    let ray = end - start;
    if ray.y.abs() < 0.0001 || cap * start.y < hlen {
        return false;
    }
    *n = Vec3::new(0., cap, 0.);
    if ray.dot(*n) > 0. {
        return false;
    }
    let t = (cap * hlen - start.y) / ray.y;
    let dist2 = t * t * length2(ray);
    if t < 0. || t > 1. || dist2 > *d2 {
        return false;
    }
    let u = start.x + t * ray.x;
    let v = start.z + t * ray.z;
    if u * u + v * v > radius * radius {
        return false;
    }
    *d2 = dist2;
    true
}

// triangle_ray: one-sided, against the face normal. The C++ code writes the
// face normal before it tests anything.
fn triangle_ray(
    t: [Vec3; 3],
    start: Vec3,
    end: Vec3,
    n: &mut Vec3,
    d2: &mut f64,
    quirks: bool,
) -> bool {
    let ray = end - start;
    let normal = triangle_normal(t[0], t[1], t[2]);
    if quirks {
        *n = normal;
    }
    let h = (start - t[0]).dot(normal);
    if h <= 0. {
        return false;
    }
    let a = ray.dot(normal);
    if a >= 0. {
        return false;
    }
    let s = -h / a;
    let dist2 = s * s * length2(ray);
    if dist2 >= *d2 || s > 1. || !point_in_triangle(t[0], t[1], t[2], start + s * ray) {
        return false;
    }
    *n = normal;
    *d2 = dist2;
    true
}

// Swap Y and Z: the documented cylinder and capsule axis is local Z, the
// C++ ray routines put it on Y.
fn yz(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

struct Tester<'a> {
    system: &'a CollisionSystem,
    state: &'a CollisionOutcome,
    quirks: bool,
}

impl Tester<'_> {
    // ChRayTest::CheckShape.
    fn check_shape(
        &self,
        index: usize,
        start: Vec3,
        end: Vec3,
        n: &mut Vec3,
        d2: &mut f64,
    ) -> bool {
        let s = &self.system.shapes()[index];
        let (pos, rot) = (
            self.state.shape_position[index],
            self.state.shape_rotation[index],
        );
        let q = self.quirks;
        match s.kind {
            ShapeType::Sphere => sphere_ray(pos, s.b.x, start, end, n, d2),
            ShapeType::Box => box_ray(pos, rot, s.b, start, end, n, d2),
            ShapeType::Cylinder | ShapeType::Capsule => {
                let capsule = s.kind == ShapeType::Capsule;
                // Box().y of a cylinder and the stored capsule half-length
                // are both the radius in C++.
                let (radius, hlen) = if q { (s.b.x, s.b.y) } else { (s.b.x, s.b.z) };
                let local = |p: Vec3| {
                    let l = rotate_t(p - pos, rot);
                    if q {
                        l
                    } else {
                        yz(l)
                    }
                };
                let (sc, ec) = (local(start), local(end));
                let mut nc = Vec3::ZERO;
                let mut found = cylsurf_ray(radius, hlen, sc, ec, &mut nc, d2);
                if found && !q {
                    nc = normalize(nc);
                }
                if capsule {
                    // hemisphere_ray is a stub returning false in C++.
                    if !q {
                        for cap in [1., -1.] {
                            let c = Vec3::new(0., cap * hlen, 0.);
                            let mut nh = Vec3::ZERO;
                            if sphere_ray(c, radius, sc, ec, &mut nh, d2) {
                                nc = nh;
                                found = true;
                            }
                        }
                    }
                } else {
                    found = found || disk_ray(1., radius, hlen, sc, ec, &mut nc, d2);
                    found = found || disk_ray(-1., radius, hlen, sc, ec, &mut nc, d2);
                }
                if found {
                    *n = rotate(if q { nc } else { yz(nc) }, rot);
                }
                found
            }
            ShapeType::Triangle => {
                let t = self.state.triangles[self.state.triangle_of[index]];
                triangle_ray(t, start, end, n, d2, q)
            }
            _ => false,
        }
    }
}

/// `ChRayTest::Check` (through `RayHit`) for a segment from `start` to
/// `end` on the state of a run. None when nothing is hit, when there is no
/// grid or the segment misses it. Sphere, box, cylinder, capsule and
/// triangle shapes are tested; the others are never hit (the generic convex
/// test is a stub in C++). Triangles are hit from the side of their face
/// normal only, and a start inside a sphere or box hits it at distance 0.
///
/// With `compiled_quirks` false the documented behavior replaces these C++
/// defects (ChRayTest.cpp):
/// 1. the reported shape is the last one tested in the bin of the hit, not
///    the closest hit (`info.shapeID = shape.index`, line 454);
/// 2. traversal stops at the first bin with a hit, although a closer hit of
///    a shape in a later bin can exist when the first hit lies beyond the
///    bin; documented: stop once the closest hit lies within the bins
///    visited;
/// 3. cylinders and capsules are taken along local Y with half-length
///    `Box().y` and `Capsule().y`, both the radius, while the narrowphase
///    puts them along Z with half the height (lines 489-491); the side
///    normal of a cylinder has the length of the radius (line 208);
///    `hemisphere_ray` always returns false, so capsule caps are never hit
///    (line 228);
/// 4. `triangle_ray` overwrites the normal before it tests the triangle, so
///    a later triangle that is missed replaces the normal of the hit
///    (line 351).
pub fn ray_hit(
    system: &CollisionSystem,
    state: &CollisionOutcome,
    start: Vec3,
    end: Vec3,
    compiled_quirks: bool,
) -> Option<RayHit> {
    let mut counts = RayCounts::default();
    ray_hit_counted(system, state, start, end, compiled_quirks, &mut counts)
}

/// [`ray_hit`] that adds the work of the ray to `counts` (`GetNumBinTests`,
/// `GetNumShapeTests`), for a miss as well. The documented traversal can
/// visit more bins than the compiled one, which stops at the first bin with
/// a hit. None, uncounted, for the outcome of a system with other shapes.
pub fn ray_hit_counted(
    system: &CollisionSystem,
    state: &CollisionOutcome,
    start: Vec3,
    end: Vec3,
    compiled_quirks: bool,
    counts: &mut RayCounts,
) -> Option<RayHit> {
    let grid = state.grid.as_ref()?;
    if state.shape_position.len() != system.shapes().len() {
        return None;
    }
    if grid.entries.is_empty() || !(start.is_finite() && end.is_finite()) || start == end {
        return None;
    }
    let tester = Tester {
        system,
        state,
        quirks: compiled_quirks,
    };
    let bins = grid.bins_per_axis.map(i64::from);
    let (lbr, rtf, bin_size) = (grid.origin, grid.top, grid.bin_size);
    let inv = Vec3::new(1. / bin_size.x, 1. / bin_size.y, 1. / bin_size.z);
    let center = 0.5 * (rtf + lbr);
    let (t_min, _, _) = aabb_ray(0.5 * (rtf - lbr), start - center, end - center)?;
    let ray = end - start;
    let entry = hash_min(axes(start - lbr), axes(inv));
    let mut bin = [0, 1, 2].map(|i| entry[i].clamp(0, bins[i] - 1));
    let mut t_next = [f64::MAX; 3];
    let mut delta = [0.; 3];
    let mut step = [0i64; 3];
    let mut exit = [0i64; 3];
    for i in 0..3 {
        let (r, size) = (axis(ray, i), axis(bin_size, i));
        let start0 = (axis(start, i) - axis(lbr, i)) + t_min * r;
        if r < 0. {
            t_next[i] = t_min + (bin[i] as f64 * size - start0) / r;
            delta[i] = -size / r;
            step[i] = -1;
            exit[i] = -1;
        }
        if r > 0. {
            t_next[i] = t_min + ((bin[i] + 1) as f64 * size - start0) / r;
            delta[i] = size / r;
            step[i] = 1;
            exit[i] = bins[i];
        }
    }
    // bin_start_index_ext through a search of the sorted entries.
    let entries = &grid.entries;
    let range = |b: u64| {
        let lo = entries.partition_point(|e| e.0 < b);
        let hi = entries.partition_point(|e| e.0 <= b);
        &entries[lo..hi]
    };
    let mut d2 = f64::MAX;
    let mut normal = Vec3::ZERO;
    let mut best: Option<(usize, Vec3)> = None;
    let len = length2(ray).sqrt();
    // A straight walk crosses each bin plane once: at most the sum of the
    // bins per axis. The bound also stops a walk whose increments overflow.
    for _ in 0..bins.iter().sum::<i64>() {
        let index = hash_index(bin, grid.bins_per_axis);
        let mut last = None;
        counts.bins += 1;
        for &(_, shape) in range(index) {
            counts.shapes += 1;
            last = Some(shape);
            if tester.check_shape(shape, start, end, &mut normal, &mut d2) {
                best = Some((shape, normal));
            }
        }
        if let Some((shape, n)) = best {
            let bin_exit = t_next[0].min(t_next[1]).min(t_next[2]);
            if compiled_quirks || d2.sqrt() / len <= bin_exit {
                let shape = if compiled_quirks {
                    last.unwrap_or(shape)
                } else {
                    shape
                };
                let n = if compiled_quirks { normal } else { n };
                let distance = d2.sqrt();
                let fraction = distance / len;
                return Some(RayHit {
                    shape,
                    body: system.shapes()[shape].body,
                    point: start + fraction * ray,
                    normal: n,
                    distance,
                    fraction,
                });
            }
        }
        let k = (usize::from(t_next[0] < t_next[1]) << 2)
            + (usize::from(t_next[0] < t_next[2]) << 1)
            + usize::from(t_next[1] < t_next[2]);
        let a = [2, 1, 2, 1, 2, 2, 0, 0][k];
        if step[a] == 0 {
            // Every crossing is at infinity (a component below the
            // smallest normal number): C++ loops here forever.
            break;
        }
        bin[a] += step[a];
        if bin[a] == exit[a] {
            break;
        }
        t_next[a] += delta[a];
    }
    // Documented mode: a hit beyond the last bin visited is still the hit.
    let (shape, n) = best?;
    let distance = d2.sqrt();
    let fraction = distance / len;
    Some(RayHit {
        shape,
        body: system.shapes()[shape].body,
        point: start + fraction * ray,
        normal: n,
        distance,
        fraction,
    })
}

/// [`ray_hit`] for several segments, `(start, end)` each. None for more
/// than [`MAX_RAYS`] segments, a walk bound (rays times the sum of the bins
/// per axis) above [`MAX_RAY_BIN_STEPS`] or a test bound (rays times the
/// shape–bin entries) above [`MAX_RAY_SHAPE_TESTS`].
pub fn ray_hits(
    system: &CollisionSystem,
    state: &CollisionOutcome,
    rays: &[(Vec3, Vec3)],
    compiled_quirks: bool,
) -> Option<Vec<Option<RayHit>>> {
    let per_ray = state.grid.as_ref().map_or(0, |g| {
        g.bins_per_axis.iter().map(|&b| u64::from(b)).sum::<u64>()
    });
    let entries = state.grid.as_ref().map_or(0, |g| g.entries.len() as u64);
    let n = rays.len() as u64;
    let bounded = rays.len() <= MAX_RAYS
        && n * per_ray <= MAX_RAY_BIN_STEPS
        && n * entries <= MAX_RAY_SHAPE_TESTS;
    bounded.then(|| {
        rays.iter()
            .map(|&(s, e)| ray_hit(system, state, s, e, compiled_quirks))
            .collect()
    })
}
