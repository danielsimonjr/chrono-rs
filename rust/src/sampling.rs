// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Particle distributions from `src/chrono/utils/ChUtilsSamplers.h`.
//! All dimensions are measured from the center. A zero half-height gives
//! a disk or rectangle. Invalid geometry or spacing returns None.

use crate::math::Vec3;
use std::{
    collections::HashMap,
    f64::consts::TAU,
    ops::{Add, Div, Mul, Sub},
};

#[derive(Debug, Clone, Copy)]
pub enum Axis {
    X,
    Y,
    Z,
}

#[derive(Debug, Clone, Copy)]
pub enum Volume {
    /// Box half dimensions.
    Box(Vec3),
    /// Sphere radius.
    Sphere(f64),
    Cylinder {
        axis: Axis,
        radius: f64,
        half_height: f64,
    },
}

impl Volume {
    fn bounds(self, center: Vec3) -> Option<Vec3> {
        let s = match self {
            Self::Box(s) => s,
            Self::Sphere(r) => Vec3::new(r, r, r),
            Self::Cylinder {
                axis,
                radius: r,
                half_height: h,
            } => match axis {
                Axis::X => Vec3::new(h, r, r),
                Axis::Y => Vec3::new(r, h, r),
                Axis::Z => Vec3::new(r, r, h),
            },
        };
        (s.x >= 0.0
            && s.y >= 0.0
            && s.z >= 0.0
            && (s * 2.0).is_finite()
            && (center + s).is_finite()
            && (center - s).is_finite())
        .then_some(s)
    }

    /// `ChSampler::accept` for the offset `d` of a point from the center
    /// and `half` the bounding half dimensions.
    fn contains(self, d: Vec3, half: Vec3) -> bool {
        accept(self.kind(), [d.x, d.y, d.z], [half.x, half.y, half.z])
    }

    fn kind(self) -> Kind {
        match self {
            Self::Box(_) => Kind::Box,
            Self::Sphere(_) => Kind::Sphere,
            Self::Cylinder { axis, .. } => Kind::Cylinder(axis),
        }
    }
}

/// The scalar type `T` of `ChSampler<T>`: the samplers of `double` and
/// `float` run the same arithmetic in their own precision.
trait Real:
    Copy
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
{
    const ZERO: Self;
    const ONE: Self;
    const TWO: Self;
    const THREE: Self;
    /// The C++ cast `(T)x` from `double`.
    fn of(x: f64) -> Self;
    /// The C++ conversion of a loop index in `int * T`.
    fn index(i: usize) -> Self;
    fn wide(self) -> f64;
    fn abs(self) -> Self;
    fn sqrt(self) -> Self;
    fn round(self) -> Self;
    /// The C++ cast `(int)x` of a finite non-negative value.
    fn count(self) -> usize;
    fn is_finite(self) -> bool;
}

macro_rules! real {
    ($t:ty) => {
        impl Real for $t {
            const ZERO: Self = 0.;
            const ONE: Self = 1.;
            const TWO: Self = 2.;
            const THREE: Self = 3.;
            fn of(x: f64) -> Self {
                x as $t
            }
            fn index(i: usize) -> Self {
                i as $t
            }
            fn wide(self) -> f64 {
                f64::from(self)
            }
            fn abs(self) -> Self {
                <$t>::abs(self)
            }
            fn sqrt(self) -> Self {
                <$t>::sqrt(self)
            }
            fn round(self) -> Self {
                <$t>::round(self)
            }
            fn count(self) -> usize {
                self as usize
            }
            fn is_finite(self) -> bool {
                <$t>::is_finite(self)
            }
        }
    };
}
real!(f32);
real!(f64);

#[derive(Debug, Clone, Copy)]
enum Kind {
    Box,
    Sphere,
    Cylinder(Axis),
}

/// `ChSampler::accept` against the half dimensions only, as the C++ reads
/// them (a sphere radius is `half[0]`, a cylinder radius the half dimension
/// of an axis across it), with `SetFuzz` in the same precision.
fn accept<T: Real>(kind: Kind, d: [T; 3], half: [T; 3]) -> bool {
    let fuzz = if half[0] < T::ONE {
        T::of(1e-6) * half[0]
    } else {
        T::of(1e-6)
    };
    let within = |i: usize| d[i].abs() <= half[i] + fuzz;
    // The squared radial distance against the squared fuzzed radius.
    let disk = |a: usize, b: usize, r: usize| {
        let r = half[r] + fuzz;
        d[a] * d[a] + d[b] * d[b] <= r * r
    };
    match kind {
        Kind::Box => within(0) && within(1) && within(2),
        // The length of the offset as sqrt(x² + y² + z²).
        Kind::Sphere => (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() <= half[0] + fuzz,
        Kind::Cylinder(Axis::X) => disk(1, 2, 1) && within(0),
        Kind::Cylinder(Axis::Y) => disk(2, 0, 2) && within(1),
        Kind::Cylinder(Axis::Z) => disk(0, 1, 0) && within(2),
    }
}

/// The center, half dimensions and shape of one sampling in `T`, after the
/// checks of [Volume::bounds] in `double` and again in `T`.
struct Domain<T> {
    center: [T; 3],
    half: [T; 3],
    kind: Kind,
}

impl<T: Real> Domain<T> {
    fn new(center: Vec3, volume: Volume) -> Option<Self> {
        let half = volume.bounds(center)?;
        let center = [T::of(center.x), T::of(center.y), T::of(center.z)];
        let half = [T::of(half.x), T::of(half.y), T::of(half.z)];
        (0..3)
            .all(|i| {
                (half[i] * T::TWO).is_finite()
                    && (center[i] + half[i]).is_finite()
                    && (center[i] - half[i]).is_finite()
            })
            .then_some(Self {
                center,
                half,
                kind: volume.kind(),
            })
    }

    /// Appends `p` when accepted, widened to `double`.
    fn push(&self, out: &mut Vec<Vec3>, p: [T; 3]) {
        let c = self.center;
        if accept(
            self.kind,
            [p[0] - c[0], p[1] - c[1], p[2] - c[2]],
            self.half,
        ) {
            out.push(Vec3::new(p[0].wide(), p[1].wide(), p[2].wide()));
        }
    }
}

// Reject impossible output sizes before entering any nested loops.
fn capacity([nx, ny, nz]: [usize; 3]) -> Option<usize> {
    let n = nx.checked_mul(ny)?.checked_mul(nz)?;
    // Keep one cloud at 24 MiB in a 32-bit WebAssembly instance, the bound
    // of the sampler exports (2^20 lattice sites).
    #[cfg(target_arch = "wasm32")]
    if n > 1 << 20 {
        return None;
    }
    (n <= isize::MAX as usize / size_of::<Vec3>()).then_some(n)
}

/// ChGridSampler adjusts spacing on each axis to reach both faces, or
/// centers a single layer when the extent is less than half a spacing.
pub fn grid(center: Vec3, volume: Volume, spacing: Vec3) -> Option<Vec<Vec3>> {
    grid_in::<f64>(center, volume, spacing)
}

/// `ChGridSampler<float>`: [grid] with the inputs rounded to `float` and
/// every step in `float`; the points are widened to `double` exactly.
pub fn grid_single(center: Vec3, volume: Volume, spacing: Vec3) -> Option<Vec<Vec3>> {
    grid_in::<f32>(center, volume, spacing)
}

fn grid_in<T: Real>(center: Vec3, volume: Volume, spacing: Vec3) -> Option<Vec<Vec3>> {
    let domain = Domain::<T>::new(center, volume)?;
    let step = [T::of(spacing.x), T::of(spacing.y), T::of(spacing.z)];
    if !step.iter().all(|&s| s.is_finite() && s > T::ZERO) {
        return None;
    }
    let axis = |i: usize| {
        let d = T::TWO * domain.half[i];
        let n = (d / step[i]).round();
        if n == T::ZERO {
            (1, domain.center[i], T::ZERO)
        } else {
            (
                n.count().saturating_add(1),
                domain.center[i] - domain.half[i],
                d / n,
            )
        }
    };
    let (nx, x, dx) = axis(0);
    let (ny, y, dy) = axis(1);
    let (nz, z, dz) = axis(2);
    let mut out = Vec::new();
    out.try_reserve_exact(capacity([nx, ny, nz])?).ok()?;
    for i in 0..nx {
        for j in 0..ny {
            for k in 0..nz {
                let p = [
                    x + T::index(i) * dx,
                    y + T::index(j) * dy,
                    z + T::index(k) * dz,
                ];
                domain.push(&mut out, p);
            }
        }
    }
    Some(out)
}

/// ChHCPSampler stacks staggered triangular lattices starting at the low corner.
pub fn hcp(center: Vec3, volume: Volume, spacing: f64) -> Option<Vec<Vec3>> {
    hcp_in::<f64>(center, volume, spacing)
}

/// `ChHCPSampler<float>`: [hcp] with the inputs rounded to `float` and
/// every step in `float`; the points are widened to `double` exactly.
pub fn hcp_single(center: Vec3, volume: Volume, spacing: f64) -> Option<Vec<Vec3>> {
    hcp_in::<f32>(center, volume, spacing)
}

fn hcp_in<T: Real>(center: Vec3, volume: Volume, spacing: f64) -> Option<Vec<Vec3>> {
    let domain = Domain::<T>::new(center, volume)?;
    let dx = T::of(spacing);
    if !dx.is_finite() || dx <= T::ZERO {
        return None;
    }
    let (c, h) = (domain.center, domain.half);
    let corner = [c[0] - h[0], c[1] - h[1], c[2] - h[2]];
    let dy = dx * T::of(3.0_f64.sqrt() / 2.0);
    let dz = dx * T::of((2.0_f64 / 3.0).sqrt());
    let count = |h: T, d: T| (T::TWO * h / d).count().saturating_add(1);
    let [nx, ny, nz] = [count(h[0], dx), count(h[1], dy), count(h[2], dz)];
    let mut out = Vec::new();
    out.try_reserve_exact(capacity([nx, ny, nz])?).ok()?;
    for k in 0..nz {
        let offset_y = if k % 2 == 0 { T::ZERO } else { dy / T::THREE };
        for j in 0..ny {
            let offset_x = if (j + k) % 2 == 0 {
                T::ZERO
            } else {
                dx / T::TWO
            };
            for i in 0..nx {
                let p = [
                    corner[0] + (offset_x + T::index(i) * dx),
                    corner[1] + (offset_y + T::index(j) * dy),
                    corner[2] + T::index(k) * dz,
                ];
                domain.push(&mut out, p);
            }
        }
    }
    Some(out)
}

/// SplitMix64 gives a local reproducible stream, including for seed zero.
/// The samplers and the particle emitter share this one definition.
#[derive(Clone, Debug)]
pub(crate) struct SplitMix64(pub(crate) u64);
impl SplitMix64 {
    /// Uniform double in `[0, 1)`.
    pub(crate) fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn offset(&mut self, plane: Option<Axis>, spacing: f64) -> Vec3 {
        let r = spacing * (1.0 + self.unit());
        let (s, c) = (TAU * self.unit()).sin_cos();
        let direction = match plane {
            Some(Axis::Z) => Vec3::new(c, s, 0.0),
            Some(Axis::Y) => Vec3::new(c, 0.0, s),
            Some(Axis::X) => Vec3::new(0.0, c, s),
            None => {
                let (sin, cos) = (TAU * self.unit()).sin_cos();
                Vec3::new(c * sin, s * sin, cos)
            }
        };
        direction * r
    }
}

/// Bridson Poisson disk sampling with 30 attempts per active point.
/// As in ChPDSampler the first thin axis (z, y, x) whose half dimension
/// is below spacing is sampled through the center. Seeded point sequences
/// use a local generator and need not match a specific C++ standard library.
pub fn poisson(center: Vec3, volume: Volume, spacing: f64, seed: u64) -> Option<Vec<Vec3>> {
    let half = volume.bounds(center)?;
    if !spacing.is_finite() || spacing <= 0.0 {
        return None;
    }
    let mut extent = half;
    let plane = if half.z < spacing {
        extent.z = 0.0;
        Some(Axis::Z)
    } else if half.y < spacing {
        extent.y = 0.0;
        Some(Axis::Y)
    } else if half.x < spacing {
        extent.x = 0.0;
        Some(Axis::X)
    } else {
        None
    };
    let cell = spacing
        / if plane.is_some() {
            2.0_f64.sqrt()
        } else {
            3.0_f64.sqrt()
        };
    let count = |h: f64| ((2.0 * h / cell) as usize).saturating_add(1);
    capacity([count(extent.x), count(extent.y), count(extent.z)])?;
    let key = |p: Vec3| {
        let q = (p - center) / cell;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    };

    let mut rng = SplitMix64(seed);
    let first = loop {
        let p = center
            + Vec3::new(
                (2.0 * rng.unit() - 1.0) * extent.x,
                (2.0 * rng.unit() - 1.0) * extent.y,
                (2.0 * rng.unit() - 1.0) * extent.z,
            );
        if volume.contains(p - center, half) {
            break p;
        }
    };
    let mut cells = HashMap::from([(key(first), first)]);
    let mut active = vec![first];
    let mut points = vec![first];
    while !active.is_empty() {
        let index = (rng.unit() * active.len() as f64) as usize;
        let before = points.len();
        'attempt: for _ in 0..30 {
            let p = active[index] + rng.offset(plane, spacing);
            if !volume.contains(p - center, half) {
                continue;
            }
            let [x, y, z] = key(p);
            // The diagonal of one cell equals spacing. Check only cells
            // within two indices on each axis, as in ChPDGrid.
            for i in x - 2..=x + 2 {
                for j in y - 2..=y + 2 {
                    for k in z - 2..=z + 2 {
                        if let Some(&other) = cells.get(&[i, j, k]) {
                            if [i, j, k] == [x, y, z] || (p - other).norm() < spacing {
                                continue 'attempt;
                            }
                        }
                    }
                }
            }
            cells.insert([x, y, z], p);
            points.push(p);
            active.push(p);
        }
        if points.len() == before {
            active.swap_remove(index);
        }
    }
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_adjusts_to_faces_and_centers_thin_axes() {
        let points = grid(
            Vec3::Z,
            Volume::Box(Vec3::new(1., 1., 0.1)),
            Vec3::new(0.7, 1., 0.5),
        )
        .unwrap();
        assert_eq!(points.len(), 12);
        assert_eq!(points[0], Vec3::new(-1., -1., 1.));
        assert_eq!(points[11], Vec3::new(1., 1., 1.));
        assert!((points[3].x + 1.0 / 3.0).abs() < 1e-14);
        assert!(points.iter().all(|p| p.z == 1.));
    }

    #[test]
    fn grid_clips_spheres_and_disks() {
        let step = Vec3::new(1., 1., 1.);
        assert_eq!(grid(Vec3::ZERO, Volume::Sphere(1.), step).unwrap().len(), 7);
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            let volume = Volume::Cylinder {
                axis,
                radius: 1.,
                half_height: 0.,
            };
            assert_eq!(grid(Vec3::X, volume, step).unwrap().len(), 5);
        }
    }

    fn check_spacing(points: &[Vec3], spacing: f64) {
        for (i, &p) in points.iter().enumerate() {
            for &q in &points[..i] {
                assert!((p - q).norm() >= spacing - 1e-13);
            }
        }
    }

    #[test]
    fn hcp_staggered_rows_and_layers() {
        let center = Vec3::new(1., 1., 1.);
        let points = hcp(center, Volume::Box(center), 1.).unwrap();
        assert_eq!(points[0], Vec3::ZERO);
        assert_eq!(points[3], Vec3::new(0.5, 3_f64.sqrt() / 2., 0.));
        assert_eq!(
            points[8],
            Vec3::new(0.5, 3_f64.sqrt() / 6., (2_f64 / 3.).sqrt())
        );
        check_spacing(&points, 1.);
    }

    #[test]
    fn accept_fuzz_scales_with_a_half_dimension_below_one() {
        // ChSampler::SetFuzz: 1e-6 times the first half dimension below 1,
        // else 1e-6, in the precision of the sampler.
        let (small, large) = ([0.5; 3], [2.0; 3]);
        assert!(accept(Kind::Box, [0.5 + 0.4e-6, 0., 0.], small));
        assert!(!accept(Kind::Box, [0.5 + 0.75e-6, 0., 0.], small));
        assert!(accept(Kind::Box, [2.0 + 0.75e-6, 0., 0.], large));
        assert!(!accept(Kind::Box, [2.0 + 1.5e-6, 0., 0.], large));
        assert!(!accept(Kind::Sphere, [0., 0.5 + 0.75e-6, 0.], small));
        assert!(accept(
            Kind::Cylinder(Axis::Z),
            [0., 2.0 + 0.75e-6, 0.],
            large
        ));
        assert!(!accept::<f32>(Kind::Box, [0.5 + 1e-6, 0., 0.], [0.5; 3]));
        assert!(accept::<f32>(Kind::Box, [2.0 + 0.5e-6, 0., 0.], [2.0; 3]));
    }

    #[test]
    fn single_precision_samplers_round_every_step_to_float() {
        // A layer of a granular bed: the float lattice drifts from the
        // double lattice rounded at the end.
        let (c, h, d) = (Vec3::new(0., 0., -0.1), Vec3::new(0.18, 0.08, 0.), 0.0402);
        let box_ = Volume::Box(h);
        let f = |x: f64| x as f32;
        let wide = |p: &Vec3| Vec3::new(f64::from(f(p.x)), f64::from(f(p.y)), f64::from(f(p.z)));
        let points = hcp_single(c, box_, d).unwrap();
        let double = hcp(c, box_, d).unwrap();
        assert_eq!(points.len(), double.len());
        let (dx, dy) = (f(d), f(d) * f(3f64.sqrt() / 2.));
        let corner = [f(c.x) - f(h.x), f(c.y) - f(h.y), f(c.z) - f(h.z)];
        // Row 1 of layer 0 is shifted by half a spacing along X.
        let nx = (2. * f(h.x) / dx) as usize + 1;
        for (n, p) in points.iter().enumerate() {
            let (j, i) = (n / nx, n % nx);
            let offset = if j % 2 == 0 { 0. } else { dx / 2. };
            let x = corner[0] + (offset + i as f32 * dx);
            let y = corner[1] + (0. + j as f32 * dy);
            assert_eq!(
                [p.x, p.y, p.z],
                [x, y, corner[2]].map(f64::from),
                "point {n}"
            );
        }
        assert!(points.iter().zip(&double).any(|(p, q)| *p != wide(q)));
        let grid = grid_single(c, box_, Vec3::new(d, d, d)).unwrap();
        // X outermost, then Y; the Z extent is one centered layer.
        let n = |h: f32| (2. * h / dx).round();
        let ny = n(f(h.y)) as usize + 1;
        let (sx, sy) = (2. * f(h.x) / n(f(h.x)), 2. * f(h.y) / n(f(h.y)));
        assert_eq!(grid[ny + 3].x, f64::from(corner[0] + 1. * sx));
        assert_eq!(grid[ny + 3].y, f64::from(corner[1] + 3. * sy));
        assert!(grid.iter().all(|p| p.z == f64::from(f(c.z))));
        // Values beyond float range, or a spacing that rounds to zero.
        assert!(grid_single(
            Vec3::ZERO,
            Volume::Box(Vec3::new(1e39, 1., 1.)),
            Vec3::new(1., 1., 1.)
        )
        .is_none());
        assert!(hcp_single(Vec3::new(1e39, 0., 0.), box_, d).is_none());
        assert!(hcp_single(c, box_, 1e-50).is_none());
    }

    #[test]
    fn poisson_repeatable_and_separated_in_volume_and_plane() {
        let center = Vec3::Y;
        let sphere = Volume::Sphere(1.);
        let points = poisson(center, sphere, 0.5, 0).unwrap();
        assert!(points.len() > 10);
        assert!(points.iter().all(|p| (*p - center).norm() <= 1.000001));
        assert_eq!(points, poisson(center, sphere, 0.5, 0).unwrap());
        check_spacing(&points, 0.5);
        let disk = Volume::Cylinder {
            axis: Axis::Y,
            radius: 2.,
            half_height: 0.,
        };
        let points = poisson(center, disk, 0.5, 42).unwrap();
        assert!(points.len() > 12);
        assert!(points
            .iter()
            .all(|p| p.y == 1. && crate::math::hypot(p.x, p.z) <= 2.000001));
        check_spacing(&points, 0.5);
    }

    #[test]
    fn invalid_inputs_are_rejected_before_enumeration() {
        assert!(grid(Vec3::ZERO, Volume::Sphere(-1.), Vec3::new(1., 1., 1.)).is_none());
        assert!(grid(Vec3::ZERO, Volume::Sphere(1.), Vec3::new(1., 0., 1.)).is_none());
        assert!(hcp(Vec3::ZERO, Volume::Sphere(1.), f64::NAN).is_none());
        assert!(poisson(Vec3::ZERO, Volume::Sphere(1.), 1e-30, 0).is_none());
    }
}
