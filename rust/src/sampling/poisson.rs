//! `ChPDGrid`, `ChPDSampler`, `ChPDLayerSamplerBox` and the sampler object
//! `ChSampler` with its random engine.

use super::{grid_in, hcp_in, Axis, Domain, Real, Volume};
use crate::{math::Vec3, noise::Minstd0};

/// `Types<T>::PointVector`. The points of a `float` sampler are widened
/// exactly.
pub type PointVector = Vec<Vec3>;

/// `std::default_random_engine` of libstdc++, the type of `rengine()`. C++
/// shares one global engine that starts from 1; here the caller owns it.
pub type RandomEngine = Minstd0;

/// Most grid cells of one Poisson disk call.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_CELLS: usize = 1 << 24;
#[cfg(target_arch = "wasm32")]
pub const MAX_CELLS: usize = 1 << 20;

/// Most attempts of one Poisson disk call: cells times attempts for each
/// active point.
const MAX_ATTEMPTS: usize = MAX_CELLS * Sampler::POINTS_PER_ITERATION as usize;

/// Most tries to find the first point in the volume.
const MAX_TRIES: u32 = 1 << 24;

/// `ChPDGrid`: a 3D grid whose cells hold one point each.
#[derive(Clone, Debug, Default)]
pub struct PdGrid {
    dims: [usize; 3],
    cells: Vec<Option<Vec3>>,
}

impl PdGrid {
    pub fn dim_x(&self) -> usize {
        self.dims[0]
    }

    pub fn dim_y(&self) -> usize {
        self.dims[1]
    }

    pub fn dim_z(&self) -> usize {
        self.dims[2]
    }

    /// `Resize`: change the number of cells and empty all of them. False,
    /// unchanged, for more than [MAX_CELLS] cells.
    ///
    /// C++ keeps the earlier content of its list of cells
    /// (ChUtilsSamplers.h:212), which then belongs to other cells or, for
    /// equal dimensions, to the same ones. `compiled_quirks` does the same.
    pub fn resize(&mut self, dims: [usize; 3], compiled_quirks: bool) -> bool {
        let [x, y, z] = dims;
        let size = x.checked_mul(y).and_then(|n| n.checked_mul(z));
        let Some(size) = size.filter(|&n| n <= MAX_CELLS) else {
            return false;
        };
        let more = size.saturating_sub(self.cells.len());
        if self.cells.try_reserve_exact(more).is_err() {
            return false;
        }
        if !compiled_quirks {
            self.cells.clear();
        }
        self.cells.resize(size, None);
        self.dims = dims;
        true
    }

    fn index(&self, [i, j, k]: [i64; 3]) -> Option<usize> {
        let inside = |i: i64, n: usize| usize::try_from(i).ok().filter(|&i| i < n);
        let [nx, ny, nz] = self.dims;
        Some((inside(i, nx)? * ny + inside(j, ny)?) * nz + inside(k, nz)?)
    }

    /// `SetCellPoint`. False, unchanged, for a cell outside the grid, where
    /// C++ writes to another cell or past the list.
    pub fn set_cell_point(&mut self, cell: [i64; 3], point: Vec3) -> bool {
        let index = self.index(cell);
        if let Some(index) = index {
            self.cells[index] = Some(point);
        }
        index.is_some()
    }

    /// `GetCellPoint`; None for an empty cell or one outside the grid.
    pub fn cell_point(&self, cell: [i64; 3]) -> Option<Vec3> {
        self.cells[self.index(cell)?]
    }

    /// `IsCellEmpty`, true outside the grid.
    pub fn is_cell_empty(&self, cell: [i64; 3]) -> bool {
        self.cell_point(cell).is_none()
    }
}

/// `SamplingType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SamplingType {
    /// Equidistant grid.
    RegularGrid,
    PoissonDisk,
    /// Hexagonal close packing.
    HcpPack,
}

/// `ChSampler`: a method and its separation, for repeated calls. The free
/// functions of this module make one call each.
#[derive(Clone, Debug)]
pub struct Sampler {
    kind: SamplingType,
    separation: f64,
    /// Spacing of the grid sampler on each axis.
    spacing: Vec3,
    points_per_iteration: u32,
    single: bool,
    compiled_quirks: bool,
    grid: PdGrid,
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}

impl Sampler {
    /// `m_ppi_default`: attempts to add a point near an active one.
    pub const POINTS_PER_ITERATION: u32 = 30;

    fn new(kind: SamplingType, spacing: Vec3) -> Option<Self> {
        let ok = [spacing.x, spacing.y, spacing.z].into_iter().all(positive);
        ok.then_some(Self {
            kind,
            separation: spacing.x,
            spacing,
            points_per_iteration: Self::POINTS_PER_ITERATION,
            single: false,
            compiled_quirks: false,
            grid: PdGrid::default(),
        })
    }

    /// `ChGridSampler` with a spacing for each axis.
    pub fn grid(spacing: Vec3) -> Option<Self> {
        Self::new(SamplingType::RegularGrid, spacing)
    }

    /// `ChHCPSampler`.
    pub fn hcp(separation: f64) -> Option<Self> {
        let s = Vec3::new(separation, separation, separation);
        Self::new(SamplingType::HcpPack, s)
    }

    /// `ChPDSampler` with `points_per_iteration` attempts for each active
    /// point, by default [Self::POINTS_PER_ITERATION]. The C++ constructor
    /// also seeds the global engine with 0: pass `RandomEngine::new(0)` to
    /// the first call for the same points.
    pub fn poisson_disk(separation: f64, points_per_iteration: u32) -> Option<Self> {
        let s = Vec3::new(separation, separation, separation);
        let sampler = Self::new(SamplingType::PoissonDisk, s)?;
        (1..=1 << 16)
            .contains(&points_per_iteration)
            .then_some(Self {
                points_per_iteration,
                ..sampler
            })
    }

    /// The sampler of `float`, with every step in single precision.
    pub fn in_single_precision(self) -> Self {
        Self {
            single: true,
            ..self
        }
    }

    /// Off by default. On, as in ChUtilsSamplers.h:
    /// - a Poisson disk sampler keeps the grid of its earlier calls (line
    ///   212), so that new points also stay away from the earlier ones, or
    ///   from places where these end up in a grid of another size;
    /// - a Y cylinder with a radius below the separation keeps only points
    ///   on its axis (line 188 reads the half dimension that line 294 sets
    ///   to zero);
    /// - `set_separation` of a grid sampler does not change `separation`
    ///   (line 500).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn kind(&self) -> SamplingType {
        self.kind
    }

    /// The attempts of a Poisson disk for each active point.
    pub fn points_per_iteration(&self) -> u32 {
        self.points_per_iteration
    }

    /// `GetSeparation`: the X spacing for a grid.
    pub fn separation(&self) -> f64 {
        self.separation
    }

    /// The spacing on each axis.
    pub fn spacing(&self) -> Vec3 {
        self.spacing
    }

    /// `SetSeparation`, the same on all axes. False, unchanged, unless it is
    /// positive and finite.
    pub fn set_separation(&mut self, separation: f64) -> bool {
        let ok = positive(separation);
        if ok {
            self.spacing = Vec3::new(separation, separation, separation);
            if self.kind != SamplingType::RegularGrid || !self.compiled_quirks {
                self.separation = separation;
            }
        }
        ok
    }

    /// Raise each spacing below `least` to it.
    pub(crate) fn raise_spacing(&mut self, least: f64) {
        self.spacing = self.spacing.max(Vec3::new(least, least, least));
        if self.kind != SamplingType::RegularGrid || !self.compiled_quirks {
            self.separation = self.spacing.x;
        }
    }

    /// `SampleBox`, `SampleSphere` and `SampleCylinderX`, `Y` and `Z`: the
    /// points in `volume` around `center`. Only the Poisson disk sampler
    /// draws from `engine`. None, with the engine unchanged, for invalid
    /// geometry or a domain that needs too many points, cells or attempts:
    /// a Poisson disk takes [MAX_CELLS] cells with 30 attempts for each
    /// point, and fewer cells with more attempts.
    pub fn sample(
        &mut self,
        engine: &mut RandomEngine,
        center: Vec3,
        volume: Volume,
    ) -> Option<PointVector> {
        if self.single {
            self.sample_in::<f32>(engine, center, volume)
        } else {
            self.sample_in::<f64>(engine, center, volume)
        }
    }

    fn sample_in<T: Real>(
        &mut self,
        engine: &mut RandomEngine,
        center: Vec3,
        volume: Volume,
    ) -> Option<PointVector> {
        match self.kind {
            SamplingType::RegularGrid => grid_in::<T>(center, volume, self.spacing),
            SamplingType::HcpPack => hcp_in::<T>(center, volume, self.spacing.x),
            SamplingType::PoissonDisk => {
                let mut draws = *engine;
                let points = self.poisson_in::<T>(&mut draws, center, volume)?;
                *engine = draws;
                Some(points)
            }
        }
    }

    /// Bridson's method as in `ChPDSampler::Sample`: the first thin axis (z,
    /// y, x) whose half dimension is below the separation is sampled through
    /// the center only.
    fn poisson_in<T: Real>(
        &mut self,
        engine: &mut RandomEngine,
        center: Vec3,
        volume: Volume,
    ) -> Option<PointVector> {
        let mut domain = Domain::<T>::new(center, volume)?;
        let separation = T::of(self.spacing.x);
        if !separation.is_finite() || separation <= T::ZERO {
            return None;
        }
        let mut size = domain.half;
        let plane = [2, 1, 0].into_iter().find(|&i| size[i] < separation);
        if let Some(i) = plane {
            size[i] = T::ZERO;
            if self.compiled_quirks {
                domain.half[i] = T::ZERO;
            }
        }
        // SetFuzz comes before the thin axis is set to zero.
        let fuzz = Domain::<T>::new(center, volume)?.fuzz();
        let root = if plane.is_some() { T::TWO } else { T::THREE }.sqrt();
        let cell = separation / root;
        let c = domain.center;
        let low = [c[0] - size[0], c[1] - size[1], c[2] - size[2]];
        // A point can lie in the fuzz beyond the last cell, where C++ writes
        // outside the grid. One more cell at the end takes it; below the first
        // cell the index is cut to zero.
        let margin = usize::from(!self.compiled_quirks);
        let dims = size.map(|s| (T::TWO * s / cell).count().saturating_add(1 + margin));
        let attempts = dims
            .iter()
            .try_fold(self.points_per_iteration as usize, |n, &d| n.checked_mul(d));
        attempts.filter(|&n| n <= MAX_ATTEMPTS)?;
        self.grid.resize(dims, self.compiled_quirks).then_some(())?;
        let locate = |p: [T; 3]| [0, 1, 2].map(|i| ((p[i] - low[i]) / cell).wide() as i64);
        let inside = |p: [T; 3]| domain.contains(p, fuzz);
        let wide = |p: [T; 3]| Vec3::new(p[0].wide(), p[1].wide(), p[2].wide());

        let mut first = None;
        for _ in 0..MAX_TRIES {
            let p = [0, 1, 2].map(|i| low[i] + T::canonical(engine) * T::TWO * size[i]);
            if inside(p) {
                first = Some(p);
                break;
            }
        }
        let first = first?;
        self.grid.set_cell_point(locate(first), wide(first));
        let mut active = vec![first];
        let mut points = vec![wide(first)];
        while !active.is_empty() {
            let index = engine.uniform(active.len() as u64 - 1) as usize;
            let around = active[index];
            let mut found = false;
            for _ in 0..self.points_per_iteration {
                let q = neighbor(engine, around, c, plane, separation);
                if !inside(q) {
                    continue;
                }
                let at = locate(q);
                if self.crowded(at, q, separation) {
                    continue;
                }
                self.grid.set_cell_point(at, wide(q));
                active.push(q);
                points.push(wide(q));
                found = true;
            }
            if !found {
                active.remove(index);
            }
        }
        Some(points)
    }

    /// Whether a point in the 5 x 5 x 5 cells around `at` is closer to `q`
    /// than the separation.
    fn crowded<T: Real>(&self, [x, y, z]: [i64; 3], q: [T; 3], separation: T) -> bool {
        for i in x - 2..x + 3 {
            for j in y - 2..y + 3 {
                for k in z - 2..z + 3 {
                    if let Some(p) = self.grid.cell_point([i, j, k]) {
                        let d = [q[0] - T::of(p.x), q[1] - T::of(p.y), q[2] - T::of(p.z)];
                        if d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < separation * separation {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
}

/// `GenerateRandomNeighbor`: a point between one and two separations away,
/// in the plane through the center when an axis is thin.
fn neighbor<T: Real>(
    engine: &mut RandomEngine,
    p: [T; 3],
    center: [T; 3],
    plane: Option<usize>,
    separation: T,
) -> [T; 3] {
    let radius = separation * (T::ONE + T::canonical(engine));
    let mut turn = || (T::TWO * T::PI * T::canonical(engine)).sin_cos();
    let (s, c) = turn();
    match plane {
        Some(2) => [p[0] + radius * c, p[1] + radius * s, center[2]],
        Some(1) => [p[0] + radius * c, center[1], p[2] + radius * s],
        Some(_) => [center[0], p[1] + radius * c, p[2] + radius * s],
        None => {
            let (sin, cos) = turn();
            [
                p[0] + radius * c * sin,
                p[1] + radius * s * sin,
                p[2] + radius * cos,
            ]
        }
    }
}

/// `ChPDSampler<double>` for one call with 30 attempts per active point and
/// the engine seeded with the low 32 bits of `seed`.
pub fn poisson(center: Vec3, volume: Volume, spacing: f64, seed: u64) -> Option<PointVector> {
    Sampler::poisson_disk(spacing, Sampler::POINTS_PER_ITERATION)?.sample(
        &mut RandomEngine::new(seed as u32),
        center,
        volume,
    )
}

/// `ChPDLayerSamplerBox`: Poisson disk samples in horizontal planes from the
/// bottom of a box of half dimensions `half` to below its top, a distance of
/// `padding_factor` (1.02 in C++) times `diameter` apart, which is also the
/// separation in each plane. The engine starts from the seed 0. `single`
/// selects the `float` version. None for invalid input or for more than
/// [MAX_CELLS] cells in all planes together.
pub fn poisson_layers(
    center: Vec3,
    half: Vec3,
    diameter: f64,
    padding_factor: f64,
    single: bool,
) -> Option<PointVector> {
    if single {
        layers_in::<f32>(center, half, diameter, padding_factor, single)
    } else {
        layers_in::<f64>(center, half, diameter, padding_factor, single)
    }
}

fn layers_in<T: Real>(
    center: Vec3,
    half: Vec3,
    diameter: f64,
    padding_factor: f64,
    single: bool,
) -> Option<PointVector> {
    Volume::Box(half).bounds(center)?;
    let step = T::of(diameter) * T::of(padding_factor);
    let mut sampler = Sampler::poisson_disk(step.wide(), Sampler::POINTS_PER_ITERATION)?;
    sampler.single = single;
    let mut engine = RandomEngine::new(0);
    let (c, h) = (T::of(center.z), T::of(half.z));
    let (mut z, top) = (c - h, c + h);
    let mut cells = 0usize;
    let mut points = Vec::new();
    while z < top {
        let plane = Volume::Box(Vec3::new(half.x, half.y, 0.));
        let at = Vec3::new(center.x, center.y, z.wide());
        points.extend(sampler.sample(&mut engine, at, plane)?);
        cells += sampler.grid.cells.len();
        let next = z + step;
        if cells > MAX_CELLS || next <= z {
            return None;
        }
        z = next;
    }
    Some(points)
}

/// `std::normal_distribution` of libstdc++ on a [RandomEngine]: Marsaglia's
/// polar method, whose second value is kept for the next draw.
#[derive(Clone, Debug, PartialEq)]
pub struct NormalDistribution<T> {
    mean: T,
    stddev: T,
    saved: Option<T>,
}

/// The draws that a list of truncated values has left. C++ draws without end
/// when a range is almost never met.
pub(crate) struct DrawsLeft(u64);

impl DrawsLeft {
    /// Added with each value found.
    const FOR_EACH: u64 = 64;
}

impl Default for DrawsLeft {
    fn default() -> Self {
        Self(1 << 22)
    }
}

macro_rules! normal {
    ($t:ty, $polar:expr) => {
        impl NormalDistribution<$t> {
            /// None unless both are finite and `stddev` is positive.
            pub fn new(mean: $t, stddev: $t) -> Option<Self> {
                (mean.is_finite() && stddev.is_finite() && stddev > 0.).then_some(Self {
                    mean,
                    stddev,
                    saved: None,
                })
            }

            pub fn sample(&mut self, engine: &mut RandomEngine) -> $t {
                let value = self.saved.take().unwrap_or_else(|| {
                    let (first, second) = $polar(engine);
                    self.saved = Some(second);
                    first
                });
                value * self.stddev + self.mean
            }

            /// [Self::sample_truncated] with the draws left for this call and
            /// others of the same list.
            pub(crate) fn sample_listed(
                &mut self,
                engine: &mut RandomEngine,
                [min, max]: [$t; 2],
                left: &mut DrawsLeft,
            ) -> Option<$t> {
                loop {
                    left.0 = left.0.checked_sub(1)?;
                    let x = self.sample(engine);
                    if (min..=max).contains(&x) {
                        left.0 += DrawsLeft::FOR_EACH;
                        return Some(x);
                    }
                }
            }

            /// `count` values of [Self::sample_truncated]. None when they
            /// need more than 2^22 draws and 64 more for each value.
            pub fn sample_truncated_list(
                &mut self,
                engine: &mut RandomEngine,
                min: $t,
                max: $t,
                count: usize,
            ) -> Option<Vec<$t>> {
                let mut left = DrawsLeft::default();
                (0..count)
                    .map(|_| self.sample_listed(engine, [min, max], &mut left))
                    .collect()
            }

            /// `sampleTruncatedDist`: draw until a value lies in `[min,
            /// max]`. None after 2^20 draws outside, where C++ goes on.
            pub fn sample_truncated(
                &mut self,
                engine: &mut RandomEngine,
                min: $t,
                max: $t,
            ) -> Option<$t> {
                (0..1 << 20)
                    .map(|_| self.sample(engine))
                    .find(|x| (min..=max).contains(x))
            }
        }
    };
}
normal!(f64, RandomEngine::polar);
normal!(f32, polar_single);

/// The polar method in `float`; one engine value makes one `float`.
fn polar_single(engine: &mut RandomEngine) -> (f32, f32) {
    loop {
        let x = 2. * f32::canonical(engine) - 1.;
        let y = 2. * f32::canonical(engine) - 1.;
        let r2 = x * x + y * y;
        if r2 <= 1. && r2 != 0. {
            let scale = (-2. * r2.ln() / r2).sqrt();
            return (y * scale, x * scale);
        }
    }
}

impl Volume {
    /// The half dimensions of the box around the volume.
    pub fn half_dimensions(self) -> Vec3 {
        match self {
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
        }
    }
}
