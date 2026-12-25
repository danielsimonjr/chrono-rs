//! Exports for `rust/src/sampling.rs` (ChGridSampler, ChHCPSampler, ChPDSampler,
//! ChPDGrid, ChPDLayerSamplerBox, rengine and sampleTruncatedDist).
use super::geometry::DATA;
use crate::{
    math::Vec3,
    sampling::{
        self, Axis, NormalDistribution, PdGrid, RandomEngine, Sampler, SamplingType, Volume,
    },
};
use std::cell::{Cell, RefCell};

thread_local! {
    /// The engine starts as `std::default_random_engine` does.
    pub(super) static ENGINE: Cell<RandomEngine> = Cell::new(RandomEngine::new(1));
    pub(super) static SAMPLER: RefCell<Option<Sampler>> = const { RefCell::new(None) };
    static GRID: RefCell<PdGrid> = RefCell::new(PdGrid::default());
}

/// Most lattice sites of a grid or HCP call: the sampler reserves one point per site of
/// the bounding box, and DATA holds a second copy (48 bytes per site in all).
const MAX_SITES: f64 = (1 << 20) as f64;
/// Most cells of a Poisson disk call, which also keeps a cell map and an active list.
/// 2¹⁸ cells took 7 s in Node; 2¹⁶ cells take under 2 s. The time grows with the attempts
/// for each point, so more than the default of 30 lower the limit in proportion.
const MAX_CELLS: f64 = (1 << 16) as f64;

/// `sampler` 0 grid (separation sx, sy, sz), 1 HCP (sx), 2 Poisson disk (sx, `seed`).
/// `volume` 0 box (half sizes a, b, c), 1 sphere (radius a), 2, 3 or 4 cylinder along
/// X, Y or Z (radius a, half height b). On return DATA holds x, y, z of every point.
/// Returns the number of values, or -1 when the input is rejected, including a bounding
/// box with more than 2²⁰ lattice sites (2¹⁶ Poisson cells), so that one call stays
/// within about 50 MiB.
#[no_mangle]
pub extern "C" fn sample_points(
    sampler: u32,
    volume: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    a: f64,
    b: f64,
    c: f64,
    sx: f64,
    sy: f64,
    sz: f64,
    seed: u32,
) -> i32 {
    let Some(volume) = volume_of(volume, a, b, c) else {
        return -1;
    };
    let kind = match sampler {
        0 => SamplingType::RegularGrid,
        1 => SamplingType::HcpPack,
        _ => SamplingType::PoissonDisk,
    };
    if !few_sites(
        kind,
        volume.half_dimensions(),
        Vec3::new(sx, sy, sz),
        DEFAULT,
    ) {
        return -1;
    }
    let center = Vec3::new(cx, cy, cz);
    let points = match sampler {
        0 => sampling::grid(center, volume, Vec3::new(sx, sy, sz)),
        1 => sampling::hcp(center, volume, sx),
        2 => sampling::poisson(center, volume, sx, seed as u64),
        _ => None,
    };
    output(points)
}

fn output(points: Option<Vec<Vec3>>) -> i32 {
    let Some(points) = points.filter(|p| p.len() <= i32::MAX as usize / 3) else {
        return -1;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]));
        v.len() as i32
    })
}

/// The volume codes of [sample_points].
pub(super) fn volume_of(kind: u32, a: f64, b: f64, c: f64) -> Option<Volume> {
    let cylinder = |axis| Volume::Cylinder {
        axis,
        radius: a,
        half_height: b,
    };
    Some(match kind {
        0 => Volume::Box(Vec3::new(a, b, c)),
        1 => Volume::Sphere(a),
        2 => cylinder(Axis::X),
        3 => cylinder(Axis::Y),
        4 => cylinder(Axis::Z),
        _ => return None,
    })
}

const DEFAULT: u32 = Sampler::POINTS_PER_ITERATION;

/// [few_sites] for the box around `volume` and the spacing of `sampler`.
pub(super) fn few_sites_of(sampler: &Sampler, volume: Volume) -> bool {
    let (half, attempts) = (volume.half_dimensions(), sampler.points_per_iteration());
    few_sites(sampler.kind(), half, sampler.spacing(), attempts)
}

/// Whether an upper bound of the sites (cells for a Poisson disk) in the box
/// of half dimensions `half` is within the limit of one call; `attempts` are those of a
/// Poisson disk for each point.
fn few_sites(kind: SamplingType, half: Vec3, spacing: Vec3, attempts: u32) -> bool {
    let share = f64::from(DEFAULT) / f64::from(attempts.max(DEFAULT));
    let (step, limit) = match kind {
        SamplingType::RegularGrid => (spacing, MAX_SITES),
        // The HCP rows are 0.816 and 0.866 separations apart.
        SamplingType::HcpPack => (Vec3::new(spacing.x, spacing.x, spacing.x) * 0.8, MAX_SITES),
        // Cells of separation / sqrt(3) in 3D, / sqrt(2) in a plane.
        SamplingType::PoissonDisk => (
            Vec3::new(spacing.x, spacing.x, spacing.x) * 0.57,
            MAX_CELLS * share,
        ),
    };
    let sites = |h: f64, s: f64| (2. * h / s).max(0.) + 2.;
    sites(half.x, step.x) * sites(half.y, step.y) * sites(half.z, step.z) <= limit
}

/// Seed the engine of this instance.
#[no_mangle]
pub extern "C" fn random_engine_seed(seed: u32) {
    ENGINE.set(RandomEngine::new(seed));
}

/// The state of the engine, which is also the seed that restores it.
#[no_mangle]
pub extern "C" fn random_engine_state() -> u32 {
    ENGINE.get().state()
}

/// Write `count` (at most 4096) values of `sampleTruncatedDist` to DATA, from a new
/// `std::normal_distribution` of `float` when `single` is 1. Returns `count`, or -1 with
/// the engine unchanged for invalid input or a range that is met too seldom: all values
/// together have 2²² draws and 64 more for each value.
#[no_mangle]
pub extern "C" fn random_truncated(
    single: u32,
    mean: f64,
    stddev: f64,
    min: f64,
    max: f64,
    count: u32,
) -> i32 {
    if count > 1 << 12 {
        return -1;
    }
    let mut engine = ENGINE.get();
    let values: Option<Vec<f64>> = if single == 0 {
        NormalDistribution::<f64>::new(mean, stddev)
            .and_then(|mut d| d.sample_truncated_list(&mut engine, min, max, count as usize))
    } else {
        NormalDistribution::<f32>::new(mean as f32, stddev as f32).and_then(|mut d| {
            let (min, max) = (min as f32, max as f32);
            let list = d.sample_truncated_list(&mut engine, min, max, count as usize)?;
            Some(list.into_iter().map(f64::from).collect())
        })
    };
    let Some(values) = values else { return -1 };
    ENGINE.set(engine);
    DATA.with_borrow_mut(|v| *v = values);
    count as i32
}

/// Make the sampler of this instance: `kind` as in [sample_points], the spacings (the
/// first one for HCP and Poisson disk), the attempts per active point of a Poisson
/// disk, and `options` 1 for `float` plus 2 for the compiled behaviour. Returns 0, with
/// the earlier sampler kept, for invalid input.
#[no_mangle]
pub extern "C" fn sampler_create(
    kind: u32,
    sx: f64,
    sy: f64,
    sz: f64,
    points_per_iteration: u32,
    options: u32,
) -> u32 {
    let sampler = match kind {
        0 => Sampler::grid(Vec3::new(sx, sy, sz)),
        1 => Sampler::hcp(sx),
        2 => Sampler::poisson_disk(sx, points_per_iteration),
        _ => None,
    };
    let Some(mut sampler) = sampler.filter(|_| options < 4) else {
        return 0;
    };
    if options & 1 != 0 {
        sampler = sampler.in_single_precision();
    }
    sampler.set_compiled_quirks(options & 2 != 0);
    SAMPLER.set(Some(sampler));
    1
}

/// 0 to 2: the spacing on X, Y and Z; else the separation. NaN without a sampler.
#[no_mangle]
pub extern "C" fn sampler_separation(item: u32) -> f64 {
    SAMPLER.with_borrow(|s| {
        s.as_ref().map_or(f64::NAN, |s| match item {
            0 => s.spacing().x,
            1 => s.spacing().y,
            2 => s.spacing().z,
            _ => s.separation(),
        })
    })
}

/// `SetSeparation`. Returns 0, unchanged, unless it is positive and finite.
#[no_mangle]
pub extern "C" fn sampler_set_separation(separation: f64) -> u32 {
    SAMPLER.with_borrow_mut(|s| {
        s.as_mut()
            .is_some_and(|s| s.set_separation(separation))
            .into()
    })
}

/// Draw the points of a volume (codes and limits of [sample_points]) with the sampler
/// and the engine of this instance. Returns the number of values in DATA, or -1.
#[no_mangle]
pub extern "C" fn sampler_sample(
    volume: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    a: f64,
    b: f64,
    c: f64,
) -> i32 {
    output(SAMPLER.with_borrow_mut(|s| {
        let s = s.as_mut()?;
        let volume = volume_of(volume, a, b, c)?;
        few_sites_of(s, volume).then_some(())?;
        let mut engine = ENGINE.get();
        let points = s.sample(&mut engine, Vec3::new(cx, cy, cz), volume)?;
        ENGINE.set(engine);
        Some(points)
    }))
}

/// `ChPDLayerSamplerBox` in the box around (cx, cy, cz) with half dimensions hx, hy, hz;
/// in `float` when `single` is 1. Returns the number of values in DATA, or -1, also for
/// more than 2¹⁶ cells in all layers together.
#[no_mangle]
pub extern "C" fn sample_layers(
    cx: f64,
    cy: f64,
    cz: f64,
    hx: f64,
    hy: f64,
    hz: f64,
    diameter: f64,
    padding_factor: f64,
    single: u32,
) -> i32 {
    let (half, step) = (Vec3::new(hx, hy, hz), diameter * padding_factor);
    let few = few_sites(
        SamplingType::PoissonDisk,
        half,
        Vec3::new(step, step, step),
        DEFAULT,
    );
    let center = Vec3::new(cx, cy, cz);
    output(few.then_some(()).and_then(|()| {
        sampling::poisson_layers(center, half, diameter, padding_factor, single != 0)
    }))
}

/// `ChPDGrid::Resize`; `compiled_quirks` 1 keeps the earlier content of the list.
#[no_mangle]
pub extern "C" fn pd_grid_resize(x: u32, y: u32, z: u32, compiled_quirks: u32) -> u32 {
    let dims = [x, y, z].map(|n| n as usize);
    GRID.with_borrow_mut(|g| g.resize(dims, compiled_quirks != 0).into())
}

/// The number of cells along the axis 0, 1 or 2.
#[no_mangle]
pub extern "C" fn pd_grid_dim(axis: u32) -> u32 {
    GRID.with_borrow(|g| match axis {
        0 => g.dim_x() as u32,
        1 => g.dim_y() as u32,
        2 => g.dim_z() as u32,
        _ => 0,
    })
}

/// `SetCellPoint`. Returns 0, unchanged, outside the grid or for a point that is not finite.
#[no_mangle]
pub extern "C" fn pd_grid_set_point(i: i32, j: i32, k: i32, x: f64, y: f64, z: f64) -> u32 {
    let (cell, p) = ([i, j, k].map(i64::from), Vec3::new(x, y, z));
    GRID.with_borrow_mut(|g| (p.is_finite() && g.set_cell_point(cell, p)).into())
}

/// `GetCellPoint`: 3 values in DATA, or 0 for an empty cell or one outside the grid.
#[no_mangle]
pub extern "C" fn pd_grid_point(i: i32, j: i32, k: i32) -> i32 {
    let cell = [i, j, k].map(i64::from);
    let Some(p) = GRID.with_borrow(|g| g.cell_point(cell)) else {
        return 0;
    };
    output(Some(vec![p]))
}
