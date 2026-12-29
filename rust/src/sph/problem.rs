//! `ChFsiProblemCartesian` and `ChFsiProblemCylindrical` of
//! `src/chrono_fsi/sph/ChFsiProblemSPH.cpp`: the particle and wall-marker grids of an
//! SPH problem before the fluid system is built.
//!
//! SPH particles and boundary BCE markers live on an integer grid of spacing `d0` (m).
//! The Cartesian grid maps `(i, j, k)` to `d0 (i, j, k)`; the cylindrical grid maps
//! `(ir, ia, k)` to radius `d0 ir`, angle `2 pi ia / floor(2 pi ir)` and height `d0 k`
//! (`Grid2Point`). [Problem::initialize] converts the grid points, adds the offsets of
//! the last construction, computes the bounding boxes and the computational domain
//! (`ChFsiProblemSPH::Initialize`). Units are m, kg/m³, Pa and m/s.
//!
//! The C++ keeps the grid points in hash sets whose iteration order is that of the
//! standard library. Here the points are sorted by `(i, j, k)`: the sets agree, the
//! order is deterministic.
//!
//! Upstream defects, with the documented behaviour as the default and the compiled one
//! behind `compiled_quirks`:
//! - `AddCylindricalContainer` sizes its side-wall rings with `round(2 pi ir)` while
//!   `Grid2Point` divides the circle by `floor(2 pi ir)`. When the two differ (ir = 2, 3,
//!   6, 7, ...) the last angular index lands on angle 2 pi, a second marker on top of index
//!   0. The default uses `floor`, as the floors, roofs and fluid rings do.
//! - The height-map `Construct` reads pixel `ceil(x / dx)` for the last column and row,
//!   which can be one past the image when `x / dx` rounds up; the index is clamped to the
//!   last pixel here. An image narrower than two pixels is rejected (the C++ reads pixel
//!   -1).
//!
//! Every construction checks its point count against [MAX_POINTS] before it changes the
//! problem, and rejected calls leave the problem unchanged.

use crate::fsi::FsiSystem;
use crate::geometry::Aabb;
use crate::math::{Frame, Quat, Vec3};
pub use crate::mbs_yaml::sph::{box_side, cyl_side, BcType};
use crate::mbs_yaml::sph::{Domain, GeometryType, SphDescription};
use crate::physics::{Body, System};
use crate::sph::boundary::Problem as Physics;
use crate::sph::crm::Rheology;
use crate::sph::Kernel;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

pub mod solids;
pub mod wavetank;

pub use solids::{BodyMesh, FeaSurface, Prepared};
pub use wavetank::{Beach, WaveTank, Wavemaker, WavemakerType};

/// Largest number of grid points (SPH particles plus boundary markers, counted before
/// duplicates merge) of one problem. A wasm32 instance holds 2^16 of them.
pub const MAX_POINTS: usize = if cfg!(target_arch = "wasm32") {
    1 << 16
} else {
    1 << 24
};

/// Largest number of pixels of a height map.
pub const MAX_PIXELS: usize = 1 << 20;

/// Every side of a [box_side] or [cyl_side] wall code (`BoxSide::ALL`, `CylSide::ALL`).
pub const ALL_SIDES: i32 = 0xFFFF;

/// Grid of the problem: `ChFsiProblemCartesian` or `ChFsiProblemCylindrical`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grid {
    Cartesian,
    Cylindrical,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A length, spacing, position, flag set or image that the class cannot use.
    InvalidInput,
    /// More than [MAX_POINTS] grid points or [MAX_PIXELS] pixels.
    TooLarge,
    /// A construction of the other grid type.
    WrongGrid,
    /// No SPH particle and no marker to initialize.
    Empty,
    /// A description that the builder does not construct: a domain of the other geometry type, or
    /// depth-based pressure without a zero height.
    Unsupported,
    /// The fill of a body mesh leaves the box of its markers ([Problem::remove_inside_mesh]).
    NotWatertight,
}

/// One primitive of `utils::ChBodyGeometry` in body coordinates, as `InsidePoint` reads it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Sphere {
        center: Vec3,
        radius: f64,
    },
    /// Full dimensions.
    Box {
        center: Vec3,
        rot: Quat,
        dims: Vec3,
    },
    /// Axis along local Z.
    Cylinder {
        center: Vec3,
        rot: Quat,
        radius: f64,
        length: f64,
    },
}

impl Shape {
    pub(crate) fn valid(&self) -> bool {
        match *self {
            Self::Sphere { center, radius } => center.is_finite() && radius.is_finite(),
            Self::Box { center, rot, dims } => {
                center.is_finite() && rot.is_finite() && dims.is_finite()
            }
            Self::Cylinder {
                center,
                rot,
                radius,
                length,
            } => center.is_finite() && rot.is_finite() && radius.is_finite() && length.is_finite(),
        }
    }

    /// `InsidePoint` for one shape, grown by `envelope` (m).
    pub fn contains(&self, p: Vec3, envelope: f64) -> bool {
        match *self {
            Self::Sphere { center, radius } => {
                let r = radius + envelope;
                (p - center).norm_squared() <= r * r
            }
            Self::Box { center, rot, dims } => {
                let q = rot.conjugate().rotate(p - center);
                let h = dims * 0.5 + Vec3::new(envelope, envelope, envelope);
                q.x.abs() <= h.x && q.y.abs() <= h.y && q.z.abs() <= h.z
            }
            Self::Cylinder {
                center,
                rot,
                radius,
                length,
            } => {
                let q = rot.conjugate().rotate(p - center);
                let r = radius + envelope;
                q.x * q.x + q.y * q.y <= r * r && q.z.abs() <= length / 2. + envelope
            }
        }
    }
}

/// Grid points converted by [Problem::initialize].
#[derive(Clone, Debug, PartialEq)]
pub struct Markers {
    /// SPH particle positions (m), sorted by grid coordinate.
    pub sph: Vec<Vec3>,
    /// Boundary BCE marker positions (m), sorted by grid coordinate.
    pub bce: Vec<Vec3>,
    /// Box of the SPH particles.
    pub sph_aabb: Aabb,
    /// Box of the particles and markers.
    pub aabb: Aabb,
    /// Computational domain and its boundary conditions per axis.
    pub domain: Aabb,
    pub bc: [BcType; 3],
}

/// Initial particle state of `ChFsiFluidSystemSPH::ParticlePropertiesCallback` and of the
/// depth-based callback of `ChParserSphYAML`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleState {
    /// kg/m³, Pa, Pa·s, m/s.
    pub density: f64,
    pub pressure: f64,
    pub viscosity: f64,
    pub velocity: Vec3,
    /// Diagonal of the initial stress (Pa), `-pressure` with depth-based pressure.
    pub tau_diag: f64,
    /// MCC consolidation pressure (Pa), zero unless set.
    pub consolidation_pressure: f64,
}

/// Material and options of the initial state callback.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParticleProperties {
    /// Reference density (kg/m³), viscosity (Pa·s) and sound speed (m/s).
    pub density: f64,
    pub viscosity: f64,
    pub sound_speed: f64,
    /// Gravity (m/s²); only its Z component enters.
    pub gravity: Vec3,
    /// Hydrostatic pressure below this free-surface height (m).
    pub zero_height: Option<f64>,
    /// Initial velocity (m/s).
    pub velocity: Option<Vec3>,
    /// Initial spacing (m) of a CRM problem with the MCC rheology: the pressure is at least
    /// `rho g d0 / 4` and the consolidation pressure is 1.01 times the pressure. Without a
    /// zero height the pressure is 1e3 Pa (the default `ParticlePropertiesCallback`).
    pub mcc_spacing: Option<f64>,
    /// `GetBasePressure` (Pa), added to the hydrostatic pressure below the zero height after the
    /// density is set (DepthPressurePropertiesCallback).
    pub base_pressure: f64,
}

impl ParticleProperties {
    /// The state of a particle at `pos` (m). None for non-finite input.
    pub fn state(&self, pos: Vec3) -> Option<ParticleState> {
        let mut s = ParticleState {
            density: self.density,
            pressure: 0.,
            viscosity: self.viscosity,
            velocity: Vec3::ZERO,
            tau_diag: 0.,
            consolidation_pressure: 0.,
        };
        if let Some(zero) = self.zero_height {
            // DepthPressurePropertiesCallback::set.
            let gz = self.gravity.z.abs();
            let c2 = self.sound_speed * self.sound_speed;
            let mut p0 = self.density * gz * (zero - pos.z);
            s.density = self.density + p0 / c2;
            p0 += self.base_pressure;
            if let Some(d0) = self.mcc_spacing {
                if gz <= 0. {
                    return None;
                }
                p0 = p0.max(self.density * gz * d0 / 4.);
                s.consolidation_pressure = 1.01 * p0;
            }
            s.pressure = p0;
            s.tau_diag = -p0;
        } else if self.mcc_spacing.is_some() {
            // ParticlePropertiesCallback::set for a Cam-Clay problem.
            s.pressure = 1e3;
            s.consolidation_pressure = 1.01 * s.pressure;
            s.tau_diag = -s.pressure;
        }
        if let Some(v) = self.velocity {
            s.velocity = v;
        }
        let ok = [
            s.density,
            s.pressure,
            s.viscosity,
            s.tau_diag,
            s.consolidation_pressure,
        ]
        .iter()
        .all(|x| x.is_finite())
            && s.velocity.is_finite();
        ok.then_some(s)
    }
}

/// `ChFsiProblemSPH` with its Cartesian or cylindrical grid.
#[derive(Clone, Debug, PartialEq)]
pub struct Problem {
    grid: Grid,
    // Only the coupled YAML builder may request a larger explicit step.
    pub(super) coupled_yaml: bool,
    spacing: f64,
    layers: i32,
    compiled_quirks: bool,
    sph: BTreeSet<[i32; 3]>,
    bce: BTreeSet<[i32; 3]>,
    offset_sph: Vec3,
    offset_bce: Vec3,
    domain: Option<(Aabb, [BcType; 3])>,
    wavemaker: Option<wavetank::Actuated>,
    verbose: bool,
    log: String,
    /// The names, meshes and reference frames (in the center-of-mass frame) by body number.
    names: BTreeMap<usize, String>,
    meshes: Vec<(usize, BodyMesh)>,
    references: Vec<Frame>,
    /// FEA surfaces with their embedded check.
    surfaces: Vec<(FeaSurface, bool)>,
    // Used only for ProcessFeaMesh1D. The FSI interface registers its own live markers.
    pub(crate) checked_cables: Vec<FeaSurface>,
    /// The 1-D and the 2-D surface of each mesh of `add_fea_mesh`, as numbers in `surfaces`.
    fea_meshes: Vec<[Option<usize>; 2]>,
    /// The body markers of the last [Problem::prepare].
    body_bce: Vec<Vec<Vec3>>,
}

/// `(int)std::round(x)`, rejected outside the `int` range.
fn iround(x: f64) -> Option<i32> {
    let r = x.round();
    (r.is_finite() && r >= f64::from(i32::MIN) && r <= f64::from(i32::MAX)).then_some(r as i32)
}

/// `round(x / spacing)` as a cell count, [Error::TooLarge] beyond [MAX_POINTS] cells either way:
/// no grid of the problem can hold such an axis, and the bound keeps every later `+ 1`, `- nz`
/// and product inside `i32` and `i64`. The moving patch of [crate::terrain::crm] sizes its slabs
/// with it too.
pub(crate) fn cells(x: f64, spacing: f64) -> Result<i32, Error> {
    let r = (x / spacing).round();
    if !r.is_finite() {
        return Err(Error::InvalidInput);
    }
    if r.abs() > MAX_POINTS as f64 {
        return Err(Error::TooLarge);
    }
    Ok(r as i32)
}

/// A count of `round(length / spacing) + 1` points along one axis.
fn axis_count(length: f64, spacing: f64) -> Result<i64, Error> {
    if !length.is_finite() || length < 0. {
        return Err(Error::InvalidInput);
    }
    Ok(i64::from(cells(length, spacing)?) + 1)
}

fn checked_product(n: &[i64]) -> Option<i64> {
    n.iter()
        .try_fold(1i64, |a, &b| if b < 0 { None } else { a.checked_mul(b) })
}

impl Problem {
    /// `ChFsiProblemCartesian(spacing)` or `ChFsiProblemCylindrical(spacing)` with `layers`
    /// boundary layers (`GetNumBCELayers`, 3 by default upstream).
    pub fn new(grid: Grid, spacing: f64, layers: usize) -> Option<Self> {
        if !spacing.is_finite() || spacing <= 0. || layers == 0 || layers > 64 {
            return None;
        }
        Some(Self {
            coupled_yaml: false,
            grid,
            spacing,
            layers: layers as i32,
            compiled_quirks: false,
            sph: BTreeSet::new(),
            bce: BTreeSet::new(),
            offset_sph: Vec3::ZERO,
            offset_bce: Vec3::ZERO,
            domain: None,
            wavemaker: None,
            verbose: false,
            log: String::new(),
            names: BTreeMap::new(),
            meshes: Vec::new(),
            references: Vec::new(),
            surfaces: Vec::new(),
            checked_cables: Vec::new(),
            fea_meshes: Vec::new(),
            body_bce: Vec::new(),
        })
    }

    /// Reproduce the compiled upstream results listed in the module documentation.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn grid(&self) -> Grid {
        self.grid
    }

    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    pub fn num_bce_layers(&self) -> usize {
        self.layers as usize
    }

    /// Number of distinct SPH particle grid points.
    pub fn num_sph(&self) -> usize {
        self.sph.len()
    }

    /// Number of distinct boundary marker grid points.
    pub fn num_bce(&self) -> usize {
        self.bce.len()
    }

    /// Grid coordinates of the SPH particles, sorted.
    pub fn sph_points(&self) -> impl Iterator<Item = [i32; 3]> + '_ {
        self.sph.iter().copied()
    }

    /// Grid coordinates of the boundary markers, sorted.
    pub fn bce_points(&self) -> impl Iterator<Item = [i32; 3]> + '_ {
        self.bce.iter().copied()
    }

    /// Offsets (m) added to the SPH particle and boundary marker grid points.
    pub fn offsets(&self) -> (Vec3, Vec3) {
        (self.offset_sph, self.offset_bce)
    }

    fn room(&self, extra: i64) -> Result<(), Error> {
        let total = (self.sph.len() + self.bce.len()) as i64;
        let limit = if self.coupled_yaml {
            MAX_POINTS.max(super::run::COUPLED_MARKERS)
        } else {
            MAX_POINTS
        };
        match total.checked_add(extra) {
            Some(n) if n <= limit as i64 => Ok(()),
            _ => Err(Error::TooLarge),
        }
    }

    fn require(&self, grid: Grid) -> Result<(), Error> {
        if self.grid == grid {
            Ok(())
        } else {
            Err(Error::WrongGrid)
        }
    }

    /// `ChFsiProblemCartesian::Construct(box_size, pos, side_flags)`: a block of particles
    /// whose bottom face is centered at `pos`, and a container on the sides of
    /// `side_flags` ([box_side] bits).
    pub fn construct_box(&mut self, size: Vec3, pos: Vec3, side_flags: i32) -> Result<(), Error> {
        self.require(Grid::Cartesian)?;
        let s = self.spacing;
        if !pos.is_finite() || side_flags < 0 {
            return Err(Error::InvalidInput);
        }
        let (nx, ny, nz) = (
            axis_count(size.x, s)?,
            axis_count(size.y, s)?,
            axis_count(size.z, s)?,
        );
        let walls = if side_flags != 0 {
            self.container_count(size, side_flags)?
        } else {
            0
        };
        self.room(
            checked_product(&[nx, ny, nz])
                .and_then(|n| n.checked_add(walls))
                .ok_or(Error::TooLarge)?,
        )?;
        for ix in 0..nx as i32 {
            for iy in 0..ny as i32 {
                for iz in 0..nz as i32 {
                    self.sph.insert([ix, iy, iz]);
                }
            }
        }
        self.offset_sph = pos - Vec3::new(size.x / 2., size.y / 2., 0.);
        let n = self.sph.len();
        self.say(format_args!(
            "Construct box ChFsiProblemSPH\n  Particle grid size: {nx} {ny} {nz}\n  \
             Num. SPH particles: {n}\n"
        ));
        if side_flags != 0 {
            self.box_container(size, pos, side_flags);
        }
        Ok(())
    }

    fn container_count(&self, size: Vec3, side_flags: i32) -> Result<i64, Error> {
        let s = self.spacing;
        let (nx, ny, nz) = (
            axis_count(size.x, s)?,
            axis_count(size.y, s)?,
            axis_count(size.z, s)?,
        );
        let l = i64::from(self.layers);
        let mut n = 0i64;
        let faces = [
            (box_side::Z_NEG, [nx, ny, l]),
            (box_side::Z_POS, [nx, ny, l]),
            (box_side::X_NEG, [ny, l, nz + 2 * l]),
            (box_side::X_POS, [ny, l, nz + 2 * l]),
            (box_side::Y_NEG, [nx + 2 * l, l, nz + 2 * l]),
            (box_side::Y_POS, [nx + 2 * l, l, nz + 2 * l]),
        ];
        for (bit, dims) in faces {
            if side_flags & bit != 0 {
                n = checked_product(&dims)
                    .and_then(|c| n.checked_add(c))
                    .ok_or(Error::TooLarge)?;
            }
        }
        Ok(n)
    }

    /// `ChFsiProblemCartesian::AddBoxContainer`: boundary layers outside the faces of a box
    /// whose bottom face is centered at `pos`. Returns the number of distinct markers.
    pub fn add_box_container(
        &mut self,
        size: Vec3,
        pos: Vec3,
        side_flags: i32,
    ) -> Result<usize, Error> {
        self.require(Grid::Cartesian)?;
        if !pos.is_finite() || side_flags < 0 {
            return Err(Error::InvalidInput);
        }
        let n = self.container_count(size, side_flags)?;
        self.room(n)?;
        self.box_container(size, pos, side_flags);
        Ok(self.bce.len())
    }

    fn box_container(&mut self, size: Vec3, pos: Vec3, side_flags: i32) {
        let s = self.spacing;
        // container_count accepted the sizes, so every axis holds at most MAX_POINTS cells.
        let n = |x: f64| cells(x, s).map_or(0, |c| c + 1);
        let (nx, ny, nz) = (n(size.x), n(size.y), n(size.z));
        let l = self.layers;
        let on = |bit: i32| side_flags & bit != 0;
        let count = self.container_count(size, side_flags).unwrap_or(0);
        let bce = &mut self.bce;
        for (bit, top) in [(box_side::Z_NEG, false), (box_side::Z_POS, true)] {
            if on(bit) {
                for ix in 0..nx {
                    for iy in 0..ny {
                        for iz in 1..=l {
                            bce.insert([ix, iy, if top { nz - 1 + iz } else { -iz }]);
                        }
                    }
                }
            }
        }
        for (bit, pos_side) in [(box_side::X_NEG, false), (box_side::X_POS, true)] {
            if on(bit) {
                for iy in 0..ny {
                    for ix in -l..0 {
                        for iz in -l..nz + l {
                            bce.insert([if pos_side { nx - 1 - ix } else { ix }, iy, iz]);
                        }
                    }
                }
            }
        }
        for (bit, pos_side) in [(box_side::Y_NEG, false), (box_side::Y_POS, true)] {
            if on(bit) {
                for ix in -l..nx + l {
                    for iy in -l..0 {
                        for iz in -l..nz + l {
                            bce.insert([ix, if pos_side { ny - 1 - iy } else { iy }, iz]);
                        }
                    }
                }
            }
        }
        self.offset_bce = pos - Vec3::new(size.x / 2., size.y / 2., 0.);
        let n = self.bce.len();
        self.say(format_args!(
            "Construct box container\n  Particle grid size:        {nx} {ny} {nz}\n  \
             Num. boundary BCE markers: {n} ({count})\n"
        ));
    }

    /// `ChFsiProblemCartesian::Construct(heightmap_file, length, width, height_range, depth,
    /// uniform_depth, pos, side_flags)` on the gray levels of a `columns`-wide image in
    /// reading order (top row first), as `STB::Gray` returns them (0 to
    /// [crate::terrain::GRAY_RANGE]). Below the surface lie `round(depth / d0) + 1` particles
    /// (`uniform_depth`) or particles down to `depth` below height zero, then the bottom
    /// layers (Z_NEG). The side walls (X and Y bits) span the full height range.
    #[allow(clippy::too_many_arguments)]
    pub fn construct_height_map(
        &mut self,
        columns: usize,
        levels: &[u16],
        length: f64,
        width: f64,
        height_range: [f64; 2],
        depth: f64,
        uniform_depth: bool,
        pos: Vec3,
        side_flags: i32,
    ) -> Result<(), Error> {
        self.require(Grid::Cartesian)?;
        if levels.len() > MAX_PIXELS {
            return Err(Error::TooLarge);
        }
        if columns < 2 || !levels.len().is_multiple_of(columns) || levels.len() / columns < 2 {
            return Err(Error::InvalidInput);
        }
        let finite = [length, width, height_range[0], height_range[1], depth]
            .iter()
            .all(|x| x.is_finite());
        if !finite
            || length <= 0.
            || width <= 0.
            || depth < 0.
            || !pos.is_finite()
            || side_flags < 0
        {
            return Err(Error::InvalidInput);
        }
        let (nx_img, ny_img) = (columns, levels.len() / columns);
        let gray = |ix: usize, iy: usize| f64::from(levels[iy * columns + ix]);
        let dx = length / (nx_img - 1) as f64;
        let dy = width / (ny_img - 1) as f64;
        let g_min = levels.iter().copied().min().map_or(0., f64::from);
        let g_max = levels.iter().copied().max().map_or(0., f64::from);
        let h_scale = (height_range[1] - height_range[0]) / crate::terrain::GRAY_RANGE;
        let s = self.spacing;
        let iz_min = cells(height_range[0] + g_min * h_scale, s)?;
        let iz_max = cells(height_range[0] + g_max * h_scale, s)?;
        let nx0 = cells(length, s)?;
        let ny0 = cells(width, s)?;
        if nx0 < 1 || ny0 < 1 {
            return Err(Error::InvalidInput);
        }
        let (step_x, step_y) = (length / f64::from(nx0), width / f64::from(ny0));
        let (nx, ny) = (nx0 + 1, ny0 + 1);
        // The column loop below runs nx ny times before the point count is known.
        if i64::from(nx) * i64::from(ny) > MAX_POINTS as i64 {
            return Err(Error::TooLarge);
        }
        let nz = cells(depth, s)? + 1;
        let l = self.layers;
        let on = |bit: i32| side_flags & bit != 0;

        // Column heights first, so that the count is known before any insertion.
        let last = |i: f64, n: usize| (i as usize).min(n - 1);
        let mut columns_iz = Vec::new();
        let mut count = 0i64;
        for ix in 0..nx {
            let x = f64::from(ix) * step_x;
            let ix1 = if ix == nx - 1 {
                nx_img - 2
            } else {
                last((x / dx).floor(), nx_img)
            };
            let ix2 = if ix == 0 {
                1
            } else {
                last((x / dx).ceil(), nx_img)
            };
            let wx = (ix2 as f64 * dx - x) / dx;
            for iy in 0..ny {
                let y = f64::from(iy) * step_y;
                let iy1 = if iy == ny - 1 {
                    ny_img - 2
                } else {
                    last((y / dy).floor(), ny_img)
                };
                let iy2 = if iy == 0 {
                    1
                } else {
                    last((y / dy).ceil(), ny_img)
                };
                let wy = (iy2 as f64 * dy - y) / dy;
                let h1 = wx * gray(ix1, iy1) + (1. - wx) * gray(ix2, iy1);
                let h2 = wx * gray(ix1, iy2) + (1. - wx) * gray(ix2, iy2);
                let z = height_range[0] + (wy * h1 + (1. - wy) * h2) * h_scale;
                let iz = iround(z / s).ok_or(Error::InvalidInput)?;
                let n = if uniform_depth {
                    nz
                } else {
                    iz.checked_add(nz).ok_or(Error::InvalidInput)?
                };
                count += i64::from(n.max(0)) + if on(box_side::Z_NEG) { i64::from(l) } else { 0 };
                columns_iz.push((ix, iy, iz, n));
            }
        }
        let nz_min = iz_min - nz - l;
        let nz_max = iz_max + l;
        let walls_z = i64::from((nz_max - nz_min).max(0));
        for (bit, len) in [
            (box_side::X_NEG, ny),
            (box_side::X_POS, ny),
            (box_side::Y_NEG, nx + 2 * l),
            (box_side::Y_POS, nx + 2 * l),
        ] {
            if on(bit) {
                count = count.saturating_add(i64::from(len) * i64::from(l) * walls_z);
            }
        }
        self.room(count)?;

        // Image rows run from the top; the grid runs from the bottom-left corner.
        let flip = |p: [i32; 3]| [p[0], (ny - 1) - p[1], p[2]];
        for (ix, iy, top, n) in columns_iz {
            let mut iz = top;
            for _ in 0..n.max(0) {
                self.sph.insert(flip([ix, iy, iz]));
                iz -= 1;
            }
            if on(box_side::Z_NEG) {
                for _ in 0..l {
                    self.bce.insert(flip([ix, iy, iz]));
                    iz -= 1;
                }
            }
        }
        for (bit, pos_side) in [(box_side::X_NEG, false), (box_side::X_POS, true)] {
            if on(bit) {
                for iy in 0..ny {
                    for ix in -l..0 {
                        for k in nz_min..nz_max {
                            self.bce
                                .insert(flip([if pos_side { nx - 1 - ix } else { ix }, iy, k]));
                        }
                    }
                }
            }
        }
        for (bit, pos_side) in [(box_side::Y_NEG, false), (box_side::Y_POS, true)] {
            if on(bit) {
                for ix in -l..nx + l {
                    for iy in -l..0 {
                        for k in nz_min..nz_max {
                            self.bce
                                .insert(flip([ix, if pos_side { ny - 1 - iy } else { iy }, k]));
                        }
                    }
                }
            }
        }
        self.offset_sph = pos - Vec3::new(length / 2., width / 2., 0.);
        let (n, m) = (self.sph.len(), self.bce.len());
        self.say(format_args!(
            "Construct ChFsiProblemSPH from heightmap file\n  Heightmap filename: \n  \
             Num. SPH particles: {n}\n  Num. BCE markers:   {m}\n"
        ));
        if side_flags != 0 {
            self.offset_bce = self.offset_sph;
        }
        Ok(())
    }

    fn rings(
        &self,
        radius_inner: f64,
        radius_outer: f64,
        height: f64,
    ) -> Result<(bool, i32, i32, i32), Error> {
        let s = self.spacing;
        let finite = [radius_inner, radius_outer, height]
            .iter()
            .all(|x| x.is_finite());
        if !finite || radius_inner < 0. || radius_outer < radius_inner || height < 0. {
            return Err(Error::InvalidInput);
        }
        let filled = radius_inner < 0.5 * s;
        let ir_start = cells(radius_inner, s)?;
        let nr = cells(radius_outer - radius_inner, s)? + 1;
        let nz = cells(height, s)? + 1;
        if ir_start.checked_add(nr).is_none_or(|n| n > 1 << 20) {
            return Err(Error::TooLarge);
        }
        Ok((filled, ir_start, nr, nz))
    }

    /// Points on the ring of radius index `ir`: `floor(2 pi ir)`, the division of `Grid2Point`.
    fn ring_points(ir: i32) -> i32 {
        (TAU * f64::from(ir)).floor() as i32
    }

    /// Points on a side-wall ring: `round(2 pi ir)` as compiled, `floor` by default.
    fn wall_ring_points(&self, ir: i32) -> i32 {
        if self.compiled_quirks {
            (TAU * f64::from(ir)).round() as i32
        } else {
            Self::ring_points(ir)
        }
    }

    /// `ChFsiProblemCylindrical::Construct(radius_inner, radius_outer, height, pos,
    /// side_flags)`: an annulus of particles (a full cylinder when the inner radius is
    /// below half the spacing) whose bottom face is centered at `pos`, and a container on
    /// the sides of `side_flags` ([cyl_side] bits).
    pub fn construct_cylinder(
        &mut self,
        radius_inner: f64,
        radius_outer: f64,
        height: f64,
        pos: Vec3,
        side_flags: i32,
    ) -> Result<(), Error> {
        self.require(Grid::Cylindrical)?;
        if !pos.is_finite() || side_flags < 0 {
            return Err(Error::InvalidInput);
        }
        let (filled, ir_start, nr, nz) = self.rings(radius_inner, radius_outer, height)?;
        let mut disk = i64::from(filled);
        for ir in ir_start..ir_start + nr {
            disk += i64::from(Self::ring_points(ir));
        }
        let count = disk.checked_mul(i64::from(nz)).ok_or(Error::TooLarge)?;
        let walls = if side_flags != 0 {
            self.cylinder_container_count(radius_inner, radius_outer, height, side_flags)?
        } else {
            0
        };
        self.room(count.checked_add(walls).ok_or(Error::TooLarge)?)?;
        if filled {
            for iz in 0..nz {
                self.sph.insert([0, 0, iz]);
            }
        }
        for ir in ir_start..ir_start + nr {
            for ia in 0..Self::ring_points(ir) {
                for iz in 0..nz {
                    self.sph.insert([ir, ia, iz]);
                }
            }
        }
        self.offset_sph = pos;
        let n = self.sph.len();
        self.say(format_args!(
            "Construct cylinder ChFsiProblemSPH;  num. SPH particles: {n} ({n})\n"
        ));
        if side_flags != 0 {
            self.cylinder_container(radius_inner, radius_outer, height, pos, side_flags)?;
        }
        Ok(())
    }

    fn cylinder_container_count(
        &self,
        radius_inner: f64,
        radius_outer: f64,
        height: f64,
        side_flags: i32,
    ) -> Result<i64, Error> {
        let (filled, ir_start, nr, nz) = self.rings(radius_inner, radius_outer, height)?;
        let l = i64::from(self.layers);
        let on = |bit: i32| side_flags & bit != 0;
        let mut disk = if filled { 1 } else { 0 };
        for ir in ir_start..ir_start + nr {
            disk += i64::from(Self::ring_points(ir));
        }
        // Ring sums stay below 2^43; one height factor can reach 2^24, so the products and
        // the total are checked.
        let mut rings = 0i64;
        let wall_height = i64::from(nz) + 2 * l;
        for bit in [cyl_side::Z_NEG, cyl_side::Z_POS] {
            if on(bit) {
                rings += disk * l;
            }
        }
        let mut wall = 0i64;
        if on(cyl_side::SIDE_EXT) {
            for ir in ir_start + nr..=ir_start + nr + self.layers {
                wall += i64::from(self.wall_ring_points(ir));
            }
        }
        if on(cyl_side::SIDE_INT) && !filled {
            if ir_start <= self.layers {
                wall += 1;
            }
            for ir in (ir_start - self.layers).max(1)..ir_start {
                wall += i64::from(self.wall_ring_points(ir));
            }
        }
        wall.checked_mul(wall_height)
            .and_then(|w| w.checked_add(rings))
            .ok_or(Error::TooLarge)
    }

    /// `ChFsiProblemCylindrical::AddCylindricalContainer`. Returns the number of distinct
    /// markers.
    pub fn add_cylindrical_container(
        &mut self,
        radius_inner: f64,
        radius_outer: f64,
        height: f64,
        pos: Vec3,
        side_flags: i32,
    ) -> Result<usize, Error> {
        self.require(Grid::Cylindrical)?;
        if !pos.is_finite() || side_flags < 0 {
            return Err(Error::InvalidInput);
        }
        let n = self.cylinder_container_count(radius_inner, radius_outer, height, side_flags)?;
        self.room(n)?;
        self.cylinder_container(radius_inner, radius_outer, height, pos, side_flags)?;
        Ok(self.bce.len())
    }

    fn cylinder_container(
        &mut self,
        radius_inner: f64,
        radius_outer: f64,
        height: f64,
        pos: Vec3,
        side_flags: i32,
    ) -> Result<(), Error> {
        let (filled, ir_start, nr, nz) = self.rings(radius_inner, radius_outer, height)?;
        let l = self.layers;
        let on = |bit: i32| side_flags & bit != 0;
        for (bit, levels) in [
            (cyl_side::Z_NEG, (-l..0).collect::<Vec<_>>()),
            (cyl_side::Z_POS, (nz..nz + l).collect()),
        ] {
            if !on(bit) {
                continue;
            }
            if filled {
                for &iz in &levels {
                    self.bce.insert([0, 0, iz]);
                }
            }
            for ir in ir_start..ir_start + nr {
                for ia in 0..Self::ring_points(ir) {
                    for &iz in &levels {
                        self.bce.insert([ir, ia, iz]);
                    }
                }
            }
        }
        if on(cyl_side::SIDE_EXT) {
            for ir in ir_start + nr..=ir_start + nr + l {
                for ia in 0..self.wall_ring_points(ir) {
                    for iz in -l..nz + l {
                        self.bce.insert([ir, ia, iz]);
                    }
                }
            }
        }
        if on(cyl_side::SIDE_INT) && !filled {
            if ir_start <= l {
                for iz in -l..nz + l {
                    self.bce.insert([0, 0, iz]);
                }
            }
            for ir in (ir_start - l).max(1)..ir_start {
                for ia in 0..self.wall_ring_points(ir) {
                    for iz in -l..nz + l {
                        self.bce.insert([ir, ia, iz]);
                    }
                }
            }
        }
        self.offset_bce = pos;
        let n = self.bce.len();
        self.say(format_args!(
            "Construct cylinder container;  num. boundary BCE markers: {n} ({n})\n"
        ));
        Ok(())
    }

    /// `Snap2Grid`: the nearest grid point of a point (m) in the problem frame. None
    /// outside the `int` range.
    pub fn snap_to_grid(&self, p: Vec3) -> Option<[i32; 3]> {
        let s = self.spacing;
        match self.grid {
            Grid::Cartesian => Some([iround(p.x / s)?, iround(p.y / s)?, iround(p.z / s)?]),
            Grid::Cylindrical => {
                let r = (p.x * p.x + p.y * p.y).sqrt();
                let mut theta = p.y.atan2(p.x);
                if theta < 0. {
                    theta += TAU;
                }
                let ir = iround(r / s)?;
                // At ir = 0 the C++ divides by zero: theta / inf rounds to 0 for finite theta.
                let d_theta = TAU / (TAU * f64::from(ir)).floor();
                Some([ir, iround(theta / d_theta)?, iround(p.z / s)?])
            }
        }
    }

    /// `Grid2Point`: the position (m) of a grid point in the problem frame.
    pub fn grid_to_point(&self, p: [i32; 3]) -> Vec3 {
        let s = self.spacing;
        match self.grid {
            Grid::Cartesian => Vec3::new(
                s * f64::from(p[0]),
                s * f64::from(p[1]),
                s * f64::from(p[2]),
            ),
            Grid::Cylindrical => {
                if p[0] == 0 {
                    return Vec3::new(0., 0., f64::from(p[2]) * s);
                }
                let r = f64::from(p[0]) * s;
                let d_theta = TAU / (TAU * f64::from(p[0])).floor();
                let theta = f64::from(p[1]) * d_theta;
                Vec3::new(r * theta.cos(), r * theta.sin(), f64::from(p[2]) * s)
            }
        }
    }

    /// `SetComputationalDomain(aabb, bc_type)`. An inverted box restores the default: the
    /// box of all markers grown by the boundary layers, with no boundary conditions.
    pub fn set_computational_domain(&mut self, aabb: Aabb, bc: [BcType; 3]) -> bool {
        if aabb.is_inverted() {
            self.domain = None;
            return true;
        }
        if !aabb.min.is_finite() || !aabb.max.is_finite() {
            return false;
        }
        self.domain = Some((aabb, bc));
        true
    }

    /// `ProcessBody` for the primitive shapes of a body: removes the SPH particles within
    /// one spacing of a shape. `frame` is the body reference frame; `bce` are the body's
    /// BCE markers in absolute coordinates, whose grid box bounds the search. Returns the
    /// number of particles removed.
    pub fn remove_inside(
        &mut self,
        frame: Frame,
        shapes: &[Shape],
        bce: &[Vec3],
    ) -> Result<usize, Error> {
        if !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || !shapes.iter().all(Shape::valid)
        {
            return Err(Error::InvalidInput);
        }
        if bce.len() > MAX_POINTS {
            return Err(Error::TooLarge);
        }
        let mut lo = [i32::MAX; 3];
        let mut hi = [-i32::MAX; 3];
        for &p in bce {
            if !p.is_finite() {
                return Err(Error::InvalidInput);
            }
            let g = self
                .snap_to_grid(p - self.offset_sph)
                .ok_or(Error::InvalidInput)?;
            for i in 0..3 {
                lo[i] = lo[i].min(g[i]);
                hi[i] = hi[i].max(g[i]);
            }
        }
        let extent: Option<i64> = (0..3).try_fold(1i64, |a, i| {
            a.checked_mul((i64::from(hi[i]) - i64::from(lo[i]) + 1).max(0))
        });
        // Each cell tests every shape: bound the product, not the box alone.
        let work = extent.and_then(|n| n.checked_mul(shapes.len().max(1) as i64));
        if work.is_none_or(|n| n > 64 * MAX_POINTS as i64) {
            return Err(Error::TooLarge);
        }
        let mut removed = 0;
        for ix in lo[0]..=hi[0] {
            for iy in lo[1]..=hi[1] {
                for iz in lo[2]..=hi[2] {
                    let p_abs = self.grid_to_point([ix, iy, iz]) + self.offset_sph;
                    let p_loc = frame.inverse_transform_point(p_abs);
                    if shapes.iter().any(|s| s.contains(p_loc, self.spacing))
                        && self.sph.remove(&[ix, iy, iz])
                    {
                        removed += 1;
                    }
                }
            }
        }
        Ok(removed)
    }

    /// `ChFsiProblemSPH::Initialize`: absolute particle and marker positions, their boxes
    /// and the computational domain.
    pub fn initialize(&self) -> Result<Markers, Error> {
        if self.sph.is_empty() && self.bce.is_empty() {
            return Err(Error::Empty);
        }
        let mut aabb = Aabb::default();
        let sph: Vec<Vec3> = self
            .sph
            .iter()
            .map(|&p| self.grid_to_point(p) + self.offset_sph)
            .collect();
        for &p in &sph {
            aabb.include(p);
        }
        let sph_aabb = aabb;
        let bce: Vec<Vec3> = self
            .bce
            .iter()
            .map(|&p| self.grid_to_point(p) + self.offset_bce)
            .collect();
        for &p in &bce {
            aabb.include(p);
        }
        let (domain, bc) = self.domain.unwrap_or_else(|| self.default_domain(aabb));
        Ok(Markers {
            sph,
            bce,
            sph_aabb,
            aabb,
            domain,
            bc,
        })
    }
}

impl Problem {
    /// `ChParserSphYAML::CreateFsiProblemSPH`: the grid of the description with its fluid domain,
    /// optional container and optional computational domain, or its wave tank, and the initial
    /// state callback of the parser. The particle properties follow
    /// `ChFsiFluidSystemSPH`: the sound speed is `10 max_velocity` for CFD and
    /// `sqrt(K / rho)` with `K = E / (3 (1 - 2 nu))` for CRM, whose viscosity keeps the
    /// default 0.001 Pa·s.
    pub fn from_description(d: &SphDescription) -> Result<(Self, ParticleProperties), Error> {
        Self::read_description(d, false)
    }

    pub(crate) fn from_coupled_description(
        d: &SphDescription,
    ) -> Result<(Self, ParticleProperties), Error> {
        Self::read_description(d, true)
    }

    fn read_description(
        d: &SphDescription,
        coupled_yaml: bool,
    ) -> Result<(Self, ParticleProperties), Error> {
        let grid = match d.geometry_type {
            GeometryType::Cartesian => Grid::Cartesian,
            GeometryType::Cylindrical => Grid::Cylindrical,
        };
        let layers = usize::try_from(d.sph.num_bce_layers).map_err(|_| Error::InvalidInput)?;
        let mut p = Self::new(grid, d.sph.initial_spacing, layers).ok_or(Error::InvalidInput)?;
        p.coupled_yaml = coupled_yaml;
        match (grid, d.fluid_domain) {
            (Grid::Cartesian, _) if d.wave_tank.is_some() => {}
            (Grid::Cartesian, Some(Domain::Box(b))) => {
                p.construct_box(b.dimensions, b.origin, b.wall_code)?
            }
            (Grid::Cylindrical, Some(Domain::Annulus(a))) => p.construct_cylinder(
                a.inner_radius,
                a.outer_radius,
                a.height,
                a.origin,
                a.wall_code,
            )?,
            _ => return Err(Error::Unsupported),
        }
        match (grid, d.container) {
            (_, None) => {}
            (Grid::Cartesian, Some(Domain::Box(b))) => {
                p.add_box_container(b.dimensions, b.origin, b.wall_code)?;
            }
            (Grid::Cylindrical, Some(Domain::Annulus(a))) => {
                p.add_cylindrical_container(
                    a.inner_radius,
                    a.outer_radius,
                    a.height,
                    a.origin,
                    a.wall_code,
                )?;
            }
            _ => return Err(Error::Unsupported),
        }
        if let Some(tank) = &d.wave_tank {
            p.wave_tank_from_description(tank)?;
        }
        if let Some(c) = d.computational_domain {
            if !p.set_computational_domain(
                Aabb {
                    min: c.min,
                    max: c.max,
                },
                c.bc,
            ) {
                return Err(Error::InvalidInput);
            }
        }
        let (density, viscosity, sound_speed, mcc) = match d.physics_problem {
            Physics::Cfd => (
                d.fluid_props.density,
                d.fluid_props.viscosity,
                10. * d.sph.max_velocity,
                false,
            ),
            Physics::Crm => {
                let s = &d.soil_props;
                let bulk = s.young_modulus / (3.0 * (1.0 - 2.0 * s.poisson_ratio));
                (
                    s.density,
                    0.001,
                    (bulk / s.density).sqrt(),
                    s.rheology_model == Rheology::Mcc,
                )
            }
        };
        let zero_height = match (d.depth_based_pressure, d.zero_height) {
            (false, _) => None,
            (true, Some(z)) if z.is_finite() => Some(z),
            (true, _) => return Err(Error::Unsupported),
        };
        let props = ParticleProperties {
            density,
            viscosity,
            sound_speed,
            gravity: d.gravity,
            zero_height,
            velocity: d.initial_velocity,
            mcc_spacing: mcc.then_some(d.sph.initial_spacing),
            base_pressure: 0.,
        };
        Ok((p, props))
    }
}

/// `markerMass` of `ChFsiFluidSystemSPH::Initialize` (kg): the reference density (kg/m³) over
/// the kernel sum of a cubic lattice of spacing `d0` (m), 21 points per axis, with smoothing
/// length `h` (m). The kernel is [crate::sph::Kernel::value], the `W3h` of SphGeneral.cuh. None for
/// a sum that is not positive.
pub fn marker_mass(kernel: Kernel, d0: f64, h: f64, rho0: f64) -> Option<f64> {
    let sum = lattice(kernel, d0, h).0;
    let m = rho0 / sum;
    (sum > 0. && m.is_finite() && m > 0.).then_some(m)
}

/// `num_neighbors` of `ChFsiFluidSystemSPH::Initialize`: the points of the lattice of
/// [marker_mass] with a positive kernel value, the center included.
pub fn num_neighbors(kernel: Kernel, d0: f64, h: f64) -> u32 {
    lattice(kernel, d0, h).1
}

// The kernel sum and the count of positive kernel values over the lattice of Initialize.
fn lattice(kernel: Kernel, d0: f64, h: f64) -> (f64, u32) {
    const IDX: i32 = 10;
    let (mut sum, mut count) = (0., 0);
    for i in -IDX..=IDX {
        for j in -IDX..=IDX {
            for k in -IDX..=IDX {
                let pos = Vec3::new(f64::from(i), f64::from(j), f64::from(k)) * d0;
                let w = kernel.value(crate::sph::length(pos), h);
                sum += w;
                if w > 0. {
                    count += 1;
                }
            }
        }
    }
    (sum, count)
}

/// A rigid body of `ChFsiProblemSPH::AddRigidBody(body, geometry, check_embedded)`: the index of
/// a body of the multibody system and its collision primitives in the body reference frame.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidBody {
    pub id: usize,
    pub shapes: Vec<Shape>,
    pub check_embedded: bool,
}

/// A problem handed to the explicit SPH step ([crate::sph::run::System]) and coupled to the
/// multibody system ([FsiSystem]).
#[derive(Clone, Debug)]
pub struct FsiSetup {
    pub fsi: FsiSystem,
    /// The fixed body of the boundary markers (`m_ground`).
    pub ground: usize,
    /// The particles removed for each body (zero without the embedded check), the wave maker
    /// last.
    pub removed: Vec<usize>,
    /// The body of the wave maker ([Problem::construct_wave_tank]).
    pub wavemaker: Option<usize>,
}

/// `CreateRigidBodyBce` for the primitives (`CreatePointsSphereInterior(r, true)`,
/// `CreatePointsBoxInterior`, `CreatePointsCylinderInterior(r, l, true)`): markers in the body
/// reference frame.
pub(crate) fn body_markers(shapes: &[Shape], d0: f64, layers: usize) -> Result<Vec<Vec3>, Error> {
    let mut out = Vec::new();
    for s in shapes {
        let (center, rot, points) = match *s {
            Shape::Sphere { center, radius } => (
                center,
                Quat::IDENTITY,
                crate::bce::sphere(radius, d0, layers, false, true, false),
            ),
            Shape::Box { center, rot, dims } => {
                (center, rot, crate::bce::box_shell(dims, d0, layers, false))
            }
            Shape::Cylinder {
                center,
                rot,
                radius,
                length,
            } => (
                center,
                rot,
                crate::bce::cylinder(radius, length, d0, layers, false, true),
            ),
        };
        let points = points.ok_or(Error::InvalidInput)?;
        if out.len() + points.len() > crate::bce::MAX_MARKERS {
            return Err(Error::TooLarge);
        }
        out.extend(points.into_iter().map(|p| center + rot.rotate(p)));
    }
    Ok(out)
}

impl Shape {
    /// The same primitive in the frame of which `frame` is the pose of this one's frame.
    fn moved(&self, frame: Frame) -> Self {
        match *self {
            Shape::Sphere { center, radius } => Shape::Sphere {
                center: frame.transform_point(center),
                radius,
            },
            Shape::Box { center, rot, dims } => Shape::Box {
                center: frame.transform_point(center),
                rot: frame.rotation * rot,
                dims,
            },
            Shape::Cylinder {
                center,
                rot,
                radius,
                length,
            } => Shape::Cylinder {
                center: frame.transform_point(center),
                rot: frame.rotation * rot,
                radius,
                length,
            },
        }
    }
}

impl Problem {
    /// `ChFsiProblemSPH::AddRigidBody` for each body, `Initialize` and the `ChFsiSystemSPH` that
    /// couples the explicit SPH step with `system`: the particles inside the bodies that check
    /// embedding are removed, the fluid of `config` ([crate::sph::run::Config::from_description])
    /// gets the particles with the state of `props` and the wall markers, each body its BCE
    /// markers in its center-of-mass frame (the primitives are given in its reference frame, as
    /// `CreateRigidBodyBce` takes them), and a new fixed ground body joins `system`
    /// (`m_ground`). The wave maker of [Self::construct_wave_tank] joins too, as the last FSI body,
    /// with its motor. The coupling step `step` (s) is the fluid step. A periodic axis of the domain
    /// is a periodic axis of the fluid. On error the problem and the system are unchanged.
    pub fn build_fsi(
        &mut self,
        system: &mut System,
        bodies: &[RigidBody],
        props: &ParticleProperties,
        config: crate::sph::run::Config,
        step: f64,
    ) -> Result<FsiSetup, Error> {
        use crate::sph::run::System as Fluid;
        let mut work = self.clone();
        let mut sys = system.clone();
        let mut ground_body = Body::new(1., Vec3::ZERO).map_err(|_| Error::InvalidInput)?;
        ground_body.fixed = true;
        let ground = sys.add_body(ground_body);
        let mut bodies = bodies.to_vec();
        let wavemaker = work.add_wavemaker(&mut sys, ground, &mut bodies)?;
        let list = work.place_bodies(&sys, &bodies)?;
        let (fluid, removed) = Fluid::from_problem(&mut work, config, props, &list)?;
        let ids: Vec<usize> = bodies.iter().map(|b| b.id).collect();
        let mut fsi =
            FsiSystem::new(fluid, &mut sys, &ids, step).map_err(|_| Error::InvalidInput)?;
        let mut body = None;
        if let Some((id, motor)) = wavemaker {
            if !fsi.add_motor(&sys, motor) {
                return Err(Error::InvalidInput);
            }
            body = Some(id);
        }
        *system = sys;
        *self = work;
        Ok(FsiSetup {
            fsi,
            ground,
            removed,
            wavemaker: body,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sph::Eos;

    #[test]
    fn box_with_container_counts_and_offsets() {
        let mut p = Problem::new(Grid::Cartesian, 0.1, 2).unwrap();
        p.construct_box(
            Vec3::new(0.4, 0.2, 0.3),
            Vec3::new(1., 0., 0.),
            ALL_SIDES & !box_side::Z_POS,
        )
        .unwrap();
        assert_eq!(p.num_sph(), 5 * 3 * 4);
        let (sph, bce) = p.offsets();
        assert_eq!(sph, Vec3::new(0.8, -0.1, 0.));
        assert_eq!(bce, sph);
        let m = p.initialize().unwrap();
        assert_eq!(m.sph.len(), 60);
        assert!((m.domain.min.z - (-0.2 - 0.2)).abs() < 1e-15);
    }

    #[test]
    fn rejections_leave_the_problem_unchanged() {
        let mut p = Problem::new(Grid::Cartesian, 0.1, 3).unwrap();
        p.construct_box(Vec3::new(0.2, 0.2, 0.2), Vec3::ZERO, 0)
            .unwrap();
        let before = p.clone();
        assert_eq!(
            p.construct_box(Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO, 0),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            p.construct_box(Vec3::new(1e3, 1e3, 1e3), Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        assert_eq!(
            p.construct_cylinder(0., 1., 1., Vec3::ZERO, 0),
            Err(Error::WrongGrid)
        );
        assert_eq!(
            p.construct_height_map(1, &[0, 0], 1., 1., [0., 1.], 0.5, true, Vec3::ZERO, 0),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            p.add_box_container(Vec3::new(-1., 1., 1.), Vec3::ZERO, ALL_SIDES),
            Err(Error::InvalidInput)
        );
        assert_eq!(p, before);
        assert!(Problem::new(Grid::Cartesian, 0., 3).is_none());
        assert!(Problem::new(Grid::Cartesian, 0.1, 0).is_none());
    }

    #[test]
    fn cylindrical_side_wall_duplicates_only_with_compiled_quirks() {
        // ir = 2: round(4 pi) = 13 but floor(4 pi) = 12, so index 12 lands on index 0.
        let mut p = Problem::new(Grid::Cylindrical, 1., 1).unwrap();
        assert_eq!(
            p.add_cylindrical_container(0., 1., 0., Vec3::ZERO, cyl_side::SIDE_EXT),
            Ok((12 + 18) * 3)
        );
        let a = p.grid_to_point([2, 12, 0]);
        let b = p.grid_to_point([2, 0, 0]);
        assert!((a - b).norm() < 1e-14);
        let mut q = Problem::new(Grid::Cylindrical, 1., 1).unwrap();
        q.set_compiled_quirks(true);
        assert_eq!(
            q.add_cylindrical_container(0., 1., 0., Vec3::ZERO, cyl_side::SIDE_EXT),
            Ok((13 + 19) * 3)
        );
    }

    #[test]
    fn last_height_map_column_past_the_image_is_clamped() {
        // 0.14 m at 0.02 m over 8 columns: the last grid column reads pixel
        // ceil(7 * 0.02 / 0.02) = ceil(7.000000000000001) = 8, one past the image.
        let (length, s) = (0.14, 0.02);
        let n = cells(length, s).unwrap();
        let (step, dx) = (length / f64::from(n), length / 7.);
        assert_eq!((f64::from(n) * step / dx).ceil(), 8.);
        let mut p = Problem::new(Grid::Cartesian, s, 1).unwrap();
        let mut levels = vec![0u16; 16];
        levels[7] = 65535;
        levels[15] = 65535;
        p.construct_height_map(8, &levels, length, 0.02, [0., 0.1], 0., true, Vec3::ZERO, 0)
            .unwrap();
        // Columns 0..=7 at depth 0: the last column takes the last pixel, 0.1 m high.
        assert_eq!(p.num_sph(), 8 * 2);
        assert_eq!(p.sph_points().filter(|q| q[2] == 5).count(), 2);
    }

    #[test]
    fn hostile_grid_sizes_are_rejected_without_work() {
        // A 2x2 image over a grid of 1e12 columns: rejected before the column loop.
        let mut p = Problem::new(Grid::Cartesian, 1e-6, 1).unwrap();
        let flat = [0u16; 4];
        assert_eq!(
            p.construct_height_map(2, &flat, 1., 1., [0., 0.], 0., true, Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        // Axis counts that round to i32::MAX: no overflow of the count plus one.
        let mut p = Problem::new(Grid::Cartesian, 1., 1).unwrap();
        let big = f64::from(i32::MAX);
        assert_eq!(
            p.construct_height_map(2, &flat, big, 1., [0., 0.], 0., true, Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        assert_eq!(
            p.construct_height_map(2, &flat, 1., 1., [0., 0.], big, true, Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        assert_eq!(
            p.construct_height_map(
                2,
                &flat,
                1.,
                1.,
                [-big, 0.],
                0.,
                false,
                Vec3::ZERO,
                ALL_SIDES
            ),
            Err(Error::TooLarge)
        );
        assert_eq!(
            p.add_box_container(Vec3::new(1., 1., big), Vec3::ZERO, box_side::Z_POS),
            Err(Error::TooLarge)
        );
        assert_eq!(
            p.add_box_container(Vec3::new(big, 1., 1.), Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        assert_eq!(p.num_bce(), 0);
        let mut c = Problem::new(Grid::Cylindrical, 1., 1).unwrap();
        assert_eq!(
            c.construct_cylinder(0., 1., big, Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        // About 2^72 points: the ring sum must not wrap into an accepted count.
        assert_eq!(
            c.construct_cylinder(0., f64::from((1 << 20) - 2), big - 2., Vec3::ZERO, 0),
            Err(Error::TooLarge)
        );
        assert_eq!(
            c.add_cylindrical_container(
                0.,
                f64::from((1 << 20) - 2),
                big - 2.,
                Vec3::ZERO,
                ALL_SIDES
            ),
            Err(Error::TooLarge)
        );
        // 2^24 levels on 2^20 rings: about 2^65 points, past i64.
        let h = f64::from(1 << 24) - 1.;
        assert_eq!(
            c.construct_cylinder(0., f64::from((1 << 20) - 2), h, Vec3::ZERO, ALL_SIDES),
            Err(Error::TooLarge)
        );
        assert_eq!(c.num_sph() + c.num_bce(), 0);
    }

    #[test]
    fn body_pruning_work_is_bounded() {
        let mut p = Problem::new(Grid::Cartesian, 0.01, 1).unwrap();
        p.construct_box(Vec3::new(0.1, 0.1, 0.1), Vec3::ZERO, 0)
            .unwrap();
        let before = p.clone();
        let shapes = vec![
            Shape::Sphere {
                center: Vec3::new(100., 0., 0.),
                radius: 0.001,
            };
            1024
        ];
        // 2^22 grid cells times 1024 shapes: rejected instead of 4e9 inside tests.
        let bce = [Vec3::ZERO, Vec3::new(1.27, 1.27, 2.55)];
        assert_eq!(
            p.remove_inside(Frame::IDENTITY, &shapes, &bce),
            Err(Error::TooLarge)
        );
        assert_eq!(p, before);
        assert_eq!(p.remove_inside(Frame::IDENTITY, &shapes[..1], &bce), Ok(0));
    }

    #[test]
    fn crm_description_takes_the_sound_speed_of_get_sound_speed() {
        use crate::mbs_yaml::sph::{BoxDomain, SoilProperties};
        // GetSoundSpeed of ChFsiFluidSystemSPH for CRM: sqrt(K / rho0), K = E / (3 (1 - 2 nu)).
        let soil = SoilProperties {
            density: 1700.,
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            rheology_model: Rheology::Mcc,
            ..SoilProperties::default()
        };
        let d = SphDescription {
            physics_problem: Physics::Crm,
            soil_props: soil,
            fluid_domain: Some(Domain::Box(BoxDomain {
                dimensions: Vec3::new(0.2, 0.2, 0.1),
                origin: Vec3::ZERO,
                wall_code: 0,
            })),
            depth_based_pressure: true,
            zero_height: Some(0.1),
            ..SphDescription::default()
        };
        let (p, props) = Problem::from_description(&d).unwrap();
        let k: f64 = 1e6 / (3. * (1. - 2. * 0.3));
        assert!((props.sound_speed - (k / 1700.).sqrt()).abs() < 1e-12);
        assert_eq!(props.viscosity, 0.001);
        assert_eq!(props.density, 1700.);
        assert_eq!(props.mcc_spacing, Some(p.spacing()));
    }

    #[test]
    fn build_fsi_hands_a_small_box_to_the_fluid() {
        let props = ParticleProperties {
            density: 1000.,
            viscosity: 1e-3,
            sound_speed: 10.,
            gravity: Vec3::new(0., 0., -9.81),
            zero_height: None,
            velocity: None,
            mcc_spacing: None,
            base_pressure: 0.,
        };
        let mut d = SphDescription::default();
        d.sph.initial_spacing = 0.05;
        d.sph.eos_type = Eos::Tait;
        d.sph.artificial_viscosity = 0.03;
        let config = crate::sph::run::Config::from_description(&d, &props).unwrap();
        let shapes = vec![Shape::Box {
            center: Vec3::ZERO,
            rot: Quat::IDENTITY,
            dims: Vec3::new(0.06, 0.06, 0.06),
        }];
        let mut p = Problem::new(Grid::Cartesian, 0.05, 2).unwrap();
        p.construct_box(Vec3::new(0.2, 0.2, 0.2), Vec3::ZERO, ALL_SIDES)
            .unwrap();
        let mut system = System::new(props.gravity);
        let id = system.add_body(Body::new(1., Vec3::new(0., 0., 0.1)).unwrap());
        // A missing body leaves the problem and the system unchanged.
        let (p0, n0) = (p.clone(), system.bodies().len());
        let bad = [RigidBody {
            id: 7,
            shapes: shapes.clone(),
            check_embedded: true,
        }];
        assert!(p
            .build_fsi(&mut system, &bad, &props, config, 1e-4)
            .is_err());
        assert_eq!((&p, system.bodies().len()), (&p0, n0));
        let bodies = [
            RigidBody {
                id,
                shapes: shapes.clone(),
                check_embedded: false,
            },
            RigidBody {
                id,
                shapes,
                check_embedded: true,
            },
        ];
        let s = p
            .build_fsi(&mut system, &bodies, &props, config, 1e-4)
            .unwrap();
        assert_eq!(s.removed.len(), 2);
        assert_eq!(s.removed[0], 0);
        assert!(s.removed[1] > 0);
        let fluid = s.fsi.fluid();
        assert_eq!(fluid.num_fluid(), 125 - s.removed[1]);
        assert_eq!(fluid.num_bodies(), 2);
        // Both bodies carry the same markers at the same pose.
        let a = &fluid.state().position;
        let n = (a.len() - fluid.num_fluid() - fluid.num_wall()) / 2;
        let first = fluid.num_fluid() + fluid.num_wall();
        assert_eq!(a[first..first + n], a[first + n..]);
        assert!(system.body(s.ground).unwrap().fixed);
        assert_eq!(s.fsi.bodies().collect::<Vec<_>>(), [id, id]);
    }

    #[test]
    fn depth_based_pressure() {
        let props = ParticleProperties {
            density: 1000.,
            viscosity: 1e-3,
            sound_speed: 10.,
            gravity: Vec3::new(0., 0., -9.81),
            zero_height: Some(1.),
            velocity: Some(Vec3::new(1., 0., 0.)),
            mcc_spacing: None,
            base_pressure: 0.,
        };
        let s = props.state(Vec3::new(0., 0., 0.25)).unwrap();
        assert!((s.pressure - 1000. * 9.81 * 0.75).abs() < 1e-9);
        assert!((s.density - (1000. + s.pressure / 100.)).abs() < 1e-12);
        assert_eq!(s.tau_diag, -s.pressure);
        assert_eq!(s.velocity, Vec3::new(1., 0., 0.));
        let mcc = ParticleProperties {
            mcc_spacing: Some(0.04),
            ..props
        };
        let s = mcc.state(Vec3::new(0., 0., 1.)).unwrap();
        assert!((s.pressure - 1000. * 9.81 * 0.01).abs() < 1e-12);
        assert!((s.consolidation_pressure - 1.01 * s.pressure).abs() < 1e-12);
    }

    /// DepthPressurePropertiesCallback::set adds the base pressure after the density (exact
    /// products of powers of two here), and the default ParticlePropertiesCallback::set gives a
    /// Cam-Clay particle p0 = 1e3 Pa and pc = 1.01 p0, a fluid particle p0 = 0 without the base
    /// pressure (ChFsiFluidSystemSPH.h:446-459 and :871-894).
    #[test]
    fn base_pressure_and_the_default_cam_clay_state() {
        let depth = ParticleProperties {
            density: 1024.,
            viscosity: 1e-3,
            sound_speed: 16.,
            gravity: Vec3::new(0., 0., -8.),
            zero_height: Some(1.),
            velocity: None,
            mcc_spacing: None,
            base_pressure: 512.,
        };
        let s = depth.state(Vec3::new(0., 0., 0.5)).unwrap();
        // p0 = 1024 * 8 * 0.5 = 4096, rho = 1024 + 4096 / 256 = 1040, p0 += 512.
        assert_eq!((s.density, s.pressure, s.tau_diag), (1040., 4608., -4608.));
        // The Cam-Clay floor applies to the pressure with its base: rho g d0 / 4 = 1024 at d0 = 0.5.
        let floor = ParticleProperties {
            mcc_spacing: Some(0.5),
            base_pressure: 0.,
            ..depth
        };
        let s = floor.state(Vec3::new(0., 0., 1.)).unwrap();
        assert_eq!(
            (s.pressure, s.consolidation_pressure),
            (1024., 1.01 * 1024.)
        );
        let default = ParticleProperties {
            zero_height: None,
            ..depth
        };
        let s = default.state(Vec3::ZERO).unwrap();
        assert_eq!((s.density, s.pressure, s.tau_diag), (1024., 0., 0.));
        let mcc = ParticleProperties {
            mcc_spacing: Some(0.01),
            ..default
        };
        let s = mcc.state(Vec3::ZERO).unwrap();
        assert_eq!(
            (s.density, s.pressure, s.consolidation_pressure, s.tau_diag),
            (1024., 1e3, 1.01 * 1e3, -1e3)
        );
    }
}
