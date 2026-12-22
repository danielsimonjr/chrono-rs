//! Height-map interpolation and terrain sampling from SCMLoader in
//! src/chrono_vehicle/terrain/SCMTerrain.cpp. Terrain-local Z points up.
use super::{Grid, Soil, Vec3};

/// A tightly packed, single-channel image. Pixels start at the top left.
/// Zero represents `min` and 255 represents `max`, both offsets in metres
/// from the grid origin along terrain-local Z.
#[derive(Clone, Copy, Debug)]
pub struct HeightMap<'a> {
    pub width: usize,
    pub height: usize,
    pub pixels: &'a [u8],
    pub min: f64,
    pub max: f64,
}

/// Undeformed and current geometry of one node in terrain coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    pub column: usize,
    pub row: usize,
    pub initial_level: f64,
    pub level: f64,
    /// Upward unit normal used by the contact law throughout the simulation.
    pub initial_normal: Vec3,
    /// Upward unit normal of the sampled surface after the last accepted step.
    pub normal: Vec3,
}

/// Positions and outward normals for a grid node in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldSurface {
    pub position: Vec3,
    pub normal: Vec3,
    pub initial_position: Vec3,
    pub initial_normal: Vec3,
}

// Use integer arithmetic for the interval so every last node lands exactly
// on the last image pixel, including on 32-bit platforms.
fn interval(i: usize, nodes: usize, pixels: usize) -> (usize, usize, f64) {
    let numerator = i as u64 * (pixels - 1) as u64;
    let denominator = (nodes - 1) as u64;
    let lo = (numerator / denominator) as usize;
    let fraction = (numerator % denominator) as f64 / denominator as f64;
    (lo, (lo + 1).min(pixels - 1), fraction)
}

// Preserve constant levels exactly. An artificial last-bit slope in a
// constant image can otherwise become a significant tilt at fine spacing.
fn interpolate(a: f64, b: f64, t: f64) -> f64 {
    if t == 1. {
        b
    } else if a.is_sign_negative() == b.is_sign_negative() {
        a + (b - a) * t
    } else {
        // Subtraction could overflow for endpoints with opposite signs.
        (1. - t) * a + t * b
    }
}

impl Grid {
    /// Initialize from one vertical offset per node, in metres relative to
    /// `origin.z`. The first row starts at (0, 0) and runs along +X.
    pub fn from_heights(
        origin: Vec3,
        columns: usize,
        rows: usize,
        spacing: f64,
        soil: Soil,
        offsets: &[f64],
    ) -> Option<Self> {
        if offsets.len() != columns.checked_mul(rows)? {
            return None;
        }
        let grid = Self::new(origin, columns, rows, spacing, soil)?;
        grid.with_initial_levels(offsets.iter().map(|h| origin.z + h).collect())
    }

    /// Bilinearly resample a grayscale image over the full grid. The first
    /// image row maps to the highest Y coordinate. Both image and grid need
    /// at least two samples per axis. At most 16,777,216 pixels are accepted.
    pub fn from_height_map(
        origin: Vec3,
        columns: usize,
        rows: usize,
        spacing: f64,
        soil: Soil,
        map: HeightMap<'_>,
    ) -> Option<Self> {
        if columns < 2
            || rows < 2
            || map.width < 2
            || map.height < 2
            || map.pixels.len() > 1 << 24
            || map.width.checked_mul(map.height)? != map.pixels.len()
            || !map.min.is_finite()
            || !map.max.is_finite()
            || map.min > map.max
        {
            return None;
        }
        let grid = Self::new(origin, columns, rows, spacing, soil)?;
        let mut levels = Vec::with_capacity(grid.state.cells.len());
        let gray = |x, y| f64::from(map.pixels[y * map.width + x]);
        for row in 0..rows {
            let (y0, y1, ay) = interval(rows - 1 - row, rows, map.height);
            for col in 0..columns {
                let (x0, x1, ax) = interval(col, columns, map.width);
                let left = interpolate(gray(x0, y0), gray(x0, y1), ay);
                let right = interpolate(gray(x1, y0), gray(x1, y1), ay);
                let t = interpolate(left, right, ax) / 255.;
                levels.push(origin.z + interpolate(map.min, map.max, t));
            }
        }
        grid.with_initial_levels(levels)
    }

    pub(super) fn with_initial_levels(mut self, levels: Vec<f64>) -> Option<Self> {
        if levels.len() != self.state.cells.len() || !levels.iter().all(|h| h.is_finite()) {
            return None;
        }
        for (cell, &level) in self.state.cells.iter_mut().zip(&levels) {
            cell.level = level;
        }
        self.initial = Some(levels);
        // Even finite heights can overflow the differences used for normals.
        for i in 0..self.state.cells.len() {
            self.normal(i, true)?;
        }
        Some(self)
    }

    pub(super) fn initial_level(&self, i: usize) -> f64 {
        self.initial
            .as_ref()
            .map_or(self.origin.z, |levels| levels[i])
    }

    pub(super) fn normal(&self, i: usize, initial: bool) -> Option<Vec3> {
        let Some(levels) = &self.initial else {
            return Some(Vec3::Z);
        };
        // Outside the finite patch a lookup falls back to the clamped
        // undeformed height, even when the edge node itself is depressed.
        let level = |j: usize| {
            if initial {
                levels[j]
            } else {
                self.state.cells[j].level
            }
        };
        let column = i % self.columns;
        let west = if column == 0 { levels[i] } else { level(i - 1) };
        let east = if column + 1 == self.columns {
            levels[i]
        } else {
            level(i + 1)
        };
        let south = if i < self.columns {
            levels[i]
        } else {
            level(i - self.columns)
        };
        let north = if i + self.columns >= levels.len() {
            levels[i]
        } else {
            level(i + self.columns)
        };
        let n = Vec3::new(west - east, south - north, 2. * self.spacing);
        if !n.is_finite() {
            return None;
        }
        let n = n.normalized();
        (n.z > 0.).then_some(n)
    }

    /// Retrieve one node's heights and normals. Flat grids initialized by
    /// [Self::new] retain the +Z normal even after deformation.
    pub fn surface(&self, column: usize, row: usize) -> Option<Surface> {
        let cell = self.node(column, row)?;
        let i = row * self.columns + column;
        Some(Surface {
            column,
            row,
            initial_level: self.initial_level(i),
            level: cell.level,
            initial_normal: self.normal(i, true)?,
            normal: self.normal(i, false)?,
        })
    }

    /// Transform the current and initial geometry of a node to world space.
    pub fn world_surface(&self, column: usize, row: usize) -> Option<WorldSurface> {
        let surface = self.surface(column, row)?;
        let point = self.point(row * self.columns + column);
        let frame = self.placement();
        let position = frame.transform_point(Vec3 {
            z: surface.level,
            ..point
        });
        let initial_position = frame.transform_point(Vec3 {
            z: surface.initial_level,
            ..point
        });
        if !position.is_finite() || !initial_position.is_finite() {
            return None;
        }
        Some(WorldSurface {
            position,
            normal: frame.rotation.rotate(surface.normal),
            initial_position,
            initial_normal: frame.rotation.rotate(surface.initial_normal),
        })
    }

    /// Sample the nearest node at terrain-local (x,y) inside the grid.
    /// Ties go to the higher index. Points beyond the boundary return None.
    pub fn sample(&self, x: f64, y: f64) -> Option<Surface> {
        let nearest = |p: f64, base: f64, n: usize| {
            if !p.is_finite() || p < base || p > base + (n - 1) as f64 * self.spacing {
                return None;
            }
            Some((((p - base) / self.spacing).round() as usize).min(n - 1))
        };
        self.surface(
            nearest(x, self.origin.x, self.columns)?,
            nearest(y, self.origin.y, self.rows)?,
        )
    }
}

// Chrono resolves slip in the initial tangent plane. Avoid amplifying a
// projection roundoff residual into a unit direction after prior shearing.
// With `quirks`, a tangential velocity shorter than the smallest normal
// double takes the direction world +X, as ChVector3::Normalize gives
// SCMLoader::ComputeInternalForces, and any longer one is normalized.
pub(super) fn velocities(normal: Vec3, v: Vec3, quirks: bool) -> (f64, f64, Vec3) {
    if quirks {
        let speed = v.dot(normal);
        let tangent = normal * speed - v;
        let slip = tangent.norm();
        return if slip < f64::MIN_POSITIVE {
            (speed, slip, Vec3::X)
        } else {
            (speed, slip, tangent / slip)
        };
    }
    if normal == Vec3::Z {
        let slip = v.x.hypot(v.y);
        let tangent = if slip > 0. {
            Vec3::new(-v.x / slip, -v.y / slip, 0.)
        } else {
            Vec3::ZERO
        };
        return (v.z, slip, tangent);
    }
    let speed = v.dot(normal);
    let tangent = normal * speed - v;
    let slip = tangent.norm();
    if slip <= 8. * f64::EPSILON * speed.abs() {
        (speed, 0., Vec3::ZERO)
    } else {
        (speed, slip, tangent / slip)
    }
}
