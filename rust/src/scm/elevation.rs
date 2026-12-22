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

/// `SCMTerrain` queries below one world location, from the nearest node.
/// Lengths in metres, all values in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainQuery {
    /// `GetHeight`: world Z of the current node level at the query's
    /// terrain X and Y.
    pub height: f64,
    /// `GetNormal`: unit normal of the current levels around the node.
    pub normal: Vec3,
    /// `GetInitHeight`: as `height` for the undeformed level.
    pub initial_height: f64,
    /// `GetInitNormal`: as `normal` for the undeformed levels.
    pub initial_normal: Vec3,
    /// `GetPoint`: the surface point below the location.
    pub point: Vec3,
}

// Origin, node counts and spacing of SCMLoader::Initialize(sizeX, sizeY, delta).
fn centered_lattice(size_x: f64, size_y: f64, delta: f64) -> Option<(Vec3, usize, usize, f64)> {
    if ![size_x, size_y, delta]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
    {
        return None;
    }
    let half = |size: f64| (size / 2. / delta).ceil();
    let (nx, ny) = (half(size_x), half(size_y));
    if (2. * nx + 1.) * (2. * ny + 1.) > super::MAX_NODES as f64 {
        return None;
    }
    let spacing = size_x / (2. * nx);
    let origin = Vec3::new(-nx * spacing, -ny * spacing, 0.);
    Some((origin, 2 * nx as usize + 1, 2 * ny as usize + 1, spacing))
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
        let node = [(i % self.columns) as i64, (i / self.columns) as i64];
        self.lattice_normal(node, initial)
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

    /// Grid of `SCMLoader::Initialize(sizeX, sizeY, delta)`: 2 nx + 1 by
    /// 2 ny + 1 nodes centred on the reference frame, with nx = ceil(sizeX /
    /// 2 / delta), ny = ceil(sizeY / 2 / delta) and spacing sizeX / (2 nx)
    /// along both axes. Sizes and spacing in metres.
    pub fn centered(size_x: f64, size_y: f64, delta: f64, soil: Soil) -> Option<Self> {
        let (origin, columns, rows, spacing) = centered_lattice(size_x, size_y, delta)?;
        Self::new(origin, columns, rows, spacing, soil)
    }

    /// Grid of `SCMLoader::Initialize(heightmap_file, sizeX, sizeY, hMin,
    /// hMax, delta)`: the lattice of [Self::centered] with the image
    /// stretched over it as in [Self::from_height_map].
    pub fn centered_height_map(
        size_x: f64,
        size_y: f64,
        delta: f64,
        soil: Soil,
        map: HeightMap<'_>,
    ) -> Option<Self> {
        let (origin, columns, rows, spacing) = centered_lattice(size_x, size_y, delta)?;
        Self::from_height_map(origin, columns, rows, spacing, soil, map)
    }

    // SCMLoader level of a lattice index that may lie beyond the grid: the
    // node map misses there and GetInitHeight clamps the index to the edge.
    fn lattice_level(&self, [column, row]: [i64; 2], initial: bool) -> f64 {
        let last = |n: usize| n as i64 - 1;
        let c = column.clamp(0, last(self.columns)) as usize;
        let r = row.clamp(0, last(self.rows)) as usize;
        let i = r * self.columns + c;
        if initial || c as i64 != column || r as i64 != row {
            self.initial_level(i)
        } else {
            self.state.cells[i].level
        }
    }

    // SCMLoader::GetNormal and GetInitNormal of a lattice index. Outside the
    // finite patch a neighbour falls back to the clamped undeformed level,
    // even when the edge node itself is depressed. Flat grids keep +Z, as the
    // FLAT patch type does. Even finite levels can overflow the differences.
    fn lattice_normal(&self, [c, r]: [i64; 2], initial: bool) -> Option<Vec3> {
        if self.initial.is_none() {
            return Some(Vec3::Z);
        }
        let h = |dc: i64, dr: i64| self.lattice_level([c + dc, r + dr], initial);
        let n = Vec3::new(h(-1, 0) - h(1, 0), h(0, -1) - h(0, 1), 2. * self.spacing);
        if !n.is_finite() {
            return None;
        }
        let n = n.normalized();
        (n.z > 0.).then_some(n)
    }

    /// `SCMTerrain::GetHeight`, `GetNormal`, `GetInitHeight`,
    /// `GetInitNormal` and `GetPoint` below a world `location`, from the
    /// nearest node, halfway points rounded away from the frame origin as
    /// `std::round` does. Beyond the grid the
    /// compiled SCMLoader clamps the node to the edge for heights and for
    /// each neighbour of a normal; so does this query. The compiled
    /// `GetPoint` uses the world height from `GetHeight` as the
    /// terrain-frame Z, which leaves the surface whenever the reference frame
    /// is raised or tilted; [Grid::set_compiled_quirks] reproduces it,
    /// otherwise the point lies at the node level. None for a location that
    /// is not finite.
    pub fn terrain_query(&self, location: Vec3) -> Option<TerrainQuery> {
        let frame = self.placement();
        let local = frame.inverse_transform_point(location);
        // SCMLoader numbers nodes from the frame origin and rounds halfway
        // points away from it. A grid whose origin is no node of that lattice
        // takes the nearest node, ties to the higher index. Indices more than
        // one node beyond the edge clamp alike.
        let index = |p: f64, base: f64, n: usize| {
            let anchor = (base / self.spacing).round();
            let t = if anchor * self.spacing == base {
                (p / self.spacing).round() - anchor
            } else {
                ((p - base) / self.spacing).round()
            };
            t.is_finite().then(|| t.clamp(-2., n as f64 + 1.) as i64)
        };
        let node = [
            index(local.x, self.origin.x, self.columns)?,
            index(local.y, self.origin.y, self.rows)?,
        ];
        let at = |level: f64| frame.transform_point(Vec3 { z: level, ..local });
        let height = at(self.lattice_level(node, false)).z;
        let initial_height = at(self.lattice_level(node, true)).z;
        let level = if self.compiled_quirks {
            height
        } else {
            self.lattice_level(node, false)
        };
        let query = TerrainQuery {
            height,
            normal: frame.rotation.rotate(self.lattice_normal(node, false)?),
            initial_height,
            initial_normal: frame.rotation.rotate(self.lattice_normal(node, true)?),
            point: at(level),
        };
        (query.point.is_finite() && height.is_finite() && initial_height.is_finite())
            .then_some(query)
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
    let speed = v.dot(normal);
    let tangent = normal * speed - v;
    let slip = tangent.norm();
    if quirks && slip < f64::MIN_POSITIVE {
        return (speed, slip, Vec3::X);
    }
    // The projection on a vertical normal is exact, so each slip counts.
    let rounding = if quirks || normal == Vec3::Z {
        0.
    } else {
        8. * f64::EPSILON * speed.abs()
    };
    if slip <= rounding {
        (speed, 0., Vec3::ZERO)
    } else {
        (speed, slip, tangent / slip)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queries_beyond_the_edge_read_undeformed_levels() {
        let map = HeightMap {
            width: 2,
            height: 2,
            pixels: &[0, 255, 0, 255],
            min: 0.,
            max: 1.,
        };
        let mut g = Grid::centered_height_map(2., 2., 1., Soil::default(), map).unwrap();
        // Press the east edge node of the middle row by 0.25 m.
        g.state.cells[5].level -= 0.25;
        let at = |g: &Grid, x: f64| g.terrain_query(Vec3::new(x, 0., 9.)).unwrap();
        let edge = at(&g, 1.);
        assert_eq!((edge.height, edge.initial_height), (0.75, 1.));
        // One node beyond: the height clamps to the undeformed edge, while
        // the west neighbour of the normal is the pressed edge node.
        let beyond = at(&g, 2.);
        assert_eq!((beyond.height, beyond.initial_height), (1., 1.));
        assert_eq!(beyond.normal, Vec3::new(-0.25, 0., 2.).normalized());
        assert_eq!(beyond.initial_normal, Vec3::Z);
    }

    #[test]
    fn far_queries_ignore_pressed_edge_nodes() {
        let map = HeightMap {
            width: 2,
            height: 2,
            pixels: &[0, 255, 0, 255],
            min: 0.,
            max: 1.,
        };
        let mut g = Grid::centered_height_map(2., 2., 1., Soil::default(), map).unwrap();
        // Press the west and the east edge node of the middle row.
        g.state.cells[3].level -= 0.25;
        g.state.cells[5].level -= 0.25;
        // Two nodes or more beyond the edge both neighbours of the normal
        // clamp to the undeformed edge, on either side.
        for x in [-2., -50., -1e300, 2., 50., 1e300] {
            let q = g.terrain_query(Vec3::new(x, 0., 9.)).unwrap();
            let edge = if x < 0. { 0. } else { 1. };
            assert_eq!((q.height, q.initial_height), (edge, edge), "{x}");
            if x.abs() > 2. {
                assert_eq!((q.normal, q.initial_normal), (Vec3::Z, Vec3::Z), "{x}");
            }
        }
    }

    #[test]
    fn grids_off_the_frame_lattice_take_the_nearest_node() {
        // The origin lies 0.03 m off the 0.1 m lattice of the frame origin;
        // the level of each node is its column index.
        let levels = [0., 1., 2., 3., 0., 1., 2., 3.];
        let g = Grid::from_heights(
            Vec3::new(0.03, -0.01, 0.),
            4,
            2,
            0.1,
            Soil::default(),
            &levels,
        )
        .unwrap();
        for (x, column) in [
            (-1., 0.),
            (0.07, 0.),
            (0.09, 1.),
            (0.27, 2.),
            (0.29, 3.),
            (0.5, 3.),
        ] {
            let q = g.terrain_query(Vec3::new(x, 0.02, 9.)).unwrap();
            assert_eq!(q.height, column, "{x}");
        }
    }

    #[test]
    fn the_last_node_of_a_50_pixel_image_reads_its_last_pixel() {
        // SCMLoader computes ceil(1.0 / (1 / 49.0)) = 50 for the last node
        // and reads one pixel past the image; the integer intervals stop at 49.
        let mut pixels = [0u8; 100];
        pixels[49] = 255;
        pixels[99] = 255;
        let map = HeightMap {
            width: 50,
            height: 2,
            pixels: &pixels,
            min: 0.,
            max: 1.,
        };
        let g = Grid::centered_height_map(2., 2., 0.5, Soil::default(), map).unwrap();
        let [columns, rows] = [g.columns, g.rows];
        for row in 0..rows {
            assert_eq!(g.surface(columns - 1, row).unwrap().initial_level, 1.);
            assert_eq!(g.surface(columns - 2, row).unwrap().initial_level, 0.);
        }
    }
}
