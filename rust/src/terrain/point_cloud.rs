//! The point-cloud patch of `RigidTerrain::AddPatch(material, position,
//! point_cloud, length, width, unrefined_resolution, heightmap_resolution,
//! max_refinements, refine_angle_limit, smoothing_factor, max_edge_length,
//! sweep_sphere_radius)` in `src/chrono_vehicle/terrain/RigidTerrain.cpp`:
//! the cloud is averaged on a fine height grid, a coarse grid of
//! alternating triangles is refined by longest-edge bisection
//! ([TriangleMesh::refine_edges]) where neighbouring face normals differ
//! by more than the angle limit, refined vertices take bilinear heights
//! from the grid, and Taubin smoothing finishes the mesh. Lengths are
//! metres in the patch frame, angles degrees.
use super::{valid_friction, valid_size, PatchType, Terrain};
use crate::math::{Frame, Vec3};
use crate::surface::{ConnectedAsset, TriangleMesh};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// Refinement and smoothing settings with the C++ defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointCloudOptions {
    /// `max_refinements`: refinement passes, negative values count as 0.
    pub max_refinements: i32,
    /// `refine_angle_limit` in degrees between neighbouring face normals.
    pub refine_angle_limit: f64,
    /// `smoothing_factor`: Taubin smoothing degree in [0, 1]; 0 skips it.
    pub smoothing_factor: f64,
    /// `max_edge_length` of the longest-edge bisection in m.
    pub max_edge_length: f64,
    /// `sweep_sphere_radius` of the collision mesh in m.
    pub sweep_sphere_radius: f64,
    /// The C++ test that should skip nearly flat or nearly vertical faces
    /// reads `dot < sin 4° && dot > cos 4°`, which no face meets, so the
    /// compiled patch never skips one. The winged-edge map of C++ is not
    /// cleared between passes and keeps the triangle indices of earlier
    /// passes. False (the default) applies the documented skip `dot < sin 4°
    /// || dot > cos 4°` with the edges of the current mesh; true keeps the
    /// compiled behaviour of both.
    pub compiled_quirks: bool,
}

impl Default for PointCloudOptions {
    fn default() -> Self {
        Self {
            max_refinements: 5,
            refine_angle_limit: 30.0,
            smoothing_factor: 0.25,
            max_edge_length: 1.0,
            sweep_sphere_radius: 0.001,
            compiled_quirks: false,
        }
    }
}

/// Most cloud points of one patch.
pub const MAX_POINTS: usize = 1 << 19;
/// Largest `heightmap_resolution`: four grids of 1024² cells, 28 MiB.
pub const MAX_GRID: usize = 1024;
/// Largest refinement pass count.
pub const MAX_REFINEMENTS: i32 = 64;

/// Fine height grid averaged from the cloud (`height_map[i][j]`, i along X).
struct Grid {
    res: usize,
    cell: [f64; 2],
    half: [f64; 2],
    h: Vec<f64>,
}

impl Grid {
    fn build(cloud: &[Vec3], length: f64, width: f64, res: usize) -> Option<Self> {
        let n = res * res;
        let mut sum = Vec::new();
        let mut count = Vec::new();
        let mut hi = Vec::new();
        let mut lo = Vec::new();
        for v in [&mut sum, &mut hi, &mut lo] {
            v.try_reserve_exact(n).ok()?;
        }
        count.try_reserve_exact(n).ok()?;
        sum.resize(n, 0.0);
        count.resize(n, 0u32);
        hi.resize(n, f64::MIN);
        lo.resize(n, f64::MAX);
        let (cl, cw) = (length / res as f64, width / res as f64);
        let influence = cl.max(cw);
        for p in cloud {
            // `static_cast<int>` truncates toward zero.
            let ox = ((p.x + length / 2.) / cl) as i64;
            let oy = ((p.y + width / 2.) / cw) as i64;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let (nx, ny) = (ox + dx, oy + dy);
                    if nx < 0 || ny < 0 || nx >= res as i64 || ny >= res as i64 {
                        continue;
                    }
                    let cx = (nx as f64 + 0.5) * cl - length / 2.;
                    let cy = (ny as f64 + 0.5) * cw - width / 2.;
                    let d2 = (cx - p.x) * (cx - p.x) + (cy - p.y) * (cy - p.y);
                    if d2 < influence * influence {
                        let k = nx as usize * res + ny as usize;
                        sum[k] += p.z;
                        count[k] += 1;
                        hi[k] = hi[k].max(p.z);
                        lo[k] = lo[k].min(p.z);
                    }
                }
            }
        }
        for k in 0..n {
            if count[k] > 0 {
                sum[k] /= f64::from(count[k]);
                sum[k] = sum[k].clamp(lo[k], hi[k]);
            }
        }
        Some(Self {
            res,
            cell: [cl, cw],
            half: [length / 2., width / 2.],
            h: sum,
        })
    }

    fn at(&self, i: usize, j: usize) -> f64 {
        self.h[i * self.res + j]
    }

    /// Bilinear height of the refinement loop.
    fn bilinear(&self, x: f64, y: f64) -> f64 {
        let last = self.res as i64 - 1;
        let tx = (x + self.half[0]) / self.cell[0];
        let ty = (y + self.half[1]) / self.cell[1];
        let cx = (tx as i64).clamp(0, last);
        let cy = (ty as i64).clamp(0, last);
        let fx = tx - cx as f64;
        let fy = ty - cy as f64;
        let nx = (cx + 1).min(last) as usize;
        let ny = (cy + 1).min(last) as usize;
        let (cx, cy) = (cx as usize, cy as usize);
        self.at(cx, cy) * (1. - fx) * (1. - fy)
            + self.at(nx, cy) * fx * (1. - fy)
            + self.at(cx, ny) * (1. - fx) * fy
            + self.at(nx, ny) * fx * fy
    }
}

/// The patch-local mesh of a point-cloud patch, or `None` for invalid
/// input or a refinement that exceeds the collision-mesh limits.
pub(super) fn build_mesh(
    cloud: &[Vec3],
    length: f64,
    width: f64,
    unrefined_resolution: usize,
    heightmap_resolution: usize,
    options: &PointCloudOptions,
) -> Option<TriangleMesh> {
    let res = heightmap_resolution;
    let coarse = res.min(unrefined_resolution);
    let n_side = coarse + 1;
    let limit = crate::geometry::CollisionMesh::MAX_ELEMENTS;
    if cloud.is_empty()
        || cloud.len() > MAX_POINTS
        || cloud.iter().any(|p| !p.is_finite())
        || !valid_size(length, width)
        || !(1..=MAX_GRID).contains(&res)
        || coarse == 0
        || n_side * n_side > limit
        || 2 * coarse * coarse > limit
        || options.max_refinements > MAX_REFINEMENTS
        || !options.refine_angle_limit.is_finite()
        || !options.smoothing_factor.is_finite()
        || !(options.max_edge_length.is_finite() && options.max_edge_length > 0.)
    {
        return None;
    }
    let grid = Grid::build(cloud, length, width, res)?;
    // Coarse vertices take the cell value directly.
    let (ccl, ccw) = (length / coarse as f64, width / coarse as f64);
    let mut vertices = Vec::with_capacity(n_side * n_side);
    for i in 0..n_side {
        for j in 0..n_side {
            let x = i as f64 * ccl - length / 2.;
            let y = j as f64 * ccw - width / 2.;
            let cx = (((x + length / 2.) / (length / res as f64)) as i64).clamp(0, res as i64 - 1);
            let cy = (((y + width / 2.) / (width / res as f64)) as i64).clamp(0, res as i64 - 1);
            vertices.push(Vec3::new(x, y, grid.at(cx as usize, cy as usize)));
        }
    }
    let mut faces = Vec::with_capacity(2 * coarse * coarse);
    for i in 0..coarse {
        for j in 0..coarse {
            let v0 = i * n_side + j;
            let (v1, v2) = (v0 + 1, v0 + n_side);
            let v3 = v2 + 1;
            if (i + j) % 2 == 0 {
                faces.extend([[v0, v2, v1], [v1, v2, v3]]);
            } else {
                faces.extend([[v0, v2, v3], [v0, v3, v1]]);
            }
        }
    }
    let mut mesh = TriangleMesh::new(vertices, faces).ok()?;
    let (sin4, cos4) = (4f64.to_radians().sin(), 4f64.to_radians().cos());
    let mut marked: Vec<usize> = Vec::new();
    // `winged_edges` lives across the passes in C++ and `std::map::insert`
    // keeps the entries of earlier passes, whose triangle indices are stale.
    let mut wings: BTreeMap<[usize; 2], (usize, Option<usize>)> = BTreeMap::new();
    for _ in 0..options.max_refinements.max(0) {
        let conn = mesh.connectivity(true);
        if !options.compiled_quirks {
            wings.clear();
        }
        for w in &conn.wings {
            wings.entry(w.vertices).or_insert((w.first, w.second));
        }
        let v = mesh.vertices();
        let normal = |f: [usize; 3]| (v[f[1]] - v[f[0]]).cross(v[f[2]] - v[f[0]]).normalized();
        let faces = mesh.faces().len();
        let interior = |t: usize| conn.neighbors[t].iter().all(Option::is_some);
        let mut refine = false;
        for &(t1, second) in wings.values() {
            let Some(t2) = second else {
                continue;
            };
            if t1 >= faces || t2 >= faces || !interior(t1) || !interior(t2) {
                continue;
            }
            let (n1, n2) = (normal(mesh.faces()[t1]), normal(mesh.faces()[t2]));
            let (d1, d2) = (n1.z.abs(), n2.z.abs());
            let skip = |d: f64| {
                if options.compiled_quirks {
                    d < sin4 && d > cos4
                } else {
                    d < sin4 || d > cos4
                }
            };
            if skip(d1) || skip(d2) {
                continue;
            }
            let angle = n1.dot(n2).acos().to_degrees();
            if angle > options.refine_angle_limit {
                marked.extend([t1, t2]);
                refine = true;
            }
        }
        if refine {
            let budget = (limit - mesh.faces().len()) / 2;
            let refined = mesh.refine_edges(&marked, options.max_edge_length, budget.min(65536))?;
            if refined.mesh.vertices().len() > limit {
                return None;
            }
            marked = refined.marked;
            mesh = refined.mesh;
            let heights: Vec<Vec3> = mesh
                .vertices()
                .iter()
                .map(|p| Vec3::new(p.x, p.y, grid.bilinear(p.x, p.y)))
                .collect();
            mesh.replace_vertices(heights).ok()?;
        }
    }
    if options.smoothing_factor != 0. {
        mesh = taubin(mesh, length, width, options.smoothing_factor)?;
    }
    Some(mesh)
}

/// Ten Taubin passes with `lambda = 0.63 s` and `mu = -0.6300001 s`;
/// vertices within 1e-6 m of the patch boundary keep their X and Y. The
/// neighbour sums run in ascending vertex order (an unordered set in C++).
fn taubin(mesh: TriangleMesh, length: f64, width: f64, s: f64) -> Option<TriangleMesh> {
    let (lambda, mu) = (0.63 * s, -0.6300001 * s);
    let edge = 1e-6;
    let mut v = mesh.vertices().to_vec();
    let mut adj = vec![BTreeSet::new(); v.len()];
    for f in mesh.faces() {
        for i in 0..3 {
            for j in 0..3 {
                if i != j {
                    adj[f[i]].insert(f[j]);
                }
            }
        }
    }
    let on_edge = |p: Vec3| {
        p.x <= -length / 2. + edge
            || p.x >= length / 2. - edge
            || p.y <= -width / 2. + edge
            || p.y >= width / 2. - edge
    };
    let mut tmp = vec![Vec3::ZERO; v.len()];
    for _ in 0..10 {
        for i in 0..v.len() {
            let mut lap = Vec3::ZERO;
            for &k in &adj[i] {
                lap += v[k] - v[i];
            }
            tmp[i] = v[i] + lap * lambda / adj[i].len() as f64;
            if on_edge(v[i]) {
                tmp[i].x = v[i].x;
                tmp[i].y = v[i].y;
            }
        }
        for i in 0..v.len() {
            let mut lap = Vec3::ZERO;
            for &k in &adj[i] {
                lap += tmp[k] - tmp[i];
            }
            let boundary = on_edge(v[i]);
            v[i] = tmp[i] + lap * mu / adj[i].len() as f64;
            if boundary {
                v[i].x = tmp[i].x;
                v[i].y = tmp[i].y;
            }
        }
    }
    let mut mesh = mesh;
    mesh.replace_vertices(v).ok()?;
    Some(mesh)
}

impl Terrain {
    /// `RigidTerrain::AddPatch(material, position, point_cloud, length,
    /// width, unrefined_resolution, heightmap_resolution, ...)`: a
    /// [PatchType::Mesh] patch from a cloud of `(x, y, height)` points in
    /// the patch frame, the grid spanning `[-length/2, length/2] ×
    /// [-width/2, width/2]`. The ray radius is half the diagonal of
    /// `(length, width, highest - lowest point)`. Returns the patch index;
    /// a cloud with no point, more than 2^19 points, a resolution
    /// of 0, a fine grid above 1024 cells a side or a mesh above the collision
    /// limits is rejected with the terrain unchanged.
    #[allow(clippy::too_many_arguments)]
    pub fn add_point_cloud_patch(
        &mut self,
        frame: Frame,
        cloud: &[Vec3],
        length: f64,
        width: f64,
        unrefined_resolution: usize,
        heightmap_resolution: usize,
        options: &PointCloudOptions,
        friction: f64,
    ) -> Option<usize> {
        if !valid_friction(friction)
            || !(options.sweep_sphere_radius.is_finite() && options.sweep_sphere_radius >= 0.)
        {
            return None;
        }
        let mesh = build_mesh(
            cloud,
            length,
            width,
            unrefined_resolution,
            heightmap_resolution,
            options,
        )?;
        let (lo, hi) = cloud
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p.z), hi.max(p.z))
            });
        let radius = Vec3::new(length, width, hi - lo).norm() / 2.;
        let frame = super::rigid::normalized(frame)?;
        let id = self.push_mesh(
            frame,
            mesh.clone(),
            radius,
            options.sweep_sphere_radius,
            friction,
            PatchType::Mesh,
        )?;
        self.patches[id].asset = Some(Arc::new(ConnectedAsset::new(mesh)));
        Some(id)
    }
}
