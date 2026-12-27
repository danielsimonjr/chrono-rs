//! The marker types of `SphMarkerType.cuh`, the table of the marker groups that
//! `FsiDataManager::ConstructReferenceArray` builds (`SphDataManager.cu`), and the small functions
//! of `SphForce.cuh`, `SphCustomMath.cuh` and `SphFsiInterface.cu` that no other module needs.

use super::fea::{finite, normalized, valid_elements};
use crate::cxx_text::stream;
use crate::math::Vec3;
use std::cmp::Ordering;

/// `MarkerType`: what a marker of the solver is. The number is its code (`rhoPresMu.w`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MarkerType {
    SphHelper = -3,
    SphGhost = -2,
    SphParticle = -1,
    BceWall = 0,
    BceRigid = 1,
    BceFlex1d = 2,
    BceFlex2d = 3,
}

impl MarkerType {
    /// `GetMarkerType`: the type whose code is nearest, and the last type of its side beyond the
    /// codes. NaN is a helper, as compiled.
    pub fn of_code(code: f64) -> Self {
        [
            (2.5, Self::BceFlex2d),
            (1.5, Self::BceFlex1d),
            (0.5, Self::BceRigid),
            (-0.5, Self::BceWall),
            (-1.5, Self::SphParticle),
            (-2.5, Self::SphGhost),
        ]
        .into_iter()
        .find(|(limit, _)| code > *limit)
        .map_or(Self::SphHelper, |(_, t)| t)
    }

    /// `GetMarkerCode`.
    pub fn code(self) -> f64 {
        f64::from(self as i32)
    }
}

/// An entry of `referenceArray`: neighboring markers with one code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MarkerRun {
    /// The first marker, and the one after the last.
    pub start: usize,
    pub end: usize,
    /// The marker code as an integer.
    pub code: i32,
    /// -1 for the fluid with its helper and ghost particles, 0 for walls, 1 for solids.
    pub phase: i32,
}

/// `ConstructReferenceArray`: the runs of equal codes in marker order. None for a code that is
/// not finite or does not fit an `i32`.
pub fn reference_array(codes: &[f64]) -> Option<Vec<MarkerRun>> {
    let mut runs = Vec::new();
    let mut start = 0;
    for run in codes.chunk_by(|a, b| a == b) {
        let code = (run[0] + 0.1).floor();
        if !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&code) {
            return None;
        }
        let end = start + run.len();
        runs.push(MarkerRun {
            start,
            end,
            code: code as i32,
            phase: match code as i32 {
                -3..=-1 => -1,
                0 => 0,
                _ => 1,
            },
        });
        start = end;
    }
    Some(runs)
}

/// `referenceArray_FEA`: the runs of markers on 1-D and 2-D meshes.
pub fn mesh_runs(runs: &[MarkerRun]) -> impl Iterator<Item = &MarkerRun> {
    runs.iter().filter(|r| matches!(r.code, 2 | 3))
}

/// The numbers of markers of each type, in the order of [MarkerType].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MarkerCounts {
    pub helper: usize,
    pub ghost: usize,
    /// `numFluidMarkers`, with the helper and ghost particles.
    pub fluid: usize,
    pub wall: usize,
    pub rigid: usize,
    pub mesh_1d: usize,
    pub mesh_2d: usize,
}

impl MarkerCounts {
    /// The counts of `SetCounters`. None for a code that is no [MarkerType] (the C++ throws).
    pub fn of(runs: &[MarkerRun]) -> Option<Self> {
        let mut c = Self::default();
        for r in runs {
            let n = r.end.checked_sub(r.start)?;
            match r.code {
                -3 => c.helper += n,
                -2 => c.ghost += n,
                -1 => c.fluid += n,
                0 => c.wall += n,
                1 => c.rigid += n,
                2 => c.mesh_1d += n,
                3 => c.mesh_2d += n,
                _ => return None,
            }
        }
        c.fluid += c.helper + c.ghost;
        Some(c)
    }

    /// `numBceMarkers`.
    pub fn bce(&self) -> usize {
        self.wall + self.rigid + self.mesh_1d + self.mesh_2d
    }

    /// `numAllMarkers`.
    pub fn all(&self) -> usize {
        self.fluid + self.bce()
    }
}

/// `calculateDirectionsMesh2D`: the normalized sum of the unit normals `(P1 - P0) x (P2 - P1)`
/// (`calc_triangle_normal`) of the triangles at each node; zero for a node of no triangle, where
/// the C++ moves the directions of the later nodes one place up. The coupled shells use
/// [super::fea::node_directions_2d], which weights a normal with the area. None for a triangle
/// without area, a node whose normals cancel or an index out of range.
pub fn unit_node_directions_2d(nodes: &[Vec3], triangles: &[[usize; 3]]) -> Option<Vec<Vec3>> {
    if !valid_elements(nodes.len(), triangles) || !finite(nodes) {
        return None;
    }
    let mut sum = vec![None; nodes.len()];
    for t in triangles {
        let [a, b, c] = t.map(|i| nodes[i]);
        let normal = normalized((b - a).cross(c - b))?;
        for &i in t {
            *sum[i].get_or_insert(Vec3::ZERO) += normal;
        }
    }
    let direction = |s: Option<Vec3>| s.map_or(Some(Vec3::ZERO), normalized);
    sum.into_iter().map(direction).collect()
}

/// `printDirectionsMesh1D`: a rule, then the position (m) and the direction of each node, as the
/// C++ writes them to the console. None for different numbers of nodes and directions.
pub fn direction_text(positions: &[Vec3], directions: &[Vec3]) -> Option<String> {
    if positions.len() != directions.len() {
        return None;
    }
    let text = |v: Vec3| [v.x, v.y, v.z].map(stream).join(" ");
    let line = |(&p, &d): (&Vec3, &Vec3)| format!("{}   |   {}\n", text(p), text(d));
    let lines: String = positions.iter().zip(directions).map(line).collect();
    Some(format!("-------\n{lines}"))
}

/// `compare_Real4_x`, `_y`, `_z` and `_w`: whether component `k` of `a` is below that of `b`.
/// None beyond the last component.
pub fn component_below(k: usize, a: [f64; 4], b: [f64; 4]) -> Option<bool> {
    Some(a.get(k)?.partial_cmp(b.get(k)?) == Some(Ordering::Less))
}

/// `equal_invalid`: whether `index` is the number that marks an invalid particle.
pub fn is_invalid(invalid: u32, index: u32) -> bool {
    index == invalid
}

/// `saxpy_functor`: `x + a y`.
pub fn saxpy(a: f64, x: f64, y: f64) -> f64 {
    x + a * y
}

/// `square_functor`.
pub fn square(x: f64) -> f64 {
    x * x
}

/// `Real4_y`: the pressure (Pa) of a fluid particle from its `rhoPresMu`, zero for any other marker.
pub fn fluid_pressure(rho_pres_mu: [f64; 4]) -> f64 {
    if rho_pres_mu[3] == -1. {
        rho_pres_mu[1]
    } else {
        0.
    }
}

/// `Real4_z`: the viscosity (Pa s) of a fluid particle, zero for any other marker.
pub fn fluid_viscosity(rho_pres_mu: [f64; 4]) -> f64 {
    if rho_pres_mu[3] == -1. {
        rho_pres_mu[2]
    } else {
        0.
    }
}

/// `Real4_boundary`: whether the marker code is 1, a marker on a rigid body.
pub fn is_rigid(rho_pres_mu: [f64; 4]) -> bool {
    rho_pres_mu[3] == 1.
}

/// `clearRow` for a number and `clearRow3` for a vector: zero the entries `start..end` of a row
/// of a matrix and its right-hand side. A row without entries keeps the right-hand side, as
/// compiled. False, with both unchanged, for a range beyond the matrix.
pub fn clear_row<T: Default>(start: usize, end: usize, matrix: &mut [f64], rhs: &mut T) -> bool {
    let Some(row) = matrix.get_mut(start..end) else {
        return false;
    };
    if !row.is_empty() {
        row.fill(0.);
        *rhs = T::default();
    }
    true
}

/// `sgn`: 1 for a positive number and otherwise -1, also for zero.
pub fn sgn(a: f64) -> f64 {
    if a > 0. {
        1.
    } else {
        -1.
    }
}

/// `sgn` of each component.
pub fn sgn3(a: Vec3) -> Vec3 {
    Vec3::new(sgn(a.x), sgn(a.y), sgn(a.z))
}

/// `user_BC_U`: the velocity (m/s) of a wall marker at `position` (m) with `Apply_BC_U`, a lid at
/// 1.025 m that moves along X. The solver sets `Apply_BC_U` to false.
pub fn lid_velocity(position: Vec3) -> Vec3 {
    if position.z >= 1.025 && (-0.5..=0.5).contains(&position.x) {
        Vec3::X
    } else {
        Vec3::ZERO
    }
}
