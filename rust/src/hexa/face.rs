//! Pressure on a hexahedron face, following `ChHexahedronFace` with
//! `ChLoaderPressure`. A face has four corner nodes and bilinear shape
//! functions over natural coordinates in [-1, 1]².

use super::Error;
use crate::{math::Vec3, quadrature::GaussLegendre};

/// Element node numbers of the four corners of each face, in the order of
/// `ChHexahedronFace::GetNode`. The first three corners define the normal.
pub const FACE_NODES: [[usize; 4]; 6] = [
    [0, 3, 2, 1],
    [0, 1, 5, 4],
    [1, 2, 6, 5],
    [2, 3, 7, 6],
    [3, 0, 4, 7],
    [4, 5, 6, 7],
];

/// Determinant of the map from the natural square to the face. The default is
/// [`Jacobian::Exact`].
///
/// `ChHexahedronFace::ComputeNF` returns the face area as the determinant of a
/// rectangle, but the natural square [-1, 1]² has the determinant area / 4.
/// The load of `ChLoaderPressure` therefore sums to four times the pressure
/// times the area in Chrono. This port makes the correct area the default and
/// keeps the Chrono value as [`Jacobian::Chrono`] for replays.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Jacobian {
    /// The determinant `|dX/du x dX/dv|` of the bilinear map at each point.
    /// A pressure load sums to the pressure times the area.
    #[default]
    Exact,
    /// The expression of `ChHexahedronFace::ComputeNF`,
    /// `0.25 |(p0-p1)-(p2-p3)| |(p1-p2)-(p3-p0)|`. It is constant over the
    /// face and equals the face area for a rectangle, so it is four times the
    /// true determinant. A pressure load then sums to four times the pressure
    /// times the area. The Chrono comment says the value is "ok only for
    /// rectangular face".
    Chrono,
}

/// Bilinear shape functions of the four corners.
pub fn shape_functions(u: f64, v: f64) -> [f64; 4] {
    [
        0.25 * (1. - u) * (1. - v),
        0.25 * (1. + u) * (1. - v),
        0.25 * (1. + u) * (1. + v),
        0.25 * (1. - u) * (1. + v),
    ]
}

/// Unit normal `(p1 - p0) x (p2 - p0)` of `ComputeNormal`.
pub fn normal(corners: &[Vec3; 4]) -> Vec3 {
    (corners[1] - corners[0])
        .cross(corners[2] - corners[0])
        .normalized()
}

/// Face Jacobian determinant at natural coordinates `(u, v)`.
pub fn jacobian_determinant(corners: &[Vec3; 4], u: f64, v: f64, kind: Jacobian) -> f64 {
    let [p0, p1, p2, p3] = *corners;
    match kind {
        Jacobian::Chrono => 0.25 * ((p0 - p1) - (p2 - p3)).norm() * ((p1 - p2) - (p3 - p0)).norm(),
        Jacobian::Exact => {
            let du = (p0 * -(1. - v) + p1 * (1. - v) + p2 * (1. + v) - p3 * (1. + v)) * 0.25;
            let dv = (p0 * -(1. - u) - p1 * (1. + u) + p2 * (1. + u) + p3 * (1. - u)) * 0.25;
            du.cross(dv).norm()
        }
    }
}

/// `Q = sum N_i F detJ w_u w_v` with `F = -pressure * normal`, integrated with
/// `points` Gauss-Legendre points per axis. A positive pressure pushes the
/// face against its normal. Unlike a node-based quad, the normal is constant.
pub fn pressure_forces(
    corners: [Vec3; 4],
    pressure: f64,
    points: usize,
    kind: Jacobian,
) -> Result<[Vec3; 4], Error> {
    if !pressure.is_finite() || !corners.iter().all(|c| c.is_finite()) {
        return Err(Error::InvalidInput);
    }
    let rule = GaussLegendre::new(points).ok_or(Error::InvalidRule)?;
    let force = normal(&corners) * -pressure;
    let mut total = [Vec3::ZERO; 4];
    for &[u, wu] in rule.points() {
        for &[v, wv] in rule.points() {
            let n = shape_functions(u, v);
            let weight = jacobian_determinant(&corners, u, v, kind) * wu * wv;
            for (t, shape) in total.iter_mut().zip(n) {
                *t += force * shape * weight;
            }
        }
    }
    if total.iter().all(|t| t.is_finite()) {
        Ok(total)
    } else {
        Err(Error::NumericalFailure)
    }
}
