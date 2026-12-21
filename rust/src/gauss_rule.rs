//! Natural coordinates and weights from Chrono FEA's ChGaussIntegrationRule.
//! For general integration, including lines and simplex area rules, see
//! [crate::quadrature]. Chrono's SetIntOnLine is an empty stub.

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    Triangle,
    Square,
    Cube,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GaussPoint {
    /// One-based point number in element order.
    pub number: usize,
    pub coordinates: Vec3,
    pub weight: f64,
}

/// Return the rule for a total point count, with the last coordinate varying
/// fastest. Square and cube rules have 1 to 4 points per axis on [-1, 1].
/// The sole FEA triangle rule is the origin with weight 4, matching Chrono.
pub fn points(domain: Domain, count: usize) -> Option<Vec<GaussPoint>> {
    use Domain::*;
    // Preserve the original decimal tables. General GaussLegendre rules
    // compute roots in descending order and differ by a few ulps.
    let axis: &[[f64; 2]] = match (domain, count) {
        (_, 1) => &[[0., 2.]],
        (Square, 4) | (Cube, 8) => &[[-0.577350269189626, 1.], [0.577350269189626, 1.]],
        (Square, 9) | (Cube, 27) => &[
            [-0.774596669241483, 0.555555555555555],
            [0., 0.888888888888888],
            [0.774596669241483, 0.555555555555555],
        ],
        (Square, 16) | (Cube, 64) => &[
            [-0.861136311594053, 0.347854845137454],
            [-0.339981043584856, 0.652145154862546],
            [0.339981043584856, 0.652145154862546],
            [0.861136311594053, 0.347854845137454],
        ],
        _ => return None,
    };
    let depth = if domain == Cube { axis } else { &[[0., 1.]] };
    let mut result = Vec::with_capacity(count);
    for &[x, wx] in axis {
        for &[y, wy] in axis {
            for &[z, wz] in depth {
                result.push(GaussPoint {
                    number: result.len() + 1,
                    coordinates: Vec3::new(x, y, z),
                    weight: wx * wy * wz,
                });
            }
        }
    }
    Some(result)
}
