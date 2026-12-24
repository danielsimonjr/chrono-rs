//! Natural coordinates and weights from Chrono FEA's ChGaussIntegrationRule.
//! For general integration, including lines and simplex area rules, see
//! [crate::quadrature]. Chrono's SetIntOnLine is an empty stub: the line
//! domain gives an empty rule.

use crate::{
    math::Vec3,
    matrix::{DenseMatrix, StorageOrder},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// `SetIntOnLine`: an empty rule for every count, as the C++ body is
    /// empty.
    Line,
    Triangle,
    Square,
    Cube,
}

/// `ChGaussPoint`: a numbered point with natural coordinates, a weight, an
/// optional absolute position, and the strain, stress and B matrix storage of
/// the C++ class (zero Voigt tensors and a 1 x 1 zero matrix at creation).
#[derive(Clone, Debug, PartialEq)]
pub struct GaussPoint {
    /// One-based point number in element order.
    pub number: usize,
    /// Natural (local) coordinates.
    pub coordinates: Vec3,
    pub weight: f64,
    /// `Strain`: Voigt strain [xx, yy, zz, xy, yz, xz].
    pub strain: [f64; 6],
    /// `Stress`: Voigt stress [xx, yy, zz, xy, yz, xz].
    pub stress: [f64; 6],
    /// `MatrB`: the matrix of partial derivatives, 1 x 1 zero at creation.
    pub matrix_b: DenseMatrix,
    absolute: Option<Vec3>,
}

impl GaussPoint {
    /// `ChGaussPoint(number, coord, weight)`. `None` for non-finite
    /// coordinates or weight.
    pub fn new(number: usize, coordinates: Vec3, weight: f64) -> Option<Self> {
        let finite = [coordinates.x, coordinates.y, coordinates.z, weight]
            .iter()
            .all(|x| x.is_finite());
        finite.then(|| Self {
            number,
            coordinates,
            weight,
            strain: [0.; 6],
            stress: [0.; 6],
            matrix_b: DenseMatrix::new(1, 1, vec![0.], StorageOrder::RowMajor)
                .expect("a 1 x 1 zero matrix is valid"),
            absolute: None,
        })
    }

    /// `GetNumber`.
    pub fn number(&self) -> usize {
        self.number
    }

    /// `GetLocalCoordinates`.
    pub fn local_coordinates(&self) -> Vec3 {
        self.coordinates
    }

    /// `SetLocalCoordinates`. `None`, unchanged, for non-finite input.
    pub fn set_local_coordinates(&mut self, c: Vec3) -> Option<()> {
        [c.x, c.y, c.z]
            .iter()
            .all(|x| x.is_finite())
            .then(|| self.coordinates = c)
    }

    /// `GetCoordinates`: the absolute coordinates, or the local ones until
    /// [GaussPoint::set_absolute_coordinates] stores a position.
    pub fn absolute_coordinates(&self) -> Vec3 {
        self.absolute.unwrap_or(self.coordinates)
    }

    /// `SetCoordinates`: store the absolute coordinates. `None`, unchanged,
    /// for non-finite input.
    pub fn set_absolute_coordinates(&mut self, c: Vec3) -> Option<()> {
        [c.x, c.y, c.z]
            .iter()
            .all(|x| x.is_finite())
            .then(|| self.absolute = Some(c))
    }

    /// `GetWeight`.
    pub fn weight(&self) -> f64 {
        self.weight
    }

    /// `SetWeight`. `None`, unchanged, for a non-finite weight.
    pub fn set_weight(&mut self, w: f64) -> Option<()> {
        w.is_finite().then(|| self.weight = w)
    }
}

/// Return the rule for a total point count, with the last coordinate varying
/// fastest. Square and cube rules have 1 to 4 points per axis on [-1, 1].
/// The sole FEA triangle rule is the origin with weight 4, matching Chrono.
pub fn points(domain: Domain, count: usize) -> Option<Vec<GaussPoint>> {
    use Domain::*;
    if domain == Line {
        return Some(Vec::new());
    }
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
                let number = result.len() + 1;
                result.extend(GaussPoint::new(number, Vec3::new(x, y, z), wx * wy * wz));
            }
        }
    }
    Some(result)
}
