//! Small-displacement frequency response of homogeneous tetrahedral meshes.
use super::MeshData;
use crate::{
    linear::{ComplexLu, LinearError},
    math::Vec3,
};

mod assembly;

/// Isotropic elastic material, frequency and Rayleigh damping for one solve.
#[derive(Clone, Copy, Debug)]
pub struct HarmonicOptions {
    /// Young's modulus in Pa.
    pub young: f64,
    /// Poisson's ratio, strictly between -1 and 0.5.
    pub poisson: f64,
    /// Mass per unit volume in kg/m³.
    pub density: f64,
    /// Driving frequency in Hz. Zero gives static equilibrium.
    pub frequency: f64,
    /// Mass-proportional damping coefficient in inverse seconds.
    pub alpha: f64,
    /// Stiffness-proportional damping coefficient in seconds.
    pub beta: f64,
    /// Limit on unique assembled coordinates and on real LU entries including fill.
    pub max_entries: usize,
}

/// An immutable snapshot of the supports and factored dynamic stiffness.
#[derive(Debug)]
pub struct HarmonicFactor {
    factor: ComplexLu,
    nodes: usize,
    free: Vec<usize>,
}

impl MeshData {
    /// Assemble and factor a four- or ten-node mesh with consistent mass.
    /// Each true flag clamps all three translations of that point.
    /// Supports must eliminate rigid motion for a static solve.
    pub fn factor_harmonic(
        &self,
        fixed: &[bool],
        options: HarmonicOptions,
    ) -> Result<HarmonicFactor, LinearError> {
        let nodes = self.points.len();
        if fixed.len() != nodes
            || !fixed.contains(&true)
            || !fixed.contains(&false)
            || self.points.iter().any(|p| !p.is_finite())
            || !options.young.is_finite()
            || options.young <= 0.
            || !options.density.is_finite()
            || options.density <= 0.
            || !(options.poisson > -1. && options.poisson < 0.5)
            || [options.frequency, options.alpha, options.beta]
                .iter()
                .any(|&x| !x.is_finite() || x < 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let mut free: Vec<_> = (0..nodes).filter(|&i| !fixed[i]).collect();
        // Even a permutation matrix needs one real pivot per real equation.
        if free.len() > options.max_entries / 6 {
            return Err(LinearError::StorageLimit);
        }
        // For long solids, visit nearby cross sections together to limit LU fill.
        // Only the internal numbering changes. Packing and expansion use the
        // same permutation, including for conjugate-transpose solves.
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        let coordinates = |i: usize| {
            let p = self.points[i];
            [p.x, p.y, p.z]
        };
        for &id in &free {
            for (axis, x) in coordinates(id).into_iter().enumerate() {
                low[axis] = low[axis].min(x);
                high[axis] = high[axis].max(x);
            }
        }
        let span = |axis: usize| high[axis] - low[axis];
        let axis = (0..3).max_by(|&a, &b| span(a).total_cmp(&span(b))).unwrap();
        free.sort_by(|&a, &b| coordinates(a)[axis].total_cmp(&coordinates(b)[axis]));
        let factor = assembly::assemble_ordered(self, &free, &options)?;
        Ok(HarmonicFactor {
            factor,
            nodes,
            free,
        })
    }
}

impl HarmonicFactor {
    /// Number of real nonzeros retained by the LU factorization.
    pub fn stored_entries(&self) -> usize {
        self.factor.stored_entries()
    }

    /// Solve for complex displacement given real and imaginary forces in N.
    /// Both inputs and outputs include every point in original mesh order.
    /// Forces on supports are ignored and clamped displacements are zero.
    pub fn solve(
        &self,
        real: &[Vec3],
        imaginary: &[Vec3],
    ) -> Result<(Vec<Vec3>, Vec<Vec3>), LinearError> {
        self.apply(real, imaginary, false)
    }

    /// Solve the conjugate-transpose system with the same nodal conventions as [Self::solve].
    pub fn solve_adjoint(
        &self,
        real: &[Vec3],
        imaginary: &[Vec3],
    ) -> Result<(Vec<Vec3>, Vec<Vec3>), LinearError> {
        self.apply(real, imaginary, true)
    }

    fn apply(
        &self,
        real: &[Vec3],
        imaginary: &[Vec3],
        adjoint: bool,
    ) -> Result<(Vec<Vec3>, Vec<Vec3>), LinearError> {
        if real.len() != self.nodes
            || imaginary.len() != self.nodes
            || real.iter().chain(imaginary).any(|f| !f.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let pack = |v: &[Vec3]| {
            self.free
                .iter()
                .flat_map(|&i| [v[i].x, v[i].y, v[i].z])
                .collect::<Vec<_>>()
        };
        let (r, i) = (pack(real), pack(imaginary));
        let (x, y) = if adjoint {
            self.factor.solve_adjoint(&r, &i)?
        } else {
            self.factor.solve(&r, &i)?
        };
        let expand = |v: Vec<f64>| {
            let mut result = vec![Vec3::ZERO; self.nodes];
            for (&id, xyz) in self.free.iter().zip(v.as_chunks::<3>().0) {
                result[id] = Vec3::new(xyz[0], xyz[1], xyz[2]);
            }
            result
        };
        Ok((expand(x), expand(y)))
    }
}
