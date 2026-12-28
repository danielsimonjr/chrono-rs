//! Scalar Poisson and backward Euler diffusion on tetrahedral meshes.
//! The same assembled operators can be reused with different sources,
//! boundary data and time steps.

use crate::{
    diffusion,
    linear::{CsrMatrix, LinearError},
    mesh_io::MeshData,
};
use std::collections::BTreeMap;

pub use crate::diffusion::CapacityMode;
pub mod builder;
pub mod conduction;
pub mod deformation;
pub mod drawer;
mod electrodes;
pub mod face;
pub mod fe_model;
pub mod frame_link;
pub mod frame_system;
pub mod generic_model;
pub mod glyph_model;
pub mod heat;
pub mod model;
pub mod node_field;
pub mod scalar_link;
pub mod stress;
pub mod thermal_model;
pub mod visual;
pub use electrodes::{electrostatics, ElectrostaticSolution};

#[derive(Clone, Debug)]
pub struct Field {
    // Sorted sparse rows with coincident stiffness and capacity entries.
    rows: Vec<BTreeMap<usize, [f64; 2]>>,
    has_capacity: bool,
}

#[derive(Clone, Debug)]
pub struct Solution {
    pub values: Vec<f64>,
    /// Kx + C(x - previous)/dt - sources, including free-node residuals.
    pub reactions: Vec<f64>,
    /// Diffusion energy xᵀ K x / 2, excluding source and storage terms.
    pub energy: f64,
}

impl Field {
    /// Homogeneous material with positive diffusion coefficient and
    /// nonnegative volumetric capacity. Sources below are nodal totals.
    pub fn new(mesh: &MeshData, coefficient: f64, capacity: f64) -> Result<Self, LinearError> {
        Self::with_capacity_mode(mesh, coefficient, capacity, CapacityMode::Consistent)
    }

    /// Select either consistent storage or Chrono's diagonal linear-tetrahedron
    /// capacity. For thermal fields, supply conductivity in W/(m K) and
    /// volumetric heat capacity (density times specific heat) in J/(m³ K).
    pub fn with_capacity_mode(
        mesh: &MeshData,
        coefficient: f64,
        capacity: f64,
        mode: CapacityMode,
    ) -> Result<Self, LinearError> {
        let rows = diffusion::assemble_with_capacity_mode(mesh, coefficient, capacity, mode)?;
        Ok(Self {
            rows,
            has_capacity: capacity > 0.0,
        })
    }

    /// Integrated heat content 1ᵀ C T in joules relative to zero temperature,
    /// including prescribed nodes. Supply temperature differences instead to
    /// measure heat gained from a reference state. [Solution::energy] is the
    /// separate conductivity quadratic form.
    pub fn thermal_energy(&self, temperature: &[f64]) -> Result<f64, LinearError> {
        if !self.has_capacity
            || temperature.len() != self.rows.len()
            || temperature.iter().any(|t| !t.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        // Symmetry lets us use the row sums as nodal integration weights.
        let heat = self
            .rows
            .iter()
            .zip(temperature)
            .map(|(row, t)| t * row.values().map(|entry| entry[1]).sum::<f64>())
            .sum::<f64>();
        heat.is_finite()
            .then_some(heat)
            .ok_or(LinearError::NumericalBreakdown)
    }

    // A component without a Dirichlet value has a constant null mode,
    // even when its source is exactly zero and CG would exit immediately.
    fn anchored(&self, prescribed: &[Option<f64>]) -> bool {
        let mut seen: Vec<_> = prescribed.iter().map(Option::is_some).collect();
        let mut stack: Vec<_> = (0..seen.len()).filter(|&i| seen[i]).collect();
        while let Some(i) = stack.pop() {
            for &j in self.rows[i].keys() {
                if !seen[j] {
                    seen[j] = true;
                    stack.push(j);
                }
            }
        }
        !seen.contains(&false)
    }

    /// Solve Kx = sources, or take a backward Euler step when given
    /// (previous values, dt). Each prescribed entry is the new value at
    /// that node. With no storage, each connected component needs at least
    /// one prescribed value. Other boundaries have zero flux by default.
    pub fn solve(
        &self,
        prescribed: &[Option<f64>],
        sources: &[f64],
        transient: Option<(&[f64], f64)>,
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<Solution, LinearError> {
        let n = self.rows.len();
        if prescribed.len() != n
            || sources.len() != n
            || !sources.iter().all(|x| x.is_finite())
            || !prescribed.iter().flatten().all(|x| x.is_finite())
            || !tolerance.is_finite()
            || tolerance <= 0.0
            || max_iterations == 0
        {
            return Err(LinearError::InvalidInput);
        }
        if let Some((previous, dt)) = transient {
            if previous.len() != n
                || !previous.iter().all(|x| x.is_finite())
                || !dt.is_finite()
                || dt <= 0.0
            {
                return Err(LinearError::InvalidInput);
            }
        }
        let storage = transient.filter(|_| self.has_capacity);
        if storage.is_none() && !self.anchored(prescribed) {
            return Err(LinearError::NotPositiveDefinite);
        }

        // Solve for increments relative to the previous state. This avoids
        // subtracting large, nearly equal storage terms for short time steps.
        let mut values = Vec::with_capacity(n);
        let mut free = Vec::with_capacity(n);
        let mut size = 0;
        for (i, &fixed) in prescribed.iter().enumerate() {
            if let Some(value) = fixed {
                values.push(value);
                free.push(None);
            } else {
                values.push(storage.map_or(0.0, |(old, _)| old[i]));
                free.push(Some(size));
                size += 1;
            }
        }
        let mut matrix = Vec::with_capacity(size);
        let mut rhs = Vec::with_capacity(size);
        for (i, row) in self.rows.iter().enumerate() {
            if free[i].is_none() {
                continue;
            }
            let mut reduced = BTreeMap::new();
            let mut load = sources[i];
            for (&j, &[k, c]) in row {
                // K annihilates constants. Differences keep a uniform field
                // at exact equilibrium even with a large absolute offset.
                load -= k * (values[j] - values[i]);
                let rate = if let Some((old, dt)) = storage {
                    let rate = c / dt;
                    load -= rate * (values[j] - old[j]);
                    rate
                } else {
                    0.0
                };
                if let Some(column) = free[j] {
                    reduced.insert(column, k + rate);
                }
            }
            rhs.push(load);
            matrix.push(reduced);
        }
        let delta = CsrMatrix::from_sorted_rows(matrix)?.solve(&rhs, tolerance, max_iterations)?;
        for (value, index) in values.iter_mut().zip(free) {
            if let Some(j) = index {
                *value += delta[j];
            }
        }
        let mut energy = 0.0;
        let mut reactions = Vec::with_capacity(n);
        for (i, row) in self.rows.iter().enumerate() {
            let mut residual = -sources[i];
            for (&j, &[k, c]) in row {
                let difference = values[j] - values[i];
                residual += k * difference;
                if let Some((old, dt)) = storage {
                    residual += (c / dt) * (values[j] - old[j]);
                }
                // For symmetric K with zero row sums, xᵀKx is the sum
                // of -K_ij (x_i-x_j)² over unordered node pairs.
                if j > i {
                    energy -= 0.5 * k * difference * difference;
                }
            }
            reactions.push(residual);
        }
        if !energy.is_finite() || !reactions.iter().chain(&values).all(|x| x.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(Solution {
            values,
            reactions,
            energy,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    fn mesh() -> MeshData {
        MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3]],
            ..Default::default()
        }
    }

    fn close(actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len());
        for (a, b) in actual.iter().zip(expected) {
            assert!((a - b).abs() < 1e-10, "{a} vs {b}");
        }
    }

    #[test]
    fn steady_poisson_recovers_affine_solution_reactions_and_energy() {
        // Unit tetrahedron, coefficient 6, volume 1/6, so each free
        // corner has unit conductance to the origin.
        let field = Field::new(&mesh(), 6.0, 0.0).unwrap();
        let fixed = [Some(5.0), None, None, None];
        let result = field
            .solve(&fixed, &[4., 1., 2., 3.], None, 1e-12, 10)
            .unwrap();
        close(&result.values, &[5., 6., 7., 8.]);
        close(&result.reactions, &[-10., 0., 0., 0.]);
        close(&[result.energy], &[7.]);
    }

    #[test]
    fn unanchored_transient_conserves_uniform_heating() {
        let field = Field::new(&mesh(), 6.0, 24.0).unwrap();
        let old = [100.; 4];
        let result = field
            .solve(&[None; 4], &[4.; 4], Some((&old, 0.5)), 1e-12, 20)
            .unwrap();
        close(&result.values, &[102.; 4]);
        close(&result.reactions, &[0.; 4]);
        close(&[result.energy], &[0.]);
        let result = field
            .solve(
                &[Some(103.); 4],
                &[0.; 4],
                Some((&result.values, 0.25)),
                1e-12,
                20,
            )
            .unwrap();
        close(&result.reactions, &[4.; 4]);
    }

    #[test]
    fn changing_boundary_accounts_for_storage_and_diffusion() {
        let field = Field::new(&mesh(), 6.0, 24.0).unwrap();
        let old = [0.; 4];
        let new = field
            .solve(
                &[Some(1.), None, None, None],
                &[0.; 4],
                Some((&old, 1.)),
                1e-12,
                20,
            )
            .unwrap();
        close(&new.reactions[1..], &[0.; 3]);
        // Each capacity row sums to one. All added heat comes from node 0.
        close(&[new.reactions[0]], &[new.values.iter().sum()]);
        assert!(new.values[1] > 0.0 && new.values[1] < 1.0);
    }

    #[test]
    fn detects_unanchored_components_even_with_zero_load() {
        let mut grid = mesh();
        grid.points
            .extend(mesh().points.into_iter().map(|p| p + Vec3::X * 2.0));
        grid.tetrahedra.push([4, 5, 6, 7]);
        let field = Field::new(&grid, 1.0, 0.0).unwrap();
        let mut prescribed = [None; 8];
        prescribed[0] = Some(2.0);
        assert_eq!(
            field
                .solve(&prescribed, &[0.; 8], None, 1e-10, 10)
                .unwrap_err(),
            LinearError::NotPositiveDefinite
        );
        prescribed[4] = Some(3.0);
        let result = field.solve(&prescribed, &[0.; 8], None, 1e-10, 10).unwrap();
        close(&result.values, &[2., 2., 2., 2., 3., 3., 3., 3.]);
    }

    #[test]
    fn quadratic_tetrahedron_recovers_linear_field_from_surface_flux() {
        let mut grid = mesh();
        grid.tetrahedra.clear();
        for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)] {
            grid.points.push((grid.points[i] + grid.points[j]) * 0.5);
        }
        grid.quadratic.push([0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        // For u = x the flux is constant. Integrating over each face
        // distributes its load equally among the three midside nodes.
        let field = Field::new(&grid, 6.0, 0.0).unwrap();
        let mut fixed = [None; 10];
        fixed[0] = Some(0.0);
        let flux = [0., 0., 0., 0., 0., 1., -1., -1., 1., 0.];
        let solution = field.solve(&fixed, &flux, None, 1e-12, 100).unwrap();
        close(
            &solution.values,
            &grid.points.iter().map(|p| p.x).collect::<Vec<_>>(),
        );
        close(&solution.reactions, &[0.; 10]);
        close(&[solution.energy], &[0.5]);
    }

    #[test]
    fn rejects_bad_materials_and_invalid_vectors() {
        assert!(Field::new(&mesh(), 1., -1.).is_err());
        assert!(Field::new(&mesh(), 0., 0.).is_err());
        let field = Field::new(&mesh(), 1., 1.).unwrap();
        let solve = |previous: &[f64], dt| {
            field.solve(&[None; 4], &[0.; 4], Some((previous, dt)), 1e-10, 10)
        };
        assert!(solve(&[0.; 3], 1.).is_err());
        assert!(solve(&[f64::NAN; 4], 1.).is_err());
        assert!(solve(&[0.; 4], 0.).is_err());
        assert!(field
            .solve(&[Some(1.); 4], &[0.; 3], None, 1e-10, 10)
            .is_err());
        assert!(field.solve(&[Some(1.); 4], &[0.; 4], None, 0., 10).is_err());
    }
}
