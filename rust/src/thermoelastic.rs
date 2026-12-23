//! Transient, finite-strain thermal expansion on a shared four-node tetrahedral mesh.
//!
//! Follows ChFEModelThermoDeformation with isotropic heat conduction and
//! St Venant–Kirchhoff elasticity. Heat conduction is in the reference
//! configuration and independent of deformation. Backward Euler therefore
//! permits a thermal solve followed by the nonlinear mechanical solve.
//! Both fields use consistent mass. No damping or automatic gravity.

use crate::{
    diffusion,
    field::{
        stress::{Elastic, StressMaterial},
        Field,
    },
    linear::{CsrMatrix, LinearError},
    math::Vec3,
    mesh_io::MeshData,
    quadrature, tetra,
};
use std::collections::BTreeMap;

/// Homogeneous solid in SI units. Use the same temperature scale for the
/// reference, initial and prescribed values.
#[derive(Clone, Copy, Debug)]
pub struct Material {
    pub density: f64,
    pub young: f64,
    pub poisson: f64,
    /// Isotropic linear expansion coefficient, per kelvin.
    pub expansion: f64,
    pub reference_temperature: f64,
    /// Thermal conductivity in W/(m K).
    pub conductivity: f64,
    /// Specific heat in J/(kg K).
    pub specific_heat: f64,
}

/// Fields in mesh node order, with displacement relative to mesh.points.
#[derive(Clone, Debug, PartialEq)]
pub struct State {
    pub temperature: Vec<f64>,
    pub displacement: Vec<Vec3>,
    pub velocity: Vec<Vec3>,
}

/// End-of-step conditions, one entry per node. A clamp holds the
/// incoming displacement. Prescribed temperatures can change each step.
#[derive(Clone, Copy, Debug)]
pub struct Loads<'a> {
    pub fixed: &'a [bool],
    pub prescribed: &'a [Option<f64>],
    /// Applied nodal heat in watts, positive inward.
    pub heat: &'a [f64],
    pub forces: &'a [Vec3],
}

#[derive(Clone, Debug)]
pub struct Step {
    pub state: State,
    /// Applied clamp forces in N and residuals at free nodes.
    pub reactions: Vec<Vec3>,
    /// Heat supplied at prescribed nodes in W and residuals at free nodes.
    pub heat_reactions: Vec<f64>,
    /// Heat flux in reference axes, per tetrahedron.
    pub flux: Vec<Vec3>,
    /// Mean second Piola–Kirchhoff stress per tetrahedron, in Chrono tensor
    /// order `[xx, yy, zz, yz, xz, xy]`, using physical shear components.
    pub stress: Vec<[f64; 6]>,
    pub iterations: usize,
}

// Geometry and thermal stretch are constant during the displacement solve.
struct Cell {
    nodes: [usize; 4],
    volume: f64,
    gradients: [Vec3; 4],
    inverse_stretch: [f64; 4],
}

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

fn transform(columns: [Vec3; 3], v: Vec3) -> Vec3 {
    columns[0] * v.x + columns[1] * v.y + columns[2] * v.z
}

fn deformation(gradients: [Vec3; 4], displacement: [Vec3; 4]) -> Result<[Vec3; 3], LinearError> {
    let du = tetra::vector_gradient(gradients, displacement);
    let f = std::array::from_fn(|i| AXES[i] + du[i]);
    let det = f[0].dot(f[1].cross(f[2]));
    if !det.is_finite() || det <= 0. {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok(f)
}

struct System {
    // Only free velocity components have rows. Keep residuals at every node.
    rows: Vec<BTreeMap<usize, f64>>,
    residual: Vec<Vec3>,
    stress: Vec<[f64; 6]>,
}

impl Cell {
    // F_m = F / stretch. Integrate PK2 stress S, F_m S and the material
    // tangent B(F_m)' C B(F_m) at four material points. For linear tetrahedra
    // only stretch varies with quadrature location. Chrono's tangent omits
    // geometric stiffness and thermal cross blocks.
    fn assemble(
        &self,
        model: &Mechanics,
        state: &State,
        system: &mut System,
    ) -> Result<(), LinearError> {
        let f = deformation(self.gradients, self.nodes.map(|i| state.displacement[i]))?;
        let mut stress = [0.; 6];
        let mut scaled = [0.; 6];
        let mut mean_square = 0.;
        for r in self.inverse_stretch {
            if !r.is_finite() || r <= 0. {
                return Err(LinearError::NumericalBreakdown);
            }
            let columns = f.map(|v| v * r);
            let c = std::array::from_fn(|i| std::array::from_fn(|j| columns[i].dot(columns[j])));
            let point = model
                .material
                .elastic_stress(&c)
                .map_err(|_| LinearError::NumericalBreakdown)?;
            for (i, s) in point.into_iter().enumerate() {
                stress[i] += 0.25 * s;
                scaled[i] += 0.25 * r * s;
            }
            mean_square += 0.25 * r * r;
        }
        if stress.iter().any(|s| !s.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        system.stress.push(stress);
        let [xx, yy, zz, yz, xz, xy] = scaled;
        let s = [
            Vec3::new(xx, xy, xz),
            Vec3::new(xy, yy, yz),
            Vec3::new(xz, yz, zz),
        ];
        let fg = self.gradients.map(|g| transform(f, g));
        let k = self.volume * model.dt * model.dt * mean_square;
        if !k.is_finite() || k <= 0. {
            return Err(LinearError::NumericalBreakdown);
        }
        let fft = AXES.map(|d| f[0] * f[0].dot(d) + f[1] * f[1].dot(d) + f[2] * f[2].dot(d));
        for (i, &a) in self.nodes.iter().enumerate() {
            let internal = transform(f, transform(s, self.gradients[i])) * self.volume;
            system.residual[a] += internal;
            for (j, &b) in self.nodes.iter().enumerate() {
                let mass = self.volume * model.density * if i == j { 0.1 } else { 0.05 };
                if !mass.is_finite() || mass <= 0. {
                    return Err(LinearError::NumericalBreakdown);
                }
                system.residual[a] +=
                    (state.velocity[b] - model.previous.velocity[b]) * (mass / model.dt);
                let (Some(row), Some(col)) = (model.offset[a], model.offset[b]) else {
                    continue;
                };
                // Mirror the upper triangular part of the matrix so that
                // cancellation in small off-diagonal terms preserves symmetry.
                if row > col {
                    continue;
                }
                let shear = model.mu * self.gradients[i].dot(self.gradients[j]);
                // Apply the 3x3 block of the material tangent to each unit axis.
                for (q, d) in AXES.into_iter().enumerate() {
                    let column = fg[i] * (model.lambda * fg[j].dot(d))
                        + fg[j] * (model.mu * fg[i].dot(d))
                        + fft[q] * shear;
                    for (p, value) in [column.x, column.y, column.z].into_iter().enumerate() {
                        let (r, c) = (row + p, col + q);
                        if r > c {
                            continue;
                        }
                        let entry = system.rows[r].entry(c).or_default();
                        *entry += k * value + if p == q { mass } else { 0. };
                        let pair = *entry;
                        if !pair.is_finite() {
                            return Err(LinearError::NumericalBreakdown);
                        }
                        if r != c {
                            system.rows[c].insert(r, pair);
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

struct Mechanics<'a> {
    previous: &'a State,
    offset: Vec<Option<usize>>,
    density: f64,
    // ChMaterial3DStressStVenant, with λ and μ for the tangent.
    material: StressMaterial,
    lambda: f64,
    mu: f64,
    dt: f64,
}

impl Material {
    /// Advance both fields without modifying the incoming state. Solve the
    /// mechanical balance to an absolute maximum-component force tolerance
    /// (N), allowing at most max_iterations velocity corrections. Thermal and
    /// mechanical linear solves use a relative residual tolerance of 1e-12.
    /// Returns an error on inverted cells, nonpositive thermal stretch,
    /// invalid data or nonconvergence.
    pub fn step(
        self,
        mesh: &MeshData,
        previous: &State,
        loads: Loads<'_>,
        dt: f64,
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<Step, LinearError> {
        let n = mesh.points.len();
        if !mesh.quadratic.is_empty()
            || [
                previous.temperature.len(),
                previous.displacement.len(),
                previous.velocity.len(),
                loads.fixed.len(),
                loads.forces.len(),
                loads.prescribed.len(),
                loads.heat.len(),
            ]
            .iter()
            .any(|&m| m != n)
            || ![
                self.density,
                self.young,
                self.conductivity,
                self.specific_heat,
                dt,
                tolerance,
            ]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
            || self.poisson <= -1.
            || self.poisson >= 0.5
            || max_iterations == 0
            || ![self.poisson, self.expansion, self.reference_temperature]
                .into_iter()
                .all(f64::is_finite)
            || previous
                .displacement
                .iter()
                .chain(&previous.velocity)
                .chain(loads.forces)
                .any(|v| !v.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let capacity = self.specific_heat * self.density;
        if !capacity.is_normal() {
            return Err(LinearError::InvalidInput);
        }
        let field = Field::new(mesh, self.conductivity, capacity)?;
        let heat = field.solve(
            loads.prescribed,
            loads.heat,
            Some((&previous.temperature, dt)),
            1e-12,
            5000,
        )?;
        let stretch = |t: f64| 1. + self.expansion * (t - self.reference_temperature);
        if previous.temperature.iter().chain(&heat.values).any(|&t| {
            let s = stretch(t);
            !s.is_finite() || s <= 0.
        }) {
            return Err(LinearError::InvalidInput);
        }
        let mut cells = Vec::with_capacity(mesh.tetrahedra.len());
        let mut flux = Vec::with_capacity(mesh.tetrahedra.len());
        let rule = quadrature::tetrahedron_rule(2).unwrap();
        for (i, &nodes) in mesh.tetrahedra.iter().enumerate() {
            let (volume, gradients) = tetra::shape_gradients(nodes.map(|j| mesh.points[j]))
                .ok_or(LinearError::InvalidInput)?;
            deformation(gradients, nodes.map(|j| previous.displacement[j]))?;
            let [a, b, c, d] = nodes.map(|j| heat.values[j]);
            let inverse_stretch = std::array::from_fn(|p| {
                let [u, v, w, _] = rule[p];
                // Interpolate differences to keep uniform temperatures
                // exactly at equilibrium even with a stiff solid.
                1. / stretch(d + u * (a - d) + v * (b - d) + w * (c - d))
            });
            cells.push(Cell {
                nodes,
                volume,
                gradients,
                inverse_stretch,
            });
            flux.push(-self.conductivity * diffusion::gradient(mesh, &heat.values, i, [0.25; 4])?);
        }
        if flux.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        let mut size = 0;
        let offset = loads
            .fixed
            .iter()
            .map(|&fixed| {
                if fixed {
                    None
                } else {
                    size += 3;
                    Some(size - 3)
                }
            })
            .collect();
        let elastic = Elastic::new(self.young, self.poisson, self.density)
            .map_err(|_| LinearError::InvalidInput)?;
        let model = Mechanics {
            previous,
            offset,
            density: self.density,
            material: StressMaterial::StVenant(elastic),
            lambda: elastic.lame_first(),
            mu: elastic.shear_modulus(),
            dt,
        };
        let mut state = State {
            temperature: heat.values,
            displacement: previous.displacement.clone(),
            velocity: previous.velocity.clone(),
        };
        for (i, &fixed) in loads.fixed.iter().enumerate() {
            if fixed {
                state.velocity[i] = Vec3::ZERO;
            }
        }
        for iterations in 0..=max_iterations {
            for (i, u) in state.displacement.iter_mut().enumerate() {
                *u = previous.displacement[i] + state.velocity[i] * dt;
            }
            let mut system = System {
                rows: vec![BTreeMap::new(); size],
                residual: loads.forces.iter().map(|&f| -f).collect(),
                stress: Vec::with_capacity(cells.len()),
            };
            for cell in &cells {
                cell.assemble(&model, &state, &mut system)?;
            }
            if system
                .residual
                .iter()
                .chain(&state.displacement)
                .any(|v| !v.is_finite())
            {
                return Err(LinearError::NumericalBreakdown);
            }
            let mut rhs = Vec::with_capacity(size);
            for (&r, &fixed) in system.residual.iter().zip(loads.fixed) {
                if !fixed {
                    rhs.extend([r.x, r.y, r.z]);
                }
            }
            if rhs.iter().all(|v| v.abs() <= tolerance) {
                return Ok(Step {
                    state,
                    reactions: system.residual,
                    heat_reactions: heat.reactions,
                    flux,
                    stress: system.stress,
                    iterations,
                });
            }
            if iterations == max_iterations {
                break;
            }
            let matrix = CsrMatrix::from_sorted_rows(system.rows)?;
            let delta = matrix.solve(&rhs, 1e-12, 5000)?;
            for (v, &offset) in state.velocity.iter_mut().zip(&model.offset) {
                if let Some(k) = offset {
                    *v -= Vec3::new(delta[k], delta[k + 1], delta[k + 2]) * dt;
                }
            }
        }
        Err(LinearError::NoConvergence)
    }
}
