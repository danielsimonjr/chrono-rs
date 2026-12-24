//! Voltage boundary conditions for the source-free Poisson problem in
//! `demo_FEA_electrostatics.cpp`.

use super::Field;
use crate::{diffusion, linear::LinearError, math::Vec3, mesh_io::MeshData};
use std::collections::BTreeMap;

#[derive(Clone, Debug)]
pub struct ElectrostaticSolution {
    /// Nodal potentials in volts.
    pub values: Vec<f64>,
    /// Nodal charge K V in coulombs, including residuals at free nodes.
    pub reactions: Vec<f64>,
    /// Total charge on each named electrode in coulombs.
    pub charges: BTreeMap<String, f64>,
    /// Stored field energy in joules.
    pub energy: f64,
    /// Electric field −∇V in V/m in element order. For ten-node tetrahedra
    /// this is a sample at the center of the reference tetrahedron.
    pub electric_field: Vec<Vec3>,
}

/// Solve for a homogeneous dielectric with absolute permittivity in F/m.
///
/// Each electrode gives a nonempty node set name and its potential in volts.
/// The sets must be disjoint and each connected component must have at least
/// one prescribed node. Remaining boundary faces are insulated. The tolerance
/// is relative to the free-node right-hand side after subtracting each
/// component's first electrode potential. Use [Field::solve] for additional source terms.
pub fn electrostatics(
    mesh: &MeshData,
    permittivity: f64,
    electrodes: &[(&str, f64)],
    tolerance: f64,
    max_iterations: usize,
) -> Result<ElectrostaticSolution, LinearError> {
    if electrodes.is_empty() || !(tolerance > 0. && tolerance < 1.) || max_iterations == 0 {
        return Err(LinearError::InvalidInput);
    }
    let mut fixed = vec![None; mesh.points.len()];
    for &(name, voltage) in electrodes {
        let nodes = mesh.sets.get(name).ok_or(LinearError::InvalidInput)?;
        if name.is_empty() || name.contains('\0') || nodes.is_empty() || !voltage.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        for &id in nodes {
            let value = fixed.get_mut(id).ok_or(LinearError::InvalidEntry)?;
            if value.replace(voltage).is_some() {
                return Err(LinearError::InvalidInput);
            }
        }
    }
    let field = Field::new(mesh, permittivity, 0.)?;
    // One reference per connected component. Subtracting a distant
    // electrode's potential can round away every local voltage difference.
    let mut references = vec![None; fixed.len()];
    let mut stack = Vec::new();
    for &(name, reference) in electrodes {
        for &start in &mesh.sets[name] {
            if references[start].is_some() {
                continue;
            }
            references[start] = Some(reference);
            stack.push(start);
            while let Some(i) = stack.pop() {
                if let Some(voltage) = &mut fixed[i] {
                    *voltage -= reference;
                }
                for &j in field.rows[i].keys() {
                    if references[j].is_none() {
                        references[j] = Some(reference);
                        stack.push(j);
                    }
                }
            }
        }
    }
    let mut solution = field.solve(
        &fixed,
        &vec![0.; fixed.len()],
        None,
        tolerance,
        max_iterations,
    )?;
    let cells = mesh.tetrahedra.len() + mesh.quadratic.len();
    let mut electric_field = Vec::with_capacity(cells);
    for i in 0..cells {
        electric_field.push(-diffusion::gradient(mesh, &solution.values, i, [0.25; 4])?);
    }
    for (value, reference) in solution.values.iter_mut().zip(references) {
        *value += reference.ok_or(LinearError::NotPositiveDefinite)?;
        if !value.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
    }
    let mut charges = BTreeMap::new();
    for &(name, voltage) in electrodes {
        let mut charge = 0.;
        for &id in &mesh.sets[name] {
            solution.values[id] = voltage; // Return prescribed values exactly.
            charge += solution.reactions[id];
        }
        if !charge.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        charges.insert(name.to_owned(), charge);
    }
    Ok(ElectrostaticSolution {
        values: solution.values,
        reactions: solution.reactions,
        energy: solution.energy,
        charges,
        electric_field,
    })
}
