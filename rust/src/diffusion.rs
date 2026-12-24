//! Scalar diffusion and electrostatics on four- and ten-node tetrahedra.
//! Uses the gradient form of ChElementTetraCorot_4_P with either consistent
//! or lumped capacity. Boundary conditions are imposed after assembly.

use crate::{
    linear::LinearError, math::Vec3, mesh_io::MeshData, quadratic, tetra::shape_gradients,
};
use std::collections::BTreeMap;

type Row = BTreeMap<usize, [f64; 2]>;

/// Spatial discretization of the time derivative in a scalar diffusion problem.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CapacityMode {
    /// Integrate the products of the shape functions.
    #[default]
    Consistent,
    /// Assign each linear tetrahedron's capacity equally to its four corners,
    /// as in `ChElementTetraCorot_4_P::ComputeKRMmatricesGlobal`.
    Lumped,
}

fn coordinates<const N: usize>(mesh: &MeshData, ids: [usize; N]) -> Result<[Vec3; N], LinearError> {
    for (i, &id) in ids.iter().enumerate() {
        if id >= mesh.points.len() || ids[..i].contains(&id) {
            return Err(LinearError::InvalidEntry);
        }
    }
    let x = ids.map(|id| mesh.points[id]);
    if x.iter().any(|v| !v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    Ok(x)
}

// Store the same accumulated pair in both matrix triangles, even for cells
// with different local vertex orderings. Keep zero entries for mesh adjacency.
fn scatter<const N: usize>(
    rows: &mut [Row],
    ids: [usize; N],
    local: &[[[f64; 2]; N]; N],
) -> Result<(), LinearError> {
    for (i, &a) in ids.iter().enumerate() {
        for (j, &b) in ids.iter().enumerate().skip(i) {
            let [k, c] = local[i][j];
            let [old_k, old_c] = rows[a].get(&b).copied().unwrap_or_default();
            let pair = [old_k + k, old_c + c];
            if !pair.iter().all(|v| v.is_finite()) {
                return Err(LinearError::NumericalBreakdown);
            }
            rows[a].insert(b, pair);
            if a != b {
                rows[b].insert(a, pair);
            }
        }
    }
    Ok(())
}

/// Assemble one sparse row per point. Each column stores `[K_ij, C_ij]`
/// with K the positive gradient form and C the consistent capacity.
/// Use conductivity and volumetric heat capacity for thermal problems,
/// or permittivity and zero capacity for electrostatics.
///
/// All points must participate in volume cells of a single order. Standalone
/// triangles do not contribute. Rows retain zero entries within each cell.
pub fn assemble(mesh: &MeshData, coefficient: f64, capacity: f64) -> Result<Vec<Row>, LinearError> {
    assemble_with_capacity_mode(mesh, coefficient, capacity, CapacityMode::Consistent)
}

/// Like [assemble], with explicit control over the capacity matrix.
/// Lumping requires a positive capacity and linear tetrahedra. Row sums of the quadratic
/// shape-function products can be negative at the corners.
pub fn assemble_with_capacity_mode(
    mesh: &MeshData,
    coefficient: f64,
    capacity: f64,
    mode: CapacityMode,
) -> Result<Vec<Row>, LinearError> {
    if !coefficient.is_finite()
        || coefficient <= 0.
        || !capacity.is_finite()
        || capacity < 0.
        || (mode == CapacityMode::Lumped && (capacity == 0. || !mesh.quadratic.is_empty()))
        || mesh.tetrahedra.is_empty() == mesh.quadratic.is_empty()
    {
        return Err(LinearError::InvalidInput);
    }
    let mut rows = vec![Row::new(); mesh.points.len()];
    for &ids in &mesh.tetrahedra {
        let x = coordinates(mesh, ids)?;
        let (volume, g) = shape_gradients(x).ok_or(LinearError::InvalidInput)?;
        let mut local = [[[0.; 2]; 4]; 4];
        // Integral of N_i N_j is V/10 on the diagonal and V/20 otherwise.
        for i in 0..4 {
            for j in i..4 {
                local[i][j] = [
                    coefficient * volume * g[i].dot(g[j]),
                    match mode {
                        CapacityMode::Consistent => {
                            capacity * volume / if i == j { 10. } else { 20. }
                        }
                        CapacityMode::Lumped if i == j => capacity * volume / 4.,
                        CapacityMode::Lumped => 0.,
                    },
                ];
            }
        }
        scatter(&mut rows, ids, &local)?;
    }
    for &ids in &mesh.quadratic {
        let x = coordinates(mesh, ids)?;
        let mut local = [[[0.; 2]; 10]; 10];
        for sample in quadratic::quadrature(&x)? {
            let k = coefficient * sample.weight;
            let c = capacity * sample.weight;
            for (i, row) in local.iter_mut().enumerate() {
                for (j, entry) in row.iter_mut().enumerate().skip(i) {
                    entry[0] += k * sample.gradient[i].dot(sample.gradient[j]);
                    entry[1] += c * sample.shape[i] * sample.shape[j];
                }
            }
        }
        scatter(&mut rows, ids, &local)?;
    }
    for (i, row) in rows.iter().enumerate() {
        let &[k, c] = row.get(&i).ok_or(LinearError::InvalidEntry)?;
        if k <= 0. || (capacity > 0. && c <= 0.) {
            return Err(LinearError::NumericalBreakdown);
        }
    }
    Ok(rows)
}

/// Evaluate the physical gradient of a nodal scalar field. The element ID
/// is zero-based. Barycentric coordinates correspond to the four corners
/// and must be nonnegative and sum to one, even for linear cells.
pub fn gradient(
    mesh: &MeshData,
    values: &[f64],
    element: usize,
    bary: [f64; 4],
) -> Result<Vec3, LinearError> {
    if values.len() != mesh.points.len()
        || mesh.tetrahedra.is_empty() == mesh.quadratic.is_empty()
        || bary.iter().any(|x| !(0.0..=1.0).contains(x))
        || (bary.iter().sum::<f64>() - 1.).abs() > 1e-12
    {
        return Err(LinearError::InvalidInput);
    }
    let sum = |ids: &[usize], g: &[Vec3]| {
        let mut result = Vec3::ZERO;
        // A common offset is immaterial. Subtract it before differentiation.
        for (&id, &d) in ids.iter().zip(g) {
            if !values[id].is_finite() {
                return Err(LinearError::InvalidInput);
            }
            result += d * (values[id] - values[ids[0]]);
        }
        if !result.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(result)
    };
    if mesh.quadratic.is_empty() {
        let &ids = mesh
            .tetrahedra
            .get(element)
            .ok_or(LinearError::InvalidEntry)?;
        let (_, g) = shape_gradients(coordinates(mesh, ids)?).ok_or(LinearError::InvalidInput)?;
        sum(&ids, &g)
    } else {
        let &ids = mesh
            .quadratic
            .get(element)
            .ok_or(LinearError::InvalidEntry)?;
        let sample = quadratic::evaluate(&coordinates(mesh, ids)?, bary)?;
        sum(&ids, &sample.gradient)
    }
}

/// Integrate a nodally interpolated source density over the mesh to obtain
/// consistent nodal loads for [crate::field::Field::solve]. For heating,
/// densities are in W/m³ and the returned entries are watts. Quadratic
/// corner contributions can be negative even for positive density.
pub fn volume_sources(mesh: &MeshData, density: &[f64]) -> Result<Vec<f64>, LinearError> {
    validate_field(mesh, density)?;
    let mut power = vec![0.; density.len()];
    for &ids in &mesh.tetrahedra {
        let (volume, _) =
            shape_gradients(coordinates(mesh, ids)?).ok_or(LinearError::InvalidInput)?;
        let sum = ids.into_iter().map(|i| density[i]).sum::<f64>();
        for i in ids {
            power[i] += volume * ((sum + density[i]) / 20.);
        }
    }
    for &ids in &mesh.quadratic {
        for s in quadratic::quadrature(&coordinates(mesh, ids)?)? {
            let source = ids
                .iter()
                .zip(s.shape)
                .map(|(&i, n)| density[i] * n)
                .sum::<f64>();
            for (i, shape) in ids.into_iter().zip(s.shape) {
                power[i] += s.weight * shape * source;
            }
        }
    }
    if !power.iter().all(|q| q.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok(power)
}

fn validate_field(mesh: &MeshData, values: &[f64]) -> Result<(), LinearError> {
    if mesh.tetrahedra.is_empty() == mesh.quadratic.is_empty()
        || values.len() != mesh.points.len()
        || !values.iter().all(|v| v.is_finite())
    {
        return Err(LinearError::InvalidInput);
    }
    Ok(())
}

/// Integrate the outward Fourier heat flow in watts on each exterior face,
/// using the temperature gradient of the adjacent tetrahedron. The order is
/// that of [MeshData::boundary] or [MeshData::quadratic_boundary]. Conductivity
/// is a positive scalar in W/(m K). This direct gradient estimate can differ from the
/// discrete boundary load. Use [crate::field::Solution::reactions] for the
/// discrete balance at prescribed nodes.
pub fn boundary_heat_flow(
    mesh: &MeshData,
    temperature: &[f64],
    conductivity: f64,
) -> Result<Vec<f64>, LinearError> {
    validate_field(mesh, temperature)?;
    if !conductivity.is_finite() || conductivity <= 0. {
        return Err(LinearError::InvalidInput);
    }
    // Boundary extraction checks cell and surface topology and orders the
    // exterior by sorted corner triples. Find the owner without relying on
    // local winding or coordinate proximity.
    let faces = if mesh.quadratic.is_empty() {
        mesh.boundary().map_err(|_| LinearError::InvalidEntry)?
    } else {
        mesh.quadratic_boundary()
            .map_err(|_| LinearError::InvalidEntry)?
            .into_iter()
            .map(|f| [f[0], f[1], f[2]])
            .collect()
    };
    let mut flow = vec![0.; faces.len()];
    let keys: Vec<_> = faces
        .iter()
        .map(|&f| {
            let mut key = f;
            key.sort_unstable();
            key
        })
        .collect();
    let cells = mesh
        .tetrahedra
        .iter()
        .copied()
        .chain(mesh.quadratic.iter().map(|q| [q[0], q[1], q[2], q[3]]));
    for (element, corners) in cells.enumerate() {
        for opposite in 0..4 {
            let mut key: [usize; 3] = std::array::from_fn(|j| corners[(opposite + j + 1) % 4]);
            key.sort_unstable();
            let Ok(face) = keys.binary_search(&key) else {
                continue;
            };
            let integral = if mesh.quadratic.is_empty() {
                let [a, b, c] = coordinates(mesh, faces[face])?;
                let area = (b - a).cross(c - a) * 0.5;
                gradient(mesh, temperature, element, [0.25; 4])?.dot(area)
            } else {
                let ids = mesh.quadratic[element];
                let p = coordinates(mesh, ids)?;
                let mut total = 0.;
                for s in quadratic::face_quadrature(&p, opposite)? {
                    let mut g = Vec3::ZERO;
                    for (i, d) in ids.into_iter().zip(s.gradient) {
                        g += d * (temperature[i] - temperature[ids[0]]);
                    }
                    total += g.dot(s.area);
                }
                total
            };
            flow[face] = -conductivity * integral;
            if !flow[face].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
    }
    Ok(flow)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit() -> MeshData {
        MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3]],
            ..MeshData::default()
        }
    }

    fn quadratic_cell() -> MeshData {
        let mut mesh = unit();
        mesh.tetrahedra.clear();
        for (a, b) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)] {
            mesh.points.push((mesh.points[a] + mesh.points[b]) * 0.5);
        }
        mesh.quadratic.push([0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        mesh
    }

    fn conservation(mesh: &MeshData, expected: f64) {
        let rows = assemble(mesh, 6., 120.).unwrap();
        let mut total = 0.;
        for (i, row) in rows.iter().enumerate() {
            let mut residual = 0.;
            for (&j, &pair) in row {
                assert_eq!(pair, rows[j][&i]);
                residual += pair[0];
                total += pair[1];
            }
            assert!(residual.abs() < 1e-11);
        }
        assert!((total - expected).abs() < 1e-10);
    }

    #[test]
    fn linear_formula_and_shared_face() {
        let mut mesh = unit();
        let rows = assemble(&mesh, 6., 120.).unwrap();
        assert_eq!(rows[0][&0], [3., 2.]);
        assert_eq!(rows[0][&1], [-1., 1.]);
        assert_eq!(rows[2][&3], [0., 1.]);
        mesh.points.push(-Vec3::Z);
        mesh.tetrahedra.push([2, 1, 0, 4]);
        let rows = assemble(&mesh, 6., 120.).unwrap();
        assert_eq!(rows[1][&0], [-2., 2.]);
        assert!(!rows[3].contains_key(&4));
        conservation(&mesh, 40.);
        let g = gradient(&mesh, &[11., 13., 14., 16., 6.], 1, [0.25; 4]).unwrap();
        assert_eq!(g, Vec3::new(2., 3., 5.));
    }

    #[test]
    fn quadratic_consistent_capacity_and_exact_energy() {
        let mesh = quadratic_cell();
        conservation(&mesh, 20.);
        let rows = assemble(&mesh, 1., 6.).unwrap();
        assert!((rows[0][&0][1] - 1. / 70.).abs() < 1e-12);
        assert!((rows[4][&4][1] - 8. / 105.).abs() < 1e-12);
        let f: Vec<_> = mesh.points.iter().map(|p| p.x * p.x).collect();
        let g = gradient(&mesh, &f, 0, [0.1, 0.4, 0.2, 0.3]).unwrap();
        assert!((g - Vec3::X * 0.8).norm() < 1e-12);
        let mut energy = 0.;
        for (i, row) in rows.iter().enumerate() {
            for (&j, pair) in row {
                energy += f[i] * pair[0] * f[j];
            }
        }
        // Integral of |grad(x²)|² = 4 x² on the unit simplex.
        assert!((energy - 1. / 15.).abs() < 1e-12);
    }

    #[test]
    fn curved_electrostatic_patch_has_exact_affine_gradient() {
        let mut mesh = quadratic_cell();
        mesh.points[4].y -= 0.04;
        let rows = assemble(&mesh, 0.1, 0.).unwrap();
        assert!(rows.iter().flat_map(|row| row.values()).all(|v| v[1] == 0.));
        let field = Vec3::new(1., 2., 3.);
        let potential: Vec<_> = mesh.points.iter().map(|p| 42. - p.dot(field)).collect();
        assert!((gradient(&mesh, &potential, 0, [0.25; 4]).unwrap() + field).norm() < 1e-11);
    }

    #[test]
    fn rejects_invalid_mesh_data_and_sampling() {
        let mut mesh = unit();
        assert!(assemble(&mesh, 0., 1.).is_err());
        assert!(assemble(&mesh, 1., -1.).is_err());
        assert!(gradient(&mesh, &[0.; 4], 0, [0.; 4]).is_err());
        assert!(gradient(&mesh, &[0.; 4], 1, [0.25; 4]).is_err());
        mesh.points.push(Vec3::ZERO);
        assert!(assemble(&mesh, 1., 1.).is_err());
        mesh.tetrahedra[0][2] = usize::MAX;
        assert!(gradient(&mesh, &[0.; 5], 0, [0.25; 4]).is_err());
        assert!(assemble(&mesh, 1., 1.).is_err());
    }
}
