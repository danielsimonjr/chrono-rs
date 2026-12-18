//! Assemble sparse displacement matrices from dense, element-local kernels.
use super::HarmonicOptions;
use crate::{
    harmonic,
    linear::{ComplexLu, LinearError},
    math::Vec3,
    mesh_io::MeshData,
    solid_modes, tetra10,
};
use std::collections::{btree_map::Entry, BTreeMap};

// Both operators share the coordinate budget. The mesh itself never needs
// dense global storage, even for a large number of fixed nodes.
type Entries = BTreeMap<(usize, usize), [f64; 2]>;

fn scatter<const N: usize>(
    mesh: &MeshData,
    nodes: [usize; N],
    offsets: &[Option<usize>],
    entries: &mut Entries,
    limit: usize,
    local: impl FnOnce(&[Vec3; N]) -> Result<(Vec<f64>, Vec<f64>), LinearError>,
) -> Result<(), LinearError> {
    for (i, &id) in nodes.iter().enumerate() {
        if id >= mesh.points.len() || nodes[..i].contains(&id) {
            return Err(LinearError::InvalidEntry);
        }
    }
    let (k, m) = local(&nodes.map(|id| mesh.points[id]))?;
    let dof = nodes.map(|id| offsets[id]);
    let width = 3 * N;
    for (i, &row) in dof.iter().enumerate() {
        let Some(row) = row else { continue };
        for (j, &column) in dof.iter().enumerate() {
            let Some(column) = column else { continue };
            for axis in 0..3 {
                for component in 0..3 {
                    let index = (3 * i + axis) * width + 3 * j + component;
                    let (stiffness, mass) = (k[index], m[index]);
                    if stiffness == 0. && mass == 0. {
                        continue;
                    }
                    let full = entries.len() == limit;
                    let pair = match entries.entry((row + axis, column + component)) {
                        Entry::Occupied(e) => e.into_mut(),
                        Entry::Vacant(_) if full => return Err(LinearError::StorageLimit),
                        Entry::Vacant(e) => e.insert([0.; 2]),
                    };
                    pair[0] += stiffness;
                    pair[1] += mass;
                    if !pair[0].is_finite() || !pair[1].is_finite() {
                        return Err(LinearError::NumericalBreakdown);
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
fn assemble(
    mesh: &MeshData,
    fixed: &[bool],
    options: &HarmonicOptions,
) -> Result<ComplexLu, LinearError> {
    let free: Vec<_> = (0..fixed.len()).filter(|&i| !fixed[i]).collect();
    assemble_ordered(mesh, &free, options)
}

pub(super) fn assemble_ordered(
    mesh: &MeshData,
    free: &[usize],
    options: &HarmonicOptions,
) -> Result<ComplexLu, LinearError> {
    if mesh.tetrahedra.is_empty() == mesh.quadratic.is_empty() {
        return Err(LinearError::InvalidInput);
    }
    let size = free.len() * 3;
    let mut offsets = vec![None; mesh.points.len()];
    for (i, &node) in free.iter().enumerate() {
        offsets[node] = Some(3 * i);
    }
    let mut entries = Entries::new();
    let limit = options.max_entries;
    for &nodes in &mesh.tetrahedra {
        scatter(mesh, nodes, &offsets, &mut entries, limit, |points| {
            let element = solid_modes::Element {
                nodes: std::array::from_fn(|i| i),
                young: options.young,
                poisson: options.poisson,
                density: options.density,
            };
            solid_modes::assemble(points, &[false; 4], &[element])
        })?;
    }
    for &nodes in &mesh.quadratic {
        scatter(mesh, nodes, &offsets, &mut entries, limit, |points| {
            let element = tetra10::Element {
                nodes: std::array::from_fn(|i| i),
                young: options.young,
                poisson: options.poisson,
                density: options.density,
            };
            tetra10::assemble(points, &[false; 10], &[element])
        })?;
    }
    let mut stiffness = Vec::new();
    let mut mass = Vec::new();
    let mut positive_diagonals = 0;
    for ((i, j), [k, m]) in entries {
        if k != 0. {
            stiffness.push((i, j, k));
        }
        if m != 0. {
            mass.push((i, j, m));
        }
        if i == j && m > 0. {
            positive_diagonals += 1;
        }
    }
    if positive_diagonals != size {
        return Err(LinearError::NotPositiveDefinite);
    }
    harmonic::factor_sparse(
        size,
        &stiffness,
        &mass,
        options.frequency,
        options.alpha,
        options.beta,
        limit,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const OPTIONS: HarmonicOptions = HarmonicOptions {
        young: 300.,
        poisson: 0.25,
        density: 4.,
        frequency: 1.2,
        alpha: 0.05,
        beta: 0.002,
        max_entries: 10000,
    };

    fn compare(mesh: &MeshData, fixed: &[bool], (k, m): (Vec<f64>, Vec<f64>)) {
        let lu = assemble(mesh, fixed, &OPTIONS).unwrap();
        let load: Vec<f64> = (0..lu.size()).map(|i| i as f64 - 0.5).collect();
        let solution = harmonic::solve(
            &k,
            &m,
            &load,
            OPTIONS.frequency,
            OPTIONS.alpha,
            OPTIONS.beta,
        )
        .unwrap();
        let (real, imaginary) = lu.solve(&load, &vec![0.; load.len()]).unwrap();
        for (x, reference) in real
            .into_iter()
            .chain(imaginary)
            .zip(solution.real.into_iter().chain(solution.imaginary))
        {
            assert!((x - reference).abs() < 1e-10 * (1. + reference.abs()));
        }
    }

    #[test]
    fn linear_shared_face_matches_dense_assembly_in_point_order() {
        let mesh = MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3], [0, 2, 1, 4]],
            ..MeshData::default()
        };
        let fixed = [true, false, true, true, false];
        let elements: Vec<_> = mesh
            .tetrahedra
            .iter()
            .map(|&nodes| solid_modes::Element {
                nodes,
                young: OPTIONS.young,
                poisson: OPTIONS.poisson,
                density: OPTIONS.density,
            })
            .collect();
        compare(
            &mesh,
            &fixed,
            solid_modes::assemble(&mesh.points, &fixed, &elements).unwrap(),
        );
    }

    #[test]
    fn quadratic_midpoints_match_dense_solution() {
        let [o, x, y, z] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        let mesh = MeshData {
            points: vec![
                o,
                x,
                y,
                z,
                x * 0.5,
                (x + y) * 0.5,
                y * 0.5,
                z * 0.5,
                (x + z) * 0.5,
                (y + z) * 0.5,
            ],
            quadratic: vec![std::array::from_fn(|i| i)],
            ..MeshData::default()
        };
        let fixed = [
            true, true, true, false, true, true, true, false, false, false,
        ];
        let element = tetra10::Element {
            nodes: mesh.quadratic[0],
            young: OPTIONS.young,
            poisson: OPTIONS.poisson,
            density: OPTIONS.density,
        };
        compare(
            &mesh,
            &fixed,
            tetra10::assemble(&mesh.points, &fixed, &[element]).unwrap(),
        );
    }

    #[test]
    fn rejects_invalid_connectivity_or_free_points_without_mass() {
        let mut mesh = MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z],
            ..MeshData::default()
        };
        let fixed = [true, true, true, false, false];
        let error = |mesh: &MeshData| assemble(mesh, &fixed, &OPTIONS).unwrap_err();
        assert_eq!(error(&mesh), LinearError::InvalidInput);
        for nodes in [[0, 1, 2, 2], [0, 1, 2, 5]] {
            mesh.tetrahedra = vec![nodes];
            assert_eq!(error(&mesh), LinearError::InvalidEntry);
        }
        mesh.tetrahedra = vec![[0, 1, 2, 3]];
        assert_eq!(error(&mesh), LinearError::NotPositiveDefinite);
        mesh.quadratic.push([0; 10]);
        assert_eq!(error(&mesh), LinearError::InvalidInput);
    }

    #[test]
    fn insufficient_static_supports_leave_a_rigid_rotation() {
        let mesh = MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3]],
            ..MeshData::default()
        };
        let fixed = [true, true, false, false];
        let options = HarmonicOptions {
            frequency: 0.,
            ..OPTIONS
        };
        assert!(matches!(
            assemble(&mesh, &fixed, &options),
            Err(LinearError::NumericalBreakdown)
        ));
    }

    #[test]
    fn repeated_elements_consume_only_unique_entries() {
        let mesh = MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3]; 100],
            ..MeshData::default()
        };
        let fixed = [true, true, true, false];
        let mut options = HarmonicOptions {
            frequency: 0.,
            max_entries: 6,
            ..OPTIONS
        };
        assert_eq!(
            assemble(&mesh, &fixed, &options).unwrap().stored_entries(),
            6
        );
        options.max_entries = 2;
        assert!(matches!(
            assemble(&mesh, &fixed, &options),
            Err(LinearError::StorageLimit)
        ));
    }
}
