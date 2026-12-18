//! Small-displacement tetrahedral solids for modal and transient analysis.
//! Uses [Tetra]'s reference stiffness and the exact linear shape-function
//! mass integral. Chrono's ChElementTetraCorot_4 uses lumped mass instead.

use crate::linear::LinearError;
use crate::math::Vec3;
use crate::tetra::{self, Tetra};

/// Four zero-based node indices and homogeneous isotropic material parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Element {
    pub nodes: [usize; 4],
    /// Young's modulus in Pa.
    pub young: f64,
    pub poisson: f64,
    /// Density in kg/m³.
    pub density: f64,
}

/// Assemble dense row-major (stiffness, consistent mass) matrices for at most
/// 256 free degrees of freedom. Each free point contributes X, Y, Z in input
/// order. Fixed points impose zero displacement in all three directions.
///
/// Rigid modes of an unconstrained mesh are preserved. Every free point must
/// belong to at least one element so its mass is positive.
pub fn assemble(
    points: &[Vec3],
    fixed: &[bool],
    elements: &[Element],
) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
    if fixed.len() != points.len() || points.iter().any(|p| !p.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let free = fixed.iter().filter(|&&locked| !locked).count();
    if free == 0 || free > 256 / 3 || elements.is_empty() {
        return Err(LinearError::InvalidInput);
    }
    let n = free * 3;
    let mut offsets = (0..n).step_by(3);
    let dof: Vec<_> = fixed
        .iter()
        .map(|&locked| if locked { None } else { offsets.next() })
        .collect();
    let mut k = vec![0.0; n * n];
    let mut m = vec![0.0; n * n];
    for element in elements {
        if element.nodes.iter().any(|&i| i >= points.len()) {
            return Err(LinearError::InvalidEntry);
        }
        let tetra = Tetra::new(
            element.nodes.map(|i| points[i]),
            element.density,
            element.young,
            element.poisson,
        )
        .map_err(|error| match error {
            tetra::Error::NumericalFailure => LinearError::NumericalBreakdown,
            _ => LinearError::InvalidInput,
        })?;

        // Integral of rho N_i N_j over a linear tetrahedron is m_e/20
        // for distinct vertices and m_e/10 for matching vertices.
        let weight = tetra.mass() / 20.0;
        if weight == 0.0 {
            return Err(LinearError::NumericalBreakdown);
        }
        let local = element.nodes.map(|i| dof[i]);
        for (i, &row) in local.iter().enumerate() {
            let Some(row) = row else { continue };
            for (j, &col) in local.iter().enumerate() {
                let Some(col) = col else { continue };
                for axis in 0..3 {
                    let start = (row + axis) * n + col;
                    m[start + axis] += if i == j { 2.0 * weight } else { weight };
                    for component in 0..3 {
                        k[start + component] += tetra.stiffness()[3 * i + axis][3 * j + component];
                    }
                }
            }
        }
    }
    if k.iter().chain(&m).any(|val| !val.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    if (0..n).any(|i| m[i * n + i] == 0.0) {
        return Err(LinearError::NotPositiveDefinite);
    }
    Ok((k, m))
}

#[cfg(test)]
mod tests {
    use super::*;

    const UNIT: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    const TET: Element = Element {
        nodes: [0, 1, 2, 3],
        young: 100.,
        poisson: 0.25,
        density: 120.,
    };

    #[test]
    fn free_tetra_preserves_total_mass_and_rigid_modes() {
        let (k, m) = assemble(&UNIT, &[false; 4], &[TET]).unwrap();
        let spin = UNIT.map(|p| Vec3::Z.cross(p));
        for i in 0..12 {
            let mut rotation = 0.;
            for j in 0..12 {
                assert_eq!(k[i * 12 + j], k[j * 12 + i]);
                let expected = if i == j {
                    2.
                } else if i % 3 == j % 3 {
                    1.
                } else {
                    0.
                };
                assert_eq!(m[i * 12 + j], expected);
                let u = spin[j / 3];
                rotation += k[i * 12 + j] * [u.x, u.y, u.z][j % 3];
            }
            assert!(rotation.abs() < 1e-12);
            for axis in 0..3 {
                let translation: f64 = (axis..12).step_by(3).map(|j| k[i * 12 + j]).sum();
                assert!(translation.abs() < 1e-12);
            }
            assert_eq!(m[i * 12..(i + 1) * 12].iter().sum::<f64>(), 5.);
        }
    }

    #[test]
    fn fixed_face_has_analytic_axial_and_shear_modes() {
        let (k, m) = assemble(&UNIT, &[true, false, true, true], &[TET]).unwrap();
        // lambda = mu = 40 Pa. The free node has grad N = X and V = 1/6.
        assert_eq!(m, [2., 0., 0., 0., 2., 0., 0., 0., 2.]);
        for (i, value) in k.iter().enumerate() {
            let expected = match i {
                0 => 20.,
                4 | 8 => 40. / 6.,
                _ => 0.,
            };
            assert!((value - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn shared_nodes_accumulate_and_fixed_nodes_are_eliminated() {
        let points = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z];
        let tets = [
            TET,
            Element {
                nodes: [2, 1, 0, 4],
                density: 240.,
                young: 200.,
                ..TET
            },
        ];
        let (k, m) = assemble(&points, &[true, false, true, false, false], &tets).unwrap();
        assert_eq!(m.len(), 81);
        assert_eq!(&m[..9], &[6., 0., 0., 1., 0., 0., 2., 0., 0.]);
        assert_eq!(m[3 * 9 + 6], 0.);
        assert!((k[0] - 60.).abs() < 1e-12);
        let (full_k, full_m) = assemble(&points, &[false; 5], &tets).unwrap();
        let kept = [3, 4, 5, 9, 10, 11, 12, 13, 14];
        for (i, &a) in kept.iter().enumerate() {
            for (j, &b) in kept.iter().enumerate() {
                assert_eq!(k[i * 9 + j], full_k[a * 15 + b]);
                assert_eq!(m[i * 9 + j], full_m[a * 15 + b]);
            }
        }
    }

    #[test]
    fn rejects_invalid_meshes_and_excessive_dimensions() {
        assert!(assemble(&UNIT, &[false; 3], &[TET]).is_err());
        assert!(assemble(&UNIT, &[true; 4], &[TET]).is_err());
        assert!(assemble(
            &UNIT,
            &[false; 4],
            &[Element {
                nodes: [0, 1, 2, usize::MAX],
                ..TET
            }]
        )
        .is_err());
        assert!(assemble(
            &UNIT,
            &[false; 4],
            &[Element {
                nodes: [0, 1, 2, 2],
                ..TET
            }]
        )
        .is_err());
        assert!(assemble(
            &UNIT,
            &[false; 4],
            &[Element {
                poisson: 0.5,
                ..TET
            }]
        )
        .is_err());
        let mut points = UNIT.to_vec();
        points.push(Vec3::ZERO);
        assert_eq!(
            assemble(&points, &[false; 5], &[TET]),
            Err(LinearError::NotPositiveDefinite)
        );
        assert_eq!(
            assemble(&[Vec3::ZERO; 86], &[false; 86], &[TET]),
            Err(LinearError::InvalidInput)
        );
    }
}
