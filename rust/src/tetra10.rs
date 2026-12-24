//! Small-strain reference elasticity for ten-node tetrahedra, following
//! ChElementTetraCorot_10. Integrates the consistent mass with the same
//! quadratic geometry and basis as the stiffness. No corotational update;
//! [`Corotational`] is the corotated element with lumped mass.

use crate::{
    dense::MAX_DOF,
    linear::{CsrMatrix, LinearError},
    math::Vec3,
    quadratic,
};
use std::collections::BTreeMap;

mod compiled;
mod corot;
pub use corot::{shape_functions, Corotational, Material, COMPILED_RULE};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Element {
    /// Four corners followed by the six midside nodes on edges
    /// 01, 12, 20, 03, 13, 23 in Abaqus C3D10 order.
    pub nodes: [usize; 10],
    /// Young's modulus in pascals.
    pub young: f64,
    pub poisson: f64,
    /// Mass density in kg/m³.
    pub density: f64,
}

fn lame(young: f64, poisson: f64) -> Result<(f64, f64), LinearError> {
    if !young.is_finite()
        || young <= 0.0
        || !poisson.is_finite()
        || poisson <= -1.0
        || poisson >= 0.5
    {
        return Err(LinearError::InvalidInput);
    }
    let mu = 0.5 * young / (1.0 + poisson);
    let lambda = young / (1.0 + poisson) * poisson / (1.0 - 2.0 * poisson);
    if !lambda.is_finite() || !mu.is_finite() || mu == 0.0 {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok((lambda, mu))
}

/// Assemble dense row-major stiffness and consistent mass matrices. Each
/// nonfixed point contributes XYZ displacement in point order. Floating
/// components retain their rigid modes. At most 256 free DOFs are supported.
pub fn assemble(
    points: &[Vec3],
    fixed: &[bool],
    elements: &[Element],
) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
    if points.len() != fixed.len() || !points.iter().all(|p| p.is_finite()) || elements.is_empty() {
        return Err(LinearError::InvalidInput);
    }
    let free = fixed.iter().filter(|&&b| !b).count();
    if free == 0 || free > MAX_DOF / 3 {
        return Err(LinearError::InvalidInput);
    }
    let n = free * 3;
    let mut offsets = (0..n).step_by(3);
    let dof: Vec<_> = fixed
        .iter()
        .map(|&b| if b { None } else { offsets.next() })
        .collect();
    let mut k = vec![0.0; n * n];
    let mut m = vec![0.0; n * n];
    for element in elements {
        integrate(points, element, Some(&dof), n, &mut k, Some(&mut m))?;
    }
    for i in 0..n {
        for j in i..n {
            if !k[i * n + j].is_finite() || !m[i * n + j].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            k[j * n + i] = k[i * n + j];
            m[j * n + i] = m[i * n + j];
        }
        if m[i * n + i] <= 0.0 {
            return Err(LinearError::NotPositiveDefinite);
        }
    }
    Ok((k, m))
}

// With straight edges the shape gradients are linear, so a four-point
// degree-two rule is exact for stiffness. A curved element or consistent
// mass requires the full geometry-aware rule.
fn samples(x: &[Vec3; 10], stiffness_only: bool) -> Result<Vec<quadratic::Sample>, LinearError> {
    let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
    if stiffness_only
        && edges
            .iter()
            .enumerate()
            .all(|(i, &(a, b))| x[i + 4] == (x[a] + x[b]) * 0.5)
    {
        let low = (5.0 - 5.0_f64.sqrt()) / 20.;
        return (0..4)
            .map(|i| {
                let mut bary = [low; 4];
                bary[i] = 1. - 3. * low;
                let mut sample = quadratic::evaluate(x, bary)?;
                sample.weight /= 24.;
                Ok(sample)
            })
            .collect();
    }
    quadratic::quadrature(x)
}

// Assemble upper blocks in the given DOF numbering. A static solve uses
// element-local numbers to avoid a dense global matrix.
fn integrate(
    points: &[Vec3],
    element: &Element,
    dof: Option<&[Option<usize>]>,
    n: usize,
    k: &mut [f64],
    mut m: Option<&mut [f64]>,
) -> Result<(), LinearError> {
    let (lambda, mu) = lame(element.young, element.poisson)?;
    if !element.density.is_finite() || element.density <= 0.0 {
        return Err(LinearError::InvalidInput);
    }
    for (i, &id) in element.nodes.iter().enumerate() {
        if id >= points.len() || element.nodes[..i].contains(&id) {
            return Err(LinearError::InvalidEntry);
        }
    }
    let x = element.nodes.map(|id| points[id]);
    let local = match dof {
        Some(offsets) => element.nodes.map(|id| offsets[id]),
        None => std::array::from_fn(|i| Some(3 * i)),
    };
    for sample in samples(&x, m.is_none())? {
        let g = sample.gradient.map(|v| [v.x, v.y, v.z]);
        for (i, &row) in local.iter().enumerate() {
            let Some(row) = row else { continue };
            for (j, &col) in local.iter().enumerate() {
                let Some(col) = col else { continue };
                if col < row {
                    continue;
                }
                // Isotropic B_i^T D B_j in 3x3 blocks, with g_i = grad N_i:
                // lambda g_i g_j^T + mu (g_j g_i^T + (g_i · g_j) I).
                let dot = sample.gradient[i].dot(sample.gradient[j]);
                let inertia = element.density * sample.weight * sample.shape[i] * sample.shape[j];
                for a in 0..3 {
                    let start = (row + a) * n + col;
                    if let Some(mass) = m.as_deref_mut() {
                        mass[start + a] += inertia;
                    }
                    for b in 0..3 {
                        let diagonal = if a == b { dot } else { 0.0 };
                        k[start + b] += sample.weight
                            * (lambda * g[i][a] * g[j][b] + mu * (g[i][b] * g[j][a] + diagonal));
                    }
                }
            }
        }
    }

    Ok(())
}

/// Solve the linear static problem with Jacobi-preconditioned conjugate
/// gradients. Supports must remove every rigid and mechanism mode. Loads are
/// nodal forces in newtons. Fixed nodes return zero displacement. The relative
/// residual tolerance and iteration limit are passed to [CsrMatrix::solve].
pub fn solve_static(
    points: &[Vec3],
    fixed: &[bool],
    elements: &[Element],
    loads: &[Vec3],
    tolerance: f64,
    max_iterations: usize,
) -> Result<Vec<Vec3>, LinearError> {
    if fixed.len() != points.len()
        || loads.len() != points.len()
        || elements.is_empty()
        || !points.iter().chain(loads).all(|v| v.is_finite())
        || !tolerance.is_finite()
        || tolerance <= 0.
        || max_iterations == 0
    {
        return Err(LinearError::InvalidInput);
    }
    let mut rhs = Vec::new();
    let mut offsets = Vec::with_capacity(points.len());
    for (&locked, &f) in fixed.iter().zip(loads) {
        offsets.push((!locked).then_some(rhs.len()));
        if !locked {
            rhs.extend([f.x, f.y, f.z]);
        }
    }
    if !rhs.is_empty() && fixed.iter().filter(|&&v| v).count() < 3 {
        return Err(LinearError::NotPositiveDefinite);
    }
    let mut rows = vec![BTreeMap::new(); rhs.len()];
    for element in elements {
        let mut k = [0.; 900];
        integrate(points, element, None, 30, &mut k, None)?;
        let global = |i: usize| offsets[element.nodes[i / 3]].map(|base| base + i % 3);
        for i in 0..30 {
            let Some(r) = global(i) else { continue };
            for j in i..30 {
                let Some(c) = global(j) else { continue };
                let value = k[i * 30 + j];
                if value != 0. {
                    *rows[r].entry(c).or_insert(0.) += value;
                    if r != c {
                        *rows[c].entry(r).or_insert(0.) += value;
                    }
                }
            }
        }
    }
    if rhs.is_empty() {
        return Ok(vec![Vec3::ZERO; points.len()]);
    }
    let u = CsrMatrix::from_sorted_rows(rows)?.solve(&rhs, tolerance, max_iterations)?;
    Ok(offsets
        .into_iter()
        .map(|o| o.map_or(Vec3::ZERO, |i| Vec3::new(u[i], u[i + 1], u[i + 2])))
        .collect())
}

/// Evaluate Cauchy stress in Pa at reference barycentric coordinates.
/// Output order is xx, yy, zz, xy, yz, xz. Displacements are in world axes.
pub fn stress(
    points: &[Vec3; 10],
    u: &[Vec3; 10],
    young: f64,
    poisson: f64,
    bary: [f64; 4],
) -> Result<[f64; 6], LinearError> {
    let (lambda, mu) = lame(young, poisson)?;
    if u.iter().any(|v| !v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let sample = quadratic::evaluate(points, bary)?;
    // Subtract the common translation before differentiating the interpolant.
    let mut dx = Vec3::ZERO;
    let mut dy = Vec3::ZERO;
    let mut dz = Vec3::ZERO;
    for (&v, g) in u.iter().zip(sample.gradient) {
        dx += (v - u[0]) * g.x;
        dy += (v - u[0]) * g.y;
        dz += (v - u[0]) * g.z;
    }
    let trace = lambda * (dx.x + dy.y + dz.z);
    let sigma = [
        trace + 2.0 * mu * dx.x,
        trace + 2.0 * mu * dy.y,
        trace + 2.0 * mu * dz.z,
        mu * (dx.y + dy.x),
        mu * (dy.z + dz.y),
        mu * (dx.z + dz.x),
    ];
    if !sigma.iter().all(|v| v.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok(sigma)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ELEMENT: Element = Element {
        nodes: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
        young: 100.,
        poisson: 0.25,
        density: 6.,
    };

    fn unit() -> [Vec3; 10] {
        let [o, x, y, z] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        [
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
        ]
    }

    #[test]
    fn sparse_static_matches_dense_above_the_global_dof_limit() {
        // Each component has four free nodes and six clamped face nodes.
        let fixed = unit().map(|p| p.x == 0.);
        let (k, _) = assemble(&unit(), &fixed, &[ELEMENT]).unwrap();
        let expected = unit().map(|p| Vec3::new(p.x * p.x, 0.5 * p.x, -p.x));
        let free: Vec<_> = expected
            .iter()
            .zip(fixed)
            .filter(|(_, locked)| !*locked)
            .flat_map(|(v, _)| [v.x, v.y, v.z])
            .collect();
        let f: Vec<_> = k
            .as_chunks::<12>()
            .0
            .iter()
            .map(|row| row.iter().zip(&free).map(|(a, b)| a * b).sum::<f64>())
            .collect();
        let mut triples = f.as_chunks::<3>().0.iter();
        let loads = fixed.map(|locked| {
            if locked {
                Vec3::ZERO
            } else {
                let f = triples.next().unwrap();
                Vec3::new(f[0], f[1], f[2])
            }
        });
        let points: Vec<_> = (0..24)
            .flat_map(|i| unit().map(|v| v + Vec3::X * (2. * i as f64)))
            .collect();
        let elements: Vec<_> = (0..24)
            .map(|i| Element {
                nodes: ELEMENT.nodes.map(|j| 10 * i + j),
                ..ELEMENT
            })
            .collect();
        let solution = solve_static(
            &points,
            &fixed.repeat(24),
            &elements,
            &loads.repeat(24),
            1e-11,
            100,
        )
        .unwrap();
        for (i, u) in solution.into_iter().enumerate() {
            assert!((u - expected[i % 10]).norm() < 1e-9);
        }
    }

    #[test]
    fn sparse_solver_rejects_unsupported_and_bad_loads() {
        let mut loads = [Vec3::ZERO; 10];
        assert!(solve_static(&unit(), &[false; 10], &[ELEMENT], &loads, 1e-8, 50).is_err());
        loads[4].z = f64::NAN;
        assert!(solve_static(&unit(), &[true; 10], &[ELEMENT], &loads, 1e-8, 50).is_err());
    }

    #[test]
    fn consistent_mass_and_rigid_motion() {
        let x = unit();
        let (k, m) = assemble(&x, &[false; 10], &[ELEMENT]).unwrap();
        // Total mass = 1 kg. Exact corner and edge shape function integrals.
        assert!((m[0] - 1. / 70.).abs() < 1e-12);
        assert!((m[3] - 1. / 420.).abs() < 1e-12);
        assert!((m[12 * 30 + 12] - 8. / 105.).abs() < 1e-12);
        assert!((m.iter().sum::<f64>() - 3.).abs() < 1e-11);
        let u = x.map(|p| Vec3::new(2., 3., 1.) + Vec3::Y.cross(p));
        for i in 0..30 {
            let mut internal = 0.;
            for j in 0..30 {
                assert_eq!(k[i * 30 + j], k[j * 30 + i]);
                assert_eq!(m[i * 30 + j], m[j * 30 + i]);
                let v = u[j / 3];
                internal += k[i * 30 + j] * [v.x, v.y, v.z][j % 3];
            }
            assert!(internal.abs() < 1e-10);
        }
    }

    #[test]
    fn quadratic_field_matches_linear_stress_and_energy() {
        let x = unit();
        let u = x.map(|p| Vec3::X * p.x.powi(2));
        // lambda = mu = 40 Pa. epsilon_xx = 2x, x = 0.2.
        let sigma = stress(&x, &u, 100., 0.25, [0.1, 0.2, 0.3, 0.4]).unwrap();
        for (s, t) in sigma.into_iter().zip([48., 16., 16., 0., 0., 0.]) {
            assert!((s - t).abs() < 1e-10);
        }
        let (k, _) = assemble(&x, &[false; 10], &[ELEMENT]).unwrap();
        let mut twice_energy = 0.;
        for i in 0..10 {
            for j in 0..10 {
                twice_energy += u[i].x * k[(3 * i) * 30 + 3 * j] * u[j].x;
            }
        }
        // Integral of 120 (2x)^2 over the unit tetrahedron.
        assert!((twice_energy - 8.).abs() < 1e-10);
    }

    #[test]
    fn curved_geometry_preserves_affine_shear() {
        let mut x = unit();
        x[4].y -= 0.04;
        let u = x.map(|p| Vec3::new(0.01 * p.y, 0.02 * p.z, 0.03 * p.x));
        let sigma = stress(&x, &u, 100., 0.25, [0.25; 4]).unwrap();
        for (s, target) in sigma.into_iter().zip([0., 0., 0., 0.4, 0.8, 1.2]) {
            assert!((s - target).abs() < 1e-10);
        }
    }

    #[test]
    fn reflected_tetrahedra_share_their_entire_quadratic_face() {
        let mut points = unit().to_vec();
        points.extend([
            -Vec3::Z,
            -Vec3::Z * 0.5,
            (Vec3::X - Vec3::Z) * 0.5,
            (Vec3::Y - Vec3::Z) * 0.5,
        ]);
        let lower = Element {
            nodes: [0, 1, 2, 10, 4, 5, 6, 11, 12, 13],
            ..ELEMENT
        };
        let (_, m) = assemble(&points, &[false; 14], &[ELEMENT, lower]).unwrap();
        assert!((m[0] - 2. / 70.).abs() < 1e-12);
        assert!((m[12 * 42 + 12] - 16. / 105.).abs() < 1e-12);
        assert_eq!(m[9 * 42 + 30], 0.);
        let mut fixed = [true; 14];
        fixed[4] = false;
        fixed[10] = false;
        let (_, reduced) = assemble(&points, &fixed, &[ELEMENT, lower]).unwrap();
        assert_eq!(reduced[0], m[12 * 42 + 12]);
        assert_eq!(reduced[3], m[12 * 42 + 30]);
    }

    #[test]
    fn clamped_nodes_and_invalid_data() {
        let x = unit();
        let mut fixed = [true; 10];
        fixed[4] = false;
        let (k, m) = assemble(&x, &fixed, &[ELEMENT]).unwrap();
        assert_eq!(k.len(), 9);
        assert!((m[0] - 8. / 105.).abs() < 1e-12);
        let mut invalid = ELEMENT;
        invalid.nodes[4] = 0;
        assert_eq!(
            assemble(&x, &fixed, &[invalid]),
            Err(LinearError::InvalidEntry)
        );
        assert!(assemble(
            &x,
            &fixed,
            &[Element {
                density: 0.,
                ..ELEMENT
            }]
        )
        .is_err());
        assert!(assemble(&x, &[true; 10], &[ELEMENT]).is_err());
        assert!(stress(&x, &x, 100., 0.5, [0.25; 4]).is_err());
    }
}
