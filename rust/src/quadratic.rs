//! Isoparametric ten-node tetrahedra following ChElementTetraCorot_10.
//! Nodes are the four corners followed by edge nodes 01, 12, 20, 03, 13, 23
//! (Abaqus C3D10 order). Edge nodes may curve the mapping.

use crate::{linear::LinearError, math::Vec3};

const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Quadratic nodal interpolation weights.
    pub shape: [f64; 10],
    /// Spatial derivatives with respect to the physical XYZ coordinates.
    pub gradient: [Vec3; 10],
    /// Absolute Jacobian determinant, including the rule weight for quadrature.
    pub weight: f64,
}

// Return orientation separately so reversal is permitted but folds are rejected.
fn sample(points: &[Vec3; 10], bary: [f64; 4]) -> Result<(Sample, bool), LinearError> {
    let db = [Vec3::new(-1., -1., -1.), Vec3::X, Vec3::Y, Vec3::Z];
    let mut shape = [0.; 10];
    let mut gradient = [Vec3::ZERO; 10];
    for i in 0..4 {
        shape[i] = bary[i] * (2. * bary[i] - 1.);
        gradient[i] = db[i] * (4. * bary[i] - 1.);
    }
    for (k, (i, j)) in EDGES.into_iter().enumerate() {
        shape[k + 4] = 4. * bary[i] * bary[j];
        gradient[k + 4] = (db[i] * bary[j] + db[j] * bary[i]) * 4.;
    }

    // Assemble Jacobian columns about node zero to avoid cancellation for
    // elements whose size is small compared to their distance from the origin.
    let (mut a, mut b, mut c) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    for (&p, g) in points.iter().zip(gradient).skip(1) {
        let d = p - points[0];
        a += d * g.x;
        b += d * g.y;
        c += d * g.z;
    }
    let cofactor = [b.cross(c), c.cross(a), a.cross(b)];
    let det = a.dot(cofactor[0]);
    let scale = a.norm().max(b.norm()).max(c.norm());
    if !det.is_finite() || det.abs() <= 16. * f64::EPSILON * scale.powi(3) {
        return Err(LinearError::InvalidInput);
    }
    // Physical gradient = J^(-T) times the reference gradient.
    for g in &mut gradient {
        *g = (cofactor[0] * g.x + cofactor[1] * g.y + cofactor[2] * g.z) / det;
        if !g.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
    }
    Ok((
        Sample {
            shape,
            gradient,
            weight: det.abs(),
        },
        det > 0.,
    ))
}

fn orientation(points: &[Vec3; 10]) -> Result<bool, LinearError> {
    let (_, positive) = sample(points, [0.25; 4])?;
    for i in 0..4 {
        let mut bary = [0.; 4];
        bary[i] = 1.;
        if sample(points, bary)?.1 != positive {
            return Err(LinearError::InvalidInput);
        }
    }
    for (i, j) in EDGES {
        let mut bary = [0.; 4];
        bary[i] = 0.5;
        bary[j] = 0.5;
        if sample(points, bary)?.1 != positive {
            return Err(LinearError::InvalidInput);
        }
    }
    Ok(positive)
}

/// Evaluate at barycentric coordinates in corner order, summing to one.
/// Checks the Jacobian orientation at this point, the centroid and all nodes.
/// A finite sampling check cannot exclude every possible interior fold.
pub fn evaluate(points: &[Vec3; 10], bary: [f64; 4]) -> Result<Sample, LinearError> {
    if bary.iter().any(|v| !(0.0..=1.0).contains(v))
        || (bary.iter().sum::<f64>() - 1.).abs() > 1e-12
    {
        return Err(LinearError::InvalidInput);
    }
    let (result, positive) = sample(points, bary)?;
    if positive != orientation(points)? {
        return Err(LinearError::InvalidInput);
    }
    Ok(result)
}

// Gauss-Legendre rules mapped from [-1,1] to [0,1].
const GAUSS5: [(f64, f64); 5] = [
    (0.046910077030668004, 0.11846344252809454),
    (0.23076534494715845, 0.23931433524968324),
    (0.5, 0.28444444444444444),
    (0.7692346550528415, 0.23931433524968324),
    (0.953089922969332, 0.11846344252809454),
];
const GAUSS4: [(f64, f64); 4] = [
    (0.06943184420297371, 0.17392742256872692),
    (0.33000947820757187, 0.32607257743127305),
    (0.6699905217924281, 0.32607257743127305),
    (0.9305681557970262, 0.17392742256872692),
];

/// Positive 100-point Duffy rule. Integrates reference polynomials through
/// degree seven exactly, including quadratic shape products times the cubic
/// determinant of a curved element. Sum the weights for physical volume.
pub fn quadrature(points: &[Vec3; 10]) -> Result<Vec<Sample>, LinearError> {
    let positive = orientation(points)?;
    let mut samples = Vec::with_capacity(100);
    // The cube-to-simplex Jacobian adds two degrees in u and one in v,
    // requiring Gauss exactness through degrees 9, 8 and 7 respectively.
    for (u, wu) in GAUSS5 {
        for (v, wv) in GAUSS5 {
            let remaining = (1. - u) * (1. - v);
            let weight = wu * wv * (1. - u) * remaining;
            for (w, ww) in GAUSS4 {
                let bary = [remaining * (1. - w), u, (1. - u) * v, remaining * w];
                let (mut s, sign) = sample(points, bary)?;
                if sign != positive {
                    return Err(LinearError::InvalidInput);
                }
                s.weight *= weight * ww;
                if s.weight == 0. {
                    return Err(LinearError::NumericalBreakdown);
                }
                samples.push(s);
            }
        }
    }
    Ok(samples)
}

/// One integration point on the face of a curved tetrahedron.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceSample {
    /// Nodal interpolation weights in volume element order.
    pub shape: [f64; 10],
    /// Full spatial shape gradients, including normal derivatives.
    pub gradient: [Vec3; 10],
    /// Outward oriented area vector including the quadrature weight.
    pub area: Vec3,
}

/// Integrate the face opposite the given local corner (0 through 3).
/// A 5×5 Duffy rule follows the curved geometry. Either cell winding is
/// valid. As for [evaluate], the Jacobian checks are pointwise.
pub fn face_quadrature(
    points: &[Vec3; 10],
    opposite: usize,
) -> Result<Vec<FaceSample>, LinearError> {
    if opposite >= 4 {
        return Err(LinearError::InvalidEntry);
    }
    let positive = orientation(points)?;
    let mut result = Vec::with_capacity(25);
    for (u, wu) in GAUSS5 {
        for (v, wv) in GAUSS5 {
            let mut bary = [0.; 4];
            bary[(opposite + 1) % 4] = (1. - u) * (1. - v);
            bary[(opposite + 2) % 4] = u;
            bary[(opposite + 3) % 4] = (1. - u) * v;
            let (s, sign) = sample(points, bary)?;
            if sign != positive {
                return Err(LinearError::InvalidInput);
            }
            // The opposite barycentric coordinate increases inward.
            // Reconstruct its physical gradient from the P2 basis, using
            // value 1 at the corner and 1/2 at each incident midside.
            let mut inward = s.gradient[opposite];
            for (i, (a, b)) in EDGES.into_iter().enumerate() {
                if a == opposite || b == opposite {
                    inward += s.gradient[4 + i] * 0.5;
                }
            }
            // Cofactor transform of the reference area vector. The
            // absolute determinant keeps the winding independent.
            let area = -inward * (s.weight * wu * wv * (1. - u));
            if !area.is_finite() || area == Vec3::ZERO {
                return Err(LinearError::NumericalBreakdown);
            }
            result.push(FaceSample {
                shape: s.shape,
                gradient: s.gradient,
                area,
            });
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit() -> [Vec3; 10] {
        let mut p = [Vec3::ZERO; 10];
        p[..4].copy_from_slice(&[Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]);
        for (k, (i, j)) in EDGES.into_iter().enumerate() {
            p[k + 4] = (p[i] + p[j]) * 0.5;
        }
        p
    }

    #[test]
    fn interpolates_all_nodes_and_affine_fields() {
        let nodes = unit();
        for (i, p) in nodes.iter().enumerate() {
            let s = evaluate(&nodes, [1. - p.x - p.y - p.z, p.x, p.y, p.z]).unwrap();
            for (j, &value) in s.shape.iter().enumerate() {
                assert_eq!(value, if i == j { 1. } else { 0. });
            }
        }
        let p = nodes.map(|v| Vec3::new(2. * v.x + v.y, 3. * v.y + v.z, -4. * v.z));
        let s = evaluate(&p, [0.1, 0.2, 0.3, 0.4]).unwrap();
        assert!((s.weight - 24.).abs() < 1e-12);
        assert!((s.shape.iter().sum::<f64>() - 1.).abs() < 1e-14);
        let expected = Vec3::new(2., 3., -7.);
        let gradient = p
            .iter()
            .zip(s.gradient)
            .fold(Vec3::ZERO, |sum, (v, g)| sum + g * (5. + v.dot(expected)));
        assert!((gradient - expected).norm() < 1e-12);
        let volume: f64 = quadrature(&p).unwrap().iter().map(|s| s.weight).sum();
        assert!((volume - 4.).abs() < 1e-13);
    }

    #[test]
    fn curved_mass_integrates_degree_seven() {
        // x = r + r²/2, likewise y and z. det J = (1+r)(1+s)(1+t).
        let p = unit().map(|v| v + Vec3::new(v.x * v.x, v.y * v.y, v.z * v.z) * 0.5);
        let samples = quadrature(&p).unwrap();
        assert!(samples.iter().all(|s| s.weight > 0.));
        let volume: f64 = samples.iter().map(|s| s.weight).sum();
        assert!((volume - (1. / 6. + 3. / 24. + 3. / 120. + 1. / 720.)).abs() < 1e-14);
        let mass: f64 = samples.iter().map(|s| s.weight * s.shape[5].powi(2)).sum();
        // Integrate 16 r²s² det J with the exact monomial formula
        // integral(r^a s^b t^c) = a! b! c! / (a+b+c+3)!.
        let exact = 16. * (4. / 5040. + 28. / 40320. + 60. / 362880. + 36. / 3628800.);
        assert!((mass - exact).abs() < 1e-14);
        let s = evaluate(&p, [0.4, 0.2, 0.3, 0.1]).unwrap();
        assert!((s.gradient[5] - Vec3::new(1.0, 0.8 / 1.3, 0.)).norm() < 1e-14);
    }

    #[test]
    fn rejects_folded_and_singular_elements_and_invalid_barycentric_input() {
        let mut p = unit();
        assert!(evaluate(&p, [0.; 4]).is_err());
        assert!(evaluate(&p, [-0.1, 0.3, 0.3, 0.5]).is_err());
        p[4] = Vec3::X * 0.8;
        assert!(quadrature(&p).is_err());
        assert!(evaluate(&p, [0.25; 4]).is_err());
        assert!(quadrature(&unit().map(|p| Vec3::new(p.x, p.y, 0.))).is_err());
        // det J = (1-10r)(1-4.2r). All ten nodes and the centroid are
        // positively oriented, though the fold lies between them.
        let p = unit().map(|v| Vec3::new(v.x - 5. * v.x * v.x, v.y * (1. - 4.2 * v.x), v.z));
        assert!(orientation(&p).is_ok());
        assert!(quadrature(&p).is_err());
        assert!(evaluate(&p, [0.55, 0.15, 0.2, 0.1]).is_err());
    }
}
