//! Element residual and Jacobian of ChFEModelThermal (and the thermal
//! block of ChFEModelThermoDeformation) on the field elements
//! ChFieldElementTetrahedron4 and ChFieldElementHexahedron8, with a
//! [ThermalMaterial].
//!
//! Temperatures in K. The internal heat Σ dNdXᵀ q w |J| with
//! q = −k(T) ∇T is in W per node, positive into the node. The Jacobian
//! H = r R + m M holds the conduction tangent dNdXᵀ k(T) dNdX (dk/dT is
//! left out, as in the class) and the capacity ρ c(T) Nᵢ Nⱼ; the class has
//! no K block. The default quadrature of the element applies unless an
//! order is given.

use super::deformation::FieldElement;
use super::heat::ThermalMaterial;
use super::stress::Error;
use crate::math::Vec3;

/// Four equal-weight temperature samples in ChQuadratureTablesTetrahedron
/// order. Interpolate differences to preserve a uniform field exactly.
pub(crate) fn tetra_temperatures([a, b, c, d]: [f64; 4]) -> [f64; 4] {
    let rule = crate::quadrature::tetrahedron_rule(2).expect("tetrahedron order 2");
    std::array::from_fn(|p| {
        let [u, v, w, _] = rule[p];
        d + u * (a - d) + v * (b - d) + w * (c - d)
    })
}

/// TET4 isotropic conduction and consistent capacity. Shape gradients are
/// constant so the stiffness needs only the mean of k(T). For constant ρ c
/// the exact integral of N_i N_j is V/10 on the diagonal and V/20 otherwise.
/// Geometry and orientation checks belong to each mesh representation.
pub(crate) fn tetra_matrices(
    gradients: [Vec3; 4],
    volume: f64,
    conductivity: f64,
    capacity: f64,
) -> [[[f64; 2]; 4]; 4] {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            [
                conductivity * volume * gradients[i].dot(gradients[j]),
                capacity * volume / if i == j { 10. } else { 20. },
            ]
        })
    })
}

fn check(element: &FieldElement, temperatures: &[f64]) -> Result<(), Error> {
    if temperatures.len() != element.nodes().len() {
        return Err(Error::InvalidParameter);
    }
    if temperatures.iter().any(|t| !t.is_finite()) {
        return Err(Error::InvalidDeformation);
    }
    Ok(())
}

// T = N T_h and ∇T = dNdX T_h at one point.
fn sample(n: &[f64], dndx: &[[f64; 3]], temperatures: &[f64]) -> (f64, Vec3) {
    let t = n.iter().zip(temperatures).map(|(n, t)| n * t).sum();
    let g = |a: usize| dndx.iter().zip(temperatures).map(|(d, t)| d[a] * t).sum();
    (t, Vec3::new(g(0), g(1), g(2)))
}

/// ElementComputeInternalLoads of ChFEModelThermal: Σ dNdXᵀ q w |J| per
/// node, in W. `order` None uses the default order.
pub fn heat_loads(
    element: &FieldElement,
    material: &ThermalMaterial,
    temperatures: &[f64],
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    let mut fi = vec![0.; temperatures.len()];
    for_each_flux(element, material, temperatures, order, |p, q| {
        for (value, d) in fi.iter_mut().zip(&p.dndx) {
            *value += (d[0] * q.x + d[1] * q.y + d[2] * q.z) * p.s;
        }
    })?;
    Ok(fi)
}

// The pass of PointComputeInternalLoads of ChFEModelThermal: the heat flux
// q = ComputeHeatFlux(∇T, T) at each point.
fn for_each_flux(
    element: &FieldElement,
    material: &ThermalMaterial,
    temperatures: &[f64],
    order: Option<usize>,
    mut visit: impl FnMut(&super::deformation::Point, Vec3),
) -> Result<(), Error> {
    check(element, temperatures)?;
    let points = element.points(order.unwrap_or(element.default_order()))?;
    for p in &points {
        let (t, gradient) = sample(&p.n, &p.dndx, temperatures);
        visit(p, material.heat_flux(gradient, t)?);
    }
    Ok(())
}

/// The heat flux q in W/m² at each material point of one element, in
/// quadrature order: the q_flux of ChFieldDataAuxiliaryThermal (and of
/// ChFieldDataAuxiliaryThermoDeformation) that ExtractHeatFlux reads after
/// the internal loads.
pub fn heat_flux_points(
    element: &FieldElement,
    material: &ThermalMaterial,
    temperatures: &[f64],
    order: Option<usize>,
) -> Result<Vec<Vec3>, Error> {
    let mut out = Vec::new();
    for_each_flux(element, material, temperatures, order, |_, q| out.push(q))?;
    Ok(out)
}

/// ElementComputeKRMmatrices of ChFEModelThermal: r R + m M, n² values
/// row-major, in W/K and J/K. `order` None uses the default order.
pub fn heat_krm(
    element: &FieldElement,
    material: &ThermalMaterial,
    temperatures: &[f64],
    r: f64,
    m: f64,
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    check(element, temperatures)?;
    if !(r.is_finite() && m.is_finite()) {
        return Err(Error::InvalidParameter);
    }
    let points = element.points(order.unwrap_or(element.default_order()))?;
    let size = temperatures.len();
    if matches!(element, FieldElement::Tetrahedron4(_)) && order == Some(2) {
        let t = tetra_temperatures(std::array::from_fn(|i| temperatures[i]));
        let c = if m == 0. {
            [0.; 4]
        } else {
            t.map(|v| material.dt_multiplier(v))
        };
        // A varying specific heat must be integrated point by point.
        if c.iter().all(|v| *v == c[0]) {
            let p = &points[0];
            let gradients = std::array::from_fn(|i| {
                let [x, y, z] = p.dndx[i];
                Vec3::new(x, y, z)
            });
            let k = if r == 0. {
                0.
            } else {
                t.iter().map(|&v| 0.25 * material.conductivity(v)).sum()
            };
            let h = tetra_matrices(gradients, 4. * p.s, k, c[0]);
            return Ok(h
                .into_iter()
                .flatten()
                .map(|[k, c]| r * k + m * c)
                .collect());
        }
    }
    let mut h = vec![0.; size * size];
    for p in &points {
        let (t, _) = sample(&p.n, &p.dndx, temperatures);
        let (rp, mp) = (r * p.s, m * p.s);
        if rp != 0. {
            let k = material.tangent(t);
            for (i, a) in p.dndx.iter().enumerate() {
                // dNdXᵢᵀ k, then times dNdXⱼ.
                let ak: [f64; 3] = std::array::from_fn(|c| (0..3).map(|b| a[b] * k[b][c]).sum());
                for (j, b) in p.dndx.iter().enumerate() {
                    h[i * size + j] += rp * (ak[0] * b[0] + ak[1] * b[1] + ak[2] * b[2]);
                }
            }
        }
        if mp != 0. {
            let c = mp * material.dt_multiplier(t);
            for (i, ni) in p.n.iter().enumerate() {
                for (j, nj) in p.n.iter().enumerate() {
                    h[i * size + j] += c * (ni * nj);
                }
            }
        }
    }
    Ok(h)
}
