//! Fully parameterised ANCF shell `ChElementShellANCF_3833`: eight nodes with the position
//! and two slope vectors each (72 coordinates, 24 shape functions), layers with a fibre
//! angle (`ChMaterialShellANCF`, see [`crate::shell_ancf::Material`]), structural damping
//! and a midsurface offset.
//!
//! Units: metres, kilograms, seconds, pascals. The corner nodes A, B, C, D are numbered
//! counter-clockwise, A at `(xi, eta) = (-1, -1)`. The mid-edge nodes E, F, G, H follow them:
//! E on the edge AB, F on BC, G on CD and H on DA. The coordinates of an element are, node by
//! node, the position, the thickness gradient `r_z` and the thickness curvature `r_zz`
//! (nine values per node). The strain and stress vectors are ordered `(xx, yy, zz, yz, xz, xy)`.
//!
//! The shape functions are the eight-node serendipity functions `N_k(xi, eta)` of the midsurface
//! with the thickness terms `N_k`, `-c N_k / 2` and `c^2 N_k / 8` for the position, the gradient
//! and the curvature, where `c = T - 2 z_offset - t - t zeta` is the thickness coordinate of the
//! layer. They do not depend on the element lengths: Chrono uses `SetDimensions` only for
//! `EvaluateSectionFrame`, which is not ported.
//!
//! The element is a [`Solid`] of the shared evaluator of `crate::ancf_core::solid`:
//! the internal forces use a 3 x 3 x 2 Gauss rule per layer, the mass matrix a 5 x 5 x 5 rule.
//! Both internal force styles of Chrono (`ContInt` and `PreInt`) sum over the same points and
//! agree to rounding.
//!
//! Chrono quirks that are reproduced as compiled:
//! - `ComputeMassMatrixAndGravityForce` (`ChElementShellANCF_3833.cpp:923` and `:927`) evaluates
//!   the determinant of the reference Jacobian with the offset of the bottom of the layer and the
//!   shape functions with the offset of the middle of the layer. The shape functions are
//!   correct for the layer position only with the bottom offset, so a laminate of two identical
//!   layers has another mass matrix and gravity force than the single layer of the summed thickness.
//! - A damping coefficient whose magnitude is not above `1e-10` switches the damping off in the
//!   internal forces and in the continuous-integration Jacobian, but the pre-integration Jacobian
//!   keeps it (`:2472`), so its damping matrix is not zero.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::{
    accumulate_mass, columns, reference_determinant, tensor_rule, Engine, Group, Kit, Section,
    Shape, Slab,
};
pub use crate::ancf_core::solid::{Method, Solid};
pub use crate::ancf_core::Error;
pub use crate::shell_ancf::{Layer, Material};
pub use crate::shell_ancf_3443::rotated_matrix;
use std::sync::Arc;

/// An ANCF shell element `ChElementShellANCF_3833`.
pub type Element = Solid;
/// Dense mesh of `ChElementShellANCF_3833` elements (nine coordinates per node).
pub type Mesh = crate::ancf_core::solid::Mesh;

const FORCE_RULE: [usize; 3] = [3, 3, 2];
const MASS_RULE: [usize; 3] = [5, 5, 5];
const COORDINATES: usize = 72;

#[derive(Debug)]
struct Shell3833 {
    thickness: f64,
}

/// The serendipity functions of the midsurface and their derivatives with respect to `xi` and `eta`,
/// in the order of the nodes A, B, C, D, E, F, G, H.
fn midsurface(xi: f64, eta: f64) -> ([f64; 8], [f64; 8], [f64; 8]) {
    let n = [
        -0.25 * (xi - 1.) * (eta - 1.) * (eta + xi + 1.),
        0.25 * (xi + 1.) * (eta - 1.) * (eta - xi + 1.),
        0.25 * (xi + 1.) * (eta + 1.) * (eta + xi - 1.),
        -0.25 * (xi - 1.) * (eta + 1.) * (eta - xi - 1.),
        0.5 * (xi - 1.) * (xi + 1.) * (eta - 1.),
        -0.5 * (eta - 1.) * (eta + 1.) * (xi + 1.),
        -0.5 * (xi - 1.) * (xi + 1.) * (eta + 1.),
        0.5 * (eta - 1.) * (eta + 1.) * (xi - 1.),
    ];
    let dxi = [
        -0.25 * (eta - 1.) * (eta + 2. * xi),
        0.25 * (eta - 1.) * (eta - 2. * xi),
        0.25 * (eta + 1.) * (eta + 2. * xi),
        -0.25 * (eta + 1.) * (eta - 2. * xi),
        xi * (eta - 1.),
        -0.5 * (eta - 1.) * (eta + 1.),
        -xi * (eta + 1.),
        0.5 * (eta - 1.) * (eta + 1.),
    ];
    let deta = [
        -0.25 * (xi - 1.) * (2. * eta + xi),
        0.25 * (xi + 1.) * (2. * eta - xi),
        0.25 * (xi + 1.) * (2. * eta + xi),
        -0.25 * (xi - 1.) * (2. * eta - xi),
        0.5 * (xi - 1.) * (xi + 1.),
        -eta * (xi + 1.),
        -0.5 * (xi - 1.) * (xi + 1.),
        eta * (xi - 1.),
    ];
    (n, dxi, deta)
}

impl Kit for Shell3833 {
    fn shape_count(&self) -> usize {
        24
    }

    fn nodes(&self) -> usize {
        8
    }

    fn shape(&self, xi: f64, eta: f64, zeta: f64, slab: Slab) -> Shape {
        let c = self.thickness - 2. * slab.zoffset - slab.thickness - slab.thickness * zeta;
        let (n, dxi, deta) = midsurface(xi, eta);
        // Position, gradient and curvature factors of the thickness coordinate and its slope in zeta.
        let f = [1., -0.5 * c, 0.125 * c * c];
        let dz = [0., 0.5 * slab.thickness, -0.25 * c * slab.thickness];
        let mut s = Vec::with_capacity(24);
        let mut d = Vec::with_capacity(24);
        for k in 0..8 {
            for j in 0..3 {
                s.push(f[j] * n[k]);
                d.push([f[j] * dxi[k], f[j] * deta[k], dz[j] * n[k]]);
            }
        }
        Shape { s, d }
    }
}

/// Create an element.
///
/// `reference` holds the 72 reference coordinates, `layers` run from the bottom to the top, `alpha` is
/// the structural damping coefficient in seconds (not negative), `offset` shifts the midsurface along the
/// thickness direction and `method` selects Chrono's internal force style.
pub fn new(
    reference: &[f64],
    layers: &[Layer],
    alpha: f64,
    offset: f64,
    method: Method,
) -> Result<Element, Error> {
    if reference.len() != COORDINATES || !reference.iter().all(|v| v.is_finite()) {
        return Err(Error::InvalidGeometry);
    }
    let layer_ok = |l: &Layer| l.thickness.is_finite() && l.thickness > 0. && l.angle.is_finite();
    if layers.is_empty()
        || !layers.iter().all(layer_ok)
        || !alpha.is_finite()
        || alpha < 0.
        || !offset.is_finite()
    {
        return Err(Error::InvalidLayer);
    }
    let thickness: f64 = layers.iter().map(|l| l.thickness).sum();
    let kit = Arc::new(Shell3833 { thickness });
    let ebar0 = columns(reference);
    let force_rule = tensor_rule(FORCE_RULE)?;
    let mass_rule = tensor_rule(MASS_RULE)?;
    let n = 24;
    let (mut mass, mut gravity) = (vec![0.; n * n], vec![0.; n]);
    let (mut groups, mut sections) = (Vec::new(), Vec::new());
    let mut bottom = 0.;
    let mut density = 0.;
    for l in layers {
        let d = rotated_matrix(l.material.matrix(), l.angle);
        let middle = Slab {
            thickness: l.thickness,
            zoffset: -thickness / 2. + bottom + l.thickness / 2. + offset,
        };
        let lower = Slab {
            thickness: l.thickness,
            zoffset: bottom,
        };
        groups.push(Group::new(d, &ebar0, &force_rule, |xi, eta, zeta| {
            kit.shape(xi, eta, zeta, middle)
        })?);
        sections.push(Section { slab: middle, d });
        for r in &mass_rule {
            let det = reference_determinant(&ebar0, &kit.shape(r[0], r[1], r[2], lower).d);
            if !det.is_finite() || det <= 0. {
                return Err(Error::InvalidGeometry);
            }
            let s = kit.shape(r[0], r[1], r[2], middle).s;
            accumulate_mass(
                &mut mass,
                &mut gravity,
                r[3] * l.material.density() * det,
                &s,
            );
        }
        density += l.material.density() * l.thickness;
        bottom += l.thickness;
    }
    let engine = Engine::new(n, alpha, groups)?;
    let whole = Slab {
        thickness,
        zoffset: offset,
    };
    Solid::new(
        kit,
        engine,
        method,
        whole,
        sections,
        ebar0,
        (mass, gravity),
        density / thickness,
    )
    .map(|e| e.with_dimensions([0., 0., thickness]))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Corner nodes at the four corners, mid-edge nodes between them, a vertical thickness gradient.
    fn plate(layers: &[Layer], alpha: f64) -> (Vec<f64>, Element) {
        let (a, b) = (0.4, 0.2);
        let corner = [(0., 0.), (a, 0.), (a, b), (0., b)];
        let mut p: Vec<(f64, f64)> = corner.to_vec();
        for k in 0..4 {
            let (u, v) = (corner[k], corner[(k + 1) % 4]);
            p.push((0.5 * (u.0 + v.0), 0.5 * (u.1 + v.1)));
        }
        let mut x = vec![0.; COORDINATES];
        for (n, (px, py)) in p.into_iter().enumerate() {
            x[9 * n] = px;
            x[9 * n + 1] = py;
            x[9 * n + 5] = 1.;
        }
        let e = new(&x, layers, alpha, 0., Method::ContInt).unwrap();
        (x, e)
    }

    fn layer(t: f64) -> Layer {
        Layer {
            thickness: t,
            angle: 0.,
            material: Material::isotropic(1000., 1e7, 0.3).unwrap(),
        }
    }

    #[test]
    fn derivatives_match_finite_differences() {
        let kit = Shell3833 { thickness: 0.03 };
        let slab = Slab {
            thickness: 0.01,
            zoffset: 0.004,
        };
        let (xi, eta, zeta, h) = (0.3, -0.4, 0.2, 1e-6);
        let at = |a: f64, b: f64, c: f64| kit.shape(a, b, c, slab);
        let s = at(xi, eta, zeta);
        for dir in 0..3 {
            let mut hi = [xi, eta, zeta];
            let mut lo = hi;
            hi[dir] += h;
            lo[dir] -= h;
            let (p, m) = (at(hi[0], hi[1], hi[2]), at(lo[0], lo[1], lo[2]));
            for i in 0..24 {
                let fd = (p.s[i] - m.s[i]) / (2. * h);
                assert!((fd - s.d[i][dir]).abs() < 1e-6, "shape {i} direction {dir}");
            }
        }
    }

    #[test]
    fn the_position_functions_interpolate_the_nodes() {
        let nodes = [
            (-1., -1.),
            (1., -1.),
            (1., 1.),
            (-1., 1.),
            (0., -1.),
            (1., 0.),
            (0., 1.),
            (-1., 0.),
        ];
        for (k, (xi, eta)) in nodes.into_iter().enumerate() {
            let (n, _, _) = midsurface(xi, eta);
            for (j, v) in n.iter().enumerate() {
                assert!((v - f64::from(u8::from(j == k))).abs() < 1e-15, "{k} {j}");
            }
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        let (x, mut e) = plate(&[layer(0.01), layer(0.01)], 0.);
        let f = e.internal_forces(&x, &[0.; COORDINATES]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        let g = e.gravity_forces([0., 0., -1.]);
        let weight: f64 = (0..8).map(|n| g[9 * n + 2]).sum();
        assert!((weight + 1000. * 0.4 * 0.2 * 0.02).abs() < 1e-9);
        assert_eq!(e.krm(1., 0., 0.).unwrap().len(), 72 * 72);
    }

    #[test]
    fn rejects_bad_input_and_a_jacobian_before_forces() {
        let (x, mut e) = plate(&[layer(0.02)], 0.);
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x.clone();
        bad[3] = f64::NAN;
        assert_eq!(
            e.internal_forces(&bad, &[0.; COORDINATES]),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            e.internal_forces(&x[..71], &[0.; 71]),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            new(&x[..71], &[layer(0.02)], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, &[layer(-1.)], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        assert_eq!(
            new(&x, &[], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        assert_eq!(
            new(&x, &[layer(0.02)], -1., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        // A thickness gradient that points downwards gives a negative Jacobian.
        let mut flipped = x.clone();
        for n in 0..8 {
            flipped[9 * n + 5] = -1.;
        }
        assert_eq!(
            new(&flipped, &[layer(0.02)], 0., 0., Method::ContInt).err(),
            Some(Error::InvalidGeometry)
        );
    }
}
