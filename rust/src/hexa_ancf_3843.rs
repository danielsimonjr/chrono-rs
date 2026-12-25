//! ANCF brick `ChElementHexaANCF_3843`: eight nodes with the position and three position gradients
//! each (96 coordinates, 32 shape functions) and the material [`crate::hexa_ancf::MaterialHexaAncf`].
//!
//! Units: metres, kilograms, seconds, pascals. The nodes A, B, C, D of the bottom layer and E, F, G, H of
//! the top layer are numbered counter-clockwise: A at `(xi, eta, zeta) = (-1, -1, -1)`, B at
//! `(1, -1, -1)`, C at `(1, 1, -1)`, D at `(-1, 1, -1)` and E, F, G, H above them. The coordinates of an
//! element are, node by node, the position and the gradients along the reference axes x, y and z (twelve
//! values per node). The strain and stress vectors are ordered `(xx, yy, zz, yz, xz, xy)`.
//!
//! The shape functions of the gradient coordinates scale with the element lengths, which Chrono passes to
//! `SetDimensions`; they are an argument of [`new`]. The internal forces and the mass matrix use a
//! 4 x 4 x 4 Gauss rule. Both internal force styles of Chrono (`ContInt` and `PreInt`) sum over the same
//! points and agree to rounding.
//!
//! The element is a [`Solid`] of the shared evaluator of `crate::ancf_core::solid`.
//!
//! Chrono quirk that is reproduced as compiled: a damping coefficient whose magnitude is not above `1e-10`
//! switches the damping off in the internal forces and in the continuous-integration Jacobian, but the
//! pre-integration Jacobian keeps it (`ChElementHexaANCF_3843.cpp:2245` against `:1409`), so its damping
//! matrix is not zero.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::{
    accumulate_mass, columns, reference_determinant, tensor_rule, Engine, Group, Kit, Section,
    Shape, Slab,
};
pub use crate::ancf_core::solid::{Method, Solid};
pub use crate::ancf_core::Error;
pub use crate::hexa_ancf::MaterialHexaAncf;
use std::sync::Arc;

/// An ANCF brick element `ChElementHexaANCF_3843`.
pub type Element = Solid;
/// Dense mesh of `ChElementHexaANCF_3843` elements (twelve coordinates per node).
pub type Mesh = crate::ancf_core::solid::Mesh;

const COORDINATES: usize = 96;
const RULE: [usize; 3] = [4, 4, 4];

#[derive(Debug)]
struct Hexa3843 {
    lengths: [f64; 3],
}

/// The 32 shape functions and their derivatives with respect to `xi`, `eta` and `zeta`, in the order
/// of the nodes A to H with the position and the gradients along x, y and z of each. They are the
/// expressions of `Calc_Sxi_compact` and the three derivative functions of the Chrono class.
#[allow(clippy::type_complexity)]
fn values(
    [lx, ly, lz]: [f64; 3],
    xi: f64,
    eta: f64,
    zeta: f64,
) -> ([f64; 32], [f64; 32], [f64; 32], [f64; 32]) {
    let s: [f64; 32] = [
        0.0625
            * (zeta - 1.)
            * (xi - 1.)
            * (eta - 1.)
            * (eta * eta + eta + xi * xi + xi + zeta * zeta + zeta - 2.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta - 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta - 1.) * (xi - 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi - 1.) * (eta - 1.),
        -0.0625
            * (zeta - 1.)
            * (xi + 1.)
            * (eta - 1.)
            * (eta * eta + eta + xi * xi - xi + zeta * zeta + zeta - 2.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta - 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta - 1.) * (xi + 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi + 1.) * (eta - 1.),
        0.0625
            * (zeta - 1.)
            * (xi + 1.)
            * (eta + 1.)
            * (eta * eta - eta + xi * xi - xi + zeta * zeta + zeta - 2.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta - 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta - 1.) * (xi + 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi + 1.) * (eta + 1.),
        -0.0625
            * (zeta - 1.)
            * (xi - 1.)
            * (eta + 1.)
            * (eta * eta - eta + xi * xi + xi + zeta * zeta + zeta - 2.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta - 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta - 1.) * (xi - 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi - 1.) * (eta + 1.),
        -0.0625
            * (zeta + 1.)
            * (xi - 1.)
            * (eta - 1.)
            * (eta * eta + eta + xi * xi + xi + zeta * zeta - zeta - 2.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta + 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta + 1.) * (xi - 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi - 1.) * (eta - 1.),
        0.0625
            * (zeta + 1.)
            * (xi + 1.)
            * (eta - 1.)
            * (eta * eta + eta + xi * xi - xi + zeta * zeta - zeta - 2.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta + 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta + 1.) * (xi + 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi + 1.) * (eta - 1.),
        -0.0625
            * (zeta + 1.)
            * (xi + 1.)
            * (eta + 1.)
            * (eta * eta - eta + xi * xi - xi + zeta * zeta - zeta - 2.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta + 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta + 1.) * (xi + 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi + 1.) * (eta + 1.),
        0.0625
            * (zeta + 1.)
            * (xi - 1.)
            * (eta + 1.)
            * (eta * eta - eta + xi * xi + xi + zeta * zeta - zeta - 2.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta + 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta + 1.) * (xi - 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi - 1.) * (eta + 1.),
    ];
    let dxi: [f64; 32] = [
        0.0625
            * (zeta - 1.)
            * (eta - 1.)
            * (eta * eta + eta + 3. * xi * xi + zeta * zeta + zeta - 3.),
        0.03125 * lx * (3. * xi + 1.) * (xi - 1.) * (zeta - 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta - 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (eta - 1.),
        -0.0625
            * (zeta - 1.)
            * (eta - 1.)
            * (eta * eta + eta + 3. * xi * xi + zeta * zeta + zeta - 3.),
        0.03125 * lx * (xi + 1.) * (3. * xi - 1.) * (zeta - 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta - 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (eta - 1.),
        0.0625
            * (zeta - 1.)
            * (eta + 1.)
            * (eta * eta - eta + 3. * xi * xi + zeta * zeta + zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (3. * xi - 1.) * (zeta - 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta - 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (eta + 1.),
        -0.0625
            * (zeta - 1.)
            * (eta + 1.)
            * (eta * eta - eta + 3. * xi * xi + zeta * zeta + zeta - 3.),
        -0.03125 * lx * (3. * xi + 1.) * (xi - 1.) * (zeta - 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta - 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (eta + 1.),
        -0.0625
            * (zeta + 1.)
            * (eta - 1.)
            * (eta * eta + eta + 3. * xi * xi + zeta * zeta - zeta - 3.),
        -0.03125 * lx * (3. * xi + 1.) * (xi - 1.) * (zeta + 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta + 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (eta - 1.),
        0.0625
            * (zeta + 1.)
            * (eta - 1.)
            * (eta * eta + eta + 3. * xi * xi + zeta * zeta - zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (3. * xi - 1.) * (zeta + 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (zeta + 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (eta - 1.),
        -0.0625
            * (zeta + 1.)
            * (eta + 1.)
            * (eta * eta - eta + 3. * xi * xi + zeta * zeta - zeta - 3.),
        0.03125 * lx * (xi + 1.) * (3. * xi - 1.) * (zeta + 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta + 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (eta + 1.),
        0.0625
            * (zeta + 1.)
            * (eta + 1.)
            * (eta * eta - eta + 3. * xi * xi + zeta * zeta - zeta - 3.),
        0.03125 * lx * (3. * xi + 1.) * (xi - 1.) * (zeta + 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (zeta + 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (eta + 1.),
    ];
    let deta: [f64; 32] = [
        0.0625
            * (zeta - 1.)
            * (xi - 1.)
            * (3. * eta * eta + xi * xi + xi + zeta * zeta + zeta - 3.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta - 1.),
        0.03125 * ly * (3. * eta + 1.) * (eta - 1.) * (zeta - 1.) * (xi - 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi - 1.),
        -0.0625
            * (zeta - 1.)
            * (xi + 1.)
            * (3. * eta * eta + xi * xi - xi + zeta * zeta + zeta - 3.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta - 1.),
        -0.03125 * ly * (3. * eta + 1.) * (eta - 1.) * (zeta - 1.) * (xi + 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi + 1.),
        0.0625
            * (zeta - 1.)
            * (xi + 1.)
            * (3. * eta * eta + xi * xi - xi + zeta * zeta + zeta - 3.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta - 1.),
        -0.03125 * ly * (eta + 1.) * (3. * eta - 1.) * (zeta - 1.) * (xi + 1.),
        0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi + 1.),
        -0.0625
            * (zeta - 1.)
            * (xi - 1.)
            * (3. * eta * eta + xi * xi + xi + zeta * zeta + zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta - 1.),
        0.03125 * ly * (eta + 1.) * (3. * eta - 1.) * (zeta - 1.) * (xi - 1.),
        -0.03125 * lz * (zeta + 1.) * (zeta - 1.) * (zeta - 1.) * (xi - 1.),
        -0.0625
            * (zeta + 1.)
            * (xi - 1.)
            * (3. * eta * eta + xi * xi + xi + zeta * zeta - zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta + 1.),
        -0.03125 * ly * (3. * eta + 1.) * (eta - 1.) * (zeta + 1.) * (xi - 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi - 1.),
        0.0625
            * (zeta + 1.)
            * (xi + 1.)
            * (3. * eta * eta + xi * xi - xi + zeta * zeta - zeta - 3.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta + 1.),
        0.03125 * ly * (3. * eta + 1.) * (eta - 1.) * (zeta + 1.) * (xi + 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi + 1.),
        -0.0625
            * (zeta + 1.)
            * (xi + 1.)
            * (3. * eta * eta + xi * xi - xi + zeta * zeta - zeta - 3.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (zeta + 1.),
        0.03125 * ly * (eta + 1.) * (3. * eta - 1.) * (zeta + 1.) * (xi + 1.),
        0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi + 1.),
        0.0625
            * (zeta + 1.)
            * (xi - 1.)
            * (3. * eta * eta + xi * xi + xi + zeta * zeta - zeta - 3.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (zeta + 1.),
        -0.03125 * ly * (eta + 1.) * (3. * eta - 1.) * (zeta + 1.) * (xi - 1.),
        -0.03125 * lz * (zeta - 1.) * (zeta + 1.) * (zeta + 1.) * (xi - 1.),
    ];
    let dzeta: [f64; 32] = [
        0.0625 * (xi - 1.) * (eta - 1.) * (eta * eta + eta + xi * xi + xi + 3. * zeta * zeta - 3.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi - 1.),
        0.03125 * lz * (3. * zeta + 1.) * (zeta - 1.) * (xi - 1.) * (eta - 1.),
        -0.0625 * (xi + 1.) * (eta - 1.) * (eta * eta + eta + xi * xi - xi + 3. * zeta * zeta - 3.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi + 1.),
        -0.03125 * lz * (3. * zeta + 1.) * (zeta - 1.) * (xi + 1.) * (eta - 1.),
        0.0625 * (xi + 1.) * (eta + 1.) * (eta * eta - eta + xi * xi - xi + 3. * zeta * zeta - 3.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi + 1.),
        0.03125 * lz * (3. * zeta + 1.) * (zeta - 1.) * (xi + 1.) * (eta + 1.),
        -0.0625 * (xi - 1.) * (eta + 1.) * (eta * eta - eta + xi * xi + xi + 3. * zeta * zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi - 1.),
        -0.03125 * lz * (3. * zeta + 1.) * (zeta - 1.) * (xi - 1.) * (eta + 1.),
        -0.0625 * (xi - 1.) * (eta - 1.) * (eta * eta + eta + xi * xi + xi + 3. * zeta * zeta - 3.),
        -0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta - 1.),
        -0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi - 1.),
        0.03125 * lz * (zeta + 1.) * (3. * zeta - 1.) * (xi - 1.) * (eta - 1.),
        0.0625 * (xi + 1.) * (eta - 1.) * (eta * eta + eta + xi * xi - xi + 3. * zeta * zeta - 3.),
        -0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta - 1.),
        0.03125 * ly * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi + 1.),
        -0.03125 * lz * (zeta + 1.) * (3. * zeta - 1.) * (xi + 1.) * (eta - 1.),
        -0.0625 * (xi + 1.) * (eta + 1.) * (eta * eta - eta + xi * xi - xi + 3. * zeta * zeta - 3.),
        0.03125 * lx * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta + 1.),
        0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi + 1.),
        0.03125 * lz * (zeta + 1.) * (3. * zeta - 1.) * (xi + 1.) * (eta + 1.),
        0.0625 * (xi - 1.) * (eta + 1.) * (eta * eta - eta + xi * xi + xi + 3. * zeta * zeta - 3.),
        0.03125 * lx * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta + 1.),
        -0.03125 * ly * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi - 1.),
        -0.03125 * lz * (zeta + 1.) * (3. * zeta - 1.) * (xi - 1.) * (eta + 1.),
    ];
    (s, dxi, deta, dzeta)
}

impl Kit for Hexa3843 {
    fn shape_count(&self) -> usize {
        32
    }

    fn nodes(&self) -> usize {
        8
    }

    fn shape(&self, xi: f64, eta: f64, zeta: f64, _slab: Slab) -> Shape {
        let (s, dxi, deta, dzeta) = values(self.lengths, xi, eta, zeta);
        Shape {
            s: s.to_vec(),
            d: (0..32).map(|i| [dxi[i], deta[i], dzeta[i]]).collect(),
        }
    }
}

/// Create an element.
///
/// `reference` holds the 96 reference coordinates, `lengths` are the element sizes along x, y and z
/// (`SetDimensions`: the gradient shape functions scale with them), `alpha` is the structural damping
/// coefficient in seconds (not negative) and `method` selects Chrono's internal force style.
pub fn new(
    reference: &[f64],
    lengths: [f64; 3],
    material: &MaterialHexaAncf,
    alpha: f64,
    method: Method,
) -> Result<Element, Error> {
    if reference.len() != COORDINATES
        || !reference.iter().all(|v| v.is_finite())
        || !lengths.iter().all(|l| l.is_finite() && *l > 0.)
    {
        return Err(Error::InvalidGeometry);
    }
    if !alpha.is_finite() || alpha < 0. {
        return Err(Error::InvalidMaterial);
    }
    let kit = Arc::new(Hexa3843 { lengths });
    let ebar0 = columns(reference);
    let slab = Slab {
        thickness: 0.,
        zoffset: 0.,
    };
    let rule = tensor_rule(RULE)?;
    let d = *material.stiffness();
    let group = Group::new(d, &ebar0, &rule, |xi, eta, zeta| {
        kit.shape(xi, eta, zeta, slab)
    })?;
    let (mut mass, mut gravity) = (vec![0.; 32 * 32], vec![0.; 32]);
    for r in &rule {
        let sh = kit.shape(r[0], r[1], r[2], slab);
        let det = reference_determinant(&ebar0, &sh.d);
        if !det.is_finite() || det <= 0. {
            return Err(Error::InvalidGeometry);
        }
        accumulate_mass(
            &mut mass,
            &mut gravity,
            r[3] * material.density() * det,
            &sh.s,
        );
    }
    Solid::new(
        kit,
        Engine::new(32, alpha, vec![group])?,
        method,
        slab,
        vec![Section { slab, d }],
        ebar0,
        (mass, gravity),
        material.density(),
    )
    .map(|e| e.with_dimensions(lengths))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box `a x b x c` at the origin with the gradients along the axes.
    fn block(a: f64, b: f64, c: f64) -> Vec<f64> {
        let mut x = vec![0.; COORDINATES];
        let corners = [
            [0., 0., 0.],
            [a, 0., 0.],
            [a, b, 0.],
            [0., b, 0.],
            [0., 0., c],
            [a, 0., c],
            [a, b, c],
            [0., b, c],
        ];
        for (n, p) in corners.iter().enumerate() {
            x[12 * n..12 * n + 3].copy_from_slice(p);
            x[12 * n + 3] = 1.;
            x[12 * n + 7] = 1.;
            x[12 * n + 11] = 1.;
        }
        x
    }

    fn rubber() -> MaterialHexaAncf {
        MaterialHexaAncf::isotropic(1000., 1e7, 0.3).unwrap()
    }

    fn element(alpha: f64) -> (Vec<f64>, Element) {
        let x = block(0.4, 0.2, 0.1);
        let e = new(&x, [0.4, 0.2, 0.1], &rubber(), alpha, Method::ContInt).unwrap();
        (x, e)
    }

    #[test]
    fn derivatives_match_finite_differences() {
        let l = [0.4, 0.2, 0.1];
        let (xi, eta, zeta, h) = (0.3, -0.4, 0.2, 1e-6);
        let (_, dxi, deta, dzeta) = values(l, xi, eta, zeta);
        let s = |a: f64, b: f64, c: f64| values(l, a, b, c).0;
        let (p, m) = (s(xi + h, eta, zeta), s(xi - h, eta, zeta));
        let (q, n) = (s(xi, eta + h, zeta), s(xi, eta - h, zeta));
        let (r, t) = (s(xi, eta, zeta + h), s(xi, eta, zeta - h));
        for i in 0..32 {
            assert!(((p[i] - m[i]) / (2. * h) - dxi[i]).abs() < 1e-6, "xi {i}");
            assert!(((q[i] - n[i]) / (2. * h) - deta[i]).abs() < 1e-6, "eta {i}");
            assert!(
                ((r[i] - t[i]) / (2. * h) - dzeta[i]).abs() < 1e-6,
                "zeta {i}"
            );
        }
    }

    #[test]
    fn the_reference_coordinates_reproduce_the_block() {
        // r(xi, eta, zeta) = S e0 maps the normalised cube onto the box that the nodes span.
        let (x, e) = element(0.);
        for (xi, eta, zeta) in [
            (0., 0., 0.),
            (0.5, -0.3, 0.8),
            (-1., 1., -1.),
            (0.9, 0.2, 1.),
        ] {
            let p = e.point(&x, xi, eta, zeta).unwrap();
            let want = [0.2 * (xi + 1.), 0.1 * (eta + 1.), 0.05 * (zeta + 1.)];
            for c in 0..3 {
                assert!((p[c] - want[c]).abs() < 1e-14, "{xi} {eta} {zeta} {c}");
            }
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        let (x, mut e) = element(0.);
        let f = e.internal_forces(&x, &[0.; COORDINATES]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        let g = e.gravity_forces([0., 0., -1.]);
        let weight: f64 = (0..8).map(|n| g[12 * n + 2]).sum();
        assert!((weight + 1000. * 0.4 * 0.2 * 0.1).abs() < 1e-9);
        assert_eq!(e.krm(1., 0., 0.).unwrap().len(), COORDINATES * COORDINATES);
        assert_eq!(e.density(), 1000.);
    }

    #[test]
    fn uniform_stretch_has_the_analytic_strain_and_stress() {
        // x -> (1 + s) x: F = diag(1 + s, 1, 1), E_xx = s + s^2 / 2 and S = D E.
        let (x, mut e) = element(0.);
        let s = 0.05;
        let mut y = x.clone();
        for n in 0..8 {
            y[12 * n] *= 1. + s;
            y[12 * n + 3] *= 1. + s;
        }
        let strain = e.green_lagrange(&y, 0.2, -0.3, 0.4).unwrap();
        assert!((strain[0] - (s + 0.5 * s * s)).abs() < 1e-13);
        assert!(strain[1..].iter().all(|v| v.abs() < 1e-13));
        e.internal_forces(&y, &[0.; COORDINATES]).unwrap();
        let (stress, _) = e
            .pk2_stress(&y, &[0.; COORDINATES], 0, [0.2, -0.3, 0.4])
            .unwrap();
        let d = rubber();
        let exx = s + 0.5 * s * s;
        assert!((stress[0] - d.stiffness()[0][0] * exx).abs() < 1e-6);
        assert!((stress[4] - d.stiffness()[1][0] * exx).abs() < 1e-6);
    }

    #[test]
    fn rejects_bad_input_and_a_jacobian_before_forces() {
        let (x, mut e) = element(0.);
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x.clone();
        bad[5] = f64::NAN;
        assert_eq!(
            e.internal_forces(&bad, &[0.; COORDINATES]),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            e.internal_forces(&x[..95], &[0.; 95]),
            Err(Error::InvalidInput)
        );
        let make = |x: &[f64], l: [f64; 3], a: f64| new(x, l, &rubber(), a, Method::PreInt).err();
        let l = [0.4, 0.2, 0.1];
        assert_eq!(make(&x[..95], l, 0.), Some(Error::InvalidGeometry));
        assert_eq!(make(&bad, l, 0.), Some(Error::InvalidGeometry));
        assert_eq!(make(&x, [0., 0.2, 0.1], 0.), Some(Error::InvalidGeometry));
        assert_eq!(
            make(&x, [0.4, f64::NAN, 0.1], 0.),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(make(&x, l, -1e-3), Some(Error::InvalidMaterial));
        assert_eq!(make(&x, l, f64::INFINITY), Some(Error::InvalidMaterial));
        // Mirroring the block makes the reference Jacobian negative.
        let mut flipped = x.clone();
        for n in 0..8 {
            flipped[12 * n + 2] *= -1.;
            flipped[12 * n + 11] *= -1.;
        }
        assert_eq!(make(&flipped, l, 0.), Some(Error::InvalidGeometry));
        assert!(e.von_mises(&x, &[0.; COORDINATES], 1, [0.; 3]).is_err());
        assert!(e.load(&x[..12], [0.; 3], &[0.; 6], false).is_err());
    }
}
