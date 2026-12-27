//! ANCF beam `ChElementBeamANCF_3333`: three nodes A, B and the mid node C with the position and two
//! position gradients (along the cross-section directions y and z) each (27 coordinates, 9 shape
//! functions), a rectangular cross section and the material [`crate::beam_ancf::MaterialBeamAncf`].
//!
//! Units: metres, kilograms, seconds, pascals. The coordinates of an element are, node by node, the
//! position and the two gradients (nine values per node). The axis shape functions are quadratic
//! Lagrange polynomials with the nodes A at `xi = -1`, B at `xi = 1` and C at `xi = 0`; the
//! cross-section coordinates `eta` and `zeta` in `[-1, 1]` are scaled by the thicknesses. The strain
//! and stress vectors are ordered `(xx, yy, zz, yz, xz, xy)`.
//!
//! The internal forces use a 3 x 2 x 2 rule for the part of the material without the Poisson effect and a
//! 3 x 1 x 1 rule for the part with it; the mass matrix uses 5 x 2 x 2 points. Both internal force styles of
//! Chrono (`ContInt` and `PreInt`) sum over the same points and agree to rounding. The Chrono
//! behaviour that this port changes or keeps is listed in [`crate::beam_ancf`].

use crate::ancf_core::solid::{Kit, Shape, Slab};
pub use crate::ancf_core::solid::{Method, Solid};
pub use crate::ancf_core::Error;
pub use crate::beam_ancf::{BuiltBeam, MaterialBeamAncf, Segment};
use std::sync::Arc;

/// An ANCF beam element `ChElementBeamANCF_3333`.
pub type Element = Solid;
/// Dense mesh of `ChElementBeamANCF_3333` elements (nine coordinates per node).
pub type Mesh = crate::ancf_core::solid::Mesh;

#[derive(Debug)]
struct Beam3333 {
    thick_y: f64,
    thick_z: f64,
}

impl Kit for Beam3333 {
    fn shape_count(&self) -> usize {
        9
    }

    fn nodes(&self) -> usize {
        3
    }

    fn shape(&self, xi: f64, eta: f64, zeta: f64, _slab: Slab) -> Shape {
        let (b, c) = (self.thick_y, self.thick_z);
        let x2 = xi * xi;
        let s = vec![
            0.5 * (x2 - xi),
            0.25 * b * eta * (x2 - xi),
            0.25 * c * zeta * (x2 - xi),
            0.5 * (x2 + xi),
            0.25 * b * eta * (x2 + xi),
            0.25 * c * zeta * (x2 + xi),
            1. - x2,
            0.5 * b * eta * (1. - x2),
            0.5 * c * zeta * (1. - x2),
        ];
        let dxi = [
            xi - 0.5,
            0.25 * b * eta * (2. * xi - 1.),
            0.25 * c * zeta * (2. * xi - 1.),
            xi + 0.5,
            0.25 * b * eta * (2. * xi + 1.),
            0.25 * c * zeta * (2. * xi + 1.),
            -2. * xi,
            -b * eta * xi,
            -c * zeta * xi,
        ];
        let deta = [
            0.,
            0.25 * b * (x2 - xi),
            0.,
            0.,
            0.25 * b * (x2 + xi),
            0.,
            0.,
            0.5 * b * (1. - x2),
            0.,
        ];
        let dzeta = [
            0.,
            0.,
            0.25 * c * (x2 - xi),
            0.,
            0.,
            0.25 * c * (x2 + xi),
            0.,
            0.,
            0.5 * c * (1. - x2),
        ];
        Shape {
            s,
            d: (0..9).map(|i| [dxi[i], deta[i], dzeta[i]]).collect(),
        }
    }
}

/// Create an element.
///
/// `reference` holds the 27 reference coordinates, `thick_y` and `thick_z` the cross-section sizes,
/// `alpha` the structural damping coefficient in seconds (not negative) and `method` selects Chrono's
/// internal force style. Chrono's `SetDimensions` also takes the element length, which no result
/// depends on: set it with [`Solid::with_lengths`](crate::ancf_core::solid::Solid::with_lengths).
pub fn new(
    reference: &[f64],
    thickness: [f64; 2],
    material: &MaterialBeamAncf,
    alpha: f64,
    method: Method,
) -> Result<Element, Error> {
    if !thickness.iter().all(|d| d.is_finite() && *d > 0.) {
        return Err(Error::InvalidGeometry);
    }
    let kit = Arc::new(Beam3333 {
        thick_y: thickness[0],
        thick_z: thickness[1],
    });
    crate::beam_ancf::assemble(kit, reference, material, alpha, method, 5)
        .map(|e| e.with_dimensions([0., thickness[0], thickness[1]]))
}

/// `ChBuilderBeamANCF_3333::BuildBeam`: `n` elements from `a` to `b` (m) in the mixed mesh `mesh` on new xyzDD nodes,
/// in the order of the builder: the node at `a`, then for each element its middle node at `a + (b - a) (i - 1/2) / n`
/// and its end node at `a + (b - a) i / n`. Every node takes the gradients `direction` and `curvature`, each normalized
/// as `ChVector3::Normalize` does; the elements have the cross section `height` x `width` (m), the material
/// `material`, the damping `alpha` (s) and the style `method` (no result depends on the length of `SetDimensions`,
/// see [`new`]). The mesh gravity stands in for the builder's gravity switch and `fix_first` fixes the node at
/// `a`. A refusal leaves the mesh unchanged.
#[allow(clippy::too_many_arguments)]
pub fn build_beam(
    mesh: &mut crate::fea::step::Mesh,
    material: &MaterialBeamAncf,
    segment: Segment,
    [height, width]: [f64; 2],
    [direction, curvature]: [crate::math::Vec3; 2],
    alpha: f64,
    method: Method,
) -> Result<BuiltBeam, Error> {
    let material = *material;
    crate::beam_ancf::build_segment(
        mesh,
        segment,
        &[direction, curvature],
        true,
        move |reference, _| new(reference, [height, width], &material, alpha, method),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> MaterialBeamAncf {
        MaterialBeamAncf::isotropic(1000., 1e7, 0.3, 0.83, 0.83).unwrap()
    }

    fn straight(len: f64) -> Vec<f64> {
        let mut x = vec![0.; 27];
        for (n, px) in [0., len, 0.5 * len].into_iter().enumerate() {
            x[9 * n] = px;
            x[9 * n + 4] = 1.;
            x[9 * n + 8] = 1.;
        }
        x
    }

    #[test]
    fn derivatives_match_finite_differences() {
        let kit = Beam3333 {
            thick_y: 0.05,
            thick_z: 0.03,
        };
        let slab = Slab {
            thickness: 0.,
            zoffset: 0.,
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
            for i in 0..9 {
                let fd = (p.s[i] - m.s[i]) / (2. * h);
                assert!((fd - s.d[i][dir]).abs() < 1e-6, "shape {i} direction {dir}");
            }
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        let x = straight(0.8);
        let mut e = new(&x, [0.05, 0.03], &steel(), 0., Method::ContInt).unwrap();
        let f = e.internal_forces(&x, &[0.; 27]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        let g = e.gravity_forces([0., 0., -1.]);
        let weight: f64 = [0, 3, 6].iter().map(|i| g[3 * i + 2]).sum();
        assert!((weight + 1000. * 0.8 * 0.05 * 0.03).abs() < 1e-9);
        assert_eq!(e.krm(1., 0., 0.).unwrap().len(), 27 * 27);
    }

    #[test]
    fn rejects_bad_input_and_a_jacobian_before_forces() {
        let x = straight(0.8);
        let mut e = new(&x, [0.05, 0.03], &steel(), 0., Method::PreInt).unwrap();
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x.clone();
        bad[4] = f64::NAN;
        assert_eq!(e.internal_forces(&bad, &[0.; 27]), Err(Error::InvalidInput));
        let m = steel();
        assert_eq!(
            new(&x[..26], [0.05, 0.03], &m, 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, [0., 0.03], &m, 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, [0.05, 0.03], &m, f64::NAN, Method::PreInt).err(),
            Some(Error::InvalidMaterial)
        );
        let mut flipped = x.clone();
        flipped[9] = -0.8;
        flipped[18] = -0.4;
        assert_eq!(
            new(&flipped, [0.05, 0.03], &m, 0., Method::ContInt).err(),
            Some(Error::InvalidGeometry)
        );
    }
}
