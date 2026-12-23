//! ANCF beam `ChElementBeamANCF_3243`: two nodes with the position and three position gradients each
//! (24 coordinates, 8 shape functions), a rectangular cross section and the material
//! [`crate::beam_ancf::MaterialBeamAncf`].
//!
//! Units: metres, kilograms, seconds, pascals. The coordinates of an element are, node by node, the
//! position and the gradients along the beam axis, the cross-section direction y and z (twelve values per
//! node). The strain and stress vectors are ordered `(xx, yy, zz, yz, xz, xy)`.
//!
//! The axis shape functions are cubic Hermite polynomials; the cross-section coordinates `eta` and `zeta`
//! in `[-1, 1]` are scaled by the thicknesses. The internal forces use a 3 x 2 x 2 rule for the part of the
//! material without the Poisson effect and a 3 x 1 x 1 rule for the part with it; the mass matrix uses
//! 6 x 2 x 2 points. Both internal force styles of Chrono (`ContInt` and `PreInt`) sum over the same
//! points and agree to rounding. The Chrono behaviour that this port changes or keeps is listed in
//! [`crate::beam_ancf`].

use crate::ancf_core::solid::{Kit, Shape, Slab};
pub use crate::ancf_core::solid::{Method, Solid};
pub use crate::ancf_core::Error;
pub use crate::beam_ancf::MaterialBeamAncf;
use std::sync::Arc;

/// An ANCF beam element `ChElementBeamANCF_3243`.
pub type Element = Solid;
/// Dense mesh of `ChElementBeamANCF_3243` elements (twelve coordinates per node).
pub type Mesh = crate::ancf_core::solid::Mesh;

#[derive(Debug)]
struct Beam3243 {
    len_x: f64,
    thick_y: f64,
    thick_z: f64,
}

impl Kit for Beam3243 {
    fn shape_count(&self) -> usize {
        8
    }

    fn nodes(&self) -> usize {
        2
    }

    fn shape(&self, xi: f64, eta: f64, zeta: f64, _slab: Slab) -> Shape {
        let (a, b, c) = (self.len_x, self.thick_y, self.thick_z);
        let s = vec![
            0.25 * (xi * xi * xi - 3. * xi + 2.),
            0.125 * a * (xi * xi * xi - xi * xi - xi + 1.),
            0.25 * b * eta * (1. - xi),
            0.25 * c * zeta * (1. - xi),
            0.25 * (-xi * xi * xi + 3. * xi + 2.),
            0.125 * a * (xi * xi * xi + xi * xi - xi - 1.),
            0.25 * b * eta * (1. + xi),
            0.25 * c * zeta * (1. + xi),
        ];
        let dxi = [
            0.75 * (xi * xi - 1.),
            0.125 * a * (3. * xi * xi - 2. * xi - 1.),
            -0.25 * b * eta,
            -0.25 * c * zeta,
            0.75 * (-xi * xi + 1.),
            0.125 * a * (3. * xi * xi + 2. * xi - 1.),
            0.25 * b * eta,
            0.25 * c * zeta,
        ];
        let deta = [
            0.,
            0.,
            0.25 * b * (1. - xi),
            0.,
            0.,
            0.,
            0.25 * b * (1. + xi),
            0.,
        ];
        let dzeta = [
            0.,
            0.,
            0.,
            0.25 * c * (1. - xi),
            0.,
            0.,
            0.,
            0.25 * c * (1. + xi),
        ];
        Shape {
            s,
            d: (0..8).map(|i| [dxi[i], deta[i], dzeta[i]]).collect(),
        }
    }
}

/// Create an element.
///
/// `reference` holds the 24 reference coordinates, `len_x` is the element length (the axis shape functions
/// scale the end gradients with it), `thick_y` and `thick_z` the cross-section sizes, `alpha` the structural
/// damping coefficient in seconds (not negative) and `method` selects Chrono's internal force style.
pub fn new(
    reference: &[f64],
    dimensions: [f64; 3],
    material: &MaterialBeamAncf,
    alpha: f64,
    method: Method,
) -> Result<Element, Error> {
    if !dimensions.iter().all(|d| d.is_finite() && *d > 0.) {
        return Err(Error::InvalidGeometry);
    }
    let kit = Arc::new(Beam3243 {
        len_x: dimensions[0],
        thick_y: dimensions[1],
        thick_z: dimensions[2],
    });
    crate::beam_ancf::assemble(kit, reference, material, alpha, method, 6)
}

/// The nodes and elements of a beam built by [`build_beam`], in order along the beam.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BuiltBeam {
    pub nodes: Vec<usize>,
    pub elements: Vec<usize>,
}

/// The most elements of one built beam.
pub const MAX_BUILT_ELEMENTS: usize = 4096;

/// `ChBuilderBeamANCF_3243::BuildBeam`: `n` elements from `a` to `b` (m) in the mixed mesh `mesh`, on `n + 1` new xyzDDD
/// nodes at `a + (b - a) i / n` whose gradients are the three directions `directions` (u, v, w), each normalized as
/// `ChVector3::Normalize` does; every element has the length `|b - a| / n`, the cross section `height` x `width` (m),
/// the material `material`, the structural damping `alpha` (s) and the internal force style `method`. The mesh feels
/// its own gravity, as `SetAutomaticGravity(true)`; the builder's gravity switch has no counterpart. The node at `a` is
/// fixed when `fix_first` is set (`GetLastBeamNodes().front()->SetFixed(true)`). A refusal (no element, more than [`MAX_BUILT_ELEMENTS`], non-finite input, a bad section or a full mesh)
/// leaves the mesh unchanged.
#[allow(clippy::too_many_arguments)]
pub fn build_beam(
    mesh: &mut crate::fea::step::Mesh,
    material: &MaterialBeamAncf,
    n: usize,
    a: crate::math::Vec3,
    b: crate::math::Vec3,
    [height, width]: [f64; 2],
    directions: [crate::math::Vec3; 3],
    alpha: f64,
    method: Method,
    fix_first: bool,
) -> Result<BuiltBeam, Error> {
    use crate::{ancf_core::chrono_normalized, fea::step::Element as MeshElement};
    let finite = a.is_finite() && b.is_finite() && directions.iter().all(|d| d.is_finite());
    if n == 0 || n > MAX_BUILT_ELEMENTS || !finite {
        return Err(Error::InvalidInput);
    }
    let [u, v, w] = directions.map(chrono_normalized);
    let length = (b - a).norm_squared().sqrt();
    let mut next = mesh.clone();
    let mut built = BuiltBeam {
        nodes: Vec::with_capacity(n + 1),
        elements: Vec::with_capacity(n),
    };
    for i in 0..=n {
        let p = if i == 0 {
            a
        } else {
            a + (b - a) * (i as f64 / n as f64)
        };
        let x = [p, u, v, w]
            .iter()
            .flat_map(|q| [q.x, q.y, q.z])
            .collect::<Vec<_>>();
        built
            .nodes
            .push(next.add_node(&x, &[0.; 12], fix_first && i == 0)?);
        if i > 0 {
            let ids = [built.nodes[i - 1], built.nodes[i]];
            let reference = next.gather(&ids)?;
            let element = new(
                &reference,
                [length / n as f64, height, width],
                material,
                alpha,
                method,
            )?;
            built
                .elements
                .push(next.add_element(&ids, MeshElement::Solid(Box::new(element)))?);
        }
    }
    *mesh = next;
    Ok(built)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> MaterialBeamAncf {
        MaterialBeamAncf::isotropic(1000., 1e7, 0.3, 0.83, 0.83).unwrap()
    }

    fn straight(len: f64) -> Vec<f64> {
        let mut x = vec![0.; 24];
        for (n, px) in [0., len].into_iter().enumerate() {
            x[12 * n] = px;
            x[12 * n + 3] = 1.;
            x[12 * n + 7] = 1.;
            x[12 * n + 11] = 1.;
        }
        x
    }

    #[test]
    fn derivatives_match_finite_differences() {
        let kit = Beam3243 {
            len_x: 0.8,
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
            for i in 0..8 {
                let fd = (p.s[i] - m.s[i]) / (2. * h);
                assert!((fd - s.d[i][dir]).abs() < 1e-6, "shape {i} direction {dir}");
            }
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        let x = straight(0.8);
        let mut e = new(&x, [0.8, 0.05, 0.03], &steel(), 0., Method::ContInt).unwrap();
        let f = e.internal_forces(&x, &[0.; 24]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        let g = e.gravity_forces([0., 0., -1.]);
        let weight: f64 = [0, 4].iter().map(|i| g[3 * i + 2]).sum();
        assert!((weight + 1000. * 0.8 * 0.05 * 0.03).abs() < 1e-9);
        assert_eq!(e.krm(1., 0., 0.).unwrap().len(), 24 * 24);
    }

    #[test]
    fn rejects_bad_input_and_a_jacobian_before_forces() {
        let x = straight(0.8);
        let mut e = new(&x, [0.8, 0.05, 0.03], &steel(), 0., Method::PreInt).unwrap();
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x.clone();
        bad[3] = f64::NAN;
        assert_eq!(e.internal_forces(&bad, &[0.; 24]), Err(Error::InvalidInput));
        let m = steel();
        assert_eq!(
            new(&x[..23], [0.8, 0.05, 0.03], &m, 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, [0., 0.05, 0.03], &m, 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, [0.8, 0.05, 0.03], &m, -1., Method::PreInt).err(),
            Some(Error::InvalidMaterial)
        );
        // A reversed beam axis has a negative Jacobian.
        let mut flipped = x.clone();
        flipped[12] = -0.8;
        assert_eq!(
            new(&flipped, [0.8, 0.05, 0.03], &m, 0., Method::ContInt).err(),
            Some(Error::InvalidGeometry)
        );
    }
}
