//! Fully parameterised ANCF shell `ChElementShellANCF_3443`: four nodes with the
//! position and three slope vectors each (48 coordinates, 16 shape functions),
//! layers with a fibre angle (`ChMaterialShellANCF`, see
//! [`crate::shell_ancf::Material`]), structural damping and a midsurface offset.
//!
//! Units: metres, kilograms, seconds, pascals. The nodes A, B, C, D are numbered
//! counter-clockwise, A at `(xi, eta) = (-1, -1)`; the coordinates of an element
//! are, node by node, the position and the slope vectors `r_x`, `r_y`, `r_z`
//! (twelve values per node). The strain and stress vectors are ordered
//! `(xx, yy, zz, yz, xz, xy)`.
//!
//! The element is a [`Solid`] of the shared evaluator of `crate::ancf_core::solid`:
//! the internal forces use a 4 x 4 x 2 Gauss rule per layer, the mass matrix a
//! 7 x 7 x 3 rule. Both internal force styles of Chrono (`ContInt` and `PreInt`)
//! sum over the same points and agree to rounding.
//!
//! Chrono quirks that are reproduced as compiled:
//! - `ComputeMassMatrixAndGravityForce` (`ChElementShellANCF_3443.cpp:863` and `:867`) evaluates
//!   the determinant of the reference Jacobian with the offset of the bottom of the layer and the
//!   shape functions with the offset of the middle of the layer. The shape functions are
//!   correct for the layer position only with the bottom offset, so a laminate of two identical
//!   layers has another mass matrix and gravity force than the single layer of the summed thickness.
//! - A damping coefficient whose magnitude is not above `1e-10` switches the damping off in the
//!   internal forces and in the continuous-integration Jacobian, but the pre-integration Jacobian
//!   keeps it (`:2413`), so its damping matrix is not zero.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::{
    accumulate_mass, columns, reference_determinant, tensor_rule, Engine, Group, Kit, Section,
    Shape, Slab, Voigt,
};
pub use crate::ancf_core::solid::{Method, Solid};
pub use crate::ancf_core::Error;
pub use crate::shell_ancf::{Layer, Material};
use std::sync::Arc;

/// An ANCF shell element `ChElementShellANCF_3443`.
pub type Element = Solid;
/// Dense mesh of `ChElementShellANCF_3443` elements (twelve coordinates per node).
pub type Mesh = crate::ancf_core::solid::Mesh;

const FORCE_RULE: [usize; 3] = [4, 4, 2];
const MASS_RULE: [usize; 3] = [7, 7, 3];

#[derive(Debug)]
struct Shell3443 {
    len_x: f64,
    len_y: f64,
    thickness: f64,
}

impl Kit for Shell3443 {
    fn shape_count(&self) -> usize {
        16
    }

    fn nodes(&self) -> usize {
        4
    }

    fn shape(&self, xi: f64, eta: f64, zeta: f64, slab: Slab) -> Shape {
        let (a, b) = (self.len_x, self.len_y);
        let c = self.thickness - 2. * slab.zoffset - slab.thickness - slab.thickness * zeta;
        let s = vec![
            -0.125 * (xi - 1.) * (eta - 1.) * (eta * eta + eta + xi * xi + xi - 2.),
            -0.0625 * a * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta - 1.),
            -0.0625 * b * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi - 1.),
            -0.125 * (xi - 1.) * (eta - 1.) * c,
            0.125 * (xi + 1.) * (eta - 1.) * (eta * eta + eta + xi * xi - xi - 2.),
            -0.0625 * a * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta - 1.),
            0.0625 * b * (eta + 1.) * (eta - 1.) * (eta - 1.) * (xi + 1.),
            0.125 * (xi + 1.) * (eta - 1.) * c,
            -0.125 * (xi + 1.) * (eta + 1.) * (eta * eta - eta + xi * xi - xi - 2.),
            0.0625 * a * (xi - 1.) * (xi + 1.) * (xi + 1.) * (eta + 1.),
            0.0625 * b * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi + 1.),
            -0.125 * (xi + 1.) * (eta + 1.) * c,
            0.125 * (xi - 1.) * (eta + 1.) * (eta * eta - eta + xi * xi + xi - 2.),
            0.0625 * a * (xi + 1.) * (xi - 1.) * (xi - 1.) * (eta + 1.),
            -0.0625 * b * (eta - 1.) * (eta + 1.) * (eta + 1.) * (xi - 1.),
            0.125 * (xi - 1.) * (eta + 1.) * c,
        ];
        let dx = [
            -0.125 * (eta - 1.) * (eta * eta + eta + 3. * xi * xi - 3.),
            -0.0625 * a * (3. * xi + 1.) * (xi - 1.) * (eta - 1.),
            -0.0625 * b * (eta + 1.) * (eta - 1.) * (eta - 1.),
            -0.125 * (eta - 1.) * c,
            0.125 * (eta - 1.) * (eta * eta + eta + 3. * xi * xi - 3.),
            -0.0625 * a * (xi + 1.) * (3. * xi - 1.) * (eta - 1.),
            0.0625 * b * (eta + 1.) * (eta - 1.) * (eta - 1.),
            0.125 * (eta - 1.) * c,
            -0.125 * (eta + 1.) * (eta * eta - eta + 3. * xi * xi - 3.),
            0.0625 * a * (xi + 1.) * (3. * xi - 1.) * (eta + 1.),
            0.0625 * b * (eta - 1.) * (eta + 1.) * (eta + 1.),
            -0.125 * (eta + 1.) * c,
            0.125 * (eta + 1.) * (eta * eta - eta + 3. * xi * xi - 3.),
            0.0625 * a * (3. * xi + 1.) * (xi - 1.) * (eta + 1.),
            -0.0625 * b * (eta - 1.) * (eta + 1.) * (eta + 1.),
            0.125 * (eta + 1.) * c,
        ];
        let dy = [
            -0.125 * (xi - 1.) * (3. * eta * eta + xi * xi + xi - 3.),
            -0.0625 * a * (xi + 1.) * (xi - 1.) * (xi - 1.),
            -0.0625 * b * (3. * eta + 1.) * (eta - 1.) * (xi - 1.),
            -0.125 * (xi - 1.) * c,
            0.125 * (xi + 1.) * (3. * eta * eta + xi * xi - xi - 3.),
            -0.0625 * a * (xi - 1.) * (xi + 1.) * (xi + 1.),
            0.0625 * b * (3. * eta + 1.) * (eta - 1.) * (xi + 1.),
            0.125 * (xi + 1.) * c,
            -0.125 * (xi + 1.) * (3. * eta * eta + xi * xi - xi - 3.),
            0.0625 * a * (xi - 1.) * (xi + 1.) * (xi + 1.),
            0.0625 * b * (eta + 1.) * (3. * eta - 1.) * (xi + 1.),
            -0.125 * (xi + 1.) * c,
            0.125 * (xi - 1.) * (3. * eta * eta + xi * xi + xi - 3.),
            0.0625 * a * (xi + 1.) * (xi - 1.) * (xi - 1.),
            -0.0625 * b * (eta + 1.) * (3. * eta - 1.) * (xi - 1.),
            0.125 * (xi - 1.) * c,
        ];
        let t = slab.thickness;
        let mut dz = [0.; 16];
        dz[3] = 0.125 * t * (xi - 1.) * (eta - 1.);
        dz[7] = -0.125 * t * (xi + 1.) * (eta - 1.);
        dz[11] = 0.125 * t * (xi + 1.) * (eta + 1.);
        dz[15] = -0.125 * t * (xi - 1.) * (eta + 1.);
        Shape {
            s,
            d: (0..16).map(|i| [dx[i], dy[i], dz[i]]).collect(),
        }
    }
}

/// The matrix of elastic coefficients of `m` for the strain order `(xx, yy, zz, yz, xz, xy)`,
/// rotated by the fibre angle `theta` (`RotateReorderStiffnessMatrix`).
pub fn rotated_matrix(m: &[[f64; 6]; 6], theta: f64) -> Voigt {
    // ChMaterialShellANCF orders the strain (xx, yy, xy, zz, xz, yz).
    const ORDER: [usize; 6] = [0, 1, 3, 5, 4, 2];
    let d: Voigt = std::array::from_fn(|i| std::array::from_fn(|j| m[ORDER[i]][ORDER[j]]));
    let (s, c) = theta.sin_cos();
    let k: Voigt = [
        [c * c, s * s, 0., 0., 0., 2. * c * s],
        [s * s, c * c, 0., 0., 0., -2. * c * s],
        [0., 0., 1., 0., 0., 0.],
        [0., 0., 0., c, s, 0.],
        [0., 0., 0., -s, c, 0.],
        [-c * s, c * s, 0., 0., 0., c * c - s * s],
    ];
    let kd: Voigt =
        std::array::from_fn(|i| std::array::from_fn(|j| (0..6).map(|l| k[i][l] * d[l][j]).sum()));
    std::array::from_fn(|i| std::array::from_fn(|j| (0..6).map(|l| kd[i][l] * k[j][l]).sum()))
}

/// Create an element.
///
/// `reference` holds the 48 reference coordinates, `len_x` and `len_y` are the element lengths,
/// `layers` run from the bottom to the top, `alpha` is the structural damping coefficient in
/// seconds (not negative), `offset` shifts the midsurface along the thickness direction and
/// `method` selects Chrono's internal force style.
pub fn new(
    reference: &[f64],
    len_x: f64,
    len_y: f64,
    layers: &[Layer],
    alpha: f64,
    offset: f64,
    method: Method,
) -> Result<Element, Error> {
    if reference.len() != 48
        || !reference.iter().all(|v| v.is_finite())
        || ![len_x, len_y].iter().all(|l| l.is_finite() && *l > 0.)
    {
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
    let kit = Arc::new(Shell3443 {
        len_x,
        len_y,
        thickness,
    });
    let ebar0 = columns(reference);
    let force_rule = tensor_rule(FORCE_RULE)?;
    let mass_rule = tensor_rule(MASS_RULE)?;
    let n = 16;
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
    .map(|e| e.with_dimensions([len_x, len_y, thickness]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plate(layers: &[Layer], alpha: f64) -> (Vec<f64>, Element) {
        let (a, b) = (0.4, 0.2);
        let mut x = vec![0.; 48];
        for (n, (px, py)) in [(0., 0.), (a, 0.), (a, b), (0., b)].into_iter().enumerate() {
            x[12 * n] = px;
            x[12 * n + 1] = py;
            x[12 * n + 3] = 1.;
            x[12 * n + 7] = 1.;
            x[12 * n + 11] = 1.;
        }
        let e = new(&x, a, b, layers, alpha, 0., Method::ContInt).unwrap();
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
        let kit = Shell3443 {
            len_x: 0.4,
            len_y: 0.2,
            thickness: 0.03,
        };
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
            for i in 0..16 {
                let fd = (p.s[i] - m.s[i]) / (2. * h);
                assert!((fd - s.d[i][dir]).abs() < 1e-6, "shape {i} direction {dir}");
            }
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        let (x, mut e) = plate(&[layer(0.01), layer(0.01)], 0.);
        let f = e.internal_forces(&x, &[0.; 48]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        let g = e.gravity_forces([0., 0., -1.]);
        let weight: f64 = [0, 4, 8, 12].iter().map(|i| g[3 * i + 2]).sum();
        assert!((weight + 1000. * 0.4 * 0.2 * 0.02).abs() < 1e-9);
        assert_eq!(e.krm(1., 0., 0.).unwrap().len(), 48 * 48);
    }

    #[test]
    fn rejects_bad_input_and_a_jacobian_before_forces() {
        let (x, mut e) = plate(&[layer(0.02)], 0.);
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x.clone();
        bad[3] = f64::NAN;
        assert_eq!(e.internal_forces(&bad, &[0.; 48]), Err(Error::InvalidInput));
        assert_eq!(
            e.internal_forces(&x[..47], &[0.; 47]),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            new(&x, 0., 0.2, &[layer(0.02)], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidGeometry)
        );
        assert_eq!(
            new(&x, 0.4, 0.2, &[layer(-1.)], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        assert_eq!(
            new(&x, 0.4, 0.2, &[], 0., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        assert_eq!(
            new(&x, 0.4, 0.2, &[layer(0.02)], -1., 0., Method::PreInt).err(),
            Some(Error::InvalidLayer)
        );
        // An inverted reference element has a negative Jacobian.
        let mut flipped = x.clone();
        for n in 0..4 {
            flipped[12 * n] = -flipped[12 * n];
            flipped[12 * n + 3] = -1.;
        }
        assert_eq!(
            new(&flipped, 0.4, 0.2, &[layer(0.02)], 0., 0., Method::ContInt).err(),
            Some(Error::InvalidGeometry)
        );
    }
}
