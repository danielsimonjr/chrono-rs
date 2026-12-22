// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Linear material response of `ChBeamSectionCosserat` in the local cut
//! frame. Independent of the element formulation and its quadrature.
//! The six columns are elongation, Y/Z shear, twist and Y/Z curvature.
//! Rows are axial force, Y/Z shear force, torsional and Y/Z bending moment.

use super::euler::Shape;
use crate::math::Vec3;
use std::array::from_fn;

pub mod iga;
pub use iga::Iga;
mod inertia;
pub use inertia::{Inertia, InertiaOptions};
mod mesh;
mod plastic;
pub use mesh::Material;
pub use plastic::{PlasticState, PlasticTrial, Plasticity};

pub type Matrix = [[f64; 6]; 6];

/// Section and shear rotations in radians, centers in local Y/Z coordinates.
#[derive(Debug, Default, Copy, Clone)]
pub struct Axes {
    pub rotation: f64,
    pub centroid: [f64; 2],
    pub shear_rotation: f64,
    pub shear_center: [f64; 2],
}

#[derive(Debug, Copy, Clone)]
pub enum Damping {
    /// Six nonnegative diagonal coefficients in the reference frame.
    Linear([f64; 6]),
    /// Nonnegative stiffness-proportional coefficient in seconds.
    Rayleigh(f64),
}

impl Default for Damping {
    fn default() -> Self {
        Self::Rayleigh(0.)
    }
}

/// Elastic and viscous contributions to the cut wrench. Moments are about
/// the reference line. Each vector is expressed in local section axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resultants {
    pub force: Vec3,
    pub torque: Vec3,
    pub damping_force: Vec3,
    pub damping_torque: Vec3,
}

/// A linear section with constant stiffness and damping matrices.
#[derive(Clone, Debug)]
pub struct Section {
    fibers: Option<Vec<mesh::Fiber>>,
    stiffness: Matrix,
    damping: Matrix,
    transform: Matrix,
}

impl Axes {
    fn transform(self, full: bool) -> Matrix {
        let [cy, cz] = self.centroid;
        let [sy, sz] = self.shear_center;
        let (s, c) = self.rotation.sin_cos();
        let (v, u) = self.shear_rotation.sin_cos();
        let mut t = diagonal([1.; 6]);
        t[0][4] = cz;
        t[0][5] = -cy;
        t[4][4] = c;
        t[4][5] = s;
        t[5][4] = -s;
        t[5][5] = c;
        if full {
            // AdvancedGenericFPM::ComputeTransformMatrix uses RotA*Ts*Tc.
            // Both offsets act on the transverse rows, and the second
            // Cardan block is indexed by (shear Y, shear Z, twist).
            t[1][3] = -cz - sz;
            t[2][2] = u;
            t[2][3] = u * (cy + sy) + v;
            t[3][2] = -v;
            t[3][3] = u - v * (cy + sy);
        } else {
            // AdvancedGeneric rotates the shear pair before applying
            // the offsets from the shear center to the reference line.
            t[1][1] = u;
            t[1][2] = -v;
            t[1][3] = -sz;
            t[2][1] = v;
            t[2][2] = u;
            t[2][3] = sy;
        }
        t
    }
}

fn diagonal(values: [f64; 6]) -> Matrix {
    from_fn(|i| from_fn(|j| if i == j { values[i] } else { 0. }))
}

fn multiply(a: &Matrix, b: &Matrix) -> Matrix {
    from_fn(|i| from_fn(|j| (0..6).map(|k| a[i][k] * b[k][j]).sum()))
}

fn apply(m: &Matrix, x: [f64; 6]) -> Option<[f64; 6]> {
    let out = m.map(|row| row.into_iter().zip(x).map(|(k, s)| k * s).sum::<f64>());
    out.into_iter().all(f64::is_finite).then_some(out)
}

impl Section {
    /// Rectangular or circular solid, including Chrono's Timoshenko-Gere
    /// shear correction computed after setting the two elastic moduli.
    pub fn solid(
        shape: Shape,
        young: f64,
        shear: f64,
        axes: Axes,
        damping: Damping,
    ) -> Option<Self> {
        let (area, iy, iz, j) = shape.moments()?;
        let poisson = young / (2. * shear) - 1.;
        let ks = match shape {
            Shape::Circular { .. } => 6. * (1. + poisson) / (7. + 6. * poisson),
            Shape::Rectangular { .. } => 10. * (1. + poisson) / (12. + 11. * poisson),
        };
        let transverse = ks * shear * area;
        Self::principal(
            [
                young * area,
                transverse,
                transverse,
                shear * j,
                young * iy,
                young * iz,
            ],
            axes,
            damping,
        )
    }

    /// `ChElasticityCosseratAdvancedGeneric` rigidities in matrix order
    /// `[EA, KyGA, KzGA, GJ, EIy, EIz]`.
    pub fn principal(rigidities: [f64; 6], axes: Axes, damping: Damping) -> Option<Self> {
        if !rigidities.iter().all(|x| x.is_finite() && *x > 0.) {
            return None;
        }
        // Sum modal outer products to preserve exact symmetry and zero
        // coupling when the two transverse shear rigidities are equal.
        let transform = axes.transform(false);
        let stiffness = from_fn(|i| {
            from_fn(|j| {
                transform
                    .iter()
                    .zip(rigidities)
                    .map(|(row, k)| (row[i] * row[j]) * k)
                    .sum()
            })
        });
        Self::new(stiffness, transform, damping)
    }

    /// Fully populated law as after one `UpdateStiffnessMatrix` on
    /// `ChElasticityCosseratAdvancedGenericFPM`. Default axes leave the
    /// matrix unchanged, like `ChElasticityCosseratGeneric`. The caller
    /// determines symmetry and positive definiteness.
    pub fn full(matrix: Matrix, axes: Axes, damping: Damping) -> Option<Self> {
        let transform = axes.transform(true);
        let transpose = from_fn(|i| from_fn(|j| transform[j][i]));
        let stiffness = multiply(&multiply(&transpose, &matrix), &transform);
        Self::new(stiffness, transform, damping)
    }

    fn new(stiffness: Matrix, transform: Matrix, damping: Damping) -> Option<Self> {
        let valid = |x: f64| x >= 0. && x.is_finite();
        let damping = match damping {
            Damping::Linear(d) if d.into_iter().all(valid) => diagonal(d),
            Damping::Rayleigh(beta) if valid(beta) => stiffness.map(|row| row.map(|x| x * beta)),
            _ => return None,
        };
        if ![&transform, &stiffness, &damping]
            .into_iter()
            .flat_map(|m| m.as_flattened())
            .all(|x| x.is_finite())
        {
            return None;
        }
        Some(Self {
            fibers: None,
            stiffness,
            damping,
            transform,
        })
    }

    pub fn stiffness(&self) -> &Matrix {
        &self.stiffness
    }
    pub fn damping(&self) -> &Matrix {
        &self.damping
    }
    /// Strain transformation used in `K = T^T K_material T`.
    pub fn transform(&self) -> &Matrix {
        &self.transform
    }

    /// Evaluate the two contributions separately. The last three
    /// components of each input are derivatives of angle per length.
    pub fn evaluate(&self, strain: [f64; 6], rate: [f64; 6]) -> Option<Resultants> {
        let [a, b, c, d, e, f] = apply(&self.stiffness, strain)?;
        let (force, torque) = (Vec3::new(a, b, c), Vec3::new(d, e, f));
        let [a, b, c, d, e, f] = apply(&self.damping, rate)?;
        let (damping_force, damping_torque) = (Vec3::new(a, b, c), Vec3::new(d, e, f));
        Some(Resultants {
            force,
            torque,
            damping_force,
            damping_torque,
        })
    }
}
