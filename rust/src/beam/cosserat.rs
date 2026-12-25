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
    law: Law,
    axes: Axes,
    damping_law: Damping,
}

/// The elastic inputs a [`Section`] was built from.
#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    /// `ChElasticityCosseratSimple` or `ChElasticityCosseratAdvanced`.
    Simple(Simple),
    /// `ChElasticityCosseratAdvancedGeneric` rigidities `[EA, KyGA, KzGA, GJ, EIy, EIz]`.
    Rigidities([f64; 6]),
    /// `ChElasticityCosseratGeneric` or `ChElasticityCosseratAdvancedGenericFPM`
    /// material matrix before the transform.
    Matrix(Box<Matrix>),
    /// `ChElasticityCosseratMesh`: integrated over a triangulation.
    Mesh,
}

/// `ChElasticityCosseratSimple`: uniform Young modulus `young` and shear
/// modulus `shear` (Pa) over a section of `area` (m²), second moments `iyy`
/// and `izz` (m⁴), torsion constant `j` (m⁴) and Timoshenko shear factors.
/// As in C++, the shape setters fix the shear factors from the moduli at
/// the time of the call; a later change of a modulus keeps them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Simple {
    pub iyy: f64,
    pub izz: f64,
    pub j: f64,
    pub shear: f64,
    pub young: f64,
    pub area: f64,
    pub ks_y: f64,
    pub ks_z: f64,
}

impl Default for Simple {
    /// The C++ default: E = 0.01e9 Pa, G from a Poisson ratio of 0.3 and a
    /// 1 cm square.
    fn default() -> Self {
        let mut law = Self::new(0., 0., 0., 0., 0.01e9, 0., 0., 0.);
        law.shear = law.young / (2.0 * (1.0 + 0.3));
        law.apply_shape(Shape::Rectangular {
            width_y: 0.01,
            width_z: 0.01,
        });
        law
    }
}

impl Simple {
    /// The C++ constructor with all eight values, in its argument order.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        iyy: f64,
        izz: f64,
        j: f64,
        shear: f64,
        young: f64,
        area: f64,
        ks_y: f64,
        ks_z: f64,
    ) -> Self {
        Self {
            iyy,
            izz,
            j,
            shear,
            young,
            area,
            ks_y,
            ks_z,
        }
    }

    fn apply_shape(&mut self, shape: Shape) -> Option<()> {
        let (area, iyy, izz, j) = shape.moments()?;
        let poisson = self.young / (2.0 * self.shear) - 1.0;
        // Timoshenko-Gere factors of solid shapes.
        let ks = match shape {
            Shape::Circular { .. } => 6.0 * (1.0 + poisson) / (7.0 + 6.0 * poisson),
            Shape::Rectangular { .. } => 10.0 * (1.0 + poisson) / (12.0 + 11.0 * poisson),
        };
        (self.area, self.iyy, self.izz, self.j, self.ks_y, self.ks_z) = (area, iyy, izz, j, ks, ks);
        Some(())
    }

    /// `SetAsRectangularSection`: area, moments, Roark torsion constant and
    /// shear factors of a solid rectangle. A non-positive width leaves the
    /// law unchanged and returns `None`.
    pub fn set_as_rectangular_section(&mut self, width_y: f64, width_z: f64) -> Option<()> {
        self.apply_shape(Shape::Rectangular { width_y, width_z })
    }

    /// `SetAsCircularSection`: the same for a solid disk of `diameter`.
    pub fn set_as_circular_section(&mut self, diameter: f64) -> Option<()> {
        self.apply_shape(Shape::Circular { diameter })
    }

    /// `SetShearModulusFromPoisson`: G = E / (2 (1 + nu)). A ratio of -1 or
    /// a non-finite result leaves the law unchanged and returns `None`.
    pub fn set_shear_modulus_from_poisson(&mut self, poisson: f64) -> Option<()> {
        let shear = self.young / (2.0 * (1.0 + poisson));
        shear.is_finite().then(|| self.shear = shear)
    }

    /// Diagonal of the C++ `ComputeStiffnessMatrix`.
    pub fn rigidities(&self) -> [f64; 6] {
        [
            self.young * self.area,
            self.ks_y * self.shear * self.area,
            self.ks_z * self.shear * self.area,
            self.shear * self.j,
            self.young * self.iyy,
            self.young * self.izz,
        ]
    }
}

impl Default for Section {
    /// The default of `ChElasticityCosseratGeneric`,
    /// `ChElasticityCosseratAdvancedGeneric` and
    /// `ChElasticityCosseratAdvancedGenericFPM`: unit diagonal, no offsets
    /// or rotations, no damping.
    fn default() -> Self {
        Self::full(diagonal([1.; 6]), Axes::default(), Damping::default()).expect("finite identity")
    }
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
        let mut law = Simple::new(0., 0., 0., shear, young, 0., 0., 0.);
        law.apply_shape(shape)?;
        Self::simple(law, axes, damping)
    }

    /// `ChElasticityCosseratSimple`, or `ChElasticityCosseratAdvanced` with
    /// non-default axes. All eight values must be finite and positive.
    pub fn simple(law: Simple, axes: Axes, damping: Damping) -> Option<Self> {
        let mut section = Self::principal(law.rigidities(), axes, damping)?;
        section.law = Law::Simple(law);
        Some(section)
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
        let mut section = Self::new(stiffness, transform, damping)?;
        section.law = Law::Rigidities(rigidities);
        section.axes = axes;
        Some(section)
    }

    /// Fully populated law as after one `UpdateStiffnessMatrix` on
    /// `ChElasticityCosseratAdvancedGenericFPM`. Default axes leave the
    /// matrix unchanged, like `ChElasticityCosseratGeneric`. The caller
    /// determines symmetry and positive definiteness.
    pub fn full(matrix: Matrix, axes: Axes, damping: Damping) -> Option<Self> {
        let transform = axes.transform(true);
        let transpose = from_fn(|i| from_fn(|j| transform[j][i]));
        let stiffness = multiply(&multiply(&transpose, &matrix), &transform);
        let mut section = Self::new(stiffness, transform, damping)?;
        section.law = Law::Matrix(Box::new(matrix));
        section.axes = axes;
        Some(section)
    }

    fn new(stiffness: Matrix, transform: Matrix, damping_law: Damping) -> Option<Self> {
        let valid = |x: f64| x >= 0. && x.is_finite();
        let damping = match damping_law {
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
            law: Law::Mesh,
            axes: Axes::default(),
            damping_law,
        })
    }

    /// The elastic inputs, as the getters of the C++ elasticity classes.
    pub fn law(&self) -> &Law {
        &self.law
    }
    /// `GetSectionRotation`, `GetCentroidY/Z`, `GetShearRotation` and
    /// `GetShearCenterY/Z` of the advanced laws.
    pub fn axes(&self) -> Axes {
        self.axes
    }
    /// The damping input: `GetBeta` of `ChDampingCosseratRayleigh` or the
    /// coefficients of `ChDampingCosseratLinear`.
    pub fn damping_law(&self) -> Damping {
        self.damping_law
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
