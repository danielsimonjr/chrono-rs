// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Local operators of Chrono's tapered Timoshenko fully populated matrix
//! (FPM) element. Six coordinates per end, translation then rotation.
//! The caller supplies the displacement in the corotated element frame.
//! Consistent mass includes all couplings in the centerline mass law.
//! Lumped mass uses the Rayleigh end blocks scaled by half the length.
use crate::{
    beam::euler::Load,
    dense::Cholesky,
    linear::CsrMatrix,
    math::{Quat, Vec3},
    mbd_matrix::Matrix,
    quadrature::GaussLegendre,
};
use std::array::from_fn;

mod corotation;
pub use corotation::{Binding, Corotated, Response};
mod mass;
pub use mass::{Lumping, MassReference};

type Law = Matrix<6, 6>;
type Block = Matrix<12, 12>;
type Shape = Matrix<6, 12>;

#[derive(Clone, Copy, Debug)]
pub struct Damping {
    /// Chrono bx, by, bz and bt. The coefficients are applied on both
    /// sides of the stiffness law, so their diagonal effect is quadratic.
    pub coefficients: [f64; 4],
    pub shear_factor: f64,
    /// Mass-proportional coefficient.
    pub alpha: f64,
}

impl Default for Damping {
    fn default() -> Self {
        Self {
            coefficients: [0.001; 4],
            shear_factor: 1.,
            alpha: 0.,
        }
    }
}

/// Properties at one end. Matrices must be symmetric positive definite.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    /// In material axes, in axial, shear Y/Z, twist, bend Y/Z order.
    pub stiffness: Law,
    /// Per unit length, already expressed in centerline axes.
    pub mass: Law,
    pub damping: Damping,
    /// Rotation about local X, in radians.
    pub rotation: f64,
    /// Offset from the centerline, Y then Z.
    pub centroid: [f64; 2],
    pub shear_center: [f64; 2],
}

impl Default for Section {
    /// `ChBeamSectionTimoshenkoAdvancedGenericFPM()`: unit stiffness and
    /// mass laws, the default damping and no offsets or rotation. Two of
    /// them give the default ends of
    /// `ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM`.
    fn default() -> Self {
        Self {
            stiffness: eye(),
            mass: eye(),
            damping: Damping::default(),
            rotation: 0.,
            centroid: [0.; 2],
            shear_center: [0.; 2],
        }
    }
}

impl Section {
    fn validate(&self) -> Option<()> {
        Cholesky::new(self.stiffness.0.as_flattened()).ok()?;
        Cholesky::new(self.mass.0.as_flattened()).ok()?;
        let d = self.damping;
        if !d
            .coefficients
            .into_iter()
            .chain([d.shear_factor, d.alpha])
            .all(|x| x.is_finite() && x >= 0.)
        {
            return None;
        }
        self.centroid
            .into_iter()
            .chain(self.shear_center)
            .chain([self.rotation])
            .all(f64::is_finite)
            .then_some(())
    }
}

#[derive(Clone, Debug)]
pub struct Element {
    length: f64,
    ends: [Section; 2],
    order: usize,
    // Constant axis inclination matrices and the two-end transform.
    rc: Law,
    rs: Law,
    transform: Block,
}

/// Local K, R and M. No geometric stiffness or gyroscopic terms.
#[derive(Clone, Debug)]
pub struct Matrices {
    pub stiffness: Block,
    pub damping: Block,
    pub mass: Block,
}

#[derive(Clone, Debug)]
pub struct Station {
    /// Local material K, stiffness-related R, and centerline M.
    pub stiffness: Law,
    pub damping: Law,
    pub mass: Law,
    /// Chrono N and B prior to applying the element-axis transformations.
    pub shape: Shape,
    pub strain_shape: Shape,
    /// Centerline translation and rotation.
    pub displacement: [f64; 6],
    /// Elastic-axis shear/extension strains and curvatures.
    pub strain: [f64; 6],
    /// Centerline force and moment. Excludes damping.
    pub wrench: [f64; 6],
}

fn eye() -> Law {
    Matrix(from_fn(|i| from_fn(|j| f64::from(i == j))))
}

fn finite<const R: usize, const C: usize>(m: &Matrix<R, C>) -> bool {
    m.0.as_flattened().iter().all(|x| x.is_finite())
}

impl Element {
    /// Construct a two-node element, using 1 to 10 Gauss points (Chrono
    /// default 4). Uses the full inclined elastic and shear axis corrections.
    pub fn new(length: f64, ends: [Section; 2], order: usize) -> Option<Self> {
        if !length.is_finite() || length <= 0. || !(1..=10).contains(&order) {
            return None;
        }
        let [a, b] = &ends;
        a.validate()?;
        b.validate()?;
        let l = length;
        let y = b.centroid[0] - a.centroid[0];
        let z = b.centroid[1] - a.centroid[1];
        let g = (l * l - y * y - z * z).sqrt();
        if !g.is_normal() {
            return None;
        }
        let h = (g * g + y * y).sqrt();
        let rot = [
            [g / l, y / h, g * z / (l * h)],
            [-y / l, g / h, -y * z / (l * h)],
            [-z / l, 0., h / l],
        ];
        let rc = Matrix(from_fn(|i| {
            from_fn(|j| {
                if i / 3 == j / 3 {
                    rot[i % 3][j % 3]
                } else {
                    0.
                }
            })
        }));
        let sy = a.shear_center[0] - b.shear_center[0];
        let sz = a.shear_center[1] - b.shear_center[1];
        let gy = (g * g + sy * sy).sqrt();
        let gyz = (g * g + sy * sy + sz * sz).sqrt();
        let mut rs = eye();
        rs.0[3][3] = gyz / g;
        rs.0[4][3] = sy * gyz / (g * gy);
        rs.0[5][3] = sz / gy;
        let mut element = Self {
            length,
            ends,
            order,
            rc,
            rs,
            transform: Matrix([[0.; 12]; 12]),
        };
        let transforms = [element.axes(-1.), element.axes(1.)];
        element.transform = Matrix(from_fn(|i| {
            from_fn(|j| {
                if i / 6 == j / 6 {
                    transforms[i / 6].0[i % 6][j % 6]
                } else {
                    0.
                }
            })
        }));
        finite(&element.transform).then_some(element)
    }

    pub fn sections(&self) -> &[Section; 2] {
        &self.ends
    }
    pub fn length(&self) -> f64 {
        self.length
    }
    pub fn integration_points(&self) -> usize {
        self.order
    }

    fn axes(&self, eta: f64) -> Law {
        let [a, b] = &self.ends;
        let mix = blend(eta);
        let (s, c) = mix(a.rotation, b.rotation).sin_cos();
        // SetFromCardanAnglesXYZ rotates components into the section axes.
        let mut rot = eye();
        for i in [1, 4] {
            rot.0[i][i] = c;
            rot.0[i + 1][i + 1] = c;
            rot.0[i][i + 1] = s;
            rot.0[i + 1][i] = -s;
        }
        let mut tc = eye();
        let mut ts = eye();
        tc.0[0][4] = mix(a.centroid[1], b.centroid[1]);
        tc.0[0][5] = -mix(a.centroid[0], b.centroid[0]);
        tc.0[1][3] = -tc.0[0][4];
        tc.0[2][3] = -tc.0[0][5];
        ts.0[1][3] = -mix(a.shear_center[1], b.shear_center[1]);
        ts.0[2][3] = mix(a.shear_center[0], b.shear_center[0]);
        rot * (self.rs * ts) * (tc * self.rc)
    }

    fn laws(&self, eta: f64) -> Option<(Law, Law, Law)> {
        let [a, b] = &self.ends;
        let mix = blend(eta);
        let interpolate =
            |x: &Law, y: &Law| Matrix(from_fn(|i| from_fn(|j| mix(x.0[i][j], y.0[i][j]))));
        let k: Law = interpolate(&a.stiffness, &b.stiffness);
        let m: Law = interpolate(&a.mass, &b.mass);
        let [bx, by, bz, bt] =
            from_fn(|i| mix(a.damping.coefficients[i], b.damping.coefficients[i]));
        let shear = mix(a.damping.shear_factor, b.damping.shear_factor);
        let d = [bx, by * shear, bz * shear, bt, bz, by];
        let r = Matrix(from_fn(|i| from_fn(|j| d[i] * k.0[i][j] * d[j])));
        (finite(&r) && finite(&k) && finite(&m)).then_some((k, r, m))
    }

    /// Integrate Bᵀ K B, Bᵀ R B and Nᵀ M N. Input mass is already at the
    /// centerline. Only material stiffness and damping use the end transform.
    pub fn matrices(&self) -> Option<Matrices> {
        self.integrate(None)
    }

    /// Local geometric stiffness per unit tensile force, including the
    /// inclined centroid and shear axis transforms at both ends.
    pub fn geometric_stiffness(&self) -> Option<Block> {
        let base = Matrix(super::euler::geometric(self.length, [0.; 2]));
        let kg = self.transform.transpose() * base * self.transform;
        finite(&kg).then_some(kg)
    }

    /// Tapered stiffness average from ComputeAverageFPM. Diagonal terms
    /// use three (axial, torsion) or five terms in a geometric progression.
    /// For the arithmetic midpoint use station(0, ...).stiffness.
    pub fn average_stiffness(&self) -> Option<Law> {
        self.average([[None; 2]; 2])
    }

    /// The compiled ComputeAverageFPM. It takes the diagonal from the scalars EA to EIzz of the sections, and a section
    /// without a call of SetStiffnessMatrixFPM keeps GAyy = GAzz = 0 beside its unit law. `default_ends` marks the ends
    /// with such a default section.
    pub fn compiled_average_stiffness(&self, default_ends: [bool; 2]) -> Option<Law> {
        self.average(default_ends.map(|unset| [unset.then_some(0.); 2]))
    }

    /// The average with the shear stiffnesses `shear[end][axis]` in place of the laws where they are given.
    fn average(&self, shear: [[Option<f64>; 2]; 2]) -> Option<Law> {
        let [mut a, mut b] = self.ends.map(|s| s.stiffness.0);
        let mut average = Matrix(from_fn(|i| from_fn(|j| blend(0.)(a[i][j], b[i][j]))));
        for (law, given) in [&mut a, &mut b].into_iter().zip(shear) {
            for (axis, value) in given.into_iter().enumerate() {
                law[axis + 1][axis + 1] = value.unwrap_or(law[axis + 1][axis + 1]);
            }
        }
        for i in 0..6 {
            let (x, y) = (a[i][i], b[i][i]);
            let mean = (x * y).sqrt();
            average.0[i][i] = if matches!(i, 0 | 3) {
                (x + mean + y) / 3.
            } else {
                (x + (x * x * x * y).sqrt().sqrt() + mean + (x * y * y * y).sqrt().sqrt() + y) / 5.
            };
        }
        finite(&average).then_some(average)
    }

    fn integrate(&self, lumped: Option<Block>) -> Option<Matrices> {
        let mut blocks = [Matrix([[0.; 12]; 12]); 3];
        for &[eta, w] in GaussLegendre::new(self.order)?.points() {
            let (k, r, m) = self.laws(eta)?;
            let (n, b) = shapes(self.length, eta, k)?;
            for (block, part) in blocks.iter_mut().zip([
                b.transpose() * k * b,
                b.transpose() * r * b,
                if lumped.is_some() {
                    Matrix([[0.; 12]; 12])
                } else {
                    n.transpose() * m * n
                },
            ]) {
                for (value, x) in block
                    .0
                    .as_flattened_mut()
                    .iter_mut()
                    .zip(part.0.as_flattened())
                {
                    *value += w * x;
                }
            }
        }
        for block in &mut blocks {
            for x in block.0.as_flattened_mut() {
                *x *= 0.5 * self.length;
            }
        }
        let [k, r, integrated] = blocks;
        let mass = lumped.unwrap_or(integrated);
        let t = self.transform;
        let stiffness = t.transpose() * k * t;
        let mut damping = t.transpose() * r * t;
        let alpha = blend(0.)(self.ends[0].damping.alpha, self.ends[1].damping.alpha);
        for (x, y) in damping
            .0
            .as_flattened_mut()
            .iter_mut()
            .zip(mass.0.as_flattened())
        {
            *x += alpha * y;
        }
        (finite(&stiffness) && finite(&mass) && finite(&damping)).then_some(Matrices {
            stiffness,
            damping,
            mass,
        })
    }

    /// Evaluate at eta in `[-1,1]`, with local nodal translations and rotations.
    pub fn station(&self, eta: f64, local: [f64; 12]) -> Option<Station> {
        if !(-1. ..=1.).contains(&eta) {
            return None;
        }
        let (stiffness, damping, mass) = self.laws(eta)?;
        let (shape, strain_shape) = shapes(self.length, eta, stiffness)?;
        let displacement = shape.apply(local);
        let strain = strain_shape.apply(self.transform.apply(local));
        let wrench = (self.axes(eta).transpose() * stiffness).apply(strain);
        displacement
            .into_iter()
            .chain(strain)
            .chain(wrench)
            .all(f64::is_finite)
            .then_some(Station {
                stiffness,
                damping,
                mass,
                shape,
                strain_shape,
                displacement,
                strain,
                wrench,
            })
    }
}

impl Station {
    /// `EvaluateSectionStrain` with one output vector: the extension, then the curvatures about Y and Z in 1/m, all at
    /// the elastic center. The compiled body is empty; see [`Self::compiled_axial_bending`].
    pub fn axial_bending(&self) -> [f64; 3] {
        [self.strain[0], self.strain[4], self.strain[5]]
    }

    /// The compiled `EvaluateSectionStrain` with one output vector, which leaves `incoming` unchanged ("To be
    /// completed").
    pub fn compiled_axial_bending(&self, incoming: [f64; 3]) -> [f64; 3] {
        incoming
    }

    /// The station with its wrench turned by `turn`, [`Response::imposed_turn`] of an element with an imposed rotation:
    /// `EvaluateSectionForceTorque` gives force and torque in the axes computed from the nodes.
    pub fn turned(mut self, turn: Quat) -> Self {
        let [a, b, c, d, e, f] = self.wrench;
        let force = turn.rotate(Vec3::new(a, b, c));
        let torque = turn.rotate(Vec3::new(d, e, f));
        self.wrench = [force.x, force.y, force.z, torque.x, torque.y, torque.z];
        self
    }
}

/// Generalized loads of a wrench on a [`Element`], for a quadrature over the beam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointLoad {
    /// Force and torque at the two nodes, in the axes of the wrench.
    pub ends: [Load; 2],
    /// Determinant of the line coordinate, `L / 2` in m.
    pub jacobian: f64,
    /// The one of the volume coordinates, `L / 8` in m.
    pub volume_jacobian: f64,
}

impl Element {
    /// `ComputeNF`: the generalized loads `N(eta)^T F` of a wrench at `eta` in `[-1, 1]`, as in the base class
    /// `ChElementBeamTaperedTimoshenko`. The compiled override of the FPM class ignores `eta`, evaluates the shape
    /// functions at the two ends instead and copies the first six of the twelve products to both nodes, so the
    /// first node takes the whole wrench and the second one none; `compiled_quirks` selects that result.
    pub fn point_load(&self, eta: f64, load: Load, compiled_quirks: bool) -> Option<PointLoad> {
        if !(-1. ..=1.).contains(&eta) || !load.force.is_finite() || !load.torque.is_finite() {
            return None;
        }
        let (f, t) = (load.force, load.torque);
        let wrench = [f.x, f.y, f.z, t.x, t.y, t.z];
        let project = |eta: f64| {
            let (k, _, _) = self.laws(eta)?;
            let (n, _) = shapes(self.length, eta, k)?;
            Some(n.transpose().apply(wrench))
        };
        let q: [f64; 12] = if compiled_quirks {
            let (a, b) = (project(-1.)?, project(1.)?);
            from_fn(|i| if i < 6 { a[i] } else { b[i - 6] })
        } else {
            project(eta)?
        };
        let vector = |i: usize| Vec3::new(q[i], q[i + 1], q[i + 2]);
        let jacobian = self.length / 2.;
        q.iter().all(|x| x.is_finite()).then_some(PointLoad {
            ends: [0, 6].map(|i| Load {
                force: vector(i),
                torque: vector(i + 3),
            }),
            jacobian,
            volume_jacobian: jacobian / 4.,
        })
    }
}

fn blend(eta: f64) -> impl Fn(f64, f64) -> f64 {
    move |a, b| 0.5 * (1. - eta) * a + 0.5 * (1. + eta) * b
}

// Axial displacement and twist are linear, transverse displacement is
// cubic. Coefficients 10 and 11 add independent constant shear strains.
fn polynomial(x: f64) -> (Matrix<6, 14>, Matrix<6, 14>) {
    let mut a = Matrix([[0.; 14]; 6]);
    let mut da = a;
    for (row, col) in [(0, 0), (3, 12)] {
        a.0[row][col..col + 2].copy_from_slice(&[x, 1.]);
        da.0[row][col] = 1.;
    }
    for (row, col, rot, shear, sign) in [(1, 2, 5, 11, 1.), (2, 6, 4, 10, -1.)] {
        a.0[row][col..col + 4].copy_from_slice(&[x * x * x, x * x, x, 1.]);
        da.0[row][col..col + 3].copy_from_slice(&[3. * x * x, 2. * x, 1.]);
        for j in col..col + 3 {
            a.0[rot][j] = sign * da.0[row][j];
        }
        a.0[rot][shear] = -sign;
        da.0[rot][col] = sign * 6. * x;
        da.0[rot][col + 1] = sign * 2.;
    }
    (a, da)
}

fn shapes(length: f64, eta: f64, Matrix(k): Law) -> Option<(Shape, Shape)> {
    let x = 0.5 * length * (1. + eta);
    // Two sectional equilibrium rows followed by the twelve nodal values.
    // Solve E c = [0,0,I] for the coefficients of the twelve basis functions.
    let mut e = [[0.; 14]; 14];
    e[0] = [
        -k[0][2],
        0.,
        6. * (k[4][5] - x * k[2][5]),
        -2. * k[2][5],
        0.,
        0.,
        6. * (x * k[2][4] - k[4][4]),
        2. * k[2][4],
        0.,
        0.,
        -k[2][2],
        -k[1][2],
        -k[2][3],
        0.,
    ];
    e[1] = [
        k[0][1],
        0.,
        6. * (k[5][5] + x * k[1][5]),
        2. * k[1][5],
        0.,
        0.,
        -6. * (k[4][5] + x * k[1][4]),
        -2. * k[1][4],
        0.,
        0.,
        k[1][2],
        k[1][1],
        k[1][3],
        0.,
    ];
    let (a, _) = polynomial(0.);
    let (b, _) = polynomial(length);
    e[2..8].copy_from_slice(&a.0);
    e[8..].copy_from_slice(&b.0);
    let entries = e
        .iter()
        .enumerate()
        .flat_map(|(i, row)| row.iter().enumerate().map(move |(j, &v)| (i, j, v)));
    let lu = CsrMatrix::from_triplets(14, entries)
        .ok()?
        .factor_lu()
        .ok()?;
    let mut columns = Matrix([[0.; 14]; 12]);
    for (i, column) in columns.0.iter_mut().enumerate() {
        let mut rhs = [0.; 14];
        rhs[i + 2] = 1.;
        column.copy_from_slice(&lu.solve(&rhs).ok()?);
    }
    let c = columns.transpose();
    let (a, da) = polynomial(x);
    let n = a * c;
    // Chrono differentiates only the polynomial, holding E fixed.
    let mut b = da * c;
    for j in 0..12 {
        b.0[1][j] -= n.0[5][j];
        b.0[2][j] += n.0[4][j];
    }
    (finite(&n) && finite(&b)).then_some((n, b))
}
