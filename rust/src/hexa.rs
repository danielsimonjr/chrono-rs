//! Corotational isoparametric hexahedra, following Chrono's
//! `ChElementHexaCorot_8` (trilinear, 8 nodes) and `ChElementHexaCorot_20`
//! (serendipity quadratic, 20 nodes). Positions are in metres, density in
//! kg/m³, Young's modulus in pascals, forces in newtons and time in seconds.
//! Voigt components are ordered xx, yy, zz, xy, yz, xz and the last three
//! strains are engineering shear strains.
//!
//! The corotational frame is not a polar decomposition. As in Chrono, it comes
//! from the average edge directions of the first eight (corner) nodes, run
//! through Gram-Schmidt on the reference and on the current shape, and the
//! rotation is `A = R_current * R_reference^T`. Mass is lumped, `V rho / n`
//! on every node, so the 20-node element carries mass on its corner and
//! mid-edge nodes alike. Corner-node coordinate order follows the Chrono
//! element; the twelve mid-edge nodes follow the 20-node serendipity layout.
//!
//! The stiffness matrix is rebuilt from scratch on every construction.
//! `ChElementHexaCorot_8::ComputeStiffnessMatrix` adds to the existing matrix
//! and never clears it, so a second call in Chrono doubles the stiffness
//! (see `fea-hexa8.csv`, record 9). This port always returns the single-pass
//! matrix.

use crate::{
    basis::Basis3,
    gauss_rule::{self, Domain},
    math::Vec3,
    quadrature::GaussLegendre,
    tetra::Rayleigh,
};

mod face;
mod mesh;

pub use face::{
    jacobian_determinant as face_determinant, normal as face_normal, pressure_forces, Jacobian,
    FACE_NODES,
};
pub use mesh::Mesh;

/// Row-major 3x3 matrix.
pub type Matrix3 = [[f64; 3]; 3];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Density, elastic constants or damping coefficients are invalid.
    InvalidMaterial,
    /// The node count is wrong, a coordinate is not finite or a node index repeats.
    InvalidGeometry,
    /// Chrono has Gauss rules of 1, 8, 27 and 64 points on the cube.
    InvalidRule,
    /// A load, factor or state vector has the wrong length or is not finite.
    InvalidInput,
    /// The Jacobian is singular or reversed at an integration point.
    Degenerate,
    /// A result is not finite.
    NumericalFailure,
    /// The linear solver did not converge.
    SolveFailed,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid density, elastic constants or damping coefficients",
            Self::InvalidGeometry => "invalid hexahedron nodes",
            Self::InvalidRule => "unsupported number of integration points",
            Self::InvalidInput => "invalid load, factor or state",
            Self::Degenerate => "singular or inverted hexahedron",
            Self::NumericalFailure => "hexahedron calculation failed or overflowed",
            Self::SolveFailed => "linear solve failed",
        })
    }
}

impl std::error::Error for Error {}

/// Element family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// `ChElementHexaCorot_8`.
    Hexa8,
    /// `ChElementHexaCorot_20`.
    Hexa20,
}

impl Kind {
    pub const fn nodes(self) -> usize {
        match self {
            Self::Hexa8 => 8,
            Self::Hexa20 => 20,
        }
    }

    /// Displacement coordinates, three per node.
    pub const fn dofs(self) -> usize {
        3 * self.nodes()
    }

    /// Points of `SetDefaultIntegrationRule`: 8 for Hexa8, 27 for Hexa20.
    pub const fn default_points(self) -> usize {
        match self {
            Self::Hexa8 => 8,
            Self::Hexa20 => 27,
        }
    }

    /// Points of `SetReducedIntegrationRule`: 1 for Hexa8, 8 for Hexa20.
    pub const fn reduced_points(self) -> usize {
        match self {
            Self::Hexa8 => 1,
            Self::Hexa20 => 8,
        }
    }
}

/// Isotropic material of `ChContinuumElastic` with Rayleigh damping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Young's modulus in pascals.
    pub young: f64,
    /// Poisson's ratio, strictly between -1 and 0.5.
    pub poisson: f64,
    /// Mass density in kg/m³. Zero is accepted and gives a massless element.
    pub density: f64,
    /// Mass-proportional `alpha` in 1/s and stiffness-proportional `beta` in s.
    pub damping: Rayleigh,
}

impl Material {
    pub fn new(young: f64, poisson: f64, density: f64) -> Result<Self, Error> {
        let material = Self {
            young,
            poisson,
            density,
            damping: Rayleigh::default(),
        };
        material.validate()?;
        Ok(material)
    }

    pub fn with_damping(mut self, damping: Rayleigh) -> Result<Self, Error> {
        self.damping = damping;
        self.validate()?;
        Ok(self)
    }

    pub(crate) fn validate(&self) -> Result<(), Error> {
        let valid = self.young.is_finite()
            && self.young > 0.
            && self.poisson.is_finite()
            && self.poisson > -1.
            && self.poisson < 0.5
            && self.density.is_finite()
            && self.density >= 0.
            && self.damping.validate().is_ok();
        if valid {
            Ok(())
        } else {
            Err(Error::InvalidMaterial)
        }
    }

    /// The 6x6 matrix `D` of `ChContinuumElastic::ComputeStressStrainMatrix`.
    pub fn stress_strain_matrix(&self) -> [[f64; 6]; 6] {
        let (e, v) = (self.young, self.poisson);
        let diagonal = (e * (1. - v)) / (1. + v) / (1. - 2. * v);
        let coupling = (e * v) / (1. + v) / (1. - 2. * v);
        let shear = (e * (1. - 2. * v)) / (1. + v) / (1. - 2. * v) / 2.;
        let mut d = [[0.; 6]; 6];
        for (i, row) in d.iter_mut().enumerate() {
            if i < 3 {
                row[..3].fill(coupling);
                row[i] = diagonal;
            } else {
                row[i] = shear;
            }
        }
        d
    }
}

// Natural-coordinate signs of each node. A zero marks the edge direction of a
// mid-edge node.
const SIGNS: [[i8; 3]; 20] = [
    [-1, -1, -1],
    [1, -1, -1],
    [1, 1, -1],
    [-1, 1, -1],
    [-1, -1, 1],
    [1, -1, 1],
    [1, 1, 1],
    [-1, 1, 1],
    [0, -1, -1],
    [1, 0, -1],
    [0, 1, -1],
    [-1, 0, -1],
    [0, -1, 1],
    [1, 0, 1],
    [0, 1, 1],
    [-1, 0, 1],
    [-1, -1, 0],
    [1, -1, 0],
    [1, 1, 0],
    [-1, 1, 0],
];

fn factor(sign: i8, z: f64) -> f64 {
    1. + f64::from(sign) * z
}

fn coordinates(z: Vec3) -> [f64; 3] {
    [z.x, z.y, z.z]
}

/// Shape functions at natural coordinates in [-1, 1]³, in Chrono's node order.
pub fn shape_functions(kind: Kind, z: Vec3) -> Vec<f64> {
    let z = coordinates(z);
    (0..kind.nodes())
        .map(|i| {
            let s = SIGNS[i];
            if let Some(edge) = s.iter().position(|&v| v == 0) {
                let rest: f64 = (0..3)
                    .filter(|&k| k != edge)
                    .map(|k| factor(s[k], z[k]))
                    .product();
                return 0.25 * (1. - z[edge] * z[edge]) * rest;
            }
            let product: f64 = (0..3).map(|k| factor(s[k], z[k])).product();
            match kind {
                Kind::Hexa8 => 0.125 * product,
                Kind::Hexa20 => {
                    let sum: f64 = (0..3).map(|k| f64::from(s[k]) * z[k]).sum();
                    0.125 * product * (sum - 2.)
                }
            }
        })
        .collect()
}

/// Gradient of every shape function with respect to the natural coordinates.
pub fn shape_derivatives(kind: Kind, z: Vec3) -> Vec<Vec3> {
    let z = coordinates(z);
    (0..kind.nodes())
        .map(|i| {
            let s = SIGNS[i];
            let others = |axis: usize| -> f64 {
                (0..3)
                    .filter(|&k| k != axis)
                    .map(|k| factor(s[k], z[k]))
                    .product()
            };
            let edge = s.iter().position(|&v| v == 0);
            let sum: f64 = (0..3).map(|k| f64::from(s[k]) * z[k]).sum();
            let g: [f64; 3] = std::array::from_fn(|axis| match (kind, edge) {
                (Kind::Hexa8, _) => 0.125 * f64::from(s[axis]) * others(axis),
                (Kind::Hexa20, None) => {
                    0.125
                        * f64::from(s[axis])
                        * others(axis)
                        * (sum - 1. + f64::from(s[axis]) * z[axis])
                }
                (Kind::Hexa20, Some(edge)) if edge == axis => -0.5 * z[axis] * others(axis),
                (Kind::Hexa20, Some(edge)) => {
                    0.25 * (1. - z[edge] * z[edge]) * f64::from(s[axis]) * others(axis)
                }
            });
            Vec3::new(g[0], g[1], g[2])
        })
        .collect()
}

fn finite_all<'a>(values: impl IntoIterator<Item = &'a f64>) -> bool {
    values.into_iter().all(|v| v.is_finite())
}

/// Center-to-center axes of the first eight nodes, as Chrono's `UpdateRotation`.
fn frame(points: &[Vec3]) -> Result<[Vec3; 3], Error> {
    let sum = |ids: [usize; 4]| ids.iter().fold(Vec3::ZERO, |a, &i| a + points[i]);
    let x = (sum([4, 5, 6, 7]) - sum([0, 1, 2, 3])).normalized();
    let y = (sum([2, 3, 6, 7]) - sum([0, 1, 4, 5])).normalized();
    Basis3::from_axis_x(x, Some(y))
        .map(Basis3::axes)
        .ok_or(Error::Degenerate)
}

/// The corotated state of an element.
#[derive(Clone, Debug)]
pub struct State {
    /// Rotation `A` from the reference frame to the current frame.
    pub rotation: Matrix3,
    /// Local displacements `A^T p - X0`, three per node.
    pub displacement: Vec<f64>,
    /// World-frame internal forces in newtons, including Rayleigh damping.
    pub forces: Vec<Vec3>,
}

#[derive(Clone, Debug)]
pub struct Element {
    kind: Kind,
    reference: Vec<Vec3>,
    reference_axes: [Vec3; 3],
    material: Material,
    points: usize,
    volume: f64,
    stiffness: Vec<f64>,
}

impl Element {
    /// Build the element and its reference stiffness matrix. `points` is the
    /// number of Gauss points on the cube (1, 8, 27 or 64); `None` selects the
    /// default rule of the class. Every Gauss point must have a positive
    /// Jacobian determinant.
    pub fn new(
        kind: Kind,
        reference: &[Vec3],
        material: Material,
        points: Option<usize>,
    ) -> Result<Self, Error> {
        material.validate()?;
        if reference.len() != kind.nodes() || !reference.iter().all(|p| p.is_finite()) {
            return Err(Error::InvalidGeometry);
        }
        let points = points.unwrap_or(kind.default_points());
        let rule = gauss_rule::points(Domain::Cube, points).ok_or(Error::InvalidRule)?;
        let mut element = Self {
            kind,
            reference: reference.to_vec(),
            reference_axes: frame(reference)?,
            material,
            points,
            volume: 0.,
            stiffness: vec![0.; kind.dofs() * kind.dofs()],
        };
        let n = kind.dofs();
        let d = material.stress_strain_matrix();
        let mut volume = 0.;
        for point in rule {
            let (b, det) = element.strain_matrix(point.coordinates)?;
            let scale = det * point.weight;
            // K += scale * B^T D B, with DB formed first.
            let mut db = vec![0.; 6 * n];
            for i in 0..6 {
                for c in 0..n {
                    db[i * n + c] = (0..6).map(|j| d[i][j] * b[j * n + c]).sum();
                }
            }
            for r in 0..n {
                for c in 0..n {
                    let entry: f64 = (0..6).map(|i| b[i * n + r] * db[i * n + c]).sum();
                    element.stiffness[r * n + c] += scale * entry;
                }
            }
            volume += point.weight * det;
        }
        if !volume.is_finite() || !finite_all(&element.stiffness) {
            return Err(Error::NumericalFailure);
        }
        element.volume = volume;
        Ok(element)
    }

    pub fn kind(&self) -> Kind {
        self.kind
    }

    pub fn material(&self) -> &Material {
        &self.material
    }

    pub fn reference(&self) -> &[Vec3] {
        &self.reference
    }

    /// Gauss points on the cube used for the stiffness.
    pub fn points(&self) -> usize {
        self.points
    }

    /// Volume in m³, summed over the stiffness Gauss points.
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// Mass in kg.
    pub fn mass(&self) -> f64 {
        self.volume * self.material.density
    }

    /// Lumped mass of each node in kg: `V rho / n`.
    pub fn lumped_node_mass(&self) -> f64 {
        self.mass() / self.kind.nodes() as f64
    }

    /// Reference stiffness `K` in N/m, row-major with XYZ grouped by node.
    pub fn stiffness(&self) -> &[f64] {
        &self.stiffness
    }

    /// Jacobian `J[i] = dX/dz_i` at natural coordinates `z`, as rows, with its determinant.
    pub fn jacobian(&self, z: Vec3) -> ([Vec3; 3], f64) {
        let derivatives = shape_derivatives(self.kind, z);
        let mut rows = [Vec3::ZERO; 3];
        for (g, &x) in derivatives.iter().zip(&self.reference) {
            rows[0] += x * g.x;
            rows[1] += x * g.y;
            rows[2] += x * g.z;
        }
        let det = rows[0].dot(rows[1].cross(rows[2]));
        (rows, det)
    }

    /// The 6 x 3n strain-displacement matrix `B` (row-major) with `det J`.
    pub fn strain_matrix(&self, z: Vec3) -> Result<(Vec<f64>, f64), Error> {
        let (rows, det) = self.jacobian(z);
        if !det.is_finite() || det <= 0. {
            return Err(Error::Degenerate);
        }
        // Columns of J^-1 are the cross products of the other two rows over det.
        let columns = [
            rows[1].cross(rows[2]) / det,
            rows[2].cross(rows[0]) / det,
            rows[0].cross(rows[1]) / det,
        ];
        let n = self.kind.dofs();
        let mut b = vec![0.; 6 * n];
        for (node, g) in shape_derivatives(self.kind, z).into_iter().enumerate() {
            // Btemp(i, node) = sum_k Jinv(i, k) dN/dz_k.
            let t = [
                columns[0].x * g.x + columns[1].x * g.y + columns[2].x * g.z,
                columns[0].y * g.x + columns[1].y * g.y + columns[2].y * g.z,
                columns[0].z * g.x + columns[1].z * g.y + columns[2].z * g.z,
            ];
            let c = 3 * node;
            b[c] = t[0];
            b[n + c + 1] = t[1];
            b[2 * n + c + 2] = t[2];
            b[3 * n + c] = t[1];
            b[3 * n + c + 1] = t[0];
            b[4 * n + c + 1] = t[2];
            b[4 * n + c + 2] = t[1];
            b[5 * n + c] = t[2];
            b[5 * n + c + 2] = t[0];
        }
        if !finite_all(&b) {
            return Err(Error::NumericalFailure);
        }
        Ok((b, det))
    }

    fn check_vectors(&self, values: &[Vec3]) -> Result<(), Error> {
        if values.len() == self.kind.nodes() && values.iter().all(|v| v.is_finite()) {
            Ok(())
        } else {
            Err(Error::InvalidInput)
        }
    }

    /// Rotation `A = R_current R_reference^T` from the current node positions.
    pub fn rotation(&self, positions: &[Vec3]) -> Result<Matrix3, Error> {
        self.check_vectors(positions)?;
        let current = frame(positions)?;
        let reference = self.reference_axes;
        let component = |v: Vec3, i: usize| coordinates(v)[i];
        Ok(std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                (0..3)
                    .map(|k| component(current[k], i) * component(reference[k], j))
                    .sum()
            })
        }))
    }

    /// Local displacements `A^T p - X0` of every node, three per node.
    pub fn state_block(&self, positions: &[Vec3], a: &Matrix3) -> Vec<f64> {
        positions
            .iter()
            .zip(&self.reference)
            .flat_map(|(&p, &x0)| {
                let q = transpose_apply(a, p);
                [q.x - x0.x, q.y - x0.y, q.z - x0.z]
            })
            .collect()
    }

    /// Strain in the element frame at natural coordinates `z`.
    pub fn strain(&self, positions: &[Vec3], z: Vec3) -> Result<[f64; 6], Error> {
        let a = self.rotation(positions)?;
        let d = self.state_block(positions, &a);
        let (b, _) = self.strain_matrix(z)?;
        let n = self.kind.dofs();
        let strain = std::array::from_fn(|i| (0..n).map(|c| b[i * n + c] * d[c]).sum());
        finite_all(&strain)
            .then_some(strain)
            .ok_or(Error::NumericalFailure)
    }

    /// Stress `D * strain` in pascals in the element frame at `z`.
    pub fn stress(&self, positions: &[Vec3], z: Vec3) -> Result<[f64; 6], Error> {
        let e = self.strain(positions, z)?;
        let d = self.material.stress_strain_matrix();
        Ok(std::array::from_fn(|i| {
            (0..6).map(|j| d[i][j] * e[j]).sum()
        }))
    }

    /// Internal forces for the current positions and velocities, in the world
    /// frame: `-A (K u + beta K v + alpha m v)` with `u = A^T p - X0` and
    /// `v = A^T v_world`.
    pub fn corotated(&self, positions: &[Vec3], velocities: &[Vec3]) -> Result<State, Error> {
        self.check_vectors(velocities)?;
        let a = self.rotation(positions)?;
        let n = self.kind.dofs();
        let displacement = self.state_block(positions, &a);
        let local_velocity: Vec<f64> = velocities
            .iter()
            .flat_map(|&v| {
                let q = transpose_apply(&a, v);
                [q.x, q.y, q.z]
            })
            .collect();
        let apply = |v: &[f64]| -> Vec<f64> {
            (0..n)
                .map(|r| (0..n).map(|c| self.stiffness[r * n + c] * v[c]).sum())
                .collect()
        };
        let stiff = apply(&displacement);
        let damped = apply(&local_velocity);
        let Rayleigh { alpha, beta } = self.material.damping;
        let lumped = self.lumped_node_mass();
        let forces: Vec<Vec3> = (0..self.kind.nodes())
            .map(|i| {
                let local: [f64; 3] = std::array::from_fn(|k| {
                    let c = 3 * i + k;
                    -(stiff[c] + (beta * damped[c] + lumped * alpha * local_velocity[c]))
                });
                apply_rotation(&a, Vec3::new(local[0], local[1], local[2]))
            })
            .collect();
        if !forces.iter().all(|f| f.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok(State {
            rotation: a,
            displacement,
            forces,
        })
    }

    /// `ComputeKRMmatricesGlobal`: `(kfactor + rfactor beta) A K A^T` plus the
    /// lumped mass `(mfactor + rfactor alpha) m` on the diagonal. Row-major.
    pub fn krm(
        &self,
        positions: &[Vec3],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Result<Vec<f64>, Error> {
        if ![kfactor, rfactor, mfactor].iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let a = self.rotation(positions)?;
        let n = self.kind.dofs();
        let nodes = self.kind.nodes();
        // CK: rotate the rows of every 3-row block.
        let mut ck = vec![0.; n * n];
        for block in 0..nodes {
            for col in 0..n {
                for row in 0..3 {
                    ck[(3 * block + row) * n + col] = (0..3)
                        .map(|c| a[row][c] * self.stiffness[(3 * block + c) * n + col])
                        .sum();
                }
            }
        }
        // CKCt: rotate the columns of every 3-column block by A^T.
        let scale = kfactor + rfactor * self.material.damping.beta;
        let mut h = vec![0.; n * n];
        for block in 0..nodes {
            for row in 0..n {
                for r in 0..3 {
                    let sum: f64 = (0..3).map(|c| ck[row * n + 3 * block + c] * a[r][c]).sum();
                    h[row * n + 3 * block + r] = scale * sum;
                }
            }
        }
        let mass_scale = mfactor + rfactor * self.material.damping.alpha;
        if mfactor != 0. || (rfactor != 0. && self.material.damping.alpha != 0.) {
            let lumped = self.lumped_node_mass();
            for i in 0..n {
                h[i * n + i] += mass_scale * lumped;
            }
        }
        finite_all(&h).then_some(h).ok_or(Error::NumericalFailure)
    }

    /// `ComputeNF`: nodal loads `N^T F` of a body force `f` in newtons per
    /// cubic metre at `z`, with the constant `detJ = V / 8` of Chrono. This is
    /// exact only for a parallelepiped.
    pub fn nodal_load(&self, z: Vec3, f: Vec3) -> Result<(Vec<Vec3>, f64), Error> {
        if !z.is_finite() || !f.is_finite() {
            return Err(Error::InvalidInput);
        }
        let loads = shape_functions(self.kind, z)
            .into_iter()
            .map(|n| f * n)
            .collect();
        Ok((loads, self.volume / 8.))
    }

    /// `ChLoaderGravity`: integrate `N^T rho g detJ` with an `points`-per-axis
    /// Gauss-Legendre rule of the `ChQuadrature` tables. Chrono's mesh gravity
    /// uses one point. A zero density gives zero forces.
    pub fn gravity_forces(&self, gravity: Vec3, points: usize) -> Result<Vec<Vec3>, Error> {
        if !gravity.is_finite() {
            return Err(Error::InvalidInput);
        }
        let rule = GaussLegendre::new(points).ok_or(Error::InvalidRule)?;
        let mut total = vec![Vec3::ZERO; self.kind.nodes()];
        if self.material.density == 0. {
            return Ok(total);
        }
        let f = gravity * self.material.density;
        for &[u, wu] in rule.points() {
            for &[v, wv] in rule.points() {
                for &[w, ww] in rule.points() {
                    let (loads, det) = self.nodal_load(Vec3::new(u, v, w), f)?;
                    let weight = det * wu * wv * ww;
                    for (t, l) in total.iter_mut().zip(loads) {
                        *t += l * weight;
                    }
                }
            }
        }
        Ok(total)
    }

    /// Pressure on one face (0 to 5) of `ChHexahedronFace`. [`Jacobian::default`]
    /// gives a load that sums to the pressure times the area; [`Jacobian::Chrono`]
    /// gives four times that load. The load acts against the
    /// outward-looking face normal. Only the four corner nodes of the face
    /// receive load. The result has one entry per element node.
    pub fn face_pressure(
        &self,
        face: usize,
        positions: &[Vec3],
        pressure: f64,
        points: usize,
        jacobian: Jacobian,
    ) -> Result<Vec<Vec3>, Error> {
        self.check_vectors(positions)?;
        let ids = *FACE_NODES.get(face).ok_or(Error::InvalidInput)?;
        let corners = ids.map(|i| positions[i]);
        let loads = face::pressure_forces(corners, pressure, points, jacobian)?;
        let mut result = vec![Vec3::ZERO; self.kind.nodes()];
        for (&i, load) in ids.iter().zip(loads) {
            result[i] = load;
        }
        Ok(result)
    }
}

fn transpose_apply(a: &Matrix3, v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[1][0] * v.y + a[2][0] * v.z,
        a[0][1] * v.x + a[1][1] * v.y + a[2][1] * v.z,
        a[0][2] * v.x + a[1][2] * v.y + a[2][2] * v.z,
    )
}

fn apply_rotation(a: &Matrix3, v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z,
        a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z,
        a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z,
    )
}

#[cfg(test)]
mod tests;
