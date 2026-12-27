//! Constant-strain isotropic tetrahedron from ChElementTetraCorot_4.
//! Voigt components are ordered xx, yy, zz, xy, yz, xz. The last three
//! strain components are engineering shear strains. Inputs use SI units.

use crate::math::Vec3;

mod tangent;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidMaterial,
    Degenerate,
    NumericalFailure,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid density, elastic constants or damping coefficients",
            Self::Degenerate => "singular tetrahedron",
            Self::NumericalFailure => "tetrahedron calculation failed or overflowed",
        })
    }
}

impl std::error::Error for Error {}

/// Rayleigh damping for one corotational solid. The velocity operator uses
/// lumped mass and the reference stiffness rotated into world coordinates.
/// Both coefficients default to zero.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rayleigh {
    /// Mass-proportional coefficient in inverse seconds.
    pub alpha: f64,
    /// Stiffness-proportional coefficient in seconds.
    pub beta: f64,
}

impl Rayleigh {
    /// Reject nonfinite or negative coefficients before assembly.
    pub fn validate(self) -> Result<(), Error> {
        if [self.alpha, self.beta]
            .into_iter()
            .all(|v| v.is_finite() && v >= 0.)
        {
            Ok(())
        } else {
            Err(Error::InvalidMaterial)
        }
    }
}

/// Stress and strain use the element frame. Forces use world coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Corotated {
    pub strain: [f64; 6],
    pub stress: [f64; 6],
    pub forces: [Vec3; 4],
}

impl Corotated {
    /// Elastic energy per unit reference volume in J/m³. Engineering shear
    /// strains already include the factor of two for off-diagonal entries.
    pub fn strain_energy_density(&self) -> f64 {
        self.stress
            .iter()
            .zip(self.strain)
            .map(|(s, e)| 0.5 * s * e)
            .sum()
    }
}

#[derive(Clone, Debug)]
pub struct Tetra {
    reference: [Vec3; 4],
    gradients: [Vec3; 4],
    volume: f64,
    mass: f64,
    lambda: f64,
    mu: f64,
    stiffness: [[f64; 12]; 12],
}

pub(crate) fn shape_gradients(vertices: [Vec3; 4]) -> Option<(f64, [Vec3; 4])> {
    let [p, q, r, s] = vertices;
    let (a, b, c) = (q - p, r - p, s - p);
    let det = a.dot(b.cross(c));
    let scale = a.norm().max(b.norm()).max(c.norm());
    if !det.is_finite() || det.abs() <= 16.0 * f64::EPSILON * scale.powi(3) {
        return None;
    }
    let volume = det.abs() / 6.0;
    // Rows of the inverse edge matrix are gradients of barycentric coordinates.
    let g1 = b.cross(c) / det;
    let g2 = c.cross(a) / det;
    let g3 = a.cross(b) / det;
    let gradients = [-(g1 + g2 + g3), g1, g2, g3];
    (volume > 0.0 && gradients.iter().all(|g| g.is_finite())).then_some((volume, gradients))
}

pub(crate) fn vector_gradient(gradients: [Vec3; 4], field: [Vec3; 4]) -> [Vec3; 3] {
    let mut columns = [Vec3::ZERO; 3];
    for (&value, g) in field.iter().zip(gradients).skip(1) {
        let diff = value - field[0];
        columns[0] += diff * g.x;
        columns[1] += diff * g.y;
        columns[2] += diff * g.z;
    }
    columns
}

impl Tetra {
    /// Either ordering of the vertices is valid. Density and Young's modulus
    /// must be positive, and Poisson's ratio strictly between -1 and 0.5.
    pub fn new(
        reference: [Vec3; 4],
        density: f64,
        young: f64,
        poisson: f64,
    ) -> Result<Self, Error> {
        if !density.is_finite()
            || density <= 0.0
            || !young.is_finite()
            || young <= 0.0
            || !poisson.is_finite()
            || poisson <= -1.0
            || poisson >= 0.5
        {
            return Err(Error::InvalidMaterial);
        }
        let (volume, gradients) = shape_gradients(reference).ok_or(Error::Degenerate)?;
        let mass = volume * density;
        let mu = 0.5 * young / (1.0 + poisson);
        let lambda = young / (1.0 + poisson) * poisson / (1.0 - 2.0 * poisson);
        if !mass.is_finite() || mass * 0.25 == 0.0 || mu == 0.0 {
            return Err(Error::NumericalFailure);
        }
        let element = Self {
            reference,
            gradients,
            volume,
            mass,
            lambda,
            mu,
            stiffness: [[0.0; 12]; 12],
        };
        element.with_stiffness()
    }

    /// Refresh a nonlinear snapshot's rest geometry while retaining the
    /// original material constants and the mass already assigned to nodes.
    pub(crate) fn rebased(mut self, reference: [Vec3; 4]) -> Result<Self, Error> {
        if self.reference == reference {
            return Ok(self);
        }
        (self.volume, self.gradients) = shape_gradients(reference).ok_or(Error::Degenerate)?;
        self.reference = reference;
        self.with_stiffness()
    }

    /// The same shape functions and material on another volume (m³), with its mass and stiffness.
    pub(crate) fn with_volume(mut self, volume: f64) -> Result<Self, Error> {
        self.mass *= volume / self.volume;
        self.volume = volume;
        self.with_stiffness()
    }

    fn with_stiffness(mut self) -> Result<Self, Error> {
        // Assemble V B^T D B by applying the elastic operator to each unit
        // displacement. Mirror the lower triangle for exact symmetry.
        for col in 0..12 {
            let mut u = [Vec3::ZERO; 4];
            u[col / 3] = [Vec3::X, Vec3::Y, Vec3::Z][col % 3];
            let forces = self.internal_forces(u);
            for row in col..12 {
                let f = forces[row / 3];
                let entry = -[f.x, f.y, f.z][row % 3];
                if !entry.is_finite() {
                    return Err(Error::NumericalFailure);
                }
                self.stiffness[row][col] = entry;
                self.stiffness[col][row] = entry;
            }
        }
        Ok(self)
    }

    pub(crate) fn material_point(
        &self,
        law: crate::plasticity::YieldLaw,
    ) -> Result<crate::plasticity::MaterialPoint, Error> {
        crate::plasticity::MaterialPoint::from_lame(self.lambda, self.mu, law)
    }

    pub fn volume(&self) -> f64 {
        self.volume
    }
    pub fn mass(&self) -> f64 {
        self.mass
    }
    pub fn nodal_mass(&self) -> f64 {
        self.mass * 0.25
    }

    /// Reference stiffness, with XYZ components grouped by vertex.
    pub fn stiffness(&self) -> &[[f64; 12]; 12] {
        &self.stiffness
    }

    /// Columns of the spatial derivative of a linearly interpolated field.
    fn gradient(&self, field: [Vec3; 4]) -> [Vec3; 3] {
        vector_gradient(self.gradients, field)
    }

    /// Small strain in the reference configuration.
    pub fn strain(&self, displacement: [Vec3; 4]) -> [f64; 6] {
        let [a, b, c] = self.gradient(displacement);
        [a.x, b.y, c.z, a.y + b.x, b.z + c.y, a.z + c.x]
    }

    fn constitutive(&self, e: [f64; 6]) -> [f64; 6] {
        let trace_term = self.lambda * (e[0] + e[1] + e[2]);
        std::array::from_fn(|i| {
            if i < 3 {
                trace_term + 2.0 * self.mu * e[i]
            } else {
                self.mu * e[i]
            }
        })
    }

    pub fn stress(&self, displacement: [Vec3; 4]) -> [f64; 6] {
        self.constitutive(self.strain(displacement))
    }

    fn restoring(&self, [xx, yy, zz, xy, yz, xz]: [f64; 6]) -> [Vec3; 4] {
        self.gradients.map(|g| {
            Vec3::new(
                Vec3::new(xx, xy, xz).dot(g),
                Vec3::new(xy, yy, yz).dot(g),
                Vec3::new(xz, yz, zz).dot(g),
            ) * -self.volume
        })
    }

    /// Linear elastic restoring forces, equal to -K times the displacements.
    pub fn internal_forces(&self, displacement: [Vec3; 4]) -> [Vec3; 4] {
        self.restoring(self.stress(displacement))
    }

    /// Remove rigid rotation by polar decomposition of the deformation gradient.
    /// The input is the current world position of each vertex. Small strains
    /// are assumed even when the rigid rotation is large.
    pub fn corotated(&self, positions: [Vec3; 4]) -> Result<Corotated, Error> {
        self.corotated_with_reference(positions, self.reference)
    }

    // Relax updates nodal references but preserves the setup gradient for rotation and strain.
    pub(crate) fn corotated_with_reference(
        &self,
        positions: [Vec3; 4],
        reference: [Vec3; 4],
    ) -> Result<Corotated, Error> {
        let rotation = polar_rotation(self.gradient(positions))?;
        self.response(positions, rotation, reference)
    }

    /// Chrono freezes the polar frame during each linearized Euler solve.
    /// Rotate both sides of each stiffness block, then mirror the lower
    /// triangle as in ChElementTetraCorot_4::ComputeKRMmatricesGlobal.
    pub(crate) fn frozen_response(
        &self,
        positions: [Vec3; 4],
        reference: [Vec3; 4],
    ) -> Result<(Corotated, [[f64; 12]; 12]), Error> {
        let rotation = polar_rotation(self.gradient(positions))?;
        let state = self.response(positions, rotation, reference)?;
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| to_local(rotation, e));
        let mut matrix = [[0.; 12]; 12];
        for i in 0..12 {
            for j in 0..=i {
                let col = 3 * (j / 3);
                let block_row = |k: usize| {
                    let row = &self.stiffness[3 * (i / 3) + k];
                    Vec3::new(row[col], row[col + 1], row[col + 2]).dot(axes[j % 3])
                };
                let value = axes[i % 3].dot(Vec3::new(block_row(0), block_row(1), block_row(2)));
                if !value.is_finite() {
                    return Err(Error::NumericalFailure);
                }
                matrix[i][j] = value;
                matrix[j][i] = value;
            }
        }
        Ok((state, matrix))
    }

    fn response(
        &self,
        positions: [Vec3; 4],
        rotation: [Vec3; 3],
        reference: [Vec3; 4],
    ) -> Result<Corotated, Error> {
        let u = std::array::from_fn(|i| {
            to_local(rotation, positions[i] - positions[0]) - (reference[i] - reference[0])
        });
        let strain = self.strain(u);
        let stress = self.constitutive(strain);
        let forces = self.restoring(stress).map(|f| to_world(rotation, f));
        if !strain.iter().chain(&stress).all(|x| x.is_finite())
            || !forces.iter().all(|f| f.is_finite())
        {
            return Err(Error::NumericalFailure);
        }
        Ok(Corotated {
            strain,
            stress,
            forces,
        })
    }
}

fn to_local([x, y, z]: [Vec3; 3], v: Vec3) -> Vec3 {
    Vec3::new(x.dot(v), y.dot(v), z.dot(v))
}

fn to_world([x, y, z]: [Vec3; 3], v: Vec3) -> Vec3 {
    x * v.x + y * v.y + z * v.z
}

/// Rotation of the corotational frame, as `ChElementTetraCorot_4::UpdateRotation`
/// (ChElementTetraCorot_4.cpp:179-181): the orthogonal factor of the polar
/// decomposition of the deformation gradient at the compiled tolerance 1e-6
/// (`fea::polar`), negated when the gradient has a negative determinant so
/// that a mirrored element still gets a proper rotation. The input and the
/// result are columns. A singular or non-finite gradient is rejected.
pub(crate) fn polar_rotation(columns: [Vec3; 3]) -> Result<[Vec3; 3], Error> {
    let [a, b, c] = columns;
    let det = a.dot(b.cross(c));
    if !det.is_finite() {
        return Err(Error::NumericalFailure);
    }
    if det == 0.0 {
        return Err(Error::Degenerate);
    }
    let m = std::array::from_fn(|i| std::array::from_fn(|j| columns[j][i]));
    let polar = crate::fea::polar::polar_decomposition(&m, crate::fea::polar::Options::default())
        .ok_or(Error::NumericalFailure)?;
    let sign = if polar.det < 0.0 { -1.0 } else { 1.0 };
    Ok(std::array::from_fn(|j| {
        Vec3::new(polar.q[0][j], polar.q[1][j], polar.q[2][j]) * sign
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    const UNIT: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    fn element() -> Tetra {
        // Lamé parameters lambda = mu = 40 Pa.
        Tetra::new(UNIT, 24.0, 100.0, 0.25).unwrap()
    }

    #[test]
    fn frozen_stiffness_matches_unit_stiffness_damping_in_every_column() {
        let t = element();
        let positions = [Vec3::ZERO, Vec3::Y, -Vec3::X, Vec3::new(0.2, -0.3, 1.1)];
        let (_, k) = t.frozen_response(positions, UNIT).unwrap();
        let (_, expected) = t
            .rayleigh_tangent(
                positions,
                [Vec3::ZERO; 4],
                Rayleigh {
                    alpha: 0.,
                    beta: 1.,
                },
                0.,
                1.,
            )
            .unwrap();
        for i in 0..12 {
            for j in 0..12 {
                assert_eq!(k[i][j], k[j][i]);
                assert!((k[i][j] - expected[i][j]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn rebase_rejects_collapsed_reference() {
        assert!(matches!(
            element().rebased([Vec3::ZERO; 4]),
            Err(Error::Degenerate)
        ));
    }

    #[test]
    fn uniaxial_stress_and_lumped_mass() {
        let t = element();
        assert_eq!(t.volume(), 1.0 / 6.0);
        assert_eq!(t.nodal_mass(), 1.0);
        let u = UNIT.map(|p| Vec3::new(p.x * 0.04, -0.01 * p.y, -0.01 * p.z));
        for (s, target) in t.stress(u).into_iter().zip([4.0, 0., 0., 0., 0., 0.]) {
            assert!((s - target).abs() < 1e-12);
        }
        let f = t.internal_forces(u);
        assert!((f[1] + Vec3::X * (4.0 / 6.0)).norm() < 1e-12);
        assert!(f.into_iter().fold(Vec3::ZERO, |sum, x| sum + x).norm() < 1e-12);
    }

    #[test]
    fn affine_patch_with_reversed_orientation() {
        let reference = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(-1., -1., -1.)];
        let t = Tetra::new(reference, 1., 100., 0.25).unwrap();
        let u = reference.map(|p| Vec3::new(0.02 * p.y, 0.03 * p.z, 0.04 * p.x));
        let k = t.stiffness();
        for (s, target) in t.stress(u).into_iter().zip([0., 0., 0., 0.8, 1.2, 1.6]) {
            assert!((s - target).abs() < 1e-12);
        }
        let f = t.internal_forces(u);
        for (i, row) in k.iter().enumerate() {
            let mut sum = 0.;
            for (j, &v) in row.iter().enumerate() {
                let d = u[j / 3];
                assert_eq!(v, k[j][i]);
                sum += v * [d.x, d.y, d.z][j % 3];
            }
            let force = f[i / 3];
            assert!((sum + [force.x, force.y, force.z][i % 3]).abs() < 1e-12);
        }
    }

    #[test]
    fn corotation_removes_rigid_motion_and_rotates_reactions() {
        let t = element();
        let rotate = |p: Vec3| Vec3::new(-p.y, p.x, p.z);
        let rigid = UNIT.map(|p| rotate(p) + Vec3::X * 5.);
        let state = t.corotated(rigid).unwrap();
        assert_eq!(state.strain, [0.; 6]);
        let u = UNIT.map(|p| Vec3::X * (0.01 * p.x));
        let state = t
            .corotated(std::array::from_fn(|i| rigid[i] + rotate(u[i])))
            .unwrap();
        for (world, local) in state.forces.into_iter().zip(t.internal_forces(u)) {
            assert!((world - rotate(local)).norm() < 1e-12);
        }
    }

    #[test]
    fn rejects_flat_shapes_and_incompressible_material() {
        let mut bad = UNIT;
        bad[3] = Vec3::X + Vec3::Y;
        assert_eq!(Tetra::new(bad, 1., 1., 0.).unwrap_err(), Error::Degenerate);
        assert_eq!(
            Tetra::new(UNIT, 1., 1., 0.5).unwrap_err(),
            Error::InvalidMaterial
        );
    }

    #[test]
    fn mirrored_element_is_rotated_like_chrono() {
        // ChElementTetraCorot_4.cpp:179-181 negates the reflection, so a
        // tetrahedron mirrored in X has the proper rotation -I composed with
        // the stretch -I, which gives
        // the forces of a compressed element rather than an error.
        let mirrored = UNIT.map(|p| Vec3::new(-p.x, p.y, p.z));
        let state = element().corotated(mirrored).unwrap();
        let rotation = polar_rotation([-Vec3::X, Vec3::Y, Vec3::Z]).unwrap();
        for (axis, expected) in rotation.iter().zip([Vec3::X, -Vec3::Y, -Vec3::Z]) {
            assert!((*axis - expected).norm() < 1e-15, "{axis:?}");
        }
        // Local positions R^T (-x, y, z) = -(x, y, z) of the mirrored
        // vertices give u = -2 x: strain -2 on each axis, no shear.
        let expected = [-2., -2., -2., 0., 0., 0.];
        for (s, e) in state.strain.iter().zip(expected) {
            assert!((s - e).abs() < 1e-12, "{:?}", state.strain);
        }
        assert!(state.forces.iter().any(|f| f.norm() > 1.));
        let sum = state.forces.iter().fold(Vec3::ZERO, |a, &f| a + f);
        assert!(sum.norm() < 1e-12);
    }
}
