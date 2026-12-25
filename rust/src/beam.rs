//! For nonlinear dynamics, see [ancf] for cables and [euler] for beams.
//!
//! Small-displacement Euler–Bernoulli frames, based on
//! `ChElementBeamEuler::ComputeStiffnessMatrix` in src/chrono/fea.
//! Straight, prismatic beams with rigid nodal joints. Static and lumped-mass
//! analysis support rotated and eccentric sections. Consistent mass assumes
//! centered sections.
//! Neglects transverse shear deformation and geometric stiffness.

pub mod ancf;
mod chain;
pub mod cosserat;
pub mod euler;
mod inertia;
pub mod timoshenko;
pub use inertia::{InertiaOptions, SectionInertia, SupportLoad};

use crate::{
    linear::{CsrMatrix, LinearError},
    math::Vec3,
};

/// Loads and positions are in the world frame. A fixed node clamps all six DOFs.
#[derive(Clone, Copy, Debug, Default)]
pub struct Node {
    pub position: Vec3,
    pub fixed: bool,
    pub force: Vec3,
    pub torque: Vec3,
}

/// The beam runs from node a to b along its local x axis. Projecting
/// `up` onto the cross section defines the reference y axis.
#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub a: usize,
    pub b: usize,
    pub up: Vec3,
    /// Axial rigidity EA.
    pub ea: f64,
    /// Torsional rigidity GJ.
    pub gj: f64,
    /// Bending rigidity about local y.
    pub eiy: f64,
    /// Bending rigidity about local z.
    pub eiz: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Displacement {
    pub translation: Vec3,
    /// Infinitesimal rotation vector in world coordinates (radians).
    pub rotation: Vec3,
}

/// Euler section placement. Both offsets use the beam's reference
/// y,z axes before section rotation and are measured from the nodal line.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Section {
    /// Elastic center coordinates `[Cy, Cz]` in metres.
    pub centroid: [f64; 2],
    /// Shear center coordinates `[Sy, Sz]` in metres.
    pub shear_center: [f64; 2],
    /// Section angle in radians, as in `ChBeamSectionEulerAdvancedGeneric`.
    /// Positive angles turn the principal y axis toward positive reference z.
    pub rotation: f64,
}

/// Section mass properties per unit length. Inertias refer to the mass
/// center and use the beam reference axes, independent of the elastic axes.
#[derive(Clone, Copy, Debug)]
pub struct SectionMass {
    /// Mass in kg/m.
    pub mass_per_length: f64,
    /// Polar moment Jxx in kg m about the axis through the mass center.
    pub polar_inertia_per_length: f64,
    /// Y and Z offsets in metres from the nodal line.
    pub mass_center: [f64; 2],
    /// Optional Rayleigh beam moments `[Jyy, Jzz, Jyz]` in kg m, where the
    /// signed off-diagonal inertia is −Jyz. A physical planar cross section
    /// has Jxx = Jyy + Jzz. None is an Euler section without rotary inertia
    /// about Y and Z.
    pub transverse_inertia_per_length: Option<[f64; 3]>,
    /// `SetArtificialJyyJzzFactor` in m²: this factor times the mass per
    /// length is added to Jyy and Jzz, but not to Jxx, so that the mass
    /// matrix is not singular. Zero turns it off.
    pub artificial_inertia: f64,
    /// Whether the section has centrifugal and gyroscopic loads. False for
    /// `ChBeamSectionEulerSimple`, whose `ComputeQuadraticTerms` is empty.
    pub quadratic_terms: bool,
}

impl Default for SectionMass {
    /// The mass of `ChBeamSectionEulerAdvancedGeneric()`: 1000 kg/m on the
    /// nodal line, Jxx = 1 kg m and the artificial inertia 1/500 m².
    fn default() -> Self {
        Self {
            mass_per_length: 1000.,
            polar_inertia_per_length: 1.,
            mass_center: [0.; 2],
            transverse_inertia_per_length: None,
            artificial_inertia: Self::ARTIFICIAL_INERTIA,
            quadratic_terms: true,
        }
    }
}

/// Clamp load on the structure in world axes, about the node position.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reaction {
    pub force: Vec3,
    pub torque: Vec3,
}

/// One displacement and one reaction per input node, in input order.
/// Clamped displacements and free-node reactions are zero.
#[derive(Debug)]
pub struct FrameSolution {
    pub displacements: Vec<Displacement>,
    pub reactions: Vec<Reaction>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidNode(usize),
    InvalidBeam(usize),
    InvalidMassData,
    InvalidSectionCount,
    TooManyDofs,
    Unrestrained,
    Solve(LinearError),
}

type Matrix12 = [[f64; 12]; 12];

#[derive(Clone, Copy)]
struct Basis {
    length: f64,
    x: Vec3,
    y: Vec3,
    z: Vec3,
}

impl Beam {
    fn basis(&self, nodes: &[Node]) -> Option<Basis> {
        let delta = nodes.get(self.b)?.position - nodes.get(self.a)?.position;
        let length = delta.norm();
        let up_norm = self.up.norm();
        if !length.is_normal()
            || !up_norm.is_normal()
            || [self.ea, self.gj, self.eiy, self.eiz]
                .iter()
                .any(|k| !k.is_finite() || *k <= 0.0)
        {
            return None;
        }
        let x = delta / length;
        let normal = x.cross(self.up / up_norm);
        if normal.norm() <= 1e-12 {
            return None;
        }
        let z = normal.normalized();
        let y = z.cross(x);
        Some(Basis { length, x, y, z })
    }

    fn stiffness(&self, basis: Basis, section: Section) -> Matrix12 {
        let Basis { length, x, y, z } = basis;
        let mut k = [[0.0; 12]; 12];

        // Rank-one terms for deformations in world DOFs [u_a, θ_a, u_b, θ_b].
        // In each bending plane the chord offset from the mean tangent
        // contributes 12EI/L³ and the change of angle contributes EI/L.
        let mut add = |weight: f64, directions: [Vec3; 4]| {
            let components = directions.map(|v| [v.x, v.y, v.z]);
            let mode = components.as_flattened();
            for i in 0..12 {
                for j in i..12 {
                    k[i][j] += weight * mode[i] * mode[j];
                    k[j][i] = k[i][j];
                }
            }
        };
        let zero = Vec3::ZERO;
        // Apply Chrono's centroid and shear-center transforms to the
        // deformation modes before forming their outer products. The axial
        // field sees u_x + Cz θ_y − Cy θ_z. Each transverse field sees
        // the displacement of the shear center, projected on a principal axis.
        let [cy, cz] = section.centroid;
        let centroid = y * cz - z * cy;
        add(self.ea / length, [-x, -centroid, x, centroid]);
        add(self.gj / length, [zero, -x, zero, x]);
        let [sy, sz] = section.shear_center;
        let (s, c) = section.rotation.sin_cos();
        // Chrono uses SetFromCardanAnglesXYZ(-rotation, 0, 0). Its
        // passive convention gives these principal axes as columns.
        let py = y * c + z * s;
        let pz = z * c - y * s;
        for (axis, transverse, ei, arm) in [
            (pz, py, self.eiz, -sz * c + sy * s),
            (-py, pz, self.eiy, sz * s + sy * c),
        ] {
            let half = axis * (-0.5 * length);
            let twist = x * arm;
            add(
                12.0 * ei / length.powi(3),
                [-transverse, half - twist, transverse, half + twist],
            );
            add(ei / length, [zero, -axis, zero, axis]);
        }
        k
    }

    fn static_stiffness(
        &self,
        nodes: &[Node],
        section: Section,
        index: usize,
    ) -> Result<Matrix12, Error> {
        let basis = self.basis(nodes).ok_or(Error::InvalidBeam(index))?;
        let k = self.stiffness(basis, section);
        if !k.as_flattened().iter().all(|x| x.is_finite()) {
            return Err(Error::InvalidBeam(index));
        }
        Ok(k)
    }
}

impl Basis {
    fn mass(self, density: f64, polar: f64) -> Matrix12 {
        let Self { length: l, x, y, z } = self;
        let mut mass = [[0.; 12]; 12];
        // Each entry of the 4x4 scalar Gram matrix multiplies the outer
        // product of two directions in [u_a, theta_a, u_b, theta_b].
        let mut add = |scale: f64, directions: [Vec3; 4], gram: [[f64; 4]; 4]| {
            let axes = directions.map(|v| [v.x, v.y, v.z]);
            let projections = axes.as_flattened();
            for i in 0..12 {
                for j in i..12 {
                    mass[i][j] += scale * gram[i / 3][j / 3] * projections[i] * projections[j];
                    mass[j][i] = mass[i][j];
                }
            }
        };
        // Linear interpolation of axial translation and twist. The two
        // active directions in each field give the usual [2,1;1,2] block.
        let linear = [
            [2., 0., 1., 0.],
            [0., 2., 0., 1.],
            [1., 0., 2., 0.],
            [0., 1., 0., 2.],
        ];
        let zero = Vec3::ZERO;
        add(density * l / 6., [x, zero, x, zero], linear);
        add(polar * l / 6., [zero, x, zero, x], linear);

        // Exact integral of the cubic Hermite displacement shape functions.
        // The slope is theta_z in the y plane and -theta_y in the z plane.
        let ll = l * l;
        let bending = [
            [156., 22. * l, 54., -13. * l],
            [22. * l, 4. * ll, 13. * l, -3. * ll],
            [54., 13. * l, 156., -22. * l],
            [-13. * l, -3. * ll, -22. * l, 4. * ll],
        ];
        add(density * l / 420., [y, z, y, z], bending);
        add(density * l / 420., [z, -y, z, -y], bending);
        mass
    }
}

impl SectionMass {
    // ChBeamSectionEulerAdvancedGeneric::ComputeInertiaMatrix, with
    // optional transverse inertia as in ChBeamSectionRayleighAdvancedGeneric.
    // Express both translations and rotations in world coordinates. Applying
    // the kinetic energy of v + ω × r transports all COM moments together.
    fn sectional_mass(self, [x, y, z]: [Vec3; 3], weight: f64) -> Result<[[f64; 6]; 6], Error> {
        let mu = self.mass_per_length;
        let jxx = self.polar_inertia_per_length;
        let artificial = self.artificial_inertia;
        let [my, mz] = self.mass_center;
        if ![mu, jxx].into_iter().all(|v| v.is_finite() && v > 0.)
            || !(artificial.is_finite() && artificial >= 0.)
            || ![my, mz].into_iter().all(f64::is_finite)
            || self
                .transverse_inertia_per_length
                .is_some_and(|[yy, zz, yz]| {
                    ![yy, zz].into_iter().all(|v| v.is_finite() && v > 0.)
                        || !yz.is_finite()
                        || yz.abs() / yy.sqrt() >= zz.sqrt()
                })
        {
            return Err(Error::InvalidMassData);
        }
        let [jyy, jzz, jyz] = self.transverse_inertia_per_length.unwrap_or_default();
        let (jyy, jzz) = (jyy + artificial * mu, jzz + artificial * mu);
        let r = y * my + z * mz;
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let arms = axes.map(|axis| axis.cross(r));
        let mut m = [[0.; 6]; 6];
        for (i, a) in axes.into_iter().enumerate() {
            m[i][i] = weight * mu;
            for (j, b) in axes.into_iter().enumerate() {
                m[i][3 + j] = weight * mu * a.dot(arms[j]);
                m[3 + j][i] = m[i][3 + j];
                if j >= i {
                    let angular = jxx * a.dot(x) * b.dot(x)
                        + jyy * a.dot(y) * b.dot(y)
                        + jzz * a.dot(z) * b.dot(z)
                        - jyz * (a.dot(y) * b.dot(z) + a.dot(z) * b.dot(y));
                    m[3 + i][3 + j] = weight * (angular + mu * arms[i].dot(arms[j]));
                    m[3 + j][3 + i] = m[3 + i][3 + j];
                }
            }
        }
        if !m.iter().flatten().all(|x| x.is_finite()) {
            return Err(Error::InvalidMassData);
        }
        Ok(m)
    }

    fn lumped(self, basis: Basis) -> Result<Matrix12, Error> {
        let Basis { x, y, z, length } = basis;
        // Half the element length contributes to each end, with no
        // coupling between ends (ChElementBeamEuler::ComputeKRMmatricesGlobal).
        let block = self.sectional_mass([x, y, z], length * 0.5)?;
        let mut m = [[0.; 12]; 12];
        for (i, row) in block.iter().enumerate() {
            m[i][..6].copy_from_slice(row);
            m[i + 6][6..].copy_from_slice(row);
        }
        Ok(m)
    }
}

/// Assemble dense row-major (stiffness, consistent mass) matrices for up to
/// 256 free DOFs. Each unclamped node contributes world XYZ translations
/// followed by world XYZ rotations in input order. Floating components retain
/// rigid-body modes. Nodal loads do not participate in free vibration.
///
/// Supply positive mass per length (kg/m) and polar mass moment per length
/// (kg m) for each beam. The consistent mass includes axial motion, twist
/// and transverse bending. Transverse rotary inertia is neglected.
pub fn assemble(
    nodes: &[Node],
    beams: &[Beam],
    mass_per_length: &[f64],
    polar_inertia_per_length: &[f64],
) -> Result<(Vec<f64>, Vec<f64>), Error> {
    if beams.len() != mass_per_length.len() || beams.len() != polar_inertia_per_length.len() {
        return Err(Error::InvalidMassData);
    }
    assemble_frame(nodes, beams, |index, basis| {
        let density = mass_per_length[index];
        let polar = polar_inertia_per_length[index];
        if !density.is_finite() || density <= 0. || !polar.is_finite() || polar <= 0. {
            return Err(Error::InvalidMassData);
        }
        Ok((Section::default(), basis.mass(density, polar)))
    })
}

/// Assemble linearized stiffness and Chrono's nodally lumped inertia for
/// modal or transient analysis. Matrix layout and free DOFs match [assemble].
/// Each beam has its own elastic placement and independent mass properties.
/// Use [crate::newmark::Newmark] for stepping and [lumped_reactions] for clamps.
pub fn assemble_lumped(
    nodes: &[Node],
    beams: &[Beam],
    sections: &[Section],
    masses: &[SectionMass],
) -> Result<(Vec<f64>, Vec<f64>), Error> {
    if sections.len() != beams.len() {
        return Err(Error::InvalidSectionCount);
    }
    if masses.len() != beams.len() {
        return Err(Error::InvalidMassData);
    }
    assemble_frame(nodes, beams, |i, basis| {
        Ok((sections[i], masses[i].lumped(basis)?))
    })
}

fn assemble_frame(
    nodes: &[Node],
    beams: &[Beam],
    properties: impl Fn(usize, Basis) -> Result<(Section, Matrix12), Error>,
) -> Result<(Vec<f64>, Vec<f64>), Error> {
    let mut offsets = Vec::with_capacity(nodes.len());
    let mut n = 0;
    for (i, node) in nodes.iter().enumerate() {
        if !node.position.is_finite() {
            return Err(Error::InvalidNode(i));
        }
        offsets.push((!node.fixed).then_some(n));
        if !node.fixed {
            n += 6;
            if n > crate::dense::MAX_DOF {
                return Err(Error::TooManyDofs);
            }
        }
    }
    let mut stiffness = vec![0.; n * n];
    let mut mass = vec![0.; n * n];
    for (index, beam) in beams.iter().enumerate() {
        let basis = beam.basis(nodes).ok_or(Error::InvalidBeam(index))?;
        let (section, m) = properties(index, basis)?;
        let k = beam.stiffness(basis, section);
        if !k.as_flattened().iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidBeam(index));
        }
        let global =
            |i: usize| offsets[if i < 6 { beam.a } else { beam.b }].map(|base| base + i % 6);
        for i in 0..12 {
            let Some(r) = global(i) else { continue };
            for j in 0..12 {
                let Some(c) = global(j) else { continue };
                let offset = r * n + c;
                stiffness[offset] += k[i][j];
                mass[offset] += m[i][j];
                if !stiffness[offset].is_finite() || !mass[offset].is_finite() {
                    return Err(Error::InvalidBeam(index));
                }
            }
        }
    }
    // Unattached free nodes have no inertia and cannot define a vibration DOF.
    for (i, offset) in offsets.into_iter().enumerate() {
        if let Some(base) = offset {
            if (base..base + 6).any(|j| mass[j * n + j] <= 0.0) {
                return Err(Error::InvalidNode(i));
            }
        }
    }
    Ok((stiffness, mass))
}

/// Assemble and solve K u = f, returning one displacement per input node.
/// Every connected component must contain at least one clamped node.
pub fn solve(nodes: &[Node], beams: &[Beam]) -> Result<Vec<Displacement>, Error> {
    static_displacements(nodes, beams, None)
}

/// Solve a clamped frame with one section placement per beam. Reactions
/// include the balancing force and moment for loads applied at fixed nodes.
/// Use `Section::default()` for centered principal axes.
pub fn solve_sections(
    nodes: &[Node],
    beams: &[Beam],
    sections: &[Section],
) -> Result<FrameSolution, Error> {
    if sections.len() != beams.len() {
        return Err(Error::InvalidSectionCount);
    }
    let displacements = static_displacements(nodes, beams, Some(sections))?;
    let reactions = clamp_rows(nodes, beams, sections, &displacements)?;
    Ok(FrameSolution {
        displacements,
        reactions,
    })
}

/// Instantaneous world clamp reactions for [assemble_lumped]. Supply the
/// free-DOF displacement and velocity and Rayleigh stiffness coefficient β.
/// At stationary clamps the lumped mass and mass-proportional damping have
/// no off-node terms, so the reaction is K(u + βv) minus the direct nodal
/// load. Free nodes have zero reactions. No acceleration data is needed.
pub fn lumped_reactions(
    nodes: &[Node],
    beams: &[Beam],
    sections: &[Section],
    displacement: &[f64],
    velocity: &[f64],
    beta: f64,
) -> Result<Vec<Reaction>, Error> {
    if sections.len() != beams.len() {
        return Err(Error::InvalidSectionCount);
    }
    if !beta.is_finite()
        || beta < 0.
        || velocity.len() != displacement.len()
        || displacement.len() != 6 * nodes.iter().filter(|n| !n.fixed).count()
    {
        return Err(Error::Solve(LinearError::InvalidInput));
    }
    let mut cursor = 0;
    let mut values = Vec::with_capacity(nodes.len());
    for (i, node) in nodes.iter().enumerate() {
        if !node.position.is_finite() || !node.force.is_finite() || !node.torque.is_finite() {
            return Err(Error::InvalidNode(i));
        }
        if node.fixed {
            values.push(Displacement::default());
        } else {
            let value = |k: usize| displacement[k] + beta * velocity[k];
            let triple = |k: usize| Vec3::new(value(k), value(k + 1), value(k + 2));
            let translation = triple(cursor);
            let rotation = triple(cursor + 3);
            if !translation.is_finite() || !rotation.is_finite() {
                return Err(Error::Solve(LinearError::InvalidInput));
            }
            values.push(Displacement {
                translation,
                rotation,
            });
            cursor += 6;
        }
    }
    clamp_rows(nodes, beams, sections, &values)
}

fn clamp_rows(
    nodes: &[Node],
    beams: &[Beam],
    sections: &[Section],
    displacements: &[Displacement],
) -> Result<Vec<Reaction>, Error> {
    let mut reactions: Vec<_> = nodes
        .iter()
        .map(|node| {
            if node.fixed {
                Reaction {
                    force: -node.force,
                    torque: -node.torque,
                }
            } else {
                Reaction::default()
            }
        })
        .collect();
    // Only fixed/free elements contribute, including a clamp at the second end.
    for (index, beam) in beams.iter().enumerate() {
        let k = beam.static_stiffness(nodes, sections[index], index)?;
        let (fixed, other, start) = match (nodes[beam.a].fixed, nodes[beam.b].fixed) {
            (true, false) => (beam.a, beam.b, 0),
            (false, true) => (beam.b, beam.a, 6),
            _ => continue,
        };
        let d = displacements[other];
        let (p, r) = (d.translation, d.rotation);
        let u = [p.x, p.y, p.z, r.x, r.y, r.z];
        let row = |i: usize| {
            k[start + i][6 - start..12 - start]
                .iter()
                .zip(u)
                .map(|(a, b)| a * b)
                .sum()
        };
        let support = &mut reactions[fixed];
        support.force += Vec3::new(row(0), row(1), row(2));
        support.torque += Vec3::new(row(3), row(4), row(5));
        if !support.force.is_finite() || !support.torque.is_finite() {
            return Err(Error::Solve(LinearError::NumericalBreakdown));
        }
    }
    Ok(reactions)
}

fn static_displacements(
    nodes: &[Node],
    beams: &[Beam],
    sections: Option<&[Section]>,
) -> Result<Vec<Displacement>, Error> {
    let mut offsets = Vec::with_capacity(nodes.len());
    let mut rhs = Vec::new();
    let mut stack = Vec::new();
    for (i, node) in nodes.iter().enumerate() {
        if !node.position.is_finite() || !node.force.is_finite() || !node.torque.is_finite() {
            return Err(Error::InvalidNode(i));
        }
        if node.fixed {
            offsets.push(None);
            stack.push(i);
        } else {
            offsets.push(Some(rhs.len()));
            for v in [node.force, node.torque] {
                rhs.extend([v.x, v.y, v.z]);
            }
        }
    }

    let mut entries = Vec::new();
    let mut neighbors = vec![Vec::new(); nodes.len()];
    for (index, beam) in beams.iter().enumerate() {
        let section = sections.map_or_else(Section::default, |values| values[index]);
        let k = beam.static_stiffness(nodes, section, index)?;
        neighbors[beam.a].push(beam.b);
        neighbors[beam.b].push(beam.a);
        let global =
            |i: usize| offsets[if i < 6 { beam.a } else { beam.b }].map(|base| base + i % 6);
        for (i, row) in k.iter().enumerate() {
            let Some(r) = global(i) else { continue };
            for (j, &value) in row.iter().enumerate() {
                if value != 0.0 {
                    if let Some(c) = global(j) {
                        entries.push((r, c, value));
                    }
                }
            }
        }
    }
    // A floating component has rigid modes even when its load is zero.
    let mut anchored = vec![false; nodes.len()];
    while let Some(i) = stack.pop() {
        if !anchored[i] {
            anchored[i] = true;
            stack.extend_from_slice(&neighbors[i]);
        }
    }
    if anchored.contains(&false) {
        return Err(Error::Unrestrained);
    }

    let matrix = CsrMatrix::from_triplets(rhs.len(), entries).map_err(Error::Solve)?;
    // Eccentric axial loads can greatly exceed transverse loads. Use a
    // direct solve for small sectioned systems so their cancellation does
    // not depend on a residual tolerance scaled by the largest load.
    let u = if sections.is_some() && (1..=crate::dense::MAX_DOF).contains(&rhs.len()) {
        matrix.factor_lu().and_then(|lu| lu.solve(&rhs))
    } else {
        matrix.solve(&rhs, 1e-9, (rhs.len() * 10).max(50))
    }
    .map_err(Error::Solve)?;
    let triple = |i: usize| Vec3::new(u[i], u[i + 1], u[i + 2]);
    Ok(offsets
        .into_iter()
        .map(|base| match base {
            Some(i) => Displacement {
                translation: triple(i),
                rotation: triple(i + 3),
            },
            None => Displacement::default(),
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    const ELEMENT: Beam = Beam {
        a: 0,
        b: 1,
        up: Vec3::Y,
        ea: 1e5,
        gj: 2e4,
        eiy: 3e4,
        eiz: 4e4,
    };

    #[test]
    fn consistent_mass_coefficients_for_both_bending_planes() {
        let nodes = [
            Node::default(),
            Node {
                position: Vec3::X * 2.,
                ..Node::default()
            },
        ];
        let (k, m) = assemble(&nodes, &[ELEMENT], &[210.], &[3.]).unwrap();
        let entry = |i: usize, j: usize| m[12 * i + j];
        for i in 0..12 {
            for j in 0..12 {
                assert_eq!(entry(i, j), entry(j, i));
                assert_eq!(k[12 * i + j], k[12 * j + i]);
            }
        }
        // Total mass 420 kg and total polar inertia 6 kg m².
        assert_eq!(entry(0, 0), 140.);
        assert_eq!(entry(0, 6), 70.);
        assert_eq!(entry(3, 3), 2.);
        assert_eq!(entry(3, 9), 1.);
        assert_eq!(entry(1, 1), 156.);
        assert_eq!(entry(1, 7), 54.);
        assert_eq!(entry(1, 5), 44.);
        assert_eq!(entry(2, 4), -44.);
        assert_eq!(entry(1, 11), -26.);
        assert_eq!(entry(2, 10), 26.);
        assert_eq!(entry(4, 10), -12.);
        assert_eq!(entry(5, 5), 16.);
    }

    #[test]
    fn rotated_free_beam_preserves_rigid_kinetic_energy() {
        let axis = Vec3::new(1., -2., 3.).normalized();
        let nodes = [
            Node::default(),
            Node {
                position: axis * 2.,
                ..Node::default()
            },
        ];
        let (k, m) = assemble(&nodes, &[ELEMENT], &[3.], &[0.5]).unwrap();
        let zero = Vec3::ZERO;
        let normal = axis.cross(Vec3::Y).normalized();
        for (velocity, expected) in [
            ([Vec3::Z, zero, Vec3::Z, zero], 6.),
            ([zero, axis, zero, axis], 1.),
            ([zero, normal, normal.cross(axis * 2.), normal], 8.),
        ] {
            let components = velocity.map(|v| [v.x, v.y, v.z]);
            let v = components.as_flattened();
            let mv = |row: &[f64; 12]| row.iter().zip(v).map(|(a, b)| a * b).sum::<f64>();
            assert!(k.as_chunks::<12>().0.iter().all(|row| mv(row).abs() < 1e-9));
            let twice_energy: f64 = m
                .as_chunks::<12>()
                .0
                .iter()
                .map(mv)
                .zip(v)
                .map(|(a, b)| a * b)
                .sum();
            assert!((twice_energy - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn free_node_assembly_combines_two_elements_and_removes_clamps() {
        let nodes = [
            Node {
                fixed: true,
                ..Node::default()
            },
            Node {
                position: Vec3::X,
                ..Node::default()
            },
            Node {
                position: Vec3::X * 2.,
                fixed: true,
                ..Node::default()
            },
        ];
        let beams = [
            ELEMENT,
            Beam {
                a: 1,
                b: 2,
                ..ELEMENT
            },
        ];
        let (k, m) = assemble(&nodes, &beams, &[3., 6.], &[0.6, 0.9]).unwrap();
        assert_eq!(m.len(), 36);
        assert_eq!(k.len(), 36);
        assert_eq!(k[0], 2. * ELEMENT.ea);
        assert_eq!(m[0], 3.);
        assert_eq!(m[21], 0.5);
        assert!((m[11] - 3. * 22. / 420.).abs() < 1e-14);
    }

    #[test]
    fn vibration_rejects_invalid_mass_and_oversized_systems() {
        let nodes = [
            Node::default(),
            Node {
                position: Vec3::X,
                ..Node::default()
            },
        ];
        for (density, polar) in [(0., 1.), (f64::NAN, 1.), (1., -1.)] {
            assert_eq!(
                assemble(&nodes, &[ELEMENT], &[density], &[polar]),
                Err(Error::InvalidMassData)
            );
        }
        assert_eq!(
            assemble(&nodes, &[ELEMENT], &[], &[1.]),
            Err(Error::InvalidMassData)
        );
        assert_eq!(
            assemble(&[Node::default(); 43], &[], &[], &[]),
            Err(Error::TooManyDofs)
        );
    }

    #[test]
    fn chrono_cantilever_load_series() {
        // utest_FEA_beams_static.cpp, EULER_test. Compare with the bending
        // term alone since Euler–Bernoulli elements neglect shear deformation.
        let (length, e, wy, wz) = (0.4, 20.02e10, 0.012_f64, 0.025_f64);
        let eiz = e * wz * wy.powi(3) / 12.0;
        for i in 1..=5 {
            let count = i + 2;
            let load = -2.0 * i as f64;
            let mut nodes: Vec<_> = (0..=count)
                .map(|j| Node {
                    position: Vec3::X * (length * j as f64 / count as f64),
                    fixed: j == 0,
                    ..Node::default()
                })
                .collect();
            nodes[count].force = Vec3::Y * load;
            let beams: Vec<_> = (0..count)
                .map(|a| Beam {
                    a,
                    b: a + 1,
                    ea: e * wy * wz,
                    eiy: e * wy * wz.powi(3) / 12.0,
                    eiz,
                    ..ELEMENT
                })
                .collect();
            let tip = solve(&nodes, &beams).unwrap()[count];
            let expected = load * length.powi(3) / (3.0 * eiz);
            assert!((tip.translation.y / expected - 1.0).abs() < 1e-8);
            assert!((tip.rotation.z - load * length.powi(2) / (2.0 * eiz)).abs() < 1e-12);
        }
    }

    #[test]
    fn tilted_beam_combines_axial_force_torsion_and_bending() {
        let axis = Vec3::new(1.0, 2.0, 3.0).normalized();
        let z = axis.cross(Vec3::Y).normalized();
        let y = z.cross(axis);
        let nodes = [
            Node {
                fixed: true,
                ..Node::default()
            },
            Node {
                position: axis * 2.0,
                force: axis * 3.0 + z * 6.0,
                torque: axis * 4.0,
                ..Node::default()
            },
        ];
        let tip = solve(&nodes, &[ELEMENT]).unwrap()[1];
        let translation = axis * (6.0 / ELEMENT.ea) + z * (16.0 / ELEMENT.eiy);
        let rotation = axis * (8.0 / ELEMENT.gj) - y * (12.0 / ELEMENT.eiy);
        assert!((tip.translation - translation).norm() < 1e-12);
        assert!((tip.rotation - rotation).norm() < 1e-12);
    }

    #[test]
    fn rejects_parallel_up_and_free_floating_nodes() {
        let mut nodes = [
            Node::default(),
            Node {
                position: Vec3::Y,
                ..Node::default()
            },
        ];
        assert_eq!(
            solve(&nodes, &[ELEMENT]).unwrap_err(),
            Error::InvalidBeam(0)
        );
        nodes[1].position = Vec3::X;
        assert_eq!(solve(&nodes, &[ELEMENT]).unwrap_err(), Error::Unrestrained);
    }
}
