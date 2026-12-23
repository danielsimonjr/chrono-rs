//! Assembly of ChFEModelDeformation over a mesh of field elements
//! (ChFieldElementTetrahedron4 and ChFieldElementHexahedron8 on
//! ChNodeFEAfieldXYZ nodes of one ChFieldDisplacement3D), with the
//! automatic gravity of the class, nodal loads (ChFieldDataPos3D::SetLoad)
//! and fixed nodes, and the two solves of a ChSystem with a direct sparse
//! solver: `DoStaticLinear` and one step of
//! ChTimestepperEulerImplicitLinearized.
//!
//! One material serves every element, as the single `material` of the
//! class. Nodes carry no mass of their own (ChFieldDataPos3D starts with
//! zero mass): the consistent element mass ρ Nᵢ Nⱼ supplies all inertia.
//! Positions in m, velocities in m/s, forces in N, time in s.
//!
//! [crate::fea::Mesh] holds bars and corotational tetrahedra of ChMesh with
//! their own node type and explicit steps; the field elements live here.

use super::deformation::{internal_loads, krm, FieldElement};
use super::stress::{self, StressMaterial};
use crate::linear::CsrMatrix;
use crate::math::Vec3;
use crate::quadrature::{tetrahedron_rule, GaussLegendre};

/// Most nodes of one model.
pub const MAX_NODES: usize = 4_000;
/// Most elements of one model.
pub const MAX_ELEMENTS: usize = 2_000;
/// Most stored entries of the sparse LU factors, fill-in included
/// (16 bytes each, 24 MiB). With the element limit, the triplets (at most
/// 1.2 million, 28 MB)
/// and the assembled matrix (16 MiB) one solve stays below 96 MiB.
pub const MAX_FACTOR_ENTRIES: usize = 1_500_000;
/// Most gravity integration points per axis (hexahedra) or the highest
/// tetrahedron rule order.
pub const MAX_GRAVITY_POINTS: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A rejected material, element or state, as in [stress::Error].
    Material(stress::Error),
    /// A node index out of range, a repeated node in an element, a
    /// nonfinite value, a nonpositive step or a size above its limit.
    InvalidInput,
    /// No free node, a singular system matrix or a factorization above
    /// [MAX_FACTOR_ENTRIES].
    SolveFailed,
}

impl From<stress::Error> for Error {
    fn from(e: stress::Error) -> Self {
        Self::Material(e)
    }
}

#[derive(Clone, Debug)]
struct Element {
    shape: FieldElement,
    nodes: Vec<usize>,
    order: Option<usize>,
}

/// ChFEModelDeformation with its ChFieldDisplacement3D.
#[derive(Clone, Debug)]
pub struct DeformationModel {
    material: StressMaterial,
    reference: Vec<Vec3>,
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
    fixed: Vec<bool>,
    loads: Vec<Vec3>,
    elements: Vec<Element>,
    gravity: Option<(Vec3, usize)>,
    time: f64,
}

impl DeformationModel {
    /// An empty model with one material; automatic gravity off, as in the
    /// class.
    pub fn new(material: StressMaterial) -> Result<Self, Error> {
        material.validate()?;
        Ok(Self {
            material,
            reference: Vec::new(),
            positions: Vec::new(),
            velocities: Vec::new(),
            fixed: Vec::new(),
            loads: Vec::new(),
            elements: Vec::new(),
            gravity: None,
            time: 0.,
        })
    }

    pub fn material(&self) -> &StressMaterial {
        &self.material
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn node_count(&self) -> usize {
        self.reference.len()
    }
    pub fn element_count(&self) -> usize {
        self.elements.len()
    }
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }
    pub fn velocities(&self) -> &[Vec3] {
        &self.velocities
    }

    /// A node at rest at its reference position.
    pub fn add_node(&mut self, reference: Vec3) -> Result<usize, Error> {
        if !reference.is_finite() || self.reference.len() >= MAX_NODES {
            return Err(Error::InvalidInput);
        }
        self.reference.push(reference);
        self.positions.push(reference);
        self.velocities.push(Vec3::ZERO);
        self.fixed.push(false);
        self.loads.push(Vec3::ZERO);
        Ok(self.reference.len() - 1)
    }

    /// ChFieldDataState::SetFixed: a fixed node keeps its state and takes no
    /// residual.
    pub fn set_fixed(&mut self, node: usize, fixed: bool) -> Result<(), Error> {
        *self.fixed.get_mut(node).ok_or(Error::InvalidInput)? = fixed;
        Ok(())
    }

    /// ChFieldDataPos3D::SetLoad, a constant nodal force in N.
    pub fn set_load(&mut self, node: usize, force: Vec3) -> Result<(), Error> {
        if !force.is_finite() {
            return Err(Error::InvalidInput);
        }
        *self.loads.get_mut(node).ok_or(Error::InvalidInput)? = force;
        Ok(())
    }

    /// ChFieldDataPos3D::SetPos and SetPosDt.
    pub fn set_state(&mut self, node: usize, position: Vec3, velocity: Vec3) -> Result<(), Error> {
        if node >= self.reference.len() || !position.is_finite() || !velocity.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.positions[node] = position;
        self.velocities[node] = velocity;
        Ok(())
    }

    /// SetAutomaticGravity: `None` turns it off; otherwise the acceleration
    /// in m/s² and the number of points (1 to [MAX_GRAVITY_POINTS]).
    pub fn set_automatic_gravity(&mut self, gravity: Option<(Vec3, usize)>) -> Result<(), Error> {
        if let Some((g, points)) = gravity {
            if !g.is_finite() || !(1..=MAX_GRAVITY_POINTS).contains(&points) {
                return Err(Error::InvalidInput);
            }
        }
        self.gravity = gravity;
        Ok(())
    }

    /// A ChFieldElementTetrahedron4 on four nodes.
    pub fn add_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        let x = self.corners(&nodes)?;
        self.add(
            FieldElement::Tetrahedron4(std::array::from_fn(|i| x[i])),
            &nodes,
        )
    }

    /// A ChFieldElementHexahedron8 on eight nodes, in the order of the class.
    pub fn add_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        let x = self.corners(&nodes)?;
        self.add(
            FieldElement::Hexahedron8(std::array::from_fn(|i| x[i])),
            &nodes,
        )
    }

    /// SetQuadratureOrder of one element; `None` restores the default.
    pub fn set_quadrature_order(
        &mut self,
        element: usize,
        order: Option<usize>,
    ) -> Result<(), Error> {
        let e = self.elements.get(element).ok_or(Error::InvalidInput)?;
        // Reject the order before storing it: the reference state must pass.
        internal_loads(
            &e.shape,
            &self.material,
            e.shape.nodes(),
            &vec![Vec3::ZERO; e.nodes.len()],
            order,
        )?;
        self.elements[element].order = order;
        Ok(())
    }

    fn corners(&self, nodes: &[usize]) -> Result<Vec<Vec3>, Error> {
        if self.elements.len() >= MAX_ELEMENTS
            || nodes.iter().any(|&n| n >= self.reference.len())
            || (1..nodes.len()).any(|i| nodes[..i].contains(&nodes[i]))
        {
            return Err(Error::InvalidInput);
        }
        Ok(nodes.iter().map(|&n| self.reference[n]).collect())
    }

    fn add(&mut self, shape: FieldElement, nodes: &[usize]) -> Result<usize, Error> {
        // A nonpositive reference Jacobian is rejected here, not in a step.
        internal_loads(
            &shape,
            &self.material,
            shape.nodes(),
            &vec![Vec3::ZERO; nodes.len()],
            None,
        )?;
        self.elements.push(Element {
            shape,
            nodes: nodes.to_vec(),
            order: None,
        });
        Ok(self.elements.len() - 1)
    }

    // LoadAutomaticGravity: ChLoaderGravity on ChFieldElementLoadableVolume,
    // Σ Nᵢ ρ G det J w over the reference element (w / 6 on tetrahedra).
    fn gravity_loads(&self, element: &Element) -> Result<Vec<Vec3>, Error> {
        let mut q = vec![Vec3::ZERO; element.nodes.len()];
        let Some((g, points)) = self.gravity else {
            return Ok(q);
        };
        let rule: Vec<(f64, [f64; 3])> = match element.shape {
            FieldElement::Tetrahedron4(_) => tetrahedron_rule(points)
                .ok_or(Error::InvalidInput)?
                .iter()
                .map(|p| (p[3] * (1.0 / 6.0), [p[0], p[1], p[2]]))
                .collect(),
            FieldElement::Hexahedron8(_) => {
                let line = GaussLegendre::new(points).ok_or(Error::InvalidInput)?;
                let p = line.points();
                p.iter()
                    .flat_map(|a| {
                        p.iter().flat_map(move |b| {
                            p.iter()
                                .map(move |c| (a[1] * b[1] * c[1], [a[0], b[0], c[0]]))
                        })
                    })
                    .collect()
            }
        };
        let f = g * self.material.density();
        for (weight, eta) in rule {
            let n = element.shape.shape(eta);
            let (_, det) = element.shape.jacobian(eta);
            for (qi, ni) in q.iter_mut().zip(n) {
                *qi += f * ni * (det * weight);
            }
        }
        Ok(q)
    }

    fn gather(&self, element: &Element) -> (Vec<Vec3>, Vec<Vec3>) {
        (
            element.nodes.iter().map(|&n| self.positions[n]).collect(),
            element.nodes.iter().map(|&n| self.velocities[n]).collect(),
        )
    }

    /// IntLoadResidual_F of the system: per node the internal loads, the
    /// automatic gravity and the nodal load, in N; zero at fixed nodes.
    pub fn residual(&self) -> Result<Vec<Vec3>, Error> {
        let mut r: Vec<Vec3> = self
            .loads
            .iter()
            .zip(&self.fixed)
            .map(|(&l, &fixed)| if fixed { Vec3::ZERO } else { l })
            .collect();
        for e in &self.elements {
            let (x, v) = self.gather(e);
            let fi = internal_loads(&e.shape, &self.material, &x, &v, e.order)?;
            let q = self.gravity_loads(e)?;
            for (i, &n) in e.nodes.iter().enumerate() {
                if !self.fixed[n] {
                    r[n] += Vec3::new(fi[3 * i], fi[3 * i + 1], fi[3 * i + 2]) + q[i];
                }
            }
        }
        Ok(r)
    }

    // Offsets of the free nodes in the system vector.
    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        let mut size = 0;
        let offsets = self
            .fixed
            .iter()
            .map(|&fixed| {
                (!fixed).then(|| {
                    size += 3;
                    size - 3
                })
            })
            .collect();
        (offsets, size)
    }

    // k K + r R + m M over the free nodes.
    fn assemble(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        k: f64,
        r: f64,
        m: f64,
    ) -> Result<CsrMatrix, Error> {
        let capacity = self
            .elements
            .iter()
            .map(|e| 9 * e.nodes.len() * e.nodes.len())
            .sum();
        let mut triplets = Vec::with_capacity(capacity);
        for e in &self.elements {
            let (x, v) = self.gather(e);
            let h = krm(&e.shape, &self.material, &x, &v, k, r, m, e.order)?;
            let width = 3 * e.nodes.len();
            for (a, &na) in e.nodes.iter().enumerate() {
                let Some(oa) = offsets[na] else { continue };
                for (b, &nb) in e.nodes.iter().enumerate() {
                    let Some(ob) = offsets[nb] else { continue };
                    for i in 0..3 {
                        for j in 0..3 {
                            triplets.push((oa + i, ob + j, h[(3 * a + i) * width + 3 * b + j]));
                        }
                    }
                }
            }
        }
        CsrMatrix::from_triplets(size, triplets).map_err(|_| Error::SolveFailed)
    }

    fn solve(matrix: &CsrMatrix, rhs: &[f64]) -> Result<Vec<f64>, Error> {
        let lu = matrix
            .factor_lu_with_limit(MAX_FACTOR_ENTRIES)
            .map_err(|_| Error::SolveFailed)?;
        let x = lu.solve(rhs).map_err(|_| Error::SolveFailed)?;
        if x.iter().all(|v| v.is_finite()) {
            Ok(x)
        } else {
            Err(Error::SolveFailed)
        }
    }

    fn free_vector(
        offsets: &[Option<usize>],
        size: usize,
        value: impl Fn(usize) -> Vec3,
    ) -> Vec<f64> {
        let mut out = vec![0.; size];
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                let v = value(n);
                out[*o..*o + 3].copy_from_slice(&[v.x, v.y, v.z]);
            }
        }
        out
    }

    /// ChStaticLinearAnalysis (DoStaticLinear): velocities set to zero, then
    /// one solve K dx = F at the current shape. K is the material tangent of
    /// the class, without geometric stiffness, so repeated calls converge
    /// as a modified Newton method. On error the state is unchanged.
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::SolveFailed);
        }
        let mut next = self.clone();
        for (v, fixed) in next.velocities.iter_mut().zip(&next.fixed) {
            if !fixed {
                *v = Vec3::ZERO;
            }
        }
        let f = next.residual()?;
        let rhs = Self::free_vector(&offsets, size, |n| f[n]);
        let k = next.assemble(&offsets, size, 1., 0., 0.)?;
        let dx = Self::solve(&k, &rhs)?;
        for (x, offset) in next.positions.iter_mut().zip(&offsets) {
            if let Some(o) = offset {
                *x += Vec3::new(dx[*o], dx[*o + 1], dx[*o + 2]);
            }
        }
        *self = next;
        Ok(())
    }

    /// One step of ChTimestepperEulerImplicitLinearized:
    /// (M + dt R + dt² K) v₁ = M v₀ + dt F(x₀, v₀), then x₁ = x₀ + dt v₁, with
    /// the consistent mass and R, K at the start of the step. On error the
    /// state is unchanged.
    pub fn step_euler_implicit_linearized(&mut self, dt: f64) -> Result<(), Error> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::SolveFailed);
        }
        let f = self.residual()?;
        let mut rhs = Self::free_vector(&offsets, size, |n| f[n] * dt);
        // IntLoadResidual_Mv: element by element, velocities of fixed nodes
        // taken as zero.
        for e in &self.elements {
            let (x, v) = self.gather(e);
            let m = krm(&e.shape, &self.material, &x, &v, 0., 0., 1., e.order)?;
            let width = 3 * e.nodes.len();
            for (a, &na) in e.nodes.iter().enumerate() {
                let Some(oa) = offsets[na] else { continue };
                for i in 0..3 {
                    let mut sum = 0.;
                    for (b, &nb) in e.nodes.iter().enumerate() {
                        if offsets[nb].is_none() {
                            continue;
                        }
                        let w = self.velocities[nb];
                        for (j, wj) in [w.x, w.y, w.z].into_iter().enumerate() {
                            sum += m[(3 * a + i) * width + 3 * b + j] * wj;
                        }
                    }
                    rhs[oa + i] += sum;
                }
            }
        }
        let h = self.assemble(&offsets, size, dt * dt, dt, 1.)?;
        let v1 = Self::solve(&h, &rhs)?;
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                self.velocities[n] = Vec3::new(v1[*o], v1[*o + 1], v1[*o + 2]);
                self.positions[n] += self.velocities[n] * dt;
            }
        }
        self.time += dt;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
