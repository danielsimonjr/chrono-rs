//! Assembly of ChFEModelDeformation over a mesh of field elements
//! (ChFieldElementTetrahedron4 and ChFieldElementHexahedron8 on
//! ChNodeFEAfieldXYZ nodes of one ChFieldDisplacement3D), with the
//! automatic gravity of the class, nodal loads (ChFieldDataPos3D::SetLoad)
//! and fixed nodes, and the two solves of a ChSystem with a direct sparse
//! solver: `DoStaticLinear`, the Newton loop of ChStaticNonLinearAnalysis
//! (`DoStaticNonlinear`), one step of ChTimestepperEulerImplicitLinearized
//! and one step of ChTimestepperEulerImplicit with its Newton loop.
//!
//! The tangent of every solve is the material tangent of the class, without
//! geometric stiffness, so the Newton loops converge linearly.
//!
//! One material serves every element, as the single `material` of the
//! class. Nodes carry no mass of their own (ChFieldDataPos3D starts with
//! zero mass): the consistent element mass ρ Nᵢ Nⱼ supplies all inertia.
//! Positions in m, velocities in m/s, forces in N, time in s.
//!
//! A material with history (see [stress::plastic]) keeps its point data
//! here, as the `matpoints_data` of the class. The end of each solve
//! (StateOnEndStep, which ChSystem.h:795 documents as called "after the
//! state has been updated") commits the point data of the final state.
//! The nonlinear static analysis also commits after each iteration that
//! does not stop the loop (ChStaticAnalysis.cpp:207-210). The compiled
//! solvers commit instead the trial of their last residual: DoStaticLinear
//! and a linearized step commit the start of the solve, the correction
//! test of the static analysis and a terminated Newton step one correction
//! behind. [DeformationModel::set_compiled_quirks] gives that result.
//!
//! [crate::fea::Mesh] holds bars and corotational tetrahedra of ChMesh with
//! their own node type and explicit steps; the field elements live here.

use super::deformation::{
    internal_loads, internal_loads_with_data, krm, krm_with_data, point_tensors, Expansion,
    FieldElement, PointTensors,
};
use super::face::FieldFace;
use super::fe_model::FieldModel;
use super::node_field::{free_offsets, FieldData, FieldKind};
use super::stress::{self, StressMaterial};
use super::visual::AuxiliaryData;
use crate::constrained_hht::ImplicitSettings;
use crate::linear::CsrMatrix;
use crate::math::Vec3;
use crate::matrix::wrms_norm;
use crate::quadrature::{tetrahedron_rule, GaussLegendre};
use crate::truss::{StaticAnalysis, StaticTolerance};

/// Most nodes of one model.
pub const MAX_NODES: usize = 4_000;
/// Most elements of one model.
pub const MAX_ELEMENTS: usize = 2_000;
/// Most pressure loads on one displacement field.
pub const MAX_PRESSURES: usize = 6 * MAX_ELEMENTS;
/// Most stored entries of the sparse LU factors, fill-in included. The
/// solves factor in the approximate minimum degree order of the system,
/// so the fill follows the mesh and not the node numbers. The factors
/// share one store that never grows past the limit, so a refusal holds at
/// most 16 bytes per entry. Measured through WebAssembly
/// (rust/tests/field_memory.mjs): an accepted cube of 11 × 11 × 11
/// hexahedra (2.9 million entries) peaks at 65 MiB, and the cube with 80
/// overlaid hexahedra of 2 to 9 cells, refused at the limit, at 79 MiB.
pub const MAX_FACTOR_ENTRIES: usize = 4_000_000;
/// Most gravity integration points per axis (hexahedra) or the highest
/// tetrahedron rule order.
pub const MAX_GRAVITY_POINTS: usize = 5;
/// Most Newton iterations of one static analysis or one implicit step: each
/// one assembles and factors the system matrix.
pub const MAX_NEWTON_ITERATIONS: usize = 1_000;
/// Most stored values of point data in one model (1 MiB for the committed
/// and 1 MiB for the trial data): 2 730 hexahedra at the default order with
/// one plastic material.
pub const MAX_POINT_VALUES: usize = 1 << 17;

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
    /// A Newton loop of ChTimestepperEulerImplicit used all its iterations
    /// with `accept_terminated` off, where the class throws.
    NotConverged,
}

/// The outcome of a Newton loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NewtonReport {
    /// Linear solves of the call (GetNumStepIterations of an implicit step).
    pub iterations: usize,
    /// True when the stopping test passed; false when the loop used all its
    /// iterations and kept the last iterate.
    pub converged: bool,
}

impl From<stress::Error> for Error {
    fn from(e: stress::Error) -> Self {
        Self::Material(e)
    }
}

#[derive(Clone, Debug)]
pub(super) struct Element {
    pub(super) shape: FieldElement,
    pub(super) nodes: Vec<usize>,
    pub(super) order: Option<usize>,
    // Range of the point data of the element.
    pub(super) data: std::ops::Range<usize>,
    // Set by RemoveElement: the id stays, the element leaves the sums.
    pub(super) removed: bool,
}

// The thermal stretch of ChFEModelThermoDeformation: coefficient, rest
// temperature and nodal temperatures.
#[derive(Clone, Debug)]
pub(super) struct Stretch {
    pub(super) coefficient: f64,
    pub(super) rest: f64,
    pub(super) temperatures: Vec<f64>,
}

/// Constant ChLoaderPressure on a displacement-field face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FacePressure {
    /// Element index returned by the model.
    pub element: usize,
    /// Local face index of the element.
    pub face: usize,
    /// Signed pressure in Pa, positive into the solid.
    pub pressure: f64,
    /// Triangle rule (1–5) or Gauss points per axis (1–10).
    pub order: usize,
    /// Use the historical face 3 Jacobian of ChFieldTetrahedron4Face.
    pub compiled_quirks: bool,
}

#[derive(Clone, Debug)]
struct PressureForces {
    element: usize,
    // The reference geometry fixes the forces independently of node constraints.
    forces: Vec<(usize, Vec3)>,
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
    pressures: Vec<PressureForces>,
    elements: Vec<Element>,
    gravity: Option<(Vec3, usize)>,
    time: f64,
    // Committed and trial point data of every element.
    committed: Vec<f64>,
    trial: Vec<f64>,
    // Set by the thermo-deformation model only.
    pub(super) stretch: Option<Stretch>,
    pub(super) gravity_density: Option<f64>,
    compiled_quirks: bool,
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
            pressures: Vec::new(),
            elements: Vec::new(),
            gravity: None,
            time: 0.,
            committed: Vec::new(),
            trial: Vec::new(),
            stretch: None,
            gravity_density: None,
            compiled_quirks: false,
        })
    }

    pub fn material(&self) -> &StressMaterial {
        &self.material
    }

    /// With `compiled_quirks` each solve commits the point data of its last
    /// residual, as the compiled solvers do; by default it commits those of
    /// the final state (see the module documentation). The linearized step
    /// then also damps twice, as compiled.
    pub fn set_compiled_quirks(&mut self, compiled_quirks: bool) {
        self.compiled_quirks = compiled_quirks;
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
    /// Node indices of an element, in the order given to it.
    pub fn element_nodes(&self, element: usize) -> Option<&[usize]> {
        self.elements.get(element).map(|e| e.nodes.as_slice())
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

    /// SetQuadratureOrder of one element; `None` restores the default. The
    /// points of the new order start without history. The class sizes its
    /// point arrays once, at the first solve (InitialDataSetup,
    /// ChFEModel.h:305), so a higher order after it writes past their end
    /// (ChFEModelDeformation.h:142); here they follow the order.
    pub fn set_quadrature_order(
        &mut self,
        element: usize,
        order: Option<usize>,
    ) -> Result<(), Error> {
        let e = self.elements.get(element).ok_or(Error::InvalidInput)?;
        let width = self.material.point_width()
            * e.shape
                .point_count(order.unwrap_or(e.shape.default_order()))?;
        if self.committed.len() - e.data.len() + width > MAX_POINT_VALUES {
            return Err(Error::InvalidInput);
        }
        // Reject the order before storing it: the reference state must pass.
        internal_loads(
            &e.shape,
            &self.material,
            e.shape.nodes(),
            &vec![Vec3::ZERO; e.nodes.len()],
            order,
        )?;
        // The points of the new order start without history.
        let old = e.data.clone();
        let shift = width as isize - old.len() as isize;
        self.committed
            .splice(old.clone(), std::iter::repeat_n(0., width));
        self.trial.clone_from(&self.committed);
        for e in &mut self.elements[element + 1..] {
            e.data =
                e.data.start.saturating_add_signed(shift)..e.data.end.saturating_add_signed(shift);
        }
        let e = &mut self.elements[element];
        e.order = order;
        e.data = old.start..old.start + width;
        Ok(())
    }

    /// Committed point data of one element: [StressMaterial::point_width]
    /// values per integration point, in quadrature order (for a plastic
    /// material the plastic strain in engineering order xx, yy, zz, xy, yz,
    /// xz).
    pub fn point_data(&self, element: usize) -> Option<&[f64]> {
        let e = self.elements.get(element)?;
        Some(&self.committed[e.data.clone()])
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
        let width = self.material.point_width() * shape.point_count(shape.default_order())?;
        if self.committed.len() + width > MAX_POINT_VALUES {
            return Err(Error::InvalidInput);
        }
        // A nonpositive reference Jacobian is rejected here, not in a step.
        internal_loads(
            &shape,
            &self.material,
            shape.nodes(),
            &vec![Vec3::ZERO; nodes.len()],
            None,
        )?;
        let start = self.committed.len();
        self.committed.resize(start + width, 0.);
        self.trial.resize(start + width, 0.);
        self.elements.push(Element {
            shape,
            nodes: nodes.to_vec(),
            order: None,
            data: start..start + width,
            removed: false,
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
        let f = g * self.gravity_density.unwrap_or(self.material.density());
        for (weight, eta) in rule {
            let n = element.shape.shape(eta);
            let (_, det) = element.shape.jacobian(eta);
            for (qi, ni) in q.iter_mut().zip(n) {
                *qi += f * ni * (det * weight);
            }
        }
        Ok(q)
    }

    fn element_temperatures(&self, element: &Element) -> Option<Vec<f64>> {
        self.stretch
            .as_ref()
            .map(|s| element.nodes.iter().map(|&n| s.temperatures[n]).collect())
    }

    fn element_loads(&self, e: &Element, trial: &mut [f64]) -> Result<Vec<f64>, Error> {
        let (x, v) = self.gather(e);
        let t = self.element_temperatures(e);
        let expansion = self
            .stretch
            .as_ref()
            .zip(t.as_deref())
            .map(|(s, t)| Expansion {
                temperatures: t,
                coefficient: s.coefficient,
                rest: s.rest,
            });
        Ok(internal_loads_with_data(
            &e.shape,
            &self.material,
            &x,
            &v,
            expansion,
            e.order,
            &self.committed[e.data.clone()],
            trial,
        )?)
    }

    fn element_krm(&self, e: &Element, factors: [f64; 3]) -> Result<Vec<f64>, Error> {
        let (x, v) = self.gather(e);
        let t = self.element_temperatures(e);
        let expansion = self
            .stretch
            .as_ref()
            .zip(t.as_deref())
            .map(|(s, t)| Expansion {
                temperatures: t,
                coefficient: s.coefficient,
                rest: s.rest,
            });
        Ok(krm_with_data(
            &e.shape,
            &self.material,
            &x,
            &v,
            expansion,
            factors,
            e.order,
            &self.committed[e.data.clone()],
        )?)
    }

    fn gather(&self, element: &Element) -> (Vec<Vec3>, Vec<Vec3>) {
        (
            element.nodes.iter().map(|&n| self.positions[n]).collect(),
            element.nodes.iter().map(|&n| self.velocities[n]).collect(),
        )
    }

    /// Add a pressure load on a displacement-field face. Each call adds to
    /// the existing loads. The force stays attached to its original nodes.
    pub fn add_pressure(&mut self, load: FacePressure) -> Result<usize, Error> {
        if self.pressures.len() >= MAX_PRESSURES {
            return Err(Error::InvalidInput);
        }
        let e = self
            .elements
            .get(load.element)
            .filter(|e| !e.removed)
            .ok_or(Error::InvalidInput)?;
        let face = FieldFace::new(e.shape, load.face).ok_or(Error::InvalidInput)?;
        let q = face.pressure_load(load.pressure, load.order, load.compiled_quirks)?;
        let nodes = face.node_indices().into_iter().map(|i| e.nodes[i]);
        self.pressures.push(PressureForces {
            element: load.element,
            forces: nodes.zip(q).collect(),
        });
        Ok(self.pressures.len() - 1)
    }

    /// IntLoadResidual_F of the system: per node the internal loads, the
    /// automatic gravity, nodal load and pressure, in N; zero at fixed nodes.
    pub fn residual(&self) -> Result<Vec<Vec3>, Error> {
        Ok(self.evaluate()?.0)
    }

    // The residual and the trial point data it computes.
    fn evaluate(&self) -> Result<(Vec<Vec3>, Vec<f64>), Error> {
        let mut trial = self.committed.clone();
        let mut r: Vec<Vec3> = self
            .loads
            .iter()
            .zip(&self.fixed)
            .map(|(&l, &fixed)| if fixed { Vec3::ZERO } else { l })
            .collect();
        for e in self.elements.iter().filter(|e| !e.removed) {
            let fi = self.element_loads(e, &mut trial[e.data.clone()])?;
            let q = self.gravity_loads(e)?;
            for (i, &n) in e.nodes.iter().enumerate() {
                if !self.fixed[n] {
                    r[n] += Vec3::new(fi[3 * i], fi[3 * i + 1], fi[3 * i + 2]) + q[i];
                }
            }
        }
        for load in &self.pressures {
            if self.elements[load.element].removed {
                continue;
            }
            for &(n, force) in &load.forces {
                if !self.fixed[n] {
                    r[n] += force;
                    if !r[n].is_finite() {
                        return Err(Error::InvalidInput);
                    }
                }
            }
        }
        Ok((r, trial))
    }

    // LoadResidual_F inside a solve: keeps the trial point data.
    pub(super) fn record_residual(&mut self) -> Result<Vec<Vec3>, Error> {
        let (r, trial) = self.evaluate()?;
        self.trial = trial;
        Ok(r)
    }

    // StateOnEndStep: ComputeUpdateEndStep commits the trial point data,
    // by default those of the current state.
    pub(super) fn end_step(&mut self) -> Result<(), Error> {
        if !self.compiled_quirks && !self.committed.is_empty() {
            self.record_residual()?;
        }
        Ok(self.material.end_step(&mut self.committed, &self.trial)?)
    }

    // Offsets of the free nodes in the system vector.
    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        free_offsets(self.fixed.iter().copied(), 3)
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
        for e in self.elements.iter().filter(|e| !e.removed) {
            let h = self.element_krm(e, [k, r, m])?;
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
            .factor_lu_ordered(MAX_FACTOR_ENTRIES)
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
        let f = next.record_residual()?;
        let rhs = Self::free_vector(&offsets, size, |n| f[n]);
        let k = next.assemble(&offsets, size, 1., 0., 0.)?;
        let dx = Self::solve(&k, &rhs)?;
        for (x, offset) in next.positions.iter_mut().zip(&offsets) {
            if let Some(o) = offset {
                *x += Vec3::new(dx[*o], dx[*o + 1], dx[*o + 2]);
            }
        }
        next.end_step()?;
        *self = next;
        Ok(())
    }

    fn free_positions(&self, offsets: &[Option<usize>], size: usize) -> Vec<f64> {
        Self::free_vector(offsets, size, |n| self.positions[n])
    }

    fn scatter(&mut self, offsets: &[Option<usize>], x: &[f64], v: Option<&[f64]>) {
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = *offset {
                self.positions[n] = Vec3::new(x[o], x[o + 1], x[o + 2]);
                if let Some(v) = v {
                    self.velocities[n] = Vec3::new(v[o], v[o + 1], v[o + 2]);
                }
            }
        }
    }

    // (r R + M) w for the free coordinates `w`, element by element; fixed
    // nodes take no part. IntLoadResidual_Mv is r = 0.
    fn mass_times(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        w: &[f64],
        r: f64,
    ) -> Result<Vec<f64>, Error> {
        let mut out = vec![0.; size];
        for e in self.elements.iter().filter(|e| !e.removed) {
            let (x, v) = self.gather(e);
            let m = if r == 0. {
                krm(&e.shape, &self.material, &x, &v, 0., 0., 1., e.order)?
            } else {
                self.element_krm(e, [0., r, 1.])?
            };
            let width = 3 * e.nodes.len();
            for (a, &na) in e.nodes.iter().enumerate() {
                let Some(oa) = offsets[na] else { continue };
                for i in 0..3 {
                    let mut sum = 0.;
                    for (b, &nb) in e.nodes.iter().enumerate() {
                        let Some(ob) = offsets[nb] else { continue };
                        for j in 0..3 {
                            sum += m[(3 * a + i) * width + 3 * b + j] * w[ob + j];
                        }
                    }
                    out[oa + i] += sum;
                }
            }
        }
        Ok(out)
    }

    /// ChSystem::DoStaticAnalysis: [StaticAnalysis::Linear] is
    /// [Self::solve_static_linear]; [StaticAnalysis::Nonlinear] is
    /// ChStaticNonLinearAnalysis (ChSystem::DoStaticNonlinear(n) is
    /// `max_iterations: n` with the default correction test). Velocities
    /// are set to zero, then each iteration solves K dx = F at the current
    /// shape. The correction test stops when the WRMS norm of the change of
    /// the free positions, with weights 1 / (relative |x| + absolute), is
    /// below one; the residual test stops before the solve when |F|∞ is
    /// below its tolerance. A loop that uses all its iterations keeps the
    /// last iterate. On error the state is unchanged.
    pub fn solve_static(&mut self, analysis: StaticAnalysis) -> Result<NewtonReport, Error> {
        let (max_iterations, tolerance) = match analysis {
            StaticAnalysis::Linear => {
                self.solve_static_linear()?;
                return Ok(NewtonReport {
                    iterations: 1,
                    converged: true,
                });
            }
            StaticAnalysis::Nonlinear {
                max_iterations,
                tolerance,
            } => (max_iterations, tolerance),
        };
        let valid = match tolerance {
            StaticTolerance::Residual(tol) => tol.is_finite() && tol > 0.,
            StaticTolerance::Correction { relative, absolute } => {
                relative.is_finite() && relative >= 0. && absolute.is_finite() && absolute > 0.
            }
        };
        if !valid || max_iterations > MAX_NEWTON_ITERATIONS {
            return Err(Error::InvalidInput);
        }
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
        let mut x = next.free_positions(&offsets, size);
        let mut report = NewtonReport {
            iterations: 0,
            converged: false,
        };
        // An exhausted loop has committed its final state already.
        let mut stale = true;
        for _ in 0..max_iterations {
            stale = true;
            let f = next.record_residual()?;
            let rhs = Self::free_vector(&offsets, size, |n| f[n]);
            if let StaticTolerance::Residual(tol) = tolerance {
                if rhs.iter().fold(0f64, |a, r| a.max(r.abs())) < tol {
                    report.converged = true;
                    break;
                }
            }
            let k = next.assemble(&offsets, size, 1., 0., 0.)?;
            let dx = Self::solve(&k, &rhs)?;
            report.iterations += 1;
            let x_new: Vec<f64> = x.iter().zip(&dx).map(|(a, d)| a + d).collect();
            if let StaticTolerance::Correction { relative, absolute } = tolerance {
                let correction: Vec<f64> = x_new.iter().zip(&x).map(|(a, b)| a - b).collect();
                let weights: Vec<f64> = x_new
                    .iter()
                    .map(|a| 1. / (relative * a.abs() + absolute))
                    .collect();
                let norm = wrms_norm(&correction, &weights).ok_or(Error::SolveFailed)?;
                report.converged = norm < 1.;
            }
            x = x_new;
            next.scatter(&offsets, &x, None);
            if report.converged {
                break;
            }
            next.end_step()?;
            stale = false;
        }
        if stale {
            next.end_step()?;
        }
        *self = next;
        Ok(report)
    }

    /// One step of ChTimestepperEulerImplicit: from the prediction
    /// x = x₀ + dt v₀, v = v₀, Newton iterations on
    /// R = dt F(x, v) + M (v₀ − v), each solving (M + dt R + dt² K) Δv = R at
    /// the iterate, then v += Δv, x = x₀ + dt v. The loop stops before the
    /// solve when |R|∞ < `state_tolerance` (abstolS, in N s) or after
    /// `max_iterations` solves; only these two settings and
    /// `accept_terminated` act here (no constraints). A loop that ends
    /// without convergence keeps its last iterate, or returns
    /// [Error::NotConverged] when `accept_terminated` is off. On error the
    /// state is unchanged.
    pub fn step_euler_implicit(
        &mut self,
        dt: f64,
        settings: ImplicitSettings,
    ) -> Result<NewtonReport, Error> {
        euler_implicit(self, dt, settings)
    }

    /// One step of ChTimestepperEulerImplicitLinearized:
    /// (M + dt R + dt² K) v₁ = (M + dt R) v₀ + dt F(x₀, v₀), then
    /// x₁ = x₀ + dt v₁, with the consistent mass and R, K at the start of the
    /// step: the first Newton iteration of implicit Euler, as the class
    /// documents. The compiled step leaves out dt R v₀
    /// (ChTimestepperImplicit.cpp:557-566) and so damps twice;
    /// [Self::set_compiled_quirks] gives that. On error the state is
    /// unchanged.
    pub fn step_euler_implicit_linearized(&mut self, dt: f64) -> Result<(), Error> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::SolveFailed);
        }
        let (f, start_trial) = self.evaluate()?;
        let mut rhs = Self::free_vector(&offsets, size, |n| f[n] * dt);
        // IntLoadResidual_Mv, velocities of fixed nodes taken as zero.
        let v0 = Self::free_vector(&offsets, size, |n| self.velocities[n]);
        // The force holds -R v0, so the matrix dt R needs dt R v0 on this side.
        let damping = if self.compiled_quirks { 0. } else { dt };
        let momentum = self.mass_times(&offsets, size, &v0, damping)?;
        for (r, mv) in rhs.iter_mut().zip(momentum) {
            *r += mv;
        }
        let h = self.assemble(&offsets, size, dt * dt, dt, 1.)?;
        let v1 = Self::solve(&h, &rhs)?;
        let mut next = self.clone();
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                next.velocities[n] = Vec3::new(v1[*o], v1[*o + 1], v1[*o + 2]);
                next.positions[n] += next.velocities[n] * dt;
            }
        }
        next.time += dt;
        // The compiled step commits the trial of the residual at its start.
        next.trial = start_trial;
        next.end_step()?;
        *self = next;
        Ok(())
    }
}

/// A model that ChTimestepperEulerImplicit advances, seen through its free
/// coordinates (fixed nodes take no part).
pub(crate) trait Implicit: Clone {
    /// Free coordinates at position and velocity level.
    fn gather(&self) -> (Vec<f64>, Vec<f64>);
    fn scatter(&mut self, x: &[f64], v: &[f64]);
    /// dt F + M w at the current state (LoadResidual_F and LoadResidual_Mv);
    /// keeps the trial point data.
    fn newton_residual(&mut self, dt: f64, w: &[f64]) -> Result<Vec<f64>, Error>;
    /// (M + dt R + dt² K)⁻¹ rhs with the tangents at the current state; a
    /// model with constraints also updates its multipliers here.
    fn newton_solve(&mut self, dt: f64, rhs: &[f64]) -> Result<Vec<f64>, Error>;
    fn time(&self) -> f64;
    fn set_time(&mut self, time: f64);
    /// StateOnEndStep: commits the point data of the step.
    fn end_step(&mut self) -> Result<(), Error> {
        Ok(())
    }
    /// The start of a step: the multipliers of the constraints restart
    /// from zero, as in OnAdvance.
    fn begin_step(&mut self) {}
}

/// ChTimestepperEulerImplicit::OnAdvance on any [Implicit] model; see
/// [DeformationModel::step_euler_implicit].
pub(crate) fn euler_implicit<T: Implicit>(
    model: &mut T,
    dt: f64,
    settings: ImplicitSettings,
) -> Result<NewtonReport, Error> {
    if !(dt.is_finite() && dt > 0.)
        || !settings.valid()
        || settings.max_iterations > MAX_NEWTON_ITERATIONS
        || !(model.time() + dt).is_finite()
    {
        return Err(Error::InvalidInput);
    }
    let (x0, v0) = model.gather();
    if v0.is_empty() {
        return Err(Error::SolveFailed);
    }
    let mut v = v0.clone();
    let mut x: Vec<f64> = x0.iter().zip(&v0).map(|(a, b)| a + b * dt).collect();
    let mut next = model.clone();
    next.begin_step();
    let mut report = NewtonReport {
        iterations: 0,
        converged: false,
    };
    for _ in 0..settings.max_iterations {
        next.scatter(&x, &v);
        let dv: Vec<f64> = v0.iter().zip(&v).map(|(a, b)| a - b).collect();
        let rhs = next.newton_residual(dt, &dv)?;
        if rhs.iter().fold(0f64, |a, r| a.max(r.abs())) < settings.state_tolerance {
            report.converged = true;
            break;
        }
        let ds = next.newton_solve(dt, &rhs)?;
        report.iterations += 1;
        for (vi, d) in v.iter_mut().zip(&ds) {
            *vi += d;
        }
        x = x0.iter().zip(&v).map(|(a, b)| a + b * dt).collect();
    }
    if !report.converged && !settings.accept_terminated {
        return Err(Error::NotConverged);
    }
    next.scatter(&x, &v);
    next.set_time(model.time() + dt);
    next.end_step()?;
    *model = next;
    Ok(report)
}

impl Implicit for DeformationModel {
    fn gather(&self) -> (Vec<f64>, Vec<f64>) {
        let (offsets, size) = self.offsets();
        (
            self.free_positions(&offsets, size),
            Self::free_vector(&offsets, size, |n| self.velocities[n]),
        )
    }
    fn scatter(&mut self, x: &[f64], v: &[f64]) {
        let (offsets, _) = self.offsets();
        DeformationModel::scatter(self, &offsets, x, Some(v));
    }
    fn newton_residual(&mut self, dt: f64, w: &[f64]) -> Result<Vec<f64>, Error> {
        let (offsets, size) = self.offsets();
        let f = self.record_residual()?;
        let mut rhs = self.mass_times(&offsets, size, w, 0.)?;
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = *offset {
                let fd = f[n] * dt;
                for (r, q) in rhs[o..o + 3].iter_mut().zip([fd.x, fd.y, fd.z]) {
                    *r += q;
                }
            }
        }
        Ok(rhs)
    }
    fn newton_solve(&mut self, dt: f64, rhs: &[f64]) -> Result<Vec<f64>, Error> {
        let (offsets, size) = self.offsets();
        let h = self.assemble(&offsets, size, dt * dt, dt, 1.)?;
        Self::solve(&h, rhs)
    }
    fn time(&self) -> f64 {
        self.time
    }
    fn set_time(&mut self, time: f64) {
        self.time = time;
    }
    fn end_step(&mut self) -> Result<(), Error> {
        DeformationModel::end_step(self)
    }
}

#[cfg(test)]
mod tests;

impl FieldModel for DeformationModel {
    /// One ChFieldDisplacement3D.
    fn field_kinds(&self) -> &'static [FieldKind] {
        &[FieldKind::Displacement3D]
    }
    fn element_slots(&self) -> usize {
        self.elements.len()
    }
    fn element_at(&self, id: usize) -> Option<(&FieldElement, &[usize])> {
        self.elements
            .get(id)
            .filter(|e| !e.removed)
            .map(|e| (&e.shape, e.nodes.as_slice()))
    }
    fn remove_element(&mut self, id: usize) -> bool {
        match self.elements.get_mut(id) {
            Some(e) if !e.removed => {
                e.removed = true;
                true
            }
            _ => false,
        }
    }
    fn node_reference(&self, node: usize) -> Option<Vec3> {
        self.reference.get(node).copied()
    }
    fn quadrature_order(&self, id: usize) -> Option<usize> {
        let e = self.elements.get(id).filter(|e| !e.removed)?;
        Some(e.order.unwrap_or(e.shape.default_order()))
    }
    /// ChFieldDataAuxiliaryDeformation.
    fn auxiliary_data(&self, id: usize) -> Result<Vec<AuxiliaryData>, Error> {
        let all = self.point_tensors(id).transpose()?.unwrap_or_default();
        let one = |t| AuxiliaryData {
            tensors: Some(t),
            heat_flux: None,
        };
        Ok(all.into_iter().map(one).collect())
    }
    fn model_nodes(&self) -> usize {
        self.reference.len()
    }
    /// ChFieldDataPos3D: State the position, StateDt the speed, Load the
    /// nodal force.
    fn node_data(&self, node: usize, field: usize) -> Option<FieldData> {
        if field != 0 || node >= self.reference.len() {
            return None;
        }
        let mut d = FieldData::new(FieldKind::Displacement3D)?;
        d.set_pos(self.positions[node]).ok()?;
        d.set_pos_dt(self.velocities[node]).ok()?;
        d.set_load3(self.loads[node]).ok()?;
        d.set_fixed(self.fixed[node]);
        Some(d)
    }
}

impl DeformationModel {
    /// get_data_per_matpoint_aux of one element: the
    /// ChFieldDataAuxiliaryDeformation of each point (F, F_m and S) at the
    /// current state with the committed point data, as the internal loads
    /// store it. None for an unknown or removed element.
    pub fn point_tensors(&self, element: usize) -> Option<Result<Vec<PointTensors>, Error>> {
        let e = self.elements.get(element).filter(|e| !e.removed)?;
        let (x, v) = self.gather(e);
        let t = self.element_temperatures(e);
        let expansion = self
            .stretch
            .as_ref()
            .zip(t.as_deref())
            .map(|(s, t)| Expansion {
                temperatures: t,
                coefficient: s.coefficient,
                rest: s.rest,
            });
        Some(
            point_tensors(
                &e.shape,
                &self.material,
                &x,
                &v,
                expansion,
                e.order,
                &self.committed[e.data.clone()],
            )
            .map_err(Error::from),
        )
    }

    /// GetAutomaticGravity with its acceleration and number of points; None
    /// when off.
    pub fn automatic_gravity(&self) -> Option<(Vec3, usize)> {
        self.gravity
    }
}
