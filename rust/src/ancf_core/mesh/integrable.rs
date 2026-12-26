//! [`MeshSystem`]: a [`Mesh`] as the `ChIntegrableIIorder` that a [`Timestepper`](crate::timestepper::Timestepper)
//! advances, the view that `ChSystem` gives of a `ChMesh` with bodies and links. The only contacts are those of the
//! skin of the mesh with itself.
use super::{
    skin::Skin, ContactMaterial, Element, Error, Link, Mesh, Row, System, MAX_FACTOR_ENTRIES,
};
use crate::{
    linear::{CsrMatrix, LinearError, SparseLu},
    physics::Smc,
    timestepper::{Correction, Integrable},
};

/// Largest number of stored entries of the factors of a [`MeshSystem`]. In WebAssembly it is half of the limit of
/// [`Mesh`], as the state of a tire and the messages of its node share the memory.
const MAX_STEP_ENTRIES: usize = if cfg!(target_arch = "wasm32") {
    MAX_FACTOR_ENTRIES / 2
} else {
    MAX_FACTOR_ENTRIES
};

/// The factors of `S A S` with the diagonal scales `S` of [`balance`].
#[derive(Clone)]
struct Factors {
    lu: SparseLu,
    scales: Vec<f64>,
}

impl Factors {
    fn solve(&self, mut rhs: Vec<f64>) -> Result<Vec<f64>, LinearError> {
        for (r, s) in rhs.iter_mut().zip(&self.scales) {
            *r *= s;
        }
        let mut x = self.lu.solve(&rhs)?;
        for (x, s) in x.iter_mut().zip(&self.scales) {
            *x *= s;
        }
        Ok(x)
    }
}

/// Scale the symmetric pattern `A` of `size` unknowns and its constraint rows to `S A S` with unit diagonal entries and
/// constraint coefficients of at most one, and return `S`. The rows of the positions, slopes and curvatures of ANCF
/// nodes differ by many orders of magnitude; unscaled they make the factorization leave its sparse order.
fn balance(a: &mut System, size: usize) -> Vec<f64> {
    let System::Sparse {
        offsets,
        columns,
        values,
        ..
    } = a
    else {
        return Vec::new();
    };
    let n = offsets.len() - 1;
    let mut scales = vec![1.; n];
    for i in 0..n {
        let row = offsets[i]..offsets[i + 1];
        let largest = if i < size {
            let diagonal = row.filter(|&k| columns[k] == i).map(|k| values[k].abs());
            diagonal.sum::<f64>().sqrt()
        } else {
            let scaled = row.filter(|&k| columns[k] < size);
            scaled
                .map(|k| (values[k] * scales[columns[k]]).abs())
                .fold(0., f64::max)
        };
        let scale = largest.recip();
        if largest > 0. && scale.is_finite() {
            scales[i] = scale;
        }
    }
    for i in 0..n {
        for k in offsets[i]..offsets[i + 1] {
            values[k] *= scales[i] * scales[columns[k]];
        }
    }
    scales
}

/// A mesh with the terms of its equations at the last scattered state: `M a = F + Cqᵀ L`, `C = 0`.
///
/// The forces are evaluated once for each state, when the timestepper scatters it. After a change of
/// [`Self::mesh_mut`] call [`Self::refresh`] or [`Self::start_step`] before the next step. An evaluation that fails
/// is kept and fails the next solve: see [`Self::error`].
#[derive(Clone)]
pub struct MeshSystem<E: Element> {
    mesh: Mesh<E>,
    offsets: Vec<Option<usize>>,
    size: usize,
    /// The matrix of a correction, all zero.
    pattern: System,
    /// The mass matrix. The one of a mesh with rotating shells depends on the state.
    mass: CsrMatrix,
    mass_pattern: System,
    constant_mass: bool,
    forces: Vec<f64>,
    /// The constraint rows at the scattered state.
    rows: Vec<Row>,
    /// The rows of the last `LoadConstraintJacobians`.
    kept: Vec<Row>,
    multipliers: Vec<f64>,
    factors: Option<Factors>,
    skin: Option<Skin>,
    error: Option<Error>,
}

/// Positions, velocities, accelerations, reactions and time of a [`MeshSystem`].
#[derive(Clone, Debug)]
pub struct SavedState {
    positions: Vec<f64>,
    velocities: Vec<f64>,
    accelerations: Vec<f64>,
    multipliers: Vec<f64>,
    time: f64,
}

impl<E: Element> std::fmt::Debug for MeshSystem<E> {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.debug_struct("MeshSystem")
            .field("velocities", &self.size)
            .field("constraints", &self.rows.len())
            .field("time", &self.mesh.time)
            .field("error", &self.error)
            .finish()
    }
}

impl<E: Element> MeshSystem<E> {
    /// The system of `mesh`. A mesh without free nodes, with an unsupported number of unknowns or with contacts is
    /// refused, as is one whose forces cannot be evaluated.
    pub fn new(mut mesh: Mesh<E>) -> Result<Self, Error> {
        let (offsets, size) = mesh.offsets();
        if size == 0 || mesh.contact.is_some() {
            return Err(Error::InvalidInput);
        }
        let rows = mesh.rows();
        let pattern = mesh.system(&offsets, size, &rows, true)?;
        let mass_pattern = mesh.system(&offsets, size, &[], true)?;
        let forces = mesh.forces(&offsets, size)?;
        let rotates = |e: &E| (0..e.node_count()).any(|slot| e.slot_rotates(slot));
        let mut system = Self {
            constant_mass: !mesh.elements.iter().any(|(_, e)| rotates(e)),
            multipliers: vec![0.; rows.len()],
            kept: rows.clone(),
            mass: mass_pattern.clone().into_csr()?,
            mass_pattern,
            offsets,
            size,
            pattern,
            forces,
            rows,
            factors: None,
            skin: None,
            error: None,
            mesh,
        };
        system.refresh()?;
        Ok(system)
    }

    /// The mesh at the last scattered state.
    pub fn mesh(&self) -> &Mesh<E> {
        &self.mesh
    }

    /// The mesh, to change node states or applied forces between steps. Its nodes, elements and links must stay.
    pub fn mesh_mut(&mut self) -> &mut Mesh<E> {
        &mut self.mesh
    }

    /// Evaluate the masses, forces and constraints of the present mesh (`ChSystem::Update`), and forget an earlier
    /// failure.
    pub fn refresh(&mut self) -> Result<(), Error> {
        self.error = None;
        self.factors = None;
        self.evaluate()?;
        self.assemble_mass()
    }

    /// Let the triangles `faces` of node numbers collide with each other (`ChContactSurfaceMesh` of a surface with
    /// self-collision): contacts of `smc` between `material` and itself, with the collision envelope and the radius
    /// of the sphere swept over each triangle in m.
    pub fn set_skin(
        &mut self,
        faces: &[[usize; 3]],
        lengths: [f64; 2],
        material: ContactMaterial,
        smc: Smc,
    ) -> Result<(), Error> {
        self.skin = Some(Skin::new(&self.mesh.nodes, faces, lengths, material, smc)?);
        Ok(())
    }

    /// Contacts of the skin with itself in the present step.
    pub fn skin_contacts(&self) -> usize {
        self.skin.as_ref().map_or(0, Skin::contacts)
    }

    /// The start of a step of `dt` s: find the contacts of the skin, whose forces stay for the step, then
    /// [`Self::refresh`].
    pub fn start_step(&mut self, dt: f64) -> Result<(), Error> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(Error::InvalidInput);
        }
        if let Some(skin) = &mut self.skin {
            skin.detect(&self.mesh.nodes, dt)?;
        }
        self.refresh()
    }

    /// The first failure of an evaluation or a solve since the last [`Self::refresh`].
    pub fn error(&self) -> Option<Error> {
        self.error
    }

    /// The state to give back to [`Self::restore`].
    pub fn save(&self) -> SavedState {
        let (positions, velocities) = self.mesh.state();
        SavedState {
            positions,
            velocities,
            accelerations: self.mesh.accelerations(),
            multipliers: self.multipliers.clone(),
            time: self.mesh.time,
        }
    }

    /// Return to a state of [`Self::save`].
    pub fn restore(&mut self, state: &SavedState) {
        self.error = None;
        self.state_scatter(&state.positions, &state.velocities, state.time, true);
        self.state_scatter_acceleration(&state.accelerations);
        self.state_scatter_reactions(&state.multipliers);
    }

    fn evaluate(&mut self) -> Result<(), Error> {
        let mesh = &mut self.mesh;
        self.forces = mesh.forces(&self.offsets, self.size)?;
        let loads = mesh.body_load_evaluations()?;
        mesh.add_load_forces(&self.offsets, &loads, &mut self.forces);
        mesh.commit_load_outputs(loads);
        let faces = mesh.face_pressure_terms()?;
        mesh.add_face_pressures(&self.offsets, &faces, [0.; 3], Some(&mut self.forces), None);
        let contacts = self.skin.iter().flat_map(|s| s.forces(&mesh.nodes));
        for (node, force) in contacts {
            if let Some(at) = self.offsets[node] {
                for (r, f) in self.forces[at..at + 3]
                    .iter_mut()
                    .zip([force.x, force.y, force.z])
                {
                    *r += f;
                }
            }
        }
        self.rows = mesh.rows();
        if self.constant_mass {
            return Ok(());
        }
        self.assemble_mass()
    }

    fn assemble_mass(&mut self) -> Result<(), Error> {
        let mut mass = self.mass_pattern.clone();
        self.mesh.assemble(&self.offsets, [0., 0., 1.], &mut mass)?;
        self.mass = mass.into_csr()?;
        Ok(())
    }

    fn record(&mut self, result: Result<(), Error>) {
        if let Err(e) = result {
            self.error.get_or_insert(e);
        }
    }

    /// The factors of `[k K + r R + m M, Cqᵀ; Cq, 0]` at the scattered state.
    fn factor(&self, factors: [f64; 3]) -> Result<Factors, Error> {
        let mesh = &self.mesh;
        let mut h = self.pattern.clone();
        mesh.assemble(&self.offsets, factors, &mut h)?;
        let loads = mesh.body_load_evaluations()?;
        mesh.add_load_jacobians(&self.offsets, &loads, factors, &mut h);
        let faces = mesh.face_pressure_terms()?;
        mesh.add_face_pressures(&self.offsets, &faces, factors, None, Some(&mut h));
        let mut unused = vec![0.; self.size + self.rows.len()];
        Mesh::<E>::add_rows(
            &self.rows,
            &self.offsets,
            self.size,
            &mut h,
            &mut unused,
            |c| c,
        );
        mesh.calls.count_matrices();
        let scales = balance(&mut h, self.size);
        let lu = h
            .into_csr()?
            .factor_lu_ordered(MAX_STEP_ENTRIES)
            .map_err(|_| Error::SolveFailed)?;
        Ok(Factors { lu, scales })
    }

    /// `ChLinkMateGeneric` updates its Jacobian with the state, the other links only in `LoadConstraintJacobians`.
    fn reaction_rows(&self) -> impl Iterator<Item = &Row> {
        self.rows.iter().zip(&self.kept).map(|(now, kept)| {
            if matches!(self.mesh.links[now.link], Link::MateFix { .. }) {
                now
            } else {
                kept
            }
        })
    }

    fn jacobian<'a>(&'a self, row: &'a Row) -> impl Iterator<Item = (usize, f64)> + 'a {
        row.jacobian
            .iter()
            .filter_map(|&(node, j, c)| Some((self.offsets[node]? + j, c)))
    }
}

impl<E: Element> Integrable for MeshSystem<E> {
    fn num_positions(&self) -> usize {
        self.mesh.coordinate_counts().0
    }
    fn num_velocities(&self) -> usize {
        self.size
    }
    fn num_constraints(&self) -> usize {
        self.rows.len()
    }
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        let (positions, velocities) = self.mesh.state();
        if positions.len() == x.len() && velocities.len() == v.len() {
            x.copy_from_slice(&positions);
            v.copy_from_slice(&velocities);
        }
        self.mesh.time
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        // The end of a step scatters the same state twice.
        let (old_x, old_v) = self.mesh.state();
        let same = old_x == x && old_v == v;
        let result = self.mesh.set_state(x, v);
        self.mesh.time = time;
        let result = result.and_then(|_| if same { Ok(()) } else { self.evaluate() });
        self.record(result);
    }
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        let accelerations = self.mesh.accelerations();
        if accelerations.len() == a.len() {
            a.copy_from_slice(&accelerations);
        }
    }
    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        let result = self.mesh.set_accelerations(a);
        self.record(result);
    }
    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        for (r, f) in r.iter_mut().zip(&self.forces) {
            *r += c * f;
        }
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        let mut product = vec![0.; self.size];
        self.mass.multiply(w, &mut product);
        for (r, p) in r.iter_mut().zip(product) {
            *r += c * p;
        }
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        if self.error.is_some() {
            return Err(LinearError::NumericalBreakdown);
        }
        if system.setup || self.factors.is_none() {
            self.load_constraint_jacobians();
            // Free the old factors before the new ones take their memory.
            self.factors = None;
            let [c_a, c_v, c_x] = system.factors;
            match self.factor([-c_x, -c_v, c_a]) {
                Ok(lu) => self.factors = Some(lu),
                Err(e) => {
                    self.error = Some(e);
                    return Err(LinearError::RankDeficient);
                }
            }
        }
        let lu = self.factors.as_ref().ok_or(LinearError::RankDeficient)?;
        let mut rhs = system.residual.to_vec();
        rhs.extend(system.constraints.iter().map(|c| -c));
        let solution = lu.solve(rhs)?;
        if solution.len() != dv.len() + l.len() {
            return Err(LinearError::InvalidInput);
        }
        let (step, reactions) = solution.split_at(dv.len());
        dv.copy_from_slice(step);
        for (l, r) in l.iter_mut().zip(reactions) {
            *l = -r;
        }
        Ok(())
    }
    fn state_gather_reactions(&self, l: &mut [f64]) {
        l.copy_from_slice(&self.multipliers);
    }
    fn state_scatter_reactions(&mut self, l: &[f64]) {
        self.multipliers.copy_from_slice(l);
        self.mesh.store_reactions(&self.rows, l, -1.);
    }
    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        // The scatter that follows refuses the state of a refused increment.
        match self.mesh.increment_state(x, dx) {
            Ok(next) if next.len() == x_new.len() => x_new.copy_from_slice(&next),
            _ => x_new.fill(f64::NAN),
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        for (row, l) in self.reaction_rows().zip(l) {
            for (j, value) in self.jacobian(row) {
                r[j] += c * l * value;
            }
        }
    }
    fn load_constraint_jacobians(&mut self) {
        self.kept.clone_from(&self.rows);
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _c_vel: f64, clamp: Option<f64>) {
        for (qc, row) in qc.iter_mut().zip(&self.rows) {
            let value = c * row.value;
            *qc += clamp.map_or(value, |limit| value.clamp(-limit, limit));
        }
    }
    fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        for (qc, row) in qc.iter_mut().zip(self.reaction_rows()) {
            *qc += c * self.jacobian(row).map(|(j, v)| v * w[j]).sum::<f64>();
        }
    }
}
