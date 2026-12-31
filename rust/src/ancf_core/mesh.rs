//! The finite element mesh of the port, `ChMesh` in a `ChSystemSMC` with rigid bodies, solved like
//! `ChTimestepperEulerImplicitLinearized` and `ChSystem::DoStaticLinear` with a direct solver
//! (`ChSolverSparseLU`, `ChSolverSparseQR`): the free coordinates of all nodes and bodies and the multipliers of the
//! bilateral links form one linear system. A system of fewer than [`SPARSE_FROM`] unknowns is solved densely; a larger
//! one by the sparse LU of [`crate::linear`] after its fill-reducing order ([`LinearSolver`]).
//!
//! A node has a position level (`x`) and a velocity level (`v`):
//! - an additive node (`ChNodeFEAxyz`, `ChNodeFEAxyzD`, `ChNodeFEAxyzDD`, ...) has as many of both, the position
//!   first, then the slope vectors, and moves by `x += dt v`;
//! - a rotation node (`ChNodeFEAxyzrot`, and with a mass and an inertia a rigid body `ChBody`) has the position and
//!   the unit quaternion (seven values, scalar first) and the velocity and the angular velocity in the node frame (six
//!   values). It moves as `NodeIntStateIncrement`: `p += dt v`, `q = q exp(dt w / 2)`.
//!
//! The own mass of a node acts as `ChVariablesBodyOwnMass`: it enters the mass matrix, feels gravity and gives a
//! rotation node the gyroscopic torque `-w x (J w)` of `NodeIntLoadResidual_F`. Elements add their mass, stiffness and
//! damping through [`Element`]. A torque on a rotation node is in the node frame, a force in the world frame.
//!
//! Units: metres, kilograms, seconds, newtons, radians.
use super::{solve_dense, Error};
use crate::fea::contact::mesh_surface::{MeshFace, SurfaceElement};
use crate::functions::Interpolator;
use crate::linear::CsrMatrix;
use crate::math::{Frame, Quat, Vec3};
use crate::rotation::raw_quat_matrix;
use crate::shell_reissner::advance_rotation;
use crate::timer::{run_now, Clock};

mod accumulators;
mod checkpoint;
mod contact;
mod integrable;
mod joined;
mod lifecycle;
mod skin;
mod state;
mod surfaces;
pub use accumulators::MAX_ACCUMULATORS;
pub use integrable::{MeshSystem, SavedState};
pub(crate) use joined::{BodyPose, JoinedStep};
pub use state::MeshMassProperties;
pub use surfaces::MAX_MESH_SURFACES;
mod loads;
pub(crate) use contact::Contacts;
pub use contact::{
    ContactMaterial, ContactSettings, MeshContact, MAX_CONTACT_BOXES, MAX_NODE_CLOUDS,
};
pub(crate) use loads::chrono_normalized;
pub use loads::MAX_BODY_LOADS;

/// Largest number of coordinates (velocity level, fixed nodes included) plus three per link of one mesh. A system of
/// [`SPARSE_FROM`] unknowns or more is solved by the sparse LU, whose factors [`MAX_FACTOR_ENTRIES`] bounds.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_UNKNOWNS: usize = 131_072;
/// Largest number of coordinates (velocity level, fixed nodes included) plus three per link of one mesh. A system of
/// [`SPARSE_FROM`] unknowns or more is solved by the sparse LU, whose factors [`MAX_FACTOR_ENTRIES`] bounds.
#[cfg(target_arch = "wasm32")]
pub const MAX_UNKNOWNS: usize = 16_384;

/// Largest number of stored entries of the sparse LU factors of one step (16 bytes each natively, with the index:
/// 1 GiB). A step whose factors need more fails with [`Error::SolveFailed`] and leaves the mesh unchanged.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_FACTOR_ENTRIES: usize = 1 << 26;
/// Largest number of stored entries of the sparse LU factors of one step (12 bytes each in WebAssembly, with the
/// index: 36 MiB). A step whose factors need more fails with [`Error::SolveFailed`] and leaves the mesh unchanged.
#[cfg(target_arch = "wasm32")]
pub const MAX_FACTOR_ENTRIES: usize = 3 << 20;

/// Largest number of entries of the sparse matrix of one step, explicit zeros of its pattern included (the matrix
/// and its columns take 32 bytes each natively). A larger step fails with [`Error::SolveFailed`] before it
/// allocates the matrix and leaves the mesh unchanged.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_MATRIX_ENTRIES: usize = 1 << 25;
/// Largest number of entries of the sparse matrix of one step, explicit zeros of its pattern included (the matrix
/// and its columns take 24 bytes each in WebAssembly: 18 MiB). A larger step fails with [`Error::SolveFailed`]
/// before it allocates the matrix and leaves the mesh unchanged.
#[cfg(target_arch = "wasm32")]
pub const MAX_MATRIX_ENTRIES: usize = 768 << 10;

/// Smallest number of unknowns (free coordinates plus link rows) that [`LinearSolver::Automatic`] solves with the
/// sparse LU; below it the dense elimination is faster.
pub const SPARSE_FROM: usize = 1024;

/// The direct solver of the linear system of a step, as the choice between `ChSolverSparseLU` and a dense solve.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LinearSolver {
    /// Dense below [`SPARSE_FROM`] unknowns, sparse from there.
    #[default]
    Automatic,
    /// Dense Gaussian elimination with partial pivoting (8 n² bytes), at most [`MAX_DENSE`] unknowns.
    Dense,
    /// Sparse LU after the approximate minimum degree order.
    Sparse,
}

/// Largest dense system of [`LinearSolver::Dense`]: two matrices of 8 n² bytes, 256 MiB natively.
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_DENSE: usize = 4096;
/// Largest dense system of [`LinearSolver::Dense`]: two matrices of 8 n² bytes, 36 MiB in WebAssembly.
#[cfg(target_arch = "wasm32")]
pub const MAX_DENSE: usize = 1536;

/// The matrix of one step: dense row-major with `stride` columns, or compressed rows on the pattern of the mesh.
/// Both add the contributions of each entry in the same order, from zero. A sparse system that was given an entry
/// outside its pattern (`missed`) refuses to solve.
#[derive(Clone)]
enum System {
    Dense {
        h: Vec<f64>,
        stride: usize,
    },
    Sparse {
        offsets: Vec<usize>,
        columns: Vec<usize>,
        values: Vec<f64>,
        missed: bool,
    },
}

impl System {
    fn dense(size: usize) -> Self {
        Self::Dense {
            h: vec![0.; size * size],
            stride: size,
        }
    }

    /// Add `value` at row `i`, column `j`, which the pattern of a sparse system holds.
    fn add(&mut self, i: usize, j: usize, value: f64) {
        match self {
            Self::Dense { h, stride } => h[i * *stride + j] += value,
            Self::Sparse {
                offsets,
                columns,
                values,
                missed,
            } => {
                let start = offsets[i];
                match columns[start..offsets[i + 1]].binary_search(&j) {
                    Ok(k) => values[start + k] += value,
                    Err(_) => *missed = true,
                }
            }
        }
    }

    /// `A x` for the first `x.len()` rows and columns (the matrix has at least as many).
    fn product(&self, x: &[f64]) -> Vec<f64> {
        match self {
            Self::Dense { h, stride } => (0..x.len())
                .map(|i| (0..x.len()).map(|j| h[i * stride + j] * x[j]).sum::<f64>())
                .collect(),
            Self::Sparse {
                offsets,
                columns,
                values,
                ..
            } => (0..x.len())
                .map(|i| {
                    (offsets[i]..offsets[i + 1])
                        .filter(|&k| columns[k] < x.len())
                        .map(|k| values[k] * x[columns[k]])
                        .sum::<f64>()
                })
                .collect(),
        }
    }

    /// The largest magnitude on the diagonal of the first `n` rows.
    fn largest_diagonal(&self, n: usize) -> f64 {
        match self {
            Self::Dense { h, stride } => {
                (0..n).fold(0., |m: f64, i| m.max(h[i * stride + i].abs()))
            }
            Self::Sparse {
                offsets,
                columns,
                values,
                ..
            } => (0..n).fold(0., |m: f64, i| {
                (offsets[i]..offsets[i + 1])
                    .filter(|&k| columns[k] == i)
                    .fold(m, |m, k| m.max(values[k].abs()))
            }),
        }
    }

    fn solve(self, rhs: Vec<f64>) -> Result<Vec<f64>, Error> {
        match self {
            Self::Dense { h, stride } => solve_dense(h, rhs, stride),
            sparse => sparse
                .into_csr()?
                .factor_lu_ordered(MAX_FACTOR_ENTRIES)
                .and_then(|lu| lu.solve(&rhs))
                .map_err(|_| Error::SolveFailed),
        }
    }

    /// The solution `x` of `A x = rhs`, checked by [`refine`] with `accept` on `A x`. A sparse system keeps one copy
    /// of its matrix, next to the factors.
    fn solve_accepted(
        self,
        rhs: Vec<f64>,
        size: usize,
        accept: impl Fn(&[f64]) -> bool,
    ) -> Result<Vec<f64>, Error> {
        match self {
            Self::Dense { h, stride } => {
                let matrix = Self::Dense { h, stride };
                let product = |x: &[f64]| matrix.product(x);
                let solve = |b: Vec<f64>| match &matrix {
                    Self::Dense { h, .. } => solve_dense(h.clone(), b, stride),
                    Self::Sparse { .. } => Err(Error::NumericalFailure),
                };
                refine(rhs, size, solve, product, accept)
            }
            sparse => {
                let matrix = sparse.into_csr()?;
                let lu = matrix
                    .factor_lu_ordered(MAX_FACTOR_ENTRIES)
                    .map_err(|_| Error::SolveFailed)?;
                let product = |x: &[f64]| {
                    let mut y = vec![0.; x.len()];
                    matrix.multiply(x, &mut y);
                    y
                };
                let solve = |b: Vec<f64>| lu.solve(&b).map_err(|_| Error::SolveFailed);
                refine(rhs, size, solve, product, accept)
            }
        }
    }

    fn into_csr(self) -> Result<CsrMatrix, Error> {
        match self {
            Self::Sparse {
                offsets,
                columns,
                values,
                missed: false,
            } => CsrMatrix::from_sorted_parts(offsets, columns, values)
                .map_err(|_| Error::SolveFailed),
            _ => Err(Error::NumericalFailure),
        }
    }
}

/// Largest correction, relative to the solution, that one step of iterative refinement may make to a static solution
/// whose residual exceeds [`STATIC_RESIDUAL_LIMIT`]. The correction estimates the relative error of the solution: it
/// is small where only rounding remains (a slender mesh) and as large as the solution where the load excites a
/// mechanism.
pub const STATIC_CORRECTION_LIMIT: f64 = 1e-3;

/// A solution that passes `accept` with its product, or that one step of refinement changes by at most
/// [`STATIC_CORRECTION_LIMIT`] over its first `size` entries.
fn refine(
    rhs: Vec<f64>,
    size: usize,
    solve: impl Fn(Vec<f64>) -> Result<Vec<f64>, Error>,
    product: impl Fn(&[f64]) -> Vec<f64>,
    accept: impl Fn(&[f64]) -> bool,
) -> Result<Vec<f64>, Error> {
    let mut x = solve(rhs.clone())?;
    if !x.iter().all(|a| a.is_finite()) {
        return Err(Error::NumericalFailure);
    }
    let ax = product(&x);
    if accept(&ax) {
        return Ok(x);
    }
    let correction = solve(rhs.iter().zip(&ax).map(|(b, a)| b - a).collect())?;
    let largest = |v: &[f64]| v[..size].iter().fold(0f64, |m, a| m.max(a.abs()));
    // A correction that is not finite fails the comparison through the sum.
    let sum: f64 = correction.iter().map(|a| a.abs()).sum();
    if !sum.is_finite() || largest(&correction) > STATIC_CORRECTION_LIMIT * largest(&x) {
        return Err(Error::SolveFailed);
    }
    for (x, d) in x.iter_mut().zip(correction) {
        *x += d;
    }
    Ok(x)
}

/// Largest number of elements of one mesh (an element keeps up to some 20 kB of matrices and integration data).
#[cfg(not(target_arch = "wasm32"))]
pub const MAX_ELEMENTS: usize = 65536;
/// Largest number of elements of one mesh (an element keeps up to some 20 kB of matrices and integration data).
#[cfg(target_arch = "wasm32")]
pub const MAX_ELEMENTS: usize = 1024;

/// Largest relative residual `|K dx - F| / |F|` of a static solve, with the link rows weighted by the largest
/// stiffness on the diagonal so that every row compares in newtons. A mesh with rigid or mechanism modes that the
/// load excites has no equilibrium, and the LU, which refuses only an exact zero pivot, returns a solution whose
/// residual is of the order of the load (48 for a free hexahedron under a net force); the static replays stay below
/// 2e-11, as does a steel tetrahedron that closes a link gap without load. The rounding of a slender
/// mesh can exceed the limit (1,000 cubes in a row: 2e-5): [`STATIC_CORRECTION_LIMIT`] decides then.
pub const STATIC_RESIDUAL_LIMIT: f64 = 1e-6;

/// Largest recovery speed of a link row in a linearized implicit step, `ChSystem::max_penetration_recovery_speed`
/// (m/s), which `ChSystem::Advance` hands to `ChTimestepperEulerImplicitLinearized` as `Qc_clamping`.
pub const RECOVERY_CLAMP: f64 = 0.6;

/// A finite element as the mesh needs it.
pub trait Element {
    /// Number of nodes.
    fn node_count(&self) -> usize;
    /// Coordinates per node (position and slopes).
    fn node_dofs(&self) -> usize;
    /// Internal forces `Fi` (the negative of the elastic and damping force) for the element coordinates `x` and
    /// velocities `v`, in velocity coordinates; caches what `krm` needs.
    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error>;
    /// The compiled [`Mesh::reset_initialization`] of an element whose `SetupInitial` does not read the current state: keep the
    /// reference, at the coordinates `x` and velocities `v` of the nodes. False, the default, for an element that takes the
    /// current state.
    fn keep_reference(&mut self, _x: &[f64], _v: &[f64]) -> Result<bool, Error> {
        Ok(false)
    }
    /// Whether the matrices depend on the accelerations of the nodes, which the mesh then gives before the forces.
    fn uses_accelerations(&self) -> bool {
        false
    }
    /// The accelerations of the nodes in the last step (`GetPosDt2`, `GetAngAccLocal`), in velocity coordinates.
    fn set_accelerations(&mut self, _a: &[f64]) {}
    /// Whether the C++ element overrides `ChElementBase::ComputeNodalMass`. The compiled `ChMesh` counts no mass for one that
    /// does not.
    fn reports_nodal_mass(&self) -> bool {
        true
    }
    /// `Kfactor K + Rfactor R + Mfactor M`, row-major in velocity coordinates, for the last evaluated state.
    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error>;
    /// Generalised gravity force for the acceleration `g`, in velocity coordinates.
    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error>;
    /// Position coordinates of the node in the slot `slot` of the element. Every slot has `node_dofs` coordinates
    /// unless the element overrides this method (an element with a node of another size needs a mesh from
    /// [`Mesh::new_mixed`]).
    fn slot_dofs(&self, _slot: usize) -> usize {
        self.node_dofs()
    }
    /// The numbers of the checkpoint block of the element (`ChElementBase::SaveInternalState`): the state that the
    /// coordinates of its nodes do not give. Empty by default.
    fn internal_state(&self) -> Vec<f64> {
        Vec::new()
    }
    /// Load a block of [`Element::internal_state`] (`ChElementBase::LoadInternalState`). A refusal leaves the element as it
    /// was; the default refuses every block with numbers.
    fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        if block.is_empty() {
            Ok(())
        } else {
            Err(Error::InvalidInput)
        }
    }
    /// The faces that a `ChMeshSurface` finds on the element with the nodes `ids`; none by default.
    fn surface_element(&self, _ids: &[usize]) -> SurfaceElement {
        SurfaceElement::Other
    }
    /// Whether the first three coordinates of the node in the slot `slot` are its position; not so for the
    /// `ChNodeFEAcurv` of a brick, which holds curvatures.
    fn slot_has_position(&self, _slot: usize) -> bool {
        true
    }
    /// Whether the node in the slot `slot` is a rotation node (seven position and six velocity coordinates).
    fn slot_rotates(&self, _slot: usize) -> bool {
        false
    }
    /// Generalized load of `ChLoaderPressure` (pressure in Pa, `points` Gauss points per direction) at the element
    /// coordinates `x`, in velocity coordinates. Elements without a loadable surface refuse it.
    fn pressure_forces(
        &self,
        _x: &[f64],
        _pressure: f64,
        _points: usize,
    ) -> Result<Vec<f64>, Error> {
        Err(Error::InvalidInput)
    }
    /// Generalized load of `ChLoaderForceOnSurface` (a `ChLoaderUVatomic`): `N(u, v)^T F` of `ComputeNF` for the world
    /// force `force` (N) at the surface coordinates `(u, v)`, without an area factor, at the element coordinates `x`.
    /// Elements without a loadable surface refuse it.
    fn surface_force(
        &self,
        _x: &[f64],
        _u: f64,
        _v: f64,
        _force: [f64; 3],
    ) -> Result<Vec<f64>, Error> {
        Err(Error::InvalidInput)
    }
    /// Generalized load of `ChLoaderPressure` on face `face` of a solid element (pressure in Pa) at the element
    /// coordinates `x`, in velocity coordinates: a `ChTetrahedronFace` with a triangle rule of order `points`, where
    /// `compiled_quirks` takes the face normal in node order as the compiled `ComputeNormal`, or a `ChHexahedronFace`
    /// with `points` Gauss points per direction, where `compiled_quirks` takes the constant determinant of the
    /// compiled `ComputeNF` (four times the load). Elements without loadable faces refuse it.
    fn face_pressure_forces(
        &self,
        _x: &[f64],
        _face: usize,
        _pressure: f64,
        _points: usize,
        _compiled_quirks: bool,
    ) -> Result<Vec<f64>, Error> {
        Err(Error::InvalidInput)
    }
}

/// A bilateral link of the mesh. Bodies are rotation nodes ([`Mesh::add_rotation_node`]), usually with a mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Link {
    /// `ChLinkNodeFrame`: the position of an additive node stays at the point `position` of the frame
    /// (`position`, `rotation`) of the body `body`, both in body coordinates. Three rows along the frame axes.
    NodeFrame {
        node: usize,
        body: usize,
        position: [f64; 3],
        rotation: [f64; 4],
    },
    /// `ChLinkNodeSlopeFrame`: the first slope vector of a node with slopes (`ChNodeFEAxyzD`) stays along the X axis
    /// of the frame `rotation` of the body `body` (body coordinates). Two rows, along the frame Y and Z axes.
    NodeSlopeFrame {
        node: usize,
        body: usize,
        rotation: [f64; 4],
    },
    /// `ChLinkMateFix` (`ChLinkMateGeneric` with all six rows) between a rotation node (body 1) and a body (body 2):
    /// the frame (`position1`, `rotation1`) of the node, in node coordinates, stays on the frame (`position2`,
    /// `rotation2`) of the body, in body coordinates. Rows: the position of frame 1 in frame 2, then the vector part
    /// of the relative quaternion.
    MateFix {
        node: usize,
        body: usize,
        position1: [f64; 3],
        rotation1: [f64; 4],
        position2: [f64; 3],
        rotation2: [f64; 4],
    },
    /// `ChLinkNodeFace`: the position of a node stays on the triangle of the positions of the nodes `face`, at the
    /// weights `area` of its second and third vertex, and `offset` m along its normal (right-hand rule). Three rows
    /// along the world axes. Not for a link to a body of a [`System`](crate::physics::System).
    NodeFace {
        node: usize,
        face: [usize; 3],
        area: [f64; 2],
        offset: f64,
    },
    /// `ChLinkMotorLinearSpeed` between a rotation node (body 1), whose own frame it moves, and a body (body 2): the rows
    /// of [`Link::MateFix`] with the frame (`position`, `rotation`) of the body, in body coordinates, and the place of
    /// the node along its Z axis held at `offset + travel` (m). `travel` is the hidden variable of the motor, which
    /// every step moves by `speed` (m/s) times its length.
    SpeedMotor {
        node: usize,
        body: usize,
        position: [f64; 3],
        rotation: [f64; 4],
        speed: f64,
        offset: f64,
        travel: f64,
    },
}

impl Link {
    /// The node and the body of the link, or the node and the first vertex of a face.
    pub fn ends(&self) -> (usize, usize) {
        match *self {
            Self::NodeFrame { node, body, .. }
            | Self::NodeSlopeFrame { node, body, .. }
            | Self::MateFix { node, body, .. }
            | Self::SpeedMotor { node, body, .. } => (node, body),
            Self::NodeFace { node, face, .. } => (node, face[0]),
        }
    }

    /// The same link between the node `node` and the body `body`.
    pub(crate) fn between(mut self, new_node: usize, new_body: usize) -> Self {
        match &mut self {
            Self::NodeFrame { node, body, .. }
            | Self::NodeSlopeFrame { node, body, .. }
            | Self::MateFix { node, body, .. }
            | Self::SpeedMotor { node, body, .. } => (*node, *body) = (new_node, new_body),
            Self::NodeFace { node, face, .. } => (*node, face[0]) = (new_node, new_body),
        }
        self
    }
}

#[derive(Clone, Debug)]
pub(crate) struct MeshNode {
    x: Vec<f64>,
    v: Vec<f64>,
    /// Acceleration of the velocity coordinates in the last step (`GetPosDt2`, `GetAngAccLocal`), empty before it.
    a: Vec<f64>,
    rotates: bool,
    fixed: bool,
    force: [f64; 3],
    torque: [f64; 3],
    mass: f64,
    inertia: [[f64; 3]; 3],
    /// The force accumulators: a world force (N) and, on a rotation node, a torque in its axes (N m).
    accumulators: Vec<[f64; 6]>,
}

impl MeshNode {
    /// A massless node without rotation, from its position, velocity and acceleration.
    pub(crate) fn moving(x: Vec<f64>, v: Vec<f64>, a: Vec<f64>) -> Self {
        Self {
            x,
            v,
            a,
            rotates: false,
            fixed: false,
            force: [0.; 3],
            torque: [0.; 3],
            mass: 0.,
            inertia: [[0.; 3]; 3],
            accumulators: Vec::new(),
        }
    }

    /// The node with a rotation, and its angular velocity and acceleration in its axes.
    pub(crate) fn rotating(mut self, q: Quat, w: Vec3, b: Vec3) -> Self {
        self.x.extend([q.w, q.x, q.y, q.z]);
        self.v.extend([w.x, w.y, w.z]);
        self.a.extend([b.x, b.y, b.z]);
        self.rotates = true;
        self
    }

    /// A rigid body of `mass` at rest at `frame`; None for a mass that is not positive and a frame without a unit rotation.
    pub(crate) fn carrier(frame: &crate::math::Frame, mass: f64) -> Option<Self> {
        let (p, q) = (frame.position, frame.rotation);
        let unit = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        let valid = p.is_finite() && (unit - 1.).abs() <= 1e-10 && mass.is_finite() && mass > 0.;
        valid.then(|| {
            let node = Self::moving(vec![p.x, p.y, p.z], vec![0.; 3], vec![0.; 3]);
            let mut node = node.rotating(q, Vec3::ZERO, Vec3::ZERO);
            node.mass = mass;
            node
        })
    }

    pub(crate) fn mass(&self) -> f64 {
        self.mass
    }

    pub(crate) fn set_velocity(&mut self, v: Vec3, w: Vec3) {
        self.v = vec![v.x, v.y, v.z, w.x, w.y, w.z];
    }

    /// The angular velocity and acceleration of a rotation node with an acceleration.
    pub(crate) fn angular_rates(&self) -> [Vec3; 2] {
        [&self.v, &self.a].map(|r| Vec3::new(r[3], r[4], r[5]))
    }

    /// The applied force and torque with all accumulators.
    fn applied(&self) -> [f64; 6] {
        let ([a, b, c], [d, e, f]) = (self.force, self.torque);
        let mut sum = [a, b, c, d, e, f];
        for slot in &self.accumulators {
            for (s, x) in sum.iter_mut().zip(slot) {
                *s += x;
            }
        }
        sum
    }

    fn position(&self) -> Vec3 {
        Vec3::new(self.x[0], self.x[1], self.x[2])
    }

    fn velocity(&self) -> Vec3 {
        Vec3::new(self.v[0], self.v[1], self.v[2])
    }

    fn rotation(&self) -> Quat {
        Quat::new(self.x[3], self.x[4], self.x[5], self.x[6])
    }

    /// `NodeIntStateIncrement` with the velocity-level increment `d`.
    fn increment(&mut self, d: &[f64]) {
        if self.rotates {
            for j in 0..3 {
                self.x[j] += d[j];
            }
            let q = advance_rotation(self.rotation(), Vec3::new(d[3], d[4], d[5]));
            self.x[3..7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
        } else {
            for (x, d) in self.x.iter_mut().zip(d) {
                *x += d;
            }
        }
    }
}

/// A `ChLoad` on a shell: `ChLoaderPressure` or `ChLoaderForceOnSurface`, with the row shift of
/// `ChLoad::LoadIntLoadResidual_F` behind fixed nodes when `compiled_quirks` is set.
#[derive(Clone, Copy, Debug)]
struct ShellLoad {
    element: usize,
    kind: ShellLoadKind,
    compiled_quirks: bool,
}

#[derive(Clone, Copy, Debug)]
enum ShellLoadKind {
    /// Pressure (Pa) with `points` Gauss points per direction.
    Pressure { pressure: f64, points: usize },
    /// A world force (N) at the surface coordinates `(u, v)` (`ChLoaderUVatomic::SetApplication`).
    Point { u: f64, v: f64, force: [f64; 3] },
}

/// The element of a face pressure, its `Q` and, when it is stiff, its `K` (row-major, element coordinates).
type FaceTerms = (usize, Vec<f64>, Vec<f64>);

/// What a step stores once its linear system is solved.
struct Pending {
    rows: Vec<Row>,
    evaluations: Vec<loads::Evaluation>,
    contact: Option<contact::Evaluation>,
}

/// The linear system of one step with the evaluations it was made from.
struct ImplicitSystem {
    h: System,
    rhs: Vec<f64>,
    pending: Pending,
}

/// Entries of a Jacobian row as (node, velocity coordinate, value).
type Entries = Vec<(usize, usize, f64)>;

/// One row of a link: the value of the constraint and its Jacobian.
#[derive(Clone)]
struct Row {
    link: usize,
    value: f64,
    /// The partial time derivative of the value (`IntLoadConstraint_Ct`).
    rate: f64,
    jacobian: Entries,
}

/// A mesh of finite elements, nodes and rigid bodies, advanced like Chrono's `ChMesh` in a `ChSystemSMC` with
/// `DoStaticLinear` or `ChTimestepperEulerImplicitLinearized` and a direct solver. Fixed nodes keep their state;
/// gravity acts through the element gravity forces and the own masses of the nodes.
#[derive(Clone, Debug)]
pub struct Mesh<E: Element> {
    node_dofs: usize,
    nodes: Vec<MeshNode>,
    elements: Vec<(Vec<usize>, E)>,
    /// How each element was built, None for one that was added ready-made.
    builders: Vec<Option<lifecycle::Builder<E>>>,
    links: Vec<Link>,
    reactions: Vec<Vec<f64>>,
    pressures: Vec<ShellLoad>,
    gravity: [f64; 3],
    time: f64,
    solver: LinearSolver,
    compiled_quirks: bool,
    contact: Option<contact::Contacts>,
    body_loads: Vec<loads::BodyLoad>,
    face_pressures: Vec<loads::FacePressure>,
    /// Calls of the internal forces and of the matrices of the elements by the implicit steps.
    calls: state::Calls,
    clock: Option<fn() -> u64>,
    /// The faces of each `ChMeshSurface`.
    surfaces: Vec<Vec<MeshFace>>,
}

/// The rotation matrix of a quaternion as `ChMatrix33(q)`, rows first.
fn matrix(q: Quat) -> [[f64; 3]; 3] {
    raw_quat_matrix(q)
}

fn mul_t(a: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[1][0] * v.y + a[2][0] * v.z,
        a[0][1] * v.x + a[1][1] * v.y + a[2][1] * v.z,
        a[0][2] * v.x + a[1][2] * v.y + a[2][2] * v.z,
    )
}

fn mul(a: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z,
        a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z,
        a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z,
    )
}

/// `a b` of two 3x3 matrices.
fn mat_mul3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// `a^T s` with `s` the skew matrix of `v` (`ChStarMatrix33`), row by row.
fn transposed_times_skew(a: &[[f64; 3]; 3], v: Vec3) -> [[f64; 3]; 3] {
    let s = [[0., -v.z, v.y], [v.z, 0., -v.x], [-v.y, v.x, 0.]];
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[k][i] * s[k][j]).sum()))
}

fn unit_quaternion(q: [f64; 4]) -> Option<Quat> {
    let q = Quat::new(q[0], q[1], q[2], q[3]);
    (q.is_finite() && (q.norm() - 1.).abs() <= 1e-9).then_some(q)
}

impl<E: Element> Mesh<E> {
    /// An empty mesh whose nodes have `node_dofs` coordinates each and which feels `gravity`.
    pub fn new(node_dofs: usize, gravity: [f64; 3]) -> Result<Self, Error> {
        if node_dofs < 3 {
            return Err(Error::InvalidInput);
        }
        Self::with_node_dofs(node_dofs, gravity)
    }

    /// An empty mesh whose nodes may have different numbers of coordinates (at least three, the position first) and
    /// may rotate: each node keeps the size it is added with, and the elements say which size each of their slots
    /// needs ([`Element::slot_dofs`], [`Element::slot_rotates`]).
    pub fn new_mixed(gravity: [f64; 3]) -> Result<Self, Error> {
        Self::with_node_dofs(0, gravity)
    }

    fn with_node_dofs(node_dofs: usize, gravity: [f64; 3]) -> Result<Self, Error> {
        if !gravity.iter().all(|g| g.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            node_dofs,
            nodes: Vec::new(),
            elements: Vec::new(),
            builders: Vec::new(),
            links: Vec::new(),
            reactions: Vec::new(),
            pressures: Vec::new(),
            gravity,
            time: 0.,
            solver: LinearSolver::Automatic,
            compiled_quirks: false,
            contact: None,
            body_loads: Vec::new(),
            face_pressures: Vec::new(),
            calls: state::Calls::default(),
            clock: None,
            surfaces: Vec::new(),
        })
    }

    /// Choose the direct solver of the steps. [`LinearSolver::Dense`] refuses a mesh of more than [`MAX_DENSE`]
    /// unknowns at the step, with the mesh unchanged.
    pub fn set_linear_solver(&mut self, solver: LinearSolver) {
        self.solver = solver;
    }

    /// The direct solver of the steps.
    pub fn linear_solver(&self) -> LinearSolver {
        self.solver
    }

    /// Step as compiled. `ChTimestepperEulerImplicitLinearized` documents the first Newton iteration of implicit
    /// Euler, and its derivation linearizes about `v₁ = 0` (ChTimestepperImplicit.cpp:555-563), but the class solves
    /// `[M + dt R + dt² K] v₁ = M v₀ + dt f(x₀, v₀)` (ChTimestepperImplicit.cpp:565-583): `f` already holds the
    /// damping force `-R v₀`, and `dt R` in the matrix damps again, so a force with a damping Jacobian (Rayleigh
    /// damping of the elements, the stiff loads) takes twice its momentum at any step size. Off (the default), the
    /// step adds `dt R v₀` to the right-hand side, the Newton iteration that the class documents, and converges to
    /// implicit Euler as `dt` falls. On, it replays the compiled step.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether [`Mesh::set_compiled_quirks`] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// Add a `ChLoadNodeXYZBodySpring` between the additive node `node` (an xyz node, or one with slopes) and body
    /// `body` (a rotation node): the application point in body axes (m), by default the node position at this call
    /// (as the constructor sets it), and `[stiffness (N/m), damping (N s/m), rest length (m)]`; `stiff` adds its
    /// Jacobians to the step (`SetStiff`). The body receives the opposite force and the torque, also from a node with
    /// slopes. The compiled `ChLoadNodeXYZBody` reads and writes the body at the offsets of an xyz node
    /// (ChLoadsNodeXYZ.cpp:192-193, 220-224); that result is not ported, so `compiled_quirks` is refused on a node with
    /// slopes, and on an xyz node it changes nothing. Returns the load id; a refusal leaves the mesh unchanged.
    pub fn add_node_body_spring(
        &mut self,
        node: usize,
        body: usize,
        application: Option<[f64; 3]>,
        coefficients: [f64; 3],
        stiff: bool,
        compiled_quirks: bool,
    ) -> Result<usize, Error> {
        if self.body_loads.len() >= MAX_BODY_LOADS {
            return Err(Error::InvalidInput);
        }
        let load = loads::BodyLoad::spring(
            &self.nodes,
            node,
            body,
            application,
            coefficients,
            stiff,
            compiled_quirks,
        )?;
        self.body_loads.push(load);
        Ok(self.body_loads.len() - 1)
    }

    /// Add a `ChLoadNodeXYZBodyBushing` between the additive node `node` (an xyz node, or one with slopes) and body
    /// `body` (a rotation node): the force on the node in the axes of `application` (a frame in body coordinates; by
    /// default at the node, with world axes, as the constructor sets it) is `forces[i](x_i) - damping[i] v_i` on each
    /// axis, with the relative position `x` and speed `v` in those axes; a missing function gives 0 N. `stiff` adds
    /// the backward-difference Jacobians (`SetStiff`). The body takes the opposite force and its torque; rows of a
    /// node with slopes as in [`Self::add_node_body_spring`]. Returns the load id; a refusal leaves the mesh
    /// unchanged.
    pub fn add_node_xyz_body_bushing(
        &mut self,
        node: usize,
        body: usize,
        application: Option<Frame>,
        forces: [Option<Interpolator>; 3],
        damping: [f64; 3],
        stiff: bool,
    ) -> Result<usize, Error> {
        if self.body_loads.len() >= MAX_BODY_LOADS {
            return Err(Error::InvalidInput);
        }
        let load = loads::BodyLoad::xyz_bushing(
            &self.nodes,
            node,
            body,
            application,
            forces,
            damping,
            stiff,
        )?;
        self.body_loads.push(load);
        Ok(self.body_loads.len() - 1)
    }

    /// Add a `ChLoadNodeXYZRotBodyBushingSpherical`, `Mate` or `Generic` between rotation node `node` and body
    /// `body` at the world application frame `frame`; always stiff. The plastic law, whose history moves at each
    /// evaluation of the Jacobian in Chrono, is refused. Returns the load id; a refusal leaves the mesh unchanged.
    pub fn add_node_body_bushing(
        &mut self,
        node: usize,
        body: usize,
        law: crate::fea::node_load::NodeBushingLaw,
        frame: crate::math::Frame,
    ) -> Result<usize, Error> {
        if self.body_loads.len() >= MAX_BODY_LOADS {
            return Err(Error::InvalidInput);
        }
        let load = loads::BodyLoad::bushing(&self.nodes, node, body, law, frame)?;
        self.body_loads.push(load);
        Ok(self.body_loads.len() - 1)
    }

    /// `GetForce` and `GetTorque` of a node-to-body load at the start of the last step (N, N m, in the axes of its
    /// application frame on the body; a spring has no torque).
    pub fn body_load_output(&self, id: usize) -> Option<([f64; 3], [f64; 3])> {
        let (f, t) = self.body_loads.get(id)?.output;
        Some(([f.x, f.y, f.z], [t.x, t.y, t.z]))
    }

    /// `ChLoadNodeXYZBodyBushing::GetDamping` of load `id` (N s/m on each axis of its application frame); `None` for
    /// another load or an unknown id.
    pub fn xyz_bushing_damping(&self, id: usize) -> Option<[f64; 3]> {
        self.body_loads.get(id)?.xyz_bushing_damping()
    }

    /// `ChLoadNodeXYZBodySpring::GetStiffness`, `GetDamping` and `GetRestLength` of load `id`: `[stiffness (N/m),
    /// damping (N s/m), rest length (m)]`; `None` for another load or an unknown id.
    pub fn body_spring_law(&self, id: usize) -> Option<[f64; 3]> {
        self.body_loads.get(id)?.spring_law()
    }

    /// `Clone` of the node-to-body load `id` (`ChLoadNodeXYZBodySpring`, `ChLoadNodeXYZBodyBushing`,
    /// `ChLoadNodeXYZRotBodyBushing*`), added to the mesh as a new load on the same node and body with the same
    /// parameters, stiffness setting and last output. Returns the id of the copy; an unknown id or a full load list
    /// ([`MAX_BODY_LOADS`]) is refused with the mesh unchanged.
    pub fn copy_body_load(&mut self, id: usize) -> Result<usize, Error> {
        if self.body_loads.len() >= MAX_BODY_LOADS {
            return Err(Error::InvalidInput);
        }
        let load = self.body_loads.get(id).ok_or(Error::InvalidInput)?.clone();
        self.body_loads.push(load);
        Ok(self.body_loads.len() - 1)
    }

    /// Add a `ChLoad<ChLoaderPressure>` of `pressure` Pa on face `face` of a solid element: a `ChTetrahedronFace` of a
    /// `ChElementTetraCorot_4` (faces 0 to 3) with a triangle rule of order `points` (1 to 5), or a `ChHexahedronFace`
    /// of a `ChElementHexaCorot_8` or `_20` (faces 0 to 5, on the corner nodes) with `points` Gauss points per
    /// direction (1 to 64); `stiff` adds the backward-difference Jacobian of `ChLoad::ComputeJacobian` to the step
    /// (`SetStiff`). `compiled_quirks` gives the compiled load and no Jacobian, as both compiled faces ignore the
    /// differenced state: on a tetrahedron the normal in node order (`element_load::Pressure::compiled_quirks`), on a
    /// hexahedron the constant determinant of `ChHexahedronFace::ComputeNF`, four times the load
    /// (`hexa::Jacobian::Chrono`). Returns the load id; a refusal leaves the mesh unchanged.
    pub fn add_face_pressure(
        &mut self,
        element: usize,
        face: usize,
        pressure: f64,
        points: usize,
        stiff: bool,
        compiled_quirks: bool,
    ) -> Result<usize, Error> {
        let (ids, e) = self.elements.get(element).ok_or(Error::InvalidInput)?;
        if self.face_pressures.len() >= MAX_ELEMENTS || ids.iter().any(|&i| self.nodes[i].rotates) {
            return Err(Error::InvalidInput);
        }
        let (x, _) = self.element_state(ids);
        e.face_pressure_forces(&x, face, pressure, points, compiled_quirks)?;
        self.face_pressures.push(loads::FacePressure {
            element,
            face,
            pressure,
            points,
            stiff,
            compiled_quirks,
        });
        Ok(self.face_pressures.len() - 1)
    }

    /// `Q` and, for a stiff load, `K` of every face pressure at the current state, with the element of each.
    fn face_pressure_terms(&self) -> Result<Vec<FaceTerms>, Error> {
        self.face_pressures
            .iter()
            .map(|p| {
                let (ids, e) = &self.elements[p.element];
                let (x, _) = self.element_state(ids);
                let (q, k) = p.evaluate(&x, |x| {
                    e.face_pressure_forces(x, p.face, p.pressure, p.points, p.compiled_quirks)
                })?;
                Ok((p.element, q, k))
            })
            .collect()
    }

    /// Add `Q` of each face pressure to `f` and, with `system`, `factors[0] K` of the stiff ones.
    fn add_face_pressures(
        &self,
        offsets: &[Option<usize>],
        terms: &[FaceTerms],
        factors: [f64; 3],
        f: Option<&mut [f64]>,
        system: Option<&mut System>,
    ) {
        let coordinates = |element: usize| -> Vec<Option<usize>> {
            self.elements[element]
                .0
                .iter()
                .flat_map(|&n| (0..self.nodes[n].v.len()).map(move |j| offsets[n].map(|o| o + j)))
                .collect()
        };
        if let Some(f) = f {
            for (element, q, _) in terms {
                for (row, value) in coordinates(*element).into_iter().zip(q) {
                    if let Some(r) = row {
                        f[r] += value;
                    }
                }
            }
        }
        if let Some(system) = system {
            for (element, _, k) in terms.iter().filter(|t| !t.2.is_empty()) {
                let c = coordinates(*element);
                let n = c.len();
                for (i, row) in c.iter().enumerate() {
                    for (j, col) in c.iter().enumerate() {
                        if let (Some(r), Some(cc)) = (row, col) {
                            system.add(*r, *cc, factors[0] * k[i * n + j]);
                        }
                    }
                }
            }
        }
    }

    /// Evaluate every node-to-body load at the current state.
    fn body_load_evaluations(&self) -> Result<Vec<loads::Evaluation>, Error> {
        self.body_loads
            .iter()
            .map(|l| l.evaluate(&self.nodes))
            .collect()
    }

    /// The free coordinates of the two nodes of load `id`, node first.
    fn load_coordinates(&self, offsets: &[Option<usize>], id: usize) -> Vec<Option<usize>> {
        let load = &self.body_loads[id];
        [load.node, load.body]
            .into_iter()
            .flat_map(|n| (0..self.nodes[n].v.len()).map(move |j| offsets[n].map(|o| o + j)))
            .collect()
    }

    /// Add `Q` of each load to `f`.
    fn add_load_forces(
        &self,
        offsets: &[Option<usize>],
        evaluations: &[loads::Evaluation],
        f: &mut [f64],
    ) {
        for (id, e) in evaluations.iter().enumerate() {
            for (row, q) in self.load_coordinates(offsets, id).into_iter().zip(&e.q) {
                if let Some(r) = row {
                    f[r] += q;
                }
            }
        }
    }

    /// Add `factors[0] K + factors[1] R` of each stiff load to `system`.
    fn add_load_jacobians(
        &self,
        offsets: &[Option<usize>],
        evaluations: &[loads::Evaluation],
        factors: [f64; 3],
        system: &mut System,
    ) {
        for (id, e) in evaluations.iter().enumerate() {
            if e.k.is_empty() {
                continue;
            }
            let coordinates = self.load_coordinates(offsets, id);
            let n = coordinates.len();
            for (i, row) in coordinates.iter().enumerate() {
                for (j, col) in coordinates.iter().enumerate() {
                    if let (Some(r), Some(c)) = (row, col) {
                        system.add(
                            *r,
                            *c,
                            factors[0] * e.k[i * n + j] + factors[1] * e.r[i * n + j],
                        );
                    }
                }
            }
        }
    }

    fn commit_load_outputs(&mut self, evaluations: Vec<loads::Evaluation>) {
        for (load, e) in self.body_loads.iter_mut().zip(evaluations) {
            load.output = e.output;
        }
    }

    /// Turn on smooth contact (`ChSystemSMC` with Bullet collision) with `settings`, keeping the surfaces and boxes
    /// already added and clearing the contact history. Invalid settings leave the mesh unchanged.
    pub fn set_contact(&mut self, settings: ContactSettings) -> Result<(), Error> {
        // The scalar shell query uses the swept radius with no additional collision envelope.
        if settings.envelope != 0.
            && (0..self.contact_surface_count()).any(|id| self.contact_triangles(id).is_some())
        {
            return Err(Error::InvalidInput);
        }
        let mut next = contact::Contacts::new(settings)?;
        if let Some(old) = self.contact.take() {
            next.keep_shapes(old);
        }
        self.contact = Some(next);
        Ok(())
    }

    /// The contact settings, once [`Mesh::set_contact`] was called.
    pub fn contact_settings(&self) -> Option<ContactSettings> {
        self.contact.as_ref().map(|c| c.settings())
    }

    /// Add a `ChContactSurfaceNodeCloud` on the distinct nodes `ids` with the point radius `radius` (m) and its
    /// material; returns its index. It needs [`Mesh::set_contact`] first and at most [`MAX_NODE_CLOUDS`] clouds;
    /// a refusal leaves the mesh unchanged.
    pub fn add_node_cloud(
        &mut self,
        ids: &[usize],
        radius: f64,
        material: ContactMaterial,
    ) -> Result<usize, Error> {
        let contact = self.contact.as_mut().ok_or(Error::InvalidInput)?;
        contact.add_cloud(&self.nodes, ids, radius, material)
    }

    /// Swept XYZ triangles of a mounted ANCF tire against a fixed box.
    pub(crate) fn add_tire_triangles(
        &mut self,
        faces: Vec<[usize; 3]>,
        radius: f64,
        material: ContactMaterial,
    ) -> Result<(), Error> {
        self.contact
            .as_mut()
            .ok_or(Error::InvalidInput)?
            .add_triangles(&self.nodes, faces, radius, material)
    }

    /// Add a box of side lengths `lengths` (m) centred on rotation node `node` in its frame, the
    /// `ChCollisionShapeBox` of a `ChBody`, with its material; returns its index. Its contact mass is the node
    /// mass (`ChBody::GetMass`, also when fixed). It needs [`Mesh::set_contact`] first and at most
    /// [`MAX_CONTACT_BOXES`] boxes; a refusal leaves the mesh unchanged.
    pub fn add_contact_box(
        &mut self,
        node: usize,
        lengths: [f64; 3],
        material: ContactMaterial,
    ) -> Result<usize, Error> {
        let contact = self.contact.as_mut().ok_or(Error::InvalidInput)?;
        contact.add_box(&self.nodes, node, lengths, material)
    }

    /// The contacts of the last step, found at its start.
    pub fn contacts(&self) -> &[MeshContact] {
        self.contact.as_ref().map_or(&[], |c| c.reports())
    }

    /// `ChBody::GetContactForce` and `GetContactTorque` of rotation node `node` after the last step: the sum of its
    /// contact forces (N) and of their torques about the node (N m), in world axes.
    pub fn contact_force(&self, node: usize) -> Option<([f64; 3], [f64; 3])> {
        let n = self.nodes.get(node)?;
        if !n.rotates {
            return None;
        }
        Some(
            self.contact
                .as_ref()
                .map_or(([0.; 3], [0.; 3]), |c| c.resultant(&self.nodes, node)),
        )
    }

    /// Whether a system of `unknowns` unknowns is solved sparsely, or `None` when the dense solver is chosen for a
    /// system larger than [`MAX_DENSE`].
    fn sparse(&self, unknowns: usize) -> Option<bool> {
        match self.solver {
            LinearSolver::Automatic => Some(unknowns >= SPARSE_FROM),
            LinearSolver::Dense => (unknowns <= MAX_DENSE).then_some(false),
            LinearSolver::Sparse => Some(true),
        }
    }

    /// Time reached by `step_chrono_implicit`.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Number of nodes.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Number of elements.
    pub fn element_count(&self) -> usize {
        self.elements.len()
    }

    /// Position-level and velocity-level coordinates of a node.
    pub fn node(&self, id: usize) -> Option<(&[f64], &[f64])> {
        self.nodes.get(id).map(|n| (n.x.as_slice(), n.v.as_slice()))
    }

    /// Whether node `id` is fixed.
    pub fn node_fixed(&self, id: usize) -> Option<bool> {
        self.nodes.get(id).map(|n| n.fixed)
    }

    /// `SetFixed` of a node: a fixed node keeps its state in the steps. False, with nothing changed, for a missing node.
    pub fn set_node_fixed(&mut self, id: usize, fixed: bool) -> bool {
        let node = self.nodes.get_mut(id);
        node.map(|n| n.fixed = fixed).is_some()
    }

    /// The external force on node `id` (N), as `set_force` gave it.
    pub fn force(&self, id: usize) -> Option<[f64; 3]> {
        self.nodes.get(id).map(|n| n.force)
    }

    /// The gravity of the mesh (m/s²).
    pub fn gravity(&self) -> [f64; 3] {
        self.gravity
    }

    /// The element `id` and its nodes.
    pub fn element(&self, id: usize) -> Option<(&[usize], &E)> {
        self.elements.get(id).map(|(ids, e)| (ids.as_slice(), e))
    }

    fn check_capacity(&self, extra: usize) -> Result<(), Error> {
        let used: usize = self.nodes.iter().map(|n| n.v.len()).sum::<usize>()
            + self.links.iter().map(Self::link_rows).sum::<usize>();
        if used + extra > MAX_UNKNOWNS {
            return Err(Error::InvalidInput);
        }
        Ok(())
    }

    /// Add an additive node with coordinates `x` and velocities `v` (`node_dofs` each; any equal number of at least
    /// three in a mixed mesh).
    pub fn add_node(&mut self, x: &[f64], v: &[f64], fixed: bool) -> Result<usize, Error> {
        let finite = x.iter().chain(v).all(|a| a.is_finite());
        let size_ok = if self.node_dofs == 0 {
            x.len() >= 3
        } else {
            x.len() == self.node_dofs
        };
        if !size_ok || v.len() != x.len() || !finite {
            return Err(Error::InvalidInput);
        }
        self.check_capacity(x.len())?;
        self.nodes.push(MeshNode {
            x: x.to_vec(),
            v: v.to_vec(),
            a: Vec::new(),
            rotates: false,
            fixed,
            force: [0.; 3],
            torque: [0.; 3],
            mass: 0.,
            inertia: [[0.; 3]; 3],
            accumulators: Vec::new(),
        });
        Ok(self.nodes.len() - 1)
    }

    /// Add a rotation node (`ChNodeFEAxyzrot`, or a body once it has a mass) of a mixed mesh: world position, unit
    /// rotation quaternion (scalar first, norm within 1e-9 of one), world velocity and angular velocity in the node
    /// frame.
    pub fn add_rotation_node(
        &mut self,
        position: [f64; 3],
        rotation: [f64; 4],
        velocity: [f64; 3],
        angular_velocity: [f64; 3],
        fixed: bool,
    ) -> Result<usize, Error> {
        let finite = position
            .iter()
            .chain(&velocity)
            .chain(&angular_velocity)
            .all(|a| a.is_finite());
        if self.node_dofs != 0 || !finite || unit_quaternion(rotation).is_none() {
            return Err(Error::InvalidInput);
        }
        self.check_capacity(6)?;
        let mut x = position.to_vec();
        x.extend_from_slice(&rotation);
        let mut v = velocity.to_vec();
        v.extend_from_slice(&angular_velocity);
        self.nodes.push(MeshNode {
            x,
            v,
            a: Vec::new(),
            rotates: true,
            fixed,
            force: [0.; 3],
            torque: [0.; 3],
            mass: 0.,
            inertia: [[0.; 3]; 3],
            accumulators: Vec::new(),
        });
        Ok(self.nodes.len() - 1)
    }

    /// Own mass (kg) of a node and, for a rotation node, its inertia tensor in the node frame (kg m², symmetric):
    /// `ChNodeFEAxyz::SetMass`, `ChNodeFEAxyzrot::SetMass` and `SetInertia`, or the mass and inertia of a `ChBody`.
    /// An additive node takes no inertia.
    pub fn set_node_mass(
        &mut self,
        id: usize,
        mass: f64,
        inertia: [[f64; 3]; 3],
    ) -> Result<(), Error> {
        let node = self.nodes.get(id).ok_or(Error::InvalidInput)?;
        let symmetric = (0..3).all(|i| (0..3).all(|j| inertia[i][j] == inertia[j][i]));
        let finite = inertia.iter().flatten().all(|a| a.is_finite());
        let no_inertia = inertia.iter().flatten().all(|&a| a == 0.);
        if !mass.is_finite() || mass < 0. || !symmetric || !finite || (!node.rotates && !no_inertia)
        {
            return Err(Error::InvalidInput);
        }
        let node = &mut self.nodes[id];
        node.mass = mass;
        node.inertia = inertia;
        Ok(())
    }

    /// Current coordinates of the nodes `ids`, in order, for building an element.
    pub fn gather(&self, ids: &[usize]) -> Result<Vec<f64>, Error> {
        let mut out = Vec::new();
        for &id in ids {
            out.extend_from_slice(&self.nodes.get(id).ok_or(Error::InvalidInput)?.x);
        }
        Ok(out)
    }

    /// Set the position-level coordinates `x`, the velocities `v` and the accelerations `a` of a node, each with as many
    /// values as the node has (`NodeIntStateScatter` and `NodeIntStateScatterAcceleration`). The quaternion of a rotation
    /// node has a norm within 1e-9 of one. A refusal leaves the node unchanged.
    pub fn set_node_state(
        &mut self,
        id: usize,
        x: &[f64],
        v: &[f64],
        a: &[f64],
    ) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        let unit = |x: &[f64]| unit_quaternion([x[3], x[4], x[5], x[6]]).is_some();
        if x.len() != node.x.len()
            || v.len() != node.v.len()
            || a.len() != node.v.len()
            || !x.iter().chain(v).chain(a).all(|a| a.is_finite())
            || (node.rotates && !unit(x))
        {
            return Err(Error::InvalidInput);
        }
        node.x.copy_from_slice(x);
        node.v.copy_from_slice(v);
        node.a = a.to_vec();
        Ok(())
    }

    /// The accelerations of a node in the last step, in velocity coordinates (`GetPosDt2`, `GetAngAccLocal`): zero before
    /// the first one.
    pub fn node_acceleration(&self, id: usize) -> Option<Vec<f64>> {
        let node = self.nodes.get(id)?;
        Some(if node.a.is_empty() {
            vec![0.; node.v.len()]
        } else {
            node.a.clone()
        })
    }

    /// Set the velocities and accelerations of all nodes to zero (`ChMesh::ForceToRest`).
    pub fn force_to_rest(&mut self) {
        for node in &mut self.nodes {
            node.v.fill(0.);
            node.a.fill(0.);
        }
    }

    /// Set the velocities of a node (as many values as the node has velocity coordinates).
    pub fn set_velocity(&mut self, id: usize, v: &[f64]) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        if v.len() != node.v.len() || !v.iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        node.v.copy_from_slice(v);
        Ok(())
    }

    /// Add an element on the nodes `ids`.
    pub fn add_element(&mut self, ids: &[usize], element: E) -> Result<usize, Error> {
        self.add_element_within(ids, element, MAX_ELEMENTS)
    }

    // A solid tire has many small four-node tetrahedra. Its separate limit leaves the
    // WebAssembly budget for arbitrary mixed and higher-order elements unchanged.
    pub(crate) fn add_element_within(
        &mut self,
        ids: &[usize],
        element: E,
        limit: usize,
    ) -> Result<usize, Error> {
        let known = ids.iter().all(|&i| i < self.nodes.len());
        let uniform = self.node_dofs == 0 || element.node_dofs() == self.node_dofs;
        if ids.len() != element.node_count() || !uniform || !known || self.elements.len() >= limit {
            return Err(Error::InvalidInput);
        }
        let fits = ids.iter().enumerate().all(|(slot, &id)| {
            let node = &self.nodes[id];
            node.x.len() == element.slot_dofs(slot) && node.rotates == element.slot_rotates(slot)
        });
        if !fits {
            return Err(Error::InvalidInput);
        }
        self.elements.push((ids.to_vec(), element));
        self.builders.push(None);
        Ok(self.elements.len() - 1)
    }

    /// Add a `ChLoad<ChLoaderPressure>` of the system on the element `element`: the pressure (Pa) against the
    /// normal of its current mid-surface, integrated with `points` (1 to 10, `SetIntegrationPoints`) Gauss points per
    /// direction, without a Jacobian (`IsStiff` false). Elements without a loadable surface refuse it.
    ///
    /// Each node receives its own rows of the load. `compiled_quirks` reproduces `ChLoad::LoadIntLoadResidual_F`
    /// (ChLoad.cpp:144-151), whose row counter advances only over active sub-blocks: behind every fixed node of the
    /// element the free nodes receive the rows of an earlier node, shifted by the number of fixed nodes ahead, and the
    /// last rows are dropped.
    pub fn add_pressure(
        &mut self,
        element: usize,
        pressure: f64,
        points: usize,
        compiled_quirks: bool,
    ) -> Result<usize, Error> {
        let (ids, e) = self.elements.get(element).ok_or(Error::InvalidInput)?;
        if !pressure.is_finite()
            || !(1..=10).contains(&points)
            || self.pressures.len() >= MAX_ELEMENTS
        {
            return Err(Error::InvalidInput);
        }
        let (x, _) = self.element_state(ids);
        e.pressure_forces(&x, pressure, points)?;
        self.pressures.push(ShellLoad {
            element,
            kind: ShellLoadKind::Pressure { pressure, points },
            compiled_quirks,
        });
        Ok(self.pressures.len() - 1)
    }

    /// Add a `ChLoad<ChLoaderForceOnSurface>`: the world force `force` (N) at the surface coordinates `(u, v)` (each in
    /// [-1, 1]) of a shell (ANCF 3423, ANCF 3833 or Reissner), applied through `ChLoaderUVatomic::ComputeQ` at the state
    /// of each step; `compiled_quirks` shifts the rows behind fixed nodes as [`Mesh::add_pressure`] does. It shares the
    /// load ids of [`Mesh::add_pressure`]; a refusal leaves the mesh unchanged.
    pub fn add_surface_force(
        &mut self,
        element: usize,
        u: f64,
        v: f64,
        force: [f64; 3],
        compiled_quirks: bool,
    ) -> Result<usize, Error> {
        let (ids, e) = self.elements.get(element).ok_or(Error::InvalidInput)?;
        let inside = |a: f64| (-1.0..=1.0).contains(&a);
        if !inside(u)
            || !inside(v)
            || !force.iter().all(|f| f.is_finite())
            || self.pressures.len() >= MAX_ELEMENTS
        {
            return Err(Error::InvalidInput);
        }
        let (x, _) = self.element_state(ids);
        e.surface_force(&x, u, v, force)?;
        self.pressures.push(ShellLoad {
            element,
            kind: ShellLoadKind::Point { u, v, force },
            compiled_quirks,
        });
        Ok(self.pressures.len() - 1)
    }

    /// Force applied to the position of a node (world frame).
    pub fn set_force(&mut self, id: usize, force: [f64; 3]) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        if !force.iter().all(|f| f.is_finite()) {
            return Err(Error::InvalidInput);
        }
        node.force = force;
        Ok(())
    }

    /// Torque applied to a rotation node, in the node frame.
    pub fn set_torque(&mut self, id: usize, torque: [f64; 3]) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        if !node.rotates || !torque.iter().all(|f| f.is_finite()) {
            return Err(Error::InvalidInput);
        }
        node.torque = torque;
        Ok(())
    }

    /// Add a link. `NodeFrame` takes an additive node, `NodeSlopeFrame` a node with at least one slope vector, and
    /// both a rotation node as the body; the frame rotation must be a unit quaternion. A link whose node and body are
    /// both fixed, or a second link of the same kind between the same node and body, is refused: its rows would make
    /// every step singular.
    pub fn add_link(&mut self, link: Link) -> Result<usize, Error> {
        if self.refuses_link(&link, None) {
            return Err(Error::InvalidInput);
        }
        self.check_capacity(Self::link_rows(&link))?;
        self.links.push(link);
        self.reactions.push(vec![0.; Self::link_rows(&link)]);
        Ok(self.links.len() - 1)
    }

    /// Whether `link` does not fit the nodes, or repeats rows of a link other than `replaced`.
    fn refuses_link(&self, link: &Link, replaced: Option<usize>) -> bool {
        let rotates = |id: usize| self.nodes.get(id).map(|n| n.rotates);
        let ok = match *link {
            Link::NodeFrame {
                node,
                body,
                position,
                rotation,
            } => {
                rotates(node) == Some(false)
                    && rotates(body) == Some(true)
                    && position.iter().all(|a| a.is_finite())
                    && unit_quaternion(rotation).is_some()
            }
            Link::NodeSlopeFrame {
                node,
                body,
                rotation,
            } => {
                rotates(node) == Some(false)
                    && self.nodes[node].x.len() >= 6
                    && rotates(body) == Some(true)
                    && unit_quaternion(rotation).is_some()
            }
            Link::MateFix {
                node,
                body,
                position1,
                rotation1,
                position2,
                rotation2,
            } => {
                node != body
                    && rotates(node) == Some(true)
                    && rotates(body) == Some(true)
                    && position1.iter().chain(&position2).all(|a| a.is_finite())
                    && unit_quaternion(rotation1).is_some()
                    && unit_quaternion(rotation2).is_some()
            }
            Link::SpeedMotor {
                node,
                body,
                position,
                rotation,
                speed,
                offset,
                travel,
            } => {
                node != body
                    && rotates(node) == Some(true)
                    && rotates(body) == Some(true)
                    && position
                        .iter()
                        .chain(&[speed, offset, travel, offset + travel])
                        .all(|a| a.is_finite())
                    && unit_quaternion(rotation).is_some()
            }
            Link::NodeFace {
                node, face, offset, ..
            } => {
                [node, face[0], face[1], face[2]]
                    .iter()
                    .all(|&n| n < self.nodes.len())
                    && offset.is_finite()
                    && self.face_rows(link).is_some()
            }
        };
        let kind = |l: &Link| match l {
            Link::NodeFrame { .. } => 0,
            Link::NodeSlopeFrame { .. } => 1,
            // Both hold all six rows.
            Link::MateFix { .. } | Link::SpeedMotor { .. } => 2,
            Link::NodeFace { .. } => 3,
        };
        let (node, body) = link.ends();
        // A node keeps its place on one face.
        let same = |l: &Link| {
            kind(l) == kind(link)
                && (l.ends() == (node, body) || (kind(l) == 3 && l.ends().0 == node))
        };
        let fixed = |n: usize| self.nodes[n].fixed;
        let held = |l: &Link| match *l {
            Link::NodeFace { face, .. } => face.into_iter().all(fixed),
            _ => fixed(body),
        };
        let mut others = (0..self.links.len())
            .filter(|&i| Some(i) != replaced)
            .map(|i| &self.links[i]);
        // A link between two fixed nodes keeps an all-zero row (`ChSystemDescriptor` counts it), and a second link of
        // the same kind between the same node and body repeats rows: either makes every later step singular.
        let singular = ok && ((fixed(node) && held(link)) || others.any(same));
        !ok || singular
    }

    /// Put `link` in the place of the link `id`, as `Initialize` of a link that the system already holds; both have the
    /// same number of rows. Refused links are those of [`Mesh::add_link`].
    pub fn set_link(&mut self, id: usize, link: Link) -> Result<(), Error> {
        let old = self.links.get(id).ok_or(Error::InvalidInput)?;
        if Self::link_rows(old) != Self::link_rows(&link) || self.refuses_link(&link, Some(id)) {
            return Err(Error::InvalidInput);
        }
        self.links[id] = link;
        Ok(())
    }

    /// Put `element` in the place of the element `id`, on the same nodes, as another `SetupInitial` after a change of
    /// its section or knots.
    pub fn set_element(&mut self, id: usize, element: E) -> Result<(), Error> {
        let (ids, old) = self.elements.get(id).ok_or(Error::InvalidInput)?;
        let same = element.node_count() == old.node_count()
            && (0..ids.len()).all(|s| {
                element.slot_dofs(s) == old.slot_dofs(s)
                    && element.slot_rotates(s) == old.slot_rotates(s)
            });
        if !same {
            return Err(Error::InvalidInput);
        }
        self.elements[id].1 = element;
        self.builders[id] = None;
        Ok(())
    }

    /// A `ChLinkNodeFrame` as `Initialize(node, body, pos)` builds it from the current state: the attachment point is
    /// `point` (world, the node position when `None`) and the frame axes are those of the body.
    pub fn node_frame_link(
        &self,
        node: usize,
        body: usize,
        point: Option<[f64; 3]>,
    ) -> Result<Link, Error> {
        let n = self.nodes.get(node).ok_or(Error::InvalidInput)?;
        let b = self
            .nodes
            .get(body)
            .filter(|b| b.rotates)
            .ok_or(Error::InvalidInput)?;
        let p = point.map_or(n.position(), |p| Vec3::new(p[0], p[1], p[2]));
        if !p.is_finite() {
            return Err(Error::InvalidInput);
        }
        let local = mul_t(&matrix(b.rotation()), p - b.position());
        Ok(Link::NodeFrame {
            node,
            body,
            position: [local.x, local.y, local.z],
            rotation: [1., 0., 0., 0.],
        })
    }

    /// A `ChLinkNodeSlopeFrame` as `Initialize(node, body, dir)` builds it from the current state: the direction is
    /// `direction` (world, the first slope of the node when `None`), and the frame is `SetFromAxisX` of it in body
    /// coordinates.
    pub fn node_slope_frame_link(
        &self,
        node: usize,
        body: usize,
        direction: Option<[f64; 3]>,
    ) -> Result<Link, Error> {
        let n = self
            .nodes
            .get(node)
            .filter(|n| !n.rotates && n.x.len() >= 6)
            .ok_or(Error::InvalidInput)?;
        let b = self
            .nodes
            .get(body)
            .filter(|b| b.rotates)
            .ok_or(Error::InvalidInput)?;
        let d = direction.map_or(Vec3::new(n.x[3], n.x[4], n.x[5]), |d| {
            Vec3::new(d[0], d[1], d[2])
        });
        let local = mul_t(&matrix(b.rotation()), d);
        let rotation = crate::basis::Basis3::from_axis_x(local, None)
            .ok_or(Error::InvalidInput)?
            .quaternion();
        Ok(Link::NodeSlopeFrame {
            node,
            body,
            rotation: [rotation.w, rotation.x, rotation.y, rotation.z],
        })
    }

    /// A `ChLinkNodeFace` as `Initialize(node, face)` builds it from the current state: the node keeps its place over
    /// the triangle of the nodes `face`.
    pub fn node_face_link(&self, node: usize, face: [usize; 3]) -> Result<Link, Error> {
        let at = |n: usize| self.nodes.get(n).map(|n| n.position());
        let point = at(node).ok_or(Error::InvalidInput)?;
        let [Some(a), Some(b), Some(c)] = face.map(at) else {
            return Err(Error::InvalidInput);
        };
        let (offset, s2, s3) = crate::fea::contact::triangle_plane_distance(point, a, b, c)
            .ok_or(Error::InvalidInput)?;
        Ok(Link::NodeFace {
            node,
            face,
            area: [s2, s3],
            offset,
        })
    }

    /// A `ChLinkMateFix` as `Initialize(node, body)` builds it from the current state: both frames are the frame of
    /// the node, `ChFrame(*body1)`.
    pub fn mate_fix_link(&self, node: usize, body: usize) -> Result<Link, Error> {
        let n = self
            .nodes
            .get(node)
            .filter(|n| n.rotates)
            .ok_or(Error::InvalidInput)?;
        let b = self
            .nodes
            .get(body)
            .filter(|b| b.rotates && body != node)
            .ok_or(Error::InvalidInput)?;
        let local = mul_t(&matrix(b.rotation()), n.position() - b.position());
        let q = b.rotation().conjugate() * n.rotation();
        Ok(Link::MateFix {
            node,
            body,
            position1: [0.; 3],
            rotation1: [1., 0., 0., 0.],
            position2: [local.x, local.y, local.z],
            rotation2: [q.w, q.x, q.y, q.z],
        })
    }

    /// The link `id`.
    pub fn link(&self, id: usize) -> Option<&Link> {
        self.links.get(id)
    }

    /// The reaction of a link after the last step: the multipliers of its rows (N), `GetReactionOnNode` in the link
    /// frame for `NodeFrame`, the Y and Z components for `NodeSlopeFrame`, the six rows of `MateFix`.
    pub fn reactions(&self, link: usize) -> Option<&[f64]> {
        self.reactions.get(link).map(Vec::as_slice)
    }

    /// `GetReactionOnNode` of a link after the last step: for `NodeFrame` the force on the node in the link frame
    /// (the multipliers), for `NodeSlopeFrame` the torque `C^T (z x C (0, l1, l2))` with `z = A^T d` at the current
    /// state, `A` the body rotation, `C` the link frame and `d` the slope (`-ChLinkNodeSlopeFrame::GetReactionOnBody`).
    pub fn reaction_on_node(&self, link: usize) -> Option<[f64; 3]> {
        let l = self.reactions.get(link)?;
        match *self.links.get(link)? {
            Link::NodeFrame { .. } | Link::NodeFace { .. } => Some([l[0], l[1], l[2]]),
            Link::MateFix { .. } | Link::SpeedMotor { .. } => None,
            Link::NodeSlopeFrame {
                node,
                body,
                rotation,
            } => {
                let (n, b) = (&self.nodes[node], &self.nodes[body]);
                let c = matrix(Quat::new(
                    rotation[0],
                    rotation[1],
                    rotation[2],
                    rotation[3],
                ));
                let z = mul_t(&matrix(b.rotation()), Vec3::new(n.x[3], n.x[4], n.x[5]));
                let t = mul_t(&c, z.cross(mul(&c, Vec3::new(0., l[0], l[1]))));
                Some([t.x, t.y, t.z])
            }
        }
    }

    /// Number of rows of `link`.
    pub(crate) fn link_rows(link: &Link) -> usize {
        match link {
            Link::NodeFrame { .. } | Link::NodeFace { .. } => 3,
            Link::NodeSlopeFrame { .. } => 2,
            Link::MateFix { .. } | Link::SpeedMotor { .. } => 6,
        }
    }

    /// Values and Jacobians of all link rows at the current state.
    fn rows(&self) -> Vec<Row> {
        let mut rows = Vec::new();
        for (id, link) in self.links.iter().enumerate() {
            if matches!(link, Link::NodeFace { .. }) {
                // A triangle that lost its area fails the step.
                let failed = || ([f64::NAN; 3], [vec![], vec![], vec![]]);
                let (values, blocks) = self.face_rows(link).unwrap_or_else(failed);
                rows.extend((0..3).map(|k| Row {
                    link: id,
                    value: values[k],
                    rate: 0.,
                    jacobian: blocks[k].clone(),
                }));
                continue;
            }
            let (node, body) = link.ends();
            Self::rows_between(id, link, &self.nodes[node], &self.nodes[body], &mut rows);
        }
        rows
    }

    /// The gap (m) and the Jacobian rows of a [`Link::NodeFace`]. None for another link and for a triangle without
    /// area.
    fn face_rows(&self, link: &Link) -> Option<([f64; 3], [Entries; 3])> {
        let Link::NodeFace {
            node,
            face,
            area,
            offset,
        } = *link
        else {
            return None;
        };
        let ids = [node, face[0], face[1], face[2]];
        let nodes = ids.map(|n| {
            let position = self.nodes[n].position();
            crate::fea::Node {
                reference: position,
                position,
                velocity: Vec3::ZERO,
                load: Vec3::ZERO,
                fixed: false,
                mass: 0.,
            }
        });
        let on_face = crate::truss::FaceLink {
            node: 0,
            face: [1, 2, 3],
            area,
            offset,
        };
        let distinct = (0..4).all(|i| (0..i).all(|j| ids[i] != ids[j]));
        let (gap, blocks) = on_face.evaluate_nodes(&nodes).ok().filter(|_| distinct)?;
        let row = |k: usize| {
            let part = |v: Vec3| [v.x, v.y, v.z][k];
            let mut row = vec![(node, k, 1.)];
            for (&vertex, columns) in face.iter().zip(&blocks) {
                row.extend((0..3).map(|j| (vertex, j, part(columns[j]))));
            }
            row
        };
        Some(([gap.x, gap.y, gap.z], [row(0), row(1), row(2)]))
    }

    /// The rows of `link` between the states of its node `n` and its body `b`, as the link `id`.
    fn rows_between(id: usize, link: &Link, n: &MeshNode, b: &MeshNode, rows: &mut Vec<Row>) {
        match *link {
            Link::NodeFrame {
                node,
                body,
                position,
                rotation,
            } => {
                let aro = matrix(Quat::new(
                    rotation[0],
                    rotation[1],
                    rotation[2],
                    rotation[3],
                ));
                let aow = matrix(b.rotation());
                let arw = mat_mul3(&aow, &aro);
                let point =
                    b.position() + mul(&aow, Vec3::new(position[0], position[1], position[2]));
                let residual = mul_t(&arw, n.position() - point);
                let jrb = transposed_times_skew(&aro, mul_t(&aow, n.position() - b.position()));
                for (k, value) in [residual.x, residual.y, residual.z].into_iter().enumerate() {
                    let mut jacobian = Vec::new();
                    for j in 0..3 {
                        jacobian.push((node, j, arw[j][k]));
                        jacobian.push((body, j, -arw[j][k]));
                        jacobian.push((body, 3 + j, jrb[k][j]));
                    }
                    rows.push(Row {
                        link: id,
                        value,
                        rate: 0.,
                        jacobian,
                    });
                }
            }
            Link::NodeFace { .. } => {}
            Link::MateFix {
                node,
                body,
                position1,
                rotation1,
                position2,
                rotation2,
            } => rows.extend(Self::mate_rows(
                id,
                (node, n),
                (body, b),
                [position1, position2],
                [rotation1, rotation2],
            )),
            Link::SpeedMotor {
                node,
                body,
                position,
                rotation,
                speed,
                offset,
                travel,
            } => {
                let at_node = ([0.; 3], [1., 0., 0., 0.]);
                let mut held = Self::mate_rows(
                    id,
                    (node, n),
                    (body, b),
                    [at_node.0, position],
                    [at_node.1, rotation],
                );
                held[2].value -= offset + travel;
                held[2].rate = -speed;
                rows.extend(held);
            }
            Link::NodeSlopeFrame {
                node,
                body,
                rotation,
            } => {
                let aro = matrix(Quat::new(
                    rotation[0],
                    rotation[1],
                    rotation[2],
                    rotation[3],
                ));
                let aow = matrix(b.rotation());
                let arw = mat_mul3(&aow, &aro);
                let slope = Vec3::new(n.x[3], n.x[4], n.x[5]);
                let residual = mul_t(&arw, slope);
                let jrb = transposed_times_skew(&aro, mul_t(&aow, slope));
                for (k, value) in [(1, residual.y), (2, residual.z)] {
                    let mut jacobian = Vec::new();
                    for j in 0..3 {
                        jacobian.push((node, 3 + j, arw[j][k]));
                        jacobian.push((body, 3 + j, jrb[k][j]));
                    }
                    rows.push(Row {
                        link: id,
                        value,
                        rate: 0.,
                        jacobian,
                    });
                }
            }
        }
    }

    /// The rows of `ChLinkMateGeneric::Update` with all six constrained, body 1 the node and body 2 the body.
    fn mate_rows(
        id: usize,
        (node, b1): (usize, &MeshNode),
        (body, b2): (usize, &MeshNode),
        p: [[f64; 3]; 2],
        q: [[f64; 4]; 2],
    ) -> Vec<Row> {
        let vec = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let quat = |a: [f64; 4]| Quat::new(a[0], a[1], a[2], a[3]);
        let skew = |v: Vec3| [[0., -v.z, v.y], [v.z, 0., -v.x], [-v.y, v.x, 0.]];
        let transpose = |a: [[f64; 3]; 3]| -> [[f64; 3]; 3] {
            std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
        };
        let (ra, rb) = (matrix(b1.rotation()), matrix(b2.rotation()));
        let f1_pos = b1.position() + mul(&ra, vec(p[0]));
        let f2_pos = b2.position() + mul(&rb, vec(p[1]));
        let f2_rot = b2.rotation() * quat(q[1]);
        let rel_rot = f2_rot.conjugate() * (b1.rotation() * quat(q[0]));
        let r2t = transpose(matrix(f2_rot));
        let rel_pos = mul(&r2t, f1_pos - f2_pos);
        // Jr1 = -R2^T Ra ~p1, Jr2 = Rf2^T ~(p2 + Rb^T (F1 - F2)), Jw1 = P^T R2^T Ra, Jw2 = -P^T R2^T Rb with
        // P = (e0 I + ~e) / 2 of the relative quaternion.
        let jr1 = mat_mul3(&mat_mul3(&r2t, &ra), &skew(vec(p[0])));
        let r12 = mul_t(&rb, f1_pos - f2_pos);
        let jr2 = mat_mul3(&transpose(matrix(quat(q[1]))), &skew(vec(p[1]) + r12));
        let sv = skew(Vec3::new(rel_rot.x, rel_rot.y, rel_rot.z));
        let pm: [[f64; 3]; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|j| 0.5 * (if i == j { rel_rot.w } else { 0. } + sv[i][j]))
        });
        let pr = mat_mul3(&transpose(pm), &r2t);
        let (jw1, jw2) = (mat_mul3(&pr, &ra), mat_mul3(&pr, &rb));
        let values = [
            rel_pos.x, rel_pos.y, rel_pos.z, rel_rot.x, rel_rot.y, rel_rot.z,
        ];
        let mut rows = Vec::with_capacity(6);
        for (k, value) in values.into_iter().enumerate() {
            let mut jacobian = Vec::with_capacity(12);
            for j in 0..3 {
                if k < 3 {
                    jacobian.push((node, j, r2t[k][j]));
                    jacobian.push((node, 3 + j, -jr1[k][j]));
                    jacobian.push((body, j, -r2t[k][j]));
                    jacobian.push((body, 3 + j, jr2[k][j]));
                } else {
                    jacobian.push((node, 3 + j, jw1[k - 3][j]));
                    jacobian.push((body, 3 + j, -jw2[k - 3][j]));
                }
            }
            rows.push(Row {
                link: id,
                value,
                rate: 0.,
                jacobian,
            });
        }
        rows
    }

    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        let mut size = 0;
        let offsets = self
            .nodes
            .iter()
            .map(|n| {
                (!n.fixed).then(|| {
                    size += n.v.len();
                    size - n.v.len()
                })
            })
            .collect();
        (offsets, size)
    }

    fn element_state(&self, ids: &[usize]) -> (Vec<f64>, Vec<f64>) {
        let mut x = Vec::new();
        let mut v = Vec::new();
        for &id in ids {
            x.extend_from_slice(&self.nodes[id].x);
            v.extend_from_slice(&self.nodes[id].v);
        }
        (x, v)
    }

    /// Generalised forces on all free coordinates: applied node forces and torques, gravity on the node masses, the
    /// gyroscopic torques, element internal forces and element gravity. Caches the element states.
    fn forces(&mut self, offsets: &[Option<usize>], size: usize) -> Result<Vec<f64>, Error> {
        self.calls.count_forces();
        let mut f = vec![0.; size];
        let gravity = self.gravity;
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                let applied = node.applied();
                for j in 0..3 {
                    f[o + j] += applied[j];
                }
                if node.rotates {
                    let w = Vec3::new(node.v[3], node.v[4], node.v[5]);
                    let gyro = w.cross(mul(&node.inertia, w));
                    for (j, g) in [gyro.x, gyro.y, gyro.z].into_iter().enumerate() {
                        f[o + 3 + j] += applied[3 + j] - g;
                    }
                }
            }
        }
        let states: Vec<_> = self
            .elements
            .iter()
            .map(|(ids, _)| self.element_state(ids))
            .collect();
        for ((ids, element), (x, v)) in self.elements.iter_mut().zip(states) {
            if element.uses_accelerations() {
                let mut a = Vec::with_capacity(v.len());
                for node in ids.iter().map(|&id| &self.nodes[id]) {
                    if node.a.is_empty() {
                        a.resize(a.len() + node.v.len(), 0.);
                    } else {
                        a.extend_from_slice(&node.a);
                    }
                }
                element.set_accelerations(&a);
            }
            let internal = element.internal_forces(&x, &v)?;
            let weight = element.gravity_forces(gravity)?;
            let mut local = 0;
            for &id in ids.iter() {
                let len = self.nodes[id].v.len();
                if let Some(o) = offsets[id] {
                    for j in 0..len {
                        f[o + j] += internal[local + j] + weight[local + j];
                    }
                }
                local += len;
            }
        }
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                for j in 0..3 {
                    f[o + j] += node.mass * gravity[j];
                }
            }
        }
        for &ShellLoad {
            element,
            kind,
            compiled_quirks,
        } in &self.pressures
        {
            let (ids, e) = &self.elements[element];
            let (x, _) = self.element_state(ids);
            let q = match kind {
                ShellLoadKind::Pressure { pressure, points } => {
                    e.pressure_forces(&x, pressure, points)?
                }
                ShellLoadKind::Point { u, v, force } => e.surface_force(&x, u, v, force)?,
            };
            let mut local = 0;
            for &id in ids.iter() {
                let len = self.nodes[id].v.len();
                if let Some(o) = offsets[id] {
                    for j in 0..len {
                        f[o + j] += q[local + j];
                    }
                    local += len;
                } else if !compiled_quirks {
                    local += len;
                }
            }
        }
        if f.iter().all(|a| a.is_finite()) {
            Ok(f)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    /// The empty system of `size` free coordinates and the link `rows`: dense, or compressed rows that hold every
    /// coordinate pair of two free nodes of one element or of one node, and the coordinates of the free nodes of each
    /// link row in its row and column. A sparse pattern larger than [`MAX_MATRIX_ENTRIES`] fails before it is
    /// allocated.
    fn system(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        rows: &[Row],
        sparse: bool,
    ) -> Result<System, Error> {
        let stride = size + rows.len();
        if !sparse {
            return Ok(System::dense(stride));
        }
        let mut neighbours: Vec<Vec<usize>> = (0..self.nodes.len()).map(|a| vec![a]).collect();
        for (ids, _) in &self.elements {
            for &a in ids.iter().filter(|&&a| offsets[a].is_some()) {
                neighbours[a].extend(ids.iter().filter(|&&b| offsets[b].is_some()));
            }
        }
        for load in self.body_loads.iter().filter(|l| l.stiff) {
            if offsets[load.node].is_some() && offsets[load.body].is_some() {
                neighbours[load.node].push(load.body);
                neighbours[load.body].push(load.node);
            }
        }
        let mut row_nodes: Vec<Vec<usize>> = Vec::with_capacity(rows.len());
        let mut node_rows: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for (r, row) in rows.iter().enumerate() {
            let mut nodes: Vec<usize> = row
                .jacobian
                .iter()
                .map(|&(node, _, _)| node)
                .filter(|&n| offsets[n].is_some())
                .collect();
            nodes.sort_unstable();
            nodes.dedup();
            for &node in &nodes {
                node_rows[node].push(r);
            }
            row_nodes.push(nodes);
        }
        let mut total = 0usize;
        for (a, list) in neighbours.iter_mut().enumerate() {
            list.sort_unstable();
            list.dedup();
            if offsets[a].is_some() {
                let width: usize =
                    list.iter().map(|&b| self.nodes[b].v.len()).sum::<usize>() + node_rows[a].len();
                total = total.saturating_add(width.saturating_mul(self.nodes[a].v.len()));
            }
        }
        for nodes in &row_nodes {
            total = total.saturating_add(nodes.iter().map(|&b| self.nodes[b].v.len()).sum());
        }
        if total > MAX_MATRIX_ENTRIES {
            return Err(Error::SolveFailed);
        }
        let mut row_offsets = Vec::with_capacity(stride + 1);
        let mut columns = Vec::with_capacity(total);
        row_offsets.push(0);
        let block = |nodes: &[usize], columns: &mut Vec<usize>| {
            for &b in nodes {
                if let Some(o) = offsets[b] {
                    columns.extend(o..o + self.nodes[b].v.len());
                }
            }
        };
        for (a, offset) in offsets.iter().enumerate() {
            if offset.is_some() {
                for _ in 0..self.nodes[a].v.len() {
                    block(&neighbours[a], &mut columns);
                    columns.extend(node_rows[a].iter().map(|&r| size + r));
                    row_offsets.push(columns.len());
                }
            }
        }
        for nodes in &row_nodes {
            block(nodes, &mut columns);
            row_offsets.push(columns.len());
        }
        Ok(System::Sparse {
            offsets: row_offsets,
            values: vec![0.; columns.len()],
            columns,
            missed: false,
        })
    }

    /// Add `factors[0] K + factors[1] R + factors[2] M` of the free coordinates to `system`.
    fn assemble(
        &self,
        offsets: &[Option<usize>],
        factors: [f64; 3],
        system: &mut System,
    ) -> Result<(), Error> {
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                for j in 0..3 {
                    system.add(o + j, o + j, factors[2] * node.mass);
                }
                if node.rotates {
                    for i in 0..3 {
                        for j in 0..3 {
                            system.add(o + 3 + i, o + 3 + j, factors[2] * node.inertia[i][j]);
                        }
                    }
                }
            }
        }
        for (ids, element) in &self.elements {
            let local = element.krm(factors[0], factors[1], factors[2])?;
            let lens: Vec<usize> = ids.iter().map(|&id| self.nodes[id].v.len()).collect();
            let n: usize = lens.iter().sum();
            if local.len() != n * n {
                return Err(Error::NumericalFailure);
            }
            let mut la = 0;
            for (a, &ia) in ids.iter().enumerate() {
                let mut lb = 0;
                if let Some(oa) = offsets[ia] {
                    for (b, &ib) in ids.iter().enumerate() {
                        if let Some(ob) = offsets[ib] {
                            for i in 0..lens[a] {
                                for j in 0..lens[b] {
                                    system.add(oa + i, ob + j, local[(la + i) * n + lb + j]);
                                }
                            }
                        }
                        lb += lens[b];
                    }
                }
                la += lens[a];
            }
        }
        Ok(())
    }

    /// Add the link rows to the system of `size` free coordinates: `Cq` below and `Cq^T` to the right, and `rhs` of
    /// the rows `-value(row)` from `constant`.
    fn add_rows(
        rows: &[Row],
        offsets: &[Option<usize>],
        size: usize,
        system: &mut System,
        rhs: &mut [f64],
        constant: impl Fn(f64) -> f64,
    ) {
        for (r, row) in rows.iter().enumerate() {
            for &(node, j, value) in &row.jacobian {
                if let Some(o) = offsets[node] {
                    system.add(size + r, o + j, value);
                    system.add(o + j, size + r, value);
                }
            }
            rhs[size + r] = -constant(row.value) - row.rate;
        }
    }

    /// Store the multipliers of the rows: the second block of the solution is `-scale l`.
    fn store_reactions(&mut self, rows: &[Row], solution: &[f64], scale: f64) {
        let mut next = vec![0; self.links.len()];
        for (row, s) in rows.iter().zip(solution) {
            self.reactions[row.link][next[row.link]] = -s / scale;
            next[row.link] += 1;
        }
    }
}

impl<E: Element + Clone> Mesh<E> {
    /// Run `step`, which evaluates the element forces and so stores the internal (plastic) state of each element
    /// before it can still fail; a failure restores the elements as they were, so a failed step leaves the whole
    /// mesh unchanged. `step` changes the nodes and the time only once it can no longer fail.
    fn keep_on_failure(
        &mut self,
        step: impl FnOnce(&mut Self) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let saved: Vec<E> = self.elements.iter().map(|(_, e)| e.clone()).collect();
        let result = step(self);
        if result.is_err() {
            for ((_, element), old) in self.elements.iter_mut().zip(saved) {
                *element = old;
            }
        }
        result
    }

    /// The generalized forces of the free coordinates at the current state, `ChSystem::LoadResidual_F` with the
    /// factor 1: applied node forces and torques, gravity, gyroscopic torques, element internal forces and the
    /// pressure loads, in velocity coordinates (N, N m), node after node with the fixed nodes left out. The mesh,
    /// the internal state of its elements included, is unchanged.
    pub fn residual_forces(&self) -> Result<Vec<f64>, Error> {
        let (offsets, size) = self.offsets();
        let mut f = self.clone().forces(&offsets, size)?;
        self.calls.count_forces();
        let evaluations = self.body_load_evaluations()?;
        self.add_load_forces(&offsets, &evaluations, &mut f);
        let faces = self.face_pressure_terms()?;
        self.add_face_pressures(&offsets, &faces, [0.; 3], Some(&mut f), None);
        Ok(f)
    }

    fn check_steppable(&self) -> Result<(Vec<Option<usize>>, usize), Error> {
        let (offsets, size) = self.offsets();
        let massless = self.nodes.iter().all(|n| n.mass == 0.);
        if size == 0 || (self.elements.is_empty() && self.links.is_empty() && massless) {
            return Err(Error::InvalidInput);
        }
        Ok((offsets, size))
    }

    /// One linear static step `K dx = F` from the current state, as `ChSystem::DoStaticLinear`, with the link rows
    /// `Cq dx = -C`. A failure leaves the mesh, the internal state of its elements included, unchanged. A mesh with a mechanism that the load excites fails with `SolveFailed` ([`STATIC_RESIDUAL_LIMIT`], [`STATIC_CORRECTION_LIMIT`]).
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        let (offsets, size) = self.check_steppable()?;
        self.keep_on_failure(|m| m.static_step(&offsets, size))
    }

    /// One step of `ChTimestepperEulerImplicitLinearized`:
    /// `(M + dt R + dt^2 K) v1 + Cq^T (-dt l) = M v0 + dt F + dt R v0`, `Cq v1 = -clamp(C / dt)`, then the nodes move
    /// by `dt v1`; [`Mesh::set_compiled_quirks`] drops `dt R v0` as compiled. A failure leaves the mesh, the internal state of its elements included, unchanged.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.check_steppable()?;
        self.keep_on_failure(|m| {
            let mut clock = Clock::native(m.clock);
            run_now(async { Some(m.implicit_step(&offsets, size, dt, &mut clock).await) })
                .unwrap_or(Err(Error::NumericalFailure))
        })
    }
}

impl<E: Element> Mesh<E> {
    fn static_step(&mut self, offsets: &[Option<usize>], size: usize) -> Result<(), Error> {
        let mut rows = self.rows();
        let stride = size + rows.len();
        let sparse = self.sparse(stride).ok_or(Error::InvalidInput)?;
        for row in &mut rows {
            row.rate = 0.;
        }
        let mut f = self.forces(offsets, size)?;
        let evaluations = self.body_load_evaluations()?;
        self.add_load_forces(offsets, &evaluations, &mut f);
        let faces = self.face_pressure_terms()?;
        self.add_face_pressures(offsets, &faces, [1., 0., 0.], Some(&mut f), None);
        let mut k = self.system(offsets, size, &rows, sparse)?;
        self.assemble(offsets, [1., 0., 0.], &mut k)?;
        self.calls.count_matrices();
        self.add_load_jacobians(offsets, &evaluations, [1., 0., 0.], &mut k);
        self.add_face_pressures(offsets, &faces, [1., 0., 0.], None, Some(&mut k));
        let mut rhs = f;
        rhs.resize(stride, 0.);
        Self::add_rows(&rows, offsets, size, &mut k, &mut rhs, |c| c);
        // Link rows (m) are weighted by the largest stiffness on the diagonal, so that every row compares in newtons.
        let stiffness = k.largest_diagonal(size);
        let weight = |i: usize| {
            if i < size || stiffness == 0. {
                1.
            } else {
                stiffness
            }
        };
        let b = rhs.clone();
        let accept = |product: &[f64]| {
            let (residual, load) = product.iter().zip(&b).enumerate().fold(
                (0., 0.),
                |(r, l): (f64, f64), (i, (x, y))| {
                    let w = weight(i);
                    (r + (w * (x - y)).powi(2), l + (w * y).powi(2))
                },
            );
            residual <= STATIC_RESIDUAL_LIMIT * STATIC_RESIDUAL_LIMIT * load
        };
        let dx = k.solve_accepted(rhs, size, accept)?;
        for (node, offset) in self.nodes.iter_mut().zip(offsets) {
            if let Some(o) = offset {
                let len = node.v.len();
                node.increment(&dx[*o..*o + len]);
            }
        }
        self.store_reactions(&rows, &dx[size..], 1.);
        self.commit_load_outputs(evaluations);
        Ok(())
    }

    async fn implicit_step(
        &mut self,
        offsets: &[Option<usize>],
        size: usize,
        dt: f64,
        clock: &mut Clock,
    ) -> Result<(), Error> {
        let sparse = self
            .sparse(size + self.link_row_count())
            .ok_or(Error::InvalidInput)?;
        let step = self
            .prepare_implicit(offsets, size, dt, sparse, RECOVERY_CLAMP, clock)
            .await?;
        let v = step.h.solve(step.rhs)?;
        self.commit_implicit(offsets, size, dt, step.pending, &v)
    }

    /// Number of rows of all links of the mesh.
    pub(crate) fn link_row_count(&self) -> usize {
        self.links.iter().map(Self::link_rows).sum()
    }

    /// The linear system of one step of `ChTimestepperEulerImplicitLinearized` at the current state: the matrix
    /// `[M + dt R + dt² K, Cqᵀ; Cq, 0]` of the free coordinates and the links of the mesh, and its right-hand side. A
    /// row corrects its position error by at most `recovery` (m/s). The timers take the forces of the nodes and elements and
    /// the matrix of the step from `clock`.
    async fn prepare_implicit(
        &mut self,
        offsets: &[Option<usize>],
        size: usize,
        dt: f64,
        sparse: bool,
        recovery: f64,
        clock: &mut Clock,
    ) -> Result<ImplicitSystem, Error> {
        let rows = self.rows();
        let stride = size + rows.len();
        let start = clock.now().await.ok_or(Error::NumericalFailure)?;
        let mut f = self.forces(offsets, size)?;
        let end = clock.now().await.ok_or(Error::NumericalFailure)?;
        self.calls.add_time(0, end - start);
        let evaluations = self.body_load_evaluations()?;
        self.add_load_forces(offsets, &evaluations, &mut f);
        let faces = self.face_pressure_terms()?;
        self.add_face_pressures(offsets, &faces, [0.; 3], Some(&mut f), None);
        let contact = match &self.contact {
            Some(c) => Some(c.evaluate(&self.nodes, dt)?),
            None => None,
        };
        for (id, load) in contact.iter().flat_map(|c| &c.loads) {
            if let Some(o) = offsets[*id] {
                let len = if self.nodes[*id].rotates { 6 } else { 3 };
                for (j, l) in load[..len].iter().enumerate() {
                    f[o + j] += l;
                }
            }
        }
        let mut mass = self.system(offsets, size, &[], sparse)?;
        self.assemble(offsets, [0., 0., 1.], &mut mass)?;
        let mut v0 = vec![0.; size];
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                v0[*o..*o + node.v.len()].copy_from_slice(&node.v);
            }
        }
        let mut rhs: Vec<f64> = mass
            .product(&v0)
            .into_iter()
            .zip(&f)
            .map(|(m, f)| m + dt * f)
            .collect();
        drop(mass);
        if !self.compiled_quirks {
            let mut damping = self.system(offsets, size, &[], sparse)?;
            self.assemble(offsets, [0., dt, 0.], &mut damping)?;
            self.add_load_jacobians(offsets, &evaluations, [0., dt, 0.], &mut damping);
            for (r, d) in rhs.iter_mut().zip(damping.product(&v0)) {
                *r += d;
            }
        }
        rhs.resize(stride, 0.);
        let mut h = self.system(offsets, size, &rows, sparse)?;
        let start = clock.now().await.ok_or(Error::NumericalFailure)?;
        self.assemble(offsets, [dt * dt, dt, 1.], &mut h)?;
        let end = clock.now().await.ok_or(Error::NumericalFailure)?;
        self.calls.add_time(1, end - start);
        self.add_load_jacobians(offsets, &evaluations, [dt * dt, dt, 1.], &mut h);
        self.add_face_pressures(offsets, &faces, [dt * dt, dt, 1.], None, Some(&mut h));
        Self::add_rows(&rows, offsets, size, &mut h, &mut rhs, |c| {
            (c / dt).clamp(-recovery, recovery)
        });
        self.calls.count_matrices();
        Ok(ImplicitSystem {
            h,
            rhs,
            pending: Pending {
                rows,
                evaluations,
                contact,
            },
        })
    }

    /// Take the solution `v` of the system of [`Self::prepare_implicit`]: the velocities at the end of the step, then
    /// the multipliers of the rows of the mesh times `-dt`. An error leaves the nodes and the time unchanged.
    fn commit_implicit(
        &mut self,
        offsets: &[Option<usize>],
        size: usize,
        dt: f64,
        pending: Pending,
        v: &[f64],
    ) -> Result<(), Error> {
        if v.len() != size + pending.rows.len() || !v.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        for (node, offset) in self.nodes.iter_mut().zip(offsets) {
            if let Some(o) = offset {
                let len = node.v.len();
                let next = &v[*o..*o + len];
                node.a = next
                    .iter()
                    .zip(&node.v)
                    .map(|(new, old)| (new - old) * (1. / dt))
                    .collect();
                node.v.copy_from_slice(next);
                let step: Vec<f64> = node.v.iter().map(|a| dt * a).collect();
                node.increment(&step);
            }
        }
        self.store_reactions(&pending.rows, &v[size..], dt);
        if let (Some(c), Some(e)) = (self.contact.as_mut(), pending.contact) {
            c.commit(e);
        }
        self.commit_load_outputs(pending.evaluations);
        for link in &mut self.links {
            if let Link::SpeedMotor { speed, travel, .. } = link {
                *travel += dt * *speed;
            }
        }
        self.time += dt;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_entry_outside_the_sparse_pattern_refuses_the_solve() {
        let system = || System::Sparse {
            offsets: vec![0, 1, 2],
            columns: vec![0, 1],
            values: vec![0.; 2],
            missed: false,
        };
        let mut inside = system();
        inside.add(0, 0, 2.);
        inside.add(1, 1, 4.);
        assert_eq!(inside.solve(vec![2., 2.]).unwrap(), [1., 0.5]);
        let mut outside = system();
        outside.add(0, 0, 2.);
        outside.add(1, 1, 4.);
        outside.add(0, 1, 1.);
        assert_eq!(outside.solve(vec![2., 2.]), Err(Error::NumericalFailure));
    }

    /// An element whose force evaluation counts its calls, as a plastic element stores its state, and whose matrix
    /// is singular when `singular` is set, so that a step fails after the forces were evaluated.
    #[derive(Clone)]
    struct Counting {
        evaluations: u32,
        singular: bool,
    }

    impl Element for Counting {
        fn node_count(&self) -> usize {
            1
        }
        fn node_dofs(&self) -> usize {
            3
        }
        fn internal_forces(&mut self, _x: &[f64], _v: &[f64]) -> Result<Vec<f64>, Error> {
            self.evaluations += 1;
            Ok(vec![1.; 3])
        }
        fn krm(&self, k: f64, _r: f64, m: f64) -> Result<Vec<f64>, Error> {
            let d = if self.singular { 0. } else { k + m };
            Ok((0..9).map(|i| if i % 4 == 0 { d } else { 0. }).collect())
        }
        fn gravity_forces(&self, _g: [f64; 3]) -> Result<Vec<f64>, Error> {
            Ok(vec![0.; 3])
        }
    }

    /// A three-node element without stiffness whose pressure load numbers its rows: pressure times 1 to 9.
    #[derive(Clone)]
    struct Rows;

    impl Element for Rows {
        fn node_count(&self) -> usize {
            3
        }
        fn node_dofs(&self) -> usize {
            3
        }
        fn internal_forces(&mut self, _x: &[f64], _v: &[f64]) -> Result<Vec<f64>, Error> {
            Ok(vec![0.; 9])
        }
        fn krm(&self, _k: f64, _r: f64, m: f64) -> Result<Vec<f64>, Error> {
            Ok((0..81).map(|i| if i % 10 == 0 { m } else { 0. }).collect())
        }
        fn gravity_forces(&self, _g: [f64; 3]) -> Result<Vec<f64>, Error> {
            Ok(vec![0.; 9])
        }
        fn pressure_forces(
            &self,
            _x: &[f64],
            pressure: f64,
            _points: usize,
        ) -> Result<Vec<f64>, Error> {
            Ok((1..=9).map(|i| pressure * f64::from(i)).collect())
        }
    }

    #[test]
    fn pressure_rows_reach_their_nodes_and_shift_behind_fixed_nodes_as_compiled() {
        for compiled_quirks in [false, true] {
            let mut mesh = Mesh::new(3, [0.; 3]).unwrap();
            for fixed in [true, false, false] {
                mesh.add_node(&[0.; 3], &[0.; 3], fixed).unwrap();
            }
            mesh.add_element(&[0, 1, 2], Rows).unwrap();
            assert_eq!(mesh.add_pressure(0, 2., 1, compiled_quirks), Ok(0));
            let (offsets, size) = mesh.offsets();
            let f = mesh.forces(&offsets, size).unwrap();
            // Nodes 1 and 2 own rows 4-9; behind the fixed node 0 the compiled scatter hands them rows 1-6.
            let expected: Vec<f64> = if compiled_quirks { 1..=6 } else { 4..=9 }
                .map(|i| 2. * f64::from(i))
                .collect();
            assert_eq!(f, expected);
            // One step from rest with unit masses: the velocity is dt times that load.
            mesh.step_chrono_implicit(0.5).unwrap();
            assert_eq!(
                mesh.node(2).unwrap().1,
                &[expected[3] / 2., expected[4] / 2., expected[5] / 2.]
            );
        }
    }

    fn counting_mesh(singular: bool) -> Mesh<Counting> {
        let mut mesh = Mesh::new(3, [0.; 3]).unwrap();
        let id = mesh.add_node(&[0.; 3], &[0.; 3], false).unwrap();
        mesh.add_element(
            &[id],
            Counting {
                evaluations: 0,
                singular,
            },
        )
        .unwrap();
        mesh
    }

    #[test]
    fn failed_steps_restore_the_element_state() {
        for implicit in [false, true] {
            let mut mesh = counting_mesh(true);
            let result = if implicit {
                mesh.step_chrono_implicit(0.1)
            } else {
                mesh.solve_static_linear()
            };
            assert_eq!(result, Err(Error::SolveFailed));
            assert_eq!(mesh.elements[0].1.evaluations, 0);
            assert_eq!(mesh.node(0).unwrap().0, &[0.; 3]);
            assert_eq!(mesh.time(), 0.);
            // A step that succeeds keeps the stored state.
            let mut mesh = counting_mesh(false);
            if implicit {
                mesh.step_chrono_implicit(0.1).unwrap();
                assert_eq!(mesh.time(), 0.1);
            } else {
                mesh.solve_static_linear().unwrap();
            }
            assert_eq!(mesh.elements[0].1.evaluations, 1);
            // Static: K dx = F with K = 1, F = 1. Implicit: (M + dt^2 K) v = dt F with M = K = 1, x = dt v.
            let expect = if implicit { 0.1 * (0.1 / 1.01) } else { 1. };
            assert!(mesh
                .node(0)
                .unwrap()
                .0
                .iter()
                .all(|x| (x - expect).abs() < 1e-15));
        }
    }

    /// A free body (mass 2, inertia diag(1, 2, 3)) spinning about an axis off its principal axes: one step with the
    /// gyroscopic torque in the right-hand side, and a body that falls under gravity.
    #[test]
    fn a_free_body_steps_as_chbody() {
        let mut mesh: Mesh<Counting> = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        let b = mesh
            .add_rotation_node(
                [0.; 3],
                [1., 0., 0., 0.],
                [1., 0., 0.],
                [0.3, 0.4, 0.5],
                false,
            )
            .unwrap();
        let inertia = [[1., 0., 0.], [0., 2., 0.], [0., 0., 3.]];
        mesh.set_node_mass(b, 2., inertia).unwrap();
        mesh.set_torque(b, [0.1, 0., 0.]).unwrap();
        let dt = 0.01;
        mesh.step_chrono_implicit(dt).unwrap();
        let (x, v) = mesh.node(b).unwrap();
        let w = Vec3::new(0.3, 0.4, 0.5);
        let gyro = w.cross(Vec3::new(0.3, 0.8, 1.5));
        let expect = [
            1.,
            0.,
            -9.81 * dt,
            0.3 + dt * (0.1 - gyro.x),
            0.4 - dt * gyro.y / 2.,
            0.5 - dt * gyro.z / 3.,
        ];
        for (a, e) in v.iter().zip(expect) {
            assert!((a - e).abs() < 1e-15, "{a} {e}");
        }
        assert!((x[0] - dt).abs() < 1e-15 && (x[2] + 9.81 * dt * dt).abs() < 1e-15);
        // The rotation advanced by exp(dt w / 2) in the body frame.
        let q = advance_rotation(
            Quat::IDENTITY,
            Vec3::new(expect[3], expect[4], expect[5]) * dt,
        );
        assert!((x[3] - q.w).abs() < 1e-15 && (x[6] - q.z).abs() < 1e-15);
    }

    /// The Jacobian of every link row against central differences of its value along each velocity coordinate (the
    /// increment of `NodeIntStateIncrement`), at a state that violates the links: a `MateFix` with offset frames and
    /// a relative rotation of about 0.6 rad, a `NodeFrame` and a `NodeSlopeFrame` with offset frames.
    #[test]
    fn link_jacobians_are_the_derivatives_of_the_rows() {
        let mut mesh: Mesh<Counting> = Mesh::new_mixed([0.; 3]).unwrap();
        let q = |v: Vec3| {
            let q = advance_rotation(Quat::IDENTITY, v);
            [q.w, q.x, q.y, q.z]
        };
        let a = mesh
            .add_rotation_node(
                [0.1, -0.2, 0.3],
                q(Vec3::new(0.3, -0.2, 0.5)),
                [0.; 3],
                [0.; 3],
                false,
            )
            .unwrap();
        let b = mesh
            .add_rotation_node(
                [0.4, 0.1, -0.1],
                q(Vec3::new(-0.1, 0.4, 0.2)),
                [0.; 3],
                [0.; 3],
                false,
            )
            .unwrap();
        let n = mesh
            .add_node(&[0.5, 0.3, 0.2, 0.1, 0.2, 0.9], &[0.; 6], false)
            .unwrap();
        mesh.add_link(Link::MateFix {
            node: a,
            body: b,
            position1: [0.1, 0.2, -0.3],
            rotation1: q(Vec3::new(0.2, 0.1, -0.3)),
            position2: [-0.2, 0.05, 0.1],
            rotation2: q(Vec3::new(-0.3, 0.2, 0.1)),
        })
        .unwrap();
        mesh.add_link(Link::NodeFrame {
            node: n,
            body: b,
            position: [0.1, 0.2, 0.3],
            rotation: q(Vec3::new(0.1, 0.2, 0.3)),
        })
        .unwrap();
        mesh.add_link(Link::NodeSlopeFrame {
            node: n,
            body: a,
            rotation: q(Vec3::new(0.2, -0.1, 0.4)),
        })
        .unwrap();
        let rows = mesh.rows();
        assert_eq!(rows.len(), 11);
        let h = 1e-6;
        for node in 0..mesh.node_count() {
            for j in 0..mesh.nodes[node].v.len() {
                let value = |sign: f64| {
                    let mut m = mesh.clone();
                    let mut d = vec![0.; m.nodes[node].v.len()];
                    d[j] = sign * h;
                    m.nodes[node].increment(&d);
                    m.rows().iter().map(|r| r.value).collect::<Vec<_>>()
                };
                let (plus, minus) = (value(1.), value(-1.));
                for (r, row) in rows.iter().enumerate() {
                    let exact: f64 = row
                        .jacobian
                        .iter()
                        .filter(|e| e.0 == node && e.1 == j)
                        .map(|e| e.2)
                        .sum();
                    let numeric = (plus[r] - minus[r]) / (2. * h);
                    assert!(
                        (exact - numeric).abs() < 1e-8,
                        "row {r} node {node} coordinate {j}: {exact} {numeric}"
                    );
                }
            }
        }
    }

    /// Two free nodes, a triangle and a `NodeFace` link of the first one: the rows against central differences, a step
    /// that keeps the place on the falling triangle, the reaction on the node, and what `add_link` refuses.
    #[test]
    fn a_face_link_keeps_a_node_on_its_triangle() {
        let mut mesh: Mesh<Counting> = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        for (p, fixed) in [
            ([0.3, 0.2, 0.05], false),
            ([0., 0., 0.], true),
            ([1., 0., 0.2], true),
            ([0., 1., -0.1], true),
        ] {
            let n = mesh.add_node(&p, &[0.; 3], fixed).unwrap();
            mesh.set_node_mass(n, 2., [[0.; 3]; 3]).unwrap();
        }
        let link = mesh.node_face_link(0, [1, 2, 3]).unwrap();
        let Link::NodeFace { area, offset, .. } = link else {
            panic!("{link:?}");
        };
        // The normal is (-0.2, 0.1, 1) over its length.
        assert!((offset - (-0.06 + 0.02 + 0.05) / 1.05f64.sqrt()).abs() < 1e-15);
        assert!(mesh.node_face_link(0, [1, 1, 2]).is_err());
        assert!(mesh.node_face_link(0, [1, 2, 9]).is_err());
        for bad in [[1, 2, 9], [0, 2, 3], [1, 1, 3]] {
            let link = Link::NodeFace {
                node: 0,
                face: bad,
                area,
                offset,
            };
            assert!(mesh.add_link(link).is_err());
        }
        assert_eq!(mesh.rows().len(), 0);
        let id = mesh.add_link(link).unwrap();
        assert!(mesh.add_link(link).is_err());
        let rows = mesh.rows();
        assert!(rows.iter().all(|r| r.value.abs() < 1e-16));
        for node in 0..4 {
            for j in 0..3 {
                let value = |step: f64| {
                    let mut m = mesh.clone();
                    m.nodes[node].x[j] += step;
                    m.rows().iter().map(|r| r.value).collect::<Vec<_>>()
                };
                let (plus, minus) = (value(1e-6), value(-1e-6));
                for (r, row) in rows.iter().enumerate() {
                    let of_node = row.jacobian.iter().filter(|e| e.0 == node && e.1 == j);
                    let exact: f64 = of_node.map(|e| e.2).sum();
                    let numeric = (plus[r] - minus[r]) / 2e-6;
                    assert!(
                        (exact - numeric).abs() < 1e-9,
                        "{r} {node} {j}: {exact} {numeric}"
                    );
                }
            }
        }
        mesh.step_chrono_implicit(0.01).unwrap();
        let held = mesh.node(0).unwrap();
        assert!((held.0[2] - 0.05).abs() < 1e-15 && held.1.iter().all(|v| v.abs() < 1e-15));
        let on_node = mesh.reaction_on_node(id).unwrap();
        assert!((on_node[2].abs() - 2. * 9.81).abs() < 1e-12, "{on_node:?}");
    }

    /// A node 10 mm off its link point: the implicit step asks `Cq v1 = -clamp(C / dt)` with the recovery speed
    /// `C / dt` = 10 m/s clamped at `RECOVERY_CLAMP` (0.6 m/s, `ChSystem::max_penetration_recovery_speed`), while the
    /// static solve `Cq dx = -C` removes the whole violation.
    #[test]
    fn link_recovery_is_clamped_in_the_step_and_whole_in_the_static_solve() {
        for implicit in [true, false] {
            let mut mesh: Mesh<Counting> = Mesh::new_mixed([0.; 3]).unwrap();
            let body = mesh
                .add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
                .unwrap();
            let node = mesh.add_node(&[0.01, 0., 0.], &[0.; 3], false).unwrap();
            mesh.set_node_mass(node, 2., [[0.; 3]; 3]).unwrap();
            mesh.add_link(Link::NodeFrame {
                node,
                body,
                position: [0.; 3],
                rotation: [1., 0., 0., 0.],
            })
            .unwrap();
            let (x, v) = if implicit {
                mesh.step_chrono_implicit(1e-3).unwrap();
                let (x, v) = mesh.node(node).unwrap();
                (x.to_vec(), v.to_vec())
            } else {
                mesh.solve_static_linear().unwrap();
                let (x, v) = mesh.node(node).unwrap();
                (x.to_vec(), v.to_vec())
            };
            let (xe, ve) = if implicit {
                (0.01 - RECOVERY_CLAMP * 1e-3, -RECOVERY_CLAMP)
            } else {
                (0., 0.)
            };
            assert!(
                (x[0] - xe).abs() < 1e-15 && (v[0] - ve).abs() < 1e-15,
                "{x:?} {v:?}"
            );
            assert!(x[1..].iter().chain(&v[1..]).all(|a| *a == 0.));
        }
    }

    /// A massive node held by a `NodeFrame` link on a fixed body: the node does not move, and the multiplier balances
    /// gravity in the link frame.
    #[test]
    fn a_frame_link_holds_a_node_and_rejects_bad_input() {
        let mut mesh: Mesh<Counting> = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        let body = mesh
            .add_rotation_node([0.; 3], [0., 1., 0., 0.], [0.; 3], [0.; 3], true)
            .unwrap();
        let node = mesh.add_node(&[0., 0., 1.], &[0.; 3], false).unwrap();
        mesh.set_node_mass(node, 3., [[0.; 3]; 3]).unwrap();
        let link = mesh.node_frame_link(node, body, None).unwrap();
        assert!(mesh
            .add_link(Link::NodeFrame {
                node: body,
                body: node,
                position: [0.; 3],
                rotation: [1., 0., 0., 0.]
            })
            .is_err());
        assert!(mesh
            .add_link(Link::NodeSlopeFrame {
                node,
                body,
                rotation: [1., 0., 0., 0.]
            })
            .is_err());
        assert!(mesh
            .set_node_mass(node, 1., [[1., 0., 0.], [0.; 3], [0.; 3]])
            .is_err());
        assert!(mesh.set_torque(node, [1., 0., 0.]).is_err());
        assert!(mesh
            .add_rotation_node([0.; 3], [1., 0., 0., 0.1], [0.; 3], [0.; 3], false)
            .is_err());
        assert_eq!(mesh.node_count(), 2);
        let id = mesh.add_link(link).unwrap();
        mesh.step_chrono_implicit(0.01).unwrap();
        let (x, v) = mesh.node(node).unwrap();
        assert!(x
            .iter()
            .zip([0., 0., 1.])
            .all(|(a, e)| (a - e).abs() < 1e-15));
        assert!(v.iter().all(|a| a.abs() < 1e-15), "{v:?}");
        // The weight (0, 0, -29.43) in the link frame (the body turned half a turn about X) is (0, 0, 29.43); the
        // reaction on the node opposes it.
        let r = mesh.reactions(id).unwrap();
        assert!(
            r[0].abs() < 1e-12 && r[1].abs() < 1e-12 && (r[2] + 29.43).abs() < 1e-12,
            "{r:?}"
        );
    }
}
