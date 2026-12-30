//! A mesh as a part of the step of a `ChSystem`: `ChMesh` loads its matrices, residuals and constraints into the one
//! system descriptor that also holds the bodies, the shafts and their links. The mesh hands its part of that system
//! to the step of the world and takes its part of the solution. The part is the system of
//! [`Mesh::step_chrono_implicit`], so a mesh alone and a mesh in a world share one implementation.
use super::{matrix, unit_quaternion, Element, Error, Link, Mesh, MeshNode, Pending};
use crate::timer::{run_now, Clock};
use crate::{
    basis::Basis3,
    linear::CsrMatrix,
    math::{Quat, Vec3},
};

/// The pose of a rigid body at the start of a step: the position of its centre of mass (m) and the rotation of the
/// frame that its angular velocity uses.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BodyPose {
    pub position: Vec3,
    pub rotation: Quat,
}

impl BodyPose {
    fn node(&self) -> MeshNode {
        let (p, q) = (self.position, self.rotation);
        MeshNode {
            x: vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z],
            v: vec![0.; 6],
            a: Vec::new(),
            rotates: true,
            fixed: false,
            force: [0.; 3],
            torque: [0.; 3],
            mass: 0.,
            inertia: [[0.; 3]; 3],
            accumulators: Vec::new(),
        }
    }
}

/// The part of one mesh in the linear system of a step: the velocities of its free coordinates, then the multipliers
/// of its own links times `-dt`.
pub(crate) struct JoinedStep {
    offsets: Vec<Option<usize>>,
    size: usize,
    dt: f64,
    pending: Option<Pending>,
    pub rhs: Vec<f64>,
}

impl JoinedStep {
    /// Position of the velocity coordinate `j` of `node` among the unknowns of the part, `None` for a fixed node.
    pub(crate) fn unknown(&self, node: usize, j: usize) -> Option<usize> {
        self.offsets[node].map(|o| o + j)
    }
}

/// A row of a link between a node and a body of the world: the constraint value and its Jacobian, on the velocity
/// coordinates of the node and on the world velocity and local angular velocity of the body.
pub(crate) struct JoinedRow {
    pub value: f64,
    pub node: Vec<(usize, f64)>,
    pub body: Vec<(usize, f64)>,
}

impl<E: Element> Mesh<E> {
    /// `ChMesh::SetChTime`.
    pub(crate) fn set_time(&mut self, time: f64) {
        self.time = time;
    }

    /// The gravity (m/s²) that acts on the elements and the node masses; zero is `SetAutomaticGravity(false)`. A mesh of a
    /// system takes the gravity of the system at each step.
    pub fn set_gravity(&mut self, gravity: [f64; 3]) -> Result<(), Error> {
        if !gravity.iter().all(|g| g.is_finite()) {
            return Err(Error::InvalidInput);
        }
        self.gravity = gravity;
        Ok(())
    }

    /// The part of this mesh and its matrix in the step `dt` of a world with the recovery speed `recovery` (m/s) of the links.
    /// `SolveFailed` is a matrix above [`MAX_MATRIX_ENTRIES`](super::MAX_MATRIX_ENTRIES).
    pub(crate) fn begin_joined(
        &mut self,
        dt: f64,
        recovery: f64,
    ) -> Result<(JoinedStep, CsrMatrix), Error> {
        let (offsets, size) = self.offsets();
        let mut clock = Clock::native(self.clock);
        let step = self.prepare_implicit(&offsets, size, dt, true, recovery, &mut clock);
        let step = run_now(async { Some(step.await) }).unwrap_or(Err(Error::NumericalFailure))?;
        let matrix = step.h.into_csr().map_err(|_| Error::NumericalFailure)?;
        let part = JoinedStep {
            offsets,
            size,
            dt,
            pending: Some(step.pending),
            rhs: step.rhs,
        };
        Ok((part, matrix))
    }

    /// Position correction for external cable attachments. There is no
    /// time advance or force evaluation in this mass-only solve.
    pub(crate) fn joined_mass(&self) -> Result<(JoinedStep, CsrMatrix), Error> {
        if !self.rows().is_empty() {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        let part = JoinedStep {
            offsets,
            size,
            dt: 0.,
            pending: None,
            rhs: vec![0.; size],
        };
        Ok((part, self.joined_tangent([0., 0., 1.])?))
    }

    /// Evaluate the element forces before asking for a matrix. An ANCF
    /// cable stores the trial coordinates and rates in internal_forces,
    /// and even its mass-only KRM query requires that state. Use the same
    /// trial mesh for the later stiffness and damping terms.
    pub(crate) fn floating_trial(&mut self) -> Result<(JoinedStep, CsrMatrix), Error> {
        let (offsets, size) = self.offsets();
        let forces = self.forces(&offsets, size)?;
        let (mut part, mass) = self.joined_mass()?;
        part.rhs = forces;
        Ok((part, mass))
    }

    /// Dry cables have no internal constraints or mesh surface loads.
    /// Use the same element assembly for the mass and each Newton tangent.
    pub(crate) fn joined_tangent(&self, factors: [f64; 3]) -> Result<CsrMatrix, Error> {
        let (offsets, size) = self.offsets();
        let mut matrix = self.system(&offsets, size, &[], true)?;
        self.assemble(&offsets, factors, &mut matrix)?;
        matrix.into_csr()
    }

    /// Move the mesh to the end of the step with its part `v` of the solution.
    pub(crate) fn finish_joined(&mut self, step: JoinedStep, v: &[f64]) -> Result<(), Error> {
        self.commit_implicit(
            &step.offsets,
            step.size,
            step.dt,
            step.pending.ok_or(Error::InvalidInput)?,
            v,
        )
    }

    /// The rows of `link` between its node and a body of the world at `pose`.
    pub(crate) fn joined_rows(&self, link: Link, pose: &BodyPose) -> Vec<JoinedRow> {
        let mut rows = Vec::new();
        let node = &self.nodes[link.ends().0];
        Self::rows_between(0, &link.between(0, 1), node, &pose.node(), &mut rows);
        rows.into_iter()
            .map(|row| {
                let part = |end: usize| {
                    let own = row.jacobian.iter().filter(|e| e.0 == end);
                    own.map(|&(_, j, x)| (j, x)).collect()
                };
                JoinedRow {
                    value: row.value,
                    node: part(0),
                    body: part(1),
                }
            })
            .collect()
    }

    /// A ChLinkNodeNode endpoint is an additive XYZ node, possibly with
    /// extra slope coordinates. A rotation node has a different type.
    pub(crate) fn joined_point(&self, node: usize) -> Option<Vec3> {
        self.nodes
            .get(node)
            .filter(|n| !n.rotates)
            .map(MeshNode::position)
    }

    /// Whether `link` fits its node: the kind of node of [`Mesh::add_link`], finite positions and unit quaternions.
    pub(crate) fn joined_link_valid(&self, link: &Link) -> bool {
        let Some(n) = self.nodes.get(link.ends().0) else {
            return false;
        };
        let finite = |p: &[f64; 3]| p.iter().all(|a| a.is_finite());
        match link {
            Link::NodeFace { .. } => false,
            Link::NodeFrame {
                position, rotation, ..
            } => !n.rotates && finite(position) && unit_quaternion(*rotation).is_some(),
            Link::NodeSlopeFrame { rotation, .. } => {
                !n.rotates && n.x.len() >= 6 && unit_quaternion(*rotation).is_some()
            }
            // The system steps no motor of its own on a node.
            Link::SpeedMotor { .. } => false,
            Link::MateFix {
                position1,
                rotation1,
                position2,
                rotation2,
                ..
            } => {
                n.rotates
                    && finite(position1)
                    && finite(position2)
                    && unit_quaternion(*rotation1).is_some()
                    && unit_quaternion(*rotation2).is_some()
            }
        }
    }

    /// `ChLinkNodeFrame::Initialize(node, body, pos)` with a body of the world: the point `point` (world, the node
    /// position when `None`) in the frame of the body, with the axes `axes` (world).
    pub(crate) fn joined_node_frame(
        &self,
        (node, body): (usize, usize),
        pose: &BodyPose,
        axes: Quat,
        point: Option<Vec3>,
    ) -> Option<Link> {
        let n = self.nodes.get(node).filter(|n| !n.rotates)?;
        let p = point.unwrap_or(n.position());
        let local = super::mul_t(&matrix(pose.rotation), p - pose.position);
        local.is_finite().then_some(Link::NodeFrame {
            node,
            body,
            position: [local.x, local.y, local.z],
            rotation: components(pose.rotation.conjugate() * axes),
        })
    }

    /// `ChLinkNodeSlopeFrame::Initialize(node, body, dir)` with a body of the world: `SetFromAxisX` of the direction
    /// (world, the first slope of the node when `None`) in the axes `axes` of the body.
    pub(crate) fn joined_node_slope(
        &self,
        (node, body): (usize, usize),
        pose: &BodyPose,
        axes: Quat,
        direction: Option<Vec3>,
    ) -> Option<Link> {
        let n = self.nodes.get(node)?;
        if n.rotates || n.x.len() < 6 {
            return None;
        }
        let d = direction.unwrap_or(Vec3::new(n.x[3], n.x[4], n.x[5]));
        let frame = Basis3::from_axis_x(super::mul_t(&matrix(axes), d), None)?.quaternion();
        Some(Link::NodeSlopeFrame {
            node,
            body,
            rotation: components(pose.rotation.conjugate() * axes * frame),
        })
    }

    /// `ChLinkMateFix::Initialize(node, body)` with a body of the world: both frames are the frame of the node.
    pub(crate) fn joined_mate_fix(
        &self,
        (node, body): (usize, usize),
        pose: &BodyPose,
    ) -> Option<Link> {
        let n = self.nodes.get(node).filter(|n| n.rotates)?;
        let local = super::mul_t(&matrix(pose.rotation), n.position() - pose.position);
        Some(Link::MateFix {
            node,
            body,
            position1: [0.; 3],
            rotation1: [1., 0., 0., 0.],
            position2: [local.x, local.y, local.z],
            rotation2: components(pose.rotation.conjugate() * n.rotation()),
        })
    }
}

fn components(q: Quat) -> [f64; 4] {
    let q = q.normalized();
    [q.w, q.x, q.y, q.z]
}
