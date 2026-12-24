//! A mesh of Reissner shells with fixed nodes and applied nodal loads: the Reissner view of the mixed mesh of
//! [`crate::fea::step`], which assembles and solves it like Chrono, with `DoStaticLinear` (one step `K dx = F` at the
//! current state) and the linearized implicit Euler step `(M + dt R + dt^2 K) v1 = M v0 + dt F(x0, v0)`,
//! `x1 = x0 + dt v1`. Nodes carry no mass or inertia of their own. A node force is in the global frame and a node
//! torque in the node frame.
use super::{Element, Error, Node};
use crate::fea::step::{self, reissner_node, to_reissner, ReissnerShell};
use crate::math::Vec3;

/// A mesh of four-node shells.
pub struct Mesh {
    inner: step::Mesh,
}

impl Default for Mesh {
    fn default() -> Self {
        Self::new()
    }
}

impl Mesh {
    pub fn new() -> Self {
        Self {
            inner: step::Mesh::new_mixed([0.; 3]).expect("zero gravity is finite"),
        }
    }

    pub fn time(&self) -> f64 {
        self.inner.time()
    }

    pub fn node_count(&self) -> usize {
        self.inner.node_count()
    }

    pub fn element_count(&self) -> usize {
        self.inner.element_count()
    }

    /// The state of a node.
    pub fn node(&self, id: usize) -> Option<Node> {
        self.inner.node(id).map(|(x, v)| reissner_node(x, v))
    }

    /// Add a node; its rotation must be a unit quaternion (within 1e-9).
    pub fn add_node(&mut self, node: Node, fixed: bool) -> Result<usize, Error> {
        let (p, q, v, w) = (
            node.position,
            node.rotation,
            node.velocity,
            node.angular_velocity,
        );
        self.inner
            .add_rotation_node(
                [p.x, p.y, p.z],
                [q.w, q.x, q.y, q.z],
                [v.x, v.y, v.z],
                [w.x, w.y, w.z],
                fixed,
            )
            .map_err(|_| Error::InvalidGeometry)
    }

    /// Add an element on the nodes A, B, C, D. The element must have been set up on the node states it is given.
    pub fn add_element(&mut self, ids: [usize; 4], element: Element) -> Result<usize, Error> {
        let unique = (0..4).all(|i| (0..i).all(|j| ids[i] != ids[j]));
        if !unique {
            return Err(Error::InvalidInput);
        }
        self.inner
            .add_element(
                &ids,
                step::Element::Reissner(Box::new(ReissnerShell::new(element))),
            )
            .map_err(to_reissner)
    }

    /// Applied force (global frame) and torque (node frame) of a node.
    pub fn set_load(&mut self, id: usize, force: Vec3, torque: Vec3) -> Result<(), Error> {
        if !force.is_finite() || !torque.is_finite() || id >= self.node_count() {
            return Err(Error::InvalidInput);
        }
        self.inner
            .set_force(id, [force.x, force.y, force.z])
            .map_err(to_reissner)?;
        self.inner
            .set_torque(id, [torque.x, torque.y, torque.z])
            .map_err(to_reissner)
    }

    pub fn set_velocity(&mut self, id: usize, velocity: Vec3, angular: Vec3) -> Result<(), Error> {
        if !velocity.is_finite() || !angular.is_finite() {
            return Err(Error::InvalidInput);
        }
        let v = [
            velocity.x, velocity.y, velocity.z, angular.x, angular.y, angular.z,
        ];
        self.inner.set_velocity(id, &v).map_err(to_reissner)
    }

    /// Replay the compiled linearized implicit Euler step, which damps a force with a damping Jacobian twice
    /// (`ancf_core::Mesh::set_compiled_quirks`). Off by default: the step adds `dt R v₀`, the documented Newton
    /// iteration.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.inner.set_compiled_quirks(on);
    }

    /// Whether [`Mesh::set_compiled_quirks`] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.inner.compiled_quirks()
    }

    /// One linear static step `K dx = F` at the current state, as `ChSystem::DoStaticLinear`.
    /// Positions advance by `dx`; rotations advance by the node-frame rotation vector. Velocities are unchanged.
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        self.inner.solve_static_linear().map_err(to_reissner)
    }

    /// One step of linearized implicit Euler, with `R` and `K` at the start of the step.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), Error> {
        self.inner.step_chrono_implicit(dt).map_err(to_reissner)
    }
}
