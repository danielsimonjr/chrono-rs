//! A mesh of Reissner shells with fixed nodes and applied nodal loads, solved
//! with dense linear algebra. The two analyses follow Chrono: `DoStaticLinear`
//! (one step `K dx = F` at the current state) and the linearized implicit
//! Euler step `(M + dt R + dt^2 K) v1 = M v0 + dt F(x0, v0)`, `x1 = x0 + dt v1`.
//! Nodes carry no mass or inertia of their own. A node force is in the global
//! frame and a node torque in the node frame.
use super::{advance_rotation, Element, Error, Matrix24, Node};
use crate::math::Vec3;

/// A mesh of four-node shells.
pub struct Mesh {
    nodes: Vec<Node>,
    fixed: Vec<bool>,
    forces: Vec<Vec3>,
    torques: Vec<Vec3>,
    elements: Vec<([usize; 4], Element)>,
    time: f64,
}

impl Default for Mesh {
    fn default() -> Self {
        Self::new()
    }
}

impl Mesh {
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            fixed: Vec::new(),
            forces: Vec::new(),
            torques: Vec::new(),
            elements: Vec::new(),
            time: 0.,
        }
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn element_count(&self) -> usize {
        self.elements.len()
    }

    pub fn node(&self, id: usize) -> Option<&Node> {
        self.nodes.get(id)
    }

    pub fn add_node(&mut self, node: Node, fixed: bool) -> Result<usize, Error> {
        if !node.position.is_finite()
            || !node.rotation.is_finite()
            || !node.velocity.is_finite()
            || !node.angular_velocity.is_finite()
        {
            return Err(Error::InvalidGeometry);
        }
        self.nodes.push(node);
        self.fixed.push(fixed);
        self.forces.push(Vec3::ZERO);
        self.torques.push(Vec3::ZERO);
        Ok(self.nodes.len() - 1)
    }

    /// Add an element on the nodes A, B, C, D. The element must have been set up on the node states it is given.
    pub fn add_element(&mut self, ids: [usize; 4], element: Element) -> Result<usize, Error> {
        let unique = (0..4).all(|i| (0..i).all(|j| ids[i] != ids[j]));
        if !unique || ids.iter().any(|&i| i >= self.nodes.len()) {
            return Err(Error::InvalidInput);
        }
        self.elements.push((ids, element));
        Ok(self.elements.len() - 1)
    }

    /// Applied force (global frame) and torque (node frame) of a node.
    pub fn set_load(&mut self, id: usize, force: Vec3, torque: Vec3) -> Result<(), Error> {
        if !force.is_finite() || !torque.is_finite() || id >= self.nodes.len() {
            return Err(Error::InvalidInput);
        }
        self.forces[id] = force;
        self.torques[id] = torque;
        Ok(())
    }

    pub fn set_velocity(&mut self, id: usize, velocity: Vec3, angular: Vec3) -> Result<(), Error> {
        if !velocity.is_finite() || !angular.is_finite() || id >= self.nodes.len() {
            return Err(Error::InvalidInput);
        }
        self.nodes[id].velocity = velocity;
        self.nodes[id].angular_velocity = angular;
        Ok(())
    }

    fn gather(&self, ids: &[usize; 4]) -> [Node; 4] {
        std::array::from_fn(|i| self.nodes[ids[i]])
    }

    /// Internal, damping and applied generalised forces of every node (six per node).
    pub fn forces(&mut self) -> Result<Vec<f64>, Error> {
        let mut total = vec![0.; 6 * self.nodes.len()];
        for (id, (f, t)) in self.forces.iter().zip(&self.torques).enumerate() {
            total[6 * id..6 * id + 3].copy_from_slice(&[f.x, f.y, f.z]);
            total[6 * id + 3..6 * id + 6].copy_from_slice(&[t.x, t.y, t.z]);
        }
        for e in 0..self.elements.len() {
            let ids = self.elements[e].0;
            let nodes = self.gather(&ids);
            let fi = self.elements[e].1.internal_forces(&nodes)?;
            for (k, &id) in ids.iter().enumerate() {
                for c in 0..6 {
                    total[6 * id + c] += fi[6 * k + c];
                }
            }
        }
        Ok(total)
    }

    // Free-degree-of-freedom number of each node, or None for a fixed node.
    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        let mut next = 0;
        let offsets = self
            .fixed
            .iter()
            .map(|&locked| {
                (!locked).then(|| {
                    next += 6;
                    next - 6
                })
            })
            .collect();
        (offsets, next)
    }

    // Dense K, R and M of the free degrees of freedom, for the state of the last `forces` call.
    fn assemble(
        &mut self,
        offsets: &[Option<usize>],
        size: usize,
        factors: [f64; 3],
    ) -> Result<Vec<f64>, Error> {
        let mut h = vec![0.; size * size];
        for e in 0..self.elements.len() {
            let ids = self.elements[e].0;
            let nodes = self.gather(&ids);
            let m: Matrix24 = self.elements[e]
                .1
                .krm(&nodes, factors[0], factors[1], factors[2])?;
            for row in 0..24 {
                let Some(r) = offsets[ids[row / 6]] else {
                    continue;
                };
                for col in 0..24 {
                    let Some(c) = offsets[ids[col / 6]] else {
                        continue;
                    };
                    h[(r + row % 6) * size + c + col % 6] += m[row][col];
                }
            }
        }
        Ok(h)
    }

    fn free_vector(offsets: &[Option<usize>], size: usize, values: &[f64]) -> Vec<f64> {
        let mut out = vec![0.; size];
        for (id, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                out[*o..*o + 6].copy_from_slice(&values[6 * id..6 * id + 6]);
            }
        }
        out
    }

    /// One linear static step `K dx = F` at the current state, as `ChSystem::DoStaticLinear`.
    /// Positions advance by `dx`; rotations advance by the node-frame rotation vector. Velocities are unchanged.
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::InvalidInput);
        }
        let forces = self.forces()?;
        let rhs = Self::free_vector(&offsets, size, &forces);
        let k = self.assemble(&offsets, size, [1., 0., 0.])?;
        let dx = solve_dense(k, rhs, size)?;
        for (node, offset) in self.nodes.iter_mut().zip(&offsets) {
            if let Some(o) = offset {
                node.position += Vec3::new(dx[*o], dx[*o + 1], dx[*o + 2]);
                node.rotation =
                    advance_rotation(node.rotation, Vec3::new(dx[*o + 3], dx[*o + 4], dx[*o + 5]));
            }
        }
        Ok(())
    }

    /// One step of linearized implicit Euler, with `R` and `K` at the start of the step.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::InvalidInput);
        }
        let forces = self.forces()?;
        let mass = self.assemble(&offsets, size, [0., 0., 1.])?;
        let mut velocity = vec![0.; 6 * self.nodes.len()];
        for (id, n) in self.nodes.iter().enumerate() {
            velocity[6 * id..6 * id + 6].copy_from_slice(&[
                n.velocity.x,
                n.velocity.y,
                n.velocity.z,
                n.angular_velocity.x,
                n.angular_velocity.y,
                n.angular_velocity.z,
            ]);
        }
        let v0 = Self::free_vector(&offsets, size, &velocity);
        let f = Self::free_vector(&offsets, size, &forces);
        let mut rhs = vec![0.; size];
        for i in 0..size {
            let mv: f64 = (0..size).map(|j| mass[i * size + j] * v0[j]).sum();
            rhs[i] = mv + dt * f[i];
        }
        let h = self.assemble(&offsets, size, [dt * dt, dt, 1.])?;
        let v = solve_dense(h, rhs, size)?;
        for (node, offset) in self.nodes.iter_mut().zip(&offsets) {
            if let Some(o) = offset {
                node.velocity = Vec3::new(v[*o], v[*o + 1], v[*o + 2]);
                node.angular_velocity = Vec3::new(v[*o + 3], v[*o + 4], v[*o + 5]);
                node.position += node.velocity * dt;
                node.rotation = advance_rotation(node.rotation, node.angular_velocity * dt);
            }
        }
        self.time += dt;
        Ok(())
    }
}

/// Gaussian elimination with partial pivoting on a row-major `n x n` matrix.
fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>, n: usize) -> Result<Vec<f64>, Error> {
    for col in 0..n {
        let mut pivot = col;
        for row in col + 1..n {
            if a[row * n + col].abs() > a[pivot * n + col].abs() {
                pivot = row;
            }
        }
        let p = a[pivot * n + col];
        if p == 0. || !p.is_finite() {
            return Err(Error::SolveFailed);
        }
        if pivot != col {
            for k in 0..n {
                a.swap(col * n + k, pivot * n + k);
            }
            b.swap(col, pivot);
        }
        for row in col + 1..n {
            let factor = a[row * n + col] / p;
            if factor != 0. {
                for k in col..n {
                    a[row * n + k] -= factor * a[col * n + k];
                }
                b[row] -= factor * b[col];
            }
        }
    }
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= a[row * n + k] * b[k];
        }
        b[row] = s / a[row * n + row];
    }
    if b.iter().all(|v| v.is_finite()) {
        Ok(b)
    } else {
        Err(Error::SolveFailed)
    }
}
