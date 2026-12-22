//! A mesh of corotational hexahedra with prescribed nodes, nodal loads and
//! gravity. It assembles the element matrices into sparse form and offers the
//! two solves of Chrono's `ChSystemSMC`: one linear static step
//! (`DoStaticLinear`) and a linearized implicit Euler step
//! (`ChTimestepperEulerImplicitLinearized`). Both reuse `linear::CsrMatrix`.

use super::{Element, Error, Kind, Material};
use crate::{linear::CsrMatrix, math::Vec3};

#[derive(Clone, Debug)]
pub struct Mesh {
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
    fixed: Vec<bool>,
    loads: Vec<Vec3>,
    elements: Vec<(Vec<usize>, Element)>,
    gravity: Vec3,
    time: f64,
}

impl Mesh {
    /// An empty mesh. `gravity` is in m/s², applied as `ChMesh` does with
    /// automatic gravity: one Gauss point per axis on every element. Nodes
    /// have no mass of their own; element lumped mass supplies all inertia.
    pub fn new(gravity: Vec3) -> Result<Self, Error> {
        if !gravity.is_finite() {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            positions: Vec::new(),
            velocities: Vec::new(),
            fixed: Vec::new(),
            loads: Vec::new(),
            elements: Vec::new(),
            gravity,
            time: 0.,
        })
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn node_count(&self) -> usize {
        self.positions.len()
    }

    pub fn element_count(&self) -> usize {
        self.elements.len()
    }

    pub fn position(&self, id: usize) -> Option<Vec3> {
        self.positions.get(id).copied()
    }

    pub fn velocity(&self, id: usize) -> Option<Vec3> {
        self.velocities.get(id).copied()
    }

    pub fn element(&self, id: usize) -> Option<&Element> {
        self.elements.get(id).map(|(_, e)| e)
    }

    /// Add a node and return its number.
    pub fn add_node(&mut self, position: Vec3, fixed: bool) -> Result<usize, Error> {
        if !position.is_finite() {
            return Err(Error::InvalidGeometry);
        }
        self.positions.push(position);
        self.velocities.push(Vec3::ZERO);
        self.fixed.push(fixed);
        self.loads.push(Vec3::ZERO);
        Ok(self.positions.len() - 1)
    }

    /// Add an element on the listed nodes. The nodes' current positions are
    /// the reference shape. The mesh is unchanged on error.
    pub fn add_element(
        &mut self,
        kind: Kind,
        nodes: &[usize],
        material: Material,
        points: Option<usize>,
    ) -> Result<usize, Error> {
        let unique = nodes
            .iter()
            .enumerate()
            .all(|(i, id)| *id < self.positions.len() && !nodes[..i].contains(id));
        if nodes.len() != kind.nodes() || !unique {
            return Err(Error::InvalidGeometry);
        }
        let reference: Vec<Vec3> = nodes.iter().map(|&i| self.positions[i]).collect();
        let element = Element::new(kind, &reference, material, points)?;
        self.elements.push((nodes.to_vec(), element));
        Ok(self.elements.len() - 1)
    }

    /// External force on a node in newtons.
    pub fn set_load(&mut self, id: usize, force: Vec3) -> Result<(), Error> {
        if !force.is_finite() {
            return Err(Error::InvalidInput);
        }
        *self.loads.get_mut(id).ok_or(Error::InvalidInput)? = force;
        Ok(())
    }

    pub fn set_velocity(&mut self, id: usize, velocity: Vec3) -> Result<(), Error> {
        if !velocity.is_finite() {
            return Err(Error::InvalidInput);
        }
        *self.velocities.get_mut(id).ok_or(Error::InvalidInput)? = velocity;
        Ok(())
    }

    fn gather(&self, ids: &[usize], values: &[Vec3]) -> Vec<Vec3> {
        ids.iter().map(|&i| values[i]).collect()
    }

    /// Internal (with Rayleigh damping), gravity and external force on every node.
    pub fn forces(&self) -> Result<Vec<Vec3>, Error> {
        let mut total = self.loads.clone();
        for (ids, element) in &self.elements {
            let positions = self.gather(ids, &self.positions);
            let velocities = self.gather(ids, &self.velocities);
            let internal = element.corotated(&positions, &velocities)?.forces;
            let weight = element.gravity_forces(self.gravity, 1)?;
            for ((&id, f), g) in ids.iter().zip(internal).zip(weight) {
                total[id] += f + g;
            }
        }
        Ok(total)
    }

    /// Lumped mass of every node in kilograms.
    pub fn node_masses(&self) -> Vec<f64> {
        let mut mass = vec![0.; self.positions.len()];
        for (ids, element) in &self.elements {
            for &id in ids {
                mass[id] += element.lumped_node_mass();
            }
        }
        mass
    }

    // Free-degree-of-freedom number of each node, or None for a fixed node.
    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        let mut next = 0;
        let offsets = self
            .fixed
            .iter()
            .map(|&locked| {
                (!locked).then(|| {
                    next += 3;
                    next - 3
                })
            })
            .collect();
        (offsets, next)
    }

    fn assemble(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        factors: [f64; 3],
    ) -> Result<CsrMatrix, Error> {
        let mut entries = Vec::new();
        for (ids, element) in &self.elements {
            let positions = self.gather(ids, &self.positions);
            let h = element.krm(&positions, factors[0], factors[1], factors[2])?;
            let n = 3 * ids.len();
            for row in 0..n {
                let Some(r) = offsets[ids[row / 3]] else {
                    continue;
                };
                for col in 0..n {
                    let Some(c) = offsets[ids[col / 3]] else {
                        continue;
                    };
                    entries.push((r + row % 3, c + col % 3, h[row * n + col]));
                }
            }
        }
        CsrMatrix::from_triplets(size, entries).map_err(|_| Error::NumericalFailure)
    }

    fn free_vector(
        offsets: &[Option<usize>],
        size: usize,
        values: impl Fn(usize) -> Vec3,
    ) -> Vec<f64> {
        let mut out = vec![0.; size];
        for (id, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                let v = values(id);
                out[*o..*o + 3].copy_from_slice(&[v.x, v.y, v.z]);
            }
        }
        out
    }

    /// One linear static step `K dx = F` at the current shape, as
    /// `ChSystem::DoStaticLinear`. `F` holds the internal, gravity and nodal
    /// forces. Fixed nodes keep their positions and velocities are unchanged.
    pub fn solve_static_linear(
        &mut self,
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<(), Error> {
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::InvalidInput);
        }
        let forces = self.forces()?;
        let rhs = Self::free_vector(&offsets, size, |id| forces[id]);
        let k = self.assemble(&offsets, size, [1., 0., 0.])?;
        let dx = k
            .solve(&rhs, tolerance, max_iterations)
            .map_err(|_| Error::SolveFailed)?;
        for (position, offset) in self.positions.iter_mut().zip(&offsets) {
            if let Some(o) = offset {
                *position += Vec3::new(dx[*o], dx[*o + 1], dx[*o + 2]);
            }
        }
        Ok(())
    }

    /// One step of linearized implicit Euler,
    /// `(M + dt R + dt² K) v1 = M v0 + dt F(x0, v0)`, then `x1 = x0 + dt v1`.
    /// `R` and `K` are evaluated at the start of the step.
    pub fn step_chrono_implicit(
        &mut self,
        dt: f64,
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        if size == 0 {
            return Err(Error::InvalidInput);
        }
        let forces = self.forces()?;
        let mass = self.node_masses();
        let rhs = Self::free_vector(&offsets, size, |id| {
            self.velocities[id] * mass[id] + forces[id] * dt
        });
        let h = self.assemble(&offsets, size, [dt * dt, dt, 1.])?;
        let v = h
            .solve(&rhs, tolerance, max_iterations)
            .map_err(|_| Error::SolveFailed)?;
        for (id, offset) in offsets.iter().enumerate() {
            if let Some(o) = offset {
                self.velocities[id] = Vec3::new(v[*o], v[*o + 1], v[*o + 2]);
                self.positions[id] += self.velocities[id] * dt;
            }
        }
        self.time += dt;
        Ok(())
    }
}
