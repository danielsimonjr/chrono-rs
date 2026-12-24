//! A mesh of corotational hexahedra with prescribed nodes, nodal loads and gravity: the hexahedron view of the mixed
//! mesh of [`crate::fea::step`], which assembles and solves it like Chrono's `ChSystemSMC` with `ChSolverSparseLU`:
//! one linear static step (`DoStaticLinear`) and the linearized implicit Euler step
//! (`ChTimestepperEulerImplicitLinearized`). Gravity is applied as `ChMesh` does with automatic gravity, one Gauss
//! point per axis on every element; nodes have no mass of their own, and the lumped element mass supplies all inertia.
//! Units: metres, kilograms, seconds, newtons.

use super::{Element, Error, Kind, Material};
use crate::fea::step::{self, to_hexa, CorotHexa};
use crate::math::Vec3;

#[derive(Clone, Debug)]
pub struct Mesh {
    inner: step::Mesh,
}

fn vec3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

impl Mesh {
    /// An empty mesh with the gravity `gravity` (m/s²).
    pub fn new(gravity: Vec3) -> Result<Self, Error> {
        let inner = step::Mesh::new_mixed([gravity.x, gravity.y, gravity.z]).map_err(to_hexa)?;
        Ok(Self { inner })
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

    pub fn position(&self, id: usize) -> Option<Vec3> {
        self.inner.node(id).map(|(x, _)| vec3(x))
    }

    pub fn velocity(&self, id: usize) -> Option<Vec3> {
        self.inner.node(id).map(|(_, v)| vec3(v))
    }

    pub fn element(&self, id: usize) -> Option<&Element> {
        match self.inner.element(id)? {
            (_, step::Element::Hexa(h)) => Some(h.element()),
            _ => None,
        }
    }

    /// The mixed mesh that steps the hexahedra, for the loads it offers (face pressures, node-to-body loads, links).
    pub fn mixed(&self) -> &step::Mesh {
        &self.inner
    }

    /// The mixed mesh that steps the hexahedra, to add loads, bodies or links.
    pub fn mixed_mut(&mut self) -> &mut step::Mesh {
        &mut self.inner
    }

    /// Replay the compiled linearized implicit Euler step, which damps the Rayleigh damping twice
    /// (`ancf_core::Mesh::set_compiled_quirks`). Off by default: the step adds `dt R v₀`, the documented Newton
    /// iteration.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.inner.set_compiled_quirks(on);
    }

    /// Whether [`Mesh::set_compiled_quirks`] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.inner.compiled_quirks()
    }

    /// Add a node and return its number.
    pub fn add_node(&mut self, position: Vec3, fixed: bool) -> Result<usize, Error> {
        if !position.is_finite() {
            return Err(Error::InvalidGeometry);
        }
        self.inner
            .add_node(&[position.x, position.y, position.z], &[0.; 3], fixed)
            .map_err(|_| Error::InvalidGeometry)
    }

    /// Add an element on the listed nodes. The nodes' current positions are the reference shape. The mesh is
    /// unchanged on error.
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
            .all(|(i, id)| *id < self.node_count() && !nodes[..i].contains(id));
        if nodes.len() != kind.nodes() || !unique {
            return Err(Error::InvalidGeometry);
        }
        let reference: Vec<Vec3> = nodes.iter().filter_map(|&i| self.position(i)).collect();
        let element = Element::new(kind, &reference, material, points)?;
        self.inner
            .add_element(
                nodes,
                step::Element::Hexa(Box::new(CorotHexa::new(element))),
            )
            .map_err(to_hexa)
    }

    /// Add a `ChLoaderPressure` of `pressure` Pa on face `face` (0 to 5) of element `element`, with `points` Gauss
    /// points per direction (1 to 64), as `ancf_core::Mesh::add_face_pressure`: the load follows the face, `stiff`
    /// adds its backward-difference Jacobian to the steps, and `compiled_quirks` gives the compiled load, four times
    /// the pressure times the area, with no Jacobian. Returns the load number; a refusal leaves the mesh unchanged.
    pub fn add_face_pressure(
        &mut self,
        element: usize,
        face: usize,
        pressure: f64,
        points: usize,
        stiff: bool,
        compiled_quirks: bool,
    ) -> Result<usize, Error> {
        if !pressure.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.inner
            .add_face_pressure(element, face, pressure, points, stiff, compiled_quirks)
            .map_err(to_hexa)
    }

    /// External force on a node in newtons.
    pub fn set_load(&mut self, id: usize, force: Vec3) -> Result<(), Error> {
        if !force.is_finite() || id >= self.node_count() {
            return Err(Error::InvalidInput);
        }
        self.inner
            .set_force(id, [force.x, force.y, force.z])
            .map_err(to_hexa)
    }

    pub fn set_velocity(&mut self, id: usize, velocity: Vec3) -> Result<(), Error> {
        if !velocity.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.inner
            .set_velocity(id, &[velocity.x, velocity.y, velocity.z])
            .map_err(to_hexa)
    }

    /// Internal (with Rayleigh damping), gravity and external force on every node (N), fixed nodes included. The
    /// mesh is unchanged.
    pub fn forces(&self) -> Result<Vec<Vec3>, Error> {
        let mut total: Vec<Vec3> = (0..self.node_count())
            .map(|id| self.inner.force(id).map_or(Vec3::ZERO, |f| vec3(&f)))
            .collect();
        let gravity = vec3(&self.inner.gravity());
        for e in 0..self.element_count() {
            if let Some((ids, step::Element::Hexa(h))) = self.inner.element(e) {
                let positions: Vec<Vec3> = ids
                    .iter()
                    .map(|&id| self.position(id).unwrap_or(Vec3::ZERO))
                    .collect();
                let velocities: Vec<Vec3> = ids
                    .iter()
                    .map(|&id| self.velocity(id).unwrap_or(Vec3::ZERO))
                    .collect();
                let internal = h.element().corotated(&positions, &velocities)?.forces;
                let weight = h.element().gravity_forces(gravity, 1)?;
                for ((&id, f), g) in ids.iter().zip(internal).zip(weight) {
                    total[id] += f + g;
                }
            }
        }
        Ok(total)
    }

    /// Lumped mass of every node in kilograms.
    pub fn node_masses(&self) -> Vec<f64> {
        let mut mass = vec![0.; self.node_count()];
        for e in 0..self.element_count() {
            if let Some((ids, step::Element::Hexa(h))) = self.inner.element(e) {
                for &id in ids {
                    mass[id] += h.element().lumped_node_mass();
                }
            }
        }
        mass
    }

    /// One linear static step `K dx = F` at the current shape, as `ChSystem::DoStaticLinear`. `F` holds the
    /// internal, gravity and nodal forces. Fixed nodes keep their positions and velocities are unchanged. A singular
    /// system fails with the mesh unchanged.
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        self.inner.solve_static_linear().map_err(to_hexa)
    }

    /// One step of linearized implicit Euler, `(M + dt R + dt² K) v1 = M v0 + dt F(x0, v0)`, then `x1 = x0 + dt v1`,
    /// with `R` and `K` evaluated at the start of the step. A failure leaves the mesh unchanged.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), Error> {
        self.inner.step_chrono_implicit(dt).map_err(to_hexa)
    }
}
