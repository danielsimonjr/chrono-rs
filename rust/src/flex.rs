//! Two-way coupling between a triangular shell and an SPH fluid.
//! Follows the 2D mesh marker interpolation and force transfer in
//! `src/chrono_fsi/sph/physics/SphBceManager.cu` for midsurface markers.
//! The same barycentric weights interpolate motion and distribute forces,
//! preserving the resultant and its moment about any point on the mesh.

use crate::{
    fluid::{self, Fluid, Integrator, Marker},
    math::Vec3,
    shell::{self, Mesh},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidAttachment,
    ClockMismatch,
    Fluid(fluid::Error),
    Shell(shell::Error),
}

#[derive(Clone, Debug)]
struct Attachment {
    face: usize,
    nodes: [usize; 3],
    weights: [f64; 3],
    acceleration: Vec3,
    force: Vec3,
}

#[derive(Clone, Debug, Default)]
pub struct Coupling {
    attachments: Vec<Attachment>,
    markers: Vec<Marker>,
    loads: Vec<Vec3>,
    trial_loads: Vec<Vec3>,
}

impl Coupling {
    /// Attach one boundary marker to a triangle. The weights must be
    /// nonnegative and sum to one in triangle vertex order. Returns the
    /// zero-based marker ID. Attach shared edge points only once. A
    /// coupling holds at most [crate::bce::MAX_MARKERS] markers.
    pub fn attach(
        &mut self,
        mesh: &Mesh,
        triangle: usize,
        weights: [f64; 3],
    ) -> Result<usize, Error> {
        if self.attachments.len() >= crate::bce::MAX_MARKERS {
            return Err(Error::InvalidAttachment);
        }
        let nodes = mesh
            .triangle_nodes(triangle)
            .ok_or(Error::InvalidAttachment)?;
        let sum = weights.iter().sum::<f64>();
        if weights.iter().any(|w| !(0.0..=1.0).contains(w)) || (sum - 1.).abs() > 1e-12 {
            return Err(Error::InvalidAttachment);
        }
        self.loads.resize(mesh.node_count(), Vec3::ZERO);
        let id = self.attachments.len();
        self.attachments.push(Attachment {
            face: triangle,
            nodes,
            weights: weights.map(|w| w / sum),
            acceleration: Vec3::ZERO,
            force: Vec3::ZERO,
        });
        Ok(id)
    }

    /// World-space force in newtons on a marker at the last successful step.
    pub fn force(&self, marker: usize) -> Option<Vec3> {
        self.attachments.get(marker).map(|a| a.force)
    }

    /// Resultant fluid force in newtons on a node, including fixed supports.
    /// Excludes persistent loads, internal forces and gravity.
    pub fn load(&self, node: usize) -> Option<Vec3> {
        self.loads.get(node).copied()
    }

    /// Advance both systems on a common clock using explicit force exchange.
    /// Adami pressure uses the last step's marker acceleration (initially zero).
    /// Reuse the same mesh and fluid between calls. A failed step preserves
    /// both states and the last successful interface forces.
    pub fn step(&mut self, fluid: &mut Fluid, mesh: &mut Mesh, dt: f64) -> Result<(), Error> {
        self.advance(fluid, mesh, dt, false, Integrator::Midpoint)
            .map(|_| ())
    }

    /// Recompute particle densities and pressures using the attached
    /// boundary markers. Neither clock advances.
    pub fn reinitialize_density(
        &mut self,
        fluid: &mut Fluid,
        mesh: &Mesh,
        method: fluid::DensityMethod,
    ) -> Result<usize, Error> {
        self.prepare(fluid, mesh)?;
        fluid
            .reinitialize_density_with_markers(method, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Evaluate particle diagnostics with the current boundary kinematics.
    /// The last accepted interface loads are unchanged.
    pub fn fluid_diagnostics(
        &mut self,
        fluid: &mut Fluid,
        mesh: &Mesh,
        spacing: f64,
        threshold: f64,
    ) -> Result<Vec<fluid::Diagnostic>, Error> {
        self.prepare(fluid, mesh)?;
        fluid
            .diagnostics_with_markers(spacing, threshold, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Estimate the fluid limits with the current moving boundary markers.
    /// This does not advance either system or bound the shell's step.
    pub fn fluid_time_step_limits(
        &mut self,
        fluid: &mut Fluid,
        mesh: &Mesh,
    ) -> Result<fluid::StepLimits, Error> {
        self.prepare(fluid, mesh)?;
        fluid
            .time_step_limits_with_markers(&self.markers)
            .map_err(Error::Fluid)
    }

    /// Advance both systems by the recommended fluid step capped at `max_dt`.
    /// Choose the cap to respect the shell's stability requirements.
    /// Returns the accepted duration, with the same rollback as [Self::step].
    pub fn step_adaptive(
        &mut self,
        fluid: &mut Fluid,
        mesh: &mut Mesh,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, mesh, max_dt, true, Integrator::Midpoint)
    }

    /// Like [Self::step], using the symplectic integrator for the fluid.
    pub fn step_symplectic(
        &mut self,
        fluid: &mut Fluid,
        mesh: &mut Mesh,
        dt: f64,
    ) -> Result<(), Error> {
        self.advance(fluid, mesh, dt, false, Integrator::Symplectic)
            .map(|_| ())
    }

    /// Like [Self::step_adaptive], using the symplectic fluid integrator.
    /// Both systems advance by the returned duration or remain unchanged.
    pub fn step_symplectic_adaptive(
        &mut self,
        fluid: &mut Fluid,
        mesh: &mut Mesh,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, mesh, max_dt, true, Integrator::Symplectic)
    }

    fn prepare(&mut self, fluid: &Fluid, mesh: &Mesh) -> Result<(), Error> {
        if fluid.time() != mesh.time() {
            return Err(Error::ClockMismatch);
        }
        self.markers.clear();
        for a in &self.attachments {
            if mesh.triangle_nodes(a.face) != Some(a.nodes) {
                return Err(Error::InvalidAttachment);
            }
            let mut marker = Marker {
                acceleration: a.acceleration,
                ..Marker::default()
            };
            // Use one common origin for a periodic face. Reducing nodes
            // independently would distort triangles crossing a seam.
            let origin = if fluid.is_periodic() {
                mesh.node(a.nodes[0])
                    .ok_or(Error::InvalidAttachment)?
                    .position
            } else {
                Vec3::ZERO
            };
            for (id, weight) in a.nodes.into_iter().zip(a.weights) {
                let node = mesh.node(id).ok_or(Error::InvalidAttachment)?;
                marker.position += (node.position - origin) * weight;
                marker.velocity += node.velocity * weight;
            }
            marker.position = fluid.marker_position(origin, marker.position);
            self.markers.push(marker);
        }
        Ok(())
    }

    fn advance(
        &mut self,
        fluid: &mut Fluid,
        mesh: &mut Mesh,
        dt: f64,
        adaptive: bool,
        integrator: Integrator,
    ) -> Result<f64, Error> {
        self.prepare(fluid, mesh)?;
        let time = fluid.time();
        self.trial_loads.clear();
        self.trial_loads.resize(mesh.node_count(), Vec3::ZERO);
        let (dt, forces) = if adaptive {
            fluid.step_markers_adaptive_with(dt, &self.markers, integrator)
        } else {
            fluid
                .step_markers_with(dt, &self.markers, integrator)
                .map(|forces| (dt, forces))
        }
        .map_err(Error::Fluid)?;
        for (a, &force) in self.attachments.iter().zip(&forces) {
            for (id, weight) in a.nodes.into_iter().zip(a.weights) {
                self.trial_loads[id] += force * weight;
            }
        }
        if let Err(e) = mesh.step_with_loads(dt, &self.trial_loads) {
            fluid.undo_step(time);
            return Err(Error::Shell(e));
        }
        std::mem::swap(&mut self.loads, &mut self.trial_loads);
        for ((a, marker), force) in self.attachments.iter_mut().zip(&self.markers).zip(forces) {
            let mut velocity = Vec3::ZERO;
            for (id, weight) in a.nodes.into_iter().zip(a.weights) {
                // A successful mesh step leaves the topology unchanged.
                velocity += mesh.node(id).unwrap().velocity * weight;
            }
            a.acceleration = (velocity - marker.velocity) / dt;
            a.force = force;
        }
        Ok(dt)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shell_material::Material;

    fn setup() -> (Fluid, Mesh, Coupling) {
        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            mesh.add_node(p, false).unwrap();
        }
        mesh.add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
        let mut fluid = Fluid::new(0.1, 1., 1000., 20., 0.001, Vec3::ZERO).unwrap();
        fluid
            .add_particle(Vec3::new(0.3, 0.5, 0.1), Vec3::ZERO, 1001.)
            .unwrap();
        let mut coupling = Coupling::default();
        coupling.attach(&mesh, 0, [0.2, 0.3, 0.5]).unwrap();
        (fluid, mesh, coupling)
    }

    #[test]
    fn barycentric_transfer_preserves_force_moment_and_linear_momentum() {
        let (mut fluid, mut mesh, mut c) = setup();
        c.step(&mut fluid, &mut mesh, 1e-4).unwrap();
        let force = c.force(0).unwrap();
        assert!(force.z < 0.);
        let mut resultant = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for (i, weight) in [0.2, 0.3, 0.5].into_iter().enumerate() {
            let load = c.load(i).unwrap();
            assert!((load - weight * force).norm() < 1e-12);
            resultant += load;
            torque += mesh.node(i).unwrap().reference.cross(load);
        }
        assert!((resultant - force).norm() < 1e-12);
        assert!((torque - Vec3::new(0.3, 0.5, 0.).cross(force)).norm() < 1e-12);
        for _ in 0..20 {
            c.step(&mut fluid, &mut mesh, 1e-4).unwrap();
            let mut momentum = fluid.particle(0).unwrap().velocity;
            for i in 0..3 {
                let n = mesh.node(i).unwrap();
                momentum += n.velocity * n.mass;
                assert_eq!(n.load, Vec3::ZERO);
            }
            assert!(momentum.norm() < 1e-10);
            assert_eq!(fluid.time(), mesh.time());
        }
    }

    #[test]
    fn shell_failure_restores_fluid_loads_and_time() {
        let (mut fluid, mut mesh, mut c) = setup();
        mesh.set_load(1, Vec3::X).unwrap();
        c.step(&mut fluid, &mut mesh, 1e-4).unwrap();
        let before = (
            fluid.time(),
            *fluid.particle(0).unwrap(),
            mesh.node(1).unwrap().position,
            c.force(0),
            c.load(1),
        );
        mesh.add_node(Vec3::Z, false).unwrap(); // isolated free node
        assert_eq!(
            c.step(&mut fluid, &mut mesh, 1e-4),
            Err(Error::Shell(shell::Error::MasslessNode))
        );
        assert_eq!(
            before,
            (
                fluid.time(),
                *fluid.particle(0).unwrap(),
                mesh.node(1).unwrap().position,
                c.force(0),
                c.load(1)
            )
        );
        assert_eq!(mesh.time(), fluid.time());
        assert_eq!(mesh.node(1).unwrap().load, Vec3::X);
    }

    #[test]
    fn rejects_invalid_bindings_and_desynchronized_clocks() {
        let (mut fluid, mut mesh, mut c) = setup();
        for weights in [[-0.2, 0.7, 0.5], [0., 0., 0.], [f64::NAN, 0., 1.]] {
            assert_eq!(c.attach(&mesh, 0, weights), Err(Error::InvalidAttachment));
        }
        assert_eq!(
            c.attach(&mesh, 99, [0., 0., 1.]),
            Err(Error::InvalidAttachment)
        );
        assert_eq!(c.attach(&mesh, 0, [0., 0., 1.]), Ok(1));
        assert_eq!(
            c.step(&mut fluid, &mut mesh, 0.),
            Err(Error::Fluid(fluid::Error::InvalidStep))
        );
        assert_eq!(mesh.time(), 0.);
        mesh.step(1e-4).unwrap();
        assert_eq!(
            c.step(&mut fluid, &mut mesh, 1e-4),
            Err(Error::ClockMismatch)
        );
        assert_eq!(fluid.time(), 0.);
    }
}
