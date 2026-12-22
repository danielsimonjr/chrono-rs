//! Nonlinear HHT dynamics for springs, spatial bars and corotational tetrahedra.
//!
//! Each free coordinate has a constant positive mass. Forces are evaluated at
//! both endpoints of each step. The nonlinear solve uses the exact tangent at
//! each Newton iterate, following the acceleration formulation of Chrono's
//! `ChTimestepperHHT` with eliminated ground coordinates.
use crate::{
    dense::MAX_DOF,
    fea::{BarState, Mesh},
    linear::LinearError,
    math::Vec3,
    plasticity::{MaterialPoint, YieldLaw},
    tetra::Rayleigh,
};

mod control;
pub(crate) mod convergence;
mod newton;
mod spatial;
mod spring;
pub use control::{StepControl, StepPolicy, StepReport};
pub use convergence::Convergence;
pub use spring::Spring;

/// Integration and nonlinear convergence settings.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Numerical damping parameter in [-1/3, 0]. Zero gives average acceleration.
    pub hht_alpha: f64,
    /// Maximum acceptable absolute force imbalance per coordinate in newtons.
    pub tolerance: f64,
    /// Maximum Newton corrections per step.
    pub max_iterations: usize,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            hht_alpha: 0.,
            tolerance: 1e-10,
            max_iterations: 20,
        }
    }
}

// An empty vector keeps the elastic path allocation free for history.
// On mixed meshes only plastic elements allocate a material point.
type History = Vec<Option<Box<MaterialPoint>>>;

/// Latest accepted endpoint. All vectors are in mass order.
#[derive(Clone, Debug, PartialEq)]
pub struct State {
    pub time: f64,
    pub displacement: Vec<f64>,
    pub velocity: Vec<f64>,
    /// HHT algorithmic acceleration.
    pub acceleration: Vec<f64>,
    /// Newton corrections used for the last accepted step.
    pub iterations: usize,
    /// Infinity norm of the weighted equilibrium residual in newtons.
    pub residual: f64,
    /// Final Newton check from step_controlled or step_with_policy.
    pub convergence: Option<Convergence>,
    // Unweighted endpoint force, including the applied load.
    force: Vec<f64>,
    load: Vec<f64>,
    history: History,
}

/// A lumped-mass system with at most 256 free coordinates.
#[derive(Clone, Debug)]
pub struct Network {
    masses: Vec<f64>,
    elements: Elements,
    options: Options,
    state: State,
}

#[derive(Clone, Debug)]
enum Elements {
    Springs(Vec<Spring>),
    Spatial(spatial::SpatialMesh),
}

impl Network {
    /// Start at rest with zero applied force. Coordinates measure displacement
    /// from the unloaded configuration, so all spring extensions initially vanish.
    pub fn new(
        masses: Vec<f64>,
        springs: Vec<Spring>,
        options: Options,
    ) -> Result<Self, LinearError> {
        for spring in &springs {
            spring.validate(masses.len())?;
        }
        Self::build(masses, Elements::Springs(springs), options)
    }

    fn build(masses: Vec<f64>, elements: Elements, options: Options) -> Result<Self, LinearError> {
        let n = masses.len();
        if !(1..=MAX_DOF).contains(&n)
            || masses.iter().any(|m| !m.is_finite() || *m <= 0.)
            || !(-1. / 3. ..=0.).contains(&options.hht_alpha)
            || !options.tolerance.is_finite()
            || options.tolerance <= 0.
            || options.max_iterations == 0
        {
            return Err(LinearError::InvalidInput);
        }
        let state = State {
            time: 0.,
            displacement: vec![0.; n],
            velocity: vec![0.; n],
            acceleration: vec![0.; n],
            force: vec![0.; n],
            load: vec![0.; n],
            history: Vec::new(),
            iterations: 0,
            residual: 0.,
            convergence: None,
        };
        Ok(Self {
            masses,
            elements,
            options,
            state,
        })
    }

    /// Take a snapshot of a bar-only mesh. See [Self::from_mesh] for the
    /// coordinate convention and support for mixed solids and bars.
    pub fn from_truss(mesh: &Mesh, options: Options) -> Result<Self, LinearError> {
        if !mesh.solids.is_empty() {
            return Err(LinearError::InvalidInput);
        }
        Self::from_mesh(mesh, options)
    }

    /// Take an independent snapshot of a mesh containing axial bars, four-node
    /// tetrahedra, or both. Solids use lumped mass and small elastic strains
    /// in the corotating frame. A flat element causes a numerical failure; a mirrored one gets the negated reflection of ChElementTetraCorot_4.
    /// The clock starts at zero with the current displacement, velocity,
    /// gravity and nodal forces.
    /// Each free node contributes three consecutive XYZ coordinates in mesh
    /// order. The loads passed to initialize and step are additional forces.
    /// Fixed nodes remain at their reference positions.
    pub fn from_mesh(mesh: &Mesh, options: Options) -> Result<Self, LinearError> {
        let damping: Vec<_> = mesh.solids.iter().map(|s| s.damping).collect();
        Self::from_damped_mesh(mesh, options, &damping)
    }

    /// Like [Self::from_mesh], with one pair of Rayleigh damping coefficients
    /// per tetrahedron in insertion order. An empty slice disables solid
    /// damping. Bar damping is always taken from the mesh.
    pub fn from_damped_mesh(
        mesh: &Mesh,
        options: Options,
        damping: &[Rayleigh],
    ) -> Result<Self, LinearError> {
        Self::from_plastic_mesh(mesh, options, damping, &[])
    }

    /// Start with virgin material points and apply the mesh's current
    /// displacements once. Provide one optional equivalent strain limit per
    /// tetrahedron, in insertion order. None keeps a solid elastic. Empty
    /// limits disable plasticity. Damping follows [Self::from_damped_mesh].
    pub fn from_plastic_mesh(
        mesh: &Mesh,
        options: Options,
        damping: &[Rayleigh],
        limits: &[Option<f64>],
    ) -> Result<Self, LinearError> {
        if !limits.is_empty() && limits.len() != mesh.solids.len() {
            return Err(LinearError::InvalidInput);
        }
        let laws: Vec<_> = limits
            .iter()
            .map(|limit| limit.map(YieldLaw::VonMises))
            .collect();
        Self::from_material_mesh(mesh, options, damping, &laws)
    }

    /// Mix elastic and plastic solids. Supply one optional yield law per
    /// tetrahedron in insertion order, or an empty slice for elastic solids.
    /// Each solid starts with independent virgin history.
    pub fn from_material_mesh(
        mesh: &Mesh,
        options: Options,
        damping: &[Rayleigh],
        laws: &[Option<YieldLaw>],
    ) -> Result<Self, LinearError> {
        if !laws.is_empty() && laws.len() != mesh.solids.len() {
            return Err(LinearError::InvalidInput);
        }
        if !mesh.gravity.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        let mut masses = Vec::new();
        let mut displacement = Vec::new();
        let mut velocity = Vec::new();
        for node in mesh.nodes.iter().filter(|node| !node.fixed) {
            if masses.len() + 3 > MAX_DOF {
                return Err(LinearError::InvalidInput);
            }
            let x = node.position - node.reference;
            let v = node.velocity;
            masses.extend([node.mass; 3]);
            displacement.extend([x.x, x.y, x.z]);
            velocity.extend([v.x, v.y, v.z]);
        }
        let mut model = Self::build(
            masses,
            Elements::Spatial(spatial::SpatialMesh::with_damping(mesh, damping)?),
            options,
        )?;
        if laws.iter().any(Option::is_some) {
            for (solid, law) in mesh.solids.iter().zip(laws) {
                let point = law
                    .map(|value| solid.element.material_point(value).map(Box::new))
                    .transpose()
                    .map_err(|_| LinearError::InvalidInput)?;
                model.state.history.push(point);
            }
        }
        model.initialize(&displacement, &velocity, &vec![0.; model.masses.len()])?;
        Ok(model)
    }

    /// Current length, strain, elastic stress and damped axial force.
    /// The bar index follows the original mesh insertion order.
    pub fn truss_bar(&self, index: usize) -> Result<BarState, LinearError> {
        let Elements::Spatial(mesh) = &self.elements else {
            return Err(LinearError::InvalidInput);
        };
        mesh.bar(index, &self.state.displacement, &self.state.velocity)
    }

    /// Committed material response for a plastic solid. Returns an error
    /// for an elastic solid or invalid index. Includes total and plastic strains.
    pub fn solid_plastic_state(
        &self,
        index: usize,
    ) -> Result<&crate::plasticity::State, LinearError> {
        self.state
            .history
            .get(index)
            .and_then(Option::as_deref)
            .map(MaterialPoint::state)
            .ok_or(LinearError::InvalidInput)
    }

    /// Return element-frame elastic engineering strain and stress, plus world-frame
    /// elastic restoring forces in the tetrahedron's local node order. The index is
    /// the tetrahedron ID returned by [Mesh::add_tetra].
    pub fn solid_state(&self, index: usize) -> Result<crate::tetra::Corotated, LinearError> {
        let Elements::Spatial(mesh) = &self.elements else {
            return Err(LinearError::InvalidInput);
        };
        if let Some(Some(material)) = self.state.history.get(index) {
            return mesh.solid_material(
                index,
                &self.state.displacement,
                &self.state.velocity,
                material,
            );
        }
        mesh.solid(index, &self.state.displacement, &self.state.velocity)
    }

    /// World-space damping forces on the four vertices in connectivity order.
    /// Add to [Self::solid_state] forces to obtain the total internal forces
    /// contributed by this element.
    pub fn solid_damping_forces(&self, index: usize) -> Result<[Vec3; 4], LinearError> {
        let Elements::Spatial(mesh) = &self.elements else {
            return Err(LinearError::InvalidInput);
        };
        mesh.damping_forces(index, &self.state.displacement, &self.state.velocity)
    }

    #[cfg(test)]
    fn evaluate(
        &self,
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        self.evaluate_material(x, v, load, kx, cv, &self.state.history)
    }

    fn commit_material(
        &self,
        x: &[f64],
        v: &[f64],
        history: &mut History,
    ) -> Result<(), LinearError> {
        if !history.is_empty() {
            if let Elements::Spatial(mesh) = &self.elements {
                mesh.commit_material(x, v, history)?;
            }
        }
        Ok(())
    }

    fn evaluate_material(
        &self,
        x: &[f64],
        v: &[f64],
        load: &[f64],
        kx: f64,
        cv: f64,
        history: &[Option<Box<MaterialPoint>>],
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        match &self.elements {
            Elements::Spatial(mesh) => mesh.evaluate_material(x, v, load, kx, cv, history),
            Elements::Springs(springs) => self.evaluate_springs(springs, x, v, load, kx, cv),
        }
    }

    /// Read the last successfully initialized or advanced state.
    pub fn state(&self) -> &State {
        &self.state
    }

    fn check(&self, values: &[f64]) -> Result<(), LinearError> {
        if values.len() != self.masses.len() || !values.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    /// Reset time and compute initial acceleration from the instantaneous net force.
    /// Plasticity starts from virgin material at the supplied deformation.
    /// Failed initialization preserves the prior state and force history.
    pub fn initialize(
        &mut self,
        displacement: &[f64],
        velocity: &[f64],
        load: &[f64],
    ) -> Result<(), LinearError> {
        self.check(displacement)?;
        self.check(velocity)?;
        self.check(load)?;
        let mut history = self.state.history.clone();
        for material in history.iter_mut().flatten() {
            material.reset();
        }
        let (force, _) = self.evaluate_material(displacement, velocity, load, 0., 0., &history)?;
        self.commit_material(displacement, velocity, &mut history)?;
        let acceleration: Vec<_> = force.iter().zip(&self.masses).map(|(f, m)| f / m).collect();
        if !acceleration.iter().all(|a| a.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        self.state = State {
            time: 0.,
            displacement: displacement.to_vec(),
            velocity: velocity.to_vec(),
            acceleration,
            force,
            load: load.to_vec(),
            history,
            iterations: 0,
            residual: 0.,
            convergence: None,
        };
        Ok(())
    }

    /// Advance by dt seconds under the supplied end-of-step forces.
    /// On [LinearError::NoConvergence] the caller can retry with a shorter
    /// interval and a load evaluated at the revised endpoint.
    pub fn step(&mut self, dt: f64, load: &[f64]) -> Result<(), LinearError> {
        self.step_ramp(dt, load, 0).map(|_| ())
    }

    /// Attempt the full interval, bisecting on Newton nonconvergence only.
    /// Interpolate the applied force linearly from the last accepted load.
    /// Allow up to eight halvings per branch. Return the number of accepted
    /// substeps. The entire interval commits atomically, and diagnostics
    /// describe the final substep. This controls convergence, not time error.
    pub fn step_ramp(
        &mut self,
        dt: f64,
        load: &[f64],
        max_halvings: usize,
    ) -> Result<usize, LinearError> {
        if !dt.is_finite() || dt <= 0. || max_halvings > 8 {
            return Err(LinearError::InvalidInput);
        }
        self.check(load)?;
        let (next, count) = self.interval(&self.state, dt, load, max_halvings)?;
        self.state = next;
        Ok(count)
    }

    fn interval(
        &self,
        start: &State,
        dt: f64,
        load: &[f64],
        depth: usize,
    ) -> Result<(State, usize), LinearError> {
        match newton::advance(self, start, load, dt) {
            Ok(next) => Ok((next, 1)),
            Err(LinearError::NoConvergence) if depth > 0 => {
                let midpoint: Vec<_> = start
                    .load
                    .iter()
                    .zip(load)
                    .map(|(a, b)| 0.5 * a + 0.5 * b)
                    .collect();
                let (mid, left) = self.interval(start, dt / 2., &midpoint, depth - 1)?;
                let (end, right) = self.interval(&mid, dt / 2., load, depth - 1)?;
                Ok((end, left + right))
            }
            Err(error) => Err(error),
        }
    }
}
