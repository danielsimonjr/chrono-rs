//! Custom loads in the rigid step: the `ChLoadCustom`, `ChLoadCustomMultiple` and `ChLoadBodyInertia` of a
//! `ChLoadContainer` added to a system, on one or two bodies.
//!
//! At the start of each step every load updates at the body states (`ChLoadBase::Update`: `Q`, and the Jacobians of
//! a stiff load) and its `Q` enters the forces of its bodies. The Jacobians enter the system matrix of the linearized
//! implicit Euler step as `M + dt R + dt² K` (the KRM block of `ChLoadBase::LoadKRMMatrices` with the factors of
//! `ChTimestepperEulerImplicitLinearized`), and `M w0` (`LoadIntLoadResidual_Mv`) enters its momentum, so the
//! velocity after the step solves `(M_bodies + M + dt R + dt² K) v = M_bodies v0 + dt f + M w0`, as the compiled step.
//!
//! A [HydrodynamicLoad] is in the same list: its added mass joins the system matrix as an `M` of up to
//! [crate::tdpf::added_mass::MAX_BODIES] bodies.
use super::hydrodynamics::{add_hydrodynamic_terms, apply_hydrodynamics};
use super::{BodyLoadable, HydrodynamicLoad, ImplicitTerms, LoadCustom};
use crate::joints::implicit::Stiffness;
use crate::math::Vec3;
use crate::physics::{Body, System};

/// A load of a [System] and its bodies, in the order of its loadables or added-mass blocks.
#[derive(Debug, Clone)]
pub struct SystemLoad {
    pub(super) bodies: Vec<usize>,
    pub(super) kind: LoadKind,
}

#[derive(Debug, Clone)]
pub(super) enum LoadKind {
    Custom(LoadCustom),
    Hydrodynamic(HydrodynamicLoad),
}

/// Largest number of custom loads of a system.
pub const MAX_SYSTEM_LOADS: usize = 4096;

impl SystemLoad {
    /// The custom load at the current states of its bodies, updated (`ChLoadBase::Update`). None for a body that is
    /// gone, a load that refuses the state or a hydrodynamic load.
    fn updated(&self, bodies: &[Body]) -> Option<LoadCustom> {
        let LoadKind::Custom(load) = &self.kind else {
            return None;
        };
        let mut load = load.clone();
        let loadables = self
            .bodies
            .iter()
            .enumerate()
            .map(|(k, &id)| {
                BodyLoadable::from_body(bodies.get(id).filter(|b| !b.is_removed())?, 6 * k)
            })
            .collect::<Option<Vec<_>>>()?;
        load.set_loadables(loadables)?;
        load.update()?;
        Some(load)
    }
}

impl SystemLoad {
    /// The bodies of the load, in the order of its loadables.
    pub fn bodies(&self) -> &[usize] {
        &self.bodies
    }
}

impl System {
    /// Add a custom load on `bodies` (one or two distinct bodies, in the order of the loadables of `load`), as
    /// `ChLoadContainer::Add` of a container of the system. Its loadables take the states of the bodies at each step.
    /// Returns its index, or None, with the system unchanged, for another number of bodies, an unknown, removed or
    /// repeated body, or [MAX_SYSTEM_LOADS] loads already.
    pub fn add_custom_load(&mut self, bodies: &[usize], load: LoadCustom) -> Option<usize> {
        let distinct = bodies.len() < 2 || bodies[0] != bodies[1];
        let known = bodies
            .iter()
            .all(|&id| self.bodies().get(id).is_some_and(|b| !b.is_removed()));
        let fits = (1..=2).contains(&bodies.len()) && load.loadables().len() == bodies.len();
        if !(distinct && known && fits) || self.custom_loads.len() >= MAX_SYSTEM_LOADS {
            return None;
        }
        let entry = SystemLoad {
            bodies: bodies.to_vec(),
            kind: LoadKind::Custom(load),
        };
        entry.updated(self.bodies())?;
        self.custom_loads.push(entry);
        Some(self.custom_loads.len() - 1)
    }

    /// The custom load `id` updated at the current body states: its `Q` and, for a stiff load, its Jacobians. None
    /// for an unknown index, a hydrodynamic load or a refused state.
    pub fn custom_load(&self, id: usize) -> Option<LoadCustom> {
        self.custom_loads.get(id)?.updated(self.bodies())
    }

    /// Whether a custom load has Jacobians or a hydrodynamic load adds mass. The steppers, matrices and solves that hold only
    /// the masses of the bodies refuse such a system: they have no place for the `M`, `R` and `K` of the load.
    pub(crate) fn stiff_custom_loads(&self) -> bool {
        self.custom_loads.iter().any(|entry| match &entry.kind {
            LoadKind::Custom(load) => load.is_stiff(),
            LoadKind::Hydrodynamic(_) => true,
        })
    }

    /// The bodies of custom load `id`.
    pub fn custom_load_bodies(&self, id: usize) -> Option<&[usize]> {
        Some(&self.custom_loads.get(id)?.bodies)
    }
}

/// Add `Q` of every custom load, updated at the states of `bodies`, and the velocity force of every hydrodynamic load to
/// the forces of the free bodies.
pub(crate) fn apply_custom_loads(loads: &[SystemLoad], bodies: &mut [Body]) -> Option<()> {
    apply_updated_loads(loads, bodies)?;
    apply_hydrodynamics(loads, bodies)
}

/// The part of [apply_custom_loads] that `ChSystem::Update` evaluates: `Q` of the custom loads, the world force and the
/// torque given in body axes.
pub(super) fn apply_updated_loads(loads: &[SystemLoad], bodies: &mut [Body]) -> Option<()> {
    for entry in loads {
        if let LoadKind::Hydrodynamic(_) = entry.kind {
            continue;
        }
        let load = entry.updated(bodies)?;
        for (k, &id) in entry.bodies.iter().enumerate() {
            let q = &load.q()[6 * k..6 * k + 6];
            let body = &mut bodies[id];
            if !body.fixed {
                let torque = body.orientation.rotate(Vec3::new(q[3], q[4], q[5]));
                body.apply_force(Vec3::new(q[0], q[1], q[2]));
                body.apply_torque(torque);
            }
        }
    }
    Some(())
}

/// Add the blocks `M + dt R + dt² K`, updated at the bodies `at`, and the momentum `M w0` at the velocities of `bodies`
/// of the custom loads with Jacobians to `stiffness`, and the added mass and its momentum at `bodies`.
pub(crate) fn add_custom_load_terms(
    loads: &[SystemLoad],
    at: &[Body],
    bodies: &[Body],
    dt: f64,
    stiffness: &mut Stiffness,
) -> Option<()> {
    for entry in loads {
        if let LoadKind::Hydrodynamic(load) = &entry.kind {
            add_hydrodynamic_terms(load, &entry.bodies, bodies, stiffness)?;
            continue;
        }
        let load = entry.updated(at)?;
        if load.jacobians().is_none() {
            continue;
        }
        let n = load.num_coords_vel_level();
        let block = load.load_krm(dt * dt, dt, 1.)?;
        let mut w = Vec::with_capacity(n);
        for (k, &id) in entry.bodies.iter().enumerate() {
            w.extend(BodyLoadable::from_body(bodies.get(id)?, 6 * k)?.loadable_state_block_w());
        }
        let mut momentum = vec![0.; n];
        load.load_residual_mv(&mut momentum, &w, 1.)?;
        let mut terms = ImplicitTerms {
            matrix: [[0.; 12]; 12],
            momentum: [0.; 12],
        };
        for i in 0..n {
            terms.momentum[i] = momentum[i];
            for j in 0..n {
                terms.matrix[i][j] = block[i * n + j];
            }
        }
        let a = entry.bodies[0];
        let (b, fixed_b) = match entry.bodies.get(1) {
            Some(&b) => (b, bodies[b].fixed),
            // One body: the second block is zero and stays out of the matrix.
            None => (a, true),
        };
        stiffness.add([a, b], [bodies[a].fixed, fixed_b], &terms);
    }
    Some(())
}
