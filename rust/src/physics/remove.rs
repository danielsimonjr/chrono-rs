//! ChSystem::RemoveBody, RemoveLink, RemoveAllBodies, RemoveAllLinks, Clear and the item counts of ChAssembly.
//!
//! A ChSystem erases an item from its list. Here a removed item keeps its place without any effect, so the indices of
//! the other items, and the handles built on them, stay valid; the counts leave it out.
use super::{Body, System};
use crate::{joints::Joint, math::Vec3};
use std::collections::BTreeSet;

/// Indices of the links that were removed.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Links {
    pub joints: BTreeSet<usize>,
    pub springs: BTreeSet<usize>,
    pub torsion: BTreeSet<usize>,
}

/// ChSystem::GetNumBodies, split as GetNumBodiesActive, GetNumBodiesSleeping and GetNumBodiesFixed. A body that is
/// fixed and asleep counts as fixed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BodyCounts {
    pub active: usize,
    pub sleeping: usize,
    pub fixed: usize,
}

/// ChSystem::GetNumShafts (active shafts), GetNumShaftsSleeping, GetNumShaftsFixed and GetNumShaftsTotal, which is
/// the sum of the shafts of ChAssembly and not of these three getters.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ShaftCounts {
    pub shafts: usize,
    pub sleeping: usize,
    pub fixed: usize,
    pub total: usize,
}

impl BodyCounts {
    pub fn total(&self) -> usize {
        self.active + self.sleeping + self.fixed
    }
}

impl Body {
    /// Whether [System::remove_body] took this body out of its system.
    pub fn is_removed(&self) -> bool {
        self.removed
    }
}

impl System {
    /// ChSystem::RemoveBody. The body leaves the dynamics and the collision detection; its index is not used again and
    /// [System::body] returns None for it. Returns false without a change for an unknown or removed body, and for one
    /// that a joint, spring, torsion link, load, custom load, bushing, feeder, hydraulic actuator, wheel or SCM terrain of
    /// the system still uses: a ChSystem would keep such an item with a body outside of the system.
    pub fn remove_body(&mut self, id: usize) -> bool {
        if self.body(id).is_none() || self.uses_body(id) {
            return false;
        }
        if !self.set_collision_enabled(id, false) {
            return false;
        }
        let body = &mut self.bodies[id];
        body.force_to_rest();
        body.clear_loads();
        body.accumulators.clear();
        body.fixed = true;
        body.sleep.asleep = false;
        body.removed = true;
        // The markers and forces of the body go with it, as ChBody owns them.
        self.remove_all_markers(id);
        self.remove_all_forces(id);
        self.force_update();
        true
    }

    fn uses_body(&self, id: usize) -> bool {
        let removed = &self.removed_links;
        let live = |set: &BTreeSet<usize>, i: usize| !set.contains(&i);
        self.joints
            .iter()
            .enumerate()
            .any(|(i, joint)| live(&removed.joints, i) && joint.bodies().contains(&id))
            || self.springs.iter().enumerate().any(|(i, s)| {
                live(&removed.springs, i) && [s.geometry.a, s.geometry.b].contains(&id)
            })
            || self
                .torsion
                .iter()
                .enumerate()
                .any(|(i, link)| live(&removed.torsion, i) && link.bodies().contains(&id))
            || self
                .loads
                .iter()
                .any(|load| load.body == id || load.reaction == Some(id))
            || self
                .link_loads
                .iter()
                .any(|load| load.uses_body(id, &self.joints))
            || self.bushings.iter().any(|b| [b.a, b.b].contains(&id))
            || self
                .custom_loads
                .iter()
                .any(|load| load.bodies().contains(&id))
            || self.feeders.iter().any(|feeder| feeder.body() == id)
            || self.hydraulics.iter().any(|m| [m.a, m.b].contains(&id))
            || self.wheels.iter().any(|wheel| wheel.spindle() == id)
            || self.scm.as_ref().is_some_and(|grid| grid.uses_body(id))
            || self.uses_body_in_shafts(id)
            || self.uses_body_in_meshes(id)
    }

    /// ChSystem::RemoveLink for a joint. The joint becomes a mate without rows at the same index. Returns false without
    /// a change for an unknown or removed joint, and for one that a load of the system reads. The explicit timesteppers
    /// take distance joints only, so they refuse the system afterwards.
    pub fn remove_joint(&mut self, id: usize) -> bool {
        let Some(joint) = self.joints.get(id) else {
            return false;
        };
        if self.removed_links.joints.contains(&id)
            || self.link_loads.iter().any(|load| load.joint() == Some(id))
        {
            return false;
        }
        let [a, b] = joint.bodies();
        self.joints[id] = Joint::detached(a, b);
        if let Some(reaction) = self.reactions.get_mut(id) {
            *reaction = 0.;
        }
        if let Some(multipliers) = self.multipliers.get_mut(id) {
            *multipliers = Default::default();
        }
        self.removed_links.joints.insert(id);
        self.force_update();
        true
    }

    /// ChSystem::RemoveLink for a translational spring, by its index. Returns false without a change for an unknown or
    /// removed spring.
    pub fn remove_spring(&mut self, id: usize) -> bool {
        if id >= self.springs.len() || !self.removed_links.springs.insert(id) {
            return false;
        }
        let link = &mut self.springs[id];
        (link.law, link.ode) = (None, None);
        (link.geometry.stiffness, link.geometry.damping) = (0., 0.);
        self.force_update();
        true
    }

    /// ChSystem::RemoveLink for a torsion link, by its index. Returns false without a change for an unknown or removed
    /// link.
    pub fn remove_torsion(&mut self, id: usize) -> bool {
        if id >= self.torsion.len() || !self.removed_links.torsion.insert(id) {
            return false;
        }
        self.torsion[id].clear();
        self.force_update();
        true
    }

    /// ChSystem::RemoveAllLinks: [Self::remove_joint], [Self::remove_spring], [Self::remove_torsion] and
    /// [Self::remove_mesh_link] for every link not yet removed. Returns false without a change when a load of the system reads one of the joints.
    pub fn remove_all_links(&mut self) -> bool {
        let joints: Vec<usize> = (0..self.joints.len())
            .filter(|i| !self.removed_links.joints.contains(i))
            .collect();
        if joints
            .iter()
            .any(|&i| self.link_loads.iter().any(|load| load.joint() == Some(i)))
        {
            return false;
        }
        for i in joints {
            self.remove_joint(i);
        }
        for i in 0..self.springs.len() {
            self.remove_spring(i);
        }
        for i in 0..self.torsion.len() {
            self.remove_torsion(i);
        }
        for i in 0..self.mesh_link_slots() {
            self.remove_mesh_link(i);
        }
        true
    }

    /// ChSystem::RemoveAllBodies: [Self::remove_body] for every body not yet removed. Returns false without a change
    /// when an item of the system still uses one of them, as [Self::remove_body] does; call
    /// [Self::remove_all_links] first.
    pub fn remove_all_bodies(&mut self) -> bool {
        let bodies: Vec<usize> = (0..self.bodies.len())
            .filter(|&i| !self.bodies[i].removed)
            .collect();
        if bodies.iter().any(|&i| self.uses_body(i)) {
            return false;
        }
        let backup = self.clone();
        if !bodies.into_iter().all(|i| self.remove_body(i)) {
            *self = backup;
            return false;
        }
        true
    }

    /// ChAssembly::GetBodies: the indices of the bodies that were not removed, in the order in which they were added.
    /// The position of a body in this list is its position in the C++ body list, which a removal before it moves
    /// down by one (std::vector::erase in ChAssembly::RemoveBody); the indices themselves, like ChBody::GetIndex of
    /// the bodies added before the removal, do not move.
    pub fn body_list(&self) -> Vec<usize> {
        (0..self.bodies.len())
            .filter(|&i| !self.bodies[i].removed)
            .collect()
    }

    /// ChSystem::GetNumBodiesActive, GetNumBodiesSleeping and GetNumBodiesFixed at the current state.
    pub fn body_counts(&self) -> BodyCounts {
        let mut counts = BodyCounts::default();
        for body in self.bodies.iter().filter(|b| !b.removed) {
            if body.fixed {
                counts.fixed += 1;
            } else if body.sleep.asleep {
                counts.sleeping += 1;
            } else {
                counts.active += 1;
            }
        }
        counts
    }

    /// ChSystem::GetNumShafts, GetNumShaftsSleeping, GetNumShaftsFixed and GetNumShaftsTotal of the shafts of
    /// [System::add_shaft] that were not removed. Shafts do not sleep, so the sleeping count is 0, except with
    /// [super::CompiledQuirks::shaft_sleep_counts_bodies], where it is that of the bodies, as ChSystem.h:496 returns
    /// it; the total stays that of ChAssembly, the shafts that are active, sleeping or fixed.
    pub fn shaft_counts(&self) -> ShaftCounts {
        let (shafts, fixed) = self.live_shaft_counts();
        ShaftCounts {
            shafts,
            sleeping: if self.compiled_quirks.shaft_sleep_counts_bodies {
                self.body_counts().sleeping
            } else {
                0
            },
            fixed,
            total: shafts + fixed,
        }
    }

    /// ChSystem::GetNumLinks: joints, springs and torsion links that were not removed.
    pub fn link_count(&self) -> usize {
        let removed = &self.removed_links;
        self.joints.len() + self.springs.len() + self.torsion.len()
            - removed.joints.len()
            - removed.springs.len()
            - removed.torsion.len()
            + self.mesh_link_count()
    }

    /// ChSystem::Clear: remove every body, link, load and terrain. The time, the gravity, the solvers, the timestepper
    /// with its settings, the name, the thread counts, the settings and timers of the collision system, the contact law, the
    /// registered callbacks, the timers of the step with their clock, the write of the matrices and its step count stay
    /// (ChSystem.cpp:166 empties the assembly only). Indices start again from 0.
    pub fn clear(&mut self) {
        let old = std::mem::replace(self, System::new(Vec3::ZERO));
        self.gravity = old.gravity;
        self.time = old.time;
        self.mesh_contact_mode = old.mesh_contact_mode;
        self.joint_solver = old.joint_solver;
        self.timestepper = old.timestepper;
        self.implicit = old.implicit;
        self.name = old.name;
        self.threads = old.threads;
        self.collision_engine = old.collision_engine.cleared();
        self.compiled_quirks = old.compiled_quirks;
        self.solver_settings = old.solver_settings;
        self.contact_stiffness = old.contact_stiffness;
        self.contact_damping = old.contact_damping;
        self.friction = old.friction;
        self.slip_speed = old.slip_speed;
        self.sleeping = old.sleeping;
        self.nsc = old.nsc;
        self.smc = old.smc;
        self.smc_force = old.smc_force;
        self.callbacks = old.callbacks;
        self.items.keep_callbacks(old.items);
        self.contact_hooks.keep_settings(old.contact_hooks);
        self.visualization = old.visualization;
        self.timing = old.timing;
        self.matrix_write = old.matrix_write;
    }
}
