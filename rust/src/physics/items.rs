//! The items of a system as one list: ChSystem::Add, AddBatch, FlushBatch, Remove, Search, GetLinks, GetOtherPhysicsItems,
//! ShowHierarchy, and the hooks that a ChSystem calls during a step.
use super::{
    external_dynamics::{ExternalDae, ExternalOde},
    object::ObjectInfo,
    Body, Hit, LinkKind, System,
};
use crate::{fea::step::Mesh, joints::Joint, shaft::Shaft};
use std::{
    borrow::Cow,
    collections::BTreeMap,
    fmt::Write,
    sync::{Arc, Mutex, MutexGuard},
};

/// Most items that [System::add_batch] keeps.
pub const MAX_BATCH: usize = 65_536;
/// Most callbacks of [System::register_custom_collision_callback].
pub const MAX_COLLISION_CALLBACKS: usize = 64;

/// An item of a system by its index in the list of its kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Item {
    Body(usize),
    Shaft(usize),
    /// An index in [System::joints].
    Joint(usize),
    Spring(usize),
    Torsion(usize),
    /// A mesh link, an index of [System::mesh_link] or [System::mesh_node_link].
    MeshLink(usize),
    Mesh(usize),
    /// A ChExternalDynamicsODE or ChExternalDynamicsDAE.
    External(usize),
}

/// An item for [System::add] and [System::add_batch].
#[derive(Clone, Debug)]
pub enum NewItem {
    Body(Box<Body>),
    Shaft(Shaft),
    /// A joint between bodies that the system holds when the joint is added.
    Joint(Box<Joint>),
    Mesh(Box<Mesh>),
    Ode(ExternalOde),
    Dae(ExternalDae),
}

/// Called with the system at the end of each accepted step (`ChSystem::CustomEndOfStep`).
pub type EndOfStepCallback = Arc<dyn Fn(&mut System) + Send + Sync>;
/// Gives the contacts to add to a step from the state before it (`ChSystem::CustomCollisionCallback::OnCustomCollision`).
pub type CustomCollisionCallback = Arc<dyn Fn(&System) -> Vec<Hit> + Send + Sync>;

/// Links and output-only components occupy distinct slots even when
/// their indices coincide. Their identifiers share the ChObj counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Identity {
    Item(Item),
    Couple(usize),
    Bushing(usize),
}

/// What a system keeps for this module. A clone is a snapshot: it keeps the identities and shares the callbacks.
#[derive(Default)]
pub(super) struct Registry {
    // WriteOutput snapshots through &System. Serialize first use so that
    // concurrent snapshots and the hierarchy always observe the same IDs.
    info: Mutex<BTreeMap<Identity, ObjectInfo>>,
    batch: Vec<NewItem>,
    end_of_step: Option<EndOfStepCallback>,
    /// Whether [System::set_end_of_step_callback] ran since the last callback started.
    end_of_step_set: bool,
    collision: Vec<(u32, CustomCollisionCallback)>,
    next_callback: u32,
    /// Whether a step runs: the steps inside it, as those of the coupled solve with shafts, run no hooks.
    stepping: bool,
    /// The number of items at the last update of the system.
    updated: Option<[usize; 13]>,
}

impl Clone for Registry {
    fn clone(&self) -> Self {
        let info = self.identities();
        Self {
            info: Mutex::new(info.iter().map(|(&i, v)| (i, v.snapshot())).collect()),
            batch: self.batch.clone(),
            end_of_step: self.end_of_step.clone(),
            end_of_step_set: self.end_of_step_set,
            collision: self.collision.clone(),
            next_callback: self.next_callback,
            stepping: self.stepping,
            updated: self.updated,
        }
    }
}

impl std::fmt::Debug for Registry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Registry")
            .field("info", &self.info)
            .field("batch", &self.batch.len())
            .field("end_of_step", &self.end_of_step.is_some())
            .field("collision", &self.collision.len())
            .finish()
    }
}

impl Registry {
    fn identities(&self) -> MutexGuard<'_, BTreeMap<Identity, ObjectInfo>> {
        self.info.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub(super) fn output_identity(&self, key: Identity) -> (i32, String) {
        let mut map = self.identities();
        let info = map.entry(key).or_default();
        (info.identifier() as i32, info.name().into_owned())
    }

    /// Take the callbacks of the registry of a system that was emptied.
    pub(super) fn keep_callbacks(&mut self, old: Self) {
        self.end_of_step = old.end_of_step;
        self.collision = old.collision;
        self.next_callback = old.next_callback;
    }

    /// Remove the identities of the links between mesh nodes and bodies, whose indices start again.
    pub(super) fn forget_mesh_links(&mut self) {
        self.identities()
            .retain(|i, _| !matches!(i, Identity::Item(Item::MeshLink(_))));
    }

    /// Remove the callback of the end of a step.
    pub(super) fn forget_end_of_step(&mut self) {
        self.end_of_step = None;
    }
}

/// What [System::begin_step_hooks] keeps for the end of the step.
pub(super) enum StepHooks {
    /// A step inside another one, without hooks.
    Nested,
    /// The contacts of `add_contact` when a collision callback has added others.
    Outer(Option<Vec<super::Hit>>),
}

impl System {
    /// `ChSystem::Add`: put an item in the list of its kind. None, with the system unchanged, for an item that the add
    /// function of its kind refuses, and for a joint that names a missing body.
    pub fn add(&mut self, item: NewItem) -> Option<Item> {
        let added = match item {
            NewItem::Body(body) => {
                body.validate().ok()?;
                Item::Body(self.add_body(*body))
            }
            NewItem::Shaft(shaft) => Item::Shaft(self.add_shaft(shaft)?),
            NewItem::Joint(joint) => {
                if joint.bodies().iter().any(|&b| self.body(b).is_none()) {
                    return None;
                }
                self.joints.push(*joint);
                Item::Joint(self.joints.len() - 1)
            }
            NewItem::Mesh(mesh) => Item::Mesh(self.add_mesh(*mesh)?),
            NewItem::Ode(item) => Item::External(self.add_external_ode(item)?),
            NewItem::Dae(item) => Item::External(self.add_external_dae(item)?),
        };
        Some(added)
    }

    /// `ChSystem::AddBatch`: keep an item until the next [Self::step] or [Self::flush_batch], which adds it. False when [MAX_BATCH] items wait. The items are not part
    /// of a checkpoint.
    pub fn add_batch(&mut self, item: NewItem) -> bool {
        if self.items.batch.len() >= MAX_BATCH {
            return false;
        }
        self.items.batch.push(item);
        self.force_update();
        true
    }

    /// The number of items that wait for [Self::flush_batch].
    pub fn batch_len(&self) -> usize {
        self.items.batch.len()
    }

    /// `ChSystem::FlushBatch`, which each [Self::step] calls at its start: [Self::add] every item of the batch, in order, and return them. The first item that the
    /// system refuses comes back as the error; it leaves the batch, the items before it are added and those after it
    /// still wait. A step that meets such an item fails and leaves it in the batch.
    pub fn flush_batch(&mut self) -> Result<Vec<Item>, Box<NewItem>> {
        let mut added = Vec::new();
        let mut waiting = std::mem::take(&mut self.items.batch).into_iter();
        while let Some(item) = waiting.next() {
            // The copy goes in, so that a refused item can go back to the caller.
            match self.add(item.clone()) {
                Some(item) => added.push(item),
                None => {
                    self.items.batch = waiting.collect();
                    return Err(Box::new(item));
                }
            }
        }
        Ok(added)
    }

    /// `ChSystem::Remove`: the remove function of the kind of the item. False, with the system unchanged, where that
    /// function refuses.
    pub fn remove(&mut self, item: Item) -> bool {
        match item {
            Item::Body(i) => self.remove_body(i),
            Item::Shaft(i) => self.remove_shaft(i),
            Item::Joint(i) => self.remove_joint(i),
            Item::Spring(i) => self.remove_spring(i),
            Item::Torsion(i) => self.remove_torsion(i),
            Item::MeshLink(i) => self.remove_mesh_link(i),
            Item::Mesh(i) => self.remove_mesh(i),
            Item::External(i) => self.remove_external(i),
        }
    }

    /// `ChSystem::GetLinks`: the joints, springs, torsion links and links between mesh nodes and bodies that were not
    /// removed, in the order in which they were added. After a joint was taken out of [System::joints] or a checkpoint was read, the springs and torsion links can
    /// stand after joints that were added later.
    pub fn links(&self) -> Vec<Item> {
        let removed = &self.removed_links;
        let live = |item: &Item| match item {
            Item::Joint(i) => !removed.joints.contains(i),
            Item::Spring(i) => !removed.springs.contains(i),
            Item::Torsion(i) => !removed.torsion.contains(i),
            Item::MeshLink(i) => self.mesh_link_reaction(*i).is_some(),
            _ => true,
        };
        let (joints, springs, torsions) =
            (self.joints.len(), self.springs.len(), self.torsion.len());
        let mesh_links = self.mesh_link_slots();
        let mut links = Vec::with_capacity(joints + springs + torsions + mesh_links);
        let (mut joint, mut spring, mut torsion, mut mesh_link) = (0, 0, 0, 0);
        for mark in &self.link_order {
            let (next, count, item): (_, _, fn(usize) -> Item) = match mark.kind {
                LinkKind::Spring => (&mut spring, springs, Item::Spring),
                LinkKind::Torsion => (&mut torsion, torsions, Item::Torsion),
                LinkKind::Mesh => (&mut mesh_link, mesh_links, Item::MeshLink),
            };
            if *next >= count {
                continue;
            }
            let until = mark.joints.min(joints).max(joint);
            links.extend((joint..until).map(Item::Joint));
            joint = until;
            links.push(item(*next));
            *next += 1;
        }
        links.extend((joint..joints).map(Item::Joint));
        links.extend((spring..springs).map(Item::Spring));
        links.extend((torsion..torsions).map(Item::Torsion));
        links.extend((mesh_link..mesh_links).map(Item::MeshLink));
        links.retain(live);
        links
    }

    /// `ChSystem::GetNumLinksActive`: every link of the system is active, as no link here can be disabled or broken.
    pub fn active_link_count(&self) -> usize {
        self.link_count()
    }

    /// `ChSystem::GetOtherPhysicsItems`: the external dynamics items that were not removed, in the order in which they were
    /// added. The loads, feeders and shaft links of a system, which a ChSystem keeps in the same list, have their own.
    pub fn other_items(&self) -> Vec<Item> {
        self.external_ids()
            .iter()
            .map(|&i| Item::External(i))
            .collect()
    }

    /// Whether the system holds the item.
    pub fn contains(&self, item: Item) -> bool {
        let removed = &self.removed_links;
        match item {
            Item::Body(i) => self.body(i).is_some(),
            Item::Shaft(i) => self.shaft(i).is_some(),
            Item::Joint(i) => i < self.joints.len() && !removed.joints.contains(&i),
            Item::Spring(i) => i < self.springs.len() && !removed.springs.contains(&i),
            Item::Torsion(i) => i < self.torsion.len() && !removed.torsion.contains(&i),
            Item::MeshLink(i) => self.mesh_link_reaction(i).is_some(),
            Item::Mesh(i) => self.mesh(i).is_some(),
            Item::External(i) => self.external_ids().contains(&i),
        }
    }

    /// `ChObj::GetName` of an item. None for an item that the system does not hold, and for a link or an external item that
    /// has no identity yet: it takes one with [Self::set_item_name], [Self::show_hierarchy] or, for output links, [Self::output_components].
    pub fn item_name(&self, item: Item) -> Option<Cow<'_, str>> {
        if !self.contains(item) {
            return None;
        }
        match item {
            Item::Body(i) => self.body(i).map(Body::name),
            Item::Shaft(i) => self.shaft_info(i).map(ObjectInfo::name),
            Item::Mesh(i) => self.mesh_info(i).map(ObjectInfo::name),
            _ => self
                .items
                .identities()
                .get(&Identity::Item(item))
                .map(|info| Cow::Owned(info.name().into_owned())),
        }
    }

    /// `ChObj::SetName` of an item. False, with the old name kept, for an item that the system does not hold or a name longer
    /// than [super::object::MAX_NAME]. A checkpoint stores no names of links and external items.
    pub fn set_item_name(&mut self, item: Item, name: &str) -> bool {
        if !self.contains(item) || name.len() > super::object::MAX_NAME {
            return false;
        }
        match item {
            Item::Body(i) => self.body_mut(i).is_some_and(|b| b.set_name(name)),
            Item::Shaft(i) => self.set_shaft_name(i, name),
            Item::Mesh(i) => self.set_mesh_name(i, name),
            _ => self
                .items
                .identities()
                .entry(Identity::Item(item))
                .or_default()
                .set_name(name),
        }
    }

    /// The name of an item that the system holds; a link without an identity takes one.
    pub(super) fn item_name_or_new(&mut self, item: Item) -> String {
        if self.item_name(item).is_none() {
            self.items
                .identities()
                .entry(Identity::Item(item))
                .or_default();
        }
        self.item_name(item)
            .map(Cow::into_owned)
            .unwrap_or_default()
    }

    fn named(&self, items: Vec<Item>, name: &str) -> Option<Item> {
        let info = self.items.identities();
        let same = |i: &Item| {
            info.get(&Identity::Item(*i))
                .is_some_and(|info| info.name() == name)
        };
        items.into_iter().find(same)
    }

    /// `ChSystem::SearchLink`: the first link with this name.
    pub fn search_link(&self, name: &str) -> Option<Item> {
        self.named(self.links(), name)
    }

    /// `ChSystem::SearchOtherPhysicsItem`: the first of [Self::other_items] with this name.
    pub fn search_other_item(&self, name: &str) -> Option<Item> {
        self.named(self.other_items(), name)
    }

    /// `ChSystem::Search`: the first item with this name among the bodies, then the shafts, links, meshes and other items.
    pub fn search(&self, name: &str) -> Option<Item> {
        self.search_body(name)
            .map(Item::Body)
            .or_else(|| self.search_shaft(name).map(Item::Shaft))
            .or_else(|| self.search_link(name))
            .or_else(|| self.search_mesh(name).map(Item::Mesh))
            .or_else(|| self.search_other_item(name))
    }

    /// `ChSystem::ShowHierarchy`: the text that lists the items with their identifiers and names, indented by `level` (at
    /// most 64) steps of two spaces. The brackets hold the kind of a link or external item, where C++ prints the
    /// compiler's name of its class. A link or external item without an identity takes one. The markers that a
    /// ChLinkLock adds to its bodies are frames of the joint here, so they are not listed.
    pub fn show_hierarchy(&mut self, level: usize) -> String {
        let (links, others) = (self.links(), self.other_items());
        let tabs = "  ".repeat(level.min(64));
        let mut out = String::new();
        let mut line = |text: std::fmt::Arguments| {
            // Writing to a String does not fail.
            let _ = writeln!(out, "{text}");
        };
        let label = |info: &ObjectInfo| format!("{} {}", info.identifier(), info.name());
        let bodies = self.body_list();
        line(format_args!(
            "\n{tabs}List of the {} added rigid bodies:",
            bodies.len()
        ));
        for id in bodies {
            let body = &self.bodies[id];
            line(format_args!(
                "{tabs}  BODY:       {} {}",
                body.identifier(),
                body.name()
            ));
            for marker in self.markers.iter().flatten().filter(|m| m.body() == id) {
                line(format_args!("{tabs}    MARKER:   {}", label(marker.info())));
            }
            for force in self.forces.iter().flatten().filter(|f| f.body() == id) {
                line(format_args!("{tabs}    FORCE:    {}", label(force.info())));
            }
        }
        let shafts = self.shaft_ids();
        line(format_args!(
            "\n{tabs}List of the {} added shafts:",
            shafts.len()
        ));
        for info in shafts.into_iter().filter_map(|i| self.shaft_info(i)) {
            line(format_args!("{tabs}  SHAFT:      {}", label(info)));
        }
        line(format_args!(
            "\n{tabs}List of the {} added links:",
            links.len()
        ));
        for item in links {
            let kind = match item {
                Item::Spring(_) => "Spring",
                Item::Torsion(_) => "Torsion",
                Item::MeshLink(_) => "MeshLink",
                _ => "Joint",
            };
            line(format_args!(
                "{tabs}  LINK:       {} [{kind}]",
                label(
                    self.items
                        .identities()
                        .entry(Identity::Item(item))
                        .or_default()
                )
            ));
        }
        let meshes = self.mesh_ids();
        line(format_args!(
            "\n{tabs}List of the {} added meshes:",
            meshes.len()
        ));
        for info in meshes.into_iter().filter_map(|i| self.mesh_info(i)) {
            line(format_args!("{tabs}  MESH :      {}", label(info)));
        }
        line(format_args!(
            "\n{tabs}List of other {} added physic items:",
            others.len()
        ));
        for item in others {
            let kind = match item {
                Item::External(i) if self.external_dae(i).is_some() => "ExternalDae",
                _ => "ExternalOde",
            };
            line(format_args!(
                "{tabs}  PHYSICS ITEM: {} [{kind}]",
                label(
                    self.items
                        .identities()
                        .entry(Identity::Item(item))
                        .or_default()
                )
            ));
        }
        line(format_args!(""));
        out
    }

    /// Set the callback that takes the place of an override of `ChSystem::CustomEndOfStep`: it gets the system after each
    /// accepted [Self::step], [Self::step_filtered], [Self::step_explicit], [Self::step_projected] and
    /// [Self::step_implicit_hydraulics], at the new time. None removes it. A step inside the callback does not call it again.
    /// Clones share it, and a checkpoint does not store it.
    pub fn set_end_of_step_callback(&mut self, callback: Option<EndOfStepCallback>) {
        self.items.end_of_step = callback;
        self.items.end_of_step_set = true;
    }

    /// `ChSystem::RegisterCustomCollisionCallback`: call `callback` in each [Self::step] and [Self::compute_collisions], in
    /// the order of registration, and add its contacts to those of the collision detection. The other steps named at
    /// [Self::set_end_of_step_callback] call it too, and the explicit, implicit and hydraulic ones, which solve no
    /// contacts, fail when it returns one. A step whose callback returns a contact that [Self::set_custom_contacts] refuses fails. Returns the handle for
    /// [Self::unregister_custom_collision_callback], or None with [MAX_COLLISION_CALLBACKS] callbacks.
    pub fn register_custom_collision_callback(
        &mut self,
        callback: CustomCollisionCallback,
    ) -> Option<u32> {
        if self.items.collision.len() >= MAX_COLLISION_CALLBACKS {
            return None;
        }
        let id = self.items.next_callback;
        self.items.next_callback = id.checked_add(1)?;
        self.items.collision.push((id, callback));
        Some(id)
    }

    /// `ChSystem::UnregisterCustomCollisionCallback`. False for an unknown handle.
    pub fn unregister_custom_collision_callback(&mut self, id: u32) -> bool {
        let before = self.items.collision.len();
        self.items.collision.retain(|(i, _)| *i != id);
        self.items.collision.len() < before
    }

    /// The contacts of the callbacks at the current state.
    pub(super) fn callback_contacts(&self) -> Vec<Hit> {
        let callbacks = self.items.collision.iter();
        callbacks.flat_map(|(_, callback)| callback(self)).collect()
    }

    /// `ChSystem::ComputeCollisions`: detect the contacts at the current poses without a step, as [Self::contacts], and
    /// return their number with those of [Self::set_custom_contacts] and of the registered callbacks.
    pub fn compute_collisions(&mut self) -> Result<usize, super::Error> {
        let custom = self.callback_contacts().len() + self.custom_contacts().len();
        Ok(self.contacts()?.len() + custom)
    }

    /// Run `step` between the hooks of ChSystem::AdvanceDynamics.
    pub(crate) fn with_step_hooks<T>(
        &mut self,
        step: impl FnOnce(&mut Self) -> Result<T, super::Error>,
    ) -> Result<T, super::Error> {
        let hooks = self.begin_step_hooks()?;
        let report = step(self);
        self.end_step_hooks(hooks, report, false)
    }

    /// The part of [Self::with_step_hooks] before the step. An error leaves the system unchanged.
    pub(super) fn begin_step_hooks(&mut self) -> Result<StepHooks, super::Error> {
        if self.items.stepping {
            return Ok(StepHooks::Nested);
        }
        if let Err(refused) = self.flush_batch() {
            self.items.batch.insert(0, *refused);
            self.step_failure = None;
            return Err(super::Error::InvalidBody);
        }
        let pending = (!self.items.collision.is_empty()).then(|| self.custom_hits.clone());
        if let Some(pending) = &pending {
            let mut all = pending.clone();
            all.extend(self.callback_contacts());
            if !self.accepts_custom_contacts(&all) {
                self.step_failure = None;
                return Err(super::Error::InvalidBody);
            }
            // The contacts of the callbacks follow the pending ones, which keep the materials of add_contact.
            self.custom_hits = all;
        }
        self.items.stepping = true;
        Ok(StepHooks::Outer(pending))
    }

    /// The part after the step with the result `report`; `cancelled` for a step without one.
    pub(super) fn end_step_hooks<T>(
        &mut self,
        hooks: StepHooks,
        report: Result<T, super::Error>,
        cancelled: bool,
    ) -> Result<T, super::Error> {
        let StepHooks::Outer(pending) = hooks else {
            return report;
        };
        self.items.stepping = false;
        if report.is_err() || cancelled {
            // The pending contacts stay as they were before the failed step.
            self.custom_hits = pending.unwrap_or(std::mem::take(&mut self.custom_hits));
            return report;
        }
        self.items.updated = Some(self.update_counts());
        if let Some(callback) = self.items.end_of_step.take() {
            self.items.end_of_step_set = false;
            callback(self);
            // The callback can set another one or none.
            if !self.items.end_of_step_set {
                self.items.end_of_step.get_or_insert(callback);
            }
        }
        report
    }

    fn update_counts(&self) -> [usize; 13] {
        let mut counts = [0; 13];
        counts[..9].copy_from_slice(&self.item_counts());
        counts[9] = self.shaft_ids().len();
        counts[10] = self.mesh_ids().len();
        counts[11] = self.external_ids().len();
        counts[12] = self.mesh_link_count();
        counts
    }

    /// `ChSystem::IsUpdated`: whether a step has updated the system and no item was added or removed since, without a call of
    /// [Self::force_update].
    pub fn is_updated(&self) -> bool {
        self.items.updated == Some(self.update_counts())
    }

    pub(super) fn mark_outdated(&mut self) {
        self.items.updated = None;
    }

    /// Step a copy for a trial of this system: the end of its step is not the end of a step of the system.
    pub(super) fn step_without_end(&mut self, dt: f64) -> Result<(), super::Error> {
        let callback = self.items.end_of_step.take();
        let result = self.step(dt);
        self.items.end_of_step = callback;
        result
    }

    /// `ChSystem::Update`: set the time of the system, and with it the markers and the forces that depend on it. All other
    /// values that a ChSystem updates here are computed when they are read. False, without a change, for a time
    /// or a law of a marker or force that is not finite.
    pub fn update(&mut self, time: f64) -> bool {
        time.is_finite()
            && self.marker_laws_hold(time)
            && self.update_forces(time)
            && self.update_markers(time)
            && self.set_time(time)
    }
}
