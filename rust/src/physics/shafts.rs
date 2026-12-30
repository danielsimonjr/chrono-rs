//! The shafts of a `ChSystem` (ChSystem.h and ChAssembly.h: `AddShaft`, `RemoveShaft`, `RemoveAllShafts`,
//! `GetShafts`, `SearchShaft` and the shaft counts) with the shaft links (`ChShaftsCouple` items that `AddLink`
//! takes) and the shaft-to-body constraints (`ChShaftBodyRotation`, `ChShaftBodyTranslation`, the gearboxes and the
//! driveline motors that `Add` takes).
//!
//! A system with shafts steps bodies and shafts in one solve: [System::step] hands the train to
//! [crate::coupled::Couplings::step], the solver that joins the velocity rows of the shafts, of their links and of
//! the shaft-to-body constraints to the rigid rows. Without a shaft-to-body constraint the two parts share no row and
//! advance in the same step, each with its own rows. A removed shaft keeps its index, as a removed body does; an
//! index never names another shaft. Angles in rad, speeds in rad/s, inertia in kg m², torques in N m (or the linear
//! units of a translation constraint).
use super::{object::ObjectInfo, Error, System};
use crate::{
    archive::{Reader, Writer},
    coupled::{Coupling, Couplings},
    shaft::{self, checkpoint::Train, Link, Shaft},
};
use std::collections::{BTreeMap, BTreeSet};

/// Maximum combined number of items added through the System shaft operations.
pub const MAX_SHAFT_ITEMS: usize = 4096;

/// The shaft train of a [System]: the shafts with their names, the links between shafts and the constraints between
/// shafts and bodies.
#[derive(Debug, Default)]
pub struct ShaftItems {
    train: Train,
    couplings: Couplings,
    info: Vec<ObjectInfo>,
    removed: BTreeSet<usize>,
    // Only edited shafts with a cached load need an override until the next update.
    held_torsion: BTreeMap<usize, f64>,
    error: Option<shaft::Error>,
    /// Only a train originating from the standalone ABI survives a rigid-world reset.
    #[cfg(target_arch = "wasm32")]
    standalone: bool,
}

impl Clone for ShaftItems {
    /// A state snapshot: the shafts keep their identity, as the bodies of a cloned system do.
    fn clone(&self) -> Self {
        Self {
            train: self.train.clone(),
            couplings: self.couplings.clone(),
            info: self.info.iter().map(ObjectInfo::snapshot).collect(),
            removed: self.removed.clone(),
            held_torsion: self.held_torsion.clone(),
            error: self.error,
            #[cfg(target_arch = "wasm32")]
            standalone: self.standalone,
        }
    }
}

impl ShaftItems {
    /// The standalone train ABI predates the System operations and allows larger
    /// trains. They must also be restartable by the native checkpoint reader.
    pub(crate) const MAX_TRAIN_ITEMS: usize = 1 << 16;

    // ChShaft::SetPos, SetPosDt and ForceToRest leave the stored spring
    // torque alone. Keep the first value across repeated edits of either end.
    fn hold_torsion(&mut self, edited: Option<usize>) {
        for (i, link) in self
            .train
            .links
            .iter()
            .enumerate()
            .take(self.train.reactions.len())
        {
            let Link::TorsionLoad { a, b, .. } = *link else {
                continue;
            };
            if edited.is_some_and(|id| id != a && id != b) {
                continue;
            }
            if let Some(state) = link.torsion_state(&self.train.shafts) {
                self.held_torsion.entry(i).or_insert(state.torque);
            }
        }
    }

    fn count(&self) -> usize {
        let t = &self.train;
        t.shafts.len()
            + t.links.len()
            + t.converters.len()
            + t.engines.len()
            + t.transmissions.len()
            + self.couplings.links.len()
    }

    /// The shafts that the link `id` of the train joins.
    fn link_shafts(&self, id: usize) -> Vec<usize> {
        let t = &self.train;
        match t.links.get(id) {
            Some(Link::DrivenMotor(_)) => t
                .driven_motor_state(id)
                .map_or(Vec::new(), |s| s.shafts.to_vec()),
            Some(Link::PhasedGear(_)) => t
                .phased_gear_state(id)
                .map_or(Vec::new(), |s| s.shafts.to_vec()),
            Some(Link::PhasedPlanetary(_)) => t
                .phased_planetary_state(id)
                .map_or(Vec::new(), |s| s.shafts.to_vec()),
            Some(Link::Planetary { a, b, c, .. }) => vec![*a, *b, *c],
            Some(
                Link::Motor { a, b, .. }
                | Link::Gear { a, b, .. }
                | Link::TorsionLoad { a, b, .. }
                | Link::Torsion { a, b, .. }
                | Link::CompliantGear { a, b, .. }
                | Link::Freewheel { a, b, .. }
                | Link::ControlledClutch { a, b, .. }
                | Link::Clutch { a, b, .. },
            ) => vec![*a, *b],
            None => Vec::new(),
        }
    }

    fn references(&self, matches: impl Fn(usize) -> bool) -> bool {
        let t = &self.train;
        (0..t.links.len()).any(|i| self.link_shafts(i).into_iter().any(&matches))
            || t.converters
                .iter()
                .any(|c| c.shafts.into_iter().any(&matches))
            || t.engines.iter().any(|e| e.shafts.into_iter().any(&matches))
            || t.transmissions
                .iter()
                .any(|g| g.shafts.into_iter().any(&matches))
            || self.couplings.links.iter().any(|c| match *c {
                Coupling::Rotation { shaft, .. } | Coupling::Translation { shaft, .. } => {
                    matches(shaft)
                }
                Coupling::Gearbox { a, b, .. } => matches(a) || matches(b),
                Coupling::Driveline(inner) => matches(inner.shaft),
            })
    }

    pub(super) fn uses_body(&self, id: usize) -> bool {
        self.couplings.links.iter().any(|c| match *c {
            Coupling::Rotation { body, .. }
            | Coupling::Translation { body, .. }
            | Coupling::Gearbox { body, .. } => body == id,
            Coupling::Driveline(inner) => inner.bodies.contains(&id),
        })
    }

    /// The checkpoint record: the train with its links and reactions, the removed shafts, and the names and tags of
    /// the shafts that set them. None for a state that does not restore.
    pub(super) fn write(&self, w: &mut Writer, world: &System) -> Option<()> {
        self.couplings.write(w, world, &self.train)?;
        w.usize(self.removed.len())?;
        for &id in &self.removed {
            w.usize(id)?;
        }
        let set = |i: &&ObjectInfo| i.has_name() || i.tag() != -1;
        w.usize(self.info.iter().filter(set).count())?;
        for (id, info) in self.info.iter().enumerate().filter(|(_, i)| set(i)) {
            w.usize(id)?;
            w.i64(info.tag().into())?;
            w.bool(info.has_name())?;
            if info.has_name() {
                w.bytes(info.name().as_bytes())?;
            }
        }
        Some(())
    }

    /// Read [Self::write] for the bodies of `world`. Each shaft gets a new identifier, as a restored body does.
    pub(super) fn read(r: &mut Reader<'_>, world: &System) -> Option<Self> {
        let (couplings, train) = Couplings::read(r, world)?;
        let shafts = train.shafts.len();
        let mut items = Self {
            train,
            couplings,
            ..Self::default()
        };
        if shafts == 0 || items.count() > Self::MAX_TRAIN_ITEMS {
            return None;
        }
        items.info.resize_with(shafts, ObjectInfo::new);
        for _ in 0..r.count(4)? {
            let id = r.usize()?;
            let ordered = items.removed.last().is_none_or(|&last| last < id);
            let shaft = items.train.shafts.get(id)?;
            (ordered && shaft.fixed && shaft.speed == 0. && shaft.torque == 0.).then_some(())?;
            items.removed.insert(id);
        }
        // A large legacy train may have many reserved indices. Check all
        // references once rather than rescanning every link for every index.
        if !items.removed.is_empty() && items.references(|id| items.removed.contains(&id)) {
            return None;
        }
        let mut next = 0;
        for _ in 0..r.count(4 + 8 + 1)? {
            let id = r.usize()?;
            (id >= next && id < shafts).then_some(())?;
            next = id + 1;
            let tag = i32::try_from(r.i64()?).ok()?;
            let named = r.bool()?;
            (named || tag != -1).then_some(())?;
            items.info[id].set_tag(tag);
            if named {
                let name = std::str::from_utf8(r.bytes()?).ok()?;
                items.info[id].set_name(name).then_some(())?;
            }
        }
        let used = items.couplings.links.iter();
        used.clone()
            .all(|link| !world.coupling_uses_removed_body(link))
            .then_some(items)
    }

    fn live(&self, id: usize) -> bool {
        id < self.train.shafts.len() && !self.removed.contains(&id)
    }
}

/// Map the error of the coupled step to the error of the system step: the cause stays in [System::shaft_step_error].
fn world_error(e: shaft::Error) -> Error {
    match e {
        shaft::Error::World(e) => e,
        shaft::Error::InvalidStep => Error::InvalidStep,
        _ => Error::ConstraintFailure,
    }
}

impl System {
    /// The existing vehicle builders and the coupled solver take disjoint
    /// inputs. Detach the items for just this call, as in step_with_shafts, so
    /// a nested rigid step or world clone cannot advance or copy a second train.
    /// Builders only append shafts. Existing indices, names and removals stay
    /// attached to the original items and new vehicle shafts gain object IDs.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn with_shaft_parts<R>(
        &mut self,
        f: impl FnOnce(&mut Self, &mut Train, &mut Couplings) -> R,
    ) -> R {
        let mut items = self.shafts.take().unwrap_or_else(|| {
            Box::new(ShaftItems {
                standalone: self.bodies().is_empty(),
                ..ShaftItems::default()
            })
        });
        let result = f(self, &mut items.train, &mut items.couplings);
        if !items.train.shafts.is_empty() {
            items
                .info
                .resize_with(items.train.shafts.len(), ObjectInfo::new);
            self.shafts = Some(items);
        }
        result
    }

    /// Migrate an already decoded legacy train. A second train in a nested
    /// world record is ambiguous and must never overwrite the first one.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn import_train(&mut self, train: Train, couplings: Couplings) -> Option<()> {
        let mut items = ShaftItems {
            train,
            couplings,
            ..ShaftItems::default()
        };
        if self.shafts.is_some()
            || items.count() > ShaftItems::MAX_TRAIN_ITEMS
            || items
                .couplings
                .links
                .iter()
                .any(|c| self.coupling_uses_removed_body(c))
        {
            return None;
        }
        if !items.train.shafts.is_empty() {
            items
                .info
                .resize_with(items.train.shafts.len(), ObjectInfo::new);
            self.shafts = Some(Box::new(items));
        }
        Some(())
    }

    /// A kind-3 save belongs to the standalone factory.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn mark_standalone_train(&mut self) {
        if let Some(items) = self.shafts.as_deref_mut() {
            items.standalone = true;
        }
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn train_has_room(&self) -> bool {
        self.shafts
            .as_ref()
            .is_none_or(|s| s.count() < ShaftItems::MAX_TRAIN_ITEMS)
    }

    /// A legacy standalone train survives reset of the unrelated rigid world.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn carry_standalone_train(&mut self, previous: &mut Self) {
        if self.shafts.is_none()
            && previous.bodies().is_empty()
            && previous
                .shafts
                .as_ref()
                .is_some_and(|s| s.standalone && s.couplings.links.is_empty())
        {
            self.shafts = previous.shafts.take();
        }
    }

    fn shaft_items(&mut self) -> &mut ShaftItems {
        self.shafts.get_or_insert_with(Box::default)
    }

    fn has_room(&self) -> bool {
        self.shafts
            .as_ref()
            .is_none_or(|s| s.count() < MAX_SHAFT_ITEMS)
    }

    /// `ChSystem::AddShaft`: add a shaft and return its index. Its name is the default `_obj_<identifier>` of a new
    /// `ChObj`. None, with the system unchanged, for an invalid shaft (inertia not positive, a value not finite) or a
    /// system that holds [MAX_SHAFT_ITEMS] shaft items.
    pub fn add_shaft(&mut self, shaft: Shaft) -> Option<usize> {
        if !shaft.valid() || !self.has_room() {
            return None;
        }
        let items = self.shaft_items();
        #[cfg(target_arch = "wasm32")]
        {
            items.standalone = false;
        }
        items.train.shafts.push(shaft);
        items.info.push(ObjectInfo::new());
        Some(items.train.shafts.len() - 1)
    }

    /// `ChSystem::AddLink` with a `ChShaftsCouple`: add a link between shafts of this system and return its index in
    /// [System::shaft_train]. None, with the system unchanged, for a link that names a missing or removed shaft or
    /// holds an invalid parameter.
    pub fn add_shaft_link(&mut self, link: Link) -> Option<usize> {
        let items = self.shafts.as_deref()?;
        if !self.has_room() || !shaft::checkpoint::valid(link, items.train.shafts.len()) {
            return None;
        }
        let items = self.shaft_items();
        items.train.links.push(link);
        let id = items.train.links.len() - 1;
        if items
            .link_shafts(id)
            .iter()
            .any(|&s| items.removed.contains(&s))
        {
            items.train.links.pop();
            return None;
        }
        Some(id)
    }

    /// `ChSystem::Add` with a `ChShaftBodyRotation`, `ChShaftBodyTranslation` or a shafts gearbox: add a constraint
    /// between a shaft and a body of this system and return its index. None, with the system unchanged, for a
    /// constraint that names a missing or removed shaft or body, or that [Couplings::add] refuses.
    pub fn add_shaft_coupling(&mut self, link: Coupling) -> Option<usize> {
        if !self.has_room() {
            return None;
        }
        let mut items = self.shafts.take()?;
        let id = items.couplings.add(link, self, &items.train);
        if let Some(id) = id {
            let removed = items.uses_shaft_removed(id)
                || self.coupling_uses_removed_body(&items.couplings.links[id]);
            if removed {
                items.couplings.links.pop();
                self.shafts = Some(items);
                return None;
            }
        }
        self.shafts = Some(items);
        id
    }

    fn coupling_uses_removed_body(&self, link: &Coupling) -> bool {
        let bodies = match *link {
            Coupling::Rotation { body, .. }
            | Coupling::Translation { body, .. }
            | Coupling::Gearbox { body, .. } => {
                vec![body]
            }
            Coupling::Driveline(inner) => inner.bodies.to_vec(),
        };
        bodies.iter().any(|&b| self.body(b).is_none())
    }

    /// `ChShaft` `id` of this system, or None for a missing or removed shaft.
    pub fn shaft(&self, id: usize) -> Option<&Shaft> {
        let items = self.shafts.as_deref()?;
        items.live(id).then(|| &items.train.shafts[id])
    }

    /// Change shaft `id` (its angle, speed, applied torque, inertia or fixed flag). A shaft that is no longer valid
    /// is refused, with the old one kept. False for a missing or removed shaft.
    pub fn set_shaft(&mut self, id: usize, shaft: Shaft) -> bool {
        let cached = self.current_held_loads().is_some();
        let Some(items) = self.shafts.as_deref_mut() else {
            return false;
        };
        if !items.live(id) || !shaft.valid() {
            return false;
        }
        let old = items.train.shafts[id];
        if cached && (old.angle != shaft.angle || old.speed != shaft.speed) {
            items.hold_torsion(Some(id));
        }
        items.train.shafts[id] = shaft;
        true
    }

    /// `ChSystem::GetShafts`: the indices of the shafts that were not removed, in the order they were added.
    pub fn shaft_ids(&self) -> Vec<usize> {
        self.shafts.as_deref().map_or(Vec::new(), |items| {
            (0..items.train.shafts.len())
                .filter(|&i| items.live(i))
                .collect()
        })
    }

    /// The `ChObj` identity of shaft `id`: its name, tag and identifier.
    pub fn shaft_info(&self, id: usize) -> Option<&ObjectInfo> {
        let items = self.shafts.as_deref()?;
        items.live(id).then(|| &items.info[id])
    }

    /// `ChObj::SetName` of shaft `id`. False for a missing shaft or a name longer than [super::object::MAX_NAME].
    pub fn set_shaft_name(&mut self, id: usize, name: &str) -> bool {
        let Some(items) = self.shafts.as_deref_mut() else {
            return false;
        };
        items.live(id) && items.info[id].set_name(name)
    }

    /// `ChSystem::SearchShaft`: the first shaft with this name, or None.
    pub fn search_shaft(&self, name: &str) -> Option<usize> {
        let items = self.shafts.as_deref()?;
        (0..items.train.shafts.len()).find(|&i| items.live(i) && items.info[i].name() == name)
    }

    /// The train of the system shafts with its links, for the state queries of the shaft items
    /// ([Train::driven_motor_state] and the others). None without a shaft.
    pub fn shaft_train(&self) -> Option<&Train> {
        self.shafts.as_deref().map(|items| &items.train)
    }

    // ChShaftsTorque starts at zero. After Update it exposes the end-state
    // torque, while Train::reactions keeps the torque used during the solve.
    pub(super) fn shaft_spring_output(&self, id: usize) -> Option<f64> {
        let items = self.shafts.as_deref()?;
        if id >= items.train.reactions.len() {
            return Some(0.);
        }
        if self.current_held_loads().is_some() {
            if let Some(&torque) = items.held_torsion.get(&id) {
                return Some(torque);
            }
        }
        Some(items.train.torque_state(id)?.reactions[0])
    }

    /// The shaft-to-body constraints with their last reactions (torque or force on the shaft).
    pub fn shaft_couplings(&self) -> Option<&Couplings> {
        self.shafts.as_deref().map(|items| &items.couplings)
    }

    /// The cause of the last failed step of a system with shafts, as the shaft solver names it.
    pub fn shaft_step_error(&self) -> Option<shaft::Error> {
        self.shafts.as_deref().and_then(|items| items.error)
    }

    /// `ChSystem::RemoveShaft`. The index stays reserved and the shaft leaves the counts, the search and the step.
    /// False, with the system unchanged, for a missing or removed shaft and for a shaft that a link, an engine, a
    /// converter, a transmission or a shaft-to-body constraint uses: the C++ leaves such a link with a dangling
    /// shaft.
    pub fn remove_shaft(&mut self, id: usize) -> bool {
        let Some(items) = self.shafts.as_deref_mut() else {
            return false;
        };
        if !items.live(id) || items.references(|i| i == id) {
            return false;
        }
        items.removed.insert(id);
        items.train.motion.remove(&id);
        // A removed shaft stays in the train at rest: it has no row and changes nothing else.
        let s = &mut items.train.shafts[id];
        s.fixed = true;
        s.speed = 0.;
        s.torque = 0.;
        self.force_update();
        true
    }

    /// `ChAssembly::ForceToRest`: every body (`ChBody::ForceToRest`) and every shaft of the system (`ChShaft::ForceToRest`:
    /// speed and acceleration zero) and every mesh (`ChMesh::ForceToRest`) at rest at the same pose. Links, markers and forces hold no state of their own to
    /// clear. Loads stay.
    pub fn force_to_rest_all(&mut self) {
        for body in self.bodies.iter_mut().filter(|b| !b.removed) {
            body.force_to_rest();
        }
        let cached = self.current_held_loads().is_some();
        if let Some(items) = self.shafts.as_mut() {
            if cached {
                items.hold_torsion(None);
            }
            for shaft in &mut items.train.shafts {
                shaft.speed = 0.;
            }
            for motion in items.train.motion.values_mut() {
                motion.acceleration = 0.;
            }
        }
        self.force_meshes_to_rest();
    }

    /// `ChSystem::RemoveAllShafts`: remove every shaft, with the links between shafts and the shaft-to-body
    /// constraints, which the C++ would leave without their shafts. Returns the number of shafts removed.
    pub fn remove_all_shafts(&mut self) -> usize {
        self.force_update();
        self.shafts
            .take()
            .map_or(0, |items| items.train.shafts.len() - items.removed.len())
    }

    pub(super) fn uses_body_in_shafts(&self, id: usize) -> bool {
        self.shafts
            .as_deref()
            .is_some_and(|items| items.uses_body(id))
    }

    /// The shaft counts of ChAssembly::Setup: fixed shafts, then the others (the shafts of the port do not sleep).
    pub(super) fn live_shaft_counts(&self) -> (usize, usize) {
        self.shafts.as_deref().map_or((0, 0), |items| {
            let ids = (0..items.train.shafts.len()).filter(|&i| items.live(i));
            ids.fold((0, 0), |(active, fixed), i| {
                if items.train.shafts[i].fixed {
                    (active, fixed + 1)
                } else {
                    (active + 1, fixed)
                }
            })
        })
    }

    /// One step of a system with shafts: the coupled solve of [Couplings::step]. The system, the shafts and the
    /// reactions stay as they were when it fails. The explicit and implicit timestepper types are refused with
    /// [Error::InvalidEnvironment], as the coupled solve runs the default linearized Euler step.
    pub(super) fn step_with_shafts(&mut self, dt: f64) -> Result<(), Error> {
        if self.timestepper != crate::timestepper::Type::EulerImplicitLinearized {
            self.step_failure = None;
            return Err(Error::InvalidEnvironment);
        }
        let Some(mut items) = self.shafts.take() else {
            return self.step_with_loads(dt, |_| {});
        };
        let backup = (items.train.clone(), items.couplings.clone());
        // ChSystem scatters acceleration to every active ChShaft. Enable the
        // train's optional motion storage even when no controls were set,
        // including for shafts restored from an older system checkpoint.
        for id in 0..items.train.shafts.len() {
            if !items.removed.contains(&id) {
                items.train.motion.entry(id).or_default();
            }
        }
        // Reuse the equal-and-opposite applied torque path for one solve.
        // Restore the original links on both success and rollback.
        if self.current_held_loads().is_some() {
            for (&i, &target) in &items.held_torsion {
                if let Some(&Link::TorsionLoad { a, b, .. }) = items.train.links.get(i) {
                    items.train.links[i] = Link::Motor {
                        a,
                        b,
                        mode: shaft::MotorMode::Torque,
                        target,
                        limit: None,
                    };
                }
            }
        }
        let result = items.couplings.step(self, &mut items.train, dt);
        items.error = result.err();
        if result.is_err() {
            (items.train, items.couplings) = backup;
        } else {
            for i in std::mem::take(&mut items.held_torsion).into_keys() {
                if let (Some(link), Some(&original)) =
                    (items.train.links.get_mut(i), backup.0.links.get(i))
                {
                    *link = original;
                }
            }
        }
        self.shafts = Some(items);
        result.map_err(world_error)
    }
}

impl ShaftItems {
    fn uses_shaft_removed(&self, coupling: usize) -> bool {
        match self.couplings.links.get(coupling) {
            Some(Coupling::Rotation { shaft, .. } | Coupling::Translation { shaft, .. }) => {
                self.removed.contains(shaft)
            }
            Some(Coupling::Gearbox { a, b, .. }) => {
                self.removed.contains(a) || self.removed.contains(b)
            }
            Some(Coupling::Driveline(inner)) => self.removed.contains(&inner.shaft),
            None => false,
        }
    }
}
