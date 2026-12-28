//! What a caller changes in the contacts of a [System] step: the `AddContactCallback` of `ChContactContainer`
//! (src/chrono/physics/ChContactContainer.h:70-91), the contacts of `AddContact` with their own materials, and the
//! stiff contacts of `ChSystemSMC::SetContactStiff`.
//!
//! Without a callback and without contact materials a step reads the coefficients of the bodies, as before. With them
//! it takes the composite material of each contact from here, in single precision as C++ does.
use super::{
    contact, contact_material as material,
    contact_material::{
        CompositeNsc, CompositeSmc, CompositionStrategy, ContactMaterial, ContactMaterialNsc,
        ContactMethod, DefaultComposition, SurfaceFriction,
    },
    smc, Body, Error, Hit, Nsc, SmcContact, System,
};
use crate::{
    joints::implicit::Stiffness,
    loads::ImplicitTerms,
    multicore_contact::contacts::{AddContactCallback, Surface},
};
use std::sync::Arc;

/// Largest number of custom contacts of a step.
pub(super) const MAX_CUSTOM_CONTACTS: usize = 16_384;

/// The composite material of one contact, `ChContactMaterialComposite`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Composite {
    /// `ChContactMaterialCompositeNSC`.
    Nsc(CompositeNsc),
    /// `ChContactMaterialCompositeSMC`.
    Smc(CompositeSmc),
}

impl Composite {
    /// NSC or SMC.
    pub fn method(&self) -> ContactMethod {
        match self {
            Self::Nsc(_) => ContactMethod::Nsc,
            Self::Smc(_) => ContactMethod::Smc,
        }
    }

    fn valid(&self) -> bool {
        match self {
            Self::Nsc(m) => ContactMaterialNsc::accepts(m),
            Self::Smc(m) => material::ContactMaterialSmc::accepts(m),
        }
    }

    fn rolling(&self) -> bool {
        matches!(self, Self::Nsc(m) if m.rolling_friction > 0. || m.spinning_friction > 0.)
    }
}

/// The hooks of a system and what they gave for the contacts of the present step.
#[derive(Clone, Debug, Default)]
pub(super) struct ContactHooks {
    callback: Option<AddContactCallback<Composite, Hit>>,
    /// The materials of the first custom contacts of the next step; contacts beyond the list have those of their bodies.
    pub(super) materials: Vec<Option<[ContactMaterial; 2]>>,
    /// One composite for each hit of the step, or none without hooks.
    composites: Vec<Composite>,
    /// The rows of each contact of the last accepted step.
    rows: Vec<usize>,
    stiff: bool,
    laws: Option<Laws>,
}

/// A strategy of [System::set_material_composition_strategy].
#[derive(Clone)]
struct Laws(Arc<dyn CompositionStrategy + Send + Sync>);

impl std::fmt::Debug for Laws {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("CompositionStrategy")
    }
}

impl ContactHooks {
    pub(super) fn smc(&self, index: usize) -> Option<&CompositeSmc> {
        match self.composites.get(index) {
            Some(Composite::Smc(m)) => Some(m),
            _ => None,
        }
    }

    pub(super) fn composites(&self) -> &[Composite] {
        &self.composites
    }

    /// Take the callback and the stiffness flag of `old`, which ChSystem::Clear keeps.
    pub(super) fn keep_settings(&mut self, old: Self) {
        self.callback = old.callback;
        self.stiff = old.stiff;
        self.laws = old.laws;
    }
}

/// The `ChContactMaterialNSC` of a body: its coefficients, and those of the system where it has none.
fn nsc_material(body: &Body, system: Nsc) -> ContactMaterialNsc {
    let friction = body.material.friction.unwrap_or(system.friction) as f32;
    let c = body.compliance;
    ContactMaterialNsc {
        friction: SurfaceFriction {
            static_friction: friction,
            sliding_friction: friction,
            rolling_friction: body.resistance.rolling as f32,
            spinning_friction: body.resistance.spinning as f32,
            restitution: body.material.restitution.unwrap_or(system.restitution) as f32,
        },
        cohesion: body.cohesion_impulse as f32,
        dampingf: c.damping as f32,
        compliance: c.normal as f32,
        compliance_t: c.tangential as f32,
        compliance_rolling: c.rolling as f32,
        compliance_spinning: c.spinning as f32,
    }
}

impl System {
    /// `ChContactContainer::RegisterAddContactCallback`: `callback` may change the composite material of every contact
    /// of the next steps, detected or custom, except those with their own materials (`OnAddContact`). It runs in the
    /// order of the contacts, before the forces. A step whose callback gives a negative or non-finite value or a
    /// composite of the other contact method fails with [Error::InvalidBody] and the system unchanged. The linear
    /// penalty law has no composite material, so it calls nothing. A checkpoint does not hold the callback.
    pub fn register_add_contact_callback(
        &mut self,
        callback: Option<AddContactCallback<Composite, Hit>>,
    ) {
        self.contact_hooks.callback = callback;
    }

    /// `ChContactContainer::GetAddContactCallback`.
    pub fn add_contact_callback(&self) -> Option<&AddContactCallback<Composite, Hit>> {
        self.contact_hooks.callback.as_ref()
    }

    /// `ChSystem::SetMaterialCompositionStrategy`: the laws that combine the coefficients of two surfaces, for every contact
    /// of the next steps, in single precision; None for those of [DefaultComposition]. A step whose laws give a negative or
    /// non-finite value fails with [Error::InvalidBody] and the system unchanged. The linear penalty law has no composite
    /// material and reads no strategy. Clones share it, and a checkpoint does not hold it.
    pub fn set_material_composition_strategy(
        &mut self,
        strategy: Option<Arc<dyn CompositionStrategy + Send + Sync>>,
    ) {
        self.contact_hooks.laws = strategy.map(Laws);
    }

    /// `ChSystem::GetMaterialCompositionStrategy`.
    pub fn material_composition_strategy(&self) -> &dyn CompositionStrategy {
        match &self.contact_hooks.laws {
            Some(laws) => &*laws.0,
            None => &DefaultComposition,
        }
    }

    /// `ChSystemSMC::SetContactStiff`: whether the steps put the Jacobians of the Hertz, Hooke, Flores or physical
    /// contact forces in the system matrix, as M + dt R + dt² K. [super::CompiledQuirks::inert_contact_stiffness]
    /// replays the historical C++ behavior before #479, when this flag had no effect.
    pub fn set_contact_stiff(&mut self, stiff: bool) {
        self.contact_hooks.stiff = stiff;
    }

    /// `ChSystemSMC::IsContactStiff`.
    pub fn contact_stiff(&self) -> bool {
        self.contact_hooks.stiff
    }

    /// Whether the contacts have Jacobians: the flag acts on penalty contacts alone.
    pub(super) fn has_stiff_contacts(&self) -> bool {
        self.contact_stiff() && self.smc.is_some() && !self.compiled_quirks.inert_contact_stiffness
    }

    /// `ChContactContainer::AddContact`: one more contact for the next step, after those of
    /// [Self::set_custom_contacts]. With `materials`, these surfaces of A and B give the composite material and the
    /// callback does not see it; without them the materials of the bodies do. False, with nothing added, under the
    /// conditions of [Self::set_custom_contacts], for a removed body or a negative effective radius, and for an invalid
    /// material or one of another contact method.
    pub fn add_contact(&mut self, hit: Hit, materials: Option<[ContactMaterial; 2]>) -> bool {
        let known = hit.contactables(self).is_ok() && hit.valid_geometry();
        let refused = materials.is_some() && self.composite(&hit, materials).is_none();
        if !known || refused || self.custom_hits.len() >= MAX_CUSTOM_CONTACTS {
            return false;
        }
        if materials.is_some() {
            let own = &mut self.contact_hooks.materials;
            own.resize(self.custom_hits.len(), None);
            own.push(materials);
        }
        self.custom_hits.push(hit);
        true
    }

    /// The contacts that the callback of [Self::register_add_contact_callback] will see in the next step, with their
    /// composite materials before it: those of [Self::contacts], the custom ones without their own materials and those of
    /// the custom collision callbacks.
    /// Bodies that the step puts to sleep can remove some. Empty for the linear penalty law.
    pub fn contact_candidates(&mut self) -> Result<Vec<(Hit, Composite)>, Error> {
        self.contacts()?;
        if self.contact_method().is_none() {
            return Ok(Vec::new());
        }
        let own = &self.contact_hooks.materials;
        let custom = self.custom_hits.iter().enumerate();
        let custom = custom.filter(|(i, _)| own.get(*i).copied().flatten().is_none());
        let smc = self.smc.is_some();
        let called = self.callback_contacts();
        self.hits
            .iter()
            .chain(custom.map(|(_, hit)| hit))
            .chain(&called)
            .enumerate()
            .filter(|(_, hit)| !smc || hit.contact.depth < 0.)
            .map(|(i, hit)| {
                Some((
                    *hit,
                    self.body_composite(hit, self.sweep.material_children.get(i).copied())?,
                ))
            })
            .collect::<Option<_>>()
            .ok_or(Error::InvalidBody)
    }

    /// The composite material of the contact `hit`, as `ChContactContainerNSC::AddContact` and the SMC one make it: from
    /// `materials` for A and B, or from the materials of the two bodies and then the callback. None for an unknown
    /// body, a material of another method or not valid, a value of the callback that is refused, and with the linear
    /// penalty law.
    pub fn composite(
        &self,
        hit: &Hit,
        materials: Option<[ContactMaterial; 2]>,
    ) -> Option<Composite> {
        self.compose_hit(hit, materials, None)
    }

    fn compose_hit(
        &self,
        hit: &Hit,
        materials: Option<[ContactMaterial; 2]>,
        child: Option<u64>,
    ) -> Option<Composite> {
        let laws = self.material_composition_strategy();
        let method = self.contact_method()?;
        let checked = |composite: Composite| {
            let own = self.contact_hooks.laws.is_some();
            (!own || composite.valid()).then_some(composite)
        };
        match materials {
            None => {}
            Some([ContactMaterial::Nsc(a), ContactMaterial::Nsc(b)])
                if method == ContactMethod::Nsc =>
            {
                return checked(Composite::Nsc(CompositeNsc::new(laws, &a, &b)?));
            }
            Some([ContactMaterial::Smc(a), ContactMaterial::Smc(b)])
                if method == ContactMethod::Smc =>
            {
                return checked(Composite::Smc(CompositeSmc::new(laws, &a, &b)?));
            }
            Some(_) => return None,
        }
        let mut composite = checked(self.body_composite(hit, child)?)?;
        if let Some(callback) = &self.contact_hooks.callback {
            callback.call(hit, &mut composite);
            if composite.method() != method || !composite.valid() {
                return None;
            }
        }
        Some(composite)
    }

    /// The dispatcher stores compound pairs in ascending body order and a single compound's
    /// child in the low word. Witness order may differ, e.g. a capsule against a box.
    fn body_composite(&self, hit: &Hit, child: Option<u64>) -> Option<Composite> {
        let laws = self.material_composition_strategy();
        let [a, b] = [self.bodies.get(hit.a)?, self.bodies.get(hit.b)?];
        let key = child.unwrap_or_default();
        let low = key as u32 as usize;
        let high = (key >> 32) as usize;
        let indices = if a.has_child_slots() && b.has_child_slots() {
            if hit.a < hit.b {
                [high, low]
            } else {
                [low, high]
            }
        } else {
            [low, low]
        };
        let surface = |body: &Body, index: usize| {
            if let Some(list) = body
                .shapes
                .as_ref()
                .filter(|s| child.is_some() && s.mixed_materials())
            {
                return list.child_material(index);
            }
            Some(match self.contact_method()? {
                ContactMethod::Nsc => ContactMaterial::Nsc(nsc_material(body, self.nsc?)),
                ContactMethod::Smc => ContactMaterial::Smc(smc::Surface::from(body).material()),
            })
        };
        match (
            surface(a, indices[0])?,
            surface(b, indices[1])?,
            self.contact_method()?,
        ) {
            (ContactMaterial::Nsc(x), ContactMaterial::Nsc(y), ContactMethod::Nsc) => {
                Some(Composite::Nsc(CompositeNsc::new(laws, &x, &y)?))
            }
            (ContactMaterial::Smc(x), ContactMaterial::Smc(y), ContactMethod::Smc) => {
                Some(Composite::Smc(CompositeSmc::combine(laws, &x, &y)))
            }
            _ => None,
        }
    }

    /// Give each hit of the step its composite material when the system has hooks, and put the contacts with rolling
    /// rows last with or without hooks, as the two lists of ChContactContainerNSC do.
    pub(super) fn compose_contacts(&mut self) -> Result<(), Error> {
        self.contact_hooks.composites.clear();
        if self.contact_method() == Some(ContactMethod::Smc) {
            // ChContactContainerSMC::AddContact does nothing for separated shapes. Detection has dropped its own.
            super::retain_hits(&mut self.hits, &mut self.sweep.material_children, |hit| {
                hit.contact.depth < 0.
            });
        }
        let hooks = &self.contact_hooks;
        let own = hooks.materials.iter().any(Option::is_some);
        if (hooks.callback.is_none()
            && hooks.laws.is_none()
            && !own
            && self.sweep.material_children.is_empty())
            || self.contact_method().is_none()
        {
            if self.nsc.is_some() && !self.custom_hits.is_empty() {
                // Detection has sorted its own contacts; the custom ones follow them.
                let bodies = &self.next;
                self.hits.sort_by_key(|hit| contact::resisted(bodies, hit));
            }
            return Ok(());
        }
        // The custom contacts are the last ones, without those that the step dropped.
        let mut materials = vec![None; self.hits.len()];
        let mut end = self.hits.len();
        for (index, custom) in self.custom_hits.iter().enumerate().rev() {
            if end > 0 && self.hits[end - 1] == *custom {
                end -= 1;
                materials[end] = hooks.materials.get(index).copied().flatten();
            }
        }
        let mut composed = self
            .hits
            .iter()
            .zip(materials)
            .enumerate()
            .map(|(i, (hit, m))| {
                Some((
                    *hit,
                    self.compose_hit(hit, m, self.sweep.material_children.get(i).copied())?,
                ))
            })
            .collect::<Option<Vec<_>>>()
            .ok_or(Error::InvalidBody)?;
        composed.sort_by_key(|(_, m)| m.rolling());
        self.hits.clear();
        self.hits.extend(composed.iter().map(|(hit, _)| *hit));
        self.contact_hooks.composites = composed.into_iter().map(|(_, m)| m).collect();
        Ok(())
    }

    /// An accepted step: keep the number of rows of its contacts and drop the materials of its custom contacts.
    pub(super) fn commit_contact_hooks(&mut self) {
        let rows = |(index, hit): (usize, &Hit)| {
            let rolling = match self.contact_hooks.composites.get(index) {
                Some(composite) => composite.rolling(),
                None => contact::resisted(&self.next, hit),
            };
            match (self.nsc.is_some(), rolling) {
                (false, _) => 0,
                (true, false) => 3,
                (true, true) => 6,
            }
        };
        self.contact_hooks.rows = self.hits.iter().enumerate().map(rows).collect();
        self.contact_hooks.materials.clear();
    }

    /// The constraint rows of contact `index` of the last accepted step: 3, 6 with rolling or spinning friction, or 0
    /// for a penalty contact.
    pub(super) fn contact_rows(&self, index: usize) -> usize {
        self.contact_hooks.rows.get(index).copied().unwrap_or(0)
    }

    /// Add dt R + dt² K of the contacts of the step to `stiffness` when the contacts are stiff.
    pub(super) fn add_stiff_contacts(
        &self,
        bodies: &[Body],
        dt: f64,
        stiffness: &mut Stiffness,
    ) -> Option<()> {
        if !self.has_stiff_contacts() {
            return Some(());
        }
        for (index, hit) in self.hits.iter().enumerate() {
            if hit.contact.depth >= 0. {
                continue;
            }
            let composite = match self.contact_hooks.smc(index) {
                Some(composite) => *composite,
                None => smc::composite(
                    &DefaultComposition,
                    &(&self.bodies[hit.a]).into(),
                    &(&self.bodies[hit.b]).into(),
                ),
            };
            let mut contact = SmcContact::new(self, dt, *hit, &composite).ok()?;
            contact.load_krm(dt * dt, dt).ok()?;
            let block = contact.jacobian_krm()?.matrix;
            let mut terms = ImplicitTerms {
                matrix: [[0.; 12]; 12],
                momentum: [0.; 12],
            };
            for (row, values) in terms.matrix.iter_mut().zip(block.as_chunks::<12>().0) {
                *row = *values;
            }
            let fixed = [hit.a, hit.b].map(|id| bodies[id].fixed);
            stiffness.add([hit.a, hit.b], fixed, &terms);
        }
        Some(())
    }
}
