// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! What a caller adds to the contacts of a multicore system:
//! `SetMaterialCompositionStrategy` of ChSystemMulticore, the
//! `AddContactCallback` of ChContactContainerMulticore and the contacts that
//! `AddContact` of ChContactContainerMulticoreNSC and
//! ChContactContainerMulticoreSMC takes from a custom collision callback.

use crate::collision::system::{RigidContact, StoredShape};
use crate::math::Vec3;
use crate::physics::contact_material::{
    CompositeNsc, CompositeSmc, CompositionLaws, CompositionStrategy, ContactMaterialNsc,
    ContactMaterialSmc,
};
use std::fmt;
use std::sync::Arc;

/// Most contacts that wait for the next step.
pub const MAX_ADDED_CONTACTS: usize = 65_536;

/// A surface material of a multicore system and its composite.
pub trait Surface: Copy {
    /// `ChContactMaterialCompositeNSC` or `ChContactMaterialCompositeSMC`.
    type Composite;
    /// True for finite coefficients in range.
    fn valid(&self) -> bool;
    /// The composite of two surfaces; `None` for invalid ones.
    fn combine(laws: &dyn CompositionStrategy, a: &Self, b: &Self) -> Option<Self::Composite>;
    /// True when every value of `composite` is finite and not negative.
    fn accepts(composite: &Self::Composite) -> bool;
}

impl Surface for ContactMaterialNsc {
    type Composite = CompositeNsc;
    fn valid(&self) -> bool {
        ContactMaterialNsc::valid(self)
    }
    fn combine(laws: &dyn CompositionStrategy, a: &Self, b: &Self) -> Option<CompositeNsc> {
        CompositeNsc::new(laws, a, b)
    }
    fn accepts(composite: &CompositeNsc) -> bool {
        composite.values().iter().all(|v| v.is_finite() && *v >= 0.)
    }
}

impl Surface for ContactMaterialSmc {
    type Composite = CompositeSmc;
    fn valid(&self) -> bool {
        ContactMaterialSmc::valid(self)
    }
    fn combine(laws: &dyn CompositionStrategy, a: &Self, b: &Self) -> Option<CompositeSmc> {
        CompositeSmc::new(laws, a, b)
    }
    fn accepts(composite: &CompositeSmc) -> bool {
        composite.values().iter().all(|v| v.is_finite() && *v >= 0.)
    }
}

type Handler<C, I> = dyn Fn(&I, &mut C) + Send + Sync;

/// `ChContactContainer::AddContactCallback`: called with every contact that
/// the collision system reports, in its order, and the composite material
/// of the contact, which it may change. `I` is the contact: [`RigidContact`] in a
/// multicore system, [`Hit`](crate::physics::Hit) in a rigid one.
pub struct AddContactCallback<C, I = RigidContact>(Arc<Handler<C, I>>);

impl<C, I> AddContactCallback<C, I> {
    /// Wrap `on_add_contact` (`OnAddContact`).
    pub fn new(on_add_contact: impl Fn(&I, &mut C) + Send + Sync + 'static) -> Self {
        Self(Arc::new(on_add_contact))
    }

    /// Give `contact` and its composite material to the callback.
    pub(crate) fn call(&self, contact: &I, composite: &mut C) {
        (self.0)(contact, composite);
    }
}

impl<C, I> Clone for AddContactCallback<C, I> {
    fn clone(&self) -> Self {
        Self(Arc::clone(&self.0))
    }
}

impl<C, I> fmt::Debug for AddContactCallback<C, I> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("AddContactCallback")
    }
}

impl<C: Default + 'static> AddContactCallback<C> {
    /// The callback in a system of the other contact method: it sees the
    /// contacts with an empty composite material and changes nothing. C++
    /// hands it the composite of the wrong type.
    pub(super) fn foreign<D>(self) -> AddContactCallback<D> {
        AddContactCallback::new(move |contact, _| (self.0)(contact, &mut C::default()))
    }
}

/// A contact container for `ChSystem::SetContactContainer` with the callback
/// registered in it. The contacts themselves are kept by the system, as the
/// C++ containers keep them in its data manager.
#[derive(Clone, Debug)]
pub enum ContactContainer {
    /// `ChContactContainerMulticoreNSC`.
    Nsc(Option<AddContactCallback<CompositeNsc>>),
    /// `ChContactContainerMulticoreSMC`.
    Smc(Option<AddContactCallback<CompositeSmc>>),
}

/// A contact for the next step that the collision system does not find
/// (`AddContact` from `OnCustomCollision`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AddedContact<M> {
    /// The bodies, the unit normal from the first to the second, the point
    /// on each (world frame, m), the signed distance and the effective
    /// radius (m). `shapes` are indices of stored shapes: they give the
    /// materials without `materials`, and with the MultiStep model of the
    /// smooth-contact system the contact history belongs to their pair.
    pub contact: RigidContact,
    /// The materials of the two bodies; `None` for those of the shapes.
    pub materials: Option<(M, M)>,
}

// The composition strategy, the callback and the contacts of the next step.
pub(super) struct ContactHooks<M: Surface> {
    strategy: Arc<dyn CompositionStrategy + Send + Sync>,
    pub(super) callback: Option<AddContactCallback<M::Composite>>,
    pub(super) added: Vec<AddedContact<M>>,
}

impl<M: Surface> Clone for ContactHooks<M> {
    fn clone(&self) -> Self {
        Self {
            strategy: Arc::clone(&self.strategy),
            callback: self.callback.clone(),
            added: self.added.clone(),
        }
    }
}

impl<M: Surface + fmt::Debug> fmt::Debug for ContactHooks<M> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.debug_struct("ContactHooks")
            .field("callback", &self.callback.is_some())
            .field("added", &self.added)
            .finish_non_exhaustive()
    }
}

impl<M: Surface> Default for ContactHooks<M> {
    fn default() -> Self {
        Self {
            strategy: Arc::new(CompositionLaws::default()),
            callback: None,
            added: Vec::new(),
        }
    }
}

impl<M: Surface> ContactHooks<M> {
    pub(super) fn set_strategy(&mut self, strategy: Arc<dyn CompositionStrategy + Send + Sync>) {
        self.strategy = strategy;
    }

    // AddContact: false with nothing added for bodies out of range or
    // equal, shapes or materials that do not exist, a normal that is not a
    // unit vector, a value that is not finite or a radius not above zero.
    pub(super) fn add(
        &mut self,
        added: AddedContact<M>,
        bodies: usize,
        shapes: &[StoredShape],
    ) -> bool {
        let c = &added.contact;
        let (a, b) = c.bodies;
        let on_body = |shape: usize, body: usize| shapes.get(shape).is_some_and(|s| s.body == body);
        let n = c.normal;
        let length2 = n.x * n.x + n.y * n.y + n.z * n.z;
        let surfaces = match &added.materials {
            Some((m1, m2)) => m1.valid() && m2.valid(),
            None => on_body(c.shapes.0, a) && on_body(c.shapes.1, b),
        };
        let ok = self.added.len() < MAX_ADDED_CONTACTS
            && a < bodies
            && b < bodies
            && a != b
            && (length2 - 1.).abs() <= 1e-9
            && c.point_a.is_finite()
            && c.point_b.is_finite()
            && c.depth.is_finite()
            && c.effective_radius.is_finite()
            && c.effective_radius > 0.
            && surfaces;
        if ok {
            self.added.push(added);
        }
        ok
    }

    // The composite materials of the contacts of the collision system.
    pub(super) fn candidates(
        &self,
        contacts: Vec<RigidContact>,
        materials: &[M],
    ) -> Option<Vec<(RigidContact, M::Composite)>> {
        contacts
            .into_iter()
            .map(|c| {
                let (a, b) = (materials.get(c.shapes.0)?, materials.get(c.shapes.1)?);
                Some((c, M::combine(&*self.strategy, a, b)?))
            })
            .collect()
    }

    // ReportContacts, then the added contacts: the composite of every
    // contact. `reported` grows by the added contacts whose bodies are not
    // both inactive; with `ordered` (NSC) their lower body comes first.
    // `positions` gives the points of the callback the compiled offset (see
    // `SystemNsc::register_add_contact_callback`).
    pub(super) fn composites(
        &self,
        reported: &mut Vec<RigidContact>,
        materials: &[M],
        active: &[bool],
        ordered: bool,
        positions: Option<&dyn Fn(usize) -> Vec3>,
    ) -> Option<Vec<M::Composite>> {
        let laws: &dyn CompositionStrategy = &*self.strategy;
        let of_shapes =
            |c: &RigidContact| Some((*materials.get(c.shapes.0)?, *materials.get(c.shapes.1)?));
        let mut out = Vec::with_capacity(reported.len() + self.added.len());
        for c in reported.iter() {
            let (m1, m2) = of_shapes(c)?;
            let mut composite = M::combine(laws, &m1, &m2)?;
            if let Some(callback) = &self.callback {
                let mut info = *c;
                if let Some(at) = positions {
                    info.point_a += at(c.bodies.0);
                    info.point_b += at(c.bodies.1);
                }
                (callback.0)(&info, &mut composite);
                if !M::accepts(&composite) {
                    return None;
                }
            }
            out.push(composite);
        }
        for added in &self.added {
            let mut c = added.contact;
            if !*active.get(c.bodies.0)? && !*active.get(c.bodies.1)? {
                continue;
            }
            let (m1, m2) = match added.materials {
                Some(pair) => pair,
                None => of_shapes(&c)?,
            };
            if ordered && c.bodies.0 > c.bodies.1 {
                // ChCollisionInfo(cinfo, true).
                c = RigidContact {
                    bodies: (c.bodies.1, c.bodies.0),
                    shapes: (c.shapes.1, c.shapes.0),
                    normal: Vec3::new(-c.normal.x, -c.normal.y, -c.normal.z),
                    point_a: c.point_b,
                    point_b: c.point_a,
                    ..c
                };
            }
            out.push(M::combine(laws, &m1, &m2)?);
            reported.push(c);
        }
        Some(out)
    }
}
