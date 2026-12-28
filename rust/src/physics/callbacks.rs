//! User callbacks act on the solver's copy of each contact. The detector
//! retains the unmodified manifold for the next collision pass.
use super::{Error, Hit, System};
use crate::geometry::Contact;
use std::sync::Arc;

/// Return false to reject all witnesses of the given pair of bodies.
pub type BroadphaseCallback = Arc<dyn Fn(usize, usize) -> bool + Send + Sync>;
/// Inspect or edit a witness with body IDs A and B. Return false to omit it.
pub type NarrowphaseCallback = Arc<dyn Fn(usize, usize, &mut Contact) -> bool + Send + Sync>;

#[derive(Default, Clone)]
pub(super) struct Callbacks {
    pub(super) proximity: Option<super::AddProximityCallback>,
    pair: Option<BroadphaseCallback>,
    point: Option<NarrowphaseCallback>,
}

impl std::fmt::Debug for Callbacks {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Callbacks")
            .field("proximity", &self.proximity.is_some())
            .field("pair", &self.pair.is_some())
            .field("point", &self.point.is_some())
            .finish()
    }
}

impl System {
    /// Register a pair filter for ordinary rigid steps. Pass None to remove
    /// it. The filter runs once per manifold, including empty slots in
    /// scalar coupled scenes. Compound pairs may have multiple slots.
    /// Callbacks are shared by clones and omitted from checkpoints.
    pub fn register_broadphase_callback(&mut self, callback: Option<BroadphaseCallback>) {
        self.callbacks.pair = callback;
    }

    /// The installed filter, if any.
    pub fn broadphase_callback(&self) -> Option<&BroadphaseCallback> {
        self.callbacks.pair.as_ref()
    }

    /// Register an editor for accepted pairs on ordinary rigid steps.
    /// Supply finite points and depth, a unit normal and a nonnegative
    /// finite effective radius. Negative depth means penetration. Invalid
    /// accepted edits reject the step. External callback effects persist.
    /// Pass None to remove it. Checkpoints do not store callbacks.
    pub fn register_narrowphase_callback(&mut self, callback: Option<NarrowphaseCallback>) {
        self.callbacks.point = callback;
    }

    /// The installed contact editor, if any.
    pub fn narrowphase_callback(&self) -> Option<&NarrowphaseCallback> {
        self.callbacks.point.as_ref()
    }
}

impl Hit {
    pub(crate) fn set_edited_contact(&mut self, c: Contact) -> bool {
        if c == self.contact {
            return true;
        }
        if !c.point_a.is_finite()
            || !c.point_b.is_finite()
            || !c.depth.is_finite()
            || !c.effective_radius.is_finite()
            || c.effective_radius < 0.
            || !c.normal.is_finite()
            || (c.normal.norm_squared() - 1.).abs() > 1e-10
        {
            return false;
        }
        self.contact = c;
        true
    }
}

impl Callbacks {
    pub(super) fn active(&self) -> bool {
        self.pair.is_some() || self.point.is_some()
    }

    pub(super) fn apply(
        &self,
        hits: &mut Vec<Hit>,
        slots: &[super::ContactManifold],
        children: &mut Vec<u64>,
    ) -> Result<(), Error> {
        if !self.active() {
            return Ok(());
        }
        let mut keep = vec![false; hits.len()];
        for slot in slots {
            if self.pair.as_ref().is_some_and(|f| !f(slot.a, slot.b)) {
                continue;
            }
            for (i, &index) in slot.indices.iter().enumerate() {
                if let Some(edit) = &self.point {
                    let mut oriented = slot.witness(hits, i).ok_or(Error::InvalidBody)?;
                    let mut c = oriented.contact;
                    if !edit(slot.a, slot.b, &mut c) {
                        continue;
                    }
                    if !oriented.set_edited_contact(c) {
                        return Err(Error::InvalidBody);
                    }
                    hits[index] = if hits[index].a == slot.a {
                        oriented
                    } else {
                        super::manifolds::flipped(oriented)
                    };
                }
                keep[index] = true;
            }
        }
        let mut keep = keep.into_iter();
        super::retain_hits(hits, children, |_| keep.next() == Some(true));
        Ok(())
    }
}
