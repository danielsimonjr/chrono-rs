//! User callbacks act on the solver's copy of each contact. The detector
//! retains the unmodified manifold for the next collision pass.
use super::{Error, Hit, System};
use crate::geometry::Contact;
use std::{collections::BTreeMap, sync::Arc};

/// Return false to reject all witnesses of the given pair of bodies.
pub type BroadphaseCallback = Arc<dyn Fn(usize, usize) -> bool + Send + Sync>;
/// Inspect or edit a witness with body IDs A and B. Return false to omit it.
pub type NarrowphaseCallback = Arc<dyn Fn(usize, usize, &mut Contact) -> bool + Send + Sync>;

#[derive(Default, Clone)]
pub(super) struct Callbacks {
    pair: Option<BroadphaseCallback>,
    point: Option<NarrowphaseCallback>,
}

impl std::fmt::Debug for Callbacks {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Callbacks")
            .field("pair", &self.pair.is_some())
            .field("point", &self.point.is_some())
            .finish()
    }
}

impl System {
    /// Register a pair filter for ordinary rigid steps. Pass None to remove
    /// it. The filter runs at the first witness for each contacting pair.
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
    pub(super) fn apply(&self, hits: &mut Vec<Hit>) -> Result<(), Error> {
        if self.pair.is_none() && self.point.is_none() {
            return Ok(());
        }
        let mut decisions = BTreeMap::new();
        let mut valid = true;
        hits.retain_mut(|hit| {
            if !valid {
                return false;
            }
            let (a, b) = (hit.a, hit.b);
            if let Some(filter) = &self.pair {
                if !*decisions
                    .entry((a.min(b), a.max(b)))
                    .or_insert_with(|| filter(a, b))
                {
                    return false;
                }
            }
            if let Some(edit) = &self.point {
                let mut contact = hit.contact;
                if !edit(a, b, &mut contact) {
                    return false;
                }
                valid = hit.set_edited_contact(contact);
            }
            valid
        });
        if valid {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }
}
