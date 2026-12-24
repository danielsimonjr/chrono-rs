//! Structural edits of archived ChFseqNode lists.
use super::{definition_mut, Object, SequenceArchive};
use std::collections::{BTreeMap, BTreeSet};

const OPERANDS: [&str; 2] = ["m_first_fun", "m_second_fun"];

// Index owned definitions, replacing each occurrence with a reference.
// An operator can share its operand with another operator or a whole node.
fn detach(fx: &mut Object, defs: &mut BTreeMap<u32, Object>) -> Option<()> {
    if let Some(id) = fx.id("_object_ID") {
        for key in OPERANDS {
            if let Some(child) = fx.object_mut(key) {
                detach(child, defs)?;
            }
        }
        let reference = Object::archive_reference(fx.string("_type")?, id);
        defs.insert(id, std::mem::replace(fx, reference));
    }
    Some(())
}

// ChArchiveInJSON requires the definition before its references, and the
// version tag only on the first definition of each class. Traverse in C++
// read order, consuming each reachable definition once. Deleted nodes may
// leave unused definitions, which must disappear from the exported graph.
fn attach(
    fx: &mut Object,
    defs: &mut BTreeMap<u32, Object>,
    classes: &mut BTreeSet<String>,
) -> Option<()> {
    if let Some(mut definition) = defs.remove(&fx.id("_reference_ID")?) {
        let class = definition.string("_type")?.to_owned();
        definition.archive_version_zero(&class, classes.insert(class.clone()));
        for key in OPERANDS {
            if let Some(child) = definition.object_mut(key) {
                attach(child, defs, classes)?;
            }
        }
        *fx = definition;
    }
    Some(())
}

impl SequenceArchive {
    /// Insert an alias of a reachable function, including an operator operand.
    /// Use a zero-based index or the segment count to append. The three
    /// flags request value, slope and acceleration continuity. As in Chrono,
    /// insertion runs Setup. A rejected edit leaves the archive unchanged.
    pub fn insert_shared(
        &mut self,
        index: usize,
        id: u32,
        duration: f64,
        weight: f64,
        continuity: [bool; 3],
    ) -> bool {
        if index > self.ids.len() || !duration.is_finite() || duration <= 0. || !weight.is_finite()
        {
            return false;
        }
        self.splice(true, |nodes, defs| {
            let mut node = nodes.first()?.clone();
            *node.object_mut("fx")? =
                Object::archive_reference(defs.get(&id)?.string("_type")?, id);
            node.set_number("duration", duration)?;
            node.set_number("weight", weight)?;
            for (name, flag) in ["y_cont", "ydt_cont", "ydtdt_cont"]
                .into_iter()
                .zip(continuity)
            {
                node.set_boolean(name, flag)?;
            }
            nodes.insert(index, node);
            Some(())
        })
    }

    /// Remove a zero-based segment while keeping the sequence nonempty.
    /// Front and back use Chrono's RemoveFunct(0) and RemoveFunct(-1):
    /// both preserve remaining timing and offsets. Interior removal uses
    /// RemoveFunct(index + 1) and runs Setup.
    pub fn remove(&mut self, index: usize) -> bool {
        if index >= self.ids.len() || self.ids.len() == 1 {
            return false;
        }
        self.splice(index > 0 && index + 1 < self.ids.len(), |nodes, _| {
            nodes.remove(index);
            Some(())
        })
    }

    fn splice(
        &mut self,
        setup: bool,
        edit: impl FnOnce(&mut Vec<Object>, &BTreeMap<u32, Object>) -> Option<()>,
    ) -> bool {
        let mut root = self.root.clone();
        let stage = || {
            let nodes = definition_mut(&mut root)?.object_list_mut("m_functions")?;
            let mut defs = BTreeMap::new();
            for node in nodes.iter_mut() {
                detach(node.object_mut("fx")?, &mut defs)?;
            }
            edit(nodes, &defs)?;
            let mut classes = BTreeSet::new();
            for (i, node) in nodes.iter_mut().enumerate() {
                node.archive_version_zero("N6chrono10ChFseqNodeE", i == 0);
                attach(node.object_mut("fx")?, &mut defs, &mut classes)?;
            }
            // Promoting a nested definition can change archive depth. Apply
            // the same parser limits as reload before committing the edit.
            let candidate = Self::read(root, setup)?;
            Self::from_json(&candidate.to_json()?)
        };
        let Some(updated) = stage() else {
            return false;
        };
        *self = updated;
        true
    }
}
