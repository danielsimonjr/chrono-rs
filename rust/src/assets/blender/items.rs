//! Stable owner IDs replace ChBlender's shared pointers. The caller controls
//! membership explicitly, including bodies that outlive their simulation.
use super::BlenderExport;

/// Optional identifiers and shape filtering captured when exporting the scene.
#[derive(Clone, Copy, Debug, Default)]
pub struct BlenderItems<'a> {
    /// Prefix shared asset IDs to avoid collisions when merging processes.
    pub rank: Option<u32>,
    /// Empty for body_N names, otherwise one unique numeric tag per owner.
    pub tags: &'a [i32],
    /// Honor mesh visibility as of snapshot creation. By default even
    /// invisible shapes are included, matching ChBlender::ExportShapes.
    pub visible_only: bool,
}

impl BlenderExport {
    /// Include one owner on subsequent frames. Repeated additions are harmless.
    pub fn add(&mut self, owner: usize) -> bool {
        let Some(slot) = self.active.get_mut(owner) else {
            return false;
        };
        *slot = true;
        true
    }

    /// Suppress one owner, including updates to its mounted camera or light.
    pub fn remove(&mut self, owner: usize) -> bool {
        let Some(slot) = self.active.get_mut(owner) else {
            return false;
        };
        *slot = false;
        true
    }

    pub fn add_all(&mut self) {
        self.active.fill(true);
    }
    pub fn remove_all(&mut self) {
        self.active.fill(false);
    }

    /// Replace membership atomically. Frame arguments still use the complete
    /// original arrays, so removing one body never shifts the other IDs.
    pub fn set_render_list(&mut self, owners: &[usize]) -> bool {
        if owners.iter().any(|&i| i >= self.active.len()) {
            return false;
        }
        self.remove_all();
        for &i in owners {
            self.active[i] = true;
        }
        true
    }
}
