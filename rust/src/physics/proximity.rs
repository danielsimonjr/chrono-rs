//! ChCollisionSystemBullet::ReportProximities. Ordered pairs of overlapping
//! model proxies include fixed pairs and can survive narrow-phase separation.
use super::{Body, Error, System};
use crate::broadphase::MeshTree;

/// Observe each pair in assignment order on explicit updates.
pub type AddProximityCallback = std::sync::Arc<dyn Fn(usize, usize) + Send + Sync>;

#[derive(Clone, Debug, Default)]
pub(super) struct Proximities {
    pub(super) tree: Option<MeshTree>,
    pub(super) moving: Vec<(usize, usize)>,
    pub(super) pairs: Vec<(usize, usize)>,
}

impl Proximities {
    fn next(&self, bodies: &[Body], nsc: bool) -> Result<Self, Error> {
        for b in bodies {
            b.validate()?;
        }
        if !MeshTree::supports(bodies) {
            return Ok(Self::default());
        }
        let mut moving = Vec::new();
        let tree = MeshTree::advance(
            self.tree.as_ref(),
            bodies,
            &self.moving,
            &mut moving,
            &mut Vec::new(),
            nsc,
            None,
        )
        .ok_or(Error::InvalidBody)?;
        // The solver stores moving bodies first. The overlap callback
        // instead receives the model with the lower proxy ID first.
        let pairs = tree
            .retained_pairs(bodies, &moving)
            .map(|(a, b)| {
                if tree.binding_rank(a) < tree.binding_rank(b) {
                    (a, b)
                } else {
                    (b, a)
                }
            })
            .collect();
        Ok(Self {
            tree: Some(tree),
            moving,
            pairs,
        })
    }
}

impl System {
    /// Bind the appended bodies in model order, independently of public
    /// indices. No narrow-phase query, integration or callback runs here.
    pub(crate) fn bind_collision_models(&mut self, order: &[usize]) -> Option<()> {
        let mut moving = Vec::new();
        let tree = MeshTree::advance(
            self.sweep.mesh_tree.as_ref(),
            &self.bodies,
            &self.sweep.mesh_order,
            &mut moving,
            &mut Vec::new(),
            self.nsc().is_some(),
            Some(order),
        )?;
        self.sweep.mesh_tree = Some(tree);
        self.sweep.mesh_order = moving;
        Some(())
    }

    /// Compute broadphase overlaps in a newly populated tree. Leaves the
    /// last report, pose, simulation clock and contact state unchanged.
    pub fn collision_proximities(&self) -> Result<Vec<(usize, usize)>, Error> {
        Ok(Proximities::default()
            .next(&self.bodies, self.nsc().is_some())?
            .pairs)
    }

    /// Advance an independent reporting tree once using current body poses
    /// and family filters. Call once per desired sample. This observes the
    /// same expanded bounds and staggered removal as the scalar broadphase.
    /// Errors preserve the last report. A checkpoint keeps the report and its tree, with the pending filter edits.
    pub fn update_proximities(&mut self) -> Result<&[(usize, usize)], Error> {
        let next = self.proximity.next(&self.bodies, self.nsc().is_some())?;
        self.proximity = next;
        if let Some(callback) = &self.callbacks.proximity {
            for &(a, b) in self.proximities() {
                callback(a, b);
            }
        }
        Ok(self.proximities())
    }

    /// Observe the ordered insertions of each successful update. Fresh
    /// queries do not notify. Clones share this callback. Pass None to
    /// unregister it. Checkpoint restore starts without a callback.
    pub fn register_add_proximity_callback(&mut self, callback: Option<AddProximityCallback>) {
        self.callbacks.proximity = callback;
    }

    /// Last explicit proximity report, in callback order.
    pub fn proximities(&self) -> &[(usize, usize)] {
        &self.proximity.pairs
    }

    /// Remove all reported proximities and forget their broadphase history.
    pub fn clear_proximities(&mut self) {
        self.proximity = Proximities::default();
    }
}

impl System {
    /// Visit the last report in model order, stopping on false. Returns
    /// the number visited, including the pair that stopped the scan.
    pub fn report_proximities(&self, mut visit: impl FnMut(usize, usize) -> bool) -> usize {
        for (i, &(a, b)) in self.proximities().iter().enumerate() {
            if !visit(a, b) {
                return i + 1;
            }
        }
        self.proximities().len()
    }
}
