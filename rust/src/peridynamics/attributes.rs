//! The members of ChNodePeri beside the state of a [Node], and the counts
//! that ChPeridynamics reports.
use super::*;

/// Flags and sizes of one node (ChNodePeri).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodeAttributes {
    /// Horizon (m).
    pub horizon: f64,
    /// Collision radius (m).
    pub collision_radius: f64,
    /// Edge of the volume that the node stands for (m), an argument of
    /// [volume_correction]. No material reads it.
    pub volume_size: f64,
    /// Reference volume (m³).
    pub volume: f64,
    /// Mass (kg).
    pub mass: f64,
    /// The node takes part in the search for the initial bonds.
    pub is_requiring_bonds: bool,
    /// The node lies on a surface that can touch others.
    pub is_boundary: bool,
    /// The neighbors of the node are searched at every step.
    pub is_fluid: bool,
    /// The node had a collision model in the last search.
    pub is_colliding: bool,
}

impl Default for NodeAttributes {
    /// The values of the ChNodePeri constructor.
    fn default() -> Self {
        Self {
            horizon: 1.6e-6,
            collision_radius: 0.005,
            volume_size: 0.01,
            volume: 1e-6,
            mass: 1e-6,
            is_requiring_bonds: true,
            is_boundary: false,
            is_fluid: true,
            is_colliding: false,
        }
    }
}

impl NodeAttributes {
    /// ChNodePeri::IsRequiringCollision: the node needs a collision model in
    /// the next search.
    pub fn is_requiring_collision(&self) -> bool {
        self.is_boundary || self.is_fluid || self.is_requiring_bonds
    }
}

/// The law of a part without its parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum MatterKind {
    Brittle,
    Implicit,
    Linear,
    Springs,
    Liquid,
}

impl System {
    pub(super) fn matter_kind(&self, part: usize) -> Option<MatterKind> {
        match &self.law {
            Law::Composite(parts, _) => parts.get(part).map(|p| match p.matter {
                Matter::Brittle(_) => MatterKind::Brittle,
                Matter::Implicit { .. } => MatterKind::Implicit,
                Matter::Linear(_) => MatterKind::Linear,
                Matter::Springs(_) => MatterKind::Springs,
                Matter::Liquid(_) => MatterKind::Liquid,
            }),
            _ if part > 0 => None,
            Law::Brittle(_) if self.implicit.is_some() => Some(MatterKind::Implicit),
            Law::Brittle(_) => Some(MatterKind::Brittle),
            Law::Linear(_) => Some(MatterKind::Linear),
            Law::Springs(_) => Some(MatterKind::Springs),
            Law::Liquid(..) => Some(MatterKind::Liquid),
        }
    }

    /// The nodes of a part in its order; every node for one law.
    pub(super) fn members(&self, part: usize) -> Box<dyn Iterator<Item = usize> + '_> {
        match self.parts().get(part) {
            Some(p) => Box::new(p.nodes.iter().copied()),
            None => Box::new(0..self.nodes.len()),
        }
    }

    /// Whether each node belongs to a liquid part.
    pub(super) fn liquid_nodes(&self) -> Vec<bool> {
        let mut liquid = vec![matches!(self.law, Law::Liquid(..)); self.nodes.len()];
        for part in self.parts() {
            if matches!(part.matter, Matter::Liquid(_)) {
                for &i in &part.nodes {
                    liquid[i] = true;
                }
            }
        }
        liquid
    }

    /// The collision models after ChPeridynamics::SetupInitialBonds, which
    /// gives one to every node of a matter.
    pub(super) fn initial_colliding(&self) -> Vec<bool> {
        self.first_parts().iter().map(Option::is_some).collect()
    }

    /// ChMatterPeri::ComputeCollisionStateChanges, which
    /// ChPeridynamics::SyncCollisionModels calls before each search: a node
    /// of a matter keeps a collision model while it is on the boundary or,
    /// from the second step, in a liquid. The liquid flag is raised by the
    /// forces of the first step.
    pub(super) fn sync_collision_models(&self) -> Vec<bool> {
        let liquid = self.liquid_nodes();
        let member = self.initial_colliding();
        let mut colliding: Vec<bool> = (0..self.nodes.len())
            .map(|i| member[i] && (self.nodes[i].boundary || (liquid[i] && self.time > 0.)))
            .collect();
        // Nothing updates the flag of a node removed as compiled.
        for leak in &self.leaks {
            colliding[leak.node] = self.colliding[leak.node];
        }
        colliding
    }

    /// The nodes that contact others in this step: those on the boundary,
    /// except a node of no matter, to which nothing gives a collision model,
    /// and one that was removed as compiled without a model.
    pub(super) fn exposed(&self) -> Vec<bool> {
        let member = self.initial_colliding();
        let nodes = self.nodes.iter().zip(member);
        let mut exposed: Vec<bool> = nodes.map(|(node, m)| m && node.boundary).collect();
        for leak in &self.leaks {
            exposed[leak.node] &= self.colliding[leak.node];
        }
        exposed
    }

    /// The ChNodePeri members of node `i`, `None` for an unknown node. The
    /// collision radius is that of [System::set_surfaces], of
    /// [System::set_contact] or of [System::new_composite_with_radii], in
    /// this order, or else the default one. The bonds exist from the start,
    /// so no node requires them.
    pub fn node_attributes(&self, i: usize) -> Option<NodeAttributes> {
        (i < self.nodes.len()).then(|| {
            let first = self.parts().iter().position(|p| p.nodes.contains(&i));
            let first = first.or(self.parts().is_empty().then_some(0));
            self.attributes_in(i, first, self.liquid_nodes()[i])
        })
    }

    /// [System::node_attributes] of every node.
    pub fn attributes(&self) -> Vec<NodeAttributes> {
        let (first, liquid) = (self.first_parts(), self.liquid_nodes());
        (0..self.nodes.len())
            .map(|i| self.attributes_in(i, first[i], liquid[i]))
            .collect()
    }

    /// The first part that holds each node, 0 for every node of one law and
    /// `None` for a node of no part. A node removed as compiled keeps its
    /// collision model and so its part.
    pub(super) fn first_parts(&self) -> Vec<Option<usize>> {
        let mut first = vec![(self.parts().is_empty()).then_some(0); self.nodes.len()];
        for (k, part) in self.parts().iter().enumerate() {
            for &i in &part.nodes {
                first[i].get_or_insert(k);
            }
        }
        for leak in &self.leaks {
            first[leak.node] = Some(leak.part);
        }
        first
    }

    pub(super) fn attributes_in(
        &self,
        i: usize,
        first: Option<usize>,
        liquid: bool,
    ) -> NodeAttributes {
        let node = &self.nodes[i];
        let collision_radius = match (&self.surfaces, &self.contact, &self.collision_radii) {
            (Some(s), ..) => s.radii[i],
            (None, Some(contact), _) => contact.radius,
            (None, None, Some(radii)) => radii[i],
            _ => NodeAttributes::default().collision_radius,
        };
        NodeAttributes {
            horizon: self.node_horizon(i, first),
            collision_radius,
            volume_size: self.volume_sizes[i],
            volume: node.volume,
            mass: self.node_mass(i),
            is_requiring_bonds: false,
            is_boundary: node.boundary,
            is_fluid: liquid && self.time > 0.,
            is_colliding: self.colliding[i],
        }
    }

    /// ChNodePeri::SetVolumeSize of node `i` in m. Rejected, with the size
    /// unchanged, for an unknown node or a size that is not finite and
    /// positive.
    pub fn set_volume_size(&mut self, i: usize, size: f64) -> Result<(), Error> {
        match self.volume_sizes.get_mut(i) {
            Some(slot) if size.is_finite() && size > 0. => {
                *slot = size;
                Ok(())
            }
            _ => Err(Error::InvalidInput),
        }
    }

    /// Accelerations (m/s²) of the last step as the velocity change over the
    /// step, contact included; zero before the first step and on fixed
    /// nodes. ChPeridynamics leaves zero on the free nodes
    /// ([NodeVisual::compiled_quirks]).
    pub fn accelerations(&self) -> &[Vec3] {
        &self.accelerations
    }

    /// ChPeridynamics::IntStateScatterAcceleration as compiled: `IsFixed()`
    /// without the negation, so the k-th fixed node reads the entries of the
    /// k-th free node and the free nodes keep zero. A fixed node beyond the
    /// number of free ones reads past the state vector in C++; zero here.
    pub(super) fn compiled_accelerations(&self) -> Vec<Vec3> {
        let mut free = (0..self.nodes.len()).filter(|&i| !self.nodes[i].fixed);
        self.nodes
            .iter()
            .map(|n| {
                if !n.fixed {
                    return Vec3::ZERO;
                }
                free.next().map_or(Vec3::ZERO, |j| self.accelerations[j])
            })
            .collect()
    }
}
