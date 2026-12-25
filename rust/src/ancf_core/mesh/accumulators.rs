//! The force accumulators of `ChMesh`: slots of the nodes that sum forces for the next steps until they are emptied.
use super::{Element, Error, Mesh};

/// The most accumulators of all nodes of one mesh, and of a system when a mesh is added to it.
pub const MAX_ACCUMULATORS: usize = 65536;

impl<E: Element> Mesh<E> {
    /// Add one accumulator to each node and return their indices, node by node (`AddAccumulators`). `None`, the
    /// `NO_ACCUMULATOR` of Chrono, stands for the curvature node of a brick, which takes no force. The indices of the nodes
    /// differ if some nodes had more accumulators before. A refusal leaves the mesh unchanged.
    pub fn add_accumulators(&mut self) -> Result<Vec<Option<usize>>, Error> {
        let mut takes = vec![true; self.nodes.len()];
        for (ids, element) in &self.elements {
            for (slot, &id) in ids.iter().enumerate() {
                takes[id] &= element.slot_has_position(slot);
            }
        }
        let new = takes.iter().filter(|&&t| t).count();
        if self.accumulator_count() + new > MAX_ACCUMULATORS {
            return Err(Error::InvalidInput);
        }
        let add = |(node, takes): (&mut super::MeshNode, bool)| {
            takes.then(|| {
                node.accumulators.push([0.; 6]);
                node.accumulators.len() - 1
            })
        };
        Ok(self.nodes.iter_mut().zip(takes).map(add).collect())
    }

    /// Add one accumulator to the node `node` and return its index (`ChNodeFEAxyz::AddAccumulator`).
    pub fn add_accumulator(&mut self, node: usize) -> Result<usize, Error> {
        let full = self.accumulator_count() >= MAX_ACCUMULATORS;
        let node = self.nodes.get_mut(node).ok_or(Error::InvalidInput)?;
        if full {
            return Err(Error::InvalidInput);
        }
        node.accumulators.push([0.; 6]);
        Ok(node.accumulators.len() - 1)
    }

    /// Number of accumulators of all nodes.
    pub(crate) fn accumulator_count(&self) -> usize {
        self.nodes.iter().map(|n| n.accumulators.len()).sum()
    }

    /// Set the accumulators of [`Mesh::add_accumulators`] to zero (`EmptyAccumulators`): one index for each node. An index
    /// that a node does not have refuses the call and leaves the mesh unchanged.
    pub fn empty_accumulators(&mut self, indices: &[Option<usize>]) -> Result<(), Error> {
        let valid =
            |(n, i): (&super::MeshNode, &Option<usize>)| i.is_none_or(|i| i < n.accumulators.len());
        if indices.len() != self.nodes.len() || !self.nodes.iter().zip(indices).all(valid) {
            return Err(Error::InvalidInput);
        }
        for (node, index) in self.nodes.iter_mut().zip(indices) {
            if let Some(i) = index {
                node.accumulators[*i] = [0.; 6];
            }
        }
        Ok(())
    }

    /// Add a world force (N) at the node and a torque (N m) in the axes of a rotation node to an accumulator
    /// (`AccumulateForce`, `AccumulateTorque`). Other nodes take no torque.
    pub fn accumulate(
        &mut self,
        node: usize,
        index: usize,
        force: [f64; 3],
        torque: [f64; 3],
    ) -> Result<(), Error> {
        let node = self.nodes.get_mut(node).ok_or(Error::InvalidInput)?;
        let turns = node.rotates || torque == [0.; 3];
        let slot = node
            .accumulators
            .get_mut(index)
            .ok_or(Error::InvalidInput)?;
        let mut sum = *slot;
        for (s, x) in sum.iter_mut().zip(force.into_iter().chain(torque)) {
            *s += x;
        }
        if !turns || !sum.iter().all(|s| s.is_finite()) {
            return Err(Error::InvalidInput);
        }
        *slot = sum;
        Ok(())
    }
}
