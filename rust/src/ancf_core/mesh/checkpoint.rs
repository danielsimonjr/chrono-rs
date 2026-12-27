//! The internal state of `ChMesh`: what its state vectors do not hold, in the block of `ChMesh::SaveInternalState`.
use super::{Element, Error, Mesh, MeshNode};
use crate::{
    chrono_io::checkpoint_block::{CheckpointError, CheckpointReader, CheckpointWriter},
    math::Quat,
};

/// The numbers left in a block, which must hold no bytes.
fn rest(block: &mut CheckpointReader) -> Result<Vec<f64>, CheckpointError> {
    let mut values = Vec::new();
    while !block.is_at_end() {
        values.push(block.read()?);
    }
    Ok(values)
}

impl MeshNode {
    /// `GetRotDt` and `GetRotDt2` of a rotation node; the second is zero before the first step.
    pub(crate) fn rotation_rates(&self) -> [Quat; 2] {
        let q = self.rotation();
        let half = |v: &[f64]| q * Quat::new(0., 0.5 * v[3], 0.5 * v[4], 0.5 * v[5]);
        let first = half(&self.v);
        if self.a.is_empty() {
            return [first, Quat::new(0., 0., 0., 0.)];
        }
        let (turn, second) = (first * q.conjugate() * first, half(&self.a));
        let sum = Quat::new(
            turn.w + second.w,
            turn.x + second.x,
            turn.y + second.y,
            turn.z + second.z,
        );
        [first, sum]
    }

    /// `SetRotDt` and `SetRotDt2` as the angular velocity and acceleration in the axes of the node.
    pub(crate) fn set_rotation_rates(&mut self, [first, second]: [Quat; 2]) {
        let q = self.rotation().conjugate();
        let local = |d: Quat| {
            let p = q * d;
            [2. * p.x, 2. * p.y, 2. * p.z]
        };
        self.v[3..6].copy_from_slice(&local(first));
        if self.a.is_empty() && [second.w, second.x, second.y, second.z] != [0.; 4] {
            self.a = vec![0.; 6];
        }
        if let Some(a) = self.a.get_mut(3..6) {
            a.copy_from_slice(&local(second));
        }
    }
}

impl<E: Element> Mesh<E> {
    /// Whether a checkpoint can hold the state of the mesh (`SupportsCheckpoint`): yes, as every node and element type of a
    /// mesh gives its internal state. C++ refuses a class that does not override `ChElementBase::SupportsCheckpoint`; no
    /// element of this library derives from such a class.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// The numbers of nodes, elements and fixed nodes, which a checkpoint must share with the mesh.
    fn sizes(&self) -> [usize; 3] {
        let fixed = self.nodes.iter().filter(|n| n.fixed).count();
        [self.nodes.len(), self.elements.len(), fixed]
    }

    /// Write the internal state of the mesh (`SaveInternalState`): the numbers of nodes, elements and fixed nodes, the rates of
    /// the rotation of every rotation node and the block of every element that has one ([`Element::internal_state`]). With
    /// [`Mesh::state`] and [`Mesh::accelerations`] it restarts the mesh. None, with the writer unchanged, above the limits of
    /// the writer.
    pub fn save_internal_state(&self, writer: &mut CheckpointWriter) -> Option<()> {
        let start = writer.entries().len();
        let done = self.write_state(writer);
        if done.is_none() {
            writer.rewind(start);
        }
        done
    }

    fn write_state(&self, writer: &mut CheckpointWriter) -> Option<()> {
        for n in self.sizes() {
            writer.write(n as f64)?;
        }
        writer.write_indexed_blocks(self.nodes.len(), |i, block| {
            if self.nodes[i].rotates {
                for q in self.nodes[i].rotation_rates() {
                    block.write_quat(q)?;
                }
            }
            Some(())
        })?;
        writer.write_indexed_blocks(self.elements.len(), |i, block| {
            let values = self.elements[i].1.internal_state();
            values.into_iter().try_for_each(|x| block.write(x))
        })
    }

    /// Read what [`Mesh::save_internal_state`] wrote (`LoadInternalState`), after [`Mesh::set_state`] and
    /// [`Mesh::set_accelerations`]. The reader holds the block of this mesh
    /// alone. Refuses the block of a mesh with other numbers of nodes, elements or fixed nodes, blocks that do not fit their
    /// node or element and numbers after the last one. A refusal leaves the mesh and the reader as they were; C++ keeps what it
    /// read before the error.
    pub fn load_internal_state(
        &mut self,
        reader: &mut CheckpointReader,
    ) -> Result<(), CheckpointError> {
        let start = reader.position();
        let before: Vec<_> = self
            .nodes
            .iter()
            .map(|n| (n.v.clone(), n.a.clone()))
            .collect();
        let mut loaded = Vec::new();
        let result = self.load(reader, &mut loaded);
        if result.is_err() {
            for (node, (v, a)) in self.nodes.iter_mut().zip(before) {
                (node.v, node.a) = (v, a);
            }
            for (i, block) in loaded.into_iter().rev() {
                // The element gave this block itself.
                let restored: Result<(), Error> = self.elements[i].1.load_internal_state(&block);
                debug_assert!(restored.is_ok());
            }
            reader.rewind(start);
        }
        result
    }

    /// [`Mesh::load_internal_state`], with the earlier block of each changed element in `loaded`.
    fn load(
        &mut self,
        reader: &mut CheckpointReader,
        loaded: &mut Vec<(usize, Vec<f64>)>,
    ) -> Result<(), CheckpointError> {
        let mut sizes = [0.; 3];
        for n in &mut sizes {
            *n = reader.read()?;
        }
        if sizes != self.sizes().map(|n| n as f64) {
            return Err(CheckpointError::fail(
                "the mesh has other nodes or elements",
            ));
        }
        let nodes = &mut self.nodes;
        reader.read_indexed_blocks(nodes.len(), |i, block| {
            if !nodes[i].rotates {
                return Ok(());
            }
            let rates = [block.read_quat()?, block.read_quat()?];
            if !rates
                .iter()
                .all(|q| [q.w, q.x, q.y, q.z].iter().all(|x| x.is_finite()))
            {
                return Err(CheckpointError::fail("a rotation rate is not finite"));
            }
            nodes[i].set_rotation_rates(rates);
            Ok(())
        })?;
        let elements = &mut self.elements;
        reader.read_indexed_blocks(elements.len(), |i, block| {
            let values = rest(block)?;
            let element = &mut elements[i].1;
            let earlier = element.internal_state();
            element
                .load_internal_state(&values)
                .map_err(|_| CheckpointError::fail("the block of an element"))?;
            loaded.push((i, earlier));
            Ok(())
        })?;
        reader.check_at_end()
    }
}

// ChFEATire registers only the tire mesh in ChAssembly::Components.
// In the joined solver the spindle is an extra, last rotation node.
// Unused ANCF8 centers are fixed only for the solve, not in the C++ file.
impl<E: Element + Clone> Mesh<E> {
    fn tire_component(&self, spindle: usize) -> Option<Self> {
        if spindle.checked_add(1)? != self.nodes.len() || !self.nodes.last()?.rotates {
            return None;
        }
        let mut component = self.clone();
        component.nodes.pop();
        for node in &mut component.nodes {
            node.fixed = false;
        }
        Some(component)
    }

    fn tire_item(&self) -> Option<crate::chrono_io::checkpoint::Item> {
        let (x, v) = self.state();
        let mut item = crate::chrono_io::checkpoint::Item {
            x,
            v,
            acceleration: self.accelerations(),
            ..Default::default()
        };
        self.save_internal_state(&mut item.internal)?;
        Some(item)
    }

    pub(crate) fn write_tire_component(&self, spindle: usize) -> Option<String> {
        use crate::chrono_io::checkpoint::{Checkpoint, Type};
        let mut file = Checkpoint::new(Type::Component, false);
        file.set_time(self.time()).ok()?;
        // ChCheckpoint::Save writes the indexed joint block even for a mesh alone.
        file.save_joints(&[]).ok()?;
        file.save_items(&[self.tire_component(spindle)?.tire_item()?])
            .ok()?;
        Some(file.write_file())
    }

    pub(crate) fn read_tire_component(&mut self, spindle: usize, text: &str) -> Option<()> {
        use crate::chrono_io::checkpoint::{Checkpoint, Type};
        let mut file = Checkpoint::new(Type::Component, false);
        file.read_file(text).ok()?;
        file.load_joints(&mut []).ok()?;
        let mut component = self.tire_component(spindle)?;
        let mut item = component.tire_item()?;
        if file.counts() != [item.x.len(), item.v.len()] {
            return None;
        }
        file.load_items(std::slice::from_mut(&mut item)).ok()?;
        if !file.rest()?.trim().is_empty() {
            return None;
        }
        component.set_state(&item.x, &item.v).ok()?;
        component.set_accelerations(&item.acceleration).ok()?;
        let mut reader = CheckpointReader::new(item.internal.entries().to_vec());
        component.load_internal_state(&mut reader).ok()?;
        for (node, original) in component.nodes.iter_mut().zip(&self.nodes) {
            node.fixed = original.fixed;
        }
        component.nodes.push(self.nodes[spindle].clone());
        component.set_time(file.time());
        *self = component;
        Some(())
    }
}
