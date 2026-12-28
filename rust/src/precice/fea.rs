//! The FEA meshes of `ChPreciceAdapterMbs`: ANCF cables with the bodies they
//! hang on, integrated by [Motion], as coupling meshes of type
//! `FEA_MESH_NODES`, and the meshes of the system of the participant
//! ([SystemMesh]).
use super::{DataType, Error};
use crate::chrono_io::output::{MeshNodes, NodeState};
use crate::math::Vec3;
use crate::mbs_yaml::cable::Motion;
use crate::mbs_yaml::description::{FeaBeam, OutputNodes};
use crate::physics::System;
use std::ops::Range;

/// `CouplingFEAMesh` with its `CouplingFEANode`s: the nodes of one mesh.
#[derive(Clone, Debug, PartialEq)]
struct CouplingMesh {
    nodes: Range<usize>,
    /// Node positions when the mesh was added (`init_pos`).
    initial: Vec<Vec3>,
}

/// `CouplingFEAMesh` for a mesh of the participant's [System]: its nodes with
/// a position, `ChNodeFEAxyz` and the classes derived from it (`node_xyz`) or
/// `ChNodeFEAxyzrot` (`node_xyzrot`), which `CouplingFEANode` keeps apart.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct SystemMesh {
    mesh: usize,
    /// The force accumulator of the adapter on each node of the mesh, None
    /// for a node that is not exchanged.
    accumulators: Vec<Option<usize>>,
    /// Number and initial position of each exchanged node (`init_pos`).
    nodes: Vec<(usize, Vec3)>,
}

fn position(mesh: &crate::fea::step::Mesh, node: usize) -> Option<Vec3> {
    let (x, _) = mesh.node(node)?;
    Some(Vec3::new(*x.first()?, *x.get(1)?, *x.get(2)?))
}

impl SystemMesh {
    /// `AddCouplingFEAMesh`: adds a force accumulator to every node with a
    /// position. An unknown mesh and one without such a node are refused.
    pub fn new(system: &mut System, mesh: usize) -> Result<Self, Error> {
        let target = system.mesh_mut(mesh).ok_or(Error::InvalidInput)?;
        let mut changed = target.clone();
        let accumulators = changed.add_accumulators();
        let accumulators = accumulators.map_err(|_| Error::InvalidInput)?;
        let taken = accumulators.iter().enumerate();
        let nodes: Option<Vec<_>> = taken
            .filter_map(|(i, a)| a.map(|_| i))
            .map(|i| Some((i, position(&changed, i)?)))
            .collect();
        let nodes = nodes.filter(|n| !n.is_empty());
        let nodes = nodes.ok_or(Error::InvalidInput)?;
        *target = changed;
        Ok(Self {
            mesh,
            accumulators,
            nodes,
        })
    }

    pub fn vertices(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.nodes.iter().map(|n| n.1)
    }

    /// `RegisterFeaMeshEdges`: the vertex numbers of the ends of each element
    /// on two exchanged nodes, for a mesh whose vertices start at `first`.
    pub fn edges(&self, system: &System, first: usize) -> Vec<[usize; 2]> {
        let Some(mesh) = system.mesh(self.mesh) else {
            return Vec::new();
        };
        let vertex = |node| self.nodes.binary_search_by_key(&node, |n| n.0).ok();
        let ends = (0..mesh.element_count()).filter_map(|i| match mesh.element(i)?.0 {
            &[a, b] => Some([first + vertex(a)?, first + vertex(b)?]),
            _ => None,
        });
        ends.collect()
    }

    pub fn clear_forces(&self, system: &mut System) -> Result<(), Error> {
        let mesh = system.mesh_mut(self.mesh).ok_or(Error::Solver)?;
        mesh.empty_accumulators(&self.accumulators)
            .map_err(|_| Error::Solver)
    }

    /// `ReadFeaNodeData`: each force acts at its node, also at one with a
    /// rotation, which gets no torque.
    pub fn add_forces(
        &self,
        system: &mut System,
        forces: impl Iterator<Item = Vec3>,
    ) -> Result<(), Error> {
        let mesh = system.mesh_mut(self.mesh).ok_or(Error::Solver)?;
        for ((node, _), f) in self.nodes.iter().zip(forces) {
            let slot = self.accumulators[*node].ok_or(Error::Solver)?;
            mesh.accumulate(*node, slot, [f.x, f.y, f.z], [0.; 3])
                .map_err(|_| Error::Solver)?;
        }
        Ok(())
    }

    /// `WriteFeaNodeData`: one vector per exchanged node.
    pub fn values(&self, system: &System, data: DataType) -> Option<Vec<Vec3>> {
        let mesh = system.mesh(self.mesh)?;
        let value = |&(node, start): &(usize, Vec3)| {
            let first = |v: &[f64]| Some(Vec3::new(*v.first()?, *v.get(1)?, *v.get(2)?));
            Some(match data {
                DataType::Displacements => position(mesh, node)? - start,
                DataType::LinearVelocities => first(mesh.node(node)?.1)?,
                DataType::LinearAccelerations => first(&mesh.node_acceleration(node)?)?,
                _ => position(mesh, node)?,
            })
        };
        self.nodes.iter().map(value).collect()
    }
}

/// The cables of a participant and which of them are coupled.
pub(super) struct FeaPart {
    motion: Motion,
    /// `GetPosDt2` of every node, zero before the first step (m/s²).
    accelerations: Vec<Vec3>,
    /// The force accumulator of the adapter on every node (N).
    forces: Vec<Vec3>,
    coupled: Vec<CouplingMesh>,
    /// Name, first node and node numbers from 1 of each mesh in the output.
    output: Vec<(String, usize, Vec<usize>)>,
}

impl FeaPart {
    pub fn new(motion: Motion) -> Self {
        let n = motion.nodes().len();
        Self {
            motion,
            accelerations: vec![Vec3::ZERO; n],
            forces: vec![Vec3::ZERO; n],
            coupled: Vec::new(),
            output: Vec::new(),
        }
    }

    pub fn motion(&self) -> &Motion {
        &self.motion
    }

    fn range(&self, name: &str) -> Option<Range<usize>> {
        let cable = self.motion.model().cables.iter().find(|c| c.name == name)?;
        Some(cable.first_node..cable.first_node + cable.elements + 1)
    }

    /// `AddCouplingFEAMesh` for the mesh `name`.
    pub fn couple(&mut self, name: &str) -> Result<(), Error> {
        let nodes = self.range(name).ok_or(Error::InvalidInput)?;
        let initial = self.motion.nodes()[nodes.clone()]
            .iter()
            .map(|n| n.position)
            .collect();
        self.coupled.push(CouplingMesh { nodes, initial });
        Ok(())
    }

    /// The nodes that the model file selects for output.
    pub fn select_output(&mut self, beams: &[(String, FeaBeam)]) -> Result<(), Error> {
        for (name, beam) in beams {
            let range = self.range(name).ok_or(Error::Model)?;
            let ids: Vec<usize> = match &beam.output_nodes {
                OutputNodes::None => continue,
                OutputNodes::All => (1..=range.len()).collect(),
                OutputNodes::List(list) => list
                    .iter()
                    .map(|&i| {
                        usize::try_from(i)
                            .ok()
                            .filter(|i| (1..=range.len()).contains(i))
                    })
                    .collect::<Option<_>>()
                    .ok_or(Error::Model)?,
            };
            if !ids.is_empty() {
                self.output.push((name.clone(), range.start, ids));
            }
        }
        Ok(())
    }

    /// `m_output_data.mesh_nodes`.
    pub fn output_nodes(&self) -> Vec<MeshNodes> {
        let state = |first: usize, &id: &usize| {
            let n = &self.motion.nodes()[first + id - 1];
            NodeState {
                id: id as u32,
                pos: n.position,
                lin_vel: n.velocity,
                rot: None,
                slope: Some(n.slope),
            }
        };
        self.output
            .iter()
            .map(|(name, first, ids)| MeshNodes {
                mesh_id: u32::try_from(*first).ok(),
                mesh: name.clone(),
                nodes: ids.iter().map(|id| state(*first, id)).collect(),
            })
            .collect()
    }

    /// The vertices of a coupling mesh of type `FEA_MESH_NODES`: the initial
    /// positions of the coupled nodes, mesh after mesh.
    pub fn vertices(&self) -> Vec<Vec3> {
        self.coupled
            .iter()
            .flat_map(|m| m.initial.clone())
            .collect()
    }

    /// `RegisterFeaMeshEdges`: the two vertex numbers of each cable element.
    pub fn edges(&self) -> Vec<[usize; 2]> {
        let mut edges = Vec::new();
        let mut first = 0;
        for m in &self.coupled {
            edges.extend((first + 1..first + m.nodes.len()).map(|i| [i - 1, i]));
            first += m.nodes.len();
        }
        edges
    }

    pub fn clear_forces(&mut self) {
        self.forces.fill(Vec3::ZERO);
    }

    /// `ReadFeaNodeData`: adds one block of forces, one per coupled node. A
    /// mesh that is coupled twice gets both parts.
    pub fn add_forces(&mut self, mut forces: impl Iterator<Item = Vec3>) {
        for m in &self.coupled {
            for (slot, f) in self.forces[m.nodes.clone()].iter_mut().zip(&mut forces) {
                *slot += f;
            }
        }
    }

    /// `WriteFeaNodeData`: one vector per coupled node.
    pub fn values(&self, data: DataType) -> Vec<Vec3> {
        let mut out = Vec::new();
        for m in &self.coupled {
            for (i, &start) in m.nodes.clone().zip(&m.initial) {
                let n = &self.motion.nodes()[i];
                out.push(match data {
                    DataType::Displacements => n.position - start,
                    DataType::LinearVelocities => n.velocity,
                    DataType::LinearAccelerations => self.accelerations[i],
                    _ => n.position,
                });
            }
        }
        out
    }

    /// One step under the accumulated forces. The cables take the step size
    /// of their model only; on a failure nothing changes.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        let h = self.motion.model().timestep;
        if (dt - h).abs() > 1e-9 * h {
            return Err(Error::Solver);
        }
        let before: Vec<Vec3> = self.motion.nodes().iter().map(|n| n.velocity).collect();
        self.motion.step(&self.forces).ok_or(Error::Solver)?;
        for ((a, n), v) in self
            .accelerations
            .iter_mut()
            .zip(self.motion.nodes())
            .zip(before)
        {
            *a = (n.velocity - v) / h;
        }
        Ok(())
    }
}
