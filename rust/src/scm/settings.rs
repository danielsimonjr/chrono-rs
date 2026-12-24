//! Settings and node bookkeeping of SCMTerrain (SCMTerrain.h): the ray test
//! height, the boundary box, co-simulation mode, the friction functor of
//! ChTerrain, and the recorded and modified node lists that
//! `GetNumDeformedNodes`, `GetModifiedNodes` and `SetModifiedNodes` expose.
//!
//! Node lists use the integer lattice of SCMTerrain: node (i, j) lies at
//! (i δ, j δ) in the terrain frame, so lattice column c is i = c + round(x0 / δ)
//! for a grid whose node (0, 0) lies at local X x0 (and likewise for rows).
//! [Grid::centered] puts (0, 0) at the centre, as SCMTerrain::Initialize does.
use super::{Grid, SoilMovement};
use crate::{
    math::Vec3,
    soil::{Node, Stress},
    synchrono::messages::NodeLevel,
    terrain::FrictionFunctor,
};

/// Default height of the ray origin above the current surface, in metres
/// (`m_test_offset_up` of SCMLoader).
pub const DEFAULT_TEST_HEIGHT: f64 = 0.1;
/// Ray length below the origin, in metres (`m_test_offset_down`, fixed).
pub const RAY_LENGTH: f64 = 0.5;
/// Friction coefficient without a functor, as SCMTerrain::GetCoefficientFriction.
pub const DEFAULT_FRICTION: f32 = 0.8;
/// Largest node list that [Grid::set_modified_nodes] accepts: one entry
/// per node of the largest grid.
pub const MAX_NODE_LEVELS: usize = 1 << 18;

/// Optional location-dependent friction (ChTerrain::RegisterFrictionFunctor).
#[derive(Clone, Default)]
pub(super) struct Friction(pub(super) Option<FrictionFunctor>);

impl std::fmt::Debug for Friction {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() {
            "Friction(functor)"
        } else {
            "Friction(None)"
        })
    }
}

impl Grid {
    /// Height of each ray origin above the current node level, in metres
    /// (SCMTerrain::SetTestHeight). Rays still reach [RAY_LENGTH] below the
    /// origin. Returns false for a value that is not finite, leaving the
    /// height unchanged.
    pub fn set_test_height(&mut self, offset: f64) -> bool {
        if !offset.is_finite() {
            return false;
        }
        self.test_height = offset;
        true
    }

    /// Ray origin height above the surface in metres (SCMTerrain::GetTestHeight).
    pub fn test_height(&self) -> f64 {
        self.test_height
    }

    /// Restrict ray casting to the nodes whose terrain-frame X and Y lie
    /// within `[min, max]` (SCMTerrain::SetBoundary; Z is stored but unused,
    /// as in C++). A box inverted on all three axes (ChAABB::IsInverted) or
    /// with a coordinate that is not finite is ignored and returns false; a
    /// box inverted on X or Y only is kept and stops every ray, as in C++.
    /// The compiled C++ applies the box only to its Bullet ray loop: the
    /// active-domain reference and GPU ray casts (SCMTerrain.cpp:1301 and
    /// SCMTerrainRaycastGpu.cpp) cast every node of the domains. With
    /// [Grid::set_compiled_quirks] and active domains the box is ignored, as there.
    pub fn set_boundary(&mut self, min: Vec3, max: Vec3) -> bool {
        if !min.is_finite() || !max.is_finite() || (min.x > max.x && min.y > max.y && min.z > max.z)
        {
            return false;
        }
        self.boundary = Some([min, max]);
        true
    }

    /// Boundary box set by [Self::set_boundary], if any.
    pub fn boundary(&self) -> Option<[Vec3; 2]> {
        self.boundary
    }

    // True when node i passes the boundary test of the ray loop.
    pub(super) fn inside_boundary(&self, i: usize) -> bool {
        let Some([min, max]) = self.boundary else {
            return true;
        };
        if self.compiled_quirks && !self.domains.is_empty() {
            return true;
        }
        let p = self.point(i);
        !(p.x > max.x || p.x < min.x || p.y > max.y || p.y < min.y)
    }

    /// In co-simulation mode the step still computes and stores every body
    /// load ([Self::body_load]) but applies none of them to the bodies
    /// (SCMTerrain::SetCosimulationMode).
    pub fn set_cosimulation_mode(&mut self, on: bool) {
        self.cosimulation = on;
    }

    /// See [Self::set_cosimulation_mode].
    pub fn cosimulation_mode(&self) -> bool {
        self.cosimulation
    }

    /// Install or remove the friction functor that
    /// [Self::coefficient_friction] evaluates (ChTerrain::RegisterFrictionFunctor).
    /// SCM soil forces never use it.
    pub fn register_friction_functor(&mut self, functor: Option<FrictionFunctor>) {
        self.friction = Friction(functor);
    }

    /// Friction coefficient at a world location: the functor's value, or
    /// [DEFAULT_FRICTION] without one (SCMTerrain::GetCoefficientFriction).
    pub fn coefficient_friction(&self, location: Vec3) -> f32 {
        self.friction
            .0
            .as_ref()
            .map_or(DEFAULT_FRICTION, |f| f(location))
    }

    /// Number of nodes recorded since the grid was made: every node a ray has
    /// hit (above the surface too), every node [Self::set_modified_nodes] has
    /// set and every node bulldozing has touched (SCMTerrain::GetNumDeformedNodes,
    /// the size of the sparse node map of SCMLoader).
    pub fn deformed_node_count(&self) -> usize {
        self.recorded.iter().filter(|&&r| r).count()
    }

    // Integer lattice offsets of node (0, 0).
    pub(super) fn lattice_offset(&self) -> Option<[i64; 2]> {
        let offset = |x: f64| {
            let k = (x / self.spacing).round();
            (k.abs() < f64::from(i32::MAX)).then_some(k as i64)
        };
        Some([offset(self.origin.x)?, offset(self.origin.y)?])
    }

    /// Integer SCMTerrain lattice index of a grid node (see the module notes),
    /// or None outside the grid.
    pub fn lattice_index(&self, column: usize, row: usize) -> Option<[i32; 2]> {
        if column >= self.columns || row >= self.rows {
            return None;
        }
        let [x, y] = self.lattice_offset()?;
        Some([
            i32::try_from(column as i64 + x).ok()?,
            i32::try_from(row as i64 + y).ok()?,
        ])
    }

    // Grid index of an integer lattice node, if it lies on the grid.
    fn lattice_node(&self, x: i32, y: i32) -> Option<usize> {
        let [ox, oy] = self.lattice_offset()?;
        let column = usize::try_from(i64::from(x) - ox).ok()?;
        let row = usize::try_from(i64::from(y) - oy).ok()?;
        (column < self.columns && row < self.rows).then(|| row * self.columns + column)
    }

    /// Levels of the nodes modified by the last step (loaded nodes and the
    /// nodes bulldozing changed), or with `all` of every recorded node
    /// (SCMTerrain::GetModifiedNodes). Nodes come in grid order, each once;
    /// the C++ list follows hash order and repeats nodes that bulldozing
    /// changes more than once.
    pub fn modified_nodes(&self, all: bool) -> Option<Vec<NodeLevel>> {
        let level = |i: usize| -> Option<NodeLevel> {
            let [x, y] = self.lattice_index(i % self.columns, i / self.columns)?;
            Some(NodeLevel {
                x,
                y,
                level: self.state.cells[i].level,
            })
        };
        if all {
            (0..self.recorded.len())
                .filter(|&i| self.recorded[i])
                .map(level)
                .collect()
        } else {
            self.state.modified.iter().map(|&i| level(i)).collect()
        }
    }

    /// Set the level of each listed node and reset its record as
    /// SCMTerrain::SetModifiedNodes does: no plastic, yield or shear history,
    /// no stress, and the new level as the reference for later sinkage. The
    /// list of the last step's modified nodes does not change. Later entries
    /// for the same node win. A list longer than [MAX_NODE_LEVELS], a node
    /// off the grid or a level that is not finite (in the world frame too)
    /// rejects the whole list and leaves the grid unchanged.
    pub fn set_modified_nodes(&mut self, nodes: &[NodeLevel]) -> bool {
        if nodes.len() > MAX_NODE_LEVELS {
            return false;
        }
        let pose = self.placement();
        let mut targets = Vec::with_capacity(nodes.len());
        for n in nodes {
            let Some(i) = self.lattice_node(n.x, n.y) else {
                return false;
            };
            let p = Vec3 {
                z: n.level,
                ..self.point(i)
            };
            if !n.level.is_finite() || !pose.transform_point(p).is_finite() {
                return false;
            }
            targets.push((i, n.level));
        }
        for (i, level) in targets {
            let cell = &mut self.state.cells[i];
            cell.level = level;
            cell.history = Node::default();
            cell.stress = Stress::default();
            if let Some(m) = self.movement.get_mut(i) {
                *m = SoilMovement {
                    reference_level: level,
                    remainder: 0.,
                };
            } else if level.to_bits() == self.initial_level(i).to_bits() {
                self.references.remove(&i);
            } else {
                self.references.insert(i, level);
            }
            self.recorded[i] = true;
            self.record_vertex(i);
        }
        true
    }
}
