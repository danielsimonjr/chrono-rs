//! Bond-based peridynamics following Chrono's ChMatterPeriBB.
//!
//! The initial positions define the stress-free configuration. The reference
//! neighborhood is fixed except for irreversible tensile fractures. Broken
//! bonds keep their indices so clients can track damage across steps.
use crate::{math::Vec3, neighbors::NeighborGrid};

mod forces;
mod step;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidInput,
    NumericalFailure,
}

/// Uniform 3D micro-brittle material with Poisson's ratio 1/4.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// Young's modulus (Pa).
    pub young: f64,
    /// Mass per reference volume (kg/m³).
    pub density: f64,
    /// Stiffness-proportional damping (seconds).
    pub damping: f64,
    /// Break when relative extension strictly exceeds this value.
    pub max_stretch: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Node {
    pub position: Vec3,
    pub velocity: Vec3,
    /// Reference volume (m³). Mass is density times volume.
    pub volume: f64,
    pub fixed: bool,
    /// Remains set once a neighboring bond breaks.
    pub boundary: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bond {
    pub a: usize,
    pub b: usize,
    pub rest: f64,
    pub broken: bool,
}

/// Snapshot before any pending fracture is applied.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Response {
    /// Internal forces (N), including those on fixed supports.
    pub forces: Vec<Vec3>,
    /// Indices of bonds due to break on the next successful step.
    pub fractures: Vec<usize>,
    /// Recoverable energy in the current intact family (J).
    pub elastic_energy: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct System {
    nodes: Vec<Node>,
    bonds: Vec<Bond>,
    material: Material,
    gravity: Vec3,
    time: f64,
    response: Response,
}

impl System {
    /// Bond every pair within or exactly at the horizon in meters.
    /// Wasm limits the initial cloud to 100,000 nodes and 1,000,000 bonds.
    pub fn new(
        mut nodes: Vec<Node>,
        material: Material,
        horizon: f64,
        gravity: Vec3,
    ) -> Result<Self, Error> {
        if nodes.is_empty()
            || (cfg!(target_arch = "wasm32") && nodes.len() > 100_000)
            || !gravity.is_finite()
            || ![material.young, material.density, horizon]
                .iter()
                .all(|x| x.is_finite() && *x > 0.)
            || ![material.max_stretch, material.damping]
                .iter()
                .all(|x| x.is_finite() && *x >= 0.)
        {
            return Err(Error::InvalidInput);
        }
        for n in &mut nodes {
            let mass = n.volume * material.density;
            if !n.position.is_finite() || !n.velocity.is_finite() || !mass.is_finite() || mass <= 0.
            {
                return Err(Error::InvalidInput);
            }
            if n.fixed {
                n.velocity = Vec3::ZERO;
            }
        }
        let positions: Vec<_> = nodes.iter().map(|n| n.position).collect();
        let limit = if cfg!(target_arch = "wasm32") {
            1_000_000
        } else {
            usize::MAX
        };
        let mut grid = NeighborGrid::default();
        let pairs = grid
            .search(&positions, horizon, true, limit)
            .ok_or(Error::InvalidInput)?;
        let mut bonds = Vec::with_capacity(pairs.len());
        for &(a, b) in pairs {
            let rest = (positions[b] - positions[a]).norm();
            if rest == 0. {
                return Err(Error::InvalidInput);
            }
            bonds.push(Bond {
                a,
                b,
                rest,
                broken: false,
            });
        }
        let mut model = Self {
            response: Response::default(),
            nodes,
            bonds,
            material,
            gravity,
            time: 0.,
        };
        model.response = forces::evaluate(&model)?;
        Ok(model)
    }

    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }
    pub fn bonds(&self) -> &[Bond] {
        &self.bonds
    }
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Inspect forces without changing bond status or advancing the clock.
    pub fn response(&self) -> &Response {
        &self.response
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_horizon_preserves_face_neighbors_and_rejects_duplicates() {
        let nodes: Vec<_> = (0..8)
            .map(|i| Node {
                position: Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64),
                velocity: Vec3::ZERO,
                volume: 1.,
                fixed: false,
                boundary: false,
            })
            .collect();
        let material = Material {
            young: 1.,
            density: 1.,
            damping: 0.,
            max_stretch: 0.1,
        };
        let model = System::new(nodes.clone(), material, 1., Vec3::ZERO).unwrap();
        assert_eq!(model.bonds().len(), 12);
        assert!(model.bonds().iter().all(|b| b.a < b.b && b.rest == 1.));
        assert_eq!(
            System::new(vec![nodes[0]; 2], material, 1., Vec3::ZERO),
            Err(Error::InvalidInput)
        );
        let points: Vec<_> = nodes.iter().map(|n| n.position).collect();
        let mut grid = NeighborGrid::default();
        assert!(grid.search(&points, 1., true, 11).is_none());
        assert_eq!(grid.search(&points, 1., true, 12).unwrap().len(), 12);
    }
}
