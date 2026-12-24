// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The node, section, material and element objects of `src/chrono/fea` as
//! standalone values with the C++ interfaces. The meshes of the other FEA
//! modules keep their own node arrays; these types carry the per-object
//! queries and solver hooks of the C++ classes.

pub mod node;
pub use node::{FeaNode, NodeKind};
