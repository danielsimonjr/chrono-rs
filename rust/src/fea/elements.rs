// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The node, section, material and element objects of `src/chrono/fea` as
//! standalone values with the C++ interfaces. The meshes of the other FEA
//! modules keep their own node arrays; these types carry the per-object
//! queries and solver hooks of the C++ classes.

pub mod generic;
pub mod node;
pub mod node_rot;
pub mod shell_bst;
pub use generic::{FeaElement, GenericState, ShellElement};
pub use node::{FeaNode, NodeKind};
pub use node_rot::FeaFrameNode;
pub use shell_bst::ShellBst;
