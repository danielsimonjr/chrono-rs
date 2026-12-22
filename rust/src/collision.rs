//! Collision detection of Chrono (src/chrono/collision) that has no
//! counterpart elsewhere in the port: the grid broadphase and the PRIMS and
//! MPR narrowphase of the multicore collision system.

pub mod broadphase;
pub mod mpr;
pub mod prims;

pub use prims::{ConvexBody, ConvexShape};
