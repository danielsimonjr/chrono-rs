//! Collision detection of Chrono (src/chrono/collision) that has no
//! counterpart elsewhere in the port: the grid broadphase and the PRIMS and
//! MPR narrowphase of the multicore collision system.

pub(crate) mod archive;
pub mod broadphase;
pub mod convex_decomposition;
mod hacd;
pub mod info;
pub mod model;
pub mod mpr;
pub mod pair;
pub mod prims;
pub mod query;
pub mod ray;
pub mod shape;
pub mod system;
mod vhacd;

pub use convex_decomposition::{ConvexDecomposition, ConvexDecompositionHacd, DecompositionHull};
pub use hacd::HacdParameters;
pub use info::CollisionInfo;
pub use model::{CollisionModel, CollisionShapeInstance, ModelDefaults};
pub use pair::CollisionPair;
pub use prims::{ConvexBody, ConvexShape};
pub use shape::{CollisionShape, CollisionShapeType, ShapeGeometry, UnsupportedShapes};
pub use vhacd::DecompositionParameters;
