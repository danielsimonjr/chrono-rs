//! Collision detection of Chrono (src/chrono/collision) that has no
//! counterpart elsewhere in the port: the grid broadphase and the PRIMS and
//! MPR narrowphase of the multicore collision system.

mod archive;
pub mod broadphase;
pub mod info;
pub mod model;
pub mod mpr;
pub mod pair;
pub mod prims;
pub mod ray;
pub mod shape;
pub mod system;

pub use info::CollisionInfo;
pub use model::{CollisionModel, CollisionShapeInstance};
pub use pair::CollisionPair;
pub use prims::{ConvexBody, ConvexShape};
pub use shape::{CollisionShape, CollisionShapeType, ShapeGeometry, UnsupportedShapes};
