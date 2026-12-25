// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Building blocks of `src/chrono/utils` that attach geometry to bodies.
//! Lengths are in meters and angles in radians unless an item states
//! another unit.

pub mod benchmark;
pub mod body_geometry;
mod body_shapes;
pub mod creators;
pub mod generators;

pub use body_shapes::{BodyShapes, VisualGeometry, VisualShape};
