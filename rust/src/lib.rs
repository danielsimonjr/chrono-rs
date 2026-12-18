#![doc = include_str!("../README.md")]
pub mod beam;
mod broadphase;
pub mod fea;
pub mod fluid;
pub mod functions;
pub mod geometry;
pub mod joints;
pub mod linear;
pub mod math;
pub mod neighbors;
pub mod physics;
pub mod powertrain;
pub mod sensor;
pub mod solver;
pub mod sph;
pub mod tetra;
pub mod thermal;
pub mod timestepper;
pub mod tire;
pub mod truss;

#[cfg(target_arch = "wasm32")]
mod wasm;
