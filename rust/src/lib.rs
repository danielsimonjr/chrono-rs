#![doc = include_str!("../README.md")]
mod broadphase;
pub mod fea;
pub mod functions;
pub mod geometry;
pub mod joints;
pub mod linear;
pub mod math;
pub mod physics;
pub mod powertrain;
pub mod sensor;
pub mod solver;
pub mod timestepper;
pub mod tire;
pub mod truss;

#[cfg(target_arch = "wasm32")]
mod wasm;
