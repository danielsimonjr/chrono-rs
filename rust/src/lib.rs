#![doc = include_str!("../README.md")]
pub mod bce;
pub mod beam;
mod broadphase;
pub mod color;
pub mod curve;
pub mod fea;
pub mod flex;
pub mod fluid;
pub mod fsi;
pub mod functions;
pub mod geometry;
pub mod joints;
pub mod linear;
pub mod math;
pub mod neighbors;
pub mod physics;
pub mod powertrain;
pub mod sampling;
pub mod sensor;
pub mod shaft;
pub mod shell;
pub mod shell_material;
pub mod solver;
pub mod sph;
pub mod surface;
pub mod tetra;
pub mod thermal;
pub mod timestepper;
pub mod tire;
pub mod truss;

#[cfg(target_arch = "wasm32")]
mod wasm;
