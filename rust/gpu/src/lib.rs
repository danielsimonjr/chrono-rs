//! Chrono kernels on native GPUs through [wgpu], the open-source WebGPU
//! implementation for Vulkan, Direct3D 12 and Metal.
//!
//! The WGSL files in `shaders/` are the only source of each kernel. This crate
//! includes them at compile time. The browser modules in `rust/web` carry a
//! generated copy. See `README.md` in this directory to add a kernel.
#![forbid(unsafe_code)]

mod device;
pub mod matrix;
pub use device::{Adapter, Error, Gpu, Kernel, Options};
/// The pinned version, for the types in the public interface.
pub use wgpu;
