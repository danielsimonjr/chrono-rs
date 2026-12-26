//! Scene data for run-time visualization, after `chrono_vsg` and `chrono_irrlicht`.
//!
//! This module holds everything that does not depend on a graphics interface: shapes, materials,
//! cameras, lights and the packing of all GPU buffers. `rust/gpu/shaders/render.wgsl` draws them.
//! The drivers are `rust/gpu/src/render.rs` for native `wgpu` and `rust/web/render-gpu.mjs` for
//! WebGPU and WebGL2 in a browser. They only upload buffers and record passes.
pub mod builder;
pub mod camera;
pub mod fea;
pub mod gallery;
pub mod model;
pub mod plugins;
pub mod scene;
pub mod shapes;
pub mod symbols;
pub mod view;
pub mod visual_system;

pub use model::Shape;
pub use scene::{Material, Object, Packed, Particle, Scene, Texture};
pub use view::{Camera, Lens, Light, Sun, View};
pub use visual_system::VisualSystem;
