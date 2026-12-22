//! Scene data for run-time visualization, after `chrono_vsg` and `chrono_irrlicht`.
//!
//! This module holds everything that does not depend on a graphics interface: shapes, materials,
//! cameras, lights and the packing of all GPU buffers. `rust/gpu/shaders/render.wgsl` draws them.
//! The drivers are `rust/gpu/src/render.rs` for native `wgpu` and `rust/web/render-webgpu.mjs`
//! and `rust/web/render-webgl.mjs` for a browser. They contain no layout constant or rule.
pub mod model;
pub mod scene;
pub mod shapes;
pub mod view;

pub use model::Shape;
pub use scene::{Material, Object, Packed, Particle, Scene, Texture};
pub use view::{Camera, Lens, Light, Sun, View};
