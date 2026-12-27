//! Ray-traced sensors on open standards, in place of the NVIDIA OptiX engine
//! of `src/chrono_sensor/optix`.
//!
//! A [Scene] holds the objects that the sensors see, with a pose at the start
//! and at the end of an exposure. Two hierarchies find the nearest surface on
//! a ray: one over the objects and one over the faces of each mesh. This
//! module traces in f64 and gives the reference values. The shader
//! `rust/gpu/shaders/rays.wgsl` runs the same algorithm in f32, in a browser
//! and on a native GPU.
mod camera;
pub mod device;
mod light;
mod material;
mod mesh;
mod random;
mod scene;
mod sensors;
mod texture;
mod tree;
pub use camera::{
    Aperture, Background, ColorCamera, ColorPixel, Integrator, Lighting, TimeBins, LIGHT_SPEED,
    MAX_BINS, MAX_FILM,
};
pub use light::Light;
pub use material::{
    schlick_phase, BsdfType, Hapke, Material, Reflectance, TextureFiles, TextureMap, Textures,
    MAX_TEXTURE_NAME,
};
pub use mesh::Mesh;
pub use random::Random;
pub(crate) use scene::{blend, key_interval, valid_rotation, Inverse};
pub use scene::{Geometry, Hit, Object, Ray, Scene, Shot, Surface};
pub use sensors::TRACE_FACTOR;
pub use texture::Texture;
