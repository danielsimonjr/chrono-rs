//! Ray-traced sensors with `rays.wgsl`, the GPU form of [chrono_rs::rays].

use crate::{Error, Gpu, Kernel};
use chrono_rs::{
    camera::{DepthCamera, SurfacePixel},
    lidar::{self, Beam, Lidar},
    math::Vec3,
    radar::{self, Radar},
    rays::{
        device::{self, Job, Setup, Words, FIRST, GROUP},
        ColorCamera, ColorPixel, Lighting, Scene, Shot,
    },
};
use wgpu::{Buffer, BufferUsages};

const SOURCE: &str = include_str!("../shaders/rays.wgsl");

/// The sensors of one scene on a GPU.
///
/// Each method takes the scene again, because its poses can change between two
/// images. The shapes, the meshes and the materials must be the ones that
/// [Tracer::new] uploaded. The layout and the units of every result are the
/// ones of the CPU method of the same name on the sensor.
///
/// # Precision
///
/// Rays use f32, with positions relative to the sensor at the start of the
/// exposure. A hit point moves by about 10⁻⁶ of its distance. The range error
/// is this value divided by the cosine of the incidence angle.
#[derive(Debug)]
pub struct Tracer {
    gpu: Gpu,
    setup: Setup,
    // Nodes, objects, triangles, corners and materials: bindings 1 to 5. Then the
    // images, binding 8.
    scene: [Buffer; 6],
}

impl Tracer {
    pub fn new(gpu: &Gpu, scene: &Scene) -> Result<Self, Error> {
        let setup = Setup::new(scene)?;
        let upload = |words: &Words| -> Result<Buffer, Error> {
            let buffer = storage(gpu, words.len(), BufferUsages::COPY_DST)?;
            gpu.write_bytes(&buffer, 0, &words.bytes())?;
            Ok(buffer)
        };
        Ok(Self {
            gpu: gpu.clone(),
            scene: [
                upload(&setup.nodes)?,
                storage(gpu, setup.objects, BufferUsages::COPY_DST)?,
                upload(&setup.triangles)?,
                upload(&setup.corners)?,
                upload(&setup.materials)?,
                upload(&setup.texels)?,
            ],
            setup,
        })
    }

    /// [Lidar::scan_scene] on the GPU. The reduction of a beam runs in f64.
    pub fn lidar(
        &self,
        scene: &Scene,
        shot: &Shot,
        lidar: &Lidar,
        beam: Beam,
    ) -> Result<Vec<lidar::Return>, Error> {
        let job = device::lidar(&self.setup, scene, shot, lidar, beam)?;
        Ok(device::lidar_returns(lidar, beam, &self.run(&job)?)?)
    }

    /// [Radar::scan_scene] on the GPU.
    pub fn radar(
        &self,
        scene: &Scene,
        shot: &Shot,
        radar: &Radar,
        velocity: Vec3,
    ) -> Result<Vec<radar::Return>, Error> {
        let image = self.run(&device::radar(&self.setup, scene, shot, radar)?)?;
        Ok(device::radar_returns(radar, scene, shot, velocity, &image)?)
    }

    /// [DepthCamera::surfaces_scene] on the GPU.
    pub fn surfaces(
        &self,
        scene: &Scene,
        shot: &Shot,
        camera: &DepthCamera,
        seed: u32,
    ) -> Result<Vec<SurfacePixel>, Error> {
        let image = self.run(&device::camera(&self.setup, scene, shot, camera, seed)?)?;
        Ok(device::camera_pixels(camera, scene, &image)?)
    }

    /// [ColorCamera::render] on the GPU, with the same random numbers.
    pub fn render(
        &self,
        scene: &Scene,
        shot: &Shot,
        camera: &ColorCamera,
        lighting: &Lighting,
        seed: u32,
    ) -> Result<Vec<ColorPixel>, Error> {
        let job = device::color(&self.setup, scene, shot, camera, lighting, seed)?;
        Ok(device::color_pixels(camera, &self.run(&job)?)?)
    }

    /// Trace the rays of a job and return its image.
    pub fn run(&self, job: &Job) -> Result<Vec<f32>, Error> {
        let gpu = &self.gpu;
        let [nodes, objects, triangles, corners, materials, texels] = &self.scene;
        gpu.write_bytes(nodes, 0, &job.nodes.bytes())?;
        gpu.write_bytes(objects, 0, &job.objects.bytes())?;
        let uniform = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let parameters = gpu.buffer(4 * job.parameters.len() as u64, uniform)?;
        gpu.write_bytes(&parameters, 0, &job.parameters.bytes())?;
        let table = storage(gpu, job.table.len(), BufferUsages::COPY_DST)?;
        gpu.write_bytes(&table, 0, &job.table.bytes())?;
        let size = job.rays * job.stride;
        let image = storage(gpu, size, BufferUsages::COPY_SRC)?;
        let pipeline = gpu.pipeline(Kernel {
            source: SOURCE,
            entry: job.entry,
        })?;
        let bindings = gpu.bind(
            &pipeline,
            &[
                (0, &parameters),
                (1, nodes),
                (2, objects),
                (3, triangles),
                (4, corners),
                (5, materials),
                (6, &table),
                (7, &image),
                (8, texels),
            ],
        )?;
        for first in (0..job.rays).step_by(job.chunk) {
            let count = job.chunk.min(job.rays - first);
            gpu.write_bytes(&parameters, 4 * FIRST as u64, &(first as u32).to_le_bytes())?;
            gpu.dispatch(&pipeline, &bindings, count.div_ceil(GROUP) as u32)?;
        }
        let readback = gpu.buffer(
            4 * size as u64,
            BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        )?;
        gpu.submit(|encoder| {
            encoder.copy_buffer_to_buffer(&image, 0, &readback, 0, 4 * size as u64)
        })?;
        gpu.read(&readback, size)
    }
}

// A storage buffer of `size` words.
fn storage(gpu: &Gpu, size: usize, usage: BufferUsages) -> Result<Buffer, Error> {
    let limits = gpu.device().limits();
    let bytes = 4 * size as u64;
    if bytes > limits.max_storage_buffer_binding_size || bytes > limits.max_buffer_size {
        return Err(Error::TooLarge("ray tracing buffer"));
    }
    gpu.buffer(bytes, usage | BufferUsages::STORAGE)
}
