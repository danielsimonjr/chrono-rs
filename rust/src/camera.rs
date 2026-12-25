//! CPU depth, segmentation and normal images following Chrono's OptiX camera shaders.
//! Diffuse colour rendering uses the same rays and rigid collision geometry.

use crate::{
    lidar::{Return, Scene, MAX_RAYS},
    math::{Frame, Vec3},
    physics::System,
};
mod denoise;
mod lens;
mod physical;
mod post;
mod rgb;
pub use denoise::{despeckle, Denoiser, Pass, MAX_PASSES, TAPS};
pub(crate) use lens::{inverse_radial, Projection};
pub use lens::{sensor_fov, Lens};
pub use physical::{PhysCamera, PhysControl, PhysFilters, PhysGains, PhysModel, PhysNoise};
pub use post::ScenePost;
pub use rgb::Lighting;

/// Semantic class and instance IDs for one body's collision geometry.
/// The background uses the all-zero label.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Label {
    pub class_id: u16,
    pub instance_id: u16,
}

/// Aligned measurements of the closest visible surface on one ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePixel {
    /// Distance along the ray in metres, saturated at the far limit.
    pub depth: f64,
    /// World-space outward unit vector, or zero for the background.
    pub normal: Vec3,
    /// Semantic and instance IDs, both zero for the background.
    pub label: Label,
}

/// A camera looking along local +X with +Y left and +Z up.
#[derive(Clone, Copy, Debug)]
pub struct DepthCamera {
    pub(crate) width: usize,
    pub(crate) height: usize,
    projection: Projection,
    pub(crate) near: f64,
    pub(crate) max_depth: f64,
}

impl DepthCamera {
    /// Horizontal field of view in radians, clipping distances in metres.
    /// Requires 0 <= near < max_depth and at most 2^21 pixels.
    pub fn new(
        width: usize,
        height: usize,
        fov: f64,
        near: f64,
        max_depth: f64,
        lens: Lens,
    ) -> Option<Self> {
        if !(1..=MAX_RAYS).contains(&width.checked_mul(height)?)
            || !max_depth.is_finite()
            || !(0.0..max_depth).contains(&near)
        {
            return None;
        }
        let camera = Self {
            width,
            height,
            projection: Projection::new(fov, lens)?,
            near,
            max_depth,
        };
        // The corner has the largest radius and must be in the lens domain.
        camera.direction(0, 0)?;
        Some(camera)
    }

    /// Camera-local unit ray through a pixel centre, from the lower left.
    /// Square pixels use the same angular scale on both axes.
    pub fn direction(&self, column: usize, row: usize) -> Option<Vec3> {
        if column >= self.width || row >= self.height {
            return None;
        }
        let width = self.width as f64;
        let x = (2. * column as f64 + 1. - width) / width;
        let y = (2. * row as f64 + 1. - self.height as f64) / width;
        self.projection.direction(x, y)
    }

    /// Return row-major distances along unit rays, saturating misses at
    /// max_depth. Pose is in world coordinates. Pass the mounting body's ID
    /// to exclude it. Invalid scene geometry or lens samples fail the frame.
    pub fn capture(&self, system: &System, pose: Frame, ignore: Option<usize>) -> Option<Vec<f64>> {
        self.render(system, pose, ignore, |scene, ray| {
            self.depth(scene.trace(ray, self.near, self.max_depth))
        })
    }

    fn depth(&self, hit: Return) -> f64 {
        if hit.body.is_some() {
            hit.range
        } else {
            self.max_depth
        }
    }

    /// Capture semantic and instance labels with the same pixel centres,
    /// clipping and occlusion as depth. Supply one label per rigid body.
    pub fn segment(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        labels: &[Label],
    ) -> Option<Vec<Label>> {
        if labels.len() != system.bodies().len() {
            return None;
        }
        self.render(system, pose, ignore, |scene, ray| {
            let hit = scene.trace(ray, self.near, self.max_depth);
            hit.body.map_or_else(Label::default, |id| labels[id])
        })
    }

    /// Capture outward surface normals in world coordinates. Misses return
    /// zero. The camera pose changes which surface is visible, while the
    /// normals remain in the same frame as the simulated bodies.
    pub fn normals(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
    ) -> Option<Vec<Vec3>> {
        self.render(system, pose, ignore, |scene, ray| {
            scene.trace_surface(ray, self.near, self.max_depth).1
        })
    }

    /// Collect depth, normal and semantic labels with a single ray per pixel.
    pub fn surfaces(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        labels: &[Label],
    ) -> Option<Vec<SurfacePixel>> {
        let mut image = Vec::new();
        image.try_reserve_exact(self.width * self.height).ok()?;
        self.for_each_surface(system, pose, ignore, labels, |pixel| image.push(pixel))?;
        Some(image)
    }

    /// Stream a combined capture in row-major order without allocating a
    /// full image. Supply one label per body. If a lens sample fails, this
    /// returns None and any previously emitted pixels should be discarded.
    pub fn for_each_surface(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        labels: &[Label],
        mut emit: impl FnMut(SurfacePixel),
    ) -> Option<()> {
        if labels.len() != system.bodies().len() {
            return None;
        }
        self.visit(system, pose, ignore, |scene, ray| {
            let (hit, normal) = scene.trace_surface(ray, self.near, self.max_depth);
            emit(SurfacePixel {
                depth: self.depth(hit),
                normal,
                label: hit.body.map_or_else(Label::default, |id| labels[id]),
            });
        })
    }

    fn render<T>(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        sample: impl Fn(&Scene, Vec3) -> T,
    ) -> Option<Vec<T>> {
        let mut image = Vec::new();
        image.try_reserve_exact(self.width * self.height).ok()?;
        self.visit(system, pose, ignore, |scene, ray| {
            image.push(sample(scene, ray))
        })?;
        Some(image)
    }

    fn visit(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        mut sample: impl FnMut(&Scene, Vec3),
    ) -> Option<()> {
        let scene = Scene::new(system, pose, ignore)?;
        for row in 0..self.height {
            for column in 0..self.width {
                sample(&scene, self.direction(column, row)?);
            }
        }
        Some(())
    }
}
