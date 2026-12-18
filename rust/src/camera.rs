//! Instantaneous CPU depth and segmentation images following Chrono's OptiX depth_cam_raygen.cu.
//! Each pixel samples the closest surface of a rigid collision shape.

use crate::{
    lidar::{Return, Scene, MAX_RAYS},
    math::{Frame, Vec3},
    physics::System,
};
mod lens;
pub use lens::Lens;
use lens::Projection;

/// Semantic class and instance IDs for one body's collision geometry.
/// The background uses the all-zero label.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Label {
    pub class_id: u16,
    pub instance_id: u16,
}

/// A camera looking along local +X with +Y left and +Z up.
#[derive(Clone, Copy, Debug)]
pub struct DepthCamera {
    width: usize,
    height: usize,
    projection: Projection,
    near: f64,
    max_depth: f64,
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
        self.render(system, pose, ignore, |hit| {
            if hit.body.is_some() {
                hit.range
            } else {
                self.max_depth
            }
        })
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
        self.render(system, pose, ignore, |hit| {
            hit.body.map_or_else(Label::default, |id| labels[id])
        })
    }

    fn render<T>(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        sample: impl Fn(Return) -> T,
    ) -> Option<Vec<T>> {
        let scene = Scene::new(system, pose, ignore)?;
        let mut image = Vec::new();
        image.try_reserve_exact(self.width * self.height).ok()?;
        for row in 0..self.height {
            for column in 0..self.width {
                let ray = self.direction(column, row)?;
                let hit = scene.trace(ray, self.near, self.max_depth);
                image.push(sample(hit));
            }
        }
        Some(image)
    }
}
