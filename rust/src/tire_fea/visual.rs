//! Visualization requests belong to the tire. Only attached shapes belong
//! to the current mesh, so a mesh rebuild keeps the requests.
use super::{TireMesh, TireSpec};
use crate::{
    assets::{record::FeaShape, VisualModel},
    render::fea::DataType,
};
use std::sync::Arc;

impl TireSpec {
    /// `ChFEATire::AddVisualShapeFEA`. Keep the insertion order and allow
    /// multiple views of the same mesh. Returns the request index.
    pub fn add_visual_shape_fea(&mut self, shape: Arc<FeaShape>) -> Option<usize> {
        let id = self.visual_requests.len();
        if id >= VisualModel::MAX_ITEMS {
            return None;
        }
        self.visual_requests.try_reserve(1).ok()?;
        self.visual_requests.push(shape);
        Some(id)
    }

    /// `ChFEATire::AddVisualizationAssets`. All non-NONE visualization
    /// types attach the same shapes. Returns the number newly attached.
    pub fn add_visualization_assets(&self, mesh: &mut TireMesh, enabled: bool) -> Option<usize> {
        if !enabled {
            return Some(0);
        }
        let count = self.visual_requests.len().max(1);
        if mesh.visual_shapes.len().checked_add(count)? > VisualModel::MAX_ITEMS {
            return None;
        }
        mesh.visual_shapes.try_reserve(count).ok()?;
        if self.visual_requests.is_empty() {
            mesh.visual_shapes.push(Arc::new(FeaShape {
                data: DataType::SpeedNorm,
                shell_resolution: 3,
                range: [0., 5.],
                smooth_faces: true,
                ..Default::default()
            }));
        } else {
            mesh.visual_shapes
                .extend(self.visual_requests.iter().cloned());
        }
        Some(count)
    }
}

impl TireMesh {
    /// `ChFEATire::RemoveVisualizationAssets` clears only the attached shapes.
    pub fn remove_visualization_assets(&mut self) {
        self.visual_shapes.clear();
    }
}
