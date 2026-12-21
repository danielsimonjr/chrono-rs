//! Mesh instances following ChVisualModel, independent of collision shapes.
//! IDs are zero-based indices scoped to a model and stable across edits.

use crate::{color::Color, geometry::Aabb, math::Frame, surface::TriangleMesh};

/// Shared subset of ChVisualMaterial. Components are in `[0,1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    pub diffuse: Color,
    pub opacity: f32,
}

impl Material {
    fn valid(self) -> bool {
        let Color { r, g, b } = self.diffuse;
        [r, g, b, self.opacity]
            .iter()
            .all(|x| (0.0..=1.0).contains(x))
    }
}

#[derive(Debug)]
struct Shape {
    mesh: TriangleMesh,
    bounds: Aabb,
    colors: Vec<Color>,
    original_geometry: Option<(Vec<crate::math::Vec3>, Aabb)>,
    original_colors: Option<Vec<Color>>,
    material: usize,
    visible: bool,
}

#[derive(Debug)]
struct Instance {
    mesh: usize,
    frame: Frame,
    wireframe: bool,
}

/// World placement of a shared mesh. Use the mesh ID to fetch local vertices
/// once, independently of how often the model is repositioned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub mesh: usize,
    pub material: usize,
    pub appearance: Material,
    pub frame: Frame,
    pub bounds: Aabb,
    pub visible: bool,
    pub wireframe: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Snapshot {
    /// ChVisualModel::GetBoundingBox transformed to world coordinates.
    /// Includes hidden shapes. None for an empty model.
    pub bounds: Option<Aabb>,
    /// Union of the visible shapes' individual world boxes, or None.
    pub visible_bounds: Option<Aabb>,
    /// In insertion order, including invisible instances.
    pub instances: Vec<Placement>,
}

/// Meshes own geometry and reference one shared material each. Visibility
/// belongs to the shape, while the local transform and wireframe flag
/// belong to each instance.
#[derive(Default, Debug)]
pub struct VisualModel {
    materials: Vec<Material>,
    shapes: Vec<Shape>,
    instances: Vec<Instance>,
    vertices: usize,
    faces: usize,
}

fn checked_frame(frame: Frame) -> Option<Frame> {
    (frame.position.is_finite() && frame.rotation.norm().is_normal())
        .then(|| Frame::new(frame.position, frame.rotation))
}

fn transformed(bounds: Aabb, frame: Frame) -> Option<Aabb> {
    let b = bounds.transform(frame);
    (b.min.is_finite() && b.max.is_finite()).then_some(b)
}

impl VisualModel {
    pub const MAX_ITEMS: usize = 100_000;
    pub const MAX_VERTICES: usize = 1_000_000;
    pub const MAX_FACES: usize = 1_000_000;

    pub fn add_material(&mut self, material: Material) -> Option<usize> {
        let id = self.materials.len();
        if !material.valid() || id >= Self::MAX_ITEMS {
            return None;
        }
        self.materials.push(material);
        Some(id)
    }

    /// Replace a shared material, affecting all references to its ID.
    pub fn set_material(&mut self, id: usize, material: Material) -> bool {
        if !material.valid() || id >= self.materials.len() {
            return false;
        }
        self.materials[id] = material;
        true
    }

    pub fn add_mesh(&mut self, mesh: TriangleMesh, material: usize) -> Option<usize> {
        self.add_colored_mesh(mesh, material, Vec::new())
    }

    /// RGB per vertex, or empty to use the shared material.
    pub fn add_colored_mesh(
        &mut self,
        mesh: TriangleMesh,
        material: usize,
        colors: Vec<Color>,
    ) -> Option<usize> {
        self.materials.get(material)?;
        if !mutable::valid_colors(&colors, mesh.vertices().len()) {
            return None;
        }
        let id = self.shapes.len();
        let vertices = self.vertices.checked_add(mesh.vertices().len())?;
        let faces = self.faces.checked_add(mesh.faces().len())?;
        if id >= Self::MAX_ITEMS || vertices > Self::MAX_VERTICES || faces > Self::MAX_FACES {
            return None;
        }
        let mut bounds = Aabb::default();
        for &v in mesh.vertices() {
            bounds.include(v);
        }
        self.shapes.push(Shape {
            mesh,
            bounds,
            colors,
            original_geometry: None,
            original_colors: None,
            material,
            visible: true,
        });
        self.vertices = vertices;
        self.faces = faces;
        Some(id)
    }

    pub fn mesh(&self, id: usize) -> Option<&TriangleMesh> {
        Some(&self.shapes.get(id)?.mesh)
    }

    pub fn set_visible(&mut self, mesh: usize, visible: bool) -> bool {
        let Some(shape) = self.shapes.get_mut(mesh) else {
            return false;
        };
        shape.visible = visible;
        true
    }

    fn local_frame(&self, mesh: usize, frame: Frame) -> Option<Frame> {
        let frame = checked_frame(frame)?;
        transformed(self.shapes.get(mesh)?.bounds, frame)?;
        Some(frame)
    }

    pub fn add_instance(&mut self, mesh: usize, frame: Frame, wireframe: bool) -> Option<usize> {
        let id = self.instances.len();
        if id >= Self::MAX_ITEMS {
            return None;
        }
        let frame = self.local_frame(mesh, frame)?;
        self.instances.push(Instance {
            mesh,
            frame,
            wireframe,
        });
        Some(id)
    }

    pub fn set_frame(&mut self, instance: usize, frame: Frame) -> bool {
        let Some(item) = self.instances.get(instance) else {
            return false;
        };
        let Some(frame) = self.local_frame(item.mesh, frame) else {
            return false;
        };
        self.instances[instance].frame = frame;
        true
    }

    /// Compose each instance with the model's absolute frame. Transform the
    /// cached shape AABBs, so this takes time proportional to instance count.
    pub fn snapshot(&self, parent: Frame) -> Option<Snapshot> {
        let parent = checked_frame(parent)?;
        let mut model = Aabb::default();
        let mut visible = Aabb::default();
        let mut instances = Vec::with_capacity(self.instances.len());
        for item in &self.instances {
            let shape = &self.shapes[item.mesh];
            let frame = parent * item.frame;
            let bounds = transformed(shape.bounds, frame)?;
            // Chrono takes the model-space union before the outer transform.
            model = model.union(shape.bounds.transform(item.frame));
            if shape.visible {
                visible = visible.union(bounds);
            }
            instances.push(Placement {
                mesh: item.mesh,
                material: shape.material,
                appearance: self.materials[shape.material],
                frame,
                bounds,
                visible: shape.visible,
                wireframe: item.wireframe,
            });
        }
        let bounds = if instances.is_empty() {
            None
        } else {
            Some(transformed(model, parent)?)
        };
        Some(Snapshot {
            bounds,
            visible_bounds: (!visible.is_inverted()).then_some(visible),
            instances,
        })
    }
}

mod blender;
pub use blender::BlenderExport;

mod mutable;
pub use mutable::MeshBuffers;
