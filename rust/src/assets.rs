//! Mesh instances following ChVisualModel, independent of collision shapes.
//! IDs are zero-based indices scoped to a model and stable across edits.

use crate::{color::Color, geometry::Aabb, math::Frame, surface::TriangleMesh};

mod tree;
pub use tree::{InstanceCorners, Texture, VisualChannels};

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
    channels: VisualChannels,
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
    node: Option<usize>,
    local: Frame,
    // Flattened model-space frame used by bounds and snapshot consumers.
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

/// `ChVisualModelInstance`: a model that several objects can share, drawn in the frame of
/// its owner.
#[derive(Clone, Debug)]
pub struct ModelInstance {
    model: std::sync::Arc<VisualModel>,
}

impl ModelInstance {
    pub fn new(model: std::sync::Arc<VisualModel>) -> Self {
        Self { model }
    }

    /// `GetModel`.
    pub fn model(&self) -> &std::sync::Arc<VisualModel> {
        &self.model
    }

    /// `Update`: the model in the world `frame` of the owner.
    pub fn update(&self, frame: Frame) -> Option<Snapshot> {
        self.model.snapshot(frame)
    }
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
    nodes: Vec<tree::Node>,
    textures: Vec<Option<Texture>>,
    texture_bytes: usize,
    materials: Vec<Material>,
    shapes: Vec<Shape>,
    instances: Vec<Instance>,
    fea_shapes: Vec<crate::render::fea::Settings>,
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
        self.textures.push(None);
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
            channels: VisualChannels::default(),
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

    pub fn add_instance(&mut self, mesh: usize, frame: Frame, wireframe: bool) -> Option<usize> {
        self.add_instance_on(mesh, None, frame, wireframe)
    }

    /// ChVisualModel::EnableWireframe(bool): the wireframe flag of every instance.
    pub fn set_wireframe_all(&mut self, wireframe: bool) {
        for item in &mut self.instances {
            item.wireframe = wireframe;
        }
    }

    /// ChVisualModel::Clear: removes every instance and every FEA shape. The meshes and
    /// materials stay, as the ChVisualShape objects outlive the model that held them, so
    /// their IDs remain valid for new instances.
    pub fn clear(&mut self) {
        self.instances.clear();
        self.fea_shapes.clear();
    }

    /// ChVisualModel::Erase: removes the instances of `mesh` and returns how many. The
    /// documentation says the shape is erased from the model, so every instance goes; with
    /// `compiled_quirks` only the first, as ChVisualModel.cpp:45-50 erases the first match.
    pub fn erase(&mut self, mesh: usize, compiled_quirks: bool) -> usize {
        let before = self.instances.len();
        if compiled_quirks {
            if let Some(at) = self.instances.iter().position(|i| i.mesh == mesh) {
                self.instances.remove(at);
            }
        } else {
            self.instances.retain(|i| i.mesh != mesh);
        }
        before - self.instances.len()
    }

    /// ChVisualModel::AddShapeFEA: the settings of a ChVisualShapeFEA, drawn from the FEA
    /// mesh by [crate::render::fea]. None, with the model unchanged, at [Self::MAX_ITEMS]
    /// shapes or for a range or shrink factor that is not finite.
    pub fn add_fea_shape(&mut self, settings: crate::render::fea::Settings) -> Option<usize> {
        let id = self.fea_shapes.len();
        let finite = settings.range.iter().all(|v| v.is_finite())
            && settings.shrink.is_none_or(f64::is_finite);
        (finite && id < Self::MAX_ITEMS).then(|| self.fea_shapes.push(settings))?;
        Some(id)
    }

    /// ChVisualModel::GetNumShapes: the instances, and two shapes for each FEA shape, since
    /// AddShapeFEA also adds the surface mesh and the glyphs that it draws. Those two have no
    /// entry in [Snapshot::instances]: [crate::render::fea] draws them from the settings.
    pub fn num_shapes(&self) -> usize {
        self.instances.len() + 2 * self.fea_shapes.len()
    }

    /// ChVisualModel::GetShapesFEA; its length is GetNumShapesFEA.
    pub fn fea_shapes(&self) -> &[crate::render::fea::Settings] {
        &self.fea_shapes
    }

    /// ChVisualModel::GetShapeFEA, None outside the shapes.
    pub fn fea_shape(&self, id: usize) -> Option<&crate::render::fea::Settings> {
        self.fea_shapes.get(id)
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
pub use blender::{
    BlenderCamera, BlenderContact, BlenderContacts, BlenderExport, BlenderItems, BlenderLight,
    BlenderLink, BlenderMaterial, BlenderMesh, BlenderScene, BlenderUv, ContactGlyph, GlyphScale,
    MAX_COMMAND_BYTES,
};

mod archive;
pub mod glyph_shape;
mod mutable;
pub mod point_point;
pub mod record;
pub use archive::ASSET_CLASSES;
pub mod shape;
pub use mutable::MeshBuffers;

pub mod vsg;
