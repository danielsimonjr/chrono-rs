// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `utils::ChBodyGeometry` and `utils::ChTSDAGeometry`
//! (`src/chrono/utils/ChBodyGeometry.h`): the visualization and collision
//! shapes of a rigid body, placed relative to the body frame, with the
//! contact materials that the collision shapes index. Lengths are in meters.

use super::{VisualGeometry, VisualShape};
use crate::{
    assets::{
        point_point::PointPointShape,
        shape::{LineShape as VisualLine, ShapeLine, TriangleMeshShape},
        Material,
    },
    basis::Basis3,
    collision::{shape::ShapeGeometry, CollisionModel, CollisionShape},
    color::Color,
    geometry::{Aabb, Cone, Cuboid, Cylinder, Sphere},
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::contact_material::{ContactMaterial, ContactMaterialData, ContactMethod},
    render::model::Shape,
    surface::{ConnectedAsset, HullPoints, ObjReport, TriangleMesh},
};
use std::sync::Arc;

/// `VisualizationType`: how a body is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VisualizationType {
    /// No visualization.
    None,
    /// The primitive shapes.
    Primitives,
    /// The visualization model file.
    Mesh,
    /// The collision shapes.
    Collision,
}

impl VisualizationType {
    /// The types in the C++ order.
    pub const ALL: [Self; 4] = [Self::None, Self::Primitives, Self::Mesh, Self::Collision];

    /// `ChBodyGeometry::GetVisualizationTypeAsString`.
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Primitives => "PRIMITIVES",
            Self::Mesh => "MESH",
            Self::Collision => "COLLISION",
        }
    }
}

/// Index into the contact materials of the body, or -1.
pub type MaterialId = i32;

/// The rotation of a cylinder or cone along `axis`: the first column of
/// `ChMatrix33::SetFromAxisX(axis)` becomes the Z axis of the shape. None
/// for a zero or nonfinite axis.
pub fn axis_rotation(axis: Vec3) -> Option<Quat> {
    // GetQuaternion without the normalization of `Frame`: C++ has none.
    let [x, y, z] = Basis3::from_axis_x(axis, None)?.axes();
    let rotation = Matrix33::from_columns(x, y, z).raw_quaternion()?;
    Some(rotation * Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2))
}

/// `ChBodyGeometry::BoxShape`. A color of None, like a negative C++
/// component, stands for the default color of the geometry.
#[derive(Clone, Debug, PartialEq)]
pub struct BoxShape {
    pub pos: Vec3,
    pub rot: Quat,
    /// Side lengths.
    pub dims: Vec3,
    pub material: MaterialId,
    pub color: Option<[f32; 3]>,
}

impl BoxShape {
    pub fn new(pos: Vec3, rot: Quat, dims: Vec3, material: MaterialId) -> Self {
        Self {
            pos,
            rot,
            dims,
            material,
            color: None,
        }
    }
    /// The constructor from a `ChBox`.
    pub fn from_box(pos: Vec3, rot: Quat, shape: &Cuboid, material: MaterialId) -> Self {
        Self::new(pos, rot, shape.lengths(), material)
    }
}

/// `ChBodyGeometry::SphereShape`.
#[derive(Clone, Debug, PartialEq)]
pub struct SphereShape {
    pub pos: Vec3,
    pub radius: f64,
    pub material: MaterialId,
    pub color: Option<[f32; 3]>,
}

impl SphereShape {
    pub fn new(pos: Vec3, radius: f64, material: MaterialId) -> Self {
        Self {
            pos,
            radius,
            material,
            color: None,
        }
    }
    /// The constructor from a `ChSphere`.
    pub fn from_sphere(pos: Vec3, sphere: &Sphere, material: MaterialId) -> Self {
        Self::new(pos, sphere.radius(), material)
    }
}

macro_rules! axial_shape {
    ($name:ident, $solid:ident, $from:ident, $class:literal, $doc:literal) => {
        #[doc = $doc]
        #[derive(Clone, Debug, PartialEq)]
        pub struct $name {
            pub pos: Vec3,
            /// Rotation that takes Z to the axis of the shape.
            pub rot: Quat,
            pub radius: f64,
            pub length: f64,
            pub material: MaterialId,
            pub color: Option<[f32; 3]>,
        }

        impl $name {
            pub fn new(
                pos: Vec3,
                rot: Quat,
                radius: f64,
                length: f64,
                material: MaterialId,
            ) -> Self {
                Self {
                    pos,
                    rot,
                    radius,
                    length,
                    material,
                    color: None,
                }
            }
            /// The constructor from the direction of the axis; None for a
            /// zero or nonfinite one.
            pub fn along(
                pos: Vec3,
                axis: Vec3,
                radius: f64,
                length: f64,
                material: MaterialId,
            ) -> Option<Self> {
                Some(Self::new(
                    pos,
                    axis_rotation(axis)?,
                    radius,
                    length,
                    material,
                ))
            }
            #[doc = concat!("The constructor from a `", $class, "`.")]
            pub fn $from(pos: Vec3, rot: Quat, solid: &$solid, material: MaterialId) -> Self {
                Self::new(pos, rot, solid.radius(), solid.height(), material)
            }
        }
    };
}

axial_shape!(
    CylinderShape,
    Cylinder,
    from_cylinder,
    "ChCylinder",
    "`ChBodyGeometry::CylinderShape`."
);
axial_shape!(
    ConeShape,
    Cone,
    from_cone,
    "ChCone",
    "`ChBodyGeometry::ConeShape`: `pos` is the middle of the height."
);

/// `ChBodyGeometry::TrimeshShape`: a mesh whose vertices are in the body
/// frame.
#[derive(Clone, Debug)]
pub struct TrimeshShape {
    pub mesh: Arc<ConnectedAsset>,
    /// A point inside the mesh.
    pub interior_point: Vec3,
    /// Radius of the sweeping sphere.
    pub radius: f64,
    pub material: MaterialId,
    pub color: Option<[f32; 3]>,
    /// The mesh deforms.
    pub is_mutable: bool,
}

impl TrimeshShape {
    /// Scale, rotate and translate the vertices and the interior point (the
    /// origin in the C++ constructors without one). The normals stay as they
    /// are, as in C++. None for nonfinite values or a negative radius.
    pub fn new(
        pos: Vec3,
        rot: Quat,
        mesh: &ConnectedAsset,
        interior_point: Vec3,
        scale: f64,
        radius: f64,
        material: MaterialId,
    ) -> Option<Self> {
        if !(pos.is_finite() && rot.is_finite() && interior_point.is_finite() && scale.is_finite())
            || !(radius >= 0. && radius.is_finite())
        {
            return None;
        }
        let r = Frame::new(pos, rot);
        let place = |v: Vec3| r.transform_point(v * scale);
        let mut mesh = mesh.clone();
        let vertices = mesh.mesh.vertices().iter().map(|&v| place(v)).collect();
        mesh.mesh.replace_vertices(vertices).ok()?;
        Some(Self {
            mesh: Arc::new(mesh),
            interior_point: place(interior_point),
            radius,
            material,
            color: None,
            is_mutable: false,
        })
    }
    /// The constructors from a Wavefront file, given its text; normals and
    /// texture coordinates are read.
    #[allow(clippy::too_many_arguments)]
    pub fn from_wavefront(
        pos: Vec3,
        rot: Quat,
        obj: &str,
        interior_point: Vec3,
        scale: f64,
        radius: f64,
        material: MaterialId,
    ) -> Option<Self> {
        let mesh = ConnectedAsset::from_obj(obj, true, true).ok()?;
        Self::new(pos, rot, &mesh, interior_point, scale, radius, material)
    }
}

/// `ChBodyGeometry::LineShape`, for visualization only.
#[derive(Clone, Debug)]
pub struct LineShape {
    pub pos: Vec3,
    pub rot: Quat,
    pub line: ShapeLine,
}

impl LineShape {
    pub fn new(pos: Vec3, rot: Quat, line: ShapeLine) -> Self {
        Self { pos, rot, line }
    }
}

/// `ChBodyGeometry::ConvexHullsShape`: a group of convex hulls in the body
/// frame, for collision.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexHullsShape {
    /// The points of each hull.
    pub hulls: Vec<Vec<Vec3>>,
    pub material: MaterialId,
    /// The hulls deform.
    pub is_mutable: bool,
}

impl ConvexHullsShape {
    /// The constructor from a Wavefront file, given its text: one hull for
    /// each group or object ([load_convex_hulls]).
    pub fn from_wavefront(obj: &str, material: MaterialId) -> Option<Self> {
        Some(Self {
            hulls: load_convex_hulls(obj)?.1,
            material,
            is_mutable: false,
        })
    }
}

/// `utils::LoadConvexHulls`: the mesh of a Wavefront file, given its text,
/// and the vertices of each of its groups and objects with faces, in the
/// order in which the triangles first use them. None for an invalid file.
pub fn load_convex_hulls(obj: &str) -> Option<(ConnectedAsset, Vec<Vec<Vec3>>)> {
    let report = ObjReport::from_obj(obj, true, false).ok()?;
    let mut hulls = Vec::with_capacity(report.groups.len());
    // The last group that used each vertex.
    let mut seen = vec![usize::MAX; report.vertices.len()];
    for (g, &start) in report.groups.iter().enumerate() {
        let end = report
            .groups
            .get(g + 1)
            .copied()
            .unwrap_or(report.indices.len());
        let mut hull = Vec::new();
        for &id in report.indices[start..end].iter().flatten() {
            if seen[id] != g {
                seen[id] = g;
                hull.push(report.vertices[id]);
            }
        }
        hulls.push(hull);
    }
    let mesh = TriangleMesh::new(report.vertices, report.indices).ok()?;
    let asset = ConnectedAsset {
        normals: report.normals,
        normal_indices: report.normal_indices,
        ..ConnectedAsset::from_mesh(mesh)
    };
    Some((asset, hulls))
}

/// Default colors of the primitives, by kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DefaultColors {
    pub boxes: [f32; 3],
    pub spheres: [f32; 3],
    pub cylinders: [f32; 3],
    pub cones: [f32; 3],
    pub meshes: [f32; 3],
}

impl Default for DefaultColors {
    fn default() -> Self {
        Self {
            boxes: [0.75, 0.5, 0.5],
            spheres: [0.5, 0.75, 0.5],
            cylinders: [0.5, 0.5, 0.75],
            cones: [0.75, 0.75, 0.5],
            meshes: [0.5, 0.75, 0.75],
        }
    }
}

/// `ChBodyGeometry`. The `coll_` lists serve collision, the `vis_` lists
/// visualization.
#[derive(Clone, Debug, Default)]
pub struct BodyGeometry {
    pub materials: Vec<ContactMaterialData>,
    pub coll_boxes: Vec<BoxShape>,
    pub coll_spheres: Vec<SphereShape>,
    pub coll_cylinders: Vec<CylinderShape>,
    pub coll_cones: Vec<ConeShape>,
    pub coll_meshes: Vec<TrimeshShape>,
    pub coll_hulls: Vec<ConvexHullsShape>,
    pub vis_boxes: Vec<BoxShape>,
    pub vis_spheres: Vec<SphereShape>,
    pub vis_cylinders: Vec<CylinderShape>,
    pub vis_cones: Vec<ConeShape>,
    pub vis_meshes: Vec<TrimeshShape>,
    pub vis_lines: Vec<LineShape>,
    /// `color_boxes`, `color_spheres`, `color_cylinders`, `color_cones` and
    /// `color_meshes`.
    pub colors: DefaultColors,
    /// Name of the Wavefront file with the visualization mesh.
    pub vis_model_file: Option<String>,
}

/// The shape color, or the default for none or a negative component.
fn chosen(color: Option<[f32; 3]>, default: [f32; 3]) -> [f32; 3] {
    color
        .filter(|c| c.iter().all(|x| x.is_nan() || *x >= 0.))
        .unwrap_or(default)
}

fn material_of(color: [f32; 3]) -> Option<Material> {
    let [r, g, b] = color;
    [r, g, b]
        .iter()
        .all(|x| (0. ..=1.).contains(x))
        .then_some(Material {
            diffuse: Color { r, g, b },
            opacity: 1.,
        })
}

fn length(x: f64) -> bool {
    x.is_finite() && x >= 0.
}

/// The five lists that a visualization type draws.
type Primitives<'a> = (
    &'a [SphereShape],
    &'a [BoxShape],
    &'a [CylinderShape],
    &'a [ConeShape],
    &'a [TrimeshShape],
);

impl BodyGeometry {
    /// `CreateVisualizationAssets(body, frame, vis, create_materials)`: the
    /// visual shapes, placed by `frame` in the body.
    ///
    /// The type selects the collision shapes if there are any, else the
    /// model file if there is one, else the primitives. `model` is the mesh
    /// of [Self::vis_model_file]. Without `create_materials` no shape has a
    /// material; the model file never has one.
    ///
    /// C++ draws nothing for `Collision` without collision shapes and skips
    /// the convex hulls (`ChBodyGeometry.cpp`, the branch
    /// `vis == VisualizationType::COLLISION`), against the documentation in
    /// `ChBodyGeometry.h:162-171`; `compiled_quirks` does the same.
    ///
    /// None for an invalid shape, color or frame, a hull without volume, or
    /// a model file without its mesh.
    pub fn create_visualization_assets(
        &self,
        frame: Frame,
        vis: VisualizationType,
        create_materials: bool,
        model: Option<&Arc<ConnectedAsset>>,
        compiled_quirks: bool,
    ) -> Option<Vec<VisualShape>> {
        if vis == VisualizationType::None {
            return Some(Vec::new());
        }
        let mut out = Vec::new();
        if vis == VisualizationType::Collision && (compiled_quirks || self.has_collision()) {
            self.draw(
                (
                    &self.coll_spheres,
                    &self.coll_boxes,
                    &self.coll_cylinders,
                    &self.coll_cones,
                    &self.coll_meshes,
                ),
                &[],
                frame,
                create_materials,
                &mut out,
            )?;
            if !compiled_quirks {
                for group in &self.coll_hulls {
                    for hull in &group.hulls {
                        let hull = HullPoints::new(hull.clone())?.triangulate()?;
                        let mesh = ConnectedAsset::from_mesh(hull.mesh().clone());
                        let color = create_materials.then_some(self.colors.meshes);
                        out.push(mesh_shape(Arc::new(mesh), group.is_mutable, color, frame)?);
                    }
                }
            }
            return Some(out);
        }
        if vis != VisualizationType::Primitives {
            if let Some(name) = &self.vis_model_file {
                let mut shape = TriangleMeshShape::new(model?.clone());
                shape.set_name(file_stem(name))?;
                return Some(vec![VisualShape {
                    geometry: VisualGeometry::Mesh(shape),
                    material: None,
                    frame: finite(frame)?,
                    wireframe: false,
                }]);
            }
        }
        self.draw(
            (
                &self.vis_spheres,
                &self.vis_boxes,
                &self.vis_cylinders,
                &self.vis_cones,
                &self.vis_meshes,
            ),
            &self.vis_lines,
            frame,
            create_materials,
            &mut out,
        )?;
        Some(out)
    }

    fn draw(
        &self,
        (spheres, boxes, cylinders, cones, meshes): Primitives,
        lines: &[LineShape],
        frame: Frame,
        create_materials: bool,
        out: &mut Vec<VisualShape>,
    ) -> Option<()> {
        let mut add = |shape: Shape, local: Frame, color, default| {
            let material = if create_materials {
                Some(material_of(chosen(color, default))?)
            } else {
                None
            };
            out.push(VisualShape {
                geometry: VisualGeometry::Primitive(shape),
                material,
                frame: finite(frame * local)?,
                wireframe: false,
            });
            Some(())
        };
        let c = &self.colors;
        for s in spheres {
            let local = Frame::new(s.pos, Quat::IDENTITY);
            let shape = length(s.radius).then_some(Shape::Sphere(s.radius))?;
            add(shape, local, s.color, c.spheres)?;
        }
        for b in boxes {
            let ok = [b.dims.x, b.dims.y, b.dims.z].into_iter().all(length);
            let shape = ok.then_some(Shape::Box(b.dims))?;
            add(shape, Frame::new(b.pos, b.rot), b.color, c.boxes)?;
        }
        for s in cylinders {
            let (radius, height) = (s.radius, s.length);
            let ok = length(radius) && length(height);
            let shape = ok.then_some(Shape::Cylinder { radius, height })?;
            add(shape, Frame::new(s.pos, s.rot), s.color, c.cylinders)?;
        }
        for s in cones {
            let (radius, height) = (s.radius, s.length);
            let ok = length(radius) && length(height);
            let shape = ok.then_some(Shape::Cone { radius, height })?;
            add(shape, Frame::new(s.pos, s.rot), s.color, c.cones)?;
        }
        for l in lines {
            out.push(VisualShape {
                geometry: VisualGeometry::Line(VisualLine::new(l.line.clone())),
                material: None,
                frame: finite(frame * Frame::new(l.pos, l.rot))?,
                wireframe: false,
            });
        }
        for m in meshes {
            let color = create_materials.then(|| chosen(m.color, c.meshes));
            out.push(mesh_shape(m.mesh.clone(), m.is_mutable, color, frame)?);
        }
        Some(())
    }

    /// `CreateCollisionShapes(body, frame, collision_family, contact_method)`:
    /// add the collision shapes to `model`, placed by `frame`, and set its
    /// family. The C++ call also enables the collision of the body. None,
    /// with `model` unchanged, for an invalid shape, material, frame or
    /// family (0 to 14), or an index outside the materials.
    pub fn create_collision_shapes(
        &self,
        model: &mut CollisionModel,
        frame: Frame,
        collision_family: i32,
        contact_method: ContactMethod,
    ) -> Option<()> {
        let materials: Vec<ContactMaterial> = self
            .materials
            .iter()
            .map(|m| m.create_material(contact_method))
            .collect::<Option<_>>()?;
        let material = |id: MaterialId| {
            let m = materials.get(usize::try_from(id).ok()?)?;
            Some(Some(*m))
        };
        let mut next = model.clone();
        let mut add = |shape: CollisionShape, frame| next.add_shape(shape, frame).then_some(());
        for s in &self.coll_spheres {
            let shape = CollisionShape::sphere(material(s.material)?, s.radius)?;
            add(shape, frame * Frame::new(s.pos, Quat::IDENTITY))?;
        }
        for b in &self.coll_boxes {
            let shape = CollisionShape::cuboid(material(b.material)?, b.dims)?;
            add(shape, frame * Frame::new(b.pos, b.rot))?;
        }
        for c in &self.coll_cylinders {
            let shape = CollisionShape::cylinder(material(c.material)?, c.radius, c.length)?;
            add(shape, frame * Frame::new(c.pos, c.rot))?;
        }
        for c in &self.coll_cones {
            let shape = CollisionShape::cone(material(c.material)?, c.radius, c.length)?;
            add(shape, frame * Frame::new(c.pos, c.rot))?;
        }
        for group in &self.coll_hulls {
            let material = material(group.material)?;
            for hull in &group.hulls {
                let points = ShapeGeometry::ConvexHull(hull.clone());
                let mut shape = CollisionShape::new(points, material)?;
                shape.set_mutable(group.is_mutable);
                add(shape, frame)?;
            }
        }
        for m in &self.coll_meshes {
            let mesh = ShapeGeometry::TriangleMesh {
                mesh: Some(m.mesh.mesh.clone()),
                is_static: false,
                is_convex: false,
                radius: m.radius,
            };
            let mut shape = CollisionShape::new(mesh, material(m.material)?)?;
            shape.set_mutable(m.is_mutable);
            add(shape, frame)?;
        }
        next.set_family(collision_family).then(|| *model = next)
    }

    /// `CalculateAABB`: the bounding box of the collision shapes in the body
    /// frame; the inverted box without shapes. A cone has the box of its
    /// cylinder, and the sweep radius of a mesh does not count.
    ///
    /// C++ drops the absolute value of the rotation of a box
    /// (`A.cwiseAbs();` in `ChBodyGeometry::CalculateAABB`), so a rotated
    /// box gets a wrong, possibly inverted, extent; `compiled_quirks` does
    /// the same.
    pub fn calculate_aabb(&self, compiled_quirks: bool) -> Aabb {
        let mut out = Aabb::default();
        let mut include = |lo: Vec3, hi: Vec3| {
            out.min = out.min.min(lo);
            out.max = out.max.max(hi);
        };
        for b in &self.coll_boxes {
            let m = b.rot;
            let mut half = Vec3::ZERO;
            for (axis, size) in [
                (Vec3::X, b.dims.x),
                (Vec3::Y, b.dims.y),
                (Vec3::Z, b.dims.z),
            ] {
                let column = m.rotate(axis) * (size / 2.);
                half += if compiled_quirks {
                    column
                } else {
                    column.abs()
                };
            }
            include(b.pos - half, b.pos + half);
        }
        for s in &self.coll_spheres {
            let r = Vec3::new(s.radius, s.radius, s.radius);
            include(s.pos - r, s.pos + r);
        }
        let axial = self
            .coll_cylinders
            .iter()
            .map(|c| (c.pos, c.rot, c.radius, c.length))
            .chain(
                self.coll_cones
                    .iter()
                    .map(|c| (c.pos, c.rot, c.radius, c.length)),
            );
        for (pos, rot, radius, length) in axial {
            let axis = rot.rotate(Vec3::Z);
            let (p1, p2) = (pos - axis * (length / 2.), pos + axis * (length / 2.));
            let e = |a: f64| radius * (1. - a * a).abs().sqrt();
            let e = Vec3::new(e(axis.x), e(axis.y), e(axis.z));
            include(p1.min(p2) - e, p1.max(p2) + e);
        }
        for &v in self.coll_hulls.iter().flat_map(|g| &g.hulls).flatten() {
            include(v, v);
        }
        for m in &self.coll_meshes {
            let b = m.mesh.mesh.bounds();
            include(b.min, b.max);
        }
        out
    }

    /// `HasCollision`.
    pub fn has_collision(&self) -> bool {
        !(self.coll_boxes.is_empty()
            && self.coll_spheres.is_empty()
            && self.coll_cylinders.is_empty()
            && self.coll_cones.is_empty()
            && self.coll_hulls.is_empty()
            && self.coll_meshes.is_empty())
    }

    /// `HasVisualizationPrimitives`: whether `VisualizationType::Primitives`
    /// draws a shape. C++ leaves out the mesh list
    /// (`ChBodyGeometry::HasVisualizationPrimitives` in
    /// `ChBodyGeometry.cpp`), which that type also draws; `compiled_quirks`
    /// does the same.
    pub fn has_visualization_primitives(&self, compiled_quirks: bool) -> bool {
        !(self.vis_boxes.is_empty()
            && self.vis_spheres.is_empty()
            && self.vis_cylinders.is_empty()
            && self.vis_cones.is_empty()
            && self.vis_lines.is_empty()
            && (compiled_quirks || self.vis_meshes.is_empty()))
    }

    /// `HasVisualizationMesh`.
    pub fn has_visualization_mesh(&self) -> bool {
        self.vis_model_file.is_some()
    }

    /// `Combine`: one geometry from components placed by their frames. The
    /// materials follow each other and the indices move with them; -1 stays.
    /// The result names no model file.
    ///
    /// C++ leaves out convex hulls and lines, sets every color back to the
    /// default and the material of a visual shape to -1, the interior point of a mesh to the origin of its component
    /// and its sweep radius to 0.01 (0 for visualization)
    /// (`ChBodyGeometry::Combine` in `ChBodyGeometry.cpp`). By default all of
    /// these are kept, with the default colors of a component written to its
    /// shapes; `compiled_quirks` drops them as C++ does.
    ///
    /// None for an index outside the materials of its component or a value
    /// that is not finite.
    pub fn combine(components: &[(Frame, BodyGeometry)], compiled_quirks: bool) -> Option<Self> {
        let mut g = Self::default();
        for (frame, part) in components {
            let f = finite(*frame)?;
            let base = i32::try_from(g.materials.len()).ok()?;
            let count = i32::try_from(part.materials.len()).ok()?;
            g.materials.extend_from_slice(&part.materials);
            let id = |m: MaterialId, visual: bool| match m {
                _ if visual && compiled_quirks => Some(-1),
                -1 => Some(-1),
                m => (0..count).contains(&m).then_some(base.checked_add(m)?),
            };
            let place = |pos, rot| {
                let p = finite(f * Frame::new(pos, rot))?;
                Some((p.position, p.rotation))
            };
            let color = |own, default: [f32; 3], standard| {
                if compiled_quirks {
                    None
                } else if default == standard {
                    own
                } else {
                    Some(chosen(own, default))
                }
            };
            let standard = DefaultColors::default();
            let colors = &part.colors;
            for (from, to, visual) in [
                (&part.coll_boxes, &mut g.coll_boxes, false),
                (&part.vis_boxes, &mut g.vis_boxes, true),
            ] {
                for b in from {
                    let (pos, rot) = place(b.pos, b.rot)?;
                    to.push(BoxShape {
                        pos,
                        rot,
                        dims: b.dims,
                        material: id(b.material, visual)?,
                        color: color(b.color, colors.boxes, standard.boxes),
                    });
                }
            }
            for (from, to, visual) in [
                (&part.coll_spheres, &mut g.coll_spheres, false),
                (&part.vis_spheres, &mut g.vis_spheres, true),
            ] {
                for s in from {
                    let (pos, _) = place(s.pos, Quat::IDENTITY)?;
                    to.push(SphereShape {
                        pos,
                        radius: s.radius,
                        material: id(s.material, visual)?,
                        color: color(s.color, colors.spheres, standard.spheres),
                    });
                }
            }
            for (from, to, visual) in [
                (&part.coll_cylinders, &mut g.coll_cylinders, false),
                (&part.vis_cylinders, &mut g.vis_cylinders, true),
            ] {
                for c in from {
                    let (pos, rot) = place(c.pos, c.rot)?;
                    to.push(CylinderShape {
                        pos,
                        rot,
                        material: id(c.material, visual)?,
                        color: color(c.color, colors.cylinders, standard.cylinders),
                        ..*c
                    });
                }
            }
            for (from, to, visual) in [
                (&part.coll_cones, &mut g.coll_cones, false),
                (&part.vis_cones, &mut g.vis_cones, true),
            ] {
                for c in from {
                    let (pos, rot) = place(c.pos, c.rot)?;
                    to.push(ConeShape {
                        pos,
                        rot,
                        material: id(c.material, visual)?,
                        color: color(c.color, colors.cones, standard.cones),
                        ..*c
                    });
                }
            }
            for (from, to, radius, visual) in [
                (&part.coll_meshes, &mut g.coll_meshes, 0.01, false),
                (&part.vis_meshes, &mut g.vis_meshes, 0., true),
            ] {
                for m in from {
                    let (point, radius) = if compiled_quirks {
                        (Vec3::ZERO, radius)
                    } else {
                        (m.interior_point, m.radius)
                    };
                    let id = id(m.material, visual)?;
                    let mut t =
                        TrimeshShape::new(f.position, f.rotation, &m.mesh, point, 1., radius, id)?;
                    t.color = color(m.color, colors.meshes, standard.meshes);
                    t.is_mutable = m.is_mutable && !compiled_quirks;
                    to.push(t);
                }
            }
            if compiled_quirks {
                continue;
            }
            for h in &part.coll_hulls {
                let move_hull = |points: &Vec<Vec3>| {
                    points
                        .iter()
                        .map(|&v| Some(f.transform_point(v)).filter(|v| v.is_finite()))
                        .collect::<Option<Vec<_>>>()
                };
                g.coll_hulls.push(ConvexHullsShape {
                    hulls: h.hulls.iter().map(move_hull).collect::<Option<_>>()?,
                    material: id(h.material, false)?,
                    is_mutable: h.is_mutable,
                });
            }
            for l in &part.vis_lines {
                let (pos, rot) = place(l.pos, l.rot)?;
                g.vis_lines.push(LineShape::new(pos, rot, l.line.clone()));
            }
        }
        Some(g)
    }
}

fn finite(frame: Frame) -> Option<Frame> {
    (frame.position.is_finite() && frame.rotation.is_finite()).then_some(frame)
}

fn mesh_shape(
    mesh: Arc<ConnectedAsset>,
    is_mutable: bool,
    color: Option<[f32; 3]>,
    frame: Frame,
) -> Option<VisualShape> {
    let mut shape = TriangleMeshShape::new(mesh);
    shape.properties.set_mutable(is_mutable);
    let material = match color {
        Some(c) => Some(material_of(c)?),
        None => None,
    };
    Some(VisualShape {
        geometry: VisualGeometry::Mesh(shape),
        material,
        frame: finite(frame)?,
        wireframe: false,
    })
}

/// `std::filesystem::path::stem` of a path with `/` separators.
fn file_stem(path: &str) -> &str {
    let name = path.rsplit('/').next().unwrap_or(path);
    match name.rfind('.') {
        Some(i) if i > 0 && name != ".." => &name[..i],
        _ => name,
    }
}

/// `ChTSDAGeometry::SegmentShape`: draw the spring as a segment.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SegmentShape;

/// `ChTSDAGeometry::SpringShape`: draw the spring as a helix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringShape {
    pub radius: f64,
    /// Number of points on the helix.
    pub resolution: i32,
    pub turns: f64,
}

impl SpringShape {
    pub fn new(radius: f64, resolution: i32, turns: f64) -> Self {
        Self {
            radius,
            resolution,
            turns,
        }
    }
}

/// `ChTSDAGeometry`: the visualization of a spring-damper.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TsdaGeometry {
    pub vis_segment: Option<SegmentShape>,
    pub vis_spring: Option<SpringShape>,
    pub color: [f32; 3],
}

impl Default for TsdaGeometry {
    /// No shapes; white.
    fn default() -> Self {
        Self {
            vis_segment: None,
            vis_spring: None,
            color: [1.; 3],
        }
    }
}

impl TsdaGeometry {
    /// `CreateVisualizationAssets(tsda)`: the spring, then the segment, for
    /// the visual model of the link. None for an invalid color or spring.
    pub fn create_visualization_assets(&self) -> Option<Vec<VisualShape>> {
        let material = Some(material_of(self.color)?);
        let mut out = Vec::new();
        if let Some(s) = self.vis_spring {
            let resolution = usize::try_from(s.resolution).ok()?;
            out.push(PointPointShape::spring(s.radius, resolution, s.turns)?);
        }
        if self.vis_segment.is_some() {
            out.push(PointPointShape::segment());
        }
        let instance = |shape| VisualShape {
            geometry: VisualGeometry::PointPoint(shape),
            material,
            frame: Frame::IDENTITY,
            wireframe: false,
        };
        Some(out.into_iter().map(instance).collect())
    }
}
