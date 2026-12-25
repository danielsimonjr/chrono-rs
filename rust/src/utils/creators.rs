// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `src/chrono/utils/ChUtilsCreators.h`: functions that add collision shapes
//! with matching visual shapes to a body, container bodies and convex
//! decompositions of Wavefront meshes. Lengths are in meters.
//!
//! Each `add_` function takes the contact material, the placement of the
//! shape on the body and `visual`: Some material to add the visual shape
//! too, None for collision only. The C++ default is a white material
//! ([DEFAULT_VISUAL]). It returns None, with the body unchanged, for a size,
//! frame or color that is out of range.

pub use super::body_geometry::load_convex_hulls;
use super::{BodyShapes, VisualGeometry, VisualShape};
use crate::{
    assets::{shape::TriangleMeshShape, Material},
    collision::{shape::ShapeGeometry, CollisionShape, ConvexDecompositionHacd, HacdParameters},
    color::Color,
    line_path::Piece,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::contact_material::ContactMaterial,
    render::model::Shape,
    surface::{ConnectedAsset, TriangleMesh},
    tensor::Tensor,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

/// `ChVisualMaterial::Default()`.
pub const DEFAULT_VISUAL: Option<Material> = Some(Material {
    diffuse: Color {
        r: 1.,
        g: 1.,
        b: 1.,
    },
    opacity: 1.,
});

/// Most shapes that one call adds.
pub const MAX_SHAPES: u32 = 1 << 16;

/// `hacd_` parameters of `AddTriangleMeshConvexDecomposition`.
const COARSE: HacdParameters = HacdParameters {
    max_hulls: 512,
    max_merged_hulls: 256,
    max_hull_vertices: 64,
    concavity: 0.2,
    small_cluster_percent: 0.,
    fuse_tolerance: 1e-9_f32 as f64,
};

/// `hacd_` parameters of `AddTriangleMeshConvexDecompositionV2` and the
/// default arguments of `LoadConvexMesh`.
pub const FINE: HacdParameters = HacdParameters {
    max_hulls: 1024,
    max_merged_hulls: 256,
    max_hull_vertices: 64,
    concavity: 0.01,
    small_cluster_percent: 0.,
    fuse_tolerance: 1e-6_f32 as f64,
};

/// Most triangles of a mesh to decompose; the time grows with the square.
const MAX_TRIANGLES: usize = 1 << 15;

/// Hulls before merging that one decomposition may have.
const MAX_PARTS: usize = 1024;

/// A `ChBody` as the creators make it: its shapes, frame and mass
/// properties.
#[derive(Clone, Debug)]
pub struct CreatedBody {
    pub name: String,
    pub shapes: BodyShapes,
    pub frame: Frame,
    /// Mass in kg.
    pub mass: f64,
    /// Inertia in kg m² about the origin of the body, in its axes.
    pub inertia: Tensor,
    pub fixed: bool,
    /// The body takes part in collision.
    pub collide: bool,
}

impl Default for CreatedBody {
    /// `ChBody()`: unit mass and inertia, free, without collision.
    fn default() -> Self {
        Self {
            name: String::new(),
            shapes: BodyShapes::default(),
            frame: Frame::IDENTITY,
            mass: 1.,
            inertia: diagonal(Vec3::new(1., 1., 1.)),
            fixed: false,
            collide: false,
        }
    }
}

pub(super) fn diagonal(d: Vec3) -> Tensor {
    Tensor::from_matrix([[d.x, 0., 0.], [0., d.y, 0.], [0., 0., d.z]]).unwrap_or_default()
}

/// Walls of [BodyShapes::add_box_container], for each direction: -1 the
/// negative face, 1 the positive face, 2 both, 0 none.
pub type Faces = [i32; 3];

/// Options of [CreatedBody::create_box_container].
#[derive(Clone, Copy, Debug)]
pub struct BoxContainer {
    /// Inner dimensions.
    pub size: Vec3,
    /// Wall thickness.
    pub thickness: f64,
    /// Frame of the body, whose origin is the center of the inner bottom.
    pub frame: Frame,
    pub collide: bool,
    /// Extend the walls by the thickness, so that they overlap at the edges.
    pub overlap: bool,
    /// Add the top wall.
    pub closed: bool,
    pub wireframe: bool,
}

impl BoxContainer {
    /// The default arguments.
    pub fn new(size: Vec3, thickness: f64) -> Self {
        Self {
            size,
            thickness,
            frame: Frame::IDENTITY,
            collide: true,
            overlap: true,
            closed: false,
            wireframe: false,
        }
    }
}

/// Options of [CreatedBody::create_cylindrical_container_from_boxes].
#[derive(Clone, Copy, Debug)]
pub struct CylindricalContainer {
    /// Inner radius.
    pub radius: f64,
    /// Inner height.
    pub height: f64,
    /// Wall thickness.
    pub thickness: f64,
    /// Number of plates around the axis, at least three.
    pub num_boxes: u32,
    /// Frame of the body, whose origin is the center of the inner bottom.
    pub frame: Frame,
    pub collide: bool,
    /// Extend the plates by the thickness along the axis.
    pub overlap: bool,
    /// Add the top.
    pub closed: bool,
    /// Boxes as bottom and top instead of cylinders.
    pub is_box_base: bool,
    /// Leave the plates of the first quadrant out of the visual model.
    pub partial_visualization: bool,
    /// Add the bottom.
    pub bottom: bool,
}

impl CylindricalContainer {
    /// The default arguments.
    pub fn new(radius: f64, height: f64, thickness: f64, num_boxes: u32) -> Self {
        Self {
            radius,
            height,
            thickness,
            num_boxes,
            frame: Frame::IDENTITY,
            collide: true,
            overlap: true,
            closed: false,
            is_box_base: true,
            partial_visualization: true,
            bottom: true,
        }
    }
}

/// `LoadConvexMesh`: the mesh of a Wavefront file, given its text, placed by
/// `frame`, and its convex decomposition with `parameters` ([FINE] by
/// default). None for an invalid file or parameter, for more than 2^15
/// triangles, or for a mesh that
/// [ConvexDecompositionHacd::compute_within] refuses with 1024 parts.
/// `compiled_quirks` is that of [ConvexDecompositionHacd::set_compiled_quirks];
/// the functions below that decompose a mesh pass theirs on.
pub fn load_convex_mesh(
    obj: &str,
    frame: Frame,
    parameters: HacdParameters,
    compiled_quirks: bool,
) -> Option<(ConnectedAsset, ConvexDecompositionHacd)> {
    let mesh = placed(ConnectedAsset::from_obj(obj, true, false).ok()?, frame)?;
    if mesh.mesh.faces().len() > MAX_TRIANGLES {
        return None;
    }
    let mut shape = ConvexDecompositionHacd::default();
    shape.set_compiled_quirks(compiled_quirks);
    let ok = shape.add_mesh(&mesh.mesh) && shape.set_parameters(parameters);
    ok.then_some(())?;
    shape.compute_within(MAX_PARTS)?;
    Some((mesh, shape))
}

/// The mesh with its vertices, not its normals, moved by `frame`, as in C++.
/// The product is that of `ChQuaternion::Rotate`: the decomposition breaks
/// ties by the last bits of the vertices.
fn placed(mut mesh: ConnectedAsset, frame: Frame) -> Option<ConnectedAsset> {
    let rotation = Matrix33::from_quaternion(frame.rotation)?;
    let vertices = mesh.mesh.vertices().iter();
    let moved = vertices.map(|&v| frame.position + rotation * v).collect();
    mesh.mesh.replace_vertices(moved).ok()?;
    Some(mesh)
}

fn hull_shape(material: &ContactMaterial, points: Vec<Vec3>) -> Option<CollisionShape> {
    CollisionShape::new(ShapeGeometry::ConvexHull(points), Some(*material))
}

fn named_mesh(mesh: Arc<ConnectedAsset>, name: &str) -> Option<VisualGeometry> {
    let mut shape = TriangleMeshShape::new(mesh);
    shape.set_name(name)?;
    Some(VisualGeometry::Mesh(shape))
}

fn unit(material: Material) -> bool {
    let Color { r, g, b } = material.diffuse;
    [r, g, b, material.opacity]
        .iter()
        .all(|x| (0. ..=1.).contains(x))
}

impl BodyShapes {
    /// Add a collision shape and, with a material, its visual form.
    fn attach(
        &mut self,
        shape: CollisionShape,
        frame: Frame,
        visual: Option<(VisualGeometry, Material)>,
    ) -> Option<()> {
        if visual.as_ref().is_some_and(|(_, m)| !unit(*m)) {
            return None;
        }
        self.collision.add_shape(shape, frame).then_some(())?;
        self.visuals
            .extend(visual.map(|(geometry, material)| VisualShape {
                geometry,
                material: Some(material),
                frame,
                wireframe: false,
            }));
        Some(())
    }

    /// Run `f` on a copy, kept only when it succeeds.
    fn atomically(&mut self, f: impl FnOnce(&mut Self) -> Option<()>) -> Option<()> {
        let mut added = Self::default();
        f(&mut added)?;
        self.collision
            .add_shapes(&added.collision, Frame::IDENTITY)
            .then(|| self.visuals.append(&mut added.visuals))
    }

    /// `AddSphereGeometry`.
    pub fn add_sphere_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::sphere(Some(*material), radius)?;
        let form = VisualGeometry::Primitive(Shape::Sphere(radius));
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddEllipsoidGeometry`, with full axis lengths.
    pub fn add_ellipsoid_geometry(
        &mut self,
        material: &ContactMaterial,
        axes: Vec3,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::ellipsoid(Some(*material), axes)?;
        let form = VisualGeometry::Primitive(Shape::Ellipsoid(axes * 0.5));
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddBoxGeometry`, with side lengths.
    pub fn add_box_geometry(
        &mut self,
        material: &ContactMaterial,
        size: Vec3,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::cuboid(Some(*material), size)?;
        let form = VisualGeometry::Primitive(Shape::Box(size));
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddBiSphereGeometry`: two spheres with their centers
    /// `center_distance` apart along the Y axis of `frame`.
    ///
    /// C++ rotates each sphere but not the line between them
    /// (`AddBiSphereGeometry` in `ChUtilsCreators.cpp`), so the orientation
    /// has no effect; `compiled_quirks` does the same. C++ also moves the
    /// shape by the COM frame of a `ChBodyAuxRef`, which no other function
    /// does; pass that frame in `frame` to get the same.
    pub fn add_bi_sphere_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        center_distance: f64,
        frame: Frame,
        visual: Option<Material>,
        compiled_quirks: bool,
    ) -> Option<()> {
        let half = Vec3::new(0., 0.5 * center_distance, 0.);
        let half = if compiled_quirks {
            half
        } else {
            frame.rotation.rotate(half)
        };
        self.atomically(|body| {
            for center in [frame.position + half, frame.position - half] {
                let frame = Frame::new(center, frame.rotation);
                body.add_sphere_geometry(material, radius, frame, visual)?;
            }
            Some(())
        })
    }

    /// `AddCapsuleGeometry`; `height` is that of the cylindrical part.
    pub fn add_capsule_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        height: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::capsule(Some(*material), radius, height)?;
        let form = VisualGeometry::Primitive(Shape::Capsule { radius, height });
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddCylinderGeometry` with a height along the Z axis of `frame`.
    pub fn add_cylinder_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        height: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::cylinder(Some(*material), radius, height)?;
        let form = VisualGeometry::Primitive(Shape::Cylinder { radius, height });
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddCylinderGeometry` between two end points.
    pub fn add_cylinder_between(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        p1: Vec3,
        p2: Vec3,
        visual: Option<Material>,
    ) -> Option<()> {
        let segment = Piece::Segment { start: p1, end: p2 };
        let frame = segment.segment_frame()?;
        self.add_cylinder_geometry(material, radius, segment.length(false), frame, visual)
    }

    /// `ChBodyGeometry::AddVisualizationCylinder`: a visual cylinder between
    /// two points, without a material for None.
    pub fn add_visualization_cylinder(
        &mut self,
        p1: Vec3,
        p2: Vec3,
        radius: f64,
        material: Option<Material>,
    ) -> Option<()> {
        let segment = Piece::Segment { start: p1, end: p2 };
        let frame = segment.segment_frame()?;
        let height = segment.length(false);
        let ok = radius >= 0. && radius.is_finite() && height.is_finite();
        (ok && material.is_none_or(unit)).then_some(())?;
        self.visuals.push(VisualShape {
            geometry: VisualGeometry::Primitive(Shape::Cylinder { radius, height }),
            material,
            frame,
            wireframe: false,
        });
        Some(())
    }

    /// `AddConeGeometry`.
    pub fn add_cone_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        height: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::cone(Some(*material), radius, height)?;
        let form = VisualGeometry::Primitive(Shape::Cone { radius, height });
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddRoundedBoxGeometry`: a box of side lengths `size` swept by a
    /// sphere.
    pub fn add_rounded_box_geometry(
        &mut self,
        material: &ContactMaterial,
        size: Vec3,
        sphere_radius: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape = CollisionShape::rounded_box(Some(*material), size, sphere_radius)?;
        let form = VisualGeometry::Primitive(Shape::RoundedBox {
            lengths: size,
            radius: sphere_radius,
        });
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddRoundedCylinderGeometry`: a cylinder swept by a sphere.
    pub fn add_rounded_cylinder_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        height: f64,
        sphere_radius: f64,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let shape =
            CollisionShape::rounded_cylinder(Some(*material), radius, height, sphere_radius)?;
        let form = VisualGeometry::Primitive(Shape::RoundedCylinder {
            radius,
            height,
            rim: sphere_radius,
        });
        self.attach(shape, frame, visual.map(|m| (form, m)))
    }

    /// `AddTorusGeometry`: capsules of radius `thickness` around the Y axis
    /// of `frame`, `segments` of them over `angle` degrees from X towards Z.
    /// The height of each capsule is half the outer circle divided by
    /// `segments`.
    ///
    /// C++ (`AddTorusGeometry` in `ChUtilsCreators.cpp`) steps by the integer
    /// `angle / segments`, so it adds more capsules where the division has a
    /// remainder and never returns for more segments than degrees, and it
    /// does not use the orientation. It also turns each capsule by 90 degrees
    /// about X, as for a capsule along Y, though its axis is Z, so that the
    /// capsules are parallel to the axis of the torus instead of along the
    /// ring. `compiled_quirks` does the same, except that it returns None
    /// instead of looping forever.
    #[allow(clippy::too_many_arguments)]
    pub fn add_torus_geometry(
        &mut self,
        material: &ContactMaterial,
        radius: f64,
        thickness: f64,
        segments: u32,
        angle: u32,
        frame: Frame,
        visual: Option<Material>,
        compiled_quirks: bool,
    ) -> Option<()> {
        let step = f64::from(angle) / f64::from(segments);
        let (count, step, frame) = if compiled_quirks {
            let step = angle
                .checked_div(segments)
                .filter(|&s| s > 0 || angle == 0)?;
            let count = angle.div_ceil(step.max(1));
            (
                count,
                f64::from(step),
                Frame::new(frame.position, Quat::IDENTITY),
            )
        } else {
            (segments, step, frame)
        };
        if segments == 0 || count > MAX_SHAPES {
            return None;
        }
        let height = TAU * (radius + thickness) / f64::from(segments) * 0.5;
        self.atomically(|body| {
            for i in 0..count {
                let alpha = f64::from(i) * step * PI / 180.;
                let center = Vec3::new(alpha.cos() * radius, 0., alpha.sin() * radius);
                let mut rotation = Quat::from_axis_angle(Vec3::Y, -alpha);
                if compiled_quirks {
                    rotation = rotation * Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
                }
                let local = frame * Frame::new(center, rotation);
                body.add_capsule_geometry(material, thickness, height, local, visual)?;
            }
            Some(())
        })
    }

    /// `AddTriangleGeometry`: one triangle, moved by `frame`, as a mesh with
    /// a name.
    pub fn add_triangle_geometry(
        &mut self,
        material: &ContactMaterial,
        vertices: [Vec3; 3],
        name: &str,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let mesh = TriangleMesh::new(vertices.to_vec(), vec![[0, 1, 2]]).ok()?;
        self.add_mesh(
            material,
            ConnectedAsset::from_mesh(mesh),
            name,
            frame,
            visual,
        )
    }

    /// `AddTriangleMeshGeometry`: the mesh of a Wavefront file, given its
    /// text, moved by `frame`.
    pub fn add_triangle_mesh_geometry(
        &mut self,
        material: &ContactMaterial,
        obj: &str,
        name: &str,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let mesh = ConnectedAsset::from_obj(obj, false, false).ok()?;
        self.add_mesh(material, mesh, name, frame, visual)
    }

    fn add_mesh(
        &mut self,
        material: &ContactMaterial,
        mesh: ConnectedAsset,
        name: &str,
        frame: Frame,
        visual: Option<Material>,
    ) -> Option<()> {
        let mesh = Arc::new(placed(mesh, frame)?);
        let geometry = ShapeGeometry::TriangleMesh {
            mesh: Some(mesh.mesh.clone()),
            is_static: false,
            is_convex: false,
            radius: 0.,
        };
        let shape = CollisionShape::new(geometry, Some(*material))?;
        let form = named_mesh(mesh, name)?;
        self.attach(shape, Frame::IDENTITY, visual.map(|m| (form, m)))
    }

    /// `AddTriangleMeshConvexDecomposition`: the convex hulls of the mesh of
    /// a Wavefront file, given its text, moved by `frame`. The visual shape
    /// is the mesh with `use_original_asset`, else one mesh `name_i` for
    /// each hull. The C++ argument `skin_thickness` has no effect and is
    /// left out.
    ///
    /// C++ moves the mesh and then also places its hulls by the same frame,
    /// so the collision shapes are moved twice and leave the visual shapes
    /// (`AddTriangleMeshConvexDecomposition` in `ChUtilsCreators.cpp`);
    /// `compiled_quirks` does the same.
    #[allow(clippy::too_many_arguments)]
    pub fn add_triangle_mesh_convex_decomposition(
        &mut self,
        material: &ContactMaterial,
        obj: &str,
        name: &str,
        frame: Frame,
        use_original_asset: bool,
        visual: Material,
        compiled_quirks: bool,
    ) -> Option<()> {
        let (mesh, shape) = load_convex_mesh(obj, frame, COARSE, compiled_quirks)?;
        let hulls = if compiled_quirks {
            frame
        } else {
            Frame::IDENTITY
        };
        let frames = [hulls, Frame::IDENTITY, Frame::IDENTITY];
        self.add_hulls(
            material,
            mesh.into(),
            &shape,
            name,
            frames,
            use_original_asset,
            visual,
        )
    }

    /// `AddTriangleMeshConvexDecompositionV2`: as
    /// [Self::add_triangle_mesh_convex_decomposition] with finer clusters.
    #[allow(clippy::too_many_arguments)]
    pub fn add_triangle_mesh_convex_decomposition_v2(
        &mut self,
        material: &ContactMaterial,
        obj: &str,
        name: &str,
        frame: Frame,
        use_original_asset: bool,
        visual: Material,
        compiled_quirks: bool,
    ) -> Option<()> {
        let (mesh, shape) = load_convex_mesh(obj, frame, FINE, compiled_quirks)?;
        let hulls = if compiled_quirks {
            frame
        } else {
            Frame::IDENTITY
        };
        let frames = [hulls, Frame::IDENTITY, Frame::IDENTITY];
        self.add_hulls(
            material,
            mesh.into(),
            &shape,
            name,
            frames,
            use_original_asset,
            visual,
        )
    }

    /// `AddConvexCollisionModel` with the decomposition of `mesh`, both
    /// placed by `frame`; the hulls are named after the file of the mesh.
    ///
    /// C++ leaves the original mesh at the origin of the body
    /// (`AddConvexCollisionModel` in `ChUtilsCreators.cpp`), away from its
    /// collision shapes; `compiled_quirks` does the same.
    #[allow(clippy::too_many_arguments)]
    pub fn add_convex_collision_model(
        &mut self,
        material: &ContactMaterial,
        mesh: Arc<ConnectedAsset>,
        shape: &ConvexDecompositionHacd,
        frame: Frame,
        use_original_asset: bool,
        visual: Material,
        compiled_quirks: bool,
    ) -> Option<()> {
        let original = if compiled_quirks {
            Frame::IDENTITY
        } else {
            frame
        };
        let name = mesh.filename.clone();
        let frames = [frame, frame, original];
        self.add_hulls(
            material,
            mesh,
            shape,
            &name,
            frames,
            use_original_asset,
            visual,
        )
    }

    /// The hulls at `frames[0]`, drawn as hull meshes at `frames[1]` or as
    /// the original mesh at `frames[2]`.
    #[allow(clippy::too_many_arguments)]
    fn add_hulls(
        &mut self,
        material: &ContactMaterial,
        mesh: Arc<ConnectedAsset>,
        shape: &ConvexDecompositionHacd,
        name: &str,
        [hull_frame, part_frame, mesh_frame]: [Frame; 3],
        use_original_asset: bool,
        visual: Material,
    ) -> Option<()> {
        self.atomically(|body| {
            for (c, hull) in shape.hulls().iter().enumerate() {
                body.collision
                    .add_shape(hull_shape(material, hull.points.clone())?, hull_frame)
                    .then_some(())?;
                if !use_original_asset {
                    let part = Arc::new(ConnectedAsset::from_mesh(shape.hull_mesh(c)?));
                    body.draw(
                        named_mesh(part, &format!("{name}_{c}"))?,
                        visual,
                        part_frame,
                    )?;
                }
            }
            if use_original_asset {
                body.draw(named_mesh(mesh, name)?, visual, mesh_frame)?;
            }
            Some(())
        })
    }

    fn draw(&mut self, geometry: VisualGeometry, material: Material, frame: Frame) -> Option<()> {
        let ok = unit(material) && frame.position.is_finite() && frame.rotation.is_finite();
        ok.then(|| {
            self.visuals.push(VisualShape {
                geometry,
                material: Some(material),
                frame,
                wireframe: false,
            });
        })
    }

    /// `AddConvexCollisionModel` with a list of hulls, such as that of
    /// [load_convex_hulls], and the mesh to draw, both placed by `frame`.
    pub fn add_convex_hulls_collision_model(
        &mut self,
        material: &ContactMaterial,
        mesh: Arc<ConnectedAsset>,
        hulls: &[Vec<Vec3>],
        frame: Frame,
        visual: Material,
    ) -> Option<()> {
        self.atomically(|body| {
            for hull in hulls {
                let shape = hull_shape(material, hull.clone())?;
                body.collision.add_shape(shape, frame).then_some(())?;
            }
            let name = mesh.filename.clone();
            body.draw(named_mesh(mesh, &name)?, visual, frame)
        })
    }

    /// `AddBoxContainer`: walls of the given thickness around a box of inner
    /// dimensions `size` with its center at the origin of `frame`. The order
    /// is Z-, Z+, X-, X+, Y-, Y+. None also for a face value outside -1 to 2.
    pub fn add_box_container(
        &mut self,
        material: &ContactMaterial,
        frame: Frame,
        size: Vec3,
        thickness: f64,
        faces: Faces,
        visual: Option<Material>,
    ) -> Option<()> {
        if faces.iter().any(|f| !(-1..=2).contains(f)) {
            return None;
        }
        let [x, y, z] = faces;
        let sides = [
            (z, Vec3::Z, size.z, Vec3::new(size.x, size.y, thickness)),
            (x, Vec3::X, size.x, Vec3::new(thickness, size.y, size.z)),
            (y, Vec3::Y, size.y, Vec3::new(size.x, thickness, size.z)),
        ];
        self.atomically(|body| {
            for (face, axis, length, wall) in sides {
                for sign in [-1, 1] {
                    if face == sign || face == 2 {
                        let distance = length / 2. + thickness / 2.;
                        let center = axis * (f64::from(sign) * distance);
                        let f = frame * Frame::new(center, Quat::IDENTITY);
                        body.add_box_geometry(material, wall, f, visual)?;
                    }
                }
            }
            Some(())
        })
    }
}

impl CreatedBody {
    /// `CreateBoxContainer`: a fixed body with a bottom, four sides and,
    /// when closed, a top. The upper face of the bottom is at the origin of
    /// the body.
    pub fn create_box_container(material: &ContactMaterial, c: &BoxContainer) -> Option<Self> {
        let mut body = Self {
            name: "container_body".into(),
            frame: finite(c.frame)?,
            fixed: true,
            collide: c.collide,
            ..Self::default()
        };
        let (size, t) = (c.size, c.thickness);
        let lap = if c.overlap { t } else { 0. };
        let (half, ht) = (size / 2., t / 2.);
        let floor = Vec3::new(size.x + lap, size.y + lap, t);
        let side_x = Vec3::new(t, size.y + lap, size.z + lap);
        let side_y = Vec3::new(size.x + lap, t, size.z + lap);
        let mut walls = vec![
            (floor, Vec3::new(0., 0., -ht)),
            (side_x, Vec3::new(-half.x - ht, 0., half.z)),
            (side_x, Vec3::new(half.x + ht, 0., half.z)),
            (side_y, Vec3::new(0., -half.y - ht, half.z)),
            (side_y, Vec3::new(0., half.y + ht, half.z)),
        ];
        if c.closed {
            walls.push((floor, Vec3::new(0., 0., half.z * 2. + ht)));
        }
        for (size, center) in walls {
            let frame = Frame::new(center, Quat::IDENTITY);
            body.shapes
                .add_box_geometry(material, size, frame, DEFAULT_VISUAL)?;
        }
        for shape in &mut body.shapes.visuals {
            shape.wireframe = c.wireframe;
        }
        Some(body)
    }

    /// `CreateCylindricalContainerFromBoxes`: a fixed body with a ring of
    /// plates tangent to the inner radius, an optional bottom and an
    /// optional top. Plate i has its center at the angle 2π i / n from Y
    /// towards X. The collision envelope is a fifth of the thickness. None
    /// also for fewer than three or more than [MAX_SHAPES] plates.
    pub fn create_cylindrical_container_from_boxes(
        material: &ContactMaterial,
        c: &CylindricalContainer,
    ) -> Option<Self> {
        if !(3..=MAX_SHAPES).contains(&c.num_boxes) {
            return None;
        }
        let mut body = Self {
            frame: finite(c.frame)?,
            fixed: true,
            collide: c.collide,
            ..Self::default()
        };
        let (n, t) = (f64::from(c.num_boxes), c.thickness);
        let lap = if c.overlap { t } else { 0. };
        let side = c.radius * 2. * (PI / n).tan();
        let plate = Vec3::new(side + t / 2., t, c.height + lap);
        let distance = c.radius + t / 2.;
        for i in 0..c.num_boxes {
            let angle = f64::from(i) * (TAU / n);
            let center = Vec3::new(
                angle.sin() * distance,
                angle.cos() * distance,
                c.height / 2.,
            );
            let frame = Frame::new(center, Quat::from_axis_angle(Vec3::Z, -angle));
            let visible = !c.partial_visualization || angle > FRAC_PI_2;
            let visual = DEFAULT_VISUAL.filter(|_| visible);
            body.shapes
                .add_box_geometry(material, plate, frame, visual)?;
        }
        let width = 2. * (c.radius + t);
        for (wanted, z) in [(c.bottom, -t / 2.), (c.closed, c.height + t / 2.)] {
            if !wanted {
                continue;
            }
            let frame = Frame::new(Vec3::new(0., 0., z), Quat::IDENTITY);
            let shapes = &mut body.shapes;
            if c.is_box_base {
                let size = Vec3::new(width, width, t);
                shapes.add_box_geometry(material, size, frame, DEFAULT_VISUAL)?;
            } else {
                let radius = c.radius + t;
                shapes.add_cylinder_geometry(material, radius, t, frame, DEFAULT_VISUAL)?;
            }
        }
        let envelope = (0.2 * t) as f32;
        body.shapes.collision.set_envelope(envelope).then_some(body)
    }

    /// `AddTriangleMeshConvexDecompositionSplit`: one free body for each
    /// convex hull of the mesh of a Wavefront file, given its text, moved by
    /// `frame`. Each body has its origin at the center of mass of its hull
    /// and the axes of the world, a visual mesh `name_i` without a material,
    /// and the share of `total_mass` (kg) of its volume.
    ///
    /// C++ (`AddTriangleMeshConvexDecompositionSplit` in
    /// `ChUtilsCreators.cpp`) sets the volume as mass, scales only the
    /// inertia by `total_mass`, drops the products of inertia, puts every
    /// body at `frame`, though its hull is already moved, places the
    /// centered hull by `frame` a third time and leaves the visual mesh
    /// where it is. `compiled_quirks` does the same.
    ///
    /// None for an invalid file, a mass that is not positive or a hull
    /// without volume.
    pub fn add_triangle_mesh_convex_decomposition_split(
        material: &ContactMaterial,
        obj: &str,
        name: &str,
        frame: Frame,
        total_mass: f64,
        compiled_quirks: bool,
    ) -> Option<Vec<Self>> {
        if !(total_mass > 0. && total_mass.is_finite()) {
            return None;
        }
        let parameters = HacdParameters {
            small_cluster_percent: 0.1,
            ..FINE
        };
        let (_, shape) = load_convex_mesh(obj, frame, parameters, compiled_quirks)?;
        let mut parts = Vec::new();
        let mut volume = 0.;
        for (c, hull) in shape.hulls().iter().enumerate() {
            let mesh = shape.hull_mesh(c)?;
            let p = mesh.mass_properties_unchecked(true, 1.)?;
            volume += p.mass;
            parts.push((hull, mesh, p));
        }
        let scale = 1. / volume;
        if !(scale > 0. && scale.is_finite()) {
            return None;
        }
        let mut out = Vec::with_capacity(parts.len());
        for (c, (hull, mut mesh, p)) in parts.into_iter().enumerate() {
            let inertia = p.inertia.map(|row| row.map(|x| x * scale * total_mass));
            let centered = |v: &Vec3| *v - p.center;
            let mut body = Self {
                collide: true,
                ..Self::default()
            };
            let place = if compiled_quirks {
                body.mass = p.mass;
                body.frame = frame;
                let [x, y, z] = [0, 1, 2].map(|i| inertia[i][i]);
                body.inertia = diagonal(Vec3::new(x, y, z));
                frame
            } else {
                body.mass = p.mass * scale * total_mass;
                body.frame = Frame::new(p.center, Quat::IDENTITY);
                body.inertia = Tensor::from_matrix(inertia)?;
                let vertices = mesh.vertices().iter().map(centered).collect();
                mesh.replace_vertices(vertices).ok()?;
                Frame::IDENTITY
            };
            let points = hull.points.iter().map(centered).collect();
            let shapes = &mut body.shapes;
            shapes
                .collision
                .add_shape(hull_shape(material, points)?, place)
                .then_some(())?;
            let mesh = Arc::new(ConnectedAsset::from_mesh(mesh));
            shapes.visuals.push(VisualShape {
                geometry: named_mesh(mesh, &format!("{name}_{c}"))?,
                material: None,
                frame: Frame::IDENTITY,
                wireframe: false,
            });
            out.push(body);
        }
        Some(out)
    }
}

fn finite(frame: Frame) -> Option<Frame> {
    (frame.position.is_finite() && frame.rotation.is_finite()).then_some(frame)
}
