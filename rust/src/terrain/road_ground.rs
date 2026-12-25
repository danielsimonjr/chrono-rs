//! The ground body that `Initialize` of `RandomSurfaceTerrain` and
//! `ObsModTerrain` builds: a collision mesh of the uneven road with flat
//! lanes beside it (`EnableCollisionMesh`) and its visual shapes
//! (`VisualisationType`).
//!
//! Based on `src/chrono_vehicle/terrain/{RandomSurfaceTerrain,ObsModTerrain}.cpp`
//! (Project Chrono, BSD-3-Clause). A [Body] has one collision shape, so the
//! ground is one fixed body for each shape; fixed bodies have no contact with
//! each other.
use super::{RandomSurface, RandomSurfaceMesh, Surface, Terrain};
use crate::{
    assets::shape::{LineShape, ShapeLine, TriangleMeshShape},
    curve::BezierCurve,
    geometry::CollisionMesh,
    line_bezier::LineBezier,
    math::Vec3,
    physics::{Body, Material},
    rays::Material as VisualMaterial,
    surface::{ConnectedAsset, TriangleMesh},
};
use std::sync::Arc;

/// Height of the flat lanes in m.
const THICKNESS: f64 = 1.;
/// Length of the lane behind an obstacle in m.
const END_LENGTH: f64 = 10.;
/// Longest start lane in m; the C++ classes have no limit.
const MAX_LANE: f64 = 1e4;

/// `VisualisationType` of the two terrains. `ObsModTerrain` has no lines.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RoadVisual {
    None,
    /// The curves of the two track edges.
    Lines,
    #[default]
    Mesh,
}

impl RoadVisual {
    /// 0 none, 1 lines, 2 mesh, as `RandomSurfaceTerrain::VisualisationType`.
    pub fn from_index(index: u32) -> Option<Self> {
        [Self::None, Self::Lines, Self::Mesh]
            .get(index as usize)
            .copied()
    }
}

/// The arguments of `EnableCollisionMesh`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RoadCollision {
    /// Contact material of every shape of the ground.
    pub material: Material,
    /// Length in m of the flat lane before the uneven part; 0 for none. An
    /// obstacle with this lane also has a lane of 10 m behind it.
    pub start_length: f64,
    /// Radius in m by which the mesh is thickened.
    pub sweep_radius: f64,
}

/// A flat lane: a box with its center and full lengths in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadBox {
    pub center: Vec3,
    pub lengths: Vec3,
}

/// A visual shape of the ground, at the ground frame.
#[derive(Clone, Debug)]
pub enum RoadShape {
    Mesh(TriangleMeshShape),
    Line(LineShape),
    Box(RoadBox),
}

/// The ground of a road, see [RandomSurface::ground] and
/// [Terrain::obstacle_ground].
#[derive(Clone, Debug)]
pub struct RoadGround {
    /// The road surface, for a mesh in `shapes` or a collision mesh.
    pub mesh: Option<RandomSurfaceMesh>,
    /// The lanes of the collision model.
    pub boxes: Vec<RoadBox>,
    pub collision: Option<RoadCollision>,
    /// The visual shapes in the order of the C++ class.
    pub shapes: Vec<RoadShape>,
}

impl RoadGround {
    /// The collision shapes as fixed bodies at the origin, the mesh first and
    /// then each lane. Empty without collision; None for a mesh above
    /// [CollisionMesh::MAX_ELEMENTS] vertices or faces.
    pub fn bodies(&self) -> Option<Vec<Body>> {
        let Some(c) = self.collision else {
            return Some(Vec::new());
        };
        let mesh = self.mesh.as_ref()?;
        let surface = TriangleMesh::new(mesh.vertices.clone(), mesh.faces.clone()).ok()?;
        let mut road = Body::new(1., Vec3::ZERO).ok()?;
        road.mesh = Some(CollisionMesh::new(surface)?);
        road.mesh_sweep_radius = c.sweep_radius;
        let mut bodies = vec![road];
        for lane in &self.boxes {
            bodies.push(Body::cuboid(1., lane.center, lane.lengths).ok()?);
        }
        for body in &mut bodies {
            body.fixed = true;
            body.material = c.material;
            body.validate().ok()?;
        }
        Some(bodies)
    }
}

fn valid(c: &RoadCollision) -> bool {
    (0.0..=MAX_LANE).contains(&c.start_length)
        && (0.0..=f64::from(f32::MAX)).contains(&c.sweep_radius)
}

fn mesh_shape(mesh: &RandomSurfaceMesh, color: Option<Vec3>) -> Option<RoadShape> {
    let surface = TriangleMesh::new(mesh.vertices.clone(), mesh.faces.clone()).ok()?;
    let mut asset = ConnectedAsset::from_mesh(surface);
    asset.normals = mesh.normals.clone();
    asset.normal_indices = mesh.faces.iter().map(|f| f.map(Some)).collect();
    let mut shape = TriangleMeshShape::new(Arc::new(asset));
    shape.set_name("ISO_track")?;
    if let Some(diffuse) = color {
        let mut material = VisualMaterial::default();
        material.set_diffuse_color(diffuse)?;
        shape.properties.add_material(material)?;
    }
    Some(RoadShape::Mesh(shape))
}

// The lane of `length` metres that ends or starts at `x`, on top at `z`.
fn lane(x: f64, length: f64, width: f64, y: f64, z: f64) -> RoadBox {
    RoadBox {
        center: Vec3::new(x + length / 2., y, z - THICKNESS / 2.),
        lengths: Vec3::new(length.abs(), width, THICKNESS),
    }
}

impl RandomSurface {
    /// The ground body of `Initialize` with the given visualization, and with
    /// the collision model of `EnableCollisionMesh`.
    ///
    /// The mesh and the curves are those of [Self::mesh] and [Self::curves].
    /// In the compiled class they lack the height offset
    /// (RandomSurfaceTerrain.cpp:475), so the lane, which has it, is not in
    /// line with the mesh, and the left curve has the name of the right one
    /// (line 89); [Self::set_compiled_quirks] reproduces both. None
    /// before a surface is generated, for a negative or excessive length or
    /// radius, and for a collision mesh above [CollisionMesh::MAX_ELEMENTS],
    /// which a lane longer than 546 m exceeds.
    pub fn ground(
        &self,
        visual: RoadVisual,
        collision: Option<RoadCollision>,
    ) -> Option<RoadGround> {
        if !self.is_generated() || collision.is_some_and(|c| !valid(&c)) {
            return None;
        }
        if collision.is_some() && (self.nodes() - 1) * 12 > CollisionMesh::MAX_ELEMENTS {
            return None;
        }
        let mesh = if visual == RoadVisual::Mesh || collision.is_some() {
            Some(self.mesh()?)
        } else {
            None
        };
        let mut shapes = Vec::new();
        match visual {
            RoadVisual::None => {}
            RoadVisual::Mesh => shapes.push(mesh_shape(mesh.as_ref()?, None)?),
            RoadVisual::Lines => {
                let (left, right): (Vec<_>, Vec<_>) = self.curves()?.into_iter().unzip();
                let points = u32::try_from(3 * left.len()).ok()?.max(400);
                // RandomSurfaceTerrain.cpp:89 names the left curve twice.
                let names = if self.compiled_quirks() {
                    ["rightContour", ""]
                } else {
                    ["leftContour", "rightContour"]
                };
                for (name, knots) in names.into_iter().zip([left, right]) {
                    let line = LineBezier::new(BezierCurve::new(knots, false)?);
                    let mut shape = LineShape::new(ShapeLine::Bezier(Arc::new(line)));
                    shape.set_name(name)?;
                    shape.set_num_render_points(points)?;
                    shapes.push(RoadShape::Line(shape));
                }
            }
        }
        let mut boxes = Vec::new();
        if let Some(c) = collision.filter(|c| c.start_length > 0.) {
            let (width, height) = self.lane_size();
            boxes.push(lane(0., -c.start_length, width, 0., height));
        }
        shapes.extend(boxes.iter().copied().map(RoadShape::Box));
        Some(RoadGround {
            mesh,
            boxes,
            collision,
            shapes,
        })
    }
}

impl Terrain {
    /// The ground body of `ObsModTerrain::Initialize` for the obstacle of
    /// [Self::add_obstacle], with a mesh in the visual shapes when
    /// `visual_mesh`, and with the collision model of `EnableCollisionMesh`.
    ///
    /// The compiled class leaves the height offset out of the mesh
    /// (ObsModTerrain.cpp:221), and its collision model adds the mesh to the
    /// visual shapes also with `NONE` and a second time with `MESH`
    /// (ObsModTerrain.cpp:252); `compiled_quirks` reproduces both. None
    /// without an obstacle and for a negative or excessive length or radius.
    pub fn obstacle_ground(
        &self,
        visual_mesh: bool,
        collision: Option<RoadCollision>,
        compiled_quirks: bool,
    ) -> Option<RoadGround> {
        if collision.is_some_and(|c| !valid(&c)) {
            return None;
        }
        let obstacle = self.patches.iter().find_map(|p| match &p.surface {
            Surface::Obstacle(o) => Some(o),
            _ => None,
        })?;
        let base = obstacle.origin;
        let mut mesh = obstacle.mesh();
        if compiled_quirks {
            for v in &mut mesh.vertices {
                v.z -= base.z;
            }
        }
        let count = if compiled_quirks {
            usize::from(visual_mesh) + usize::from(collision.is_some())
        } else {
            usize::from(visual_mesh)
        };
        let mut shapes = Vec::new();
        for _ in 0..count {
            shapes.push(mesh_shape(&mesh, Some(Vec3::new(0.6, 0.6, 0.8)))?);
        }
        let mut boxes = Vec::new();
        if let Some(c) = collision.filter(|c| c.start_length > 0.) {
            let width = mesh.vertices[3].y - mesh.vertices[0].y;
            let end = mesh.vertices[12].x;
            boxes.push(lane(base.x, -c.start_length, width, base.y, base.z));
            boxes.push(lane(end, END_LENGTH, width, base.y, base.z));
        }
        shapes.extend(boxes.iter().copied().map(RoadShape::Box));
        let used = visual_mesh || collision.is_some();
        Some(RoadGround {
            mesh: used.then_some(mesh),
            boxes,
            collision,
            shapes,
        })
    }
}
