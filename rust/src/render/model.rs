// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The shapes of `ChVisualModel` as scene objects, following `PopulateVisualShapesFixed` in
//! `chrono_vsg/ChVisualSystemVSG.cpp`.
use super::{
    scene::{Object, Scene},
    shapes::{self, Barrel, Geometry, Segments, DIVISIONS},
};
use crate::{
    assets::{self, vsg},
    color::Color,
    geometry::{Aabb, AnyGeometry},
    glyphs::GlyphBuffer,
    line_path::LinePath,
    line_spline::Line,
    math::{Frame, Vec3},
    nurbs_surface::NurbsSurface,
    surface::TriangleMesh,
};
use std::collections::HashMap;

/// The primitive shapes of `chrono/assets`. Axes of revolution are Z, except for the barrel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// Side lengths.
    Box(Vec3),
    /// A box whose texture holds the six faces in a cross layout. The C++ selects this shape
    /// when the name of the texture file contains `cubetexture`.
    Die(Vec3),
    Sphere(f64),
    /// Semiaxes.
    Ellipsoid(Vec3),
    Cylinder {
        radius: f64,
        height: f64,
    },
    /// HEIGHT is the length of the cylinder part.
    Capsule {
        radius: f64,
        height: f64,
    },
    Cone {
        radius: f64,
        height: f64,
    },
    RoundedBox {
        lengths: Vec3,
        radius: f64,
    },
    RoundedCylinder {
        radius: f64,
        height: f64,
        rim: f64,
    },
    Barrel(Barrel),
}

/// ChVisualShape::Type names in the C++ order, as GetTypeAsString gives them.
pub const SHAPE_TYPES: [&str; 17] = [
    "BARREL",
    "BOX",
    "CAPSULE",
    "CONE",
    "CYLINDER",
    "DIE",
    "ELLIPSOID",
    "GLYPH",
    "LINE",
    "MODELFILE",
    "PATH",
    "ROUNDEDBOX",
    "ROUNDEDCYL",
    "SPHERE",
    "SURFACE",
    "TRIANGLEMESH",
    "UNKNOWN_SHAPE",
];

/// ChVisualShape::ReportUnsupported: true the first time that a back-end
/// meets a shape type it cannot draw, when C++ prints its warning, and
/// false for each later report of the same pair.
pub fn report_unsupported(
    reported: &mut std::collections::HashSet<String>,
    type_name: &str,
    backend: &str,
) -> bool {
    reported.insert(format!("{backend}/{type_name}"))
}

impl Shape {
    /// The constructors from a geometry object: ChVisualShapeBox(const ChBox&),
    /// ChVisualShapeSphere(const ChSphere&) and those of ChEllipsoid, ChCylinder, ChCapsule,
    /// ChCone, ChRoundedBox and ChRoundedCylinder. The default geometry gives zero sizes.
    /// None for a geometry that no primitive shape wraps.
    pub fn from_geometry(geometry: &AnyGeometry) -> Option<Self> {
        let z = Vec3::new(0., 0., 0.);
        Some(match geometry {
            AnyGeometry::Box(b) => Self::Box(b.map_or(z, |b| b.lengths())),
            AnyGeometry::Sphere(s) => Self::Sphere(s.map_or(0., |s| s.radius())),
            AnyGeometry::Ellipsoid(e) => Self::Ellipsoid(e.map_or(z, |e| e.semiaxes())),
            AnyGeometry::Cylinder(c) => Self::Cylinder {
                radius: c.map_or(0., |c| c.radius()),
                height: c.map_or(0., |c| c.height()),
            },
            AnyGeometry::Capsule(c) => Self::Capsule {
                radius: c.map_or(0., |c| c.radius()),
                height: c.map_or(0., |c| c.height()),
            },
            AnyGeometry::Cone(c) => Self::Cone {
                radius: c.map_or(0., |c| c.radius()),
                height: c.map_or(0., |c| c.height()),
            },
            AnyGeometry::RoundedBox(b) => Self::RoundedBox {
                lengths: b.map_or(z, |b| b.lengths()),
                radius: b.map_or(0., |b| b.sphere_radius()),
            },
            AnyGeometry::RoundedCylinder(c) => Self::RoundedCylinder {
                radius: c.map_or(0., |c| c.radius()),
                height: c.map_or(0., |c| c.height()),
                rim: c.map_or(0., |c| c.sphere_radius()),
            },
            _ => return None,
        })
    }

    /// `GetGeometry` of the primitive shapes. None for the other shapes, and for sizes that
    /// the geometry object refuses (negative or not finite).
    pub fn geometry(&self) -> Option<AnyGeometry> {
        use crate::geometry::{
            Capsule, Cone, Cuboid, Cylinder, Ellipsoid, RoundedBox, RoundedCylinder, Sphere,
        };
        Some(match *self {
            Self::Box(l) => AnyGeometry::Box(Some(Cuboid::sized(l)?)),
            Self::Sphere(r) => AnyGeometry::Sphere(Some(Sphere::sized(r)?)),
            Self::Ellipsoid(a) => AnyGeometry::Ellipsoid(Some(Ellipsoid::sized(a * 2.)?)),
            Self::Cylinder { radius, height } => {
                AnyGeometry::Cylinder(Some(Cylinder::sized(radius, height)?))
            }
            Self::Capsule { radius, height } => {
                AnyGeometry::Capsule(Some(Capsule::sized(radius, height)?))
            }
            Self::Cone { radius, height } => AnyGeometry::Cone(Some(Cone::sized(radius, height)?)),
            Self::RoundedBox { lengths, radius } => {
                AnyGeometry::RoundedBox(Some(RoundedBox::sized(lengths, radius)?))
            }
            Self::RoundedCylinder {
                radius,
                height,
                rim,
            } => AnyGeometry::RoundedCylinder(Some(RoundedCylinder::sized(radius, height, rim)?)),
            _ => return None,
        })
    }

    /// The default construction of the C++ class of a type name: zero sizes.
    /// None for a type that is not a primitive.
    pub fn zero(type_name: &str) -> Option<Self> {
        let z = Vec3::new(0., 0., 0.);
        Some(match type_name {
            "BOX" => Self::Box(z),
            "DIE" => Self::Die(z),
            "SPHERE" => Self::Sphere(0.),
            "ELLIPSOID" => Self::Ellipsoid(z),
            "CYLINDER" => Self::Cylinder {
                radius: 0.,
                height: 0.,
            },
            "CAPSULE" => Self::Capsule {
                radius: 0.,
                height: 0.,
            },
            "CONE" => Self::Cone {
                radius: 0.,
                height: 0.,
            },
            "ROUNDEDBOX" => Self::RoundedBox {
                lengths: z,
                radius: 0.,
            },
            "ROUNDEDCYL" => Self::RoundedCylinder {
                radius: 0.,
                height: 0.,
                rim: 0.,
            },
            "BARREL" => Self::Barrel(Barrel {
                low: 0.,
                high: 0.,
                vertical: 0.,
                horizontal: 0.,
                offset: 0.,
            }),
            _ => return None,
        })
    }

    /// GetTypeAsString of the C++ class of the shape.
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Box(_) => "BOX",
            Self::Die(_) => "DIE",
            Self::Sphere(_) => "SPHERE",
            Self::Ellipsoid(_) => "ELLIPSOID",
            Self::Cylinder { .. } => "CYLINDER",
            Self::Capsule { .. } => "CAPSULE",
            Self::Cone { .. } => "CONE",
            Self::RoundedBox { .. } => "ROUNDEDBOX",
            Self::RoundedCylinder { .. } => "ROUNDEDCYL",
            Self::Barrel(_) => "BARREL",
        }
    }

    /// GetLengths of a box, a die or a rounded box.
    pub fn lengths(&self) -> Option<Vec3> {
        match *self {
            Self::Box(l) | Self::Die(l) | Self::RoundedBox { lengths: l, .. } => Some(l),
            _ => None,
        }
    }

    /// GetHalflengths of a box, a die or a rounded box.
    pub fn half_lengths(&self) -> Option<Vec3> {
        self.lengths().map(|l| l * 0.5)
    }

    /// GetRadius of a sphere, cylinder, capsule, cone or rounded cylinder.
    pub fn radius(&self) -> Option<f64> {
        match *self {
            Self::Sphere(radius)
            | Self::Cylinder { radius, .. }
            | Self::Capsule { radius, .. }
            | Self::Cone { radius, .. }
            | Self::RoundedCylinder { radius, .. } => Some(radius),
            _ => None,
        }
    }

    /// GetHeight of a cylinder, capsule (its cylinder part), cone or rounded cylinder.
    pub fn height(&self) -> Option<f64> {
        match *self {
            Self::Cylinder { height, .. }
            | Self::Capsule { height, .. }
            | Self::Cone { height, .. }
            | Self::RoundedCylinder { height, .. } => Some(height),
            _ => None,
        }
    }

    /// GetLength of a capsule: the height plus both caps.
    pub fn length(&self) -> Option<f64> {
        match *self {
            Self::Capsule { radius, height } => Some(height + 2. * radius),
            _ => None,
        }
    }

    /// GetSemiaxes of an ellipsoid.
    pub fn semiaxes(&self) -> Option<Vec3> {
        match *self {
            Self::Ellipsoid(a) => Some(a),
            _ => None,
        }
    }

    /// GetAxes of an ellipsoid: twice the semiaxes.
    pub fn axes(&self) -> Option<Vec3> {
        self.semiaxes().map(|a| a * 2.)
    }

    /// GetSphereRadius of a rounded box or a rounded cylinder.
    pub fn sphere_radius(&self) -> Option<f64> {
        match *self {
            Self::RoundedBox { radius, .. } => Some(radius),
            Self::RoundedCylinder { rim, .. } => Some(rim),
            _ => None,
        }
    }

    /// GetBoundingBox in the frame of the shape, from the geometry of
    /// `chrono/geometry`. None for a zero or invalid size, which the
    /// geometry refuses (C++ gives the degenerate box there).
    pub fn bounding_box(&self) -> Option<Aabb> {
        use crate::geometry::{
            Capsule, Cone, Cuboid, Cylinder, Ellipsoid, RoundedBox, RoundedCylinder, Sphere,
        };
        Some(match *self {
            Self::Box(l) | Self::Die(l) => Cuboid::new(l)?.bounds(),
            Self::Sphere(r) => Sphere::new(r)?.bounds(),
            Self::Ellipsoid(a) => Ellipsoid::new(a * 2.)?.properties().bounds,
            Self::Cylinder { radius, height } => {
                Cylinder::new(radius, height)?.bounds(Frame::IDENTITY)
            }
            Self::Capsule { radius, height } => {
                Capsule::new(radius, height)?.bounds(Frame::IDENTITY)
            }
            Self::Cone { radius, height } => Cone::new(radius, height)?.properties().bounds,
            Self::RoundedBox { lengths, radius } => {
                RoundedBox::new(lengths, radius)?.properties().bounds
            }
            Self::RoundedCylinder {
                radius,
                height,
                rim,
            } => {
                RoundedCylinder::new(radius, height, rim)?
                    .properties()
                    .bounds
            }
            Self::Barrel(b) => b.bounding_box(),
        })
    }
}

impl Shape {
    /// Each value that defines the size.
    fn sizes(&self) -> [f64; 5] {
        let xyz = |v: Vec3, w: f64| [v.x, v.y, v.z, w, 0.];
        match *self {
            Self::Box(v) | Self::Die(v) | Self::Ellipsoid(v) => xyz(v, 0.),
            Self::Sphere(r) => [r, 0., 0., 0., 0.],
            Self::Cylinder { radius, height }
            | Self::Capsule { radius, height }
            | Self::Cone { radius, height } => [radius, height, 0., 0., 0.],
            Self::RoundedBox { lengths, radius } => xyz(lengths, radius),
            Self::RoundedCylinder {
                radius,
                height,
                rim,
            } => [radius, height, rim, 0., 0.],
            Self::Barrel(b) => [b.low, b.high, b.vertical, b.horizontal, b.offset],
        }
    }

    fn valid(&self) -> bool {
        matches!(self, Self::Barrel(_)) || self.sizes().iter().all(|v| (0.0..1e9).contains(v))
    }

    /// The buffer that all shapes with the same key share.
    fn build(&self) -> Option<Geometry> {
        Some(match *self {
            Self::Box(_) => shapes::unit_box(),
            Self::Die(_) => shapes::unit_die(),
            Self::Sphere(_) | Self::Ellipsoid(_) => shapes::unit_sphere(DIVISIONS),
            Self::Cylinder { .. } => shapes::unit_cylinder(DIVISIONS),
            Self::Cone { .. } => shapes::unit_cone(DIVISIONS),
            Self::Capsule { radius, height } => shapes::capsule(radius, height, DIVISIONS),
            Self::RoundedBox { lengths, radius } => shapes::rounded_box(lengths, radius, DIVISIONS),
            Self::RoundedCylinder {
                radius,
                height,
                rim,
            } => shapes::rounded_cylinder(radius, height, rim, DIVISIONS),
            Self::Barrel(b) => shapes::barrel(b)?,
        })
    }

    /// The scale of an instance of the shared buffer.
    fn scale(&self) -> Vec3 {
        let one = Vec3::new(1., 1., 1.);
        match *self {
            Self::Box(lengths) | Self::Die(lengths) => lengths * 0.5,
            Self::Sphere(r) => one * r,
            Self::Ellipsoid(axes) => axes,
            Self::Cylinder { radius, height } | Self::Cone { radius, height } => {
                Vec3::new(radius, radius, height)
            }
            _ => one,
        }
    }

    fn key(&self) -> [u64; 6] {
        let kind = match self {
            Self::Box(_) => 0,
            Self::Die(_) => 1,
            Self::Sphere(_) | Self::Ellipsoid(_) => 2,
            Self::Cylinder { .. } => 3,
            Self::Cone { .. } => 4,
            Self::Capsule { .. } => 5,
            Self::RoundedBox { .. } => 6,
            Self::RoundedCylinder { .. } => 7,
            Self::Barrel(_) => 8,
        };
        let mut key = [kind; 6];
        // The other shapes have one buffer for all sizes.
        if kind > 4 {
            for (k, v) in key[1..].iter_mut().zip(self.sizes()) {
                *k = v.to_bits();
            }
        }
        key
    }
}

fn point(p: [f32; 3]) -> Vec3 {
    Vec3::new(p[0].into(), p[1].into(), p[2].into())
}

/// Convert packed ARGB, the vertex color of Irrlicht.
fn argb(c: u32) -> [f32; 4] {
    [16, 8, 0, 24].map(|shift| (c >> shift & 255) as f32 / 255.)
}

impl Scene {
    /// Prepare an object for a primitive shape. Add it with [Scene::add_object].
    pub fn shape(&mut self, shape: Shape, material: usize) -> Option<Object> {
        if !shape.valid() {
            return None;
        }
        let key = shape.key();
        let mesh = match self.shared.get(&key) {
            Some(&mesh) => mesh,
            None => {
                let mesh = self.add_geometry(&shape.build()?, &[])?;
                self.shared.insert(key, mesh);
                mesh
            }
        };
        Some(Object::new(mesh, material).at(Frame::IDENTITY, shape.scale()))
    }

    /// `ChVisualShapeTriangleMesh` without materials: flat faces in one color.
    pub fn add_soup(&mut self, mesh: &TriangleMesh) -> Option<usize> {
        self.add_geometry(&shapes::soup(mesh), &[])
    }

    /// Add the attributes that [assets::VisualModel::mesh_buffers] prepares, one triangle for
    /// each three vertices.
    pub fn add_mesh_buffers(&mut self, b: &assets::MeshBuffers) -> Option<usize> {
        let n = b.positions.len();
        let geometry = Geometry {
            positions: b.positions.clone(),
            normals: b.normals.clone(),
            uv: vec![[0.; 2]; n],
            indices: (0..n as u32).collect(),
        };
        self.add_geometry(&geometry, &b.colors)
    }

    /// The buffers and instances of a [vsg::Scene]. Returns one object for each draw.
    pub fn add_vsg(&mut self, scene: &vsg::Scene, material: usize) -> Option<Vec<usize>> {
        let mut meshes = vec![];
        for b in scene.buffers() {
            let geometry = Geometry {
                positions: b.attributes.positions.clone(),
                normals: b.attributes.normals.clone(),
                uv: b.uv.clone(),
                indices: b.indices.clone(),
            };
            meshes.push(self.add_geometry(&geometry, &b.attributes.colors)?);
        }
        scene
            .draws()
            .iter()
            .map(|d| {
                self.add_object(Object {
                    frame: d.frame(),
                    visible: d.visible,
                    double_sided: true,
                    ..Object::new(meshes[d.buffer], material)
                })
            })
            .collect()
    }

    /// Copy new poses and visibility from the draws of a [vsg::Scene].
    pub fn update_vsg(&mut self, scene: &vsg::Scene, objects: &[usize]) -> bool {
        scene.draws().len() == objects.len()
            && scene
                .draws()
                .iter()
                .zip(objects)
                .all(|(d, &id)| self.set_pose(id, d.frame()) && self.set_visible(id, d.visible))
    }

    /// `ChVisualShapeSurface`: four sections for each unit of the resolution.
    pub fn add_surface(&mut self, s: &NurbsSurface, resolution: [usize; 2]) -> Option<usize> {
        let at = |u: f64, v: f64| Some((s.evaluate(u, v)?, s.normal(u, v)?));
        self.add_geometry(&shapes::surface_patch(resolution, at)?, &[])
    }

    fn add_strip(&mut self, points: &[Vec3], color: Color) -> Option<usize> {
        let segments = shapes::strip(points);
        let colors = vec![[color; 2]; segments.len()];
        self.add_lines(&segments, &colors)
    }

    /// `ChVisualShapeLine`: a strip through COUNT points.
    pub fn add_line(&mut self, line: &impl Line, count: usize, color: Color) -> Option<usize> {
        let sample = line.irrlicht_line(count, color)?;
        let points: Vec<Vec3> = sample.positions.into_iter().map(point).collect();
        self.add_strip(&points, color)
    }

    /// `ChVisualShapePath`: a strip through COUNT points at equal time steps.
    pub fn add_path(&mut self, path: &LinePath, count: usize, color: Color) -> Option<usize> {
        if !(2..=1 << 16).contains(&count) {
            return None;
        }
        let step = path.duration() / (count - 1) as f64;
        let points: Option<Vec<Vec3>> =
            (0..count).map(|i| path.evaluate(i as f64 * step)).collect();
        self.add_strip(&points?, color)
    }

    /// `ChGlyphs`. A buffer in wireframe mode becomes lines, any other buffer becomes triangles.
    pub fn add_glyphs(&mut self, b: &GlyphBuffer) -> Option<usize> {
        let n = b.positions.len();
        if b.argb.len() != n || !b.indices.iter().all(|&i| (i as usize) < n) {
            return None;
        }
        let colors: Vec<_> = b.argb.iter().map(|&c| argb(c)).collect();
        if !b.wireframe {
            let geometry = Geometry {
                positions: b.positions.clone(),
                normals: b.normals.clone(),
                uv: b.uv.clone(),
                indices: b.indices.clone(),
            };
            return self.add_geometry(&geometry, &colors);
        }
        // A degenerate triangle draws one line. Drop its edge of length zero.
        let edges: Vec<_> = shapes::edges(&b.indices)
            .into_iter()
            .map(|e| e.map(|i| i as usize))
            .filter(|&[i, j]| b.positions[i] != b.positions[j])
            .collect();
        let segments: Segments = edges
            .iter()
            .map(|e| e.map(|i| point(b.positions[i])))
            .collect();
        let color = |i: usize| Color::new(colors[i][0], colors[i][1], colors[i][2]);
        let colors: Vec<_> = edges.iter().map(|e| e.map(color)).collect();
        self.add_lines(&segments, &colors)
    }

    /// The edges of a triangle mesh as lines, for the wireframe mode of a visual shape.
    pub fn add_wireframe(&mut self, mesh: usize) -> Option<usize> {
        let triangles = self.triangles(mesh)?;
        // Vertices at the same position share an edge, although their normals are different.
        // The sum with zero removes the sign of a negative zero.
        let (mut ids, mut points) = (HashMap::new(), vec![]);
        let mut index = |p: Vec3| {
            *ids.entry([p.x, p.y, p.z].map(|c| (c + 0.).to_bits()))
                .or_insert_with(|| {
                    points.push(p);
                    points.len() as u32 - 1
                })
        };
        let indices: Vec<u32> = triangles.into_iter().flatten().map(&mut index).collect();
        let segments: Segments = shapes::edges(&indices)
            .into_iter()
            .filter(|[a, b]| a != b)
            .map(|e| e.map(|i| points[i as usize]))
            .collect();
        self.add_lines(&segments, &[])
    }
}
