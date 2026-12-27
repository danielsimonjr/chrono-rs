//! `utils::ChBodyGeometry` and the creators of `ChUtilsCreators.h`: a list of
//! bodies whose shapes the calls fill. One call reads its numbers from
//! mesh_values and its text from mesh_text.
//!
//! A frame is a position and a unit quaternion (w, x, y, z); a color is three
//! numbers, all -1 for none; a mesh is a vertex count, a face count, the
//! vertices xyz and the vertex indices. The numbers of one call and of all
//! shapes together are limited to 2^20 (8 MiB), the text to 2^22 bytes.
use super::any_geometry::output;
use super::geometry::{DATA, INPUT};
use crate::{
    assets::{
        point_point::PointPointKind,
        shape::{ShapeLine, TriangleMeshShape},
        Material,
    },
    collision::{shape::ShapeGeometry, CollisionShape, HacdParameters},
    color::Color,
    geometry::AnyGeometry,
    line_path::Piece,
    line_poly::LinePoly,
    math::{Frame, Quat, Vec3},
    physics::contact_material::{ContactMaterial, ContactMaterialData, ContactMethod},
    render::model::Shape,
    surface::{ConnectedAsset, TriangleMesh},
    utils::{
        body_geometry::{
            axis_rotation, load_convex_hulls, BodyGeometry, BoxShape, ConeShape, ConvexHullsShape,
            CylinderShape, DefaultColors, LineShape, SegmentShape, SphereShape, SpringShape,
            TrimeshShape, TsdaGeometry, VisualizationType,
        },
        creators::{load_convex_mesh, BoxContainer, CreatedBody, CylindricalContainer},
        BodyShapes, VisualGeometry, VisualShape,
    },
};
use std::cell::RefCell;
use std::sync::Arc;

const MAX_NUMBERS: usize = 1 << 20;
const MAX_TEXT: usize = 1 << 22;
/// Fixed cost of one shape, in numbers.
const SHAPE_COST: usize = 64;

thread_local! {
    static BODIES: RefCell<Vec<CreatedBody>> = const { RefCell::new(Vec::new()) };
}

/// The numbers of a call, read in order.
struct Reader<'a>(&'a [f64]);

impl Reader<'_> {
    fn array<const N: usize>(&mut self) -> Option<[f64; N]> {
        let (head, rest) = self.0.split_first_chunk::<N>()?;
        self.0 = rest;
        Some(*head)
    }
    fn number(&mut self) -> Option<f64> {
        self.array::<1>().map(|[x]| x)
    }
    fn vec3(&mut self) -> Option<Vec3> {
        self.array().map(|[x, y, z]| Vec3::new(x, y, z))
    }
    fn int(&mut self) -> Option<i32> {
        let x = self.number()?;
        (x.fract() == 0. && x.abs() <= f64::from(i32::MAX)).then_some(x as i32)
    }
    fn flag(&mut self) -> Option<bool> {
        match self.int()? {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        }
    }
    /// A count of records of at least `size` numbers that are still to read.
    fn count(&mut self, size: usize) -> Option<usize> {
        let n = usize::try_from(self.int()?).ok()?;
        (n <= self.0.len() / size).then_some(n)
    }
    /// A unit quaternion, or 2 and the axis of a cylinder or cone.
    fn rotation(&mut self) -> Option<Quat> {
        let [w, x, y, z] = self.array()?;
        if w == 2. {
            return axis_rotation(Vec3::new(x, y, z));
        }
        let unit = (w * w + x * x + y * y + z * z - 1.).abs() <= 1e-12;
        unit.then(|| Quat::new(w, x, y, z))
    }
    fn frame(&mut self) -> Option<Frame> {
        let position = self.vec3().filter(|p| p.is_finite())?;
        Some(Frame::new(position, self.rotation()?))
    }
    fn color(&mut self) -> Option<Option<[f32; 3]>> {
        let c = self.array::<3>()?.map(|x| x as f32);
        Some(if c == [-1.; 3] { None } else { Some(c) })
    }
    fn method(&mut self) -> Option<ContactMethod> {
        Some(if self.flag()? {
            ContactMethod::Smc
        } else {
            ContactMethod::Nsc
        })
    }
    fn material(&mut self) -> Option<ContactMaterialData> {
        let [mu, cr, young, poisson, kn, gn, kt, gt] = self.array()?.map(|x| x as f32);
        Some(ContactMaterialData {
            mu,
            cr,
            young,
            poisson,
            kn,
            gn,
            kt,
            gt,
        })
    }
    fn points(&mut self) -> Option<Vec<Vec3>> {
        let n = self.count(3)?;
        (0..n).map(|_| self.vec3()).collect()
    }
    fn mesh(&mut self) -> Option<TriangleMesh> {
        let [nv, nf] = [self.count(1)?, self.count(1)?];
        if nv > self.0.len() / 3 || nf > self.0.len() / 3 {
            return None;
        }
        let vertices = (0..nv).map(|_| self.vec3()).collect::<Option<_>>()?;
        let index = |x: f64| (x >= 0. && x < nv as f64 && x.fract() == 0.).then_some(x as usize);
        let faces = (0..nf)
            .map(|_| {
                let [a, b, c] = self.array()?;
                Some([index(a)?, index(b)?, index(c)?])
            })
            .collect::<Option<_>>()?;
        TriangleMesh::new(vertices, faces).ok()
    }
    fn trimesh(&mut self) -> Option<TrimeshShape> {
        let frame = self.frame()?;
        let point = self.vec3()?;
        let [scale, radius] = self.array()?;
        let (material, color, is_mutable) = (self.int()?, self.color()?, self.flag()?);
        let mesh = ConnectedAsset::from_mesh(self.mesh()?);
        let (pos, rot) = (frame.position, frame.rotation);
        let shape = TrimeshShape::new(pos, rot, &mesh, point, scale, radius, material)?;
        Some(TrimeshShape {
            color,
            is_mutable,
            ..shape
        })
    }
    fn box_shape(&mut self) -> Option<BoxShape> {
        let Frame { position, rotation } = self.frame()?;
        let mut shape = BoxShape::new(position, rotation, self.vec3()?, self.int()?);
        shape.color = self.color()?;
        Some(shape)
    }
    fn sphere(&mut self) -> Option<SphereShape> {
        let mut shape = SphereShape::new(self.vec3()?, self.number()?, self.int()?);
        shape.color = self.color()?;
        Some(shape)
    }
    fn cylinder(&mut self) -> Option<CylinderShape> {
        let Frame { position, rotation } = self.frame()?;
        let [radius, length] = self.array()?;
        let mut shape = CylinderShape::new(position, rotation, radius, length, self.int()?);
        shape.color = self.color()?;
        Some(shape)
    }
    fn cone(&mut self) -> Option<ConeShape> {
        let c = self.cylinder()?;
        let mut shape = ConeShape::new(c.pos, c.rot, c.radius, c.length, c.material);
        shape.color = c.color;
        Some(shape)
    }
    fn hulls(&mut self) -> Option<ConvexHullsShape> {
        let (material, is_mutable, n) = (self.int()?, self.flag()?, self.count(1)?);
        Some(ConvexHullsShape {
            hulls: (0..n).map(|_| self.points()).collect::<Option<_>>()?,
            material,
            is_mutable,
        })
    }
    /// Two points make a segment, more a polyline. The points also go to
    /// `lines`, since a curve does not give them back.
    fn line(&mut self, lines: &mut Vec<Vec<Vec3>>) -> Option<LineShape> {
        let Frame { position, rotation } = self.frame()?;
        let points = self.points()?;
        if points.iter().any(|p| !p.is_finite()) {
            return None;
        }
        let line = match points[..] {
            [start, end] => AnyGeometry::Piece(Piece::Segment { start, end }, false),
            _ => AnyGeometry::Poly(LinePoly::new(points.clone(), false)?),
        };
        let line = ShapeLine::new(line)?;
        lines.push(points);
        Some(LineShape::new(position, rotation, line))
    }
    /// A `ChBodyGeometry`: a flag for a model file, the five default colors
    /// (boxes, spheres, cylinders, cones, meshes) and thirteen counted lists:
    /// materials, collision boxes, spheres, cylinders, cones, meshes, hull
    /// groups, visualization boxes, spheres, cylinders, cones, meshes, lines.
    fn geometry(&mut self, lines: &mut Vec<Vec<Vec3>>) -> Option<BodyGeometry> {
        fn list<'a, T>(
            r: &mut Reader<'a>,
            f: impl Fn(&mut Reader<'a>) -> Option<T>,
        ) -> Option<Vec<T>> {
            let n = r.count(1)?;
            (0..n).map(|_| f(r)).collect()
        }
        let has_model = self.flag()?;
        let mut color = || Some(self.array::<3>()?.map(|x| x as f32));
        let colors = DefaultColors {
            boxes: color()?,
            spheres: color()?,
            cylinders: color()?,
            cones: color()?,
            meshes: color()?,
        };
        Some(BodyGeometry {
            vis_model_file: has_model.then(String::new),
            colors,
            materials: list(self, Reader::material)?,
            coll_boxes: list(self, Reader::box_shape)?,
            coll_spheres: list(self, Reader::sphere)?,
            coll_cylinders: list(self, Reader::cylinder)?,
            coll_cones: list(self, Reader::cone)?,
            coll_meshes: list(self, Reader::trimesh)?,
            coll_hulls: list(self, Reader::hulls)?,
            vis_boxes: list(self, Reader::box_shape)?,
            vis_spheres: list(self, Reader::sphere)?,
            vis_cylinders: list(self, Reader::cylinder)?,
            vis_cones: list(self, Reader::cone)?,
            vis_meshes: list(self, Reader::trimesh)?,
            vis_lines: {
                let n = self.count(1)?;
                (0..n).map(|_| self.line(lines)).collect::<Option<_>>()?
            },
        })
    }
}

/// Run `f` on the numbers of the call; None unless it reads all of them.
fn read<T>(f: impl FnOnce(&mut Reader) -> Option<T>) -> Option<T> {
    DATA.with_borrow(|data| {
        if data.len() > MAX_NUMBERS {
            return None;
        }
        let mut reader = Reader(data);
        let value = f(&mut reader)?;
        reader.0.is_empty().then_some(value)
    })
}

/// Run `f` on the name and the Wavefront text of the call, which a zero byte
/// separates.
fn read_text<T>(f: impl FnOnce(&str, &str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TEXT {
            return None;
        }
        let (name, obj) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
        f(name, obj)
    })
}

fn write_vec3(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn write_quat(out: &mut Vec<f64>, q: Quat) {
    out.extend([q.w, q.x, q.y, q.z]);
}

fn write_points(out: &mut Vec<f64>, points: &[Vec3]) {
    out.push(points.len() as f64);
    points.iter().for_each(|&p| write_vec3(out, p));
}

fn write_mesh(out: &mut Vec<f64>, mesh: &TriangleMesh) {
    out.extend([mesh.vertices().len() as f64, mesh.faces().len() as f64]);
    mesh.vertices().iter().for_each(|&p| write_vec3(out, p));
    out.extend(mesh.faces().iter().flatten().map(|&i| i as f64));
}

fn write_color(out: &mut Vec<f64>, color: Option<[f32; 3]>) {
    out.extend(color.unwrap_or([-1.; 3]).map(f64::from));
}

fn write_text(out: &mut Vec<f64>, text: &str) {
    out.push(text.len() as f64);
    out.extend(text.bytes().map(f64::from));
}

/// Static and sliding friction, restitution, Young's modulus, Poisson ratio,
/// kn, gn, kt and gt, the last six zero for NSC, after the method.
fn write_material(out: &mut Vec<f64>, material: Option<&ContactMaterial>) {
    let (method, friction, rest) = match material {
        None => (-1., Default::default(), [0.; 6]),
        Some(ContactMaterial::Nsc(m)) => (0., m.friction, [0.; 6]),
        Some(ContactMaterial::Smc(m)) => {
            let rest = [m.young_modulus, m.poisson_ratio, m.kn, m.gn, m.kt, m.gt];
            (1., m.friction, rest)
        }
    };
    out.push(method);
    let friction = [
        friction.static_friction,
        friction.sliding_friction,
        friction.restitution,
    ];
    out.extend(friction.iter().chain(&rest).map(|&x| f64::from(x)));
}

/// The type code, the mutable flag, the material and the sizes: a radius,
/// lengths, heights, or the counted points of a hull, or the sweep radius and
/// the mesh.
fn write_collision(out: &mut Vec<f64>, shape: &CollisionShape) {
    out.push(f64::from(shape.kind().code()));
    out.push(f64::from(u8::from(shape.is_mutable())));
    write_material(out, shape.material());
    match shape.geometry() {
        ShapeGeometry::ConvexHull(points) => write_points(out, points),
        ShapeGeometry::TriangleMesh {
            mesh: Some(mesh),
            radius,
            ..
        } => {
            out.push(*radius);
            write_mesh(out, mesh);
        }
        ShapeGeometry::TriangleSoup { soup, radius, .. } => {
            out.push(*radius);
            let faces = soup.triangles();
            let corners = 3 * faces.len();
            out.extend([corners as f64, faces.len() as f64]);
            faces
                .iter()
                .flat_map(|t| t.0)
                .for_each(|p| write_vec3(out, p));
            out.extend((0..corners).map(|i| i as f64));
        }
        _ => {
            if let Some(d) = shape.lengths() {
                write_vec3(out, d);
            }
            out.extend(shape.radius());
            out.extend(shape.height());
            out.extend(shape.sweep_radius());
        }
    }
}

/// A shape code (see `VISUAL_TYPES` in chrono.mjs) and the sizes.
fn write_visual(out: &mut Vec<f64>, geometry: &VisualGeometry, lines: &mut usize) {
    match geometry {
        VisualGeometry::Primitive(shape) => match *shape {
            Shape::Sphere(r) => out.extend([0., r]),
            Shape::Box(d) => out.extend([1., d.x, d.y, d.z]),
            Shape::Cylinder { radius, height } => out.extend([2., radius, height]),
            Shape::Cone { radius, height } => out.extend([3., radius, height]),
            Shape::Ellipsoid(d) => out.extend([4., d.x, d.y, d.z]),
            Shape::Capsule { radius, height } => out.extend([5., radius, height]),
            Shape::RoundedBox { lengths: d, radius } => out.extend([6., d.x, d.y, d.z, radius]),
            Shape::RoundedCylinder {
                radius,
                height,
                rim,
            } => out.extend([7., radius, height, rim]),
            // No creator makes the others.
            Shape::Die(_) | Shape::Barrel(_) => out.push(-1.),
        },
        VisualGeometry::Mesh(shape) => {
            out.push(8.);
            if let Some(mesh) = shape.mesh() {
                write_mesh(out, &mesh.mesh);
            }
        }
        VisualGeometry::Line(_) => {
            out.extend([9., *lines as f64]);
            *lines += 1;
        }
        VisualGeometry::PointPoint(shape) => match shape.kind() {
            PointPointKind::Segment => out.push(10.),
            PointPointKind::Spring {
                radius,
                resolution,
                turns,
                ..
            } => out.extend([11., radius, resolution as f64, turns]),
        },
    }
}

fn mesh_of(geometry: &VisualGeometry) -> Option<&TriangleMeshShape> {
    match geometry {
        VisualGeometry::Mesh(shape) => Some(shape),
        _ => None,
    }
}

/// The count of the shapes, then for each its length in numbers, frame,
/// material flag, color, opacity, wireframe and mutable flags, name and
/// geometry.
fn write_visuals(out: &mut Vec<f64>, visuals: &[VisualShape]) {
    out.push(visuals.len() as f64);
    let mut lines = 0;
    for v in visuals {
        let start = out.len();
        out.push(0.);
        write_vec3(out, v.frame.position);
        write_quat(out, v.frame.rotation);
        out.push(f64::from(u8::from(v.material.is_some())));
        write_color(
            out,
            v.material.map(|m| [m.diffuse.r, m.diffuse.g, m.diffuse.b]),
        );
        out.push(v.material.map_or(1., |m| f64::from(m.opacity)));
        let mesh = mesh_of(&v.geometry);
        let mutable = mesh.is_some_and(|m| m.properties.is_mutable());
        out.extend([v.wireframe, mutable].map(|x| f64::from(u8::from(x))));
        write_text(out, mesh.map_or("", |m| m.name()));
        write_visual(out, &v.geometry, &mut lines);
        out[start] = (out.len() - start - 1) as f64;
    }
}

pub(super) fn write_body(out: &mut Vec<f64>, body: &CreatedBody) {
    write_text(out, &body.name);
    write_vec3(out, body.frame.position);
    write_quat(out, body.frame.rotation);
    out.push(body.mass);
    out.extend(body.inertia.matrix().iter().flatten());
    out.extend([body.fixed, body.collide].map(|x| f64::from(u8::from(x))));
    let model = &body.shapes.collision;
    out.push(f64::from(model.family()));
    out.push(f64::from(model.envelope()));
    out.push(model.num_shapes() as f64);
    for s in model.shape_instances() {
        let start = out.len();
        out.push(0.);
        write_vec3(out, s.frame.position);
        write_quat(out, s.frame.rotation);
        write_collision(out, &s.shape);
        out[start] = (out.len() - start - 1) as f64;
    }
    write_visuals(out, &body.shapes.visuals);
}

/// The size of the shapes in numbers.
fn cost(shapes: &BodyShapes) -> usize {
    let mesh = |m: &TriangleMesh| 3 * (m.vertices().len() + m.faces().len());
    let collision = shapes.collision.shape_instances().iter().map(|s| {
        SHAPE_COST
            + match s.shape.geometry() {
                ShapeGeometry::ConvexHull(p) => 3 * p.len(),
                ShapeGeometry::TriangleMesh { mesh: Some(m), .. } => mesh(m),
                ShapeGeometry::TriangleSoup { soup, .. } => 12 * soup.triangles().len(),
                _ => 0,
            }
    });
    let visuals = shapes.visuals.iter().map(|v| {
        SHAPE_COST
            + mesh_of(&v.geometry).map_or(0, |m| {
                m.name().len() + m.mesh().map_or(0, |a| mesh(&a.mesh))
            })
    });
    collision.chain(visuals).sum()
}

/// Keep the bodies unless their shapes are too large.
fn store(bodies: Vec<CreatedBody>) -> bool {
    let ok = bodies.iter().map(|b| cost(&b.shapes)).sum::<usize>() <= MAX_NUMBERS;
    if ok {
        BODIES.set(bodies);
    }
    ok
}

/// Add shapes to the first body, or to a new one without bodies.
fn extend(f: impl FnOnce(&mut BodyShapes) -> Option<()>) -> bool {
    let mut added = BodyShapes::default();
    if f(&mut added).is_none() {
        return false;
    }
    BODIES.with_borrow_mut(|bodies| {
        let used: usize = bodies.iter().map(|b| cost(&b.shapes)).sum();
        if used + cost(&added) > MAX_NUMBERS {
            return false;
        }
        if bodies.is_empty() {
            bodies.push(CreatedBody::default());
        }
        let shapes = &mut bodies[0].shapes;
        if !shapes
            .collision
            .add_shapes(&added.collision, Frame::IDENTITY)
        {
            return false;
        }
        shapes.visuals.append(&mut added.visuals);
        true
    })
}

/// Remove every body.
#[no_mangle]
pub extern "C" fn body_shapes_reset() {
    BODIES.with_borrow_mut(Vec::clear);
}

#[no_mangle]
pub extern "C" fn body_shapes_count() -> usize {
    BODIES.with_borrow(Vec::len)
}

/// Write a body: name, frame, mass, inertia (3 × 3), the fixed and collide
/// flags, collision family and envelope, then the collision and the visual
/// shapes, each with its length first. 0 past the last body.
#[no_mangle]
pub extern "C" fn body_shapes_state(index: usize) -> usize {
    BODIES.with_borrow(|bodies| {
        let Some(body) = bodies.get(index) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            write_body(out, body);
            out.len()
        })
    })
}

/// One creator of `ChUtilsCreators.h`. The numbers are the contact method
/// (0 NSC, 1 SMC), the eight values of `ChContactMaterialData`, the visual
/// flag, color and opacity, the frame and the arguments of the operation:
/// 1 sphere, 2 ellipsoid, 3 box, 4 bisphere, 5 capsule, 6 cylinder,
/// 7 cylinder between points, 8 cone, 9 rounded box, 10 rounded cylinder,
/// 11 torus, 12 triangle, 13 triangle mesh, 14 box container walls,
/// 15 convex decomposition, 16 the same V2, 17 split, 18 convex collision
/// model from a decomposition, 19 the same from a hull list, 20 box container
/// body, 21 cylindrical container body, 22 visualization cylinder (no
/// material without the visual flag). Operations 17, 20 and 21 replace the
/// bodies, the others add to the first. The meshes come from the text.
/// False, with nothing changed, for invalid input.
#[no_mangle]
pub extern "C" fn body_shapes_add(operation: u32, compiled_quirks: bool) -> bool {
    read(|r| {
        let method = r.method()?;
        let m = &r.material()?.create_material(method)?;
        let shown = r.flag()?;
        let [red, green, blue, opacity] = r.array()?.map(|x| x as f32);
        let color = Material {
            diffuse: Color {
                r: red,
                g: green,
                b: blue,
            },
            opacity,
        };
        let v = shown.then_some(color);
        let f = r.frame()?;
        let q = compiled_quirks;
        let count = |x: i32| u32::try_from(x).ok();
        let ok = match operation {
            1 => {
                let radius = r.number()?;
                extend(|b| b.add_sphere_geometry(m, radius, f, v))
            }
            2 => {
                let axes = r.vec3()?;
                extend(|b| b.add_ellipsoid_geometry(m, axes, f, v))
            }
            3 => {
                let size = r.vec3()?;
                extend(|b| b.add_box_geometry(m, size, f, v))
            }
            4 => {
                let [radius, distance] = r.array()?;
                extend(|b| b.add_bi_sphere_geometry(m, radius, distance, f, v, q))
            }
            5 => {
                let [radius, height] = r.array()?;
                extend(|b| b.add_capsule_geometry(m, radius, height, f, v))
            }
            6 => {
                let [radius, height] = r.array()?;
                extend(|b| b.add_cylinder_geometry(m, radius, height, f, v))
            }
            7 => {
                let (radius, p1, p2) = (r.number()?, r.vec3()?, r.vec3()?);
                extend(|b| b.add_cylinder_between(m, radius, p1, p2, v))
            }
            8 => {
                let [radius, height] = r.array()?;
                extend(|b| b.add_cone_geometry(m, radius, height, f, v))
            }
            9 => {
                let (size, radius) = (r.vec3()?, r.number()?);
                extend(|b| b.add_rounded_box_geometry(m, size, radius, f, v))
            }
            10 => {
                let [radius, height, rim] = r.array()?;
                extend(|b| b.add_rounded_cylinder_geometry(m, radius, height, rim, f, v))
            }
            11 => {
                let [radius, thickness] = r.array()?;
                let (segments, angle) = (count(r.int()?)?, count(r.int()?)?);
                extend(|b| b.add_torus_geometry(m, radius, thickness, segments, angle, f, v, q))
            }
            12 => {
                let vertices = [r.vec3()?, r.vec3()?, r.vec3()?];
                read_text(|name, _| {
                    Some(extend(|b| b.add_triangle_geometry(m, vertices, name, f, v)))
                })?
            }
            13 => read_text(|name, obj| {
                Some(extend(|b| b.add_triangle_mesh_geometry(m, obj, name, f, v)))
            })?,
            14 => {
                let (size, thickness) = (r.vec3()?, r.number()?);
                let faces = [r.int()?, r.int()?, r.int()?];
                extend(|b| b.add_box_container(m, f, size, thickness, faces, v))
            }
            15 | 16 => {
                let original = r.flag()?;
                let add = if operation == 15 {
                    BodyShapes::add_triangle_mesh_convex_decomposition
                } else {
                    BodyShapes::add_triangle_mesh_convex_decomposition_v2
                };
                read_text(|name, obj| {
                    Some(extend(|b| add(b, m, obj, name, f, original, color, q)))
                })?
            }
            17 => {
                let mass = r.number()?;
                let split = CreatedBody::add_triangle_mesh_convex_decomposition_split;
                store(read_text(|name, obj| split(m, obj, name, f, mass, q))?)
            }
            18 => {
                let original = r.flag()?;
                let (load, parameters) = (r.frame()?, parameters(r)?);
                read_text(|name, obj| {
                    let (mut mesh, shape) = load_convex_mesh(obj, load, parameters, q)?;
                    name.clone_into(&mut mesh.filename);
                    let mesh = Arc::new(mesh);
                    Some(extend(|b| {
                        b.add_convex_collision_model(m, mesh, &shape, f, original, color, q)
                    }))
                })?
            }
            19 => read_text(|name, obj| {
                let (mut mesh, hulls) = load_convex_hulls(obj)?;
                name.clone_into(&mut mesh.filename);
                let mesh = Arc::new(mesh);
                Some(extend(|b| {
                    b.add_convex_hulls_collision_model(m, mesh, &hulls, f, color)
                }))
            })?,
            20 => {
                let container = BoxContainer {
                    size: r.vec3()?,
                    thickness: r.number()?,
                    frame: f,
                    collide: r.flag()?,
                    overlap: r.flag()?,
                    closed: r.flag()?,
                    wireframe: r.flag()?,
                };
                store(vec![CreatedBody::create_box_container(m, &container)?])
            }
            21 => {
                let [radius, height, thickness] = r.array()?;
                let container = CylindricalContainer {
                    radius,
                    height,
                    thickness,
                    num_boxes: count(r.int()?)?,
                    frame: f,
                    collide: r.flag()?,
                    overlap: r.flag()?,
                    closed: r.flag()?,
                    is_box_base: r.flag()?,
                    partial_visualization: r.flag()?,
                    bottom: r.flag()?,
                };
                let create = CreatedBody::create_cylindrical_container_from_boxes;
                store(vec![create(m, &container)?])
            }
            22 => {
                let (radius, p1, p2) = (r.number()?, r.vec3()?, r.vec3()?);
                extend(|b| b.add_visualization_cylinder(p1, p2, radius, v))
            }
            _ => return None,
        };
        ok.then_some(())
    })
    .is_some()
}

/// The six arguments of `SetParameters`.
fn parameters(r: &mut Reader) -> Option<HacdParameters> {
    let count = |x: i32| u32::try_from(x).ok();
    Some(HacdParameters {
        max_hulls: count(r.int()?)?,
        max_merged_hulls: count(r.int()?)?,
        max_hull_vertices: count(r.int()?)?,
        concavity: r.number()? as f32,
        small_cluster_percent: r.number()? as f32,
        fuse_tolerance: f64::from(r.number()? as f32),
    })
}

/// Read the text with mode 0 `LoadConvexHulls`, mode 1 `LoadConvexMesh` with
/// the frame and the six decomposition parameters in the numbers, or mode 2
/// `CreateFromWavefrontFile` without hulls: the mesh, then the number of
/// hulls and the counted points of each. 0 for invalid input.
#[no_mangle]
pub extern "C" fn load_convex_mesh_hulls(mode: u32, compiled_quirks: bool) -> usize {
    let loaded = match mode {
        0 => read_text(|_, obj| load_convex_hulls(obj)),
        1 => read(|r| {
            let (frame, parameters) = (r.frame()?, parameters(r)?);
            read_text(|_, obj| {
                let (mesh, shape) = load_convex_mesh(obj, frame, parameters, compiled_quirks)?;
                let hulls = shape.hulls().iter().map(|h| h.points.clone()).collect();
                Some((mesh, hulls))
            })
        }),
        2 => read_text(|_, obj| Some((ConnectedAsset::from_obj(obj, true, true).ok()?, vec![]))),
        _ => None,
    };
    let Some((mesh, hulls)) = loaded else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        write_mesh(out, &mesh.mesh);
        out.push(hulls.len() as f64);
        hulls.iter().for_each(|h| write_points(out, h));
        out.len()
    })
}

/// `ChBodyGeometry::CreateVisualizationAssets` for the first body. The
/// numbers are the frame, the type (0 none, 1 primitives, 2 mesh,
/// 3 collision), the flag for materials and the geometry; the text is the
/// name of the model file and its contents.
#[no_mangle]
pub extern "C" fn body_geometry_visualize(compiled_quirks: bool) -> bool {
    read(|r| {
        let frame = r.frame()?;
        let vis = *VisualizationType::ALL.get(usize::try_from(r.int()?).ok()?)?;
        let materials = r.flag()?;
        let mut geometry = r.geometry(&mut Vec::new())?;
        let mut model = None;
        if geometry.has_visualization_mesh() {
            read_text(|name, obj| {
                geometry.vis_model_file = Some(name.to_owned());
                if vis == VisualizationType::Mesh || vis == VisualizationType::Collision {
                    model = Some(Arc::new(ConnectedAsset::from_obj(obj, true, true).ok()?));
                }
                Some(())
            })?;
        }
        let visuals = geometry.create_visualization_assets(
            frame,
            vis,
            materials,
            model.as_ref(),
            compiled_quirks,
        )?;
        extend(|b| {
            b.visuals = visuals;
            Some(())
        })
        .then_some(())
    })
    .is_some()
}

/// Decode the same geometry for caller-supplied vehicle collision models.
pub(super) fn vehicle_geometry() -> Option<BodyGeometry> {
    read(|r| r.geometry(&mut Vec::new()))
}

/// `ChBodyGeometry::CreateCollisionShapes` for the first body, which gets
/// the family. The numbers are the frame, the family, the method (0 NSC,
/// 1 SMC) and the geometry.
#[no_mangle]
pub extern "C" fn body_geometry_collide() -> bool {
    read(|r| {
        let (frame, family, method) = (r.frame()?, r.int()?, r.method()?);
        let geometry = r.geometry(&mut Vec::new())?;
        let added =
            extend(|b| geometry.create_collision_shapes(&mut b.collision, frame, family, method));
        added.then_some(())?;
        BODIES.with_borrow_mut(|bodies| {
            bodies[0].collide = true;
            bodies[0].shapes.collision.set_family(family);
        });
        Some(())
    })
    .is_some()
}

/// `CalculateAABB` (min xyz, max xyz), then `HasCollision`,
/// `HasVisualizationPrimitives` and `HasVisualizationMesh` of the geometry in
/// the numbers.
#[no_mangle]
pub extern "C" fn body_geometry_summary(compiled_quirks: bool) -> usize {
    let Some(g) = read(|r| r.geometry(&mut Vec::new())) else {
        return 0;
    };
    let b = g.calculate_aabb(compiled_quirks);
    let flags = [
        g.has_collision(),
        g.has_visualization_primitives(compiled_quirks),
        g.has_visualization_mesh(),
    ];
    DATA.with_borrow_mut(|out| {
        out.clear();
        write_vec3(out, b.min);
        write_vec3(out, b.max);
        out.extend(flags.map(|x| f64::from(u8::from(x))));
        out.len()
    })
}

fn write_boxes(out: &mut Vec<f64>, list: &[BoxShape]) {
    out.push(list.len() as f64);
    for b in list {
        write_vec3(out, b.pos);
        write_quat(out, b.rot);
        write_vec3(out, b.dims);
        out.push(f64::from(b.material));
        write_color(out, b.color);
    }
}

fn write_spheres(out: &mut Vec<f64>, list: &[SphereShape]) {
    out.push(list.len() as f64);
    for s in list {
        write_vec3(out, s.pos);
        out.extend([s.radius, f64::from(s.material)]);
        write_color(out, s.color);
    }
}

type Axial = (Vec3, Quat, [f64; 2], i32, Option<[f32; 3]>);

fn write_axial(out: &mut Vec<f64>, list: impl ExactSizeIterator<Item = Axial>) {
    out.push(list.len() as f64);
    for (pos, rot, size, material, color) in list {
        write_vec3(out, pos);
        write_quat(out, rot);
        out.extend(size);
        out.push(f64::from(material));
        write_color(out, color);
    }
}

fn cylinder(c: &CylinderShape) -> Axial {
    (c.pos, c.rot, [c.radius, c.length], c.material, c.color)
}

fn cone(c: &ConeShape) -> Axial {
    (c.pos, c.rot, [c.radius, c.length], c.material, c.color)
}

fn write_meshes(out: &mut Vec<f64>, list: &[TrimeshShape]) {
    out.push(list.len() as f64);
    for m in list {
        write_vec3(out, Vec3::ZERO);
        write_quat(out, Quat::IDENTITY);
        write_vec3(out, m.interior_point);
        out.extend([1., m.radius, f64::from(m.material)]);
        write_color(out, m.color);
        out.push(f64::from(u8::from(m.is_mutable)));
        write_mesh(out, &m.mesh.mesh);
    }
}

/// The layout of `Reader::geometry`.
fn write_geometry(out: &mut Vec<f64>, g: &BodyGeometry, lines: &[Vec<Vec3>]) {
    out.push(f64::from(u8::from(g.has_visualization_mesh())));
    let c = &g.colors;
    for color in [c.boxes, c.spheres, c.cylinders, c.cones, c.meshes] {
        write_color(out, Some(color));
    }
    out.push(g.materials.len() as f64);
    for m in &g.materials {
        let values = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt];
        out.extend(values.map(f64::from));
    }
    write_boxes(out, &g.coll_boxes);
    write_spheres(out, &g.coll_spheres);
    write_axial(out, g.coll_cylinders.iter().map(cylinder));
    write_axial(out, g.coll_cones.iter().map(cone));
    write_meshes(out, &g.coll_meshes);
    out.push(g.coll_hulls.len() as f64);
    for h in &g.coll_hulls {
        out.extend([f64::from(h.material), f64::from(u8::from(h.is_mutable))]);
        out.push(h.hulls.len() as f64);
        h.hulls.iter().for_each(|p| write_points(out, p));
    }
    write_boxes(out, &g.vis_boxes);
    write_spheres(out, &g.vis_spheres);
    write_axial(out, g.vis_cylinders.iter().map(cylinder));
    write_axial(out, g.vis_cones.iter().map(cone));
    write_meshes(out, &g.vis_meshes);
    out.push(g.vis_lines.len() as f64);
    for (l, points) in g.vis_lines.iter().zip(lines) {
        write_vec3(out, l.pos);
        write_quat(out, l.rot);
        write_points(out, points);
    }
}

/// `ChBodyGeometry::Combine` of the counted pairs of frame and geometry in
/// the numbers. Writes a geometry, or returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn body_geometry_combine(compiled_quirks: bool) -> usize {
    let mut lines = Vec::new();
    let combined = read(|r| {
        let n = r.count(36)?;
        let parts = (0..n)
            .map(|_| Some((r.frame()?, r.geometry(&mut lines)?)))
            .collect::<Option<Vec<_>>>()?;
        BodyGeometry::combine(&parts, compiled_quirks)
    });
    let Some(g) = combined else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        write_geometry(out, &g, &lines);
        out.len()
    })
}

/// `ChTSDAGeometry::CreateVisualizationAssets` for a color, a segment flag,
/// a spring flag and the radius, resolution and turns of the spring in the
/// numbers. Writes the visual shapes, or returns 0 for invalid input.
#[no_mangle]
pub extern "C" fn tsda_geometry_visualize() -> usize {
    let visuals = read(|r| {
        let color = r.array()?.map(|x| x as f32);
        let (segment, spring) = (r.flag()?, r.flag()?);
        let (radius, resolution, turns) = (r.number()?, r.int()?, r.number()?);
        TsdaGeometry {
            vis_segment: segment.then_some(SegmentShape),
            vis_spring: spring.then(|| SpringShape::new(radius, resolution, turns)),
            color,
        }
        .create_visualization_assets()
    });
    let Some(visuals) = visuals else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        write_visuals(out, &visuals);
        out.len()
    })
}

/// `ChBodyGeometry::GetVisualizationTypeAsString` into the byte buffer; 0
/// for another code.
#[no_mangle]
pub extern "C" fn visualization_type_name(code: u32) -> usize {
    let kind = VisualizationType::ALL.get(code as usize);
    output(kind.map(|k| k.name().to_owned()))
}
