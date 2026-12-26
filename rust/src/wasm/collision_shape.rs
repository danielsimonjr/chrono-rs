//! `ChCollisionShape` and its subclasses: one shape kept between calls.
//! `collision_shape_new` reads the type-specific parameters from DATA:
//! sphere r; ellipsoid axes xyz; box lengths xyz; rounded box lengths xyz,
//! sphere radius; cylinder, capsule and cone r, h; rounded cylinder r, h,
//! sphere radius; convex hull n points; triangle mesh is_static, is_convex,
//! radius, vertex count, face count, vertices, faces (is_static plus 2 for
//! faces without connectivity, a triangle soup); barrel Y_low, Y_high,
//! axis_vert, axis_hor, R_offset; point xyz, radius; segment P1, P2, ownsP1,
//! ownsP2, radius; triangle three vertices; connected triangle V1..V3,
//! three neighbor flags, eP1..eP3 (zeros when absent), ownsV1..3, ownsE1..3,
//! sradius; path sweep radius then per piece 10 values (0 segment: start,
//! end, 2 unused, duration; 1 arc: origin xyz, radius, angle1, angle2,
//! counterclockwise, 1 unused, duration); segment 2D start, end, sweep
//! radius; arc 2D origin xyz, radius, angle1, angle2, counterclockwise,
//! sweep radius. `collision_shape_state` writes those parameters back after
//! 21 values: type, has material, contact method (-1 none, 0 NSC, 1 SMC),
//! mutable, parent (-1 none), bounding box min and max, radius, height,
//! capsule length, lengths xyz, half lengths xyz, sweep radius (NaN where
//! the class has no such getter).
use super::any_geometry::output;
use super::geometry::{DATA, INPUT};
use crate::collision::shape::{BarrelShape, ConnectedTriangle, SegmentShape};
use crate::collision::{CollisionShape, CollisionShapeType, ShapeGeometry, UnsupportedShapes};
use crate::line_path::{Element, LinePath, Piece};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::contact_material::{ContactMaterial, ContactMethod};
use crate::surface::{Triangle, TriangleMesh, TriangleSoup};
use std::cell::RefCell;

thread_local! {
    static SHAPE: RefCell<Option<CollisionShape>> = const { RefCell::new(None) };
    static UNSUPPORTED: RefCell<UnsupportedShapes> = RefCell::default();
}

/// Points of a hull, vertices or faces of a mesh, pieces of a path.
const MAX_ITEMS: usize = 65_536;

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn flag(x: f64) -> Option<bool> {
    (x == 0. || x == 1.).then_some(x == 1.)
}

fn count(x: f64) -> Option<usize> {
    (x.fract() == 0. && (0. ..=MAX_ITEMS as f64).contains(&x)).then_some(x as usize)
}

fn piece(d: &[f64]) -> Option<(Piece, f64)> {
    let p = match d[0] {
        0. => Piece::Segment {
            start: v(&d[1..4]),
            end: v(&d[4..7]),
        },
        1. => Piece::Arc {
            origin: Frame::new(v(&d[1..4]), Quat::IDENTITY),
            radius: d[4],
            angle1: d[5],
            angle2: d[6],
            counterclockwise: flag(d[7])?,
        },
        _ => return None,
    };
    Some((p, d[9]))
}

fn geometry(kind: CollisionShapeType, d: &[f64]) -> Option<ShapeGeometry> {
    use ShapeGeometry as G;
    let n = |len: usize| (d.len() == len).then_some(());
    Some(match kind {
        CollisionShapeType::ConvexHull => {
            (d.len().is_multiple_of(3) && d.len() / 3 <= MAX_ITEMS).then_some(())?;
            G::ConvexHull(d.chunks(3).map(v).collect())
        }
        CollisionShapeType::TriangleMesh => {
            (d.len() >= 5).then_some(())?;
            let (nv, nf) = (count(d[3])?, count(d[4])?);
            n(5 + 3 * nv + 3 * nf)?;
            let vertices = d[5..5 + 3 * nv].chunks(3).map(v).collect();
            let faces = d[5 + 3 * nv..]
                .chunks(3)
                .map(|f| {
                    let i = |x: f64| {
                        (x.fract() == 0. && x >= 0. && x < nv as f64).then_some(x as usize)
                    };
                    Some([i(f[0])?, i(f[1])?, i(f[2])?])
                })
                .collect::<Option<Vec<_>>>()?;
            let mesh = TriangleMesh::new(vertices, faces).ok()?;
            let (is_convex, radius) = (flag(d[1])?, d[2]);
            if d[0] >= 2. {
                let corners = |f: &[usize; 3]| Triangle(f.map(|i| mesh.vertices()[i]));
                G::TriangleSoup {
                    soup: TriangleSoup::new(mesh.faces().iter().map(corners).collect())?,
                    is_static: flag(d[0] - 2.)?,
                    is_convex,
                    radius,
                }
            } else {
                G::TriangleMesh {
                    mesh: Some(mesh),
                    is_static: flag(d[0])?,
                    is_convex,
                    radius,
                }
            }
        }
        CollisionShapeType::Barrel => {
            n(5)?;
            G::Barrel(BarrelShape {
                y_low: d[0],
                y_high: d[1],
                axis_vert: d[2],
                axis_hor: d[3],
                r_offset: d[4],
            })
        }
        CollisionShapeType::Point => {
            n(4)?;
            G::Point {
                point: v(d),
                radius: d[3],
            }
        }
        CollisionShapeType::Segment => {
            n(9)?;
            G::Segment(SegmentShape {
                points: [v(d), v(&d[3..])],
                owns: [flag(d[6])?, flag(d[7])?],
                radius: d[8],
            })
        }
        CollisionShapeType::Triangle => {
            n(9)?;
            G::Triangle(Triangle([v(d), v(&d[3..]), v(&d[6..])]))
        }
        CollisionShapeType::ConnectedTriangle => {
            n(28)?;
            let mut neighbors = [None; 3];
            for (k, slot) in neighbors.iter_mut().enumerate() {
                *slot = flag(d[9 + k])?.then(|| v(&d[12 + 3 * k..]));
            }
            G::ConnectedTriangle(ConnectedTriangle {
                vertices: [v(d), v(&d[3..]), v(&d[6..])],
                neighbors,
                owns_vertex: [flag(d[21])?, flag(d[22])?, flag(d[23])?],
                owns_edge: [flag(d[24])?, flag(d[25])?, flag(d[26])?],
                sphere_radius: d[27],
            })
        }
        CollisionShapeType::Path2D => {
            (d.len() > 1 && (d.len() - 1).is_multiple_of(10) && (d.len() - 1) / 10 <= MAX_ITEMS)
                .then_some(())?;
            let pieces = d[1..].chunks(10).map(piece).collect::<Option<Vec<_>>>()?;
            G::Path2D {
                path: Some(LinePath::new(pieces, false)?),
                sweep_radius: d[0],
            }
        }
        CollisionShapeType::Segment2D => {
            n(7)?;
            G::Segment2D {
                segment: Piece::Segment {
                    start: v(d),
                    end: v(&d[3..]),
                },
                sweep_radius: d[6],
            }
        }
        CollisionShapeType::Arc2D => {
            n(8)?;
            G::Arc2D {
                arc: piece(&[1., d[0], d[1], d[2], d[3], d[4], d[5], d[6], 0., 1.])?.0,
                sweep_radius: d[7],
            }
        }
        _ => return None,
    })
}

pub(super) fn build(
    kind: CollisionShapeType,
    material: Option<ContactMaterial>,
    d: &[f64],
) -> Option<CollisionShape> {
    // Slots that a shape does not read must still be finite.
    if !d.iter().all(|x| x.is_finite()) {
        return None;
    }
    let n = |len: usize| (d.len() == len).then_some(());
    match kind {
        CollisionShapeType::Sphere => n(1).and_then(|_| CollisionShape::sphere(material, d[0])),
        CollisionShapeType::Ellipsoid => {
            n(3).and_then(|_| CollisionShape::ellipsoid(material, v(d)))
        }
        CollisionShapeType::Box => n(3).and_then(|_| CollisionShape::cuboid(material, v(d))),
        CollisionShapeType::RoundedBox => {
            n(4).and_then(|_| CollisionShape::rounded_box(material, v(d), d[3]))
        }
        CollisionShapeType::Cylinder => {
            n(2).and_then(|_| CollisionShape::cylinder(material, d[0], d[1]))
        }
        CollisionShapeType::RoundedCylinder => {
            n(3).and_then(|_| CollisionShape::rounded_cylinder(material, d[0], d[1], d[2]))
        }
        CollisionShapeType::Capsule => {
            n(2).and_then(|_| CollisionShape::capsule(material, d[0], d[1]))
        }
        CollisionShapeType::Cone => n(2).and_then(|_| CollisionShape::cone(material, d[0], d[1])),
        CollisionShapeType::Tetrahedron | CollisionShapeType::Unknown => {
            n(0).map(|_| CollisionShape::base(kind, material))
        }
        _ => CollisionShape::new(geometry(kind, d)?, material),
    }
}

/// A default material of method code -1 (none), 0 (NSC) or 1 (SMC).
pub(super) fn material(code: i32) -> Option<Option<ContactMaterial>> {
    Some(match code {
        -1 => None,
        0 => Some(ContactMaterial::default_material(ContactMethod::Nsc)),
        1 => Some(ContactMaterial::default_material(ContactMethod::Smc)),
        _ => return None,
    })
}

/// The shape `collision_shape_new` builds, from DATA unless `empty`.
pub(super) fn from_input(kind: u32, material_code: i32, empty: bool) -> Option<CollisionShape> {
    let kind = CollisionShapeType::from_code(kind)?;
    let material = material(material_code)?;
    if empty {
        material.is_none().then(|| CollisionShape::empty(kind))
    } else {
        DATA.with_borrow(|d| build(kind, material, d))
    }
}

/// Build a shape of type `kind` (the C++ code). `material` is -1 for none,
/// 0 for a default NSC and 1 for a default SMC material. With `empty` the
/// class's default constructor is used and DATA is ignored. False, with the
/// previous shape kept, for invalid input.
#[no_mangle]
pub extern "C" fn collision_shape_new(kind: u32, material: i32, empty: bool) -> bool {
    match from_input(kind, material, empty) {
        Some(shape) => {
            SHAPE.set(Some(shape));
            true
        }
        None => false,
    }
}

/// Read a shape archive from the byte input. False, with the previous shape
/// kept, for text that `CollisionShape::from_archive` rejects.
#[no_mangle]
pub extern "C" fn collision_shape_new_archive() -> bool {
    let shape = INPUT.with_borrow(|b| CollisionShape::from_archive(std::str::from_utf8(b).ok()?));
    let ok = shape.is_some();
    if ok {
        SHAPE.set(shape);
    }
    ok
}

/// Write the archive of the shape to the byte buffer. Returns its length, or
/// 0 without a shape or where it cannot be written.
#[no_mangle]
pub extern "C" fn collision_shape_archive(compiled_quirks: bool) -> usize {
    output(SHAPE.with_borrow(|s| s.as_ref()?.to_archive(compiled_quirks)))
}

/// `ReportUnsupported` for a shape type and the backend name in the byte
/// input, of at most 256 bytes. Writes the warning to the byte buffer and
/// returns its length; 0 for a repeated report, -1 for invalid input or
/// after 1024 different reports.
#[no_mangle]
pub extern "C" fn collision_shape_report_unsupported(kind: u32) -> i32 {
    let Some(kind) = CollisionShapeType::from_code(kind) else {
        return -1;
    };
    let backend = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        (!text.is_empty() && text.len() <= 256).then(|| text.to_owned())
    });
    let Some(backend) = backend else {
        return -1;
    };
    UNSUPPORTED.with_borrow_mut(|reports| {
        if reports.len() >= 1024 && !reports.is_reported(kind, &backend) {
            return -1;
        }
        output(reports.report(kind, &backend)) as i32
    })
}

/// `SetMutable`. False without a shape.
#[no_mangle]
pub extern "C" fn collision_shape_set_mutable(mutable: bool) -> bool {
    SHAPE.with_borrow_mut(|s| s.as_mut().map(|s| s.set_mutable(mutable)).is_some())
}

/// `SetParentShape`: a parent index, or -1 for none. False without a shape
/// or for an invalid index.
#[no_mangle]
pub extern "C" fn collision_shape_set_parent(parent: f64) -> bool {
    let parent = if parent == -1. {
        None
    } else if parent.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&parent) {
        Some(parent as usize)
    } else {
        return false;
    };
    SHAPE.with_borrow_mut(|s| s.as_mut().map(|s| s.set_parent_shape(parent)).is_some())
}

fn parameters(shape: &CollisionShape, out: &mut Vec<f64>) {
    use ShapeGeometry as G;
    let xyz = |out: &mut Vec<f64>, p: Vec3| out.extend([p.x, p.y, p.z]);
    let bit = |b: bool| f64::from(u8::from(b));
    match shape.geometry() {
        G::Base(_) => {}
        G::Sphere(_) => out.push(shape.radius().unwrap_or(0.)),
        G::Ellipsoid(_) | G::Box(_) => xyz(out, shape.lengths().unwrap_or(Vec3::ZERO)),
        G::RoundedBox(_) => {
            xyz(out, shape.lengths().unwrap_or(Vec3::ZERO));
            out.push(shape.sweep_radius().unwrap_or(0.));
        }
        G::Cylinder(_) | G::Capsule(_) | G::Cone(_) => {
            out.extend([shape.radius().unwrap_or(0.), shape.height().unwrap_or(0.)]);
        }
        G::RoundedCylinder(_) => out.extend([
            shape.radius().unwrap_or(0.),
            shape.height().unwrap_or(0.),
            shape.sweep_radius().unwrap_or(0.),
        ]),
        G::ConvexHull(points) => points.iter().for_each(|&p| xyz(out, p)),
        G::TriangleSoup {
            soup,
            is_static,
            is_convex,
            radius,
        } => {
            let faces = soup.triangles();
            let corners = 3 * faces.len();
            out.extend([
                2. + bit(*is_static),
                bit(*is_convex),
                *radius,
                corners as f64,
                faces.len() as f64,
            ]);
            faces.iter().flat_map(|t| t.0).for_each(|p| xyz(out, p));
            out.extend((0..corners).map(|i| i as f64));
        }
        G::TriangleMesh {
            mesh,
            is_static,
            is_convex,
            radius,
        } => {
            let (vertices, faces) = mesh
                .as_ref()
                .map_or((&[][..], &[][..]), |m| (m.vertices(), m.faces()));
            out.extend([
                bit(*is_static),
                bit(*is_convex),
                *radius,
                vertices.len() as f64,
                faces.len() as f64,
            ]);
            vertices.iter().for_each(|&p| xyz(out, p));
            faces.iter().for_each(|f| out.extend(f.map(|i| i as f64)));
        }
        G::Barrel(b) => out.extend([b.y_low, b.y_high, b.axis_vert, b.axis_hor, b.r_offset]),
        G::Point { point, radius } => {
            xyz(out, *point);
            out.push(*radius);
        }
        G::Segment(s) => {
            s.points.iter().for_each(|&p| xyz(out, p));
            out.extend([bit(s.owns[0]), bit(s.owns[1]), s.radius]);
        }
        G::Triangle(t) => t.0.iter().for_each(|&p| xyz(out, p)),
        G::ConnectedTriangle(t) => {
            t.vertices.iter().for_each(|&p| xyz(out, p));
            out.extend(t.neighbors.map(|n| bit(n.is_some())));
            t.neighbors
                .iter()
                .for_each(|n| xyz(out, n.unwrap_or(Vec3::ZERO)));
            out.extend(t.owns_vertex.map(bit));
            out.extend(t.owns_edge.map(bit));
            out.push(t.sphere_radius);
        }
        G::Path2D { path, sweep_radius } => {
            out.push(*sweep_radius);
            let elements = path.as_ref().map_or(&[][..], |p| p.elements());
            for &(ref element, duration) in elements {
                let primitive = match element {
                    Element::Primitive(p) => Some(*p),
                    Element::Spline(_) => None,
                };
                match primitive {
                    Some(Piece::Segment { start: a, end: b }) => {
                        out.push(0.);
                        xyz(out, a);
                        xyz(out, b);
                        out.extend([0., 0., duration]);
                    }
                    Some(Piece::Arc {
                        origin,
                        radius,
                        angle1,
                        angle2,
                        counterclockwise,
                    }) => {
                        out.push(1.);
                        xyz(out, origin.position);
                        out.extend([radius, angle1, angle2, bit(counterclockwise), 0., duration]);
                    }
                    None => out.extend([-1.; 10]),
                }
            }
        }
        G::Segment2D {
            segment,
            sweep_radius,
        } => {
            if let Piece::Segment { start, end } = segment {
                xyz(out, *start);
                xyz(out, *end);
            }
            out.push(*sweep_radius);
        }
        G::Arc2D { arc, sweep_radius } => {
            if let Piece::Arc {
                origin,
                radius,
                angle1,
                angle2,
                counterclockwise,
            } = arc
            {
                xyz(out, origin.position);
                out.extend([*radius, *angle1, *angle2, bit(*counterclockwise)]);
            }
            out.push(*sweep_radius);
        }
    }
}

/// Write a shape's state (21 values) and parameters to `out`.
pub(super) fn write_state(s: &CollisionShape, out: &mut Vec<f64>) {
    let method = s
        .contact_method()
        .map_or(-1., |m| f64::from(u8::from(m == ContactMethod::Smc)));
    let b = s.bounding_box();
    out.extend([
        f64::from(s.kind().code()),
        f64::from(u8::from(s.material().is_some())),
        method,
        f64::from(u8::from(s.is_mutable())),
        s.parent_shape().map_or(-1., |p| p as f64),
        b.min.x,
        b.min.y,
        b.min.z,
        b.max.x,
        b.max.y,
        b.max.z,
        s.radius().unwrap_or(f64::NAN),
        s.height().unwrap_or(f64::NAN),
        s.capsule_length().unwrap_or(f64::NAN),
    ]);
    let nan = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
    for p in [s.lengths().unwrap_or(nan), s.half_lengths().unwrap_or(nan)] {
        out.extend([p.x, p.y, p.z]);
    }
    out.push(s.sweep_radius().unwrap_or(f64::NAN));
    parameters(s, out);
}

/// The shape's state (21 values) and parameters, or 0 without a shape.
#[no_mangle]
pub extern "C" fn collision_shape_state() -> usize {
    SHAPE.with_borrow(|shape| {
        let Some(s) = shape else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            write_state(s, out);
            out.len()
        })
    })
}
