// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChUtilsInputOutput: body checkpoints, visualization asset tables and PovRay include
//! files, as text. The C++ functions write files. These return the file text.
//!
//! C++ defects, with the behaviour chosen here:
//! - `WriteCurvePovray` writes the first point as `<x, z, x>`. Every other point is
//!   `<x, z, y>`. The Rust writer writes `<x, z, y>` for all points.
//! - `WriteBodyShapesCheckpoint` writes `radius, radius, height` for cylinders, cones and
//!   capsules (and the sweep radius for rounded cylinders), but `ReadBodyShapesCheckpoint`
//!   reads `radius, height`. The reader here reads the layout the writer writes.
//! - The C++ readers and writers keep every value; a value that is not finite is refused here.

use super::csv::CsvWriter;
use crate::{
    color::Color,
    curve::BezierCurve,
    cxx_text::general,
    math::{Frame, Quat, Vec3},
};
use std::fmt::Write;

/// Largest checkpoint text read, in bytes, and largest body count.
const MAX_BYTES: usize = 64 * 1024 * 1024;
const MAX_BODIES: usize = 1 << 20;
const MAX_SHAPES: usize = 1 << 16;

pub(crate) fn identifier(name: &str) -> Option<&str> {
    let ok = !name.is_empty()
        && name.len() <= 128
        && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
        && !name.as_bytes()[0].is_ascii_digit();
    ok.then_some(name)
}

fn real(v: f64) -> Option<String> {
    v.is_finite().then(|| general(v, 6))
}

/// A triangle mesh with optional per-vertex normals, for [write_mesh_povray].
#[derive(Clone, Debug)]
pub struct PovMesh<'a> {
    pub vertices: &'a [Vec3],
    pub normals: &'a [Vec3],
    pub faces: &'a [[usize; 3]],
}

/// `WriteMeshPovray(trimesh, mesh_name, ...)`: the text of `[out_dir]/[mesh_name].inc`.
/// Vertices become `pos + rot.Rotate(v)` and normals `rot.Rotate(n)`. Axes are written as
/// `<x, z, y>`. The mesh name must be an identifier, and every face index must be valid.
pub fn write_mesh_povray(
    mesh: &PovMesh,
    name: &str,
    color: Color,
    pos: Vec3,
    rot: Quat,
    smoothed: bool,
) -> Option<String> {
    identifier(name)?;
    if mesh
        .faces
        .iter()
        .flatten()
        .any(|&i| i >= mesh.vertices.len())
        || (smoothed && mesh.normals.len() != mesh.vertices.len())
    {
        return None;
    }
    let point = |v: Vec3| Some(format!("<{}, {}, {}>", real(v.x)?, real(v.z)?, real(v.y)?));
    let mut out = format!(
        "#declare {name}_mesh = mesh2 {{\nvertex_vectors {{\n{}",
        mesh.vertices.len()
    );
    for &v in mesh.vertices {
        write!(out, ",\n{}", point(pos + rot.rotate(v))?).ok()?;
    }
    out.push_str("\n}\n");
    if smoothed {
        write!(out, "normal_vectors {{\n{}", mesh.normals.len()).ok()?;
        for &n in mesh.normals {
            write!(out, ",\n{}", point(rot.rotate(n))?).ok()?;
        }
        out.push_str("\n}\n");
    }
    write!(out, "face_indices {{\n{}", mesh.faces.len()).ok()?;
    for f in mesh.faces {
        write!(out, ",\n<{}, {}, {}>", f[0], f[1], f[2]).ok()?;
    }
    out.push_str("\n}\n");
    out.push_str("\n}\n");
    write!(
        out,
        "#declare {name} = object {{\n   {name}_mesh\n   texture {{\n      pigment {{color rgb<{}, {}, {}>}}\n      finish  {{phong 0.2  diffuse 0.6}}\n    }}\n}}\n",
        general(f64::from(color.r), 6),
        general(f64::from(color.g), 6),
        general(f64::from(color.b), 6),
    )
    .ok()?;
    (out.len() <= MAX_BYTES).then_some(out)
}

/// `WriteCurvePovray`: a sphere sweep along the curve with 20 points per segment.
pub fn write_curve_povray(
    curve: &BezierCurve,
    name: &str,
    radius: f64,
    color: Color,
) -> Option<String> {
    identifier(name)?;
    let radius_text = real(radius).filter(|_| radius > 0.0)?;
    const POINTS: usize = 20;
    let segments = curve.segment_count();
    let dt = 1.0 / POINTS as f64;
    let mut out = format!(
        "#declare {name} = object {{\n  sphere_sweep {{\n    linear_spline {},\n",
        POINTS * segments + 1
    );
    let mut point = |v: Vec3| -> Option<()> {
        writeln!(
            out,
            "        <{}, {}, {}> ,{radius_text}",
            real(v.x)?,
            real(v.z)?,
            real(v.y)?
        )
        .ok()
    };
    point(curve.sample_segment(0, 0.0)?.position)?;
    for segment in 0..segments {
        for step in 1..=POINTS {
            point(curve.sample_segment(segment, step as f64 * dt)?.position)?;
        }
    }
    write!(
        out,
        "    texture {{\n      pigment {{color rgb<{}, {}, {}>}}\n      finish  {{phong 0.2  diffuse 0.6}}\n     }}\n  }}\n}}\n",
        general(f64::from(color.r), 6),
        general(f64::from(color.g), 6),
        general(f64::from(color.b), 6),
    )
    .ok()?;
    Some(out)
}

/// `ChContactMethod` of a checkpoint (NSC is written as 0 and SMC as 1) and the
/// `ChContactMaterial` of a collision shape.
pub use crate::physics::contact_material::{ContactMaterial, ContactMethod};
use crate::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc, SurfaceFriction};

/// The eleven material fields in the order of `WriteBodyShapesCheckpoint`. NSC: static,
/// sliding, rolling and spinning friction, restitution, cohesion, damping, compliance (normal,
/// tangent, rolling, spinning). SMC: Young modulus, Poisson ratio, static and sliding friction,
/// restitution, adhesion constant, DMT adhesion multiplier, kn, gn, kt, gt.
fn material_fields(material: &ContactMaterial) -> [f32; 11] {
    match material {
        ContactMaterial::Nsc(m) => {
            let f = &m.friction;
            [
                f.static_friction,
                f.sliding_friction,
                f.rolling_friction,
                f.spinning_friction,
                f.restitution,
                m.cohesion,
                m.dampingf,
                m.compliance,
                m.compliance_t,
                m.compliance_rolling,
                m.compliance_spinning,
            ]
        }
        ContactMaterial::Smc(m) => {
            let f = &m.friction;
            [
                m.young_modulus,
                m.poisson_ratio,
                f.static_friction,
                f.sliding_friction,
                f.restitution,
                m.constant_adhesion,
                m.adhesion_mult_dmt,
                m.kn,
                m.gn,
                m.kt,
                m.gt,
            ]
        }
    }
}

/// The material that `ReadBodyShapesCheckpoint` builds from the eleven fields with the float
/// setters of ChContactMaterial; the fields that the file omits keep their defaults. A value
/// that is not finite in single precision is rejected.
fn material_from_fields(method: ContactMethod, v: [f64; 11]) -> Option<ContactMaterial> {
    let v = v.map(|x| x as f32);
    v.iter().all(|x| x.is_finite()).then_some(())?;
    Some(match method {
        ContactMethod::Nsc => ContactMaterial::Nsc(ContactMaterialNsc {
            friction: SurfaceFriction {
                static_friction: v[0],
                sliding_friction: v[1],
                rolling_friction: v[2],
                spinning_friction: v[3],
                restitution: v[4],
            },
            cohesion: v[5],
            dampingf: v[6],
            compliance: v[7],
            compliance_t: v[8],
            compliance_rolling: v[9],
            compliance_spinning: v[10],
        }),
        ContactMethod::Smc => ContactMaterial::Smc(ContactMaterialSmc {
            friction: SurfaceFriction {
                static_friction: v[2],
                sliding_friction: v[3],
                restitution: v[4],
                ..SurfaceFriction::default()
            },
            young_modulus: v[0],
            poisson_ratio: v[1],
            constant_adhesion: v[5],
            adhesion_mult_dmt: v[6],
            kn: v[7],
            gn: v[8],
            kt: v[9],
            gt: v[10],
            ..ContactMaterialSmc::default()
        }),
    })
}

/// Collision shape with the dimensions the checkpoint stores.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CollisionShape {
    Sphere {
        radius: f64,
    },
    Ellipsoid {
        axes: Vec3,
    },
    Box {
        half_lengths: Vec3,
    },
    RoundedBox {
        half_lengths: Vec3,
        sweep_radius: f64,
    },
    Cylinder {
        radius: f64,
        height: f64,
    },
    RoundedCylinder {
        radius: f64,
        height: f64,
        sweep_radius: f64,
    },
    Capsule {
        radius: f64,
        height: f64,
    },
    Cone {
        radius: f64,
        height: f64,
    },
}

impl CollisionShape {
    /// `ChCollisionShape::Type` and the dimensions as written.
    fn record(&self) -> (i64, Vec<f64>) {
        match *self {
            Self::Sphere { radius } => (0, vec![radius]),
            Self::Ellipsoid { axes } => (1, vec![axes.x, axes.y, axes.z]),
            Self::Box { half_lengths: h } => (2, vec![h.x, h.y, h.z]),
            Self::RoundedBox {
                half_lengths: h,
                sweep_radius,
            } => (3, vec![h.x, h.y, h.z, sweep_radius]),
            Self::Cylinder { radius, height } => (4, vec![radius, radius, height]),
            Self::RoundedCylinder {
                radius,
                height,
                sweep_radius,
            } => (5, vec![radius, radius, height, sweep_radius]),
            Self::Capsule { radius, height } => (6, vec![radius, radius, height]),
            Self::Cone { radius, height } => (14, vec![radius, radius, height]),
        }
    }

    fn parse(kind: i64, d: &[f64]) -> Option<Self> {
        let v = |i: usize| d.get(i).copied();
        let vec = || Some(Vec3::new(v(0)?, v(1)?, v(2)?));
        let count = |n: usize| (d.len() == n).then_some(());
        Some(match kind {
            0 => {
                count(1)?;
                Self::Sphere { radius: v(0)? }
            }
            1 => {
                count(3)?;
                Self::Ellipsoid { axes: vec()? }
            }
            2 => {
                count(3)?;
                Self::Box {
                    half_lengths: vec()?,
                }
            }
            3 => {
                count(4)?;
                Self::RoundedBox {
                    half_lengths: vec()?,
                    sweep_radius: v(3)?,
                }
            }
            4 | 6 | 14 => {
                count(3)?;
                let (radius, height) = (v(0)?, v(2)?);
                (v(1)? == radius).then_some(())?;
                match kind {
                    4 => Self::Cylinder { radius, height },
                    6 => Self::Capsule { radius, height },
                    _ => Self::Cone { radius, height },
                }
            }
            5 => {
                count(4)?;
                (v(1)? == v(0)?).then_some(())?;
                Self::RoundedCylinder {
                    radius: v(0)?,
                    height: v(2)?,
                    sweep_radius: v(3)?,
                }
            }
            _ => return None,
        })
    }
}

/// One collision shape of a body, in the body frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeRecord {
    pub position: Vec3,
    pub rotation: Quat,
    pub material: ContactMaterial,
    pub shape: CollisionShape,
}

/// One body of a DEM checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyRecord {
    pub tag: i32,
    pub fixed: bool,
    pub collision: bool,
    pub family_group: i16,
    pub family_mask: i16,
    pub mass: f64,
    pub inertia_xx: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub rotation_dt: Quat,
    pub shapes: Vec<ShapeRecord>,
}

/// `WriteBodyShapesCheckpoint`: the checkpoint file text. Values print with `precision`
/// significant digits. C++ uses the stream default of 6, which loses precision.
pub fn write_body_shapes_checkpoint(
    method: ContactMethod,
    bodies: &[BodyRecord],
    precision: usize,
) -> Option<String> {
    let mut csv = CsvWriter::new(" ")?;
    csv.set_precision(precision)?;
    let tab = "    ";
    csv.int(i64::from(method == ContactMethod::Smc))?.endl()?;
    for b in bodies.iter().take(MAX_BODIES + 1) {
        csv.int(b.tag.into())?
            .boolean(b.fixed)?
            .boolean(b.collision)?
            .text(tab)?;
        csv.int(b.family_group.into())?
            .int(b.family_mask.into())?
            .text(tab)?;
        csv.real(b.mass)?.vec3(b.inertia_xx)?.text(tab)?;
        csv.vec3(b.position)?.quat(b.rotation)?.text(tab)?;
        csv.vec3(b.velocity)?.quat(b.rotation_dt)?.text(tab)?;
        csv.endl()?;
        csv.int(i64::try_from(b.shapes.len()).ok()?)?.endl()?;
        for s in &b.shapes {
            csv.vec3(s.position)?.quat(s.rotation)?.text(tab)?;
            (s.material.method() == method).then_some(())?;
            csv.reals(&material_fields(&s.material).map(f64::from))?;
            csv.text(tab)?;
            let (kind, dims) = s.shape.record();
            csv.int(kind)?.reals(&dims)?.endl()?;
        }
    }
    (bodies.len() <= MAX_BODIES).then_some(())?;
    Some(csv.file_text(""))
}

fn numbers<T: std::str::FromStr>(line: &str) -> Option<Vec<T>> {
    line.split_ascii_whitespace()
        .map(|t| t.parse().ok())
        .collect()
}

fn reals(line: &str) -> Option<Vec<f64>> {
    numbers(line).filter(|v: &Vec<f64>| v.iter().all(|x| x.is_finite()))
}

/// `ReadBodyShapesCheckpoint` as a pure parser. It checks the contact method against
/// `method`, bounds the sizes, and rejects a truncated or malformed file as a whole.
pub fn read_body_shapes_checkpoint(text: &str, method: ContactMethod) -> Option<Vec<BodyRecord>> {
    (text.len() <= MAX_BYTES).then_some(())?;
    let mut lines = text.lines();
    let first: Vec<i64> = numbers(lines.next()?)?;
    (first.as_slice() == [i64::from(method == ContactMethod::Smc)]).then_some(())?;
    let mut bodies = Vec::new();
    while let Some(line) = lines.next() {
        if bodies.len() >= MAX_BODIES {
            return None;
        }
        let head = reals(line)?;
        (head.len() == 5 + 1 + 3 + 7 + 7 && head[..5].iter().all(|v| v.fract() == 0.))
            .then_some(())?;
        let int = |i: usize| head[i] as i64;
        let vec = |i: usize| Vec3::new(head[i], head[i + 1], head[i + 2]);
        let quat = |i: usize| Quat::new(head[i], head[i + 1], head[i + 2], head[i + 3]);
        let count: Vec<usize> = numbers(lines.next()?)?;
        let [count] = count.as_slice() else {
            return None;
        };
        (*count <= MAX_SHAPES).then_some(())?;
        let mut shapes = Vec::new();
        for _ in 0..*count {
            let v = reals(lines.next()?)?;
            let (pose, rest) = v.split_at_checked(7)?;
            let (material, rest) = rest.split_at_checked(11)?;
            let (&kind, dims) = rest.split_first()?;
            (kind.fract() == 0.).then_some(())?;
            let material: [f64; 11] = material.try_into().ok()?;
            shapes.push(ShapeRecord {
                position: Vec3::new(pose[0], pose[1], pose[2]),
                rotation: Quat::new(pose[3], pose[4], pose[5], pose[6]),
                material: material_from_fields(method, material)?,
                shape: CollisionShape::parse(kind as i64, dims)?,
            });
        }
        bodies.push(BodyRecord {
            tag: i32::try_from(int(0)).ok()?,
            fixed: int(1) != 0,
            collision: int(2) != 0,
            family_group: i16::try_from(int(3)).ok()?,
            family_mask: i16::try_from(int(4)).ok()?,
            mass: head[5],
            inertia_xx: vec(6),
            position: vec(9),
            rotation: quat(12),
            velocity: vec(16),
            rotation_dt: quat(19),
            shapes,
        });
    }
    Some(bodies)
}

/// Numbers of one body and of one shape of [records_to_numbers].
const BODY_NUMBERS: usize = 24;
const SHAPE_NUMBERS: usize = 23;

/// The records as numbers, for a host without these types. A body is its tag, fixed and
/// collision flags, family group and mask, mass, inertia, position, rotation (WXYZ), velocity,
/// rotation rate and number of shapes. A shape is its position, rotation, eleven material
/// fields, `ChCollisionShape::Type` and four dimensions as written, the unused ones 0.
pub fn records_to_numbers(bodies: &[BodyRecord]) -> Vec<f64> {
    let shapes: usize = bodies.iter().map(|b| b.shapes.len()).sum();
    let mut out = Vec::with_capacity(bodies.len() * BODY_NUMBERS + shapes * SHAPE_NUMBERS);
    let put = |out: &mut Vec<f64>, v: Vec3| out.extend([v.x, v.y, v.z]);
    let turn = |out: &mut Vec<f64>, q: Quat| out.extend([q.w, q.x, q.y, q.z]);
    for b in bodies {
        out.extend([
            b.tag.into(),
            f64::from(u8::from(b.fixed)),
            f64::from(u8::from(b.collision)),
            b.family_group.into(),
            b.family_mask.into(),
            b.mass,
        ]);
        put(&mut out, b.inertia_xx);
        put(&mut out, b.position);
        turn(&mut out, b.rotation);
        put(&mut out, b.velocity);
        turn(&mut out, b.rotation_dt);
        out.push(b.shapes.len() as f64);
        for s in &b.shapes {
            put(&mut out, s.position);
            turn(&mut out, s.rotation);
            out.extend(material_fields(&s.material).map(f64::from));
            let (kind, mut dims) = s.shape.record();
            dims.resize(4, 0.);
            out.push(kind as f64);
            out.extend(dims);
        }
    }
    out
}

/// The records of [records_to_numbers]. None for a number that is not finite, an integer field
/// with a fraction or out of range, an unknown shape type or a wrong length.
pub fn records_from_numbers(method: ContactMethod, v: &[f64]) -> Option<Vec<BodyRecord>> {
    v.iter().all(|x| x.is_finite()).then_some(())?;
    let whole = |x: f64| (x.fract() == 0. && x.abs() < 9e15).then_some(x as i64);
    let flag = |x: f64| (x == 0. || x == 1.).then_some(x == 1.);
    let vec = |v: &[f64], i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let quat = |v: &[f64], i: usize| Quat::new(v[i], v[i + 1], v[i + 2], v[i + 3]);
    let mut bodies = Vec::new();
    let mut rest = v;
    while !rest.is_empty() {
        let (b, tail) = rest.split_at_checked(BODY_NUMBERS)?;
        let count = usize::try_from(whole(b[23])?).ok()?;
        (count <= MAX_SHAPES && bodies.len() < MAX_BODIES).then_some(())?;
        let (rows, tail) = tail.split_at_checked(count * SHAPE_NUMBERS)?;
        rest = tail;
        let shapes = rows.as_chunks::<SHAPE_NUMBERS>().0.iter().map(|s| {
            let kind = whole(s[18])?;
            let used = match kind {
                0 => 1,
                3 | 5 => 4,
                _ => 3,
            };
            s[19 + used..].iter().all(|x| *x == 0.).then_some(())?;
            Some(ShapeRecord {
                position: vec(s, 0),
                rotation: quat(s, 3),
                material: material_from_fields(method, s[7..18].try_into().ok()?)?,
                shape: CollisionShape::parse(kind, &s[19..19 + used])?,
            })
        });
        bodies.push(BodyRecord {
            tag: i32::try_from(whole(b[0])?).ok()?,
            fixed: flag(b[1])?,
            collision: flag(b[2])?,
            family_group: i16::try_from(whole(b[3])?).ok()?,
            family_mask: i16::try_from(whole(b[4])?).ok()?,
            mass: b[5],
            inertia_xx: vec(b, 6),
            position: vec(b, 9),
            rotation: quat(b, 12),
            velocity: vec(b, 16),
            rotation_dt: quat(b, 19),
            shapes: shapes.collect::<Option<_>>()?,
        });
    }
    Some(bodies)
}

/// A visual shape that [write_visualization_assets] writes. C++ leaves the other kinds out.
#[derive(Clone, Debug, PartialEq)]
pub enum AssetGeometry {
    /// Dimensions in m: radius, semi-axes, half-lengths, height and sphere radius, as the
    /// getters of the C++ shape return them.
    Solid(CollisionShape),
    /// `ChVisualShapeTriangleMesh`: the name of the mesh.
    TriangleMesh(String),
    /// `ChVisualShapeLine` with a `ChLineBezier`: the name of the shape.
    Bezier(String),
}

/// One instance of a visual shape.
#[derive(Clone, Debug, PartialEq)]
pub struct AssetShape {
    /// Pose in the reference frame of the body.
    pub frame: Frame,
    /// Diffuse color of the first material; None without one gives the default material.
    pub color: Option<Color>,
    pub geometry: AssetGeometry,
}

/// One body of [write_visualization_assets].
#[derive(Clone, Debug, PartialEq)]
pub struct AssetBody {
    /// `GetIdentifier`.
    pub id: i32,
    /// `IsActive`: neither fixed nor asleep.
    pub active: bool,
    /// `GetFrameRefToAbs`.
    pub frame: Frame,
    pub shapes: Vec<AssetShape>,
}

/// The visual shape of a spring-damper.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringVisual {
    /// `ChVisualShapeSegment`.
    Segment,
    /// `ChVisualShapeSpring`.
    Coil,
}

/// A link that [write_visualization_assets] writes, in the absolute frame. C++ leaves the
/// other kinds out.
#[derive(Clone, Debug, PartialEq)]
pub enum AssetLink {
    /// The frame of marker 1.
    Revolute(Frame),
    Spherical(Frame),
    Prismatic(Frame),
    Cylindrical(Frame),
    /// `GetFrame1Abs` and the rotation of `GetFrame2Abs`.
    Universal(Frame, Quat),
    /// `ChLinkTSDA`: its end points and its visual shapes.
    Tsda(Vec3, Vec3, Vec<SpringVisual>),
    Distance(Vec3, Vec3),
    RevoluteSpherical(Vec3, Vec3),
}

/// `WriteVisualizationAssets`: the text of a file with the poses of the bodies (with
/// `body_info`), the visual shapes, the links and the spring-dampers, for an offline renderer.
/// Only bodies that `selector` accepts are written; `|_| true` is the overload without one.
/// Numbers print with six significant digits. None for a delimiter that [CsvWriter::new]
/// refuses, a value that is not finite, or a name with a quote or a control character, which
/// would break its row.
pub fn write_visualization_assets(
    bodies: &[AssetBody],
    links: &[AssetLink],
    selector: impl Fn(&AssetBody) -> bool,
    body_info: bool,
    delimiter: &str,
) -> Option<String> {
    let mut csv = CsvWriter::new(delimiter)?;
    let selected: Vec<_> = bodies.iter().filter(|b| selector(b)).collect();
    let mut counts = [0_usize; 4];
    if body_info {
        for b in &selected {
            csv.int(b.id.into())?.boolean(b.active)?;
            csv.vec3(b.frame.position)?.quat(b.frame.rotation)?.endl()?;
        }
        counts[0] = selected.len();
    }
    for b in &selected {
        for s in &b.shapes {
            let frame = b.frame * s.frame;
            csv.int(b.id.into())?.boolean(b.active)?;
            csv.vec3(frame.position)?.quat(frame.rotation)?;
            // ChVisualMaterial::Default is white.
            csv.color(s.color.unwrap_or(Color::new(1., 1., 1.)))?;
            // POVRayShapeType, which is not ChCollisionShape::Type.
            match &s.geometry {
                AssetGeometry::Solid(solid) => {
                    let (kind, dims) = match *solid {
                        CollisionShape::Sphere { radius } => (0, vec![radius]),
                        CollisionShape::Ellipsoid { axes: a } => (1, vec![a.x, a.y, a.z]),
                        CollisionShape::Box { half_lengths: h } => (2, vec![h.x, h.y, h.z]),
                        CollisionShape::Cylinder { radius, height } => (3, vec![radius, height]),
                        CollisionShape::Capsule { radius, height } => (7, vec![radius, height]),
                        CollisionShape::Cone { radius, height } => (8, vec![radius, height]),
                        CollisionShape::RoundedBox {
                            half_lengths: h,
                            sweep_radius,
                        } => (9, vec![h.x, h.y, h.z, sweep_radius]),
                        CollisionShape::RoundedCylinder {
                            radius,
                            height,
                            sweep_radius,
                        } => (10, vec![radius, height, sweep_radius]),
                    };
                    csv.int(kind)?.reals(&dims)?;
                }
                AssetGeometry::TriangleMesh(name) => {
                    csv.int(5)?.text(&quoted(name)?)?;
                }
                AssetGeometry::Bezier(name) => {
                    csv.int(11)?.text(&quoted(name)?)?;
                }
            }
            csv.endl()?;
            counts[1] += 1;
        }
    }
    for link in links {
        match link {
            AssetLink::Revolute(f) => axis_row(&mut csv, 0, f)?,
            AssetLink::Spherical(f) => csv.int(1)?.vec3(f.position)?.endl()?,
            AssetLink::Prismatic(f) => axis_row(&mut csv, 2, f)?,
            AssetLink::Cylindrical(f) => axis_row(&mut csv, 8, f)?,
            AssetLink::Universal(f, second) => {
                csv.int(3)?.vec3(f.position)?;
                csv.vec3(f.rotation.rotate(Vec3::X))?;
                csv.vec3(second.rotate(Vec3::Y))?.endl()?
            }
            AssetLink::Tsda(a, b, _) => csv.int(7)?.vec3(*a)?.vec3(*b)?.endl()?,
            AssetLink::Distance(a, b) => csv.int(4)?.vec3(*a)?.vec3(*b)?.endl()?,
            AssetLink::RevoluteSpherical(a, b) => csv.int(9)?.vec3(*a)?.vec3(*b)?.endl()?,
        };
    }
    counts[2] = links.len();
    for link in links {
        if let AssetLink::Tsda(a, b, visuals) = link {
            for v in visuals {
                csv.int(i64::from(*v == SpringVisual::Coil))?;
                csv.vec3(*a)?.vec3(*b)?.endl()?;
            }
            counts[3] += visuals.len();
        }
    }
    let mut header = counts.map(|n| n.to_string()).join(delimiter);
    header.push_str(delimiter);
    header.push('\n');
    Some(csv.file_text(&header))
}

fn quoted(name: &str) -> Option<String> {
    let ok = !name.contains(|c: char| c == '"' || c.is_control());
    ok.then(|| format!("\"{name}\""))
}

/// A link type, a position and the direction of the Z axis.
fn axis_row<'a>(csv: &'a mut CsvWriter, kind: i64, f: &Frame) -> Option<&'a mut CsvWriter> {
    csv.int(kind)?.vec3(f.position)?;
    csv.vec3(f.rotation.rotate(Vec3::Z))?.endl()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(shape: CollisionShape, material: ContactMaterial) -> BodyRecord {
        BodyRecord {
            tag: 7,
            fixed: false,
            collision: true,
            family_group: 1,
            family_mask: -1,
            mass: 2.5,
            inertia_xx: Vec3::new(1., 2., 3.),
            position: Vec3::new(0.5, -1., 4.),
            rotation: Quat::new(1., 0., 0., 0.),
            velocity: Vec3::new(0., 0., -9.5),
            rotation_dt: Quat::new(0., 0.25, 0., 0.),
            shapes: vec![ShapeRecord {
                position: Vec3::new(0.125, 0., 0.),
                rotation: Quat::new(0.5, 0.5, 0.5, 0.5),
                material: material_for(&material),
                shape,
            }],
        }
    }

    fn material_for(m: &ContactMaterial) -> ContactMaterial {
        *m
    }

    #[test]
    fn checkpoint_round_trips_every_shape_with_full_precision() {
        let nsc = material_from_fields(
            ContactMethod::Nsc,
            [0.5, 0.25, 0., 0., 0.125, 0., 0., 1e-5, 1e-5, 0., 0.],
        )
        .unwrap();
        let smc = material_from_fields(
            ContactMethod::Smc,
            [2e7, 0.3, 0.4, 0.4, 0.1, 0., 0., 1e5, 1e3, 1e5, 1e3],
        )
        .unwrap();
        assert_eq!(material_fields(&smc)[7..], [1e5, 1e3, 1e5, 1e3]);
        assert!(material_from_fields(ContactMethod::Nsc, [1e39; 11]).is_none());
        let shapes = [
            CollisionShape::Sphere { radius: 0.1 },
            CollisionShape::Ellipsoid {
                axes: Vec3::new(1., 2., 3.),
            },
            CollisionShape::Box {
                half_lengths: Vec3::new(0.5, 0.25, 0.125),
            },
            CollisionShape::RoundedBox {
                half_lengths: Vec3::new(1., 1., 1.),
                sweep_radius: 0.05,
            },
            CollisionShape::Cylinder {
                radius: 0.5,
                height: 2.,
            },
            CollisionShape::RoundedCylinder {
                radius: 0.5,
                height: 2.,
                sweep_radius: 0.1,
            },
            CollisionShape::Capsule {
                radius: 0.5,
                height: 2.,
            },
            CollisionShape::Cone {
                radius: 0.5,
                height: 2.,
            },
        ];
        for (method, material) in [(ContactMethod::Nsc, nsc), (ContactMethod::Smc, smc)] {
            let bodies: Vec<_> = shapes.iter().map(|s| body(*s, material)).collect();
            let text = write_body_shapes_checkpoint(method, &bodies, 17).unwrap();
            assert_eq!(read_body_shapes_checkpoint(&text, method).unwrap(), bodies);
            // The other contact method is refused.
            let other = if method == ContactMethod::Nsc {
                ContactMethod::Smc
            } else {
                ContactMethod::Nsc
            };
            assert!(read_body_shapes_checkpoint(&text, other).is_none());
            // Every truncation inside a body is rejected as a whole.
            let cut = text.rfind('\n').unwrap();
            assert!(read_body_shapes_checkpoint(&text[..cut - 3], method).is_none());
        }
        // A cylinder with unequal radii cannot come from the writer.
        let bad = "0\n1 0 1     0 0     1 0 0 0     0 0 0 1 0 0 0     0 0 0 0 0 0 0     \n1\n0 0 0 1 0 0 0     0.5 0 0 0 0 0 0 0 0 0 0     4 1 2 3\n";
        assert!(read_body_shapes_checkpoint(bad, ContactMethod::Nsc).is_none());
        // A material of the other method is rejected on write.
        assert!(
            write_body_shapes_checkpoint(ContactMethod::Smc, &[body(shapes[0], nsc)], 6).is_none()
        );
    }

    #[test]
    fn povray_mesh_swaps_y_and_z_and_rotates() {
        let vertices = [
            Vec3::new(1., 2., 3.),
            Vec3::new(0., 0., 0.),
            Vec3::new(1., 0., 0.),
        ];
        let mesh = PovMesh {
            vertices: &vertices,
            normals: &[],
            faces: &[[0, 1, 2]],
        };
        let text = write_mesh_povray(
            &mesh,
            "m",
            Color::new(0.5, 0.25, 1.),
            Vec3::new(10., 0., 0.),
            Quat::new(1., 0., 0., 0.),
            false,
        )
        .unwrap();
        assert!(text.starts_with("#declare m_mesh = mesh2 {\nvertex_vectors {\n3,\n<11, 3, 2>,\n<10, 0, 0>,\n<11, 0, 0>\n}\n"));
        assert!(text
            .contains("face_indices {\n1,\n<0, 1, 2>\n}\n\n}\n#declare m = object {\n   m_mesh\n"));
        assert!(text.contains("pigment {color rgb<0.5, 0.25, 1>}"));
        let bad_face = PovMesh {
            vertices: &vertices,
            normals: &[],
            faces: &[[0, 1, 3]],
        };
        assert!(write_mesh_povray(
            &bad_face,
            "m",
            Color::new(0., 0., 0.),
            Vec3::new(0., 0., 0.),
            Quat::new(1., 0., 0., 0.),
            false
        )
        .is_none());
        assert!(write_mesh_povray(
            &mesh,
            "bad name",
            Color::new(0., 0., 0.),
            Vec3::new(0., 0., 0.),
            Quat::new(1., 0., 0., 0.),
            false
        )
        .is_none());
        assert!(write_mesh_povray(
            &mesh,
            "m",
            Color::new(0., 0., 0.),
            Vec3::new(0., 0., 0.),
            Quat::new(1., 0., 0., 0.),
            true
        )
        .is_none());
    }

    #[test]
    fn povray_curve_uses_y_for_the_first_point() {
        let curve =
            BezierCurve::new(vec![Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.)], false).unwrap();
        let text = write_curve_povray(&curve, "path", 0.03, Color::new(0.8, 0.8, 0.2)).unwrap();
        assert!(text.contains("linear_spline 21,\n        <1, 3, 2> ,0.03\n"));
        assert_eq!(text.matches(" ,0.03\n").count(), 21);
        assert!(text.ends_with("     }\n  }\n}\n"));
        assert!(write_curve_povray(&curve, "path", 0., Color::new(0., 0., 0.)).is_none());
    }
}
