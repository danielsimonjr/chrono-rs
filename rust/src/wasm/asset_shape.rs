//! ChVisualShape properties, ChVisualShapeModelFile, ChVisualShapeLine,
//! ChVisualShapePath and ChVisualShapeTriangleMesh for JavaScript: one
//! shape of each kind per module. Targets: 0 properties, 1 model file,
//! 2 line, 3 path, 4 triangle mesh.
use super::geometry::{DATA, INPUT};
use crate::{
    assets::point_point::{PointPointKind, PointPointShape, RotSpringShape},
    assets::shape::{
        Camera, LineShape, ModelFileShape, PathShape, ShapeLine, ShapeProperties,
        TriangleMeshShape, MAX_MODIFIED_VERTICES,
    },
    geometry::Aabb,
    line_bezier::LineBezier,
    line_path::Piece,
    line_spline::Line,
    math::{Frame, Quat, Vec3},
    rays::Material,
    surface::ConnectedAsset,
};
use std::{cell::RefCell, sync::Arc};

#[derive(Default)]
struct Shapes {
    properties: ShapeProperties,
    file: ModelFileShape,
    line: LineShape,
    path: PathShape,
    mesh: TriangleMeshShape,
    camera: Camera,
}

thread_local! {
    static SHAPES: RefCell<Shapes> = RefCell::new(Shapes::default());
    static POINT_POINT: RefCell<PointPointState> = const { RefCell::new(PointPointState::None) };
}

/// The one ChVisualShapePointPoint or ChVisualShapeRotSpring of the module.
enum PointPointState {
    None,
    Shape(PointPointShape),
    Rot(RotSpringShape),
}

fn aabb(b: Aabb) -> [f64; 6] {
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

fn output(values: Vec<f64>) -> usize {
    let n = values.len();
    DATA.with(|d| d.replace(values));
    n
}

/// Most bytes of a curve, mesh or model file in the input buffer. A mesh
/// text grows several times when parsed, so one call stays below 96 MiB.
const MAX_TEXT: usize = 8 << 20;

fn input_text() -> Option<String> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TEXT {
            return None;
        }
        std::str::from_utf8(bytes).ok().map(str::to_owned)
    })
}

/// Restores the defaults of the five shapes.
#[no_mangle]
pub extern "C" fn asset_shape_reset() {
    SHAPES.with(|s| s.replace(Shapes::default()));
}

/// Writes the state of a target and returns the number of values:
/// properties [visible, mutable, double faced, materials, box];
/// file [filename bytes, scale]; line and path [render points, thickness,
/// box]; mesh [wireframe, backface cull, fixed connectivity, modified
/// count, scale, box, modified indices]. 0 for an unknown target.
#[no_mangle]
pub extern "C" fn asset_shape_get(target: u32) -> usize {
    let flag = |b: bool| b as u8 as f64;
    let values = SHAPES.with_borrow(|s| {
        let mut v = Vec::new();
        match target {
            0 => {
                let p = &s.properties;
                v.extend([
                    flag(p.is_visible()),
                    flag(p.is_mutable()),
                    flag(p.is_double_faced()),
                    p.num_materials() as f64,
                ]);
                v.extend(aabb(p.bounding_box()));
            }
            1 => {
                let sc = s.file.scale();
                v.extend([s.file.filename().len() as f64, sc.x, sc.y, sc.z]);
            }
            2 => {
                v.extend([s.line.num_render_points() as f64, s.line.thickness()]);
                v.extend(aabb(s.line.bounding_box()));
            }
            3 => {
                v.extend([s.path.num_render_points() as f64, s.path.thickness()]);
                v.extend(aabb(s.path.bounding_box()));
            }
            4 => {
                let m = &s.mesh;
                let sc = m.scale();
                v.extend([
                    flag(m.is_wireframe()),
                    flag(m.is_backface_cull()),
                    flag(m.is_fixed_connectivity()),
                ]);
                v.extend([m.modified_vertices().len() as f64, sc.x, sc.y, sc.z]);
                v.extend(aabb(m.bounding_box()));
                v.extend(m.modified_vertices().iter().map(|&i| f64::from(i)));
            }
            _ => return None,
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// Sets a flag: properties 0 visible, 1 mutable, 2 double faced; mesh
/// 0 wireframe, 1 backface cull, 2 fixed connectivity (set only). Returns
/// 1, or 0 for an unknown target or flag.
#[no_mangle]
pub extern "C" fn asset_shape_set_flag(target: u32, flag: u32, on: bool) -> u32 {
    SHAPES.with_borrow_mut(|s| {
        match (target, flag) {
            (0, 0) => s.properties.set_visible(on),
            (0, 1) => s.properties.set_mutable(on),
            (0, 2) => s.properties.set_double_faced(on),
            (4, 0) => s.mesh.set_wireframe(on),
            (4, 1) => s.mesh.set_backface_cull(on),
            (4, 2) if on => s.mesh.set_fixed_connectivity(),
            _ => return 0,
        }
        1
    })
}

/// Sets a number: file 0 scale (x, y, z), 1 uniform scale (x); line and
/// path 0 render points (x), 1 thickness (x); mesh 0 scale. Returns 1, or
/// 0 with the shape unchanged.
#[no_mangle]
pub extern "C" fn asset_shape_set_number(target: u32, field: u32, x: f64, y: f64, z: f64) -> u32 {
    let points =
        |v: f64| (v.fract() == 0.0 && (0.0..=f64::from(u32::MAX)).contains(&v)).then_some(v as u32);
    SHAPES.with_borrow_mut(|s| {
        let done = match (target, field) {
            (1, 0) => s.file.set_scale(Vec3::new(x, y, z)),
            (1, 1) => s.file.set_scale_uniform(x),
            (2, 0) => points(x).and_then(|n| s.line.set_num_render_points(n)),
            (2, 1) => s.line.set_thickness(x),
            (3, 0) => points(x).and_then(|n| s.path.set_num_render_points(n)),
            (3, 1) => s.path.set_thickness(x),
            (4, 0) => s.mesh.set_scale(Vec3::new(x, y, z)),
            _ => None,
        };
        done.is_some() as u32
    })
}

/// Adds (`op` 0, returns the new count) or sets (`op` 1, material `index`,
/// returns 1) a material with diffuse colour (r, g, b). 0 with the
/// properties unchanged when refused.
#[no_mangle]
pub extern "C" fn asset_shape_material(op: u32, index: u32, r: f64, g: f64, b: f64) -> u32 {
    let mut material = Material::default();
    if material.set_diffuse_color(Vec3::new(r, g, b)).is_none() {
        return 0;
    }
    SHAPES.with_borrow_mut(|s| match op {
        0 => s.properties.add_material(material).map_or(0, |n| n as u32),
        1 => s
            .properties
            .set_material(index as usize, material)
            .is_some() as u32,
        _ => 0,
    })
}

/// Writes the diffuse colour of material `index`; 3, or 0 past the end.
#[no_mangle]
pub extern "C" fn asset_shape_material_diffuse(index: u32) -> usize {
    let c = SHAPES.with_borrow(|s| s.properties.material(index as usize).map(|m| m.diffuse));
    c.map_or(0, |c| output(vec![c.x, c.y, c.z]))
}

/// Sets the file name (target 1), line name (2) or mesh name (4) from the
/// input text. Returns 1, or 0 with the shape unchanged.
#[no_mangle]
pub extern "C" fn asset_shape_set_text(target: u32) -> u32 {
    let Some(text) = input_text() else { return 0 };
    SHAPES.with_borrow_mut(|s| {
        match target {
            1 => s.file.set_filename(&text),
            2 => s.line.set_name(&text),
            4 => s.mesh.set_name(&text),
            _ => None,
        }
        .is_some() as u32
    })
}

/// Copies the file name (1), line name (2) or mesh name (4) to the input
/// buffer and returns its length; `u32::MAX` for an unknown target.
#[no_mangle]
pub extern "C" fn asset_shape_text(target: u32) -> u32 {
    let text = SHAPES.with_borrow(|s| match target {
        1 => Some(s.file.filename().to_owned()),
        2 => Some(s.line.name().to_owned()),
        4 => Some(s.mesh.name().to_owned()),
        _ => None,
    });
    let Some(text) = text else { return u32::MAX };
    let n = text.len() as u32;
    INPUT.with(|p| p.replace(text.into_bytes()));
    n
}

/// GetBoundingBox of the model file whose contents are the input bytes;
/// `compiled` reads STL as binary only, as the compiled C++ does. Contents
/// above 8 MiB give the empty box, as a file that does not load.
#[no_mangle]
pub extern "C" fn asset_shape_file_box(compiled: bool) -> usize {
    let b = INPUT.with_borrow(|bytes| {
        SHAPES.with_borrow(|s| {
            if bytes.len() > MAX_TEXT {
                Aabb::default()
            } else if compiled {
                s.file.bounding_box_compiled(bytes)
            } else {
                s.file.bounding_box(bytes)
            }
        })
    });
    output(aabb(b).to_vec())
}

/// Sets the curve of the line: a ChBezierCurve in the 3- or 9-column text
/// format of the input buffer. Returns 1, or 0 with the line unchanged.
#[no_mangle]
pub extern "C" fn asset_shape_line_bezier() -> u32 {
    let Some(line) = input_text().and_then(|t| LineBezier::parse(&t)) else {
        return 0;
    };
    SHAPES.with_borrow_mut(|s| s.line.set_line_geometry(ShapeLine::Bezier(Arc::new(line))));
    1
}

/// Sets the curve of the line to the segment from a to b. Returns 1, or 0
/// for a point that is not finite.
#[no_mangle]
pub extern "C" fn asset_shape_line_segment(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> u32 {
    let (start, end) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
    if !(start.is_finite() && end.is_finite()) {
        return 0;
    }
    SHAPES.with_borrow_mut(|s| {
        s.line
            .set_line_geometry(ShapeLine::Other(Arc::new(Piece::Segment { start, end })))
    });
    1
}

/// ChVisualShapePath::SetPathGeometry of the pieces of `createLinePath` in the number buffer.
/// Returns 1, or 0 with the shape unchanged for invalid pieces.
#[no_mangle]
pub extern "C" fn asset_shape_path_set(closed: bool) -> u32 {
    let Some(path) = DATA.with_borrow(|data| super::line_path::decode(data, closed)) else {
        return 0;
    };
    SHAPES.with_borrow_mut(|s| s.path.set_path_geometry(Arc::new(path)));
    1
}

/// ChVisualShapePath::GetPathGeometry: [piece count, duration, length, closed flag] in the
/// number buffer; returns 4, or 0 for the default shape without a path.
#[no_mangle]
pub extern "C" fn asset_shape_path_get() -> usize {
    let values = SHAPES.with_borrow(|s| {
        let p = s.path.path_geometry()?;
        let closed = f64::from(u8::from(p.is_closed()));
        Some(vec![
            p.elements().len() as f64,
            p.duration(),
            p.length(),
            closed,
        ])
    });
    values.map_or(0, output)
}

/// Starts a point-point shape: kind 0 ChVisualShapeSegment, 1 ChVisualShapeSpring(radius,
/// resolution, turns), 2 ChVisualShapeRotSpring(radius, resolution). Returns 1, or 0 with the
/// shape unchanged for an unknown kind, a resolution that is not a whole number from 0 to
/// [crate::assets::point_point::MAX_RESOLUTION] or a parameter that is not finite.
#[no_mangle]
pub extern "C" fn asset_point_point_new(
    kind: u32,
    radius: f64,
    resolution: f64,
    turns: f64,
) -> u32 {
    let whole = resolution >= 0. && resolution.fract() == 0. && resolution <= u32::MAX as f64;
    let count = resolution as usize;
    let state = match kind {
        0 => Some(PointPointState::Shape(PointPointShape::segment())),
        1 if whole => PointPointShape::spring(radius, count, turns).map(PointPointState::Shape),
        2 if whole => RotSpringShape::new(radius, count).map(PointPointState::Rot),
        _ => None,
    };
    let Some(state) = state else { return 0 };
    POINT_POINT.with(|p| p.replace(state));
    1
}

/// SetGeometryUpdatesDisabled of a spring. Returns 1, or 0 when the shape is not a spring.
#[no_mangle]
pub extern "C" fn asset_point_point_disable(disable: bool) -> u32 {
    POINT_POINT.with_borrow_mut(|p| match p {
        PointPointState::Shape(s) => s.set_geometry_updates_disabled(disable).is_some() as u32,
        _ => 0,
    })
}

/// Update of a segment or spring from the absolute end points and the frame of the model
/// (position, then rotation w, x, y, z). Returns 1, or 0 with the shape unchanged.
#[no_mangle]
pub extern "C" fn asset_point_point_update(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    fx: f64,
    fy: f64,
    fz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> u32 {
    let frame = Frame::new(Vec3::new(fx, fy, fz), Quat::new(qw, qx, qy, qz));
    let (a, b) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
    POINT_POINT.with_borrow_mut(|p| match p {
        PointPointState::Shape(s) => s.update(a, b, frame).is_some() as u32,
        _ => 0,
    })
}

/// Update of a rotational spring from the RSDA angle in rad. Returns 1, or 0 with the shape
/// unchanged.
#[no_mangle]
pub extern "C" fn asset_rot_spring_update(angle: f64) -> u32 {
    POINT_POINT.with_borrow_mut(|p| match p {
        PointPointState::Rot(s) => s.update(angle).is_some() as u32,
        _ => 0,
    })
}

/// Writes [point 1, point 2, radius, resolution, turns, updates disabled, mutable, segment
/// count, the end points of each segment] and returns the number of values; a rotational
/// spring writes zeros for the points, the turns and the flags. 0 without a shape.
#[no_mangle]
pub extern "C" fn asset_point_point_get() -> usize {
    let values = POINT_POINT.with_borrow(|p| {
        let (head, segments) = match p {
            PointPointState::None => return Vec::new(),
            PointPointState::Shape(s) => {
                let (radius, resolution, turns, disabled) = match s.kind() {
                    PointPointKind::Segment => (0., 0., 0., false),
                    PointPointKind::Spring {
                        radius,
                        resolution,
                        turns,
                        updates_disabled,
                    } => (radius, resolution as f64, turns, updates_disabled),
                };
                let (a, b) = (s.point1_abs(), s.point2_abs());
                let mutable = s.line.properties.is_mutable();
                let head = [a.x, a.y, a.z, b.x, b.y, b.z, radius, resolution, turns];
                let head = [
                    &head[..],
                    &[f64::from(u8::from(disabled)), f64::from(u8::from(mutable))],
                ]
                .concat();
                (head, s.segments())
            }
            PointPointState::Rot(s) => {
                let head = vec![
                    0.,
                    0.,
                    0.,
                    0.,
                    0.,
                    0.,
                    s.radius(),
                    s.resolution() as f64,
                    0.,
                    0.,
                    0.,
                ];
                (head, s.segments())
            }
        };
        let mut values = head;
        values.push(segments.len() as f64);
        for [a, b] in segments {
            values.extend([a.x, a.y, a.z, b.x, b.y, b.z]);
        }
        values
    });
    output(values)
}

/// Sets the mesh from the Wavefront text of the input buffer. Returns 1,
/// or 0 with the mesh unchanged.
#[no_mangle]
pub extern "C" fn asset_shape_mesh_obj() -> u32 {
    let Some(mesh) = input_text().and_then(|t| ConnectedAsset::from_obj(&t, false, false).ok())
    else {
        return 0;
    };
    SHAPES.with_borrow_mut(|s| s.mesh.set_mesh(Arc::new(mesh)));
    1
}

/// SetModifiedVertices from the first `len` values of the value buffer
/// (integers in the i32 range). Returns 1, or 0 with the mesh unchanged.
#[no_mangle]
pub extern "C" fn asset_shape_mesh_modified(len: usize) -> u32 {
    if len > MAX_MODIFIED_VERTICES {
        return 0;
    }
    let indices = DATA.with_borrow(|values| {
        let values = values.get(..len)?;
        values
            .iter()
            .map(|&v| {
                (v.fract() == 0.0 && (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&v))
                    .then_some(v as i32)
            })
            .collect::<Option<Vec<i32>>>()
    });
    let Some(indices) = indices else { return 0 };
    SHAPES
        .with_borrow_mut(|s| s.mesh.set_modified_vertices(&indices))
        .is_some() as u32
}

/// Sets a camera field: 0 position, 1 aim point, 2 up vector (x, y, z);
/// 3 angle in degrees, 4 FOV, 5 HV ratio, 6 orthographic (x ≠ 0) from x.
/// Returns 1, or 0 with the camera unchanged.
#[no_mangle]
pub extern "C" fn asset_camera_set(field: u32, x: f64, y: f64, z: f64) -> u32 {
    let v = Vec3::new(x, y, z);
    SHAPES.with_borrow_mut(|s| {
        let c = &mut s.camera;
        match field {
            0 => c.set_position(v),
            1 => c.set_aim_point(v),
            2 => c.set_up_vector(v),
            3 => c.set_angle(x),
            4 => c.set_fov(x),
            5 => c.set_hv_ratio(x),
            6 => x.is_finite().then(|| c.set_orthographic(x != 0.)),
            _ => None,
        }
        .is_some() as u32
    })
}

/// Writes position, aim point, up vector, angle, FOV, HV ratio and the
/// orthographic flag of the camera; returns 13.
#[no_mangle]
pub extern "C" fn asset_camera_get() -> usize {
    let v = SHAPES.with_borrow(|s| {
        let c = &s.camera;
        let (p, a, u) = (c.position(), c.aim_point(), c.up_vector());
        vec![
            p.x,
            p.y,
            p.z,
            a.x,
            a.y,
            a.z,
            u.x,
            u.y,
            u.z,
            c.angle(),
            c.fov(),
            c.hv_ratio(),
            f64::from(u8::from(c.is_orthographic())),
        ]
    });
    output(v)
}
