// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.
//! ChUtilsJSON: readers of the JSON values that the Chrono vehicle files use. Each takes a parsed
//! [Value] and returns None for a value that the C++ function only asserts against (a missing member,
//! a wrong type or length), for a number out of the range of its type, and for an unknown name.
//! Units are those of the file: m, N, kg, s and rad.
use crate::{
    assets::point_point::PointPointShape,
    data_path::DataPaths,
    functions::{Interpolator, MAX_TABLE_POINTS},
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::{
        description::{BushingData, JointType},
        utils::{
            quat_from_axis_x, BodyGeometry, BoxShape, ContactMaterial, CylinderShape, HullShape,
            MeshShape, SphereShape,
        },
    },
    torque_functors::TorqueFunctor,
    tsda::ForceLaw,
};

/// Longest document of [read_file_json], in bytes.
pub const MAX_BYTES: usize = 1 << 20;

/// `ReadFileJSON` on the text of the file. Comments are allowed. None for an invalid document and, as
/// in C++, for the document `null`.
pub fn read_file_json(text: &str) -> Option<Value> {
    if text.len() > MAX_BYTES {
        return None;
    }
    Value::parse_with_comments(text).filter(|v| *v != Value::Null)
}

fn number(a: &Value) -> Option<f64> {
    a.as_f64().filter(|v| v.is_finite())
}

/// `GetFloat`, which would make an infinity of a double above the range.
fn single(a: &Value) -> Option<f32> {
    Some(number(a)? as f32).filter(|v| v.is_finite())
}

fn numbers<const N: usize>(a: &Value) -> Option<[f64; N]> {
    let items: Option<Vec<f64>> = a.as_array()?.iter().map(number).collect();
    items?.try_into().ok()
}

/// `ReadVectorJSON`: `[x, y, z]`.
pub fn read_vector(a: &Value) -> Option<Vec3> {
    let [x, y, z] = numbers(a)?;
    Some(Vec3::new(x, y, z))
}

/// `ReadVector2JSON`: `[x, y]`.
pub fn read_vector2(a: &Value) -> Option<[f64; 2]> {
    numbers(a)
}

/// `ReadQuaternionJSON`: `[e0, e1, e2, e3]`, not normalized.
pub fn read_quaternion(a: &Value) -> Option<Quat> {
    let [w, x, y, z] = numbers(a)?;
    Some(Quat::new(w, x, y, z))
}

/// `ReadCoordinateSystemJSON`: the members `Position` and `Rotation`.
pub fn read_coordinate_system(a: &Value) -> Option<Frame> {
    Some(Frame {
        position: read_vector(a.get("Position")?)?,
        rotation: read_quaternion(a.get("Rotation")?)?,
    })
}

/// `ReadFrameJSON`: the members `Position` and `Orientation`.
pub fn read_frame(a: &Value) -> Option<Frame> {
    Some(Frame {
        position: read_vector(a.get("Position")?)?,
        rotation: read_quaternion(a.get("Orientation")?)?,
    })
}

/// `ReadColorJSON`: `[r, g, b]` in single precision.
pub fn read_color(a: &Value) -> Option<[f32; 3]> {
    let items: Option<Vec<f32>> = a.as_array()?.iter().map(single).collect();
    items?.try_into().ok()
}

/// `ReadMaterialInfoJSON`. The blocks `Properties` and `Coefficients` are optional.
pub fn read_material_info(mat: &Value) -> Option<ContactMaterial> {
    let mut m = ContactMaterial {
        mu: single(mat.get("Coefficient of Friction")?)?,
        cr: single(mat.get("Coefficient of Restitution")?)?,
        ..ContactMaterial::default()
    };
    if let Some(p) = mat.get("Properties") {
        m.young = single(p.get("Young Modulus")?)?;
        m.poisson = single(p.get("Poisson Ratio")?)?;
    }
    if let Some(c) = mat.get("Coefficients") {
        m.kn = single(c.get("Normal Stiffness")?)?;
        m.gn = single(c.get("Normal Damping")?)?;
        m.kt = single(c.get("Tangential Stiffness")?)?;
        m.gt = single(c.get("Tangential Damping")?)?;
    }
    Some(m)
}

/// `ReadBushingDataJSON`. Without the block `DOF` the free directions have no stiffness and damping.
pub fn read_bushing_data(bd: &Value) -> Option<BushingData> {
    let four = |a: &Value| -> Option<[f64; 4]> {
        Some([
            number(a.get("Stiffness Linear")?)?,
            number(a.get("Damping Linear")?)?,
            number(a.get("Stiffness Rotational")?)?,
            number(a.get("Damping Rotational")?)?,
        ])
    };
    let [k_lin, d_lin, k_rot, d_rot] = four(bd)?;
    let free = bd.get("DOF").map_or(Some([0.; 4]), four)?;
    Some(BushingData {
        k_lin,
        d_lin,
        k_rot,
        d_rot,
        k_lin_dof: free[0],
        d_lin_dof: free[1],
        k_rot_dof: free[2],
        d_rot_dof: free[3],
    })
}

/// `ReadJointTypeJSON`. None for an unknown name, which `compiled_quirks` reads as a lock joint, as
/// ChUtilsJSON.cpp:150 does.
pub fn read_joint_type(a: &Value, compiled_quirks: bool) -> Option<JointType> {
    Some(match a.as_str()? {
        "Lock" => JointType::Lock,
        "Point Line" => JointType::PointLine,
        "Point Plane" => JointType::PointPlane,
        "Revolute" => JointType::Revolute,
        "Spherical" => JointType::Spherical,
        "Prismatic" => JointType::Prismatic,
        "Cylindrical" => JointType::Cylindrical,
        "Universal" => JointType::Universal,
        _ if compiled_quirks => JointType::Lock,
        _ => return None,
    })
}

fn sphere(a: &Value, material: i32) -> Option<SphereShape> {
    Some(SphereShape {
        pos: read_vector(a.get("Location")?)?,
        radius: number(a.get("Radius")?)?,
        material,
        color: None,
    })
}

fn cuboid(a: &Value, material: i32) -> Option<BoxShape> {
    Some(BoxShape {
        pos: read_vector(a.get("Location")?)?,
        rot: read_quaternion(a.get("Orientation")?)?,
        dims: read_vector(a.get("Dimensions")?)?,
        material,
        color: None,
    })
}

fn cylinder(a: &Value, material: i32) -> Option<CylinderShape> {
    let axis = quat_from_axis_x(read_vector(a.get("Axis")?)?).ok()?;
    Some(CylinderShape {
        pos: read_vector(a.get("Location")?)?,
        rot: axis * Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2),
        radius: number(a.get("Radius")?)?,
        length: number(a.get("Length")?)?,
        material,
        color: None,
    })
}

/// `ReadBodyGeometryJSON`: the blocks `Contact` and `Visualization`, both optional. File names become
/// those of `GetChronoDataFile` in `paths`; the caller opens the files. As in C++ a shape of an unknown
/// type is left out. A material index outside the list is refused.
pub fn read_body_geometry(d: &Value, paths: &DataPaths) -> Option<BodyGeometry> {
    let file = |a: &Value| paths.data_file(a.as_str()?);
    let mut g = BodyGeometry::default();
    if let Some(contact) = d.get("Contact") {
        let materials = contact.get("Materials")?.as_array()?;
        g.materials = materials
            .iter()
            .map(read_material_info)
            .collect::<Option<_>>()?;
        for shape in contact.get("Shapes")?.as_array()? {
            let kind = shape.get("Type")?.as_str()?;
            let material = match shape.get("Material Index")? {
                Value::Int(i) if *i >= 0 && (*i as u64) < materials.len() as u64 => *i as i32,
                _ => return None,
            };
            match kind {
                "SPHERE" => g.coll_spheres.push(sphere(shape, material)?),
                "BOX" => g.coll_boxes.push(cuboid(shape, material)?),
                "CYLINDER" => g.coll_cylinders.push(cylinder(shape, material)?),
                "HULL" => g.coll_hulls.push(HullShape {
                    filename: file(shape.get("Filename")?)?,
                    material,
                }),
                "MESH" => g.coll_meshes.push(MeshShape {
                    pos: read_vector(shape.get("Location")?)?,
                    rot: Quat::IDENTITY,
                    filename: file(shape.get("Filename")?)?,
                    scale: 1.,
                    contact_radius: number(shape.get("Contact Radius")?)?,
                    material,
                    color: None,
                }),
                _ => {}
            }
        }
    }
    if let Some(vis) = d.get("Visualization") {
        if let Some(mesh) = vis.get("Mesh") {
            g.vis_model_file = Some(file(mesh)?);
        }
        if let Some(shapes) = vis.get("Primitives") {
            for shape in shapes.as_array()? {
                match shape.get("Type")?.as_str()? {
                    "SPHERE" => g.vis_spheres.push(sphere(shape, -1)?),
                    "BOX" => g.vis_boxes.push(cuboid(shape, -1)?),
                    "CYLINDER" => g.vis_cylinders.push(cylinder(shape, -1)?),
                    _ => {}
                }
            }
        }
    }
    Some(g)
}

/// `ReadTSDAGeometryJSON`: the segment or spring that shows a spring-damper. `Some(None)` without a
/// `Visualization` object and for another type. As in C++ a radius, resolution or number of turns
/// that is not a number (an integer for the resolution) keeps its default.
pub fn read_tsda_geometry(d: &Value) -> Option<Option<PointPointShape>> {
    let Some(vis @ Value::Object(_)) = d.get("Visualization") else {
        return Some(None);
    };
    Some(match vis.get("Type")?.as_str()? {
        "SEGMENT" => Some(PointPointShape::segment()),
        "SPRING" => {
            let or = |key, default| vis.get(key).and_then(number).unwrap_or(default);
            let resolution = match vis.get("Resolution") {
                Some(Value::Int(n)) => usize::try_from(*n).ok()?,
                _ => 65,
            };
            let spring = PointPointShape::spring(or("Radius", 0.05), resolution, or("Turns", 5.))?;
            Some(spring)
        }
        _ => None,
    })
}

/// `ReadTSDAFunctorJSON`: the force law, with the free length in [ForceLaw::rest_length], in m. None for
/// an element that C++ does not support, and for one with members of two different laws, of which C++
/// silently drops one.
pub fn read_tsda_functor(tsda: &Value) -> Option<ForceLaw> {
    ForceLaw::from_json(&tsda.to_text())
}

fn curve(a: &Value) -> Option<Vec<(f64, f64)>> {
    let rows = a.as_array().filter(|rows| rows.len() <= MAX_TABLE_POINTS)?;
    rows.iter()
        .map(|row| read_vector2(row).map(|[x, y]| (x, y)))
        .collect()
}

/// `ReadRSDAFunctorJSON`: the torque law and the free angle, in rad. None for an element that C++ does
/// not support, and, as for a TSDA, for one with members of two different laws: a coefficient next to
/// a curve, or a preload or free angle without a spring.
pub fn read_rsda_functor(rsda: &Value) -> Option<(TorqueFunctor, f64)> {
    let get = |key| rsda.get(key);
    let spring = (get("Spring Coefficient"), get("Spring Curve Data"));
    let damper = (get("Damping Coefficient"), get("Damping Curve Data"));
    let is_spring = spring.0.is_some() || spring.1.is_some();
    let extra = get("Preload").is_some() || get("Free Angle").is_some();
    if !is_spring && extra {
        return None;
    }
    let preload = get("Preload").map_or(Some(0.), number)?;
    let angle = if is_spring {
        number(get("Free Angle")?)?
    } else {
        0.
    };
    let functor = match (spring, damper) {
        ((Some(k), None), (None, None)) => TorqueFunctor::linear_spring(number(k)?, preload),
        ((None, Some(k)), (None, None)) => TorqueFunctor::nonlinear_spring(&curve(k)?, preload),
        ((None, None), (Some(c), None)) => TorqueFunctor::linear_damper(number(c)?),
        ((None, None), (None, Some(c))) => TorqueFunctor::nonlinear_damper(&curve(c)?),
        ((Some(k), None), (Some(c), None)) => {
            TorqueFunctor::linear_spring_damper(number(k)?, number(c)?, preload)
        }
        ((None, Some(k)), (None, Some(c))) => {
            TorqueFunctor::nonlinear_spring_damper(&curve(k)?, &curve(c)?, preload)
        }
        _ => None,
    };
    Some((functor?, angle))
}

/// ChMapData: a table of points `[x, y]` in the order of the file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MapData {
    points: Vec<(f64, f64)>,
    // m_n: the count of the last table, which `set` copies.
    count: usize,
}

impl MapData {
    /// The empty table.
    pub fn new() -> Self {
        Self::default()
    }

    /// `Read`: replaces the table. With `compiled_quirks` a second table goes behind the first while
    /// the count becomes its own, so that [Self::set] copies the start of the first (ChUtilsJSON.cpp:573).
    /// None for an invalid table or more than [MAX_TABLE_POINTS] points; the map is then unchanged.
    pub fn read(&mut self, a: &Value, compiled_quirks: bool) -> Option<()> {
        let table = curve(a)?;
        let kept = if compiled_quirks {
            self.points.len()
        } else {
            0
        };
        if kept + table.len() > MAX_TABLE_POINTS {
            return None;
        }
        self.points.truncate(kept);
        self.count = table.len();
        self.points.extend(table);
        Some(())
    }

    fn scaled(&self, x_factor: f64, y_factor: f64) -> Option<Vec<(f64, f64)>> {
        let scale = |&(x, y): &(f64, f64)| {
            let p = (x_factor * x, y_factor * y);
            (p.0.is_finite() && p.1.is_finite()).then_some(p)
        };
        self.points[..self.count].iter().map(scale).collect()
    }

    /// `Set`: adds the scaled points to a function. None, with the function unchanged, for a point that
    /// overflows or is in the function already, for which C++ throws after adding those before it.
    pub fn set(&self, map: &mut Interpolator, x_factor: f64, y_factor: f64) -> Option<()> {
        let mut next = map.clone();
        for (x, y) in self.scaled(x_factor, y_factor)? {
            next.add_point(x, y, false)?;
        }
        *map = next;
        Some(())
    }

    /// `Set`: adds the scaled points at the end of a list of pairs. None, with the list unchanged, for a
    /// point that overflows.
    pub fn set_pairs(&self, pairs: &mut Vec<(f64, f64)>, x: f64, y: f64) -> Option<()> {
        pairs.extend(self.scaled(x, y)?);
        Some(())
    }
}
