//! Archive formats, CSV, gnuplot and PovRay text. Every function reads its input from
//! the shared input buffer and replaces it with the result. A result of 0 means the
//! input was rejected, and the input buffer is left as it was.
use super::{
    geometry::{DATA, INPUT},
    output::{value_bound, MAX_WRITE_BYTES, MAX_WRITE_VALUES},
};
use crate::chrono_archive::MathArchive;
use crate::chrono_io::{csv, utils};
use crate::chrono_postprocess::gnuplot;
use crate::chrono_serialization::{
    binary::{self, LongWidth, MathKind},
    xml::{self, XmlOptions},
};
use crate::exchange_povray::povray_from_program;
use crate::{
    color::Color,
    curve::BezierCurve,
    json::Value,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

fn with_text(f: impl FnOnce(&str) -> Option<Vec<u8>>) -> usize {
    let Some(out) = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().and_then(f)) else {
        return 0;
    };
    let len = out.len();
    if len == 0 {
        return 0;
    }
    INPUT.with(|slot| slot.replace(out));
    len
}

fn long_width(bytes: u32) -> Option<LongWidth> {
    match bytes {
        4 => Some(LongWidth::Llp64),
        8 => Some(LongWidth::Lp64),
        _ => None,
    }
}

/// Input: a line of tab-separated string keys, a line of empty-object keys, then ChArchiveXML
/// text. Output: the JSON archive document.
#[no_mangle]
pub extern "C" fn exchange_xml_to_json() -> usize {
    with_text(|text| {
        let (strings, rest) = text.split_once('\n')?;
        let (objects, xml_text) = rest.split_once('\n')?;
        let list = |line: &'_ str| -> Vec<String> {
            line.split('\t')
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .collect()
        };
        let (strings, objects) = (list(strings), list(objects));
        let strings: Vec<&str> = strings.iter().map(String::as_str).collect();
        let objects: Vec<&str> = objects.iter().map(String::as_str).collect();
        let options = XmlOptions {
            string_keys: &strings,
            empty_object_keys: &objects,
        };
        xml::xml_to_json(xml_text, &options).map(String::into_bytes)
    })
}

/// Input: a JSON archive document. Output: ChArchiveXML text.
#[no_mangle]
pub extern "C" fn exchange_json_to_xml() -> usize {
    with_text(|text| xml::json_to_xml(text).map(String::into_bytes))
}

/// Input: a JSON math archive. Output: its ChArchiveBinary stream. `long_bytes` is 4 or 8.
#[no_mangle]
pub extern "C" fn exchange_math_binary_write(long_bytes: u32) -> usize {
    let Some(long) = long_width(long_bytes) else {
        return 0;
    };
    with_text(|text| binary::encode_math(&MathArchive::parse(text)?, long))
}

/// Input: the name, a NUL byte, then the stream. `kind` is 0 vector, 1 quaternion, 2 frame,
/// 3 moving frame, 4 vector2 or 5 coordsys. Output: the JSON math archive.
#[no_mangle]
pub extern "C" fn exchange_math_binary_read(kind: u32, long_bytes: u32) -> usize {
    let (Some(long), Some(kind)) = (
        long_width(long_bytes),
        [
            MathKind::Vector,
            MathKind::Quaternion,
            MathKind::Frame,
            MathKind::MovingFrame,
            MathKind::Vector2,
            MathKind::Coordsys,
        ]
        .get(kind as usize)
        .copied(),
    ) else {
        return 0;
    };
    let out = INPUT.with_borrow(|bytes| {
        let split = bytes.iter().position(|&b| b == 0)?;
        let name = std::str::from_utf8(&bytes[..split]).ok()?;
        binary::decode_math(name, kind, &bytes[split + 1..], long)?.to_json()
    });
    let Some(json) = out else { return 0 };
    let len = json.len();
    INPUT.with(|slot| slot.replace(json.into_bytes()));
    len
}

/// Input: a gnuplot line program. Output: the script.
#[no_mangle]
pub extern "C" fn exchange_gnuplot() -> usize {
    with_text(|text| gnuplot::script_from_program(text).map(String::into_bytes))
}

/// Input: a gnuplot line program. Output: the file name, the command, the Windows command
/// and the script that the destructor of ChGnuPlot writes and runs.
#[no_mangle]
pub extern "C" fn exchange_gnuplot_run() -> usize {
    with_text(|text| gnuplot::run_from_program(text).map(String::into_bytes))
}

/// Input: a file naming program of ChPovRay or ChBlender (see
/// `chrono_postprocess::names_from_program`). Output: one `kind,path` line per file.
#[no_mangle]
pub extern "C" fn exchange_postprocess_names() -> usize {
    with_text(|text| crate::chrono_postprocess::names_from_program(text).map(String::into_bytes))
}

/// Input: a ChPovRay program (see `exchange_povray::povray_from_program`). Output: the
/// script, ini, asset and frame files, each after a line `// file: <name>`.
#[no_mangle]
pub extern "C" fn exchange_povray() -> usize {
    with_text(|text| povray_from_program(text).map(String::into_bytes))
}

/// Input: a CSV line program. Output: the file text.
#[no_mangle]
pub extern "C" fn exchange_csv() -> usize {
    with_text(|text| csv::file_from_program(text).map(String::into_bytes))
}

/// Input: the curve name, a line break, then the Bezier curve text. Output: the PovRay
/// include file text.
#[no_mangle]
pub extern "C" fn exchange_curve_povray(radius: f64, r: f64, g: f64, b: f64) -> usize {
    with_text(|text| {
        let (name, curve) = text.split_once('\n')?;
        let color = Color::new(r as f32, g as f32, b as f32);
        let curve = BezierCurve::parse(curve, false)?;
        utils::write_curve_povray(&curve, name, radius, color).map(String::into_bytes)
    })
}

/// Input: the mesh name, a line break, then Wavefront OBJ text. The offset and rotation (WXYZ)
/// are in `values`: x, y, z, w, i, j, k, then the color. Output: the PovRay include file text.
#[no_mangle]
pub extern "C" fn exchange_mesh_povray(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    r: f64,
    g: f64,
    b: f64,
) -> usize {
    with_text(|text| {
        let (name, obj) = text.split_once('\n')?;
        let mesh = TriangleMesh::from_obj(obj).ok()?;
        let povray = utils::PovMesh {
            vertices: mesh.vertices(),
            normals: &[],
            faces: mesh.faces(),
        };
        let rotation = Quat::new(qw, qx, qy, qz);
        let color = Color::new(r as f32, g as f32, b as f32);
        utils::write_mesh_povray(&povray, name, color, Vec3::new(x, y, z), rotation, false)
            .map(String::into_bytes)
    })
}

/// Most numbers of the body records, or of the text of a body checkpoint, of one call.
const MAX_NUMBERS: usize = 1 << 20;
/// Most bytes of the text of a body checkpoint: more than the writer makes of [MAX_NUMBERS].
const MAX_CHECKPOINT: usize = 32 << 20;

fn contact_method(method: u32) -> Option<utils::ContactMethod> {
    match method {
        0 => Some(utils::ContactMethod::Nsc),
        1 => Some(utils::ContactMethod::Smc),
        _ => None,
    }
}

/// `WriteBodyShapesCheckpoint`: the number buffer holds the records of
/// [utils::records_to_numbers], at most 2^20 numbers. `method` is 0 NSC or 1 SMC and `precision`
/// the significant digits, at most 17. The text replaces the input buffer. Returns its length, or
/// 0 when it refuses.
#[no_mangle]
pub extern "C" fn exchange_body_shapes_write(method: u32, precision: u32) -> usize {
    let text = DATA.with_borrow(|v| {
        if v.len() > MAX_NUMBERS || precision > 17 {
            return None;
        }
        let method = contact_method(method)?;
        let bodies = utils::records_from_numbers(method, v)?;
        utils::write_body_shapes_checkpoint(method, &bodies, precision as usize)
    });
    let Some(text) = text else { return 0 };
    let len = text.len();
    INPUT.set(text.into_bytes());
    len
}

/// `ReadBodyShapesCheckpoint` of the text in the input buffer, at most 32 MiB and 2^20 numbers.
/// The records of [utils::records_to_numbers] replace the number buffer. Returns their count, or -1 when it
/// refuses.
#[no_mangle]
pub extern "C" fn exchange_body_shapes_read(method: u32) -> i32 {
    let numbers = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        if text.len() > MAX_CHECKPOINT || text.split_ascii_whitespace().nth(MAX_NUMBERS).is_some() {
            return None;
        }
        let method = contact_method(method)?;
        let bodies = utils::read_body_shapes_checkpoint(text, method)?;
        Some(utils::records_to_numbers(&bodies))
    });
    let Some(numbers) = numbers else { return -1 };
    let count = numbers.len() as i32;
    DATA.set(numbers);
    count
}

fn row<const N: usize>(v: &Value, key: &str) -> Option<[f64; N]> {
    let cells = v.get(key)?.as_array()?;
    let cells: Option<Vec<f64>> = cells.iter().map(Value::as_f64).collect();
    cells?.try_into().ok()
}

fn point(v: &Value, key: &str) -> Option<Vec3> {
    row(v, key).map(|[x, y, z]| Vec3::new(x, y, z))
}

fn turn(v: &Value, key: &str) -> Option<Quat> {
    let [w, x, y, z] = row(v, key)?;
    let q = Quat::new(w, x, y, z);
    q.norm().is_normal().then_some(q)
}

fn pose(v: &Value) -> Option<Frame> {
    Some(Frame::new(point(v, "position")?, turn(v, "rotation")?))
}

fn asset_shape(v: &Value) -> Option<utils::AssetShape> {
    use utils::{AssetGeometry, CollisionShape};
    let name = || Some(v.get("name")?.as_str()?.to_owned());
    let values = |v: &Value| row::<2>(v, "values");
    let geometry = match v.get("type")?.as_str()? {
        "mesh" => AssetGeometry::TriangleMesh(name()?),
        "bezier" => AssetGeometry::Bezier(name()?),
        kind => AssetGeometry::Solid(match kind {
            "sphere" => {
                let [radius] = row(v, "values")?;
                CollisionShape::Sphere { radius }
            }
            "ellipsoid" => CollisionShape::Ellipsoid {
                axes: point(v, "values")?,
            },
            "box" => CollisionShape::Box {
                half_lengths: point(v, "values")?,
            },
            "capsule" => {
                let [radius, height] = values(v)?;
                CollisionShape::Capsule { radius, height }
            }
            "cylinder" => {
                let [radius, height] = values(v)?;
                CollisionShape::Cylinder { radius, height }
            }
            "cone" => {
                let [radius, height] = values(v)?;
                CollisionShape::Cone { radius, height }
            }
            "roundedBox" => {
                let [x, y, z, sweep_radius] = row(v, "values")?;
                CollisionShape::RoundedBox {
                    half_lengths: Vec3::new(x, y, z),
                    sweep_radius,
                }
            }
            "roundedCylinder" => {
                let [radius, height, sweep_radius] = row(v, "values")?;
                CollisionShape::RoundedCylinder {
                    radius,
                    height,
                    sweep_radius,
                }
            }
            _ => return None,
        }),
    };
    let color = match v.get("color") {
        None => None,
        Some(_) => Some(row::<3>(v, "color").map(|c| {
            let [r, g, b] = c.map(|x| x as f32);
            Color::new(r, g, b)
        })?),
    };
    Some(utils::AssetShape {
        frame: pose(v)?,
        color,
        geometry,
    })
}

fn asset_link(v: &Value) -> Option<utils::AssetLink> {
    use utils::{AssetLink, SpringVisual};
    let points = || Some((point(v, "point1")?, point(v, "point2")?));
    Some(match v.get("type")?.as_str()? {
        "revolute" => AssetLink::Revolute(pose(v)?),
        "spherical" => AssetLink::Spherical(pose(v)?),
        "prismatic" => AssetLink::Prismatic(pose(v)?),
        "cylindrical" => AssetLink::Cylindrical(pose(v)?),
        "universal" => AssetLink::Universal(pose(v)?, turn(v, "rotation2")?.normalized()),
        "distance" => {
            let (a, b) = points()?;
            AssetLink::Distance(a, b)
        }
        "revoluteSpherical" => {
            let (a, b) = points()?;
            AssetLink::RevoluteSpherical(a, b)
        }
        "tsda" => {
            let (a, b) = points()?;
            let visuals = v.get("visuals").map_or(Some(&[][..]), Value::as_array)?;
            let visuals = visuals.iter().map(|v| match v.as_str()? {
                "segment" => Some(SpringVisual::Segment),
                "coil" => Some(SpringVisual::Coil),
                _ => None,
            });
            AssetLink::Tsda(a, b, visuals.collect::<Option<_>>()?)
        }
        _ => return None,
    })
}

/// `WriteVisualizationAssets`. Input: the delimiter, a line break and a JSON document
/// `{ bodies: [{ id, active, position, rotation, shapes }], links }` in the layout of
/// `writeVisualizationAssets` of rust/web/chrono.mjs, at most 8 MiB and 2^19 values.
#[no_mangle]
pub extern "C" fn exchange_visualization_assets(body_info: bool) -> usize {
    with_text(|text| {
        if text.len() > MAX_WRITE_BYTES || value_bound(text.as_bytes()) > MAX_WRITE_VALUES {
            return None;
        }
        let (delimiter, json) = text.split_once('\n')?;
        let doc = Value::parse(json)?;
        let bodies = doc.get("bodies")?.as_array()?.iter().map(|b| {
            let shapes = b.get("shapes")?.as_array()?.iter().map(asset_shape);
            Some(utils::AssetBody {
                id: i32::try_from(b.get("id")?.as_i64()?).ok()?,
                active: b.get("active")?.as_bool()?,
                frame: pose(b)?,
                shapes: shapes.collect::<Option<_>>()?,
            })
        });
        let bodies: Vec<_> = bodies.collect::<Option<_>>()?;
        let links = doc.get("links")?.as_array()?.iter().map(asset_link);
        let links: Vec<_> = links.collect::<Option<_>>()?;
        drop(doc);
        utils::write_visualization_assets(&bodies, &links, |_| true, body_info, delimiter)
            .map(String::into_bytes)
    })
}
