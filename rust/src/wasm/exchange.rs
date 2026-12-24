//! Archive formats, CSV, gnuplot and PovRay text. Every function reads its input from
//! the shared input buffer and replaces it with the result. A result of 0 means the
//! input was rejected, and the input buffer is left as it was.
use super::geometry::INPUT;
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
    math::{Quat, Vec3},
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
