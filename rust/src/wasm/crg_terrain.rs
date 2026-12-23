//! CRGTerrain (CRGTerrain.h): one OpenCRG road per module instance. The file
//! and its name come through the input buffer; results go to the shared
//! output buffer, text back to the input buffer.
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::terrain::CrgTerrain;
use std::cell::RefCell;

thread_local! {
    static CRG: RefCell<Option<CrgTerrain>> = const { RefCell::new(None) };
}

/// Longest road name, bytes.
const MAX_CRG_NAME: usize = 256;

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn with_crg<T>(f: impl FnOnce(&mut CrgTerrain) -> Option<T>) -> Option<T> {
    CRG.with_borrow_mut(|t| t.as_mut().and_then(f))
}

fn text_out(text: String) -> usize {
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n
}

/// `Initialize(file)` after `SimplifyMesh` and `UseMeshVisualization`: the
/// input holds the name (`name_len` bytes, at most 256) then the file. False
/// (the previous road kept) for a file the reader refuses.
#[no_mangle]
pub extern "C" fn crg_terrain_new(
    name_len: usize,
    simplified: bool,
    mesh_visualization: bool,
) -> bool {
    let terrain = INPUT.with_borrow(|bytes| {
        if name_len == 0 || name_len > MAX_CRG_NAME || name_len > bytes.len() {
            return None;
        }
        let name = std::str::from_utf8(&bytes[..name_len]).ok()?;
        CrgTerrain::new(&bytes[name_len..], name, simplified, mesh_visualization)
    });
    let ok = terrain.is_some();
    if ok {
        CRG.set(terrain);
    }
    ok
}

#[no_mangle]
pub extern "C" fn crg_terrain_compiled_quirks(on: bool) -> bool {
    with_crg(|t| {
        t.set_compiled_quirks(on);
        Some(())
    })
    .is_some()
}

/// u range, v range, increments, length, width, closed, start heading, start
/// position, start rotation (w x y z), friction, mesh visualization,
/// simplified, compiled quirks: 21 values.
#[no_mangle]
pub extern "C" fn crg_terrain_info() -> usize {
    let values = with_crg(|t| {
        let road = t.road();
        let (p, q) = t.start_position();
        let [vis, simple] = t.visualization();
        Some(
            [road.u_range(), road.v_range(), road.increments()]
                .concat()
                .into_iter()
                .chain([
                    t.length(),
                    t.width(),
                    f64::from(u8::from(t.is_closed())),
                    t.start_heading(),
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                ])
                .chain([
                    f64::from(t.friction()),
                    f64::from(u8::from(vis)),
                    f64::from(u8::from(simple)),
                    f64::from(u8::from(t.compiled_quirks())),
                ])
                .collect::<Vec<_>>(),
        )
    });
    values.map_or(0, output)
}

/// GetHeight, GetPoint, GetNormal (NaN where it points down) and
/// GetCoefficientFriction at a location: 8 values.
#[no_mangle]
pub extern "C" fn crg_terrain_query(x: f64, y: f64, z: f64) -> usize {
    let loc = Vec3::new(x, y, z);
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return 0;
    }
    let values = with_crg(|t| {
        let p = t.point(loc);
        let n = t
            .normal(loc)
            .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
        Some([
            t.height(loc),
            p.x,
            p.y,
            p.z,
            n.x,
            n.y,
            n.z,
            f64::from(t.coefficient_friction(loc)),
        ])
    });
    values.map_or(0, output)
}

/// The road point (x, y, z) of road coordinates (u, v), unclamped.
#[no_mangle]
pub extern "C" fn crg_terrain_uv_to_xyz(u: f64, v: f64) -> usize {
    if !(u.is_finite() && v.is_finite()) {
        return 0;
    }
    with_crg(|t| {
        let [x, y] = t.road().uv_to_xy(u, v);
        Some([x, y, t.road().uv_to_z(u, v)])
    })
    .map_or(0, output)
}

/// Road coordinates (u, v) of a plane location, unclamped.
#[no_mangle]
pub extern "C" fn crg_terrain_xy_to_uv(x: f64, y: f64) -> usize {
    if !(x.is_finite() && y.is_finite()) {
        return 0;
    }
    with_crg(|t| Some(t.road().xy_to_uv(x, y))).map_or(0, output)
}

/// `SetContactFrictionCoefficient`, rounded to `float`.
#[no_mangle]
pub extern "C" fn crg_terrain_set_friction(friction: f64) -> bool {
    with_crg(|t| t.set_friction(friction as f32).then_some(())).is_some()
}

/// `SetRoadsidePostDistance` (clamped to [0, 100] m).
#[no_mangle]
pub extern "C" fn crg_terrain_set_post_distance(distance: f64) -> bool {
    with_crg(|t| t.set_post_distance(distance).then_some(())).is_some()
}

/// Roadside posts: left then right centre, 6 values per post.
#[no_mangle]
pub extern "C" fn crg_terrain_posts() -> usize {
    let values = with_crg(|t| {
        Some(
            t.posts()
                .into_iter()
                .flat_map(|[l, r]| [l.x, l.y, l.z, r.x, r.y, r.z])
                .collect::<Vec<_>>(),
        )
    });
    values.map_or(0, output)
}

/// Points of the centre line (0), left (1) or right (2) boundary, 3 values each.
#[no_mangle]
pub extern "C" fn crg_terrain_curve(kind: u32) -> usize {
    let values = with_crg(|t| {
        let curve = match kind {
            0 => t.center_line(),
            1 => t.boundary_left(),
            2 => t.boundary_right(),
            _ => None,
        }?;
        Some(
            curve
                .points()
                .flat_map(|p| [p.x, p.y, p.z])
                .collect::<Vec<_>>(),
        )
    });
    values.map_or(0, output)
}

/// GetMesh: the vertices per row, then x, y, z, u, v per vertex; the faces
/// follow from the rows. 0 past the vertex limit.
#[no_mangle]
pub extern "C" fn crg_terrain_mesh() -> usize {
    let values = with_crg(|t| {
        let mesh = t.mesh()?;
        let rows = mesh.mesh.faces().first().map_or(0, |f| f[1]);
        let mut values = Vec::new();
        values
            .try_reserve_exact(1 + 5 * mesh.mesh.vertices().len())
            .ok()?;
        values.push(rows as f64);
        for (p, uv) in mesh.mesh.vertices().iter().zip(&mesh.uv) {
            values.extend([p.x, p.y, p.z, uv[0], uv[1]]);
        }
        Some(values)
    });
    values.map_or(0, output)
}

/// ExportMeshPovray (0), ExportMeshWavefront (1) and the left (2) and right
/// (3) curve files of ExportCurvesPovray: the file name, a newline and the
/// text go to the input buffer; returns their length, 0 when there is none.
#[no_mangle]
pub extern "C" fn crg_terrain_export(kind: u32) -> usize {
    let file = with_crg(|t| match kind {
        0 => t.export_mesh_povray(),
        1 => t.export_mesh_wavefront(),
        2 | 3 => t.export_curves_povray()?.into_iter().nth(kind as usize - 2),
        _ => None,
    });
    file.map_or(0, |(name, text)| text_out(format!("{name}\n{text}")))
}

/// SetRoadDiffuseTextureFile (0), SetRoadNormalTextureFile (1) or
/// SetRoadRoughnessTextureFile (2) with the name in the input buffer.
#[no_mangle]
pub extern "C" fn crg_terrain_set_texture(kind: u32) -> bool {
    let name = INPUT.with_borrow(|bytes| {
        std::str::from_utf8(bytes)
            .ok()
            .filter(|s| s.len() <= MAX_CRG_NAME)
            .map(str::to_string)
    });
    name.and_then(|name| with_crg(|t| t.set_texture(kind as usize, &name).then_some(())))
        .is_some()
}

/// The texture file of a kind to the input buffer; its length, 0 when unset.
#[no_mangle]
pub extern "C" fn crg_terrain_texture(kind: u32) -> usize {
    with_crg(|t| t.textures().get(kind as usize)?.clone()).map_or(0, text_out)
}
