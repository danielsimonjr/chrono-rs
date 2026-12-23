//! CRGTerrain (CRGTerrain.h): one OpenCRG road per module instance. The file
//! and its name come through the input buffer; results go to the shared
//! output buffer, text back to the input buffer.
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::terrain::{CrgRoad, CrgTerrain};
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
/// input holds the name (`name_len` bytes, at most 256) then the file.
/// `compiled_quirks` reads the file with the compiled checks and sets the
/// compiled quirks. False (the previous road kept) for a file the reader
/// refuses.
#[no_mangle]
pub extern "C" fn crg_terrain_new(
    name_len: usize,
    simplified: bool,
    mesh_visualization: bool,
    compiled_quirks: bool,
) -> bool {
    let terrain = INPUT.with_borrow(|bytes| {
        if name_len == 0 || name_len > MAX_CRG_NAME || name_len > bytes.len() {
            return None;
        }
        let name = std::str::from_utf8(&bytes[..name_len]).ok()?;
        let road = CrgRoad::parse_with(&bytes[name_len..], compiled_quirks)?;
        Some(CrgTerrain::from_road(
            road,
            name,
            simplified,
            mesh_visualization,
        ))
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
/// simplified, compiled quirks, the closed u range, verbose: 24 values.
#[no_mangle]
pub extern "C" fn crg_terrain_info() -> usize {
    let values = with_crg(|t| {
        let road = t.road();
        let (p, q) = t.start_position();
        let [vis, simple] = t.visualization();
        let (_, close_min, close_max) = road.closed_track();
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
                    close_min,
                    close_max,
                    f64::from(u8::from(t.verbose())),
                ])
                .collect::<Vec<_>>(),
        )
    });
    values.map_or(0, output)
}

/// GetHeight, GetPoint, GetNormal (NaN where it throws) and
/// GetCoefficientFriction at a location, called in that order (each moves
/// the search history): 8 values.
#[no_mangle]
pub extern "C" fn crg_terrain_query(x: f64, y: f64, z: f64) -> usize {
    let loc = Vec3::new(x, y, z);
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return 0;
    }
    let values = with_crg(|t| {
        let h = t.height(loc);
        let p = t.point(loc);
        let n = t
            .normal(loc)
            .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
        Some([
            h,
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

/// One getter at a location, as a single C++ call (each moves the search
/// history as that call does): GetHeight (0, 1 value), GetPoint (1, 3
/// values) or GetNormal (2, 3 values, NaN where it throws).
#[no_mangle]
pub extern "C" fn crg_terrain_get(kind: u32, x: f64, y: f64, z: f64) -> usize {
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return 0;
    }
    let loc = Vec3::new(x, y, z);
    let values = with_crg(|t| match kind {
        0 => Some(vec![t.height(loc)]),
        1 => {
            let p = t.point(loc);
            Some(vec![p.x, p.y, p.z])
        }
        2 => {
            let n = t
                .normal(loc)
                .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
            Some(vec![n.x, n.y, n.z])
        }
        _ => None,
    });
    values.map_or(0, output)
}

/// crgEvaluv2xy, crgEvaluv2z and crgEvaluv2pk at road coordinates (u, v),
/// unclamped: x, y, 1 and z (0 and 0 where crgEvaluv2z refuses), phi,
/// curvature: 6 values.
#[no_mangle]
pub extern "C" fn crg_terrain_uv_to_xyz(u: f64, v: f64) -> usize {
    if !(u.is_finite() && v.is_finite()) {
        return 0;
    }
    with_crg(|t| {
        let road = t.road();
        let [x, y] = road.uv_to_xy(u, v);
        let z = road.uv_to_z(u, v);
        let [phi, curvature] = road.uv_to_pk(u, v);
        Some([
            x,
            y,
            f64::from(u8::from(z.is_some())),
            z.unwrap_or(0.),
            phi,
            curvature,
        ])
    })
    .map_or(0, output)
}

/// Road coordinates (u, v) of a plane location (crgEvalxy2uv), unclamped;
/// moves the search history.
#[no_mangle]
pub extern "C" fn crg_terrain_xy_to_uv(x: f64, y: f64) -> usize {
    if !(x.is_finite() && y.is_finite()) {
        return 0;
    }
    with_crg(|t| Some(t.road().xy_to_uv(x, y))).map_or(0, output)
}

/// EnableVerbose.
#[no_mangle]
pub extern "C" fn crg_terrain_enable_verbose(on: bool) -> bool {
    with_crg(|t| {
        t.enable_verbose(on);
        Some(())
    })
    .is_some()
}

/// GetGround: fixed flag, collision flag (no shape), position xyz, mass and
/// the length of the name, which goes to the input buffer: 7 values.
#[no_mangle]
pub extern "C" fn crg_terrain_ground() -> usize {
    let body = with_crg(|t| t.ground());
    body.map_or(0, |b| {
        let name = text_out(b.name().into_owned());
        let collides = b.radius > 0.
            || b.cuboid.is_some()
            || b.capsule.is_some()
            || b.cylinder.is_some()
            || b.mesh.is_some();
        output([
            f64::from(u8::from(b.fixed)),
            f64::from(u8::from(collides)),
            b.position.x,
            b.position.y,
            b.position.z,
            b.mass(),
            name as f64,
        ])
    })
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

/// Points of the centre line (0), left (1) or right (2) boundary, 3 values
/// each: the points GetRoadCenterLine and the boundary getters fit, NaN
/// heights included.
#[no_mangle]
pub extern "C" fn crg_terrain_curve(kind: u32) -> usize {
    let values = with_crg(|t| {
        Some(
            t.curve_input(kind as usize)?
                .into_iter()
                .flat_map(|p| [p.x, p.y, p.z])
                .collect::<Vec<_>>(),
        )
    });
    values.map_or(0, output)
}

/// GetMesh: the vertices per row, then x, y, z, u, v per vertex, NaN
/// heights included; the faces follow from the rows. 0 past the vertex
/// limit, where a height evaluation fails and for the compiled quirk.
#[no_mangle]
pub extern "C" fn crg_terrain_mesh() -> usize {
    let values = with_crg(|t| {
        let (vertices, uv, rows) = t.mesh_vertices()?;
        let mut values = Vec::new();
        values.try_reserve_exact(1 + 5 * vertices.len()).ok()?;
        values.push(rows as f64);
        for (p, uv) in vertices.iter().zip(&uv) {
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
