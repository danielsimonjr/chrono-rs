//! An instance owns its text input and output arrays. The JS wrapper copies
//! each array before any further Wasm operation can grow linear memory.
use crate::{
    curve::BezierCurve,
    geometry::{ManifoldPoint, ScalarContact, TrianglePair},
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static INPUT:RefCell<Vec<u8>>=const {RefCell::new(Vec::new())};
    pub(super) static DATA:RefCell<Vec<f64>>=const {RefCell::new(Vec::new())};
    static PATH:RefCell<Option<BezierCurve>>=const {RefCell::new(None)};
}

pub(super) fn index(value: f64) -> Option<usize> {
    let i = value as u32;
    (f64::from(i) == value).then_some(i as usize)
}

// Rigid collision and SCM each have their own geometry size limit.
pub(super) struct Geometry {
    pub(super) vertices: Vec<Vec3>,
    pub(super) triangles: Vec<[usize; 3]>,
}

pub(super) fn read_geometry(
    data: &mut &[f64],
    nv: usize,
    nt: usize,
    limit: usize,
) -> Option<Geometry> {
    if !(3..=limit).contains(&nv) || !(1..=limit).contains(&nt) {
        return None;
    }
    let (xyz, rest) = data.split_at_checked(nv.checked_mul(3)?)?;
    let (indices, rest) = rest.split_at_checked(nt.checked_mul(3)?)?;
    let mut vertices = Vec::new();
    vertices.try_reserve_exact(nv).ok()?;
    for &[x, y, z] in xyz.as_chunks::<3>().0 {
        vertices.push(Vec3::new(x, y, z));
    }
    let mut triangles = Vec::new();
    triangles.try_reserve_exact(nt).ok()?;
    for &[a, b, c] in indices.as_chunks::<3>().0 {
        triangles.push([index(a)?, index(b)?, index(c)?]);
    }
    *data = rest;
    Some(Geometry {
        vertices,
        triangles,
    })
}

pub(super) fn read_surface(
    data: &mut &[f64],
    nv: usize,
    nt: usize,
    limit: usize,
) -> Option<TriangleMesh> {
    let geometry = read_geometry(data, nv, nt, limit)?;
    TriangleMesh::new(geometry.vertices, geometry.triangles).ok()
}

#[no_mangle]
pub extern "C" fn input_buffer(len: usize) -> *mut u8 {
    INPUT.with_borrow_mut(|bytes| {
        bytes.clear();
        if bytes.try_reserve_exact(len).is_err() {
            return std::ptr::null_mut();
        }
        bytes.resize(len, 0);
        bytes.as_mut_ptr()
    })
}

#[no_mangle]
pub extern "C" fn output_buffer() -> *const f64 {
    DATA.with_borrow(|data| data.as_ptr())
}

// DATA holds three vectors and two poses (position and wxyz). Keep the
// original unit vectors and rotations for scalar contact threshold tests.
fn contact_input(data: &[f64]) -> Option<(Frame, Frame, [Vec3; 3])> {
    if data.len() != 23 {
        return None;
    }
    let xyz = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
    let frame = |i: usize| Frame {
        position: xyz(i),
        rotation: Quat::new(data[i + 3], data[i + 4], data[i + 5], data[i + 6]),
    };
    Some((frame(9), frame(16), [xyz(0), xyz(3), xyz(6)]))
}

// Both queries have the same ABI. Keep the original separated-only export.
macro_rules! triangle_contact_export {
    ($name:ident, $method:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
            hx: f64,
            hy: f64,
            hz: f64,
            cylinder: u32,
            mesh_first: u32,
            mesh_margin: f64,
            primitive_margin: f64,
            threshold: f64,
        ) -> i32 {
            triangle_contact(
                Vec3::new(hx, hy, hz),
                cylinder,
                mesh_first,
                mesh_margin,
                primitive_margin,
                threshold,
                TrianglePair::$method,
            )
        }
    };
}

triangle_contact_export!(separated_triangle_contact, separated_contact);
triangle_contact_export!(scalar_triangle_contact, scalar_contact);

/// Query one triangle and a box or cylinder. Invalid input is distinct
/// from a valid query without a contact.
fn triangle_contact(
    half: Vec3,
    cylinder: u32,
    mesh_first: u32,
    mesh_margin: f64,
    primitive_margin: f64,
    threshold: f64,
    query: fn(&TrianglePair, f64) -> Option<ScalarContact>,
) -> i32 {
    if cylinder > 1 || mesh_first > 1 {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let Some((mesh_frame, primitive_frame, triangle)) = contact_input(data) else {
            return -1;
        };
        let pair = TrianglePair {
            triangle,
            mesh_frame,
            primitive_frame,
            half,
            cylinder: cylinder != 0,
            mesh_first: mesh_first != 0,
            mesh_margin,
            primitive_margin,
        };
        if !pair.valid(threshold) {
            return -1;
        }
        let Some(hit) = query(&pair, threshold) else {
            return 0;
        };
        data.clear();
        for v in [hit.point_a, hit.point_b, hit.normal_on_b] {
            data.extend([v.x, v.y, v.z]);
        }
        data.push(hit.distance);
        10
    })
}

#[no_mangle]
pub extern "C" fn manifold_point_from_world() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((a, b, [point_a, point_b, normal])) = contact_input(data) else {
            return 0;
        };
        let Some(point) = ManifoldPoint::from_world(a, b, point_a, point_b, normal) else {
            return 0;
        };
        data.clear();
        for v in [point.local_a, point.local_b, point.normal_on_b] {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn refresh_manifold_point(threshold: f64, report_margin: f64) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((a, b, [local_a, local_b, normal_on_b])) = contact_input(data) else {
            return 0;
        };
        let point = ManifoldPoint {
            local_a,
            local_b,
            normal_on_b,
        };
        let Some(result) = point.refresh(a, b, threshold, report_margin) else {
            return 0;
        };
        data.clear();
        for v in [result.point_a, result.point_b] {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend([
            result.distance,
            result.transverse_squared,
            f64::from(result.retained),
            f64::from(result.reported),
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn parse_obj() -> usize {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return 0;
        };
        let Ok(mesh) = TriangleMesh::from_obj(text) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

#[no_mangle]
pub extern "C" fn parse_stl() -> usize {
    INPUT.with_borrow(|bytes| {
        let Ok(mesh) = TriangleMesh::from_stl(bytes) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

#[no_mangle]
pub extern "C" fn parse_collada() -> usize {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > 8 * 1024 * 1024 {
            return 0;
        }
        let Ok(text) = std::str::from_utf8(bytes) else {
            return 0;
        };
        let Ok(mesh) = TriangleMesh::from_collada(text) else {
            return 0;
        };
        surface_data(&mesh)
    })
}

fn surface_data(mesh: &TriangleMesh) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            mesh.vertices().len() as f64,
            mesh.faces().len() as f64,
            mesh.area(),
            mesh.signed_volume(),
            u8::from(mesh.is_closed()) as f64,
        ]);
        for v in mesh.vertices().iter().chain(mesh.vertex_normals().iter()) {
            out.extend([v.x, v.y, v.z]);
        }
        for face in mesh.faces() {
            out.extend(face.map(|i| i as f64));
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn parse_path(closed: bool) -> bool {
    INPUT.with_borrow(|bytes| {
        let Some(path) = std::str::from_utf8(bytes)
            .ok()
            .and_then(|s| BezierCurve::parse(s, closed))
        else {
            return false;
        };
        PATH.with(|p| p.replace(Some(path)));
        true
    })
}

#[no_mangle]
pub extern "C" fn path_query(nearest: bool, x: f64, y: f64, z: f64) -> usize {
    PATH.with_borrow(|p| {
        let Some(path) = p else { return 0 };
        let result = if nearest {
            path.closest_point(Vec3::new(x, y, z))
        } else {
            path.sample(x)
        };
        let Some(s) = result else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([s.segment as f64, s.t, s.curvature().unwrap_or(f64::NAN)]);
            for v in [s.position, s.derivative, s.second_derivative] {
                out.extend([v.x, v.y, v.z]);
            }
            out.len()
        })
    })
}

/// Read diagnostics returned through the shared input byte buffer.
#[no_mangle]
pub extern "C" fn diagnostic_buffer() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}
