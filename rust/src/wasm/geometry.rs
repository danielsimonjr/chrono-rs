//! An instance owns its text input and output arrays. The JS wrapper copies
//! each array before any further Wasm operation can grow linear memory.
use crate::{curve::BezierCurve, math::Vec3, surface::TriangleMesh};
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
