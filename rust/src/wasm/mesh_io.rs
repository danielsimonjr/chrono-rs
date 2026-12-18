//! Each loader owns its compact mesh. Numeric arrays cross the Wasm boundary
//! in bulk. The shared byte buffer carries source text, diagnostics and VTK.
use super::geometry::{DATA, INPUT};
use crate::{
    math::Vec3,
    mesh_io::{Error, MeshData},
};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<MeshData> = RefCell::new(MeshData::default());
}

fn text(value: String) -> i32 {
    let len = value.len();
    INPUT.with(|slot| slot.replace(value.into_bytes()));
    len as i32
}

#[no_mangle]
pub extern "C" fn mesh_text() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}

#[no_mangle]
pub extern "C" fn mesh_parse(kind: u32) -> i32 {
    let parsed = INPUT.with_borrow(|bytes| {
        let input = std::str::from_utf8(bytes).map_err(|_| Error::new(0, "invalid UTF-8"))?;
        match kind {
            0 => {
                let (nodes, elements) = input
                    .split_once('\0')
                    .ok_or(Error::new(0, "missing element data"))?;
                MeshData::tetgen(nodes, elements)
            }
            1 => MeshData::abaqus(input),
            2 => MeshData::medit(input),
            _ => Err(Error::new(0, "unknown mesh format")),
        }
    });
    let mesh = match parsed {
        Ok(m) => m,
        Err(e) => return -text(e.to_string()),
    };
    let len = DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(
            [
                mesh.points.len(),
                mesh.tetrahedra.len(),
                mesh.triangles.len(),
                mesh.sets.len(),
            ]
            .map(|i| i as f64),
        );
        for p in &mesh.points {
            out.extend([p.x, p.y, p.z]);
        }
        out.extend(
            mesh.tetrahedra
                .iter()
                .flatten()
                .chain(mesh.triangles.iter().flatten())
                .map(|&i| i as f64),
        );
        for (key, ids) in &mesh.sets {
            out.extend([key.len() as f64, ids.len() as f64]);
            out.extend(key.bytes().map(f64::from));
            out.extend(ids.iter().map(|&i| i as f64));
        }
        out.len() as i32
    });
    MODEL.with(|slot| slot.replace(mesh));
    len
}

#[no_mangle]
pub extern "C" fn mesh_boundary() -> i32 {
    MODEL.with_borrow(|mesh| match mesh.boundary() {
        Err(e) => -text(e.to_string()),
        Ok(faces) => DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(faces.into_iter().flatten().map(|i| i as f64));
            out.len() as i32
        }),
    })
}

#[no_mangle]
pub extern "C" fn mesh_values(len: usize) -> *mut f64 {
    DATA.with_borrow_mut(|values| {
        values.clear();
        if values.try_reserve_exact(len).is_err() {
            return std::ptr::null_mut();
        }
        values.resize(len, 0.);
        values.as_mut_ptr()
    })
}

#[no_mangle]
pub extern "C" fn mesh_pressure(pressure: f64) -> i32 {
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| {
            let mut faces = Vec::new();
            for face in data.chunks(3) {
                if face.len() != 3 || face.iter().any(|&x| x as usize as f64 != x) {
                    return -text("invalid triangle".into());
                }
                faces.push([face[0] as usize, face[1] as usize, face[2] as usize]);
            }
            match mesh.pressure_load(&faces, pressure) {
                Err(e) => -text(e.to_string()),
                Ok(forces) => {
                    data.clear();
                    for f in forces {
                        data.extend([f.x, f.y, f.z]);
                    }
                    data.len() as i32
                }
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn mesh_vtk(displaced: bool, scalar: bool) -> i32 {
    let result = MODEL.with_borrow(|mesh| {
        DATA.with_borrow(|data| {
            INPUT.with_borrow(|bytes| {
                let n = mesh.points.len();
                let split = if displaced { 3 * n } else { 0 };
                if data.len() != split + if scalar { n } else { 0 } {
                    return Err(Error::new(0, "incorrect field length"));
                }
                let vectors: Vec<_> = data[..split]
                    .chunks_exact(3)
                    .map(|v| Vec3::new(v[0], v[1], v[2]))
                    .collect();
                let name = if scalar {
                    std::str::from_utf8(bytes).map_err(|_| Error::new(0, "invalid field name"))?
                } else {
                    ""
                };
                mesh.vtk(
                    displaced.then_some(vectors.as_slice()),
                    scalar.then_some((name, &data[split..])),
                )
            })
        })
    });
    match result {
        Ok(vtk) => text(vtk),
        Err(e) => -text(e.to_string()),
    }
}
