//! Each loader owns its compact mesh. Numeric arrays cross the Wasm boundary
//! in bulk. The shared byte buffer carries source text, diagnostics and VTK.
mod export;
mod field;
mod shells;
mod thermoelastic;
use super::geometry::{DATA, INPUT};
use crate::{
    math::Vec3,
    mesh_io::{Error, MeshData},
};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<MeshData> = RefCell::new(MeshData::default());
}

pub(super) use shells::placement;

pub(super) fn text(value: String) -> i32 {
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
            3 | 4 => {
                let mut mesh = MeshData::abaqus_quadratic(input)?;
                if kind == 4 {
                    mesh.straighten_edges()?;
                }
                Ok(mesh)
            }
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
                mesh.tetrahedra.len() + mesh.quadratic.len(),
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
                .chain(mesh.quadratic.iter().flatten())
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
    field::clear();
    len
}

#[no_mangle]
pub extern "C" fn mesh_boundary() -> i32 {
    fn output<const N: usize>(result: Result<Vec<[usize; N]>, Error>) -> i32 {
        match result {
            Err(e) => -text(e.to_string()),
            Ok(faces) => DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend(faces.into_iter().flatten().map(|i| i as f64));
                out.len() as i32
            }),
        }
    }
    MODEL.with_borrow(|mesh| {
        if mesh.quadratic.is_empty() {
            output(mesh.boundary())
        } else {
            output(mesh.quadratic_boundary())
        }
    })
}

fn read_faces<const N: usize>(data: &[f64]) -> Result<Vec<[usize; N]>, Error> {
    data.chunks(N)
        .map(|face| {
            if face.len() != N || face.iter().any(|&x| x as usize as f64 != x) {
                return Err(Error::new(0, "invalid face"));
            }
            Ok(std::array::from_fn(|i| face[i] as usize))
        })
        .collect()
}

#[no_mangle]
pub extern "C" fn mesh_values(len: usize) -> *mut f64 {
    if len > super::geometry::MAX_INPUT_BYTES / 8 {
        return std::ptr::null_mut();
    }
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
            let result = if mesh.quadratic.is_empty() {
                read_faces(data).and_then(|faces| mesh.pressure_load(&faces, pressure))
            } else {
                read_faces(data).and_then(|faces| mesh.quadratic_pressure_load(&faces, pressure))
            };
            match result {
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
                    .as_chunks::<3>()
                    .0
                    .iter()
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

// Homogeneous static elasticity on the imported ten-node volume. The first
// value per node is a clamp flag, followed by three world load components.
#[no_mangle]
pub extern "C" fn quadratic_static(
    young: f64,
    poisson: f64,
    tolerance: f64,
    iterations: usize,
) -> i32 {
    use crate::tetra10::{self, Element};
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| {
            let n = mesh.points.len();
            if mesh.quadratic.is_empty() || data.len() != 4 * n {
                return -text("expected a quadratic volume and a load per point".into());
            }
            let mut fixed = Vec::with_capacity(n);
            let mut loads = Vec::with_capacity(n);
            for row in data.as_chunks::<4>().0 {
                if row[0] != 0. && row[0] != 1. {
                    return -text("invalid clamp flag".into());
                }
                fixed.push(row[0] == 1.);
                loads.push(Vec3::new(row[1], row[2], row[3]));
            }
            // Density does not enter the static stiffness or applied nodal forces.
            let elements: Vec<_> = mesh
                .quadratic
                .iter()
                .map(|&nodes| Element {
                    nodes,
                    young,
                    poisson,
                    density: 1.,
                })
                .collect();
            match tetra10::solve_static(
                &mesh.points,
                &fixed,
                &elements,
                &loads,
                tolerance,
                iterations,
            ) {
                Ok(displacement) => {
                    data.clear();
                    for v in displacement {
                        data.extend([v.x, v.y, v.z]);
                    }
                    data.len() as i32
                }
                Err(e) => -text(format!("quadratic static solve failed: {e:?}")),
            }
        })
    })
}

/// Read one clamp flag and the real and imaginary XYZ load per node.
/// Write all real XYZ displacements, then all imaginary XYZ displacements.
#[no_mangle]
pub extern "C" fn mesh_harmonic(
    young: f64,
    poisson: f64,
    density: f64,
    frequency: f64,
    alpha: f64,
    beta: f64,
    max_entries: usize,
) -> i32 {
    use crate::mesh_io::HarmonicOptions;
    if !(1..=1_000_000).contains(&max_entries) {
        return -text("harmonic storage limit must be in 1..=1000000".into());
    }
    let options = HarmonicOptions {
        young,
        poisson,
        density,
        frequency,
        alpha,
        beta,
        max_entries,
    };
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| {
            let n = mesh.points.len();
            if n == 0 || data.len() != 7 * n {
                return -text("expected a complex load and clamp flag per point".into());
            }
            let mut fixed = Vec::with_capacity(n);
            let mut real = Vec::with_capacity(n);
            let mut imaginary = Vec::with_capacity(n);
            let mut free = 0;
            for row in data.as_chunks::<7>().0 {
                match row[0] {
                    0. => free += 3,
                    1. => {}
                    _ => return -text("invalid clamp flag".into()),
                }
                if free > 50_000 {
                    return -text("harmonic solve exceeds 50000 free coordinates".into());
                }
                if !row[1..].iter().all(|value| value.is_finite()) {
                    return -text("nonfinite harmonic load".into());
                }
                fixed.push(row[0] == 1.);
                real.push(Vec3::new(row[1], row[2], row[3]));
                imaginary.push(Vec3::new(row[4], row[5], row[6]));
            }
            let result = mesh
                .factor_harmonic(&fixed, options)
                .and_then(|factor| factor.solve(&real, &imaginary));
            match result {
                Ok((re, im)) => {
                    data.clear();
                    for v in re.into_iter().chain(im) {
                        data.extend([v.x, v.y, v.z]);
                    }
                    data.len() as i32
                }
                Err(e) => -text(format!("harmonic solve failed: {e:?}")),
            }
        })
    })
}
