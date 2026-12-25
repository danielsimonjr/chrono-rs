//! `ChMeshFileLoader::ANCFShellFromGMFFile` over the shared text and number buffers.
use super::text;
use crate::math::Vec3;
use crate::mbd_matrix::Matrix;
use crate::mesh_io::{AncfShellMesh, Error, Placement};
use crate::wasm::geometry::{Input, DATA, INPUT};

/// The longest Medit text, which bounds the memory of the parsed mesh.
const MAX_BYTES: usize = 16 << 20;

/// A placement from its scale, position and rotation matrix by rows.
pub(in crate::wasm) fn placement(d: &[f64]) -> Option<Placement> {
    let ([scale, x, y, z], m) = d.split_first_chunk::<4>()?;
    let ([a, b, c], []) = m.as_chunks::<3>() else {
        return None;
    };
    d.iter().all(|x| x.is_finite()).then(|| Placement {
        scale: *scale,
        rotation: Matrix([*a, *b, *c]),
        position: Vec3::new(*x, *y, *z),
    })
}

/// Read the Medit text of the byte input at the placement of `mesh_values`. Leaves the vertex and shell counts, eight
/// numbers for each vertex (position, director, average area, 1 on the boundary), and six for each shell (nodes A to
/// D, the two dimensions). Returns the count of numbers, or minus the length of an error text.
#[no_mangle]
pub extern "C" fn mesh_ancf_shells(compiled_quirks: bool) -> i32 {
    let input = Input::take();
    let mesh = placement(&input)
        .ok_or(Error::new(0, "invalid placement"))
        .and_then(|p| {
            INPUT.with_borrow(|bytes| {
                if bytes.len() > MAX_BYTES {
                    return Err(Error::new(0, "the text is too long"));
                }
                let t = std::str::from_utf8(bytes).map_err(|_| Error::new(0, "invalid UTF-8"))?;
                AncfShellMesh::medit(t, p, compiled_quirks)
            })
        });
    drop(input);
    let mesh = match mesh {
        Ok(m) => m,
        Err(e) => return -text(e.to_string()),
    };
    let mut on_boundary = vec![0.; mesh.points.len()];
    for &i in &mesh.boundary {
        on_boundary[i] = 1.;
    }
    let mut out = Vec::with_capacity(2 + 8 * mesh.points.len() + 6 * mesh.elements.len());
    out.extend([mesh.points.len() as f64, mesh.elements.len() as f64]);
    for (i, p) in mesh.points.iter().enumerate() {
        let d = mesh.directors[i];
        out.extend([p.x, p.y, p.z, d.x, d.y, d.z]);
        out.extend([mesh.average_area[i], on_boundary[i]]);
    }
    for (q, size) in mesh.elements.iter().zip(&mesh.dimensions) {
        out.extend(q.map(|n| n as f64));
        out.extend(size);
    }
    let count = out.len() as i32;
    DATA.set(out);
    count
}
