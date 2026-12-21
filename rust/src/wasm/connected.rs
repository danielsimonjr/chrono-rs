use super::geometry::{read_surface, surface_data, DATA};
use crate::surface::TriangleMesh;

fn read(nv: usize, nf: usize) -> Option<TriangleMesh> {
    DATA.with_borrow(|data| {
        let mut src = data.as_slice();
        let mesh = read_surface(&mut src, nv, nf, 1 << 16)?;
        src.is_empty().then_some(mesh)
    })
}

#[no_mangle]
pub extern "C" fn surface_connectivity(nv: usize, nf: usize, include_boundary: bool) -> usize {
    let Some(mesh) = read(nv, nf) else {
        return 0;
    };
    let topology = mesh.connectivity(include_boundary);
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            u8::from(topology.edge_manifold) as f64,
            topology.wings.len() as f64,
        ]);
        let index = |value: Option<usize>| value.map_or(-1., |i| i as f64);
        for row in topology.neighbors {
            out.extend(row.map(index));
        }
        for edge in topology.wings {
            out.extend(edge.vertices.map(|i| i as f64));
            out.extend([edge.first as f64, index(edge.second)]);
        }
        for n in mesh.face_normals().into_iter().chain(mesh.vertex_normals()) {
            out.extend([n.x, n.y, n.z]);
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_weld(nv: usize, nf: usize, tolerance: f64) -> usize {
    let Some(result) = read(nv, nf).and_then(|mesh| mesh.welded(tolerance)) else {
        return 0;
    };
    surface_data(&result.mesh);
    DATA.with_borrow_mut(|out| {
        out.extend(result.remap.into_iter().map(|i| i as f64));
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_offset(nv: usize, nf: usize, distance: f64) -> usize {
    let Some(mesh) = read(nv, nf).and_then(|mesh| mesh.offset(distance)) else {
        return 0;
    };
    surface_data(&mesh)
}

#[no_mangle]
pub extern "C" fn surface_mass_properties(
    nv: usize,
    nf: usize,
    body_coords: bool,
    scale: f64,
) -> usize {
    let Some(properties) = read(nv, nf).and_then(|mesh| mesh.mass_properties(body_coords, scale))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        let c = properties.center;
        out.extend([properties.mass, c.x, c.y, c.z]);
        out.extend(properties.inertia.into_iter().flatten());
        out.len()
    })
}
