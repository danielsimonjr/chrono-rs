mod channels;
use super::geometry::{index, read_surface, surface_data, DATA, INPUT};
use crate::surface::TriangleMesh;
use crate::{math::Vec3, mbd_matrix::Matrix, surface::refine::interpolate};

fn read(nv: usize, nf: usize) -> Option<TriangleMesh> {
    DATA.with_borrow(|data| {
        let mut src = data.as_slice();
        let mesh = read_surface(&mut src, nv, nf, LIMIT)?;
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

const LIMIT: usize = 1 << 16;

#[no_mangle]
pub extern "C" fn surface_transform(nv: usize, nf: usize) -> usize {
    let mesh = DATA.with_borrow(|data| {
        let mut src = data.as_slice();
        let mesh = read_surface(&mut src, nv, nf, LIMIT)?;
        let &[x, y, z, a, b, c, d, e, f, g, h, i] = src else {
            return None;
        };
        mesh.transformed(
            Vec3::new(x, y, z),
            Matrix([[a, b, c], [d, e, f], [g, h, i]]),
        )
    });
    mesh.as_ref().map_or(0, surface_data)
}

#[no_mangle]
pub extern "C" fn surface_merge(count: usize) -> usize {
    let mesh = DATA.with_borrow(|data| {
        let mut src = data.as_slice();
        let (mut nv, mut nf) = (0usize, 0usize);
        let mut meshes = Vec::new();
        if count > LIMIT / 3 {
            return None;
        }
        for _ in 0..count {
            let (&[v, f], rest) = src.split_first_chunk()?;
            let (v, f) = (index(v)?, index(f)?);
            nv = nv.checked_add(v)?;
            nf = nf.checked_add(f)?;
            if nv > LIMIT || nf > LIMIT {
                return None;
            }
            src = rest;
            meshes.push(read_surface(&mut src, v, f, LIMIT)?);
        }
        if !src.is_empty() {
            return None;
        }
        TriangleMesh::merge(&meshes)
    });
    mesh.as_ref().map_or(0, surface_data)
}

#[no_mangle]
pub extern "C" fn surface_triangles() -> usize {
    let mesh = DATA.with_borrow(|data| {
        let (values, tail) = data.as_chunks::<9>();
        if !tail.is_empty() || values.len() > LIMIT / 3 {
            return None;
        }
        let triangles: Vec<_> = values
            .iter()
            .map(|&[a, b, c, d, e, f, g, h, i]| {
                [Vec3::new(a, b, c), Vec3::new(d, e, f), Vec3::new(g, h, i)]
            })
            .collect();
        TriangleMesh::from_triangles(&triangles)
    });
    mesh.as_ref().map_or(0, surface_data)
}

#[no_mangle]
pub extern "C" fn surface_faces(nv: usize, nf: usize, canonical: bool) -> usize {
    let Some(mesh) = read(nv, nf) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        let bbox = mesh.bounds();
        for p in [bbox.min, bbox.max] {
            out.extend([p.x, p.y, p.z]);
        }
        for p in mesh.face_vertices().flatten() {
            out.extend([p.x, p.y, p.z]);
        }
        for n in mesh.face_normals() {
            for _ in 0..3 {
                out.extend([n.x, n.y, n.z]);
            }
        }
        for i in 0..nf {
            for k in 0..3 {
                let Some([a, b]) = mesh.edge_indices(i, k, canonical) else {
                    return 0;
                };
                out.extend([a as f64, b as f64]);
            }
        }
        out.len()
    })
}

fn samples(nv: usize, edges: &[[usize; 2]], mut data: &[f64]) -> Option<Vec<f64>> {
    let mut added = Vec::new();
    for _ in 0..32 {
        let Some((&kind, rest)) = data.split_first() else {
            break;
        };
        let n = if kind == 1. { 3 * nv } else { nv };
        let (field, tail) = rest.split_at_checked(n)?;
        data = tail;
        if !field.iter().all(|x| x.is_finite()) {
            return None;
        }
        match index(kind)? {
            0 => {
                let mut v = field.to_vec();
                interpolate(nv, edges, &mut v)?;
                added.extend_from_slice(&v[nv..]);
            }
            1 => {
                let mut v: Vec<_> = field
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|&[x, y, z]| Vec3::new(x, y, z))
                    .collect();
                interpolate(nv, edges, &mut v)?;
                for p in &v[nv..] {
                    added.extend([p.x, p.y, p.z]);
                }
            }
            2 => {
                let mut v = field
                    .iter()
                    .map(|&x| (x as i32 as f64 == x).then_some(x as i32))
                    .collect::<Option<Vec<_>>>()?;
                interpolate(nv, edges, &mut v)?;
                added.extend(v[nv..].iter().map(|&x| x as f64));
            }
            3 => {
                let mut v = field
                    .iter()
                    .map(|&x| match x {
                        0. => Some(false),
                        1. => Some(true),
                        _ => None,
                    })
                    .collect::<Option<Vec<_>>>()?;
                interpolate(nv, edges, &mut v)?;
                added.extend(v[nv..].iter().map(|&x| u8::from(x) as f64));
            }
            _ => return None,
        }
    }
    data.is_empty().then_some(added)
}

#[no_mangle]
pub extern "C" fn surface_split(nv: usize, nf: usize, face: usize, edge: usize) -> usize {
    let result = DATA.with_borrow(|data| {
        let mut src = data.as_slice();
        let split = read_surface(&mut src, nv, nf, LIMIT)?.split_edge(face, edge)?;
        if split.mesh.vertices().len() > LIMIT || split.mesh.faces().len() > LIMIT {
            return None;
        }
        let fields = samples(nv, &[split.edge], src)?;
        Some((split, fields))
    });
    let Some((split, fields)) = result else {
        return 0;
    };
    surface_data(&split.mesh);
    DATA.with_borrow_mut(|out| {
        out.extend(split.edge.map(|i| i as f64));
        out.extend(split.first.map(|i| i as f64));
        out.extend(split.second.map_or([-1., -1.], |row| row.map(|i| i as f64)));
        out.extend(fields);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_export(nv: usize, nf: usize, binary: bool) -> usize {
    let Some(mesh) = read(nv, nf) else {
        return 0;
    };
    let bytes = if binary {
        let Some(bytes) = mesh.to_stl() else {
            return 0;
        };
        bytes
    } else {
        mesh.to_obj().into_bytes()
    };
    let size = bytes.len();
    INPUT.with_borrow_mut(|out| *out = bytes);
    size
}

#[no_mangle]
pub extern "C" fn surface_bytes() -> *const u8 {
    INPUT.with_borrow(|out| out.as_ptr())
}

#[no_mangle]
pub extern "C" fn surface_refine(
    nv: usize,
    nf: usize,
    count: usize,
    threshold: f64,
    limit: usize,
    custom: bool,
) -> usize {
    let result = DATA.with_borrow(|data| {
        if count > 4 * LIMIT || limit > LIMIT {
            return None;
        }
        let mut src = data.as_slice();
        let mesh = read_surface(&mut src, nv, nf, LIMIT)?;
        let (ids, mut fields) = src.split_at_checked(count)?;
        let ids = ids
            .iter()
            .map(|&id| index(id))
            .collect::<Option<Vec<_>>>()?;
        let refined = if custom {
            let (&[a, b, c, d, e, f, g, h, i], rest) = fields.split_first_chunk::<9>()?;
            if !fields[..9].iter().all(|x| x.is_finite()) {
                return None;
            }
            fields = rest;
            let map = Matrix([[a, b, c], [d, e, f], [g, h, i]]);
            mesh.refine_edges_by(&ids, threshold, limit, |a, b, m| {
                (map * (m.vertices()[b] - m.vertices()[a]))
                    .norm_squared()
                    .sqrt()
            })?
        } else {
            mesh.refine_edges(&ids, threshold, limit)?
        };
        if refined.mesh.vertices().len() > LIMIT || refined.mesh.faces().len() > LIMIT {
            return None;
        }
        let added = samples(nv, refined.splits(), fields)?;
        Some((refined, added))
    });
    let Some((refined, added)) = result else {
        return 0;
    };
    surface_data(&refined.mesh);
    DATA.with_borrow_mut(|out| {
        out.push(refined.marked.len() as f64);
        out.extend(refined.marked.iter().map(|&i| i as f64));
        for edge in refined.splits() {
            out.extend(edge.map(|i| i as f64));
        }
        out.extend(added);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_import(stl: bool, load_normals: bool, load_uv: bool) -> usize {
    use crate::surface::ConnectedAsset;
    let asset = INPUT.with_borrow(|bytes| {
        if bytes.len() > 8 * 1024 * 1024 {
            return None;
        }
        if stl {
            ConnectedAsset::from_stl(bytes, load_normals).ok()
        } else {
            ConnectedAsset::read_obj(
                std::str::from_utf8(bytes).ok()?,
                load_normals,
                load_uv,
                LIMIT,
            )
            .ok()
        }
    });
    let Some(asset) = asset else {
        return 0;
    };
    output_asset(asset)
}

pub(super) fn output_asset(asset: crate::surface::ConnectedAsset) -> usize {
    if asset.mesh.vertices().len() > LIMIT || asset.mesh.faces().len() > LIMIT {
        return 0;
    }
    surface_data(&asset.mesh);
    DATA.with_borrow_mut(|data| {
        let index = |i: Option<usize>| i.map_or(-1., |id| id as f64);
        data.extend([asset.normals.len() as f64, asset.uv.len() as f64]);
        for n in asset.normals {
            data.extend([n.x, n.y, n.z]);
        }
        for f in asset.normal_indices {
            data.extend(f.map(index));
        }
        for uv in asset.uv {
            data.extend(uv);
        }
        for f in asset.uv_indices {
            data.extend(f.map(index));
        }
        data.len()
    })
}

/// Raw OBJ topology and diagnostics only. No collision object is constructed.
#[no_mangle]
pub extern "C" fn surface_obj_report(load_normals: bool, load_uv: bool) -> usize {
    let Some(report) = INPUT.with_borrow(|bytes| {
        if bytes.len() > 8 * 1024 * 1024 {
            return None;
        }
        crate::surface::ObjReport::read(
            std::str::from_utf8(bytes).ok()?,
            load_normals,
            load_uv,
            LIMIT,
            false,
        )
        .ok()
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(
            [
                report.vertices.len(),
                report.indices.len(),
                report.normals.len(),
                report.uv.len(),
                report.degenerate_faces.len(),
                report.crossing_lines.len(),
                report.incomplete_lines.len(),
            ]
            .map(|x| x as f64),
        );
        for v in report.vertices {
            out.extend([v.x, v.y, v.z]);
        }
        for f in report.indices {
            out.extend(f.map(|x| x as f64));
        }
        for n in report.normals {
            out.extend([n.x, n.y, n.z]);
        }
        let index = |i: Option<usize>| i.map_or(-1., |x| x as f64);
        for f in report.normal_indices {
            out.extend(f.map(index));
        }
        for uv in report.uv {
            out.extend(uv);
        }
        for f in report.uv_indices {
            out.extend(f.map(index));
        }
        for ids in [
            report.degenerate_faces,
            report.crossing_lines,
            report.incomplete_lines,
        ] {
            out.extend(ids.into_iter().map(|x| x as f64));
        }
        out.len()
    })
}

/// Append source-face provenance and diagnostics after the usual channels.
#[no_mangle]
pub extern "C" fn surface_chrono_obj(load_normals: bool, load_uv: bool) -> usize {
    let surface = INPUT.with_borrow(|bytes| {
        if bytes.len() > 8 * 1024 * 1024 {
            return None;
        }
        crate::surface::ObjSurface::read(
            std::str::from_utf8(bytes).ok()?,
            load_normals,
            load_uv,
            LIMIT,
        )
        .ok()
    });
    let Some(surface) = surface else {
        return 0;
    };
    if output_asset(surface.asset) == 0 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        for ids in [
            surface.source_faces,
            surface.degenerate_faces,
            surface.crossing_lines,
            surface.incomplete_lines,
        ] {
            data.push(ids.len() as f64);
            data.extend(ids.into_iter().map(|i| i as f64));
        }
        data.len()
    })
}

/// `ChPropertyT::SetSize`: `count` items of property kind 0 scalar, 1 vector,
/// 2 quaternion or 3 color from the flat values in mesh_values. Writes the
/// new values and returns their number, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn mesh_property_set_size(kind: u32, count: usize, compiled_quirks: bool) -> i32 {
    use crate::surface::{MeshProperty, PropertyKind};
    let kind = match kind {
        0 => PropertyKind::Scalar,
        1 => PropertyKind::Vector,
        2 => PropertyKind::Quaternion,
        3 => PropertyKind::Color,
        _ => return -1,
    };
    DATA.with_borrow_mut(|data| {
        // As many values as MeshProperty::set_size can hold.
        if data.len() > 4 << 20
            || data.len() % kind.width() != 0
            || !data.iter().all(|x| x.is_finite())
        {
            return -1;
        }
        let mut property = MeshProperty {
            name: String::new(),
            kind,
            min: 0.,
            max: 1.,
            data: std::mem::take(data),
        };
        let ok = property.set_size(count, compiled_quirks);
        *data = property.data;
        if !ok {
            return -1;
        }
        data.len() as i32
    })
}
