//! A mesh followed by length-prefixed channels. Archive reads additionally
//! return the filename and property schemas, which are otherwise known to JS.
mod display;
mod wavefront;
use super::INPUT;
use super::{index, read_surface, surface_data, Matrix, Vec3, DATA, LIMIT};
use crate::surface::{ConnectedAsset, MeshProperty, PropertyKind};

fn take<'a>(src: &mut &'a [f64], n: usize) -> Option<&'a [f64]> {
    let (v, rest) = src.split_at_checked(n)?;
    *src = rest;
    Some(v)
}

fn count(src: &mut &[f64], max: usize) -> Option<usize> {
    index(take(src, 1)?[0]).filter(|&i| i <= max)
}

fn tuples<'a, const N: usize>(src: &mut &'a [f64]) -> Option<&'a [[f64; N]]> {
    let n = count(src, LIMIT)?;
    Some(take(src, n * N)?.as_chunks::<N>().0)
}

fn corners(src: &mut &[f64]) -> Option<Vec<[Option<usize>; 3]>> {
    let read = |x| {
        if x == -1. {
            Some(None)
        } else {
            index(x).map(Some)
        }
    };
    tuples(src)?
        .iter()
        .map(|&[a, b, c]| Some([read(a)?, read(b)?, read(c)?]))
        .collect()
}

fn string(src: &mut &[f64]) -> Option<String> {
    let n = count(src, 1024)?;
    let bytes = take(src, n)?
        .iter()
        .map(|&x| (x as u8 as f64 == x).then_some(x as u8))
        .collect::<Option<Vec<_>>>()?;
    String::from_utf8(bytes).ok()
}

fn fields(src: &mut &[f64], size: usize) -> Option<Vec<MeshProperty>> {
    (0..count(src, 32)?)
        .map(|_| {
            let kind = match count(src, 3)? {
                0 => PropertyKind::Scalar,
                1 => PropertyKind::Vector,
                2 => PropertyKind::Quaternion,
                _ => PropertyKind::Color,
            };
            let scale = take(src, 2)?;
            Some(MeshProperty {
                name: string(src)?,
                kind,
                min: scale[0],
                max: scale[1],
                data: take(src, size * kind.width())?.to_vec(),
            })
        })
        .collect()
}

fn read(src: &mut &[f64]) -> Option<ConnectedAsset> {
    let nv = count(src, LIMIT)?;
    let nf = count(src, LIMIT)?;
    let mesh = read_surface(src, nv, nf, LIMIT)?;
    let normals = tuples(src)?
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect();
    let normal_indices = corners(src)?;
    let uv = tuples::<2>(src)?.to_vec();
    let uv_indices = corners(src)?;
    let rgb = tuples::<3>(src)?;
    if !rgb.iter().flatten().all(|v| (0.0..=1.).contains(v)) {
        return None;
    }
    let colors = rgb.iter().map(|row| row.map(|x| x as f32)).collect();
    let color_indices = corners(src)?;
    let material_indices = tuples::<1>(src)?
        .iter()
        .map(|&[x]| (x as i32 as f64 == x).then_some(x as i32))
        .collect::<Option<Vec<_>>>()?;
    Some(ConnectedAsset {
        mesh,
        filename: String::new(),
        normals,
        normal_indices,
        uv,
        uv_indices,
        colors,
        color_indices,
        material_indices,
        vertex_properties: fields(src, nv)?,
        face_properties: fields(src, nf)?,
    })
}

fn write(asset: ConnectedAsset, archive: bool) -> Option<usize> {
    let expanded = asset.face_colors()?;
    surface_data(&asset.mesh);
    Some(DATA.with_borrow_mut(|out| {
        let ids = |v: &Option<usize>| v.map_or(-1., |i| i as f64);
        out.extend(
            [
                asset.normals.len(),
                asset.normal_indices.len(),
                asset.uv.len(),
                asset.uv_indices.len(),
                asset.colors.len(),
                asset.color_indices.len(),
                asset.material_indices.len(),
            ]
            .map(|n| n as f64),
        );
        out.extend(asset.normals.iter().flat_map(|p| [p.x, p.y, p.z]));
        out.extend(asset.normal_indices.iter().flatten().map(ids));
        out.extend(asset.uv.into_iter().flatten());
        out.extend(asset.uv_indices.iter().flatten().map(ids));
        out.extend(asset.colors.into_iter().flatten().map(f64::from));
        out.extend(asset.color_indices.iter().flatten().map(ids));
        out.extend(asset.material_indices.into_iter().map(f64::from));
        out.extend(expanded.into_iter().flatten().map(f64::from));
        if archive {
            let string = |out: &mut Vec<f64>, text: &str| {
                out.push(text.len() as f64);
                out.extend(text.bytes().map(f64::from));
            };
            string(out, &asset.filename);
            for props in [&asset.vertex_properties, &asset.face_properties] {
                out.push(props.len() as f64);
                for field in props {
                    let id = match field.kind {
                        PropertyKind::Scalar => 0.,
                        PropertyKind::Vector => 1.,
                        PropertyKind::Quaternion => 2.,
                        PropertyKind::Color => 3.,
                    };
                    out.extend([id, field.min, field.max]);
                    string(out, &field.name);
                }
            }
        }
        for prop in asset
            .vertex_properties
            .into_iter()
            .chain(asset.face_properties)
        {
            out.extend(prop.data);
        }
        out.len()
    }))
}

fn read_parts(mut src: &[f64], size: usize) -> Option<Vec<ConnectedAsset>> {
    if !(1..=256).contains(&size) || src.len() > 1 << 22 {
        return None;
    }
    let mut parts = Vec::new();
    let mut totals = [0; 5];
    for _ in 0..size {
        let part = read(&mut src)?;
        for (total, n) in totals.iter_mut().zip([
            part.mesh.vertices().len(),
            part.mesh.faces().len(),
            part.normals.len(),
            part.uv.len(),
            part.colors.len(),
        ]) {
            *total += n;
            if *total > LIMIT {
                return None;
            }
        }
        parts.push(part);
    }
    if !src.is_empty() {
        return None;
    }
    Some(parts)
}

#[no_mangle]
pub extern "C" fn surface_channels(size: usize, transform: bool) -> usize {
    DATA.with_borrow(|data| {
        if !(1..=256).contains(&size) || data.len() > 1 << 22 {
            return None;
        }
        let mut src = data.as_slice();
        if transform {
            if size != 1 {
                return None;
            }
            let asset = read(&mut src)?;
            let &[x, y, z, a, b, c, d, e, f, g, h, i] = src else {
                return None;
            };
            return asset.transformed(
                Vec3::new(x, y, z),
                Matrix([[a, b, c], [d, e, f], [g, h, i]]),
            );
        }
        let parts = read_parts(src, size)?;
        ConnectedAsset::merge(&parts)
    })
    .and_then(|asset| write(asset, false))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn surface_point_bounds() -> usize {
    DATA.with_borrow_mut(|data| {
        let (xyz, extra) = data.as_chunks::<3>();
        if !extra.is_empty() || xyz.len() > LIMIT {
            return 0;
        }
        let points: Vec<_> = xyz.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect();
        let Some(bounds) = crate::surface::TriangleMesh::point_bounds(&points) else {
            return 0;
        };
        data.clear();
        for p in [bounds.min, bounds.max] {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_archive_read() -> usize {
    INPUT
        .with_borrow(|text| ConnectedAsset::from_archive(std::str::from_utf8(text).ok()?))
        .and_then(|asset| write(asset, true))
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn surface_archive_write() -> usize {
    let json = DATA.with_borrow(|data| {
        if data.len() > 1 << 22 {
            return None;
        }
        let mut src = data.as_slice();
        let mut asset = read(&mut src)?;
        asset.filename = string(&mut src)?;
        if !src.is_empty() {
            return None;
        }
        asset.to_archive()
    });
    let Some(text) = json else {
        return 0;
    };
    let n = text.len();
    INPUT.with_borrow_mut(|out| *out = text.into_bytes());
    n
}

/// The channel record is followed by a face and edge or by the marked
/// face IDs and an optional linear map. Return extra IDs after the asset.
#[no_mangle]
pub extern "C" fn surface_subdivide(
    refine: bool,
    threshold: f64,
    limit: usize,
    custom: bool,
) -> usize {
    let result = DATA.with_borrow(|data| {
        if data.len() > 1 << 22 || limit > LIMIT {
            return None;
        }
        let mut src = data.as_slice();
        let asset = read(&mut src)?;
        if !refine {
            let &[face, edge] = src else {
                return None;
            };
            return asset.split_edge(index(face)?, index(edge)?);
        }
        // Each bisection appends one vertex and at most two face rows.
        // Bound expansion even with wide custom fields and many passes.
        let width = |fields: &[MeshProperty]| fields.iter().map(|p| p.kind.width()).sum::<usize>();
        let growth = width(&asset.vertex_properties) + 2 * width(&asset.face_properties);
        let limit = limit.min((1 << 22) / growth.max(1));
        let map = if custom {
            let (&[a, b, c, d, e, f, g, h, i], rest) = src.split_first_chunk::<9>()?;
            if !src[..9].iter().all(|x| x.is_finite()) {
                return None;
            }
            src = rest;
            Some(Matrix([[a, b, c], [d, e, f], [g, h, i]]))
        } else {
            None
        };
        if src.len() > 4 * LIMIT {
            return None;
        }
        let marked = src.iter().map(|&v| index(v)).collect::<Option<Vec<_>>>()?;
        if let Some(map) = map {
            asset.refine_edges_by(&marked, threshold, limit, |a, b, m| {
                (map * (m.vertices()[b] - m.vertices()[a]))
                    .norm_squared()
                    .sqrt()
            })
        } else {
            asset.refine_edges(&marked, threshold, limit)
        }
    });
    let Some(result) = result else {
        return 0;
    };
    let asset = result.asset;
    if [
        asset.mesh.vertices().len(),
        asset.mesh.faces().len(),
        asset.normals.len(),
        asset.uv.len(),
        asset.colors.len(),
    ]
    .iter()
    .any(|&n| n > LIMIT)
        || write(asset, false).is_none()
    {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        out.extend(result.marked.iter().map(|&i| i as f64));
        out.extend(result.splits.iter().flatten().map(|&i| i as f64));
        out.extend([result.marked.len() as f64, result.splits.len() as f64]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_repair(
    tolerance: f64,
    drop_collapsed: bool,
    drop_duplicates: bool,
    orient: bool,
) -> usize {
    let result = DATA.with_borrow(|data| {
        if data.len() > 1 << 22 {
            return None;
        }
        let mut src = data.as_slice();
        let asset = read(&mut src)?;
        if !src.is_empty() {
            return None;
        }
        asset.repair(
            tolerance,
            crate::surface::RepairOptions {
                drop_collapsed,
                drop_duplicates,
                orient,
            },
        )
    });
    let Some(result) = result else {
        return 0;
    };
    if write(result.asset, false).is_none() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        for field in [
            result.remap,
            result.kept,
            result.collapsed,
            result.duplicates,
            result.flipped,
        ] {
            let n = field.len();
            out.extend(field.into_iter().map(|id| id as f64));
            out.push(n as f64);
        }
        out.push(result.merged as f64);
        out.len()
    })
}
