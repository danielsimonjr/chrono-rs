//! A mesh followed by length-prefixed channels. Archive reads additionally
//! return the filename and property schemas, which are otherwise known to JS.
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
