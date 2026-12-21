//! Atomic hierarchy and indexed appearance edits for the visual model.
use super::super::geometry::{index, INPUT};
use super::{pose, Frame, Quat, Vec3, VisualModel, DATA, MODEL};
use crate::assets::{Texture, VisualChannels};

#[no_mangle]
pub extern "C" fn visual_add_node(parent: i32) -> i32 {
    if parent < -1 {
        return -1;
    }
    MODEL
        .with_borrow_mut(|m| m.add_node(usize::try_from(parent).ok(), pose()?))
        .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_add_child(mesh: usize, node: usize, wire: bool) -> i32 {
    MODEL
        .with_borrow_mut(|m| m.add_instance_on(mesh, Some(node), pose()?, wire))
        .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_node_frame(id: usize) -> usize {
    let Some(f) = MODEL.with_borrow(|m| m.node_frame(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        let p = f.position;
        let q = f.rotation;
        d.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn visual_set_nodes() -> bool {
    DATA.with_borrow(|d| {
        let (rows, tail) = d.as_chunks::<8>();
        if !tail.is_empty() || rows.len() > VisualModel::MAX_ITEMS {
            return false;
        }
        let mut edits = Vec::with_capacity(rows.len());
        for &[id, x, y, z, w, i, j, k] in rows {
            let Some(id) = index(id) else {
                return false;
            };
            edits.push((
                id,
                Frame {
                    position: Vec3::new(x, y, z),
                    rotation: Quat::new(w, i, j, k),
                },
            ));
        }
        MODEL.with_borrow_mut(|m| m.set_node_frames(&edits))
    })
}

#[no_mangle]
pub extern "C" fn visual_set_texture(id: usize, clear: bool, u: f64, v: f64) -> bool {
    let texture = if clear {
        None
    } else {
        let Some(filename) = INPUT.with_borrow(|bytes| {
            if bytes.len() > 4096 {
                return None;
            }
            Some(std::str::from_utf8(bytes).ok()?.to_owned())
        }) else {
            return false;
        };
        Some(Texture {
            filename,
            scale: [u as f32, v as f32],
        })
    };
    MODEL.with_borrow_mut(|m| m.set_texture(id, texture))
}

#[no_mangle]
pub extern "C" fn visual_texture(id: usize) -> i32 {
    MODEL.with_borrow(|m| {
        if m.material_count() <= id {
            return -1;
        }
        let Some(t) = m.texture(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|d| {
            d.clear();
            d.extend(t.scale.map(f64::from));
            d.extend(t.filename.bytes().map(f64::from));
            d.len() as i32
        })
    })
}

fn triples(indices: &[f64]) -> Option<Vec<[usize; 3]>> {
    indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[a, b, c]| Some([index(a)?, index(b)?, index(c)?]))
        .collect()
}

#[no_mangle]
pub extern "C" fn visual_set_channels(
    id: usize,
    uv: usize,
    uv_indices: usize,
    normals: usize,
    normal_indices: usize,
) -> bool {
    let channels = DATA.with_borrow(|d| {
        if uv.max(normals) > 3 * VisualModel::MAX_FACES
            || uv_indices.max(normal_indices) > VisualModel::MAX_FACES
        {
            return None;
        }
        let (uv, rest) = d.split_at_checked(2 * uv)?;
        let (uv_indices, rest) = rest.split_at_checked(3 * uv_indices)?;
        let (normals, tail) = rest.split_at_checked(3 * normals)?;
        if tail.len() != 3 * normal_indices {
            return None;
        }
        Some(VisualChannels {
            uv: uv.as_chunks::<2>().0.to_vec(),
            uv_indices: triples(uv_indices)?,
            normals: normals
                .as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect(),
            normal_indices: triples(tail)?,
        })
    });
    channels.is_some_and(|c| MODEL.with_borrow_mut(|m| m.set_channels(id, c)))
}

#[no_mangle]
pub extern "C" fn visual_corners(id: usize) -> usize {
    let Some(corners) = MODEL.with_borrow(|m| m.instance_corners(id, pose()?)) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.push(corners.positions.len() as f64);
        for p in corners.positions.iter().chain(&corners.normals) {
            d.extend([p.x, p.y, p.z]);
        }
        d.extend_from_slice(corners.uv.as_flattened());
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn visual_channels(id: usize) -> usize {
    MODEL.with_borrow(|m| {
        let Some(c) = m.channels(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|d| {
            d.clear();
            d.extend([
                c.uv.len() as f64,
                c.uv_indices.len() as f64,
                c.normals.len() as f64,
            ]);
            d.extend_from_slice(c.uv.as_flattened());
            d.extend(c.uv_indices.as_flattened().iter().map(|&i| i as f64));
            for n in &c.normals {
                d.extend([n.x, n.y, n.z]);
            }
            d.extend(c.normal_indices.as_flattened().iter().map(|&i| i as f64));
            d.len()
        })
    })
}
