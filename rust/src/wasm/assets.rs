//! One independent visual model per Wasm instance.
use super::geometry::{read_surface, DATA};
use crate::{
    assets::{Material, MeshBuffers, VisualModel},
    color::Color,
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<VisualModel> = RefCell::new(VisualModel::default());
}

// -1 allocates a new material. Nonnegative IDs edit in place.
#[no_mangle]
pub extern "C" fn visual_material(id: i32, r: f64, g: f64, b: f64, opacity: f64) -> i32 {
    if ![r, g, b, opacity].iter().all(|x| (0.0..=1.0).contains(x)) {
        return -1;
    }
    let material = Material {
        diffuse: Color::new(r as f32, g as f32, b as f32),
        opacity: opacity as f32,
    };
    MODEL.with_borrow_mut(|model| {
        if id == -1 {
            model.add_material(material).map_or(-1, |i| i as i32)
        } else if id >= 0 && model.set_material(id as usize, material) {
            id
        } else {
            -1
        }
    })
}

#[no_mangle]
pub extern "C" fn visual_mesh_add(vertices: usize, faces: usize, material: usize) -> i32 {
    DATA.with_borrow(|data| {
        let mut input = data.as_slice();
        let mesh = read_surface(&mut input, vertices, faces, VisualModel::MAX_VERTICES)?;
        let colors = read_colors(input)?;
        MODEL.with_borrow_mut(|model| model.add_colored_mesh(mesh, material, colors))
    })
    .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_mesh(id: usize) -> usize {
    MODEL.with_borrow(|model| {
        let Some(mesh) = model.mesh(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(mesh.vertices().len() as f64);
            for v in mesh.vertices().iter().chain(mesh.vertex_normals().iter()) {
                data.extend([v.x, v.y, v.z]);
            }
            for face in mesh.faces() {
                data.extend(face.map(|i| i as f64));
            }
            data.len()
        })
    })
}

fn pose() -> Option<Frame> {
    DATA.with_borrow(|data| {
        let &[x, y, z, w, i, j, k] = data.as_slice() else {
            return None;
        };
        Some(Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_add_instance(mesh: usize, wireframe: bool) -> i32 {
    MODEL
        .with_borrow_mut(|model| model.add_instance(mesh, pose()?, wireframe))
        .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_set_frame(id: usize) -> bool {
    pose().is_some_and(|p| MODEL.with_borrow_mut(|model| model.set_frame(id, p)))
}

#[no_mangle]
pub extern "C" fn visual_set_visible(id: usize, visible: bool) -> bool {
    MODEL.with_borrow_mut(|model| model.set_visible(id, visible))
}

fn bounds(b: Aabb) -> [f64; 6] {
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[no_mangle]
pub extern "C" fn visual_snapshot() -> usize {
    let Some(snapshot) = MODEL.with_borrow(|model| model.snapshot(pose()?)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        // Two optional boxes followed by 21 scalars per placement.
        for bound in [snapshot.bounds, snapshot.visible_bounds] {
            data.push(f64::from(bound.is_some()));
            data.extend(bound.map_or([0.; 6], bounds));
        }
        for item in snapshot.instances {
            let p = item.frame.position;
            let q = item.frame.rotation;
            let mat = item.appearance;
            let Color { r, g, b } = mat.diffuse;
            data.extend([
                item.mesh as f64,
                item.material as f64,
                f64::from(item.visible),
                f64::from(item.wireframe),
                r as f64,
                g as f64,
                b as f64,
                mat.opacity as f64,
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
            ]);
            data.extend(bounds(item.bounds));
        }
        data.len()
    })
}

// DATA = instance owners followed by N frames of body poses xyz,wxyz.
// INPUT = assets and one script per frame, with NUL separators.
#[no_mangle]
pub extern "C" fn visual_blender(owners: usize, bodies: usize, y_up: bool) -> usize {
    use super::geometry::{index, INPUT};
    use crate::assets::BlenderExport;
    DATA.with_borrow(|data| {
        if bodies == 0 || bodies > VisualModel::MAX_ITEMS || owners > VisualModel::MAX_ITEMS {
            return None;
        }
        let (ids, poses) = data.split_at_checked(owners)?;
        let owners = ids.iter().copied().map(index).collect::<Option<Vec<_>>>()?;
        let scene = MODEL.with_borrow(|model| BlenderExport::new(model, &owners, y_up))?;
        let width = bodies * 7;
        if poses.is_empty() || poses.len() > 7_000_000 || !poses.len().is_multiple_of(width) {
            return None;
        }
        INPUT.with_borrow_mut(|out| {
            out.clear();
            out.extend_from_slice(scene.assets().as_bytes());
            for row in poses.chunks_exact(width) {
                let frames: Vec<_> = row
                    .as_chunks::<7>()
                    .0
                    .iter()
                    .map(|&[x, y, z, w, i, j, k]| Frame {
                        position: Vec3::new(x, y, z),
                        rotation: Quat::new(w, i, j, k),
                    })
                    .collect();
                let state = scene.frame(&frames)?;
                if out.len() + 1 + state.len() > BlenderExport::MAX_BYTES {
                    return None;
                }
                out.push(0);
                out.extend_from_slice(state.as_bytes());
            }
            Some(out.len())
        })
    })
    .unwrap_or(0)
}

fn read_colors(data: &[f64]) -> Option<Vec<Color>> {
    let (colors, rest) = data.as_chunks::<3>();
    if !rest.is_empty()
        || colors.len() > VisualModel::MAX_VERTICES
        || data.iter().any(|v| !(0.0..=1.0).contains(v))
    {
        return None;
    }
    Some(
        colors
            .iter()
            .map(|&[r, g, b]| Color::new(r as f32, g as f32, b as f32))
            .collect(),
    )
}

#[no_mangle]
pub extern "C" fn visual_colors(id: usize) -> usize {
    MODEL.with_borrow(|model| {
        let Some(colors) = model.mesh_colors(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for c in colors {
                data.extend([c.r, c.g, c.b].map(f64::from));
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_update(id: usize, heights: usize, has_colors: bool) -> bool {
    DATA.with_borrow(|data| {
        let Some((z, c)) = data.split_at_checked(heights) else {
            return false;
        };
        if !has_colors && !c.is_empty() {
            return false;
        }
        let Some(colors) = read_colors(c) else {
            return false;
        };
        MODEL.with_borrow_mut(|model| {
            model.update_mesh(
                id,
                (!z.is_empty()).then_some(z),
                has_colors.then_some(&colors),
            )
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_modulate(id: usize, factor: f64, low: f64, high: f64) -> bool {
    DATA.with_borrow(|data| {
        let Some(colors) = read_colors(data) else {
            return false;
        };
        let Ok(ramp) = colors.try_into() else {
            return false;
        };
        MODEL.with_borrow_mut(|model| model.modulate_heights(id, factor, [low, high], ramp))
    })
}

#[no_mangle]
pub extern "C" fn visual_reset_mesh(id: usize) -> bool {
    MODEL.with_borrow_mut(|model| model.reset_mesh(id))
}

// Reuse aligned f32 buffers. The wrapper copies them before the next update.
thread_local! {
    static BUFFERS: RefCell<MeshBuffers> = RefCell::new(MeshBuffers::default());
}

#[no_mangle]
pub extern "C" fn visual_buffers(id: usize) -> usize {
    BUFFERS.with_borrow_mut(|buffers| {
        if MODEL.with_borrow(|model| model.write_mesh_buffers(id, buffers)) {
            buffers.positions.len()
        } else {
            0
        }
    })
}

#[no_mangle]
pub extern "C" fn visual_buffer(which: u32) -> *const f32 {
    BUFFERS.with_borrow(|b| match which {
        0 => b.positions.as_flattened().as_ptr(),
        1 => b.normals.as_flattened().as_ptr(),
        2 => b.colors.as_flattened().as_ptr(),
        _ => std::ptr::null(),
    })
}
