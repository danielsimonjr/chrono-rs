//! One independent visual model per Wasm instance.
use super::geometry::{read_surface, DATA};
use crate::{
    assets::{Material, VisualModel},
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
        if !input.is_empty() {
            return None;
        }
        MODEL.with_borrow_mut(|model| model.add_mesh(mesh, material))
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
