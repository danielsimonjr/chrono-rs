use super::{pose, RefCell, DATA, MODEL};
use crate::assets::vsg::Scene;

thread_local! {
    static SCENE: RefCell<Option<Scene>> = const {RefCell::new(None)};
    static PIXELS: RefCell<Vec<u8>> = const {RefCell::new(Vec::new())};
}

#[no_mangle]
pub extern "C" fn visual_vsg_bind() -> bool {
    let scene = DATA.with_borrow(|data| {
        let (entries, tail) = data.as_chunks::<2>();
        if !tail.is_empty() || entries.len() > 100_000 {
            return None;
        }
        let mut bindings = Vec::with_capacity(entries.len());
        for &[tag, mutable] in entries {
            if tag as i32 as f64 != tag || !matches!(mutable, 0. | 1.) {
                return None;
            }
            bindings.push((tag as i32, mutable == 1.));
        }
        MODEL.with_borrow(|m| Scene::bind(m, &bindings))
    });
    let Some(scene) = scene else { return false };
    SCENE.set(Some(scene));
    true
}

#[no_mangle]
pub extern "C" fn visual_vsg_update() -> bool {
    let Some(parent) = pose() else { return false };
    SCENE.with_borrow_mut(|s| {
        s.as_mut()
            .is_some_and(|scene| MODEL.with_borrow(|m| scene.update(m, parent)))
    })
}

#[no_mangle]
pub extern "C" fn visual_vsg_visible(tag: i32, show: bool) -> bool {
    SCENE.with_borrow_mut(|s| {
        let Some(scene) = s else { return false };
        scene.set_visible(tag, show);
        true
    })
}

#[no_mangle]
pub extern "C" fn visual_vsg_draws() -> usize {
    SCENE.with_borrow(|s| {
        let Some(scene) = s else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(scene.draws().len() as f64);
            for draw in scene.draws() {
                out.extend([
                    draw.buffer as f64,
                    draw.tag as f64,
                    draw.visible as u8 as f64,
                ]);
                out.extend(draw.matrix.map(f64::from));
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_vsg_buffer(id: usize) -> usize {
    SCENE
        .with_borrow(|s| {
            let b = s.as_ref()?.buffers().get(id)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([
                    b.mesh as f64,
                    b.dynamic as u8 as f64,
                    b.uv.len() as f64,
                    b.indices.len() as f64,
                ]);
                for address in [
                    b.attributes.positions.as_ptr() as usize,
                    b.attributes.normals.as_ptr() as usize,
                    b.uv.as_ptr() as usize,
                    b.attributes.colors.as_ptr() as usize,
                    b.indices.as_ptr() as usize,
                ] {
                    out.push(address as f64);
                }
                Some(out.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn visual_vsg_render(w: usize, h: usize, half_extent: f32) -> *const u8 {
    SCENE.with_borrow(|s| {
        let Some(frame) = s.as_ref().and_then(|scene| scene.render(w, h, half_extent)) else {
            return std::ptr::null();
        };
        let p = frame.as_ptr();
        PIXELS.set(frame);
        p
    })
}
