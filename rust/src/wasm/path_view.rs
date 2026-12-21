use super::geometry::DATA;
use crate::{
    math::{Frame, Quat, Vec3},
    path_view::{Camera, Marker, PathView, Projection, ViewKey},
};
use std::cell::RefCell;

thread_local! {
    static PIXELS: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    static VIEW: RefCell<Option<PathView>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn path_view_init(bodies: usize, dt: f64) -> bool {
    let view = DATA.with_borrow(|data| {
        let (rows, tail) = data.as_chunks::<7>();
        if !tail.is_empty() || rows.len() > 262144 {
            return None;
        }
        let poses = rows
            .iter()
            .map(|r| Frame {
                position: Vec3::new(r[0], r[1], r[2]),
                rotation: Quat::new(r[3], r[4], r[5], r[6]),
            })
            .collect();
        PathView::new(poses, bodies, dt)
    });
    let Some(view) = view else {
        return false;
    };
    PIXELS.with_borrow_mut(Vec::clear);
    VIEW.with(|slot| slot.replace(Some(view)));
    true
}

#[no_mangle]
pub extern "C" fn path_view_camera(width: u32, height: u32) -> bool {
    DATA.with_borrow(|d| {
        if d.len() != 12 {
            return false;
        }
        let v = |i: usize| Vec3::new(d[i], d[i + 1], d[i + 2]);
        let camera = Camera {
            eye: v(0),
            target: v(3),
            up: v(6),
            width,
            height,
            fov_y: d[9],
            near: d[10],
            far: d[11],
        };
        VIEW.with_borrow_mut(|slot| slot.as_mut().is_some_and(|v| v.set_camera(camera)))
    })
}

#[no_mangle]
pub extern "C" fn path_view_control(op: u32) -> usize {
    VIEW.with_borrow_mut(|slot| {
        let Some(view) = slot.as_mut() else {
            return 0;
        };
        match op {
            0 => {}
            1 => view.set_paused(false),
            2 => view.set_paused(true),
            3 => {
                view.tick();
            }
            4 => {
                view.single_step();
            }
            5 => view.reset(),
            _ => return 0,
        }
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                view.index() as f64,
                view.time(),
                u8::from(view.paused()) as f64,
            ]);
            data.len()
        })
    })
}

fn write_projection(data: &mut Vec<f64>, result: Option<Projection>) {
    if let Some(p) = result {
        data.extend(p.pixel);
        data.extend([p.depth, u8::from(p.visible) as f64]);
    }
}

#[no_mangle]
pub extern "C" fn path_view_track(body: usize, x: f64, y: f64, z: f64) -> usize {
    VIEW.with_borrow(|slot| {
        let view = slot.as_ref()?;
        let pose = view.pose(body)?;
        let (point, projection) = view.track(body, Vec3::new(x, y, z))?;
        let p = pose.position;
        let q = pose.rotation;
        Some(DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z, point.x, point.y, point.z]);
            write_projection(data, projection);
            data.len()
        }))
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn path_view_project(x: f64, y: f64, z: f64) -> usize {
    VIEW.with_borrow(|slot| {
        let Some(view) = slot.as_ref() else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            write_projection(data, view.camera().project(Vec3::new(x, y, z)));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn path_view_dispose() {
    PIXELS.with(|slot| slot.replace(Vec::new()));
    VIEW.with(|slot| slot.replace(None));
    DATA.with(|slot| slot.replace(Vec::new()));
}

/// 1 for a live window, 0 for close and -1 on invalid input.
#[no_mangle]
pub extern "C" fn path_view_key(code: u32, pressed: u32) -> i32 {
    let key = match code {
        1 => ViewKey::Space,
        2 => ViewKey::Step,
        3 => ViewKey::Reset,
        4 => ViewKey::Escape,
        _ => return -1,
    };
    if pressed > 1 {
        return -1;
    }
    match VIEW.with_borrow_mut(|slot| slot.as_mut().map(|view| view.key(key, pressed == 1))) {
        None => -1,
        Some(true) => 1,
        Some(false) => {
            path_view_dispose();
            0
        }
    }
}

// DATA input = background RGB followed by marker [body, x, y, z, r, g, b].
#[no_mangle]
pub extern "C" fn path_view_render() -> usize {
    let frame = DATA.with_borrow(|data| {
        let rgb = |r: &[f64]| {
            r.iter()
                .all(|&v| v == f64::from(v as u8))
                .then(|| [r[0] as u8, r[1] as u8, r[2] as u8])
        };
        let (background, rows) = data.split_at_checked(3)?;
        let (rows, tail) = rows.as_chunks::<7>();
        if !tail.is_empty() || rows.len() > 16384 {
            return None;
        }
        let mut markers = Vec::with_capacity(rows.len());
        for r in rows {
            let body = r[0] as usize;
            if body as f64 != r[0] {
                return None;
            }
            markers.push(Marker {
                body,
                local: Vec3::new(r[1], r[2], r[3]),
                color: rgb(&r[4..])?,
            });
        }
        VIEW.with_borrow(|slot| slot.as_ref()?.render_markers(&markers, rgb(background)?))
    });
    let Some(frame) = frame else { return 0 };
    let count = frame.len();
    PIXELS.with(|slot| slot.replace(frame));
    count
}

#[no_mangle]
pub extern "C" fn path_view_pixels() -> *const u8 {
    PIXELS.with_borrow(|frame| frame.as_ptr())
}
