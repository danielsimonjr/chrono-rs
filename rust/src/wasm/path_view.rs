use super::geometry::DATA;
use crate::{
    math::{Frame, Quat, Vec3},
    path_view::{Camera, PathView, Projection},
};
use std::cell::RefCell;

thread_local! {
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
    VIEW.with(|slot| slot.replace(None));
    DATA.with(|slot| slot.replace(Vec::new()));
}
