//! One independent triangle soup per Wasm instance.
use super::geometry::{surface_data, DATA, INPUT};
use crate::{
    math::Vec3,
    mbd_matrix::Matrix,
    surface::{Triangle, TriangleSoup},
};
use std::cell::RefCell;

thread_local! {
    static SOUP: RefCell<TriangleSoup> = RefCell::new(TriangleSoup::default());
}

fn triangle(&[a, b, c, d, e, f, g, h, i]: &[f64; 9]) -> Triangle {
    Triangle([Vec3::new(a, b, c), Vec3::new(d, e, f), Vec3::new(g, h, i)])
}

#[no_mangle]
pub extern "C" fn soup_replace() -> bool {
    DATA.with_borrow(|values| {
        let (rows, []) = values.as_chunks::<9>() else {
            return false;
        };
        if rows.len() > TriangleSoup::MAX_TRIANGLES {
            return false;
        }
        let Some(next) = TriangleSoup::new(rows.iter().map(triangle).collect()) else {
            return false;
        };
        SOUP.set(next);
        true
    })
}

#[no_mangle]
pub extern "C" fn soup_edit(index: usize, append: bool) -> bool {
    DATA.with_borrow(|values| {
        let Ok(v) = values.as_slice().try_into() else {
            return false;
        };
        SOUP.with_borrow_mut(|s| {
            if append {
                s.add_triangle(triangle(v))
            } else {
                s.set_triangle(index, triangle(v))
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn soup_clear() {
    SOUP.with_borrow_mut(TriangleSoup::clear);
}

#[no_mangle]
pub extern "C" fn soup_count() -> usize {
    SOUP.with_borrow(|s| s.triangles().len())
}

#[no_mangle]
pub extern "C" fn soup_read(start: usize, count: usize) -> usize {
    SOUP.with_borrow(|s| {
        let Some(triangles) = s.triangles().get(start..start.saturating_add(count)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for t in triangles {
                for p in t.0 {
                    data.extend([p.x, p.y, p.z]);
                }
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn soup_transform() -> bool {
    DATA.with_borrow(|values| {
        let &[x, y, z, a, b, c, d, e, f, g, h, i] = values.as_slice() else {
            return false;
        };
        SOUP.with_borrow_mut(|s| {
            s.transform(
                Vec3::new(x, y, z),
                Matrix([[a, b, c], [d, e, f], [g, h, i]]),
            )
        })
    })
}

#[no_mangle]
pub extern "C" fn soup_load(format: u32) -> bool {
    INPUT.with_borrow(|bytes| {
        SOUP.with_borrow_mut(|s| match format {
            0 => std::str::from_utf8(bytes).is_ok_and(|t| s.load_obj(t)),
            1 => s.load_stl(bytes),
            2 => {
                let Some(next) = std::str::from_utf8(bytes)
                    .ok()
                    .and_then(TriangleSoup::from_archive)
                else {
                    return false;
                };
                *s = next;
                true
            }
            _ => false,
        })
    })
}

#[no_mangle]
pub extern "C" fn soup_archive() -> usize {
    let Some(json) = SOUP.with_borrow(TriangleSoup::to_archive) else {
        return 0;
    };
    let n = json.len();
    INPUT.set(json.into_bytes());
    n
}

#[no_mangle]
pub extern "C" fn soup_indexed() -> usize {
    SOUP.with_borrow(TriangleSoup::indexed)
        .as_ref()
        .map_or(0, surface_data)
}

#[no_mangle]
pub extern "C" fn soup_bounds() -> usize {
    let Some(b) = SOUP.with_borrow(TriangleSoup::bounds) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for p in [b.min, b.max] {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}
