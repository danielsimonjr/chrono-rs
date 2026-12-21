//! One timed path per Wasm instance.
use super::geometry::DATA;
use crate::{
    line_path::{LinePath, Piece},
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static PATH: RefCell<Option<LinePath>> = const {RefCell::new(None)};
}

// Each row starts with type and duration, followed by two endpoints (padded)
// or center xyz, rotation wxyz, radius, two angles, and counterclockwise flag.
fn decode(data: &[f64], closed: bool) -> Option<LinePath> {
    let (rows, tail) = data.as_chunks::<13>();
    if !tail.is_empty() || !(1..=100_000).contains(&rows.len()) {
        return None;
    }
    let mut pieces = Vec::with_capacity(rows.len());
    for &[kind, duration, x, y, z, a, b, c, d, radius, angle1, angle2, ccw] in rows {
        let start = Vec3::new(x, y, z);
        let piece = match kind {
            0. => Piece::Segment {
                start,
                end: Vec3::new(a, b, c),
            },
            1. if ccw == 0. || ccw == 1. => Piece::Arc {
                origin: Frame {
                    position: start,
                    rotation: Quat::new(a, b, c, d),
                },
                radius,
                angle1,
                angle2,
                counterclockwise: ccw == 1.,
            },
            _ => return None,
        };
        pieces.push((piece, duration));
    }
    LinePath::new(pieces, closed)
}

#[no_mangle]
pub extern "C" fn line_path_new(closed: bool) -> bool {
    let Some(path) = DATA.with_borrow(|data| decode(data, closed)) else {
        return false;
    };
    PATH.set(Some(path));
    true
}

#[no_mangle]
pub extern "C" fn line_path_set_duration(total: f64) -> bool {
    PATH.with_borrow_mut(|path| path.as_mut().is_some_and(|p| p.set_duration(total)))
}

#[no_mangle]
pub extern "C" fn line_path_info(field: u32) -> f64 {
    PATH.with_borrow(|path| match path {
        Some(p) => match field {
            0 => p.duration(),
            1 => p.length(),
            2 => p.continuity_max_error(),
            _ => f64::NAN,
        },
        None => f64::NAN,
    })
}

#[no_mangle]
pub extern "C" fn line_path_sample(t: f64, tangent: bool) -> usize {
    let value = PATH.with_borrow(|path| {
        let path = path.as_ref()?;
        if tangent {
            path.tangent(t)
        } else {
            path.evaluate(t)
        }
    });
    let Some(p) = value else { return 0 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([p.x, p.y, p.z]);
        data.len()
    })
}
