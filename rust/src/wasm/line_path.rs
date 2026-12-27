//! One timed path per Wasm instance.
use super::geometry::{index, DATA};
use crate::{
    line_path::{Element, LinePath, Piece},
    line_spline::{Line, LineBSpline},
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    pub(super) static PATH: RefCell<Option<LinePath>> = const {RefCell::new(None)};
}

// Retain the original fixed-width segment and arc encoding. Spline
// headers give degree, control count, custom knots and closed flags.
// XYZ controls and any knots immediately follow the header.
pub(super) fn element(input: &mut &[f64]) -> Option<(Element, f64)> {
    let (&[kind, duration, x, y, z, a, b, c, d, radius, angle1, angle2, ccw], rest) =
        input.split_first_chunk::<13>()?;
    *input = rest;
    let start = Vec3::new(x, y, z);
    let piece = match kind {
        0. => Piece::Segment {
            start,
            end: Vec3::new(a, b, c),
        }
        .into(),
        1. if ccw == 0. || ccw == 1. => Piece::Arc {
            origin: Frame {
                position: start,
                rotation: Quat::new(a, b, c, d),
            },
            radius,
            angle1,
            angle2,
            counterclockwise: ccw == 1.,
        }
        .into(),
        2. if (z == 0. || z == 1.) && (a == 0. || a == 1.) => {
            let degree = index(x)?;
            let count = index(y)?;
            if !(1..=128).contains(&degree) || !(degree + 1..=1_000_000).contains(&count) {
                return None;
            }
            let (xyz, rest) = rest.split_at_checked(3 * count)?;
            let (knots, tail) =
                rest.split_at_checked(if z == 1. { count + degree + 1 } else { 0 })?;
            *input = tail;
            let points = xyz
                .as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect();
            LineBSpline::new(degree, points, (z == 1.).then(|| knots.to_vec()), a == 1.)?.into()
        }
        _ => return None,
    };
    Some((piece, duration))
}

/// The pieces that `createLinePath` writes to the number buffer.
pub(super) fn decode(mut data: &[f64], closed: bool) -> Option<LinePath> {
    let mut pieces = Vec::new();
    while !data.is_empty() {
        if pieces.len() >= 100_000 {
            return None;
        }
        pieces.push(element(&mut data)?);
    }
    LinePath::from_elements(pieces, closed)
}

#[no_mangle]
pub extern "C" fn line_path_insert(i: usize) -> bool {
    let Some((piece, dt)) = DATA.with_borrow(|data| {
        let mut input = data.as_slice();
        let item = element(&mut input)?;
        input.is_empty().then_some(item)
    }) else {
        return false;
    };
    PATH.with_borrow_mut(|path| path.as_mut().is_some_and(|p| p.insert(i, piece, dt)))
}

#[no_mangle]
pub extern "C" fn line_path_erase(i: usize) -> bool {
    PATH.with_borrow_mut(|path| path.as_mut().is_some_and(|p| p.erase(i)))
}

#[no_mangle]
pub extern "C" fn line_path_retime(i: usize, dt: f64) -> bool {
    PATH.with_borrow_mut(|path| path.as_mut().is_some_and(|p| p.set_piece_duration(i, dt)))
}

#[no_mangle]
pub extern "C" fn line_path_durations() -> usize {
    PATH.with_borrow(|path| {
        let Some(path) = path else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(path.elements().iter().map(|(_, duration)| duration));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn line_path_length(sampling: usize) -> f64 {
    PATH.with_borrow(|path| path.as_ref()?.sampled_length(sampling))
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn line_path_nearest(x: f64, y: f64, z: f64, tolerance: f64) -> usize {
    let Some(best) = PATH.with_borrow(|path| path.as_ref()?.nearest(Vec3::new(x, y, z), tolerance))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([best.parameter, f64::from(best.converged)]);
        data.len()
    })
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

/// Select the compiled ChLinePath and ChLineArc results; see `LinePath`.
#[no_mangle]
pub extern "C" fn line_path_set_compiled_quirks(quirks: bool) -> bool {
    PATH.with_borrow_mut(|path| path.as_mut().is_some_and(|p| p.set_compiled_quirks(quirks)))
}

/// Fields 0-2: duration, length and continuity error. Fields 3-8: GetEndA
/// and GetEndB.
#[no_mangle]
pub extern "C" fn line_path_info(field: u32) -> f64 {
    PATH.with_borrow(|path| match path {
        Some(p) => match field {
            0 => p.duration(),
            1 => p.length(),
            2 => p.continuity_max_error(),
            3..=8 => p.end_points().map_or(f64::NAN, |ends| {
                let e = ends[(field as usize - 3) / 3];
                [e.x, e.y, e.z][(field as usize - 3) % 3]
            }),
            _ => f64::NAN,
        },
        None => f64::NAN,
    })
}

/// ChLineSegment::GetFrame: position, then the rotation matrix by rows.
#[no_mangle]
pub extern "C" fn line_segment_frame(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> usize {
    let piece = Piece::Segment {
        start: Vec3::new(ax, ay, az),
        end: Vec3::new(bx, by, bz),
    };
    let Some(frame) = piece.segment_frame() else {
        return 0;
    };
    let columns = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| frame.rotation.rotate(axis));
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([frame.position.x, frame.position.y, frame.position.z]);
        for i in 0..3 {
            data.extend(columns.iter().map(|c| [c.x, c.y, c.z][i]));
        }
        data.len()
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
