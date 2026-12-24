// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Beam section bases of `src/chrono/fea`: drawing profiles.
use super::geometry::DATA;
use crate::fea::sections::{BeamSection, SectionShape};
use crate::math::Vec3;

// Kind 0: circle [radius, resolution]; 1: rectangle [width_y, width_z];
// 2: polylines [lines, then per line its point count and Y/Z pairs].
fn read_shape(kind: u32, data: &[f64]) -> Option<SectionShape> {
    let count = |x: f64| {
        (x >= 0. && x.fract() == 0. && x <= SectionShape::MAX_POINTS as f64).then_some(x as usize)
    };
    match (kind, data) {
        (0, &[radius, resolution]) => SectionShape::circular(radius, count(resolution)?),
        (1, &[y, z]) => SectionShape::rectangular(y, z),
        (2, [lines, rest @ ..]) => {
            let mut rest = rest;
            let mut out = Vec::new();
            for _ in 0..count(*lines)? {
                let (&n, tail) = rest.split_first()?;
                let (points, tail) = tail.split_at_checked(count(n)?.checked_mul(2)?)?;
                out.push(
                    points
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .map(|&[y, z]| Vec3::new(0., y, z))
                        .collect(),
                );
                rest = tail;
            }
            if !rest.is_empty() {
                return None;
            }
            SectionShape::polyline(&out)
        }
        _ => None,
    }
}

fn write_shape(data: &mut Vec<f64>, shape: &SectionShape) -> usize {
    data.clear();
    push_shape(data, shape);
    data.len()
}

pub(super) fn push_shape(data: &mut Vec<f64>, shape: &SectionShape) {
    data.push(shape.num_lines() as f64);
    data.extend(shape.aabb());
    for line in shape.lines() {
        data.push(line.points.len() as f64);
        for (p, n) in line.points.iter().zip(&line.normals) {
            data.extend([p.y, p.z, n.y, n.z]);
        }
    }
}

/// Lines, `[ymin, ymax, zmin, zmax]`, then per line the point count and
/// `y, z, normal y, normal z` of each point; 0 for invalid input.
#[no_mangle]
pub extern "C" fn section_shape(kind: u32) -> usize {
    DATA.with_borrow_mut(|data| match read_shape(kind, data) {
        Some(shape) => write_shape(data, &shape),
        None => 0,
    })
}

/// The profile of a `ChBeamSection` after one setter: 0 keeps the default
/// square, 1 is `SetDrawThickness [y, z]`, 2 `SetDrawCircularRadius [r]`
/// and 3 `SetDrawShape` with a shape of `section_shape`, whose kind
/// follows the mode in the input. Output as `section_shape`.
#[no_mangle]
pub extern "C" fn beam_section_draw(mode: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let mut base = BeamSection::default();
        let done = match (mode, data.as_slice()) {
            (0, []) => Some(()),
            (1, &[y, z]) => base.set_draw_thickness(y, z),
            (2, &[r]) => base.set_draw_circular_radius(r),
            (3, [kind, rest @ ..]) if kind.fract() == 0. && (0. ..=2.).contains(kind) => {
                read_shape(*kind as u32, rest).map(|s| base.set_draw_shape(s))
            }
            _ => None,
        };
        match done {
            Some(()) => write_shape(data, base.draw_shape()),
            None => 0,
        }
    })
}
