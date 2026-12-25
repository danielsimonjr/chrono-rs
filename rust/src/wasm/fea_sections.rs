// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Beam section bases of `src/chrono/fea`: drawing profiles, and the
//! straight-segment beam builders.
use super::geometry::DATA;
use crate::fea::builder::{cable_segment, frame_segment, End, MAX_LISTS, MAX_LIST_ENTRIES};
use crate::fea::sections::{BeamSection, SectionShape};
use crate::math::{Quat, Vec3};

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
            // The points of all lines, counted before any line is read.
            let mut total = 0usize;
            for _ in 0..count(*lines)? {
                let (&n, tail) = rest.split_first()?;
                total = total.checked_add(count(n)?)?;
                if total > SectionShape::MAX_POINTS {
                    return None;
                }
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

fn end(kind: u32, v: &[f64]) -> Option<End> {
    let p = Vec3::new(v[0], v[1], v[2]);
    match kind {
        0 => Some(End::Point(p)),
        1 => Some(End::Node {
            position: p,
            rotation: Quat::new(v[3], v[4], v[5], v[6]),
        }),
        _ => None,
    }
}

/// `BuildBeam` of the frame builders (`ChBuilderBeamTaperedTimoshenko`, its
/// FPM twin and the one-end `ChBuilderBeamEuler`). Input: A (3), its
/// rotation w x y z (4), B (3), its rotation (4) and Ydir (3); a kind is 0
/// for a point (rotation ignored) and 1 for an existing node. Output: per
/// node position, rotation and the created flag (8), per element its node
/// pair and the two reference rotations (10), then the beam rotation (4).
#[no_mangle]
pub extern "C" fn fea_builder_frame(n: usize, start: u32, finish: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let segment = (data.len() == 17)
            .then(|| {
                frame_segment(
                    n,
                    end(start, &data[0..7])?,
                    end(finish, &data[7..14])?,
                    Vec3::new(data[14], data[15], data[16]),
                )
            })
            .flatten();
        data.clear();
        let Some(s) = segment else {
            return 0;
        };
        for node in &s.nodes {
            let (p, q) = (node.position, node.rotation);
            data.extend([
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                f64::from(u8::from(node.created)),
            ]);
        }
        for (&[i, j], [a, b]) in s.elements.iter().zip(&s.reference_rotations) {
            data.extend([i as f64, j as f64, a.w, a.x, a.y, a.z, b.w, b.x, b.y, b.z]);
        }
        let q = s.rotation;
        data.extend([q.w, q.x, q.y, q.z]);
        data.len()
    })
}

// Lists as [count, then per list its length and entries], at most MAX_LISTS
// lists, and at most `budget` entries in all, taken from the budget before
// a list is read.
fn read_lists(data: &mut &[f64], budget: &mut usize) -> Option<Vec<Vec<usize>>> {
    let index =
        |x: f64| (x >= 0. && x.fract() == 0. && x < (1u64 << 32) as f64).then_some(x as usize);
    let (&count, rest) = data.split_first()?;
    let count = index(count).filter(|&c| c <= MAX_LISTS)?;
    *data = rest;
    let mut out = Vec::with_capacity(count.min(data.len()));
    for _ in 0..count {
        let (&len, rest) = data.split_first()?;
        *budget = budget.checked_sub(index(len)?)?;
        let (entries, rest) = rest.split_at_checked(index(len)?)?;
        out.push(
            entries
                .iter()
                .map(|&x| index(x))
                .collect::<Option<Vec<_>>>()?,
        );
        *data = rest;
    }
    Some(out)
}

fn push_lists(data: &mut Vec<f64>, lists: &[Vec<usize>]) {
    data.push(lists.len() as f64);
    for l in lists {
        data.push(l.len() as f64);
        data.extend(l.iter().map(|&k| k as f64));
    }
}

/// `ChBuilderCableANCF::BuildBeam`. Input: A (3), B (3); with `connect` 1
/// also the `nodes` and `node_nbrs` lists (see `read_lists`) and `first`,
/// the mesh index of node A. Output: the slope (3), the rest length, the
/// node positions (3 each), the element node pairs, then with `connect` the
/// updated `nodes` and `node_nbrs` lists.
#[no_mangle]
pub extern "C" fn fea_builder_cable(n: usize, connect: u32, first: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        let result = (|| {
            let (head, mut rest) = data.split_at_checked(6)?;
            let s = cable_segment(
                n,
                Vec3::new(head[0], head[1], head[2]),
                Vec3::new(head[3], head[4], head[5]),
            )?;
            let lists = match connect {
                0 if rest.is_empty() => None,
                1 => {
                    let mut budget = MAX_LIST_ENTRIES;
                    let mut nodes = read_lists(&mut rest, &mut budget)?;
                    let mut nbrs = read_lists(&mut rest, &mut budget)?;
                    if !rest.is_empty() {
                        return None;
                    }
                    s.connect(first, &mut nodes, &mut nbrs)?;
                    Some((nodes, nbrs))
                }
                _ => return None,
            };
            let mut out = vec![s.direction.x, s.direction.y, s.direction.z, s.rest_length];
            out.extend(s.positions.iter().flat_map(|p| [p.x, p.y, p.z]));
            out.extend(s.elements.iter().flat_map(|&[i, j]| [i as f64, j as f64]));
            if let Some((nodes, nbrs)) = lists {
                push_lists(&mut out, &nodes);
                push_lists(&mut out, &nbrs);
            }
            Some(out)
        })();
        data.clear();
        match result {
            Some(out) => {
                data.extend(out);
                data.len()
            }
            None => 0,
        }
    })
}
