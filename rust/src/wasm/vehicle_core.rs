// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Stateless operations of [crate::vehicle_core] on the shared value buffer.
use super::geometry::DATA;
use crate::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    vehicle_core::{
        extract_part_tag, extract_vehicle_tag, generate_tag, transform_inertia_matrix, BaseTerrain,
        InertiaSum, PartInertia, WorldFrame,
    },
};

/// Largest number of parts of one inertia composition (24 doubles each).
pub const MAX_INERTIA_PARTS: usize = 1024;
const PART_WIDTH: usize = 24;

fn tag_input(x: f64) -> Option<u16> {
    (x.fract() == 0. && (0. ..=65535.).contains(&x)).then_some(x as u16)
}

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn q(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}

fn m(d: &[f64]) -> Matrix33 {
    Matrix([[d[0], d[1], d[2]], [d[3], d[4], d[5]], [d[6], d[7], d[8]]])
}

fn frame(d: &[f64]) -> Option<Frame> {
    let rotation = q(&d[3..]);
    (rotation.is_finite() && rotation.norm() >= f64::MIN_POSITIVE)
        .then(|| Frame::new(v(d), rotation))
}

fn world(kind: f64, d: &[f64]) -> Option<(WorldFrame, &[f64])> {
    match kind {
        0. => Some((WorldFrame::iso(), d)),
        1. => Some((WorldFrame::y_up(), d)),
        2. if d.len() >= 9 => Some((WorldFrame::from_rotation(m(d))?, &d[9..])),
        _ => None,
    }
}

fn operation(op: u32, d: &[f64]) -> Option<Vec<f64>> {
    if !d.iter().all(|x| x.is_finite()) {
        return None;
    }
    match (op, d) {
        // VehicleObjTag::Generate: tag and both extracted parts.
        (0, [vehicle, part]) => {
            let tag = generate_tag(tag_input(*vehicle)?, tag_input(*part)?);
            Some(vec![
                f64::from(tag),
                f64::from(extract_vehicle_tag(tag)),
                f64::from(extract_part_tag(tag)),
            ])
        }
        (1, [tag]) => {
            if tag.fract() != 0. || *tag < f64::from(i32::MIN) || *tag > f64::from(i32::MAX) {
                return None;
            }
            let tag = *tag as i32;
            Some(vec![
                f64::from(extract_vehicle_tag(tag)),
                f64::from(extract_part_tag(tag)),
            ])
        }
        // ChPart::TransformInertiaMatrix with two rotation quaternions.
        (2, [_, _, _, _, _, _, _, _, _, _, _, _, _, _]) => {
            let rotation = |s| Matrix33::from_quaternion(q(s));
            let j = transform_inertia_matrix(
                v(d),
                v(&d[3..]),
                rotation(&d[6..])?,
                rotation(&d[10..])?,
            )?;
            Some(j.0.as_flattened().to_vec())
        }
        // AddMass and AddInertiaProperties over a list of parts: the totals
        // (mass, weighted COM, inertia) after each part.
        (3, _) => {
            if d.is_empty()
                || !d.len().is_multiple_of(PART_WIDTH)
                || d.len() / PART_WIDTH > MAX_INERTIA_PARTS
            {
                return None;
            }
            let mut sum = InertiaSum::default();
            let mut out = Vec::with_capacity(d.len() / PART_WIDTH * 13);
            for p in d.as_chunks::<PART_WIDTH>().0 {
                sum.add(&PartInertia {
                    mass: p[0],
                    com: frame(&p[1..])?,
                    inertia: m(&p[8..]),
                    transform: frame(&p[17..])?,
                })?;
                out.push(sum.mass);
                out.extend([sum.weighted_com.x, sum.weighted_com.y, sum.weighted_com.z]);
                out.extend(sum.inertia.0.as_flattened());
            }
            Some(out)
        }
        // ChWorldFrame and the base ChTerrain: kind (0 ISO, 1 Y up, 2 a
        // row-major rotation matrix follows), compiled quirks flag, location.
        (4, [kind, quirks, rest @ ..]) => {
            let (world, rest) = world(*kind, rest)?;
            let [x, y, z]: [f64; 3] = rest.try_into().ok()?;
            if *quirks != 0. && *quirks != 1. {
                return None;
            }
            let compiled_quirks = *quirks == 1.;
            let loc = Vec3::new(x, y, z);
            let r = world.rotation();
            let terrain = BaseTerrain {
                world,
                compiled_quirks,
            };
            let sample = terrain.properties(loc)?;
            let mut out = vec![f64::from(u8::from(world.is_iso()))];
            let w = world.quaternion();
            out.extend([w.w, w.x, w.y, w.z]);
            out.extend(r.0.as_flattened());
            for u in [
                world.vertical(),
                world.forward(),
                world.to_iso(loc),
                world.from_iso(loc),
            ] {
                out.extend([u.x, u.y, u.z]);
            }
            out.push(world.height(loc));
            let p = world.project(loc);
            out.extend([p.x, p.y, p.z]);
            out.extend([
                sample.point.x,
                sample.point.y,
                sample.point.z,
                sample.height,
            ]);
            out.extend([
                sample.normal.x,
                sample.normal.y,
                sample.normal.z,
                sample.friction,
            ]);
            Some(out)
        }
        _ => None,
    }
}

/// Run one operation on the values in the shared buffer. Returns the
/// count of result values, or 0 for a rejected input.
#[no_mangle]
pub extern "C" fn vehicle_core(op: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(out) = operation(op, data) else {
            return 0;
        };
        *data = out;
        data.len()
    })
}
