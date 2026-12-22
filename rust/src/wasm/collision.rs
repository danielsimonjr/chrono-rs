//! Multicore primitive narrowphase. DATA holds whole records of 44 values:
//! edge radius, separation, then two shapes of 21 values each: the
//! ChCollisionShape::Type number, position, rotation (w x y z), dimensions,
//! sweep radius and three triangle vertices, as in ConvexShapeCustom.
use super::geometry::DATA;
use crate::collision::prims::{prims_collision, PrimsBody, PrimsOptions, PrimsShape, MAX_CONTACTS};
use crate::math::{Quat, Vec3};

pub(super) const RECORD: usize = 44;
/// Pairs per call: at most 4096 × 266 output values (8.7 MB).
pub(super) const MAX_PAIRS: usize = 4096;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn body(r: &[f64]) -> Option<PrimsBody> {
    let d = v(&r[8..11]);
    let t = r[0];
    if t.fract() != 0. || !(0. ..=19.).contains(&t) {
        return None;
    }
    let shape = match t as u8 {
        0 => PrimsShape::Sphere { radius: d.x },
        2 => PrimsShape::Box { half: d },
        3 => PrimsShape::RoundedBox {
            half: d,
            sweep: r[11],
        },
        4 => PrimsShape::Cylinder {
            radius: d.x,
            half_length: d.z,
        },
        5 => PrimsShape::RoundedCylinder {
            radius: d.x,
            half_length: d.z,
            sweep: r[11],
        },
        6 => PrimsShape::Capsule {
            radius: d.x,
            half_length: d.y,
        },
        12 => PrimsShape::Triangle([v(&r[12..15]), v(&r[15..18]), v(&r[18..21])]),
        _ => PrimsShape::Other,
    };
    Some(PrimsBody {
        shape,
        position: v(&r[1..4]),
        rotation: Quat::new(r[4], r[5], r[6], r[7]),
    })
}

/// Output per pair: return flag, contact count, then per contact the normal,
/// point on A, point on B, depth and effective radius. Returns the output
/// length, or -1 with DATA unchanged for a partial record, too many pairs
/// or any rejected pair.
#[no_mangle]
pub extern "C" fn collision_prims(quirks: bool) -> i32 {
    DATA.with_borrow_mut(|data| {
        if data.len() % RECORD != 0 || data.len() > MAX_PAIRS * RECORD {
            return -1;
        }
        let mut out = Vec::with_capacity(data.len() / RECORD * 2);
        for r in data.as_chunks::<RECORD>().0 {
            let (Some(a), Some(b)) = (body(&r[2..23]), body(&r[23..44])) else {
                return -1;
            };
            let options = PrimsOptions {
                edge_radius: r[0],
                separation: r[1],
                compiled_quirks: quirks,
            };
            let Some(result) = prims_collision(&a, &b, &options) else {
                return -1;
            };
            debug_assert!(result.contacts.len() <= MAX_CONTACTS);
            out.extend([
                f64::from(u8::from(result.handled)),
                result.contacts.len() as f64,
            ]);
            for c in &result.contacts {
                out.extend(
                    [c.normal, c.point_a, c.point_b]
                        .iter()
                        .flat_map(|p| [p.x, p.y, p.z]),
                );
                out.extend([c.depth, c.effective_radius]);
            }
        }
        *data = out;
        data.len() as i32
    })
}
