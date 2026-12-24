//! Getters, bounding boxes and type names of the primitive visual shapes of
//! `chrono/assets`, and the once-per-pair report of an unsupported shape.
use super::geometry::{DATA, INPUT};
use crate::{
    math::Vec3,
    render::{
        model::{report_unsupported, Shape, SHAPE_TYPES},
        shapes::Barrel,
    },
};
use std::{cell::RefCell, collections::HashSet};

/// Most distinct reports kept, and the longest back-end name in bytes.
const MAX_REPORTS: usize = 4096;
const MAX_NAME: usize = 256;

thread_local! {
    static REPORTED: RefCell<HashSet<String>> = RefCell::new(HashSet::new());
}

fn shape(kind: u32, a: f64, b: f64, c: f64, d: f64, e: f64) -> Option<Shape> {
    let v = Vec3::new(a, b, c);
    let name = SHAPE_TYPES.get(kind as usize)?;
    Some(match *name {
        "BOX" => Shape::Box(v),
        "DIE" => Shape::Die(v),
        "SPHERE" => Shape::Sphere(a),
        "ELLIPSOID" => Shape::Ellipsoid(v),
        "CYLINDER" => Shape::Cylinder {
            radius: a,
            height: b,
        },
        "CAPSULE" => Shape::Capsule {
            radius: a,
            height: b,
        },
        "CONE" => Shape::Cone {
            radius: a,
            height: b,
        },
        "ROUNDEDBOX" => Shape::RoundedBox {
            lengths: v,
            radius: d,
        },
        "ROUNDEDCYL" => Shape::RoundedCylinder {
            radius: a,
            height: b,
            rim: c,
        },
        "BARREL" => Shape::Barrel(Barrel {
            low: a,
            high: b,
            vertical: c,
            horizontal: d,
            offset: e,
        }),
        _ => return None,
    })
}

/// One shape of ChVisualShape::Type `kind` with the fields of
/// `render::model::Shape` (an ellipsoid takes semiaxes, a barrel its
/// semiaxes). Writes 28 values: the bounding box (6), lengths (3), half
/// lengths (3), radius, height, length, semiaxes (3), axes (3), sphere
/// radius and the five barrel values, NaN where the class has no such
/// getter. Returns 0 for a non-primitive type, a non-finite input or a
/// size that the geometry refuses.
#[no_mangle]
pub extern "C" fn visual_shape_query(kind: u32, a: f64, b: f64, c: f64, d: f64, e: f64) -> usize {
    if ![a, b, c, d, e].iter().all(|x| x.is_finite()) {
        return 0;
    }
    let Some(s) = shape(kind, a, b, c, d, e) else {
        return 0;
    };
    let Some(bounds) = s.bounding_box() else {
        return 0;
    };
    let nan3 = [f64::NAN; 3];
    let v3 = |v: Option<Vec3>| v.map_or(nan3, |v| [v.x, v.y, v.z]);
    let one = |v: Option<f64>| v.unwrap_or(f64::NAN);
    let barrel = match s {
        Shape::Barrel(b) => [b.low, b.high, b.vertical, b.horizontal, b.offset],
        _ => [f64::NAN; 5],
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
        ]);
        out.extend(v3(s.lengths()));
        out.extend(v3(s.half_lengths()));
        out.extend([one(s.radius()), one(s.height()), one(s.length())]);
        out.extend(v3(s.semiaxes()));
        out.extend(v3(s.axes()));
        out.push(one(s.sphere_radius()));
        out.extend(barrel);
        out.len()
    })
}

/// ChVisualShape::ReportUnsupported with the back-end name in the text
/// input: 1 the first time for the pair (when C++ warns), 0 afterwards,
/// u32::MAX for an unknown type, a name of 0 or more than 256 bytes, or a
/// full record.
#[no_mangle]
pub extern "C" fn visual_shape_report(kind: u32) -> u32 {
    let Some(name) = SHAPE_TYPES.get(kind as usize) else {
        return u32::MAX;
    };
    let backend = INPUT.with_borrow(|bytes| {
        (!bytes.is_empty() && bytes.len() <= MAX_NAME)
            .then(|| String::from_utf8(bytes.clone()).ok())
            .flatten()
    });
    let Some(backend) = backend else {
        return u32::MAX;
    };
    REPORTED.with_borrow_mut(|set| {
        if set.len() >= MAX_REPORTS && !set.contains(&format!("{backend}/{name}")) {
            return u32::MAX;
        }
        report_unsupported(set, name, &backend) as u32
    })
}
