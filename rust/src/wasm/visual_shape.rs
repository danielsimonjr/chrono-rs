//! Getters, bounding boxes and type names of the primitive visual shapes of
//! `chrono/assets`, and the once-per-pair report of an unsupported shape.
use super::geometry::{DATA, INPUT};
use crate::{
    geometry::{Aabb, AnyGeometry},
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
/// semiaxes). Writes 27 values: the bounding box (6), lengths (3), half
/// lengths (3), radius, height, length, semiaxes (3), axes (3), sphere
/// radius and the five barrel values, NaN where the class has no such
/// getter. Returns 0 for a non-primitive type, a non-finite input or a
/// size that the geometry refuses.
#[no_mangle]
pub extern "C" fn visual_shape_query(kind: u32, a: f64, b: f64, c: f64, d: f64, e: f64) -> usize {
    if ![a, b, c, d, e].iter().all(|x| x.is_finite()) {
        return 0;
    }
    shape(kind, a, b, c, d, e).map_or(0, |s| query(s, false))
}

/// The value of a geometry, or None for the default constructor.
fn some<T>(default: bool, g: Option<T>) -> Option<Option<T>> {
    if default {
        Some(None)
    } else {
        g.map(Some)
    }
}

/// The geometry object of ChVisualShape::Type `kind` from its sizes, or of its default
/// constructor when `default` is set: box lengths (a, b, c); sphere radius a; ellipsoid axes
/// (a, b, c); cylinder, capsule and cone radius a and height b; rounded box lengths (a, b, c)
/// and sphere radius d; rounded cylinder radius a, height b and sphere radius c.
fn geometry(kind: u32, default: bool, a: f64, b: f64, c: f64, d: f64) -> Option<AnyGeometry> {
    use crate::geometry::{
        Capsule, Cone, Cuboid, Cylinder, Ellipsoid, RoundedBox, RoundedCylinder, Sphere,
    };
    let v = Vec3::new(a, b, c);
    Some(match *SHAPE_TYPES.get(kind as usize)? {
        "BOX" => AnyGeometry::Box(some(default, Cuboid::sized(v))?),
        "SPHERE" => AnyGeometry::Sphere(some(default, Sphere::sized(a))?),
        "ELLIPSOID" => AnyGeometry::Ellipsoid(some(default, Ellipsoid::sized(v))?),
        "CYLINDER" => AnyGeometry::Cylinder(some(default, Cylinder::sized(a, b))?),
        "CAPSULE" => AnyGeometry::Capsule(some(default, Capsule::sized(a, b))?),
        "CONE" => AnyGeometry::Cone(some(default, Cone::sized(a, b))?),
        "ROUNDEDBOX" => AnyGeometry::RoundedBox(some(default, RoundedBox::sized(v, d))?),
        "ROUNDEDCYL" => {
            AnyGeometry::RoundedCylinder(some(default, RoundedCylinder::sized(a, b, c))?)
        }
        _ => return None,
    })
}

/// The sizes of a geometry in the order of [geometry]; zeros for a default geometry.
fn geometry_sizes(g: &AnyGeometry) -> Vec<f64> {
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    match g {
        AnyGeometry::Box(b) => xyz(b.map_or(Vec3::new(0., 0., 0.), |b| b.lengths())).to_vec(),
        AnyGeometry::Sphere(s) => vec![s.map_or(0., |s| s.radius())],
        AnyGeometry::Ellipsoid(e) => xyz(e.map_or(Vec3::new(0., 0., 0.), |e| e.axes())).to_vec(),
        AnyGeometry::Cylinder(c) => {
            vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())]
        }
        AnyGeometry::Capsule(c) => vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())],
        AnyGeometry::Cone(c) => vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())],
        AnyGeometry::RoundedBox(b) => {
            let l = b.map_or(Vec3::new(0., 0., 0.), |b| b.lengths());
            vec![l.x, l.y, l.z, b.map_or(0., |b| b.sphere_radius())]
        }
        AnyGeometry::RoundedCylinder(c) => vec![
            c.map_or(0., |c| c.radius()),
            c.map_or(0., |c| c.height()),
            c.map_or(0., |c| c.sphere_radius()),
        ],
        _ => Vec::new(),
    }
}

/// ChVisualShapeBox(const ChBox&) and the other constructors from a geometry object (see
/// [geometry]), then `GetGeometry`. Writes the 27 values of `visual_shape_query` and the sizes
/// of GetGeometry; returns their count, or 0 for a non-primitive type, a non-finite input or a
/// size that the geometry refuses.
#[no_mangle]
pub extern "C" fn visual_shape_from_geometry(
    kind: u32,
    default: bool,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
) -> usize {
    if ![a, b, c, d].iter().all(|x| x.is_finite()) {
        return 0;
    }
    let Some(s) = geometry(kind, default, a, b, c, d).and_then(|g| Shape::from_geometry(&g)) else {
        return 0;
    };
    let Some(sizes) = s.geometry().map(|g| geometry_sizes(&g)) else {
        return 0;
    };
    let n = query(s, true);
    DATA.with_borrow_mut(|out| out.extend(sizes));
    if n == 0 {
        0
    } else {
        DATA.with_borrow(Vec::len)
    }
}

/// The 27 values of `visual_shape_query`; with `zero_box`, a shape of zero sizes gets the box
/// of zeros that C++ gives it, else 0 is returned for it.
fn query(s: Shape, zero_box: bool) -> usize {
    let zero = Vec3::new(0., 0., 0.);
    let fallback = zero_box.then_some(Aabb {
        min: zero,
        max: zero,
    });
    let Some(bounds) = s.bounding_box().or(fallback) else {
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
