//! `ChGeometry` calls on one geometry of any class. Text uses the byte input
//! of `input_buffer` and is returned in the same buffer.
use super::collision_shape::from_input;
use super::geometry::{DATA, INPUT};
use crate::{
    geometry::{AnyGeometry, GEOMETRY_CLASSES},
    math::Vec3,
};
use std::cell::{Cell, RefCell};

thread_local! {
    static VALUE: RefCell<Option<AnyGeometry>> = const { RefCell::new(None) };
    static QUIRKS: Cell<bool> = const { Cell::new(false) };
}

/// Off by default. On, the state and `any_geometry_evaluate` give the
/// compiled results where C++ contradicts its documentation: the bounding box
/// of a triangle soup and the point of a box.
#[no_mangle]
pub extern "C" fn any_geometry_set_compiled_quirks(on: bool) {
    QUIRKS.set(on);
}

fn set(value: Option<AnyGeometry>) -> bool {
    let ok = value.is_some();
    if ok {
        VALUE.set(value);
    }
    ok
}

/// The default constructor of class `class`, an index into
/// `GEOMETRY_CLASSES`. False, with the previous geometry kept, past the end.
#[no_mangle]
pub extern "C" fn any_geometry_new_empty(class: u32) -> bool {
    set(GEOMETRY_CLASSES
        .get(class as usize)
        .and_then(|c| AnyGeometry::empty(c)))
}

/// The geometry of the collision shape that `collision_shape_new` builds
/// from DATA for shape type `kind`. False, with the previous geometry kept,
/// for invalid input or a shape type without a geometry class.
#[no_mangle]
pub extern "C" fn any_geometry_new_shape(kind: u32) -> bool {
    set(from_input(kind, -1, false).and_then(|shape| shape.any_geometry()))
}

/// Read an archive from the byte input. False, with the previous geometry
/// kept, for text that `AnyGeometry::from_archive` rejects.
#[no_mangle]
pub extern "C" fn any_geometry_new_archive() -> bool {
    set(INPUT.with_borrow(|b| AnyGeometry::from_archive(std::str::from_utf8(b).ok()?)))
}

/// `ChGeometry::Update`. False without a geometry.
#[no_mangle]
pub extern "C" fn any_geometry_update() -> bool {
    VALUE.with_borrow_mut(|value| value.as_mut().map(AnyGeometry::update).is_some())
}

/// 15 values, or 0 without a geometry: class index, type code, manifold
/// dimension, IsClosed of a line, IsClosedU, V, W, complexity (each -1 where
/// the class has no such call), bounding box min and max, and the bounding
/// sphere radius (NaN for the inverted default box).
#[no_mangle]
pub extern "C" fn any_geometry_state() -> usize {
    VALUE.with_borrow(|value| {
        let Some(g) = value else {
            return 0;
        };
        let class = GEOMETRY_CLASSES.iter().position(|&c| c == g.class_name());
        let flag = |b: Option<bool>| b.map_or(-1., |b| f64::from(u8::from(b)));
        let quirks = QUIRKS.get();
        let b = g.bounding_box_quirks(quirks);
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                class.map_or(-1., |i| i as f64),
                f64::from(g.kind().code()),
                f64::from(g.manifold_dimension()),
                flag(g.is_closed()),
            ]);
            out.extend(g.is_periodic().map(flag));
            out.push(g.complexity().map_or(-1., |n| n as f64));
            out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
            out.push(g.bounding_radius_quirks(quirks).unwrap_or(f64::NAN));
            out.len()
        })
    })
}

/// The point at normalized parameters, or 0 where there is none.
#[no_mangle]
pub extern "C" fn any_geometry_evaluate(u: f64, v: f64, w: f64) -> usize {
    VALUE.with_borrow(|value| {
        let uvw = Vec3::new(u, v, w);
        let point = value
            .as_ref()
            .and_then(|g| g.evaluate_quirks(uvw, QUIRKS.get()));
        point.map_or(0, |p| {
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([p.x, p.y, p.z]);
                out.len()
            })
        })
    })
}

/// Write the archive to the byte buffer. Returns its length, or 0 for a class
/// without an archive here.
#[no_mangle]
pub extern "C" fn any_geometry_archive() -> usize {
    output(VALUE.with_borrow(|value| value.as_ref()?.to_archive()))
}

/// Put text into the byte buffer. Returns its length, or 0 without text.
pub(super) fn output(text: Option<String>) -> usize {
    text.map_or(0, |text| {
        let len = text.len();
        INPUT.set(text.into_bytes());
        len
    })
}
