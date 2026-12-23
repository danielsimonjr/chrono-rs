//! Value types of the core physics headers, independent of the live system.
use super::geometry::INPUT;
use crate::physics::object::{ObjectInfo, MAX_NAME};
use crate::physics::update_flags::UpdateFlags;
use std::cell::RefCell;

/// Operation codes of the Wasm export, in the order of the C++ operators.
fn apply(op: u32, a: UpdateFlags, b: UpdateFlags) -> Option<u8> {
    Some(match op {
        0 => (a | b).0,
        1 => (a & b).0,
        2 => (a ^ b).0,
        3 => (!a).0,
        4 => u8::from(a.has(b)),
        _ => return None,
    })
}

/// Apply an UpdateFlags operator: 0 `|`, 1 `&`, 2 `^`, 3 `~a`, 4
/// `has_flag(a, b)`. Operands are 0 to 255; anything else returns -1.
#[no_mangle]
pub extern "C" fn update_flags(op: u32, a: u32, b: u32) -> i32 {
    let (Ok(a), Ok(b)) = (u8::try_from(a), u8::try_from(b)) else {
        return -1;
    };
    apply(op, UpdateFlags(a), UpdateFlags(b)).map_or(-1, i32::from)
}

/// Most ChObj records one instance holds.
const MAX_OBJECTS: usize = 4096;

thread_local! {
    static OBJECTS: RefCell<Vec<ObjectInfo>> = const { RefCell::new(Vec::new()) };
}

fn add_object(make: impl FnOnce(&[ObjectInfo]) -> Option<ObjectInfo>) -> i32 {
    OBJECTS.with_borrow_mut(|list| {
        if list.len() >= MAX_OBJECTS {
            return -1;
        }
        let Some(object) = make(list) else { return -1 };
        list.push(object);
        list.len() as i32 - 1
    })
}

fn with_object<T>(index: usize, f: impl FnOnce(&mut ObjectInfo) -> T) -> Option<T> {
    OBJECTS.with_borrow_mut(|list| list.get_mut(index).map(f))
}

/// `ChObj()`: return the record index, or -1 once 4096 records exist.
#[no_mangle]
pub extern "C" fn object_create() -> i32 {
    add_object(|_| Some(ObjectInfo::new()))
}

/// `ChObj(const ChObj&)` of record `index`: return the new index or -1.
#[no_mangle]
pub extern "C" fn object_duplicate(index: usize) -> i32 {
    add_object(|list| list.get(index).map(ObjectInfo::duplicate))
}

/// `GetIdentifier`, or NaN for an unknown index.
#[no_mangle]
pub extern "C" fn object_identifier(index: usize) -> f64 {
    with_object(index, |o| f64::from(o.identifier())).unwrap_or(f64::NAN)
}

/// `GetTag`, or NaN for an unknown index.
#[no_mangle]
pub extern "C" fn object_tag(index: usize) -> f64 {
    with_object(index, |o| f64::from(o.tag())).unwrap_or(f64::NAN)
}

/// `SetTag`.
#[no_mangle]
pub extern "C" fn object_set_tag(index: usize, tag: i32) -> bool {
    with_object(index, |o| o.set_tag(tag)).is_some()
}

/// `GetChTime`, or NaN for an unknown index.
#[no_mangle]
pub extern "C" fn object_time(index: usize) -> f64 {
    with_object(index, |o| o.time()).unwrap_or(f64::NAN)
}

/// `ChObj::Update`: 1 when the C++ would refresh visual assets, 0 when not,
/// -1 for an unknown index, a non-finite time or flags above 255.
#[no_mangle]
pub extern "C" fn object_update(index: usize, time: f64, flags: u32) -> i32 {
    let Ok(flags) = u8::try_from(flags) else {
        return -1;
    };
    with_object(index, |o| o.update(time, UpdateFlags(flags)))
        .flatten()
        .map_or(-1, i32::from)
}

/// `SetName` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn object_set_name(index: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_NAME {
            return false;
        }
        let Ok(name) = std::str::from_utf8(bytes) else {
            return false;
        };
        with_object(index, |o| o.set_name(name)).unwrap_or(false)
    })
}

/// `GetName`: write the name to the text buffer and return its length in
/// bytes, or -1 for an unknown index.
#[no_mangle]
pub extern "C" fn object_name(index: usize) -> i32 {
    match with_object(index, |o| o.name().to_owned()) {
        Some(name) => super::mesh_io::text(name),
        None => -1,
    }
}
