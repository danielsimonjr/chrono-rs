//! `ChCollisionModel`: a table of up to 64 models in one instance, so that
//! `AddShapes` can copy from one into another. Shapes are built as in
//! `collision_shape_new`; frames are a position and a unit quaternion
//! (w, x, y, z). The stored shape data of all models is limited to 2^22
//! numbers (32 MiB). `collision_model_state` writes 19 values: shape count,
//! family, family group, family mask, envelope, safe margin, contactable
//! (-1 none), local bounding box min and max, non-local bounding box min and
//! max. `collision_model_shape` writes the frame of one shape instance (7
//! values) followed by the `collision_shape_state` values of its shape.
use super::any_geometry::output;
use super::collision_shape::{from_input, material, write_state};
use super::geometry::{DATA, INPUT};
use crate::collision::{CollisionModel, CollisionShapeInstance, ModelDefaults};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::contact_material::ContactMethod;
use std::cell::{Cell, RefCell};

const MAX_MODELS: usize = 64;
const BUDGET: usize = 1 << 22;
/// Fixed cost of one shape instance, in numbers.
const SHAPE_COST: usize = 32;

thread_local! {
    // Each model with the budget its shapes use.
    static MODELS: RefCell<Vec<(CollisionModel, usize)>> = const { RefCell::new(Vec::new()) };
    static USED: Cell<usize> = const { Cell::new(0) };
    static DEFAULTS: Cell<ModelDefaults> = Cell::default();
}

fn frame(x: f64, y: f64, z: f64, w: f64, i: f64, j: f64, k: f64) -> Option<Frame> {
    let q = Quat::new(w, i, j, k);
    let unit = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.).abs() <= 1e-12;
    let position = Vec3::new(x, y, z);
    (position.is_finite() && unit).then(|| Frame::new(position, q))
}

fn with_model<T>(index: u32, f: impl FnOnce(&mut CollisionModel, &mut usize) -> T) -> Option<T> {
    MODELS.with_borrow_mut(|models| models.get_mut(index as usize).map(|(m, cost)| f(m, cost)))
}

/// Replace the contact shapes of body `body` by those of model `index`, as [crate::physics::Body::set_collision_model]:
/// the family, the mask and the envelope come from the model, the material and the mass stay. The body keeps a copy.
/// False, unchanged, for an unknown body or model or a model that the function refuses.
#[no_mangle]
pub extern "C" fn body_set_collision_model(body: usize, index: u32) -> bool {
    with_model(index, |model, _| {
        super::WORLD.with_borrow_mut(|w| {
            w.body_mut(body)
                .is_some_and(|b| b.set_collision_model(model))
        })
    })
    .unwrap_or(false)
}

/// The frame and shape state of shape `shape` of body `body`, as [collision_model_shape] writes them. Returns the
/// length, or 0 when either does not exist.
#[no_mangle]
pub extern "C" fn body_collision_shape(body: usize, shape: u32) -> usize {
    let model = super::WORLD.with_borrow(|w| w.contactable(body)?.collision_model());
    write_instance(
        model
            .as_ref()
            .and_then(|m| m.shape_instance(shape as usize)),
    )
}

fn reserve(cost: usize) -> bool {
    let used = USED.get();
    let ok = used.checked_add(cost).is_some_and(|total| total <= BUDGET);
    if ok {
        USED.set(used + cost);
    }
    ok
}

/// Change what new models start with: kind 0 the suggested envelope, 1 the
/// suggested safe margin (meters), 2 both as a new ChSystemNSC sets them, 3
/// as a new ChSystemSMC (`value` is not read). False, unchanged, for
/// another kind or an invalid value.
#[no_mangle]
pub extern "C" fn collision_model_set_default(kind: u32, value: f64) -> bool {
    let mut pair = DEFAULTS.get();
    let ok = match kind {
        0 => pair.set_envelope(value),
        1 => pair.set_margin(value),
        2 | 3 => {
            let method = [ContactMethod::Nsc, ContactMethod::Smc][kind as usize - 2];
            pair = ModelDefaults::for_system(method);
            true
        }
        _ => false,
    };
    if ok {
        DEFAULTS.set(pair);
    }
    ok
}

/// The suggested safe margin (`margin`) or envelope of new models, meters.
#[no_mangle]
pub extern "C" fn collision_model_default(margin: bool) -> f64 {
    let pair = DEFAULTS.get();
    if margin {
        pair.margin()
    } else {
        pair.envelope()
    }
}

/// `ChCollisionModel()`: the index of a new model, or -1 past 64 models.
#[no_mangle]
pub extern "C" fn collision_model_new() -> i32 {
    MODELS.with_borrow_mut(|models| {
        if models.len() >= MAX_MODELS {
            return -1;
        }
        models.push((DEFAULTS.get().model(), 0));
        models.len() as i32 - 1
    })
}

/// `ChCollisionModel(other)`: the index of a copy of model `index`, or -1.
#[no_mangle]
pub extern "C" fn collision_model_copy(index: u32) -> i32 {
    MODELS.with_borrow_mut(|models| {
        let Some((model, cost)) = models.get(index as usize) else {
            return -1;
        };
        if models.len() >= MAX_MODELS || !reserve(*cost) {
            return -1;
        }
        let copy = (model.copied(), *cost);
        models.push(copy);
        models.len() as i32 - 1
    })
}

/// The index of a new model read from the archive in the byte input, or -1
/// for text that `CollisionModel::from_archive` rejects, past 64 models or
/// past the budget. The text length bounds the stored numbers.
#[no_mangle]
pub extern "C" fn collision_model_new_archive() -> i32 {
    let (cost, model) = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok();
        (b.len() / 2, text.and_then(CollisionModel::from_archive))
    });
    MODELS.with_borrow_mut(|models| {
        let Some(model) = model else {
            return -1;
        };
        if models.len() >= MAX_MODELS || !reserve(cost) {
            return -1;
        }
        models.push((model, cost));
        models.len() as i32 - 1
    })
}

/// Write the archive of a model to the byte buffer. Returns its length, or 0
/// for an unknown model or one that cannot be written.
#[no_mangle]
pub extern "C" fn collision_model_archive(index: u32, compiled_quirks: bool) -> usize {
    output(with_model(index, |m, _| m.to_archive(compiled_quirks)).flatten())
}

/// Remove every model.
#[no_mangle]
pub extern "C" fn collision_model_reset() {
    MODELS.with_borrow_mut(Vec::clear);
    USED.set(0);
}

/// `Clear`. False for an unknown model.
#[no_mangle]
pub extern "C" fn collision_model_clear(index: u32) -> bool {
    with_model(index, |m, cost| {
        m.clear();
        USED.set(USED.get() - *cost);
        *cost = 0;
    })
    .is_some()
}

/// `AddShape`: a shape built as `collision_shape_new(kind, material, empty)`
/// builds it, placed by the frame. False, unchanged, for invalid input or
/// past the budget.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn collision_model_add_shape(
    index: u32,
    kind: u32,
    material: i32,
    empty: bool,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    let Some(frame) = frame(x, y, z, w, i, j, k) else {
        return false;
    };
    let cost = SHAPE_COST + if empty { 0 } else { DATA.with_borrow(Vec::len) };
    let Some(shape) = from_input(kind, material, empty) else {
        return false;
    };
    with_model(index, |m, used| {
        if !reserve(cost) {
            return false;
        }
        let added = m.add_shape(shape, frame);
        *used += cost;
        added
    })
    .unwrap_or(false)
}

/// `AddCylinder` from `p1` to `p2`. False, unchanged, for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn collision_model_add_cylinder(
    index: u32,
    material_code: i32,
    radius: f64,
    x1: f64,
    y1: f64,
    z1: f64,
    x2: f64,
    y2: f64,
    z2: f64,
) -> bool {
    let Some(material) = material(material_code) else {
        return false;
    };
    with_model(index, |m, used| {
        if USED.get() + SHAPE_COST > BUDGET {
            return false;
        }
        let added = m.add_cylinder(
            material,
            radius,
            Vec3::new(x1, y1, z1),
            Vec3::new(x2, y2, z2),
        );
        if added {
            reserve(SHAPE_COST);
            *used += SHAPE_COST;
        }
        added
    })
    .unwrap_or(false)
}

/// `AddShapes`: every shape of model `other`, placed by the frame. False,
/// unchanged, for invalid input or past the budget.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn collision_model_add_shapes(
    index: u32,
    other: u32,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    let Some(frame) = frame(x, y, z, w, i, j, k) else {
        return false;
    };
    let Some((source, cost)) =
        MODELS.with_borrow(|models| models.get(other as usize).map(|(m, c)| (m.copied(), *c)))
    else {
        return false;
    };
    with_model(index, |m, used| {
        if !reserve(cost) {
            return false;
        }
        let ok = m.add_shapes(&source, frame);
        if ok {
            *used += cost;
        } else {
            USED.set(USED.get() - cost);
        }
        ok
    })
    .unwrap_or(false)
}

/// `SetFamily`. False, unchanged, outside 0..15 or for an unknown model.
#[no_mangle]
pub extern "C" fn collision_model_set_family(index: u32, family: i32) -> bool {
    with_model(index, |m, _| m.set_family(family)).unwrap_or(false)
}

/// `AllowCollisionsWith` (`allow` true) or `DisallowCollisionsWith`.
#[no_mangle]
pub extern "C" fn collision_model_allow(index: u32, family: i32, allow: bool) -> bool {
    with_model(index, |m, _| {
        if allow {
            m.allow_collisions_with(family)
        } else {
            m.disallow_collisions_with(family)
        }
    })
    .unwrap_or(false)
}

/// `CollidesWith`: 1 or 0, or -1 outside 0..15 or for an unknown model.
#[no_mangle]
pub extern "C" fn collision_model_collides_with(index: u32, family: i32) -> i32 {
    with_model(index, |m, _| m.collides_with(family))
        .flatten()
        .map_or(-1, i32::from)
}

/// `SetFamilyGroup` (`mask` false) or `SetFamilyMask`.
#[no_mangle]
pub extern "C" fn collision_model_set_family_bits(index: u32, value: i32, mask: bool) -> bool {
    let Ok(value) = i16::try_from(value) else {
        return false;
    };
    with_model(index, |m, _| {
        if mask {
            m.set_family_mask(value)
        } else {
            m.set_family_group(value)
        }
    })
    .unwrap_or(false)
}

/// `SetEnvelope` (`margin` false) or `SetSafeMargin`, stored as float.
#[no_mangle]
pub extern "C" fn collision_model_set_layer(index: u32, value: f64, margin: bool) -> bool {
    let single = value as f32;
    if !single.is_finite() {
        return false;
    }
    with_model(index, |m, _| {
        if margin {
            m.set_safe_margin(single)
        } else {
            m.set_envelope(single)
        }
    })
    .unwrap_or(false)
}

/// `SetContactable`: an index, or -1 for none.
#[no_mangle]
pub extern "C" fn collision_model_set_contactable(index: u32, contactable: f64) -> bool {
    let value = if contactable == -1. {
        None
    } else if contactable.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&contactable) {
        Some(contactable as usize)
    } else {
        return false;
    };
    with_model(index, |m, _| m.set_contactable(value)).is_some()
}

/// `SetAllShapesMaterial` with a default material of method code 0 (NSC) or
/// 1 (SMC).
#[no_mangle]
pub extern "C" fn collision_model_set_all_shapes_material(index: u32, method: i32) -> bool {
    let Some(Some(material)) = (method >= 0).then(|| material(method)).flatten() else {
        return false;
    };
    with_model(index, |m, _| m.set_all_shapes_material(material)).unwrap_or(false)
}

/// The model's state (19 values), or 0 for an unknown model.
#[no_mangle]
pub extern "C" fn collision_model_state(index: u32) -> usize {
    MODELS.with_borrow(|models| {
        let Some((m, _)) = models.get(index as usize) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            write_model(m, out);
            out.len()
        })
    })
}

/// Append the 19 values of `collision_model_state`.
pub(super) fn write_model(m: &CollisionModel, out: &mut Vec<f64>) {
    out.extend([
        m.num_shapes() as f64,
        f64::from(m.family()),
        f64::from(m.family_group()),
        f64::from(m.family_mask()),
        f64::from(m.envelope()),
        f64::from(m.safe_margin()),
        m.contactable().map_or(-1., |c| c as f64),
    ]);
    for local in [true, false] {
        let b = m.bounding_box(local);
        out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
    }
}

/// `GetShapeInstance`: the frame and shape state of shape `shape` of model
/// `index`, or 0 when either does not exist.
#[no_mangle]
pub extern "C" fn collision_model_shape(index: u32, shape: u32) -> usize {
    MODELS.with_borrow(|models| {
        let model = models.get(index as usize);
        write_instance(model.and_then(|(m, _)| m.shape_instance(shape as usize)))
    })
}

fn write_instance(instance: Option<&CollisionShapeInstance>) -> usize {
    instance.map_or(0, |si| {
        DATA.with_borrow_mut(|out| {
            out.clear();
            let (p, q) = (si.frame.position, si.frame.rotation);
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            write_state(&si.shape, out);
            out.len()
        })
    })
}
