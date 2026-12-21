//! Initial, unforced ChBody records in a ChSystemNSC archive.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    vehicle_json::Object,
};

// Chrono emits a class version only on its first occurrence in the archive.
// The enclosing reader validates version names and numbers globally.
fn fields(o: &Object, allowed: &[&str]) -> bool {
    o.keys()
        .all(|key| key.starts_with("_version_") || allowed.contains(&key))
}

pub(super) fn vector(o: &Object) -> Option<Vec3> {
    if !fields(o, &["x", "y", "z"]) {
        return None;
    }
    let v = Vec3::new(o.number("x")?, o.number("y")?, o.number("z")?);
    v.is_finite().then_some(v)
}

fn coordinates(o: &Object) -> Option<(Vec3, Quat)> {
    let q = o.object("rot")?;
    if !fields(o, &["pos", "rot"]) || !fields(q, &["e0", "e1", "e2", "e3"]) {
        return None;
    }
    Some((
        vector(o.object("pos")?)?,
        Quat::new(
            q.number("e0")?,
            q.number("e1")?,
            q.number("e2")?,
            q.number("e3")?,
        ),
    ))
}

pub(super) fn frame(o: &Object) -> Option<Frame> {
    let (p, q) = coordinates(o)?;
    ((q.norm() - 1.).abs() <= 1e-12).then(|| Frame::new(p, q))
}

// Derivative records contain quaternion derivatives, not rotations. A
// stationary body has four zero entries here, including the scalar part.
fn stationary(o: &Object) -> bool {
    coordinates(o) == Some((Vec3::ZERO, Quat::new(0., 0., 0., 0.)))
}

fn null_reference(o: &Object) -> bool {
    fields(o, &["_reference_ID"]) && o.id("_reference_ID") == Some(0)
}

fn diagonal(o: &Object) -> Option<Vec3> {
    if !fields(o, &["rows", "columns", "data"]) || o.id("rows")? != 3 || o.id("columns")? != 3 {
        return None;
    }
    let &[xx, xy, xz, yx, yy, yz, zx, zy, zz] = o.numbers("data")? else {
        return None;
    };
    ([xy, xz, yx, yz, zx, zy] == [0.; 6]).then_some(Vec3::new(xx, yy, zz))
}

fn positive_float(o: &Object, key: &str) -> Option<f32> {
    // ChBody serializes its speed and sleep thresholds as single precision.
    let value = o.number(key)? as f32;
    (value.is_finite() && value > 0.).then_some(value)
}

pub(super) fn body(o: &Object) -> Option<Body> {
    if !fields(
        o,
        &[
            "_type",
            "_object_ID",
            "m_name",
            "m_tag",
            "ChTime",
            "visual_model",
            "cameras",
            "m_csys",
            "m_csys_dt",
            "m_csys_dtdt",
            "fixed",
            "collide",
            "limit_speed",
            "disable_gyrotorque",
            "is_sleeping",
            "allow_sleeping",
            "candidate_sleeping",
            "markers",
            "forces",
            "collision_model",
            "gyro",
            "Xforce",
            "Xtorque",
            "variables",
            "max_speed",
            "max_wvel",
            "sleep_time",
            "sleep_minspeed",
            "sleep_minwvel",
            "sleep_starttime",
        ],
    ) {
        return None;
    }

    // Names and integer tags are metadata. References use the object ID.
    o.string("m_name")?;
    o.signed("m_tag")?;
    if o.string("_type")? != "ChBody"
        || o.id("_object_ID")? == 0
        || o.number("ChTime")? != 0.
        || !null_reference(o.object("visual_model")?)
        || !null_reference(o.object("collision_model")?)
        || !o.empty_array("cameras")
        || !o.empty_array("markers")
        || !o.empty_array("forces")
    {
        return None;
    }

    for flag in [
        "collide",
        "limit_speed",
        "disable_gyrotorque",
        "is_sleeping",
        "candidate_sleeping",
    ] {
        if o.boolean(flag)? {
            return None;
        }
    }
    // System sleeping must be disabled. Body eligibility remains at the
    // standard true setting, and no sleep timer may be in progress.
    if !o.boolean("allow_sleeping")? || o.number("sleep_starttime")? != 0. {
        return None;
    }
    for key in ["sleep_time", "sleep_minspeed", "sleep_minwvel"] {
        positive_float(o, key)?;
    }
    if !stationary(o.object("m_csys_dt")?) || !stationary(o.object("m_csys_dtdt")?) {
        return None;
    }
    for key in ["gyro", "Xforce", "Xtorque"] {
        if vector(o.object(key)?)? != Vec3::ZERO {
            return None;
        }
    }

    let fixed = o.boolean("fixed")?;
    let variables = o.object("variables")?;
    if !fields(
        variables,
        &["ndof", "disabled", "offset", "mass", "inertia"],
    ) || variables.id("ndof")? != 6
        || variables.boolean("disabled")? != fixed
        || variables.id("offset")? != 0
    {
        return None;
    }
    let pose = frame(o.object("m_csys")?)?;
    let mut body = Body::new(variables.number("mass")?, pose.position).ok()?;
    body.fixed = fixed;
    body.orientation = pose.rotation;
    body.inertia = diagonal(variables.object("inertia")?)?;
    body.max_linear_speed = positive_float(o, "max_speed")?;
    body.max_angular_speed = positive_float(o, "max_wvel")?;
    body.validate().ok()?;
    Some(body)
}
