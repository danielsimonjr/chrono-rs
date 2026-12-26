//! COM records shared by ChBody and ChBodyAuxRef in NSC and SMC archives.

use crate::{
    chrono_checkpoint::BodyState,
    math::{Frame, Quat, Vec3},
    physics::Body,
    quaternion_rate::QuaternionRate,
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

pub(super) fn quaternion(q: &Object) -> Option<Quat> {
    if !fields(q, &["e0", "e1", "e2", "e3"]) {
        return None;
    }
    let value = Quat::new(
        q.number("e0")?,
        q.number("e1")?,
        q.number("e2")?,
        q.number("e3")?,
    );
    value.is_finite().then_some(value)
}

pub(super) fn coordinates(o: &Object) -> Option<(Vec3, Quat)> {
    if !fields(o, &["pos", "rot"]) {
        return None;
    }
    Some((vector(o.object("pos")?)?, quaternion(o.object("rot")?)?))
}

pub(super) fn frame(o: &Object) -> Option<Frame> {
    let (p, q) = coordinates(o)?;
    ((q.norm() - 1.).abs() <= 1e-12).then(|| Frame::new(p, q))
}

pub(super) fn save_vector(o: &mut Object, v: Vec3) -> Option<()> {
    o.set_number("x", v.x)?;
    o.set_number("y", v.y)?;
    o.set_number("z", v.z)
}

pub(super) fn save_coordinates(o: &mut Object, v: Vec3, q: Quat) -> Option<()> {
    save_vector(o.object_mut("pos")?, v)?;
    let rotation = o.object_mut("rot")?;
    rotation.set_number("e0", q.w)?;
    rotation.set_number("e1", q.x)?;
    rotation.set_number("e2", q.y)?;
    rotation.set_number("e3", q.z)
}

// ChBody::ComputeGyro stores omega × (I omega) in body axes. This
// value is recomputed when advancing the body, never applied twice.
pub(super) fn gyro(body: &Body) -> Vec3 {
    let w = body.orientation.conjugate().rotate(body.angular_velocity);
    let i = body.inertia;
    w.cross(Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z))
}

/// Update only numeric leaves of the staged archive. Even the nested vectors
/// and quaternions can carry class versions used by later body records.
pub(super) fn save_motion(
    o: &mut Object,
    body: &Body,
    time: f64,
    gravity: Vec3,
    offset: u32,
    applied: &super::force::Applied,
) -> Option<()> {
    let rotation = QuaternionRate::from_parent(
        body.orientation,
        body.angular_velocity,
        body.angular_acceleration,
    )?;
    // The initial archive precedes ChBody::UpdateForces. Subsequent steps
    // include the weight of each body, including the fixed support.
    let force = if time == 0. {
        Vec3::ZERO
    } else {
        gravity * body.mass()
    };
    o.set_number("ChTime", time)?;
    save_coordinates(o.object_mut("m_csys")?, body.position, rotation.rotation())?;
    save_coordinates(o.object_mut("m_csys_dt")?, body.velocity, rotation.dt())?;
    save_coordinates(
        o.object_mut("m_csys_dtdt")?,
        body.acceleration,
        rotation.dt2(),
    )?;
    applied.save(o, time, force)?;
    save_vector(o.object_mut("gyro")?, gyro(body))?;
    o.object_mut("variables")?
        .set_number("offset", f64::from(offset))
}

// Derivative records contain quaternion derivatives, not rotations. A
// stationary body has four zero entries here, including the scalar part.
pub(super) fn stationary(o: &Object) -> bool {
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

// The mate geometry determines the allowed spin and translation. Check
// those components once link records have been read.
// EulerImplicitLinearized scatters (v_new - v_old) / dt as acceleration.
// ChFrameMoving::SetAngAccLocal writes the corresponding quaternion second
// derivative, whose radial component is -|q'|² even at constant spin.
fn restore_motion(o: &Object, body: &mut Body, orientation: Quat, initial: bool) -> Option<()> {
    let (velocity, orientation_rate) = coordinates(o.object("m_csys_dt")?)?;
    let (acceleration, second) = coordinates(o.object("m_csys_dtdt")?)?;
    let state = BodyState {
        position: body.position,
        orientation,
        velocity,
        orientation_rate,
    };
    state.apply(body)?;
    // SetAngVelParent/Local changes q' only. A fresh ChBody still has
    // zero q'' until ChSystem performs an acceleration scatter.
    if initial {
        return stationary(o.object("m_csys_dtdt")?).then_some(());
    }
    let local_second = orientation.conjugate() * second;
    let speed_sq = orientation_rate.norm().powi(2);
    let scale = 1.0_f64.max(second.norm()).max(speed_sq);
    if !scale.is_finite()
        || !local_second.is_finite()
        || (local_second.w + speed_sq).abs() > 1e-10 * scale
    {
        return None;
    }
    body.acceleration = acceleration;
    body.angular_acceleration = 2. * (second * orientation.conjugate()).vector();
    Some(())
}

/// `ArchiveInConstructor` and `ArchiveOutConstructor` of the ChBodyEasy classes (ChBodyEasy.h): the class whose members a
/// body record of class `name` holds. The constructor record of these classes is their version, and for the two hulls also
/// the mesh of the hull, which only the constructor uses: the mass, the inertia and the frames follow it in the record.
pub(super) fn base_class(name: &str) -> Option<&'static str> {
    match name {
        "ChBody"
        | "ChBodyEasyBox"
        | "ChBodyEasyClusterOfSpheres"
        | "ChBodyEasyConvexHull"
        | "ChBodyEasyCylinder"
        | "ChBodyEasyEllipsoid"
        | "ChBodyEasySphere" => Some("ChBody"),
        "ChBodyAuxRef" | "ChBodyEasyConvexHullAuxRef" | "ChBodyEasyMesh" => Some("ChBodyAuxRef"),
        _ => None,
    }
}

/// Whether the record is a body of a class derived from ChBodyAuxRef, or that class.
pub(super) fn auxiliary(o: &Object) -> bool {
    o.string("_type").and_then(base_class) == Some("ChBodyAuxRef")
}

/// The ChTriangleMeshConnected of a hull record: finite vertices and faces between them, and none of the lists that a hull
/// leaves empty. The compiled reader asks for `mesh` where the writer gives `m_mesh` (ChBodyEasy.cpp:323 and :330, :409 and
/// :416), so it fails on every archive with a hull.
fn hull_mesh(o: &Object) -> Option<()> {
    if !fields(
        o,
        &[
            "_type",
            "_object_ID",
            "ChGeometry__Type",
            "m_vertices",
            "m_normals",
            "m_UV",
            "m_colors",
            "m_face_v_indices",
            "m_face_n_indices",
            "m_face_uv_indices",
            "m_face_col_indices",
            "m_face_mat_indices",
            "m_filename",
            "m_properties_per_vertex",
            "m_properties_per_face",
        ],
    ) || o.string("_type")? != "ChTriangleMeshConnected"
        || o.string("ChGeometry__Type")? != "TRIANGLEMESH_CONNECTED"
        || o.id("_object_ID")? == 0
    {
        return None;
    }
    o.string("m_filename")?;
    for list in [
        "m_normals",
        "m_UV",
        "m_colors",
        "m_face_n_indices",
        "m_face_uv_indices",
        "m_face_col_indices",
        "m_face_mat_indices",
        "m_properties_per_vertex",
        "m_properties_per_face",
    ] {
        if !o.empty_array(list) {
            return None;
        }
    }
    let vertices = o.objects("m_vertices")?;
    vertices.iter().try_for_each(|v| vector(v).map(|_| ()))?;
    o.objects("m_face_v_indices")?.iter().try_for_each(|f| {
        let corner = |key| f.id(key).is_some_and(|i| (i as usize) < vertices.len());
        (fields(f, &["x", "y", "z"]) && ["x", "y", "z"].into_iter().all(corner)).then_some(())
    })
}

pub(super) fn body(o: &Object, time: f64) -> Option<Body> {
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
            "ref_to_com",
            "ref_to_abs",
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
            "m_mesh",
        ],
    ) {
        return None;
    }

    // Names and integer tags are metadata. References use the object ID.
    o.string("m_name")?;
    o.signed("m_tag")?;
    let class = o.string("_type")?;
    base_class(class)?;
    let auxiliary = auxiliary(o);
    let hull = matches!(class, "ChBodyEasyConvexHull" | "ChBodyEasyConvexHullAuxRef");
    if o.contains("m_mesh") != hull {
        return None;
    }
    if hull {
        hull_mesh(o.object("m_mesh")?)?;
    }
    if o.contains("ref_to_com") != auxiliary
        || o.contains("ref_to_abs") != auxiliary
        || o.id("_object_ID")? == 0
        || !time.is_finite()
        || time < 0.
        || o.number("ChTime")? != time
        || !null_reference(o.object("visual_model")?)
        || !null_reference(o.object("collision_model")?)
        || !o.empty_array("cameras")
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
    let fixed = o.boolean("fixed")?;
    if fixed && (!stationary(o.object("m_csys_dt")?) || !stationary(o.object("m_csys_dtdt")?)) {
        return None;
    }

    let variables = o.object("variables")?;
    if !fields(
        variables,
        &["ndof", "disabled", "offset", "mass", "inertia"],
    ) || variables.id("ndof")? != 6
        || variables.boolean("disabled")? != fixed
        || (variables.id("offset")? != 0 && (fixed || time == 0.))
    {
        return None;
    }
    let (position, orientation) = coordinates(o.object("m_csys")?)?;
    let mut body = Body::new(variables.number("mass")?, position).ok()?;
    body.fixed = fixed;
    if !fixed {
        restore_motion(o, &mut body, orientation, time == 0.)?;
    } else {
        if (orientation.norm() - 1.).abs() > 1e-12 {
            return None;
        }
        body.orientation = orientation.normalized();
    }
    body.inertia = diagonal(variables.object("inertia")?)?;
    body.max_linear_speed = positive_float(o, "max_speed")?;
    body.max_angular_speed = positive_float(o, "max_wvel")?;
    let saved_gyro = vector(o.object("gyro")?)?;
    let expected_gyro = gyro(&body);
    // The cache is zero before the first ChBody::Update, even with
    // nonzero initial spin. A completed step must carry the actual gyro.
    let fresh = time == 0. && saved_gyro == Vec3::ZERO;
    if !expected_gyro.norm().is_finite()
        || (!fresh && (saved_gyro - expected_gyro).norm() > 1e-12 * expected_gyro.norm().max(1.))
    {
        return None;
    }
    body.validate().ok()?;
    Some(body)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tilted_rotor_preserves_world_rates_and_nested_versions() {
        let doc = Object::parse_archive(include_str!("../../tests/core-archive-1.json")).unwrap();
        let assembly = doc.object("sys").unwrap().object("assembly").unwrap();
        let mut record = assembly.objects("bodies").unwrap()[0].clone();
        let gravity = -9.8 * Vec3::Y;
        let mut rotor = body(&record, 0.).unwrap();
        // The fixture's local Z axis points along world X.
        rotor.angular_velocity = 2. * Vec3::X;
        rotor.angular_acceleration = -4. * Vec3::X;
        save_motion(&mut record, &rotor, 0.25, gravity, 6, &Default::default()).unwrap();
        let text = record.to_archive().unwrap();
        let saved = Object::parse_archive(&text).unwrap();
        let pose = saved.object("m_csys").unwrap();
        assert_eq!(
            pose.object("rot")
                .unwrap()
                .id("_version_N6chrono12ChQuaternionIdEE"),
            Some(0)
        );
        assert_eq!(saved.object("variables").unwrap().id("offset"), Some(6));
        let restored = body(&saved, 0.25).unwrap();
        assert_eq!(
            coordinates(pose).unwrap(),
            (rotor.position, rotor.orientation)
        );
        assert!((restored.angular_velocity - rotor.angular_velocity).norm() < 1e-14);
        assert!((restored.angular_acceleration - rotor.angular_acceleration).norm() < 1e-14);
    }
}
