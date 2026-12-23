//! The collision defaults of ChCollisionModel that a new body takes: the suggested envelope of 0.03 m and safe
//! margin of 0.01 m (ChCollisionModel.cpp:25-26, set again by ChSystemNSC.cpp:41-42), on bodies that the crate gives
//! a shape. Closed-form checks of the C++ assignments, without a table.
use chrono_rs::{
    math::Vec3,
    physics::{Body, MeshContactMode, System},
    wheel::{RigidTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const CYLINDER: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidTire.json");

/// ChRigidTire::Initialize adds a ChCollisionShapeCylinder to the spindle, whose collision model has the suggested
/// margin of 0.01 m: ChCollisionModelBullet::Populate rounds the cylinder by it (ChCollisionModelBullet.cpp:147).
#[test]
fn mounted_rigid_tire_cylinder_takes_the_suggested_margin() {
    let (tire, mesh) = RigidTire::from_json(CYLINDER, |_| None).unwrap();
    assert!(mesh.is_none());
    for offset in [0., 0.1] {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_spring_damper();
        let spindle = world.add_body(Body::new(10., Vec3::new(0., 0., 1.)).unwrap());
        let rim = WheelSpec::from_json(WHEEL).unwrap();
        world
            .add_rigid_wheel(spindle, rim, offset, tire.clone(), None)
            .unwrap();
        let body = world.body(spindle).unwrap();
        assert!(body.cylinder.is_some());
        assert_eq!(
            body.mesh_cylinder_margin,
            Body::SAFE_MARGIN,
            "offset {offset}"
        );
        assert_eq!(body.collision_envelope, Body::NSC_ENVELOPE);
    }
}

/// A checkpoint written before the defaults changed: a sphere of radius 0.5 m at 1 m and a fixed box 2 x 2 x 0.5 m,
/// in the automatic mesh mode, with no envelope or margin records. The write path has not changed, so these bytes
/// are also what the current writer gives for those settings.
const LEGACY: &str = concat!(
    "4348525301000000524947440000000000000000000000000000000000000000000000001f85eb51b89e23c000000000",
    "0088c340000000000000244000000000000000009a9999999999c93f0002000000000000000000f03f00000000000000",
    "000000000000000000000000000000f03f000000000000000000000000000000000000000000000000000000000000f0",
    "3f0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
    "00000000000000f03f000000000000f03f000000000000f03f00000000000000e03f0000000000000000000000000000",
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000400000000000",
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
    "00f03f000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
    "000000abaaaaaaaaaae63fabaaaaaaaaaae63f555555555555f53f010000000000000000010000000000000040000000",
    "0000000040000000000000e03f0000000000000000000000000000000000000000000000000000000000000000000000",
    "000000000000000000000000000000000000000000000000000000000057f5f184",
);

fn legacy_bytes() -> Vec<u8> {
    (0..LEGACY.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&LEGACY[i..i + 2], 16).unwrap())
        .collect()
}

/// Absent records keep their old meaning: the automatic mode, no envelope and no rounding, not the new defaults.
#[test]
fn legacy_checkpoints_restore_the_automatic_mode_without_envelope_or_margin() {
    let bytes = legacy_bytes();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.mesh_contact_mode, MeshContactMode::Auto);
    for body in restored.bodies() {
        assert_eq!(body.collision_envelope, 0.);
        assert_eq!(body.mesh_box_margin, 0.);
        assert_eq!(body.mesh_cylinder_margin, 0.);
    }
    assert_eq!(restored.checkpoint().unwrap(), bytes);
    // The same scene built with the new defaults writes the mode and both records, and restores them.
    let mut current = System::new(Vec3::new(0., 0., -9.81));
    current.set_spring_damper();
    let mut sphere = Body::new(1., Vec3::new(0., 0., 1.)).unwrap();
    sphere.radius = 0.5;
    current.add_body(sphere);
    let mut plate = Body::cuboid(2., Vec3::ZERO, Vec3::new(2., 2., 0.5)).unwrap();
    plate.fixed = true;
    current.add_body(plate);
    let saved = current.checkpoint().unwrap();
    assert_ne!(saved, bytes);
    let again = System::from_checkpoint(&saved).unwrap();
    assert_eq!(again.mesh_contact_mode, MeshContactMode::Scalar);
    assert_eq!(again.bodies()[0].collision_envelope, Body::NSC_ENVELOPE);
    assert_eq!(again.bodies()[1].mesh_box_margin, Body::SAFE_MARGIN);
    // A restored legacy scene steps as the scene built with the old settings.
    let mut old = System::new(Vec3::new(0., 0., -9.81));
    old.set_spring_damper();
    old.mesh_contact_mode = MeshContactMode::Auto;
    for mut body in current.bodies().to_vec() {
        body.collision_envelope = 0.;
        body.mesh_box_margin = 0.;
        old.add_body(body);
    }
    for _ in 0..50 {
        restored.step(0.01).unwrap();
        old.step(0.01).unwrap();
    }
    assert_eq!(restored.bodies()[0].position, old.bodies()[0].position);
}

/// SetSafeMargin takes a non-negative value; the port rejects a negative or non-finite one and keeps the body.
#[test]
fn safe_margin_rejects_negative_and_non_finite_values_unchanged() {
    let shapes = [
        Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 2., 3.)).unwrap(),
        Body::cylinder(1., Vec3::ZERO, 0.5, 2.).unwrap(),
    ];
    for shape in shapes {
        for bad in [-1e-9, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut body = shape.clone();
            assert!(!body.set_safe_margin(bad), "{bad}");
            let fields = |b: &Body| {
                (
                    b.mesh_box_margin,
                    b.mesh_cylinder_margin,
                    b.collision_envelope,
                )
            };
            assert_eq!(fields(&body), fields(&shape));
        }
        let mut body = shape.clone();
        assert!(body.set_safe_margin(0.));
        assert_eq!((body.mesh_box_margin, body.mesh_cylinder_margin), (0., 0.));
    }
}

/// The clamps of ChCollisionModelBullet::Populate for shapes whose half extent is not above the suggested margin:
/// a tenth of the shortest box side (:137), a fifth of the smaller of cylinder radius and half-height (:147).
#[test]
fn small_shapes_take_the_clamped_rounding() {
    let thin = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 1., 0.02)).unwrap();
    assert_eq!(thin.mesh_box_margin, 0.1 * 0.02);
    let edge = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 1., 0.021)).unwrap();
    assert_eq!(edge.mesh_box_margin, Body::SAFE_MARGIN);
    let disk = Body::cylinder(1., Vec3::ZERO, 0.5, 0.01).unwrap();
    assert_eq!(disk.mesh_cylinder_margin, 0.2 * 0.005);
    let needle = Body::cylinder(1., Vec3::ZERO, 0.01, 2.).unwrap();
    assert_eq!(needle.mesh_cylinder_margin, 0.2 * 0.01);
    for body in [thin, edge, disk, needle] {
        assert_eq!(body.collision_envelope, Body::NSC_ENVELOPE);
    }
}
