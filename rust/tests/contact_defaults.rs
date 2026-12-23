//! The collision defaults of ChCollisionModel that a new body takes: the suggested envelope of 0.03 m and safe
//! margin of 0.01 m (ChCollisionModel.cpp:25-26, set again by ChSystemNSC.cpp:41-42), on bodies that the crate gives
//! a shape. Closed-form checks of the C++ assignments, without a table.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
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
