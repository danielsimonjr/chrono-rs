//! Replay mixed-scene Chrono_core contacts with mutual probe collisions enabled.
#[path = "common/mesh_mixed.rs"]
mod mesh_mixed;
use mesh_mixed::Probe::{Box, Cylinder};

#[test]
fn direct_contacts_share_dispatcher_slots_with_fan_across_restore() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-direct.csv"), 11, [Box, Cylinder]),
        570
    );
}

#[test]
fn jumps_can_retain_a_side_witness_until_the_proxy_is_released() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-jump.csv"), 5, [Box, Cylinder]),
        228
    );
}

#[test]
fn two_boxes_share_dispatcher_slots_with_fan_across_restore() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-boxes.csv"), 11, [Box, Box]),
        1332
    );
}

#[test]
fn two_cylinders_share_dispatcher_slots_with_fan_across_restore() {
    assert_eq!(
        mesh_mixed::replay(
            include_str!("mesh-mixed-cylinders.csv"),
            11,
            [Cylinder, Cylinder]
        ),
        1074
    );
}

#[test]
fn scalar_box_cylinder_faces_are_optional_and_checkpointed() {
    use chrono_rs::{
        joints::Solver,
        math::Vec3,
        physics::{Body, System},
    };

    // Call 6 of mesh-mixed-direct.csv, without the fan. The overlap of the
    // cylindrical side with the box face is exactly 1/256 m.
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorweinContact;
    let mut face = Body::cuboid(
        2.,
        Vec3::new(0.75, 0.5, 0.1875 + 15. / 512.),
        Vec3::new(0.5, 0.25, 0.375),
    )
    .unwrap();
    let mut wheel = Body::cylinder(
        2.,
        Vec3::new(0.31640625, 0.5, 0.25 + 15. / 512.),
        0.1875,
        0.5,
    )
    .unwrap();
    face.mesh_box_margin = 1. / 128.;
    wheel.mesh_cylinder_margin = 1. / 128.;
    for mut body in [face, wheel] {
        body.collision_envelope = 0.;
        world.add_body(body);
    }
    assert!(!world.box_cylinder_faces());
    let original = world.checkpoint().unwrap();
    world.stage_contacts().unwrap();
    assert!(!world.set_box_cylinder_faces(true));
    assert_eq!(
        world.staged_contacts().unwrap()[0].contact.depth,
        -0.0038329369854182005
    );
    assert!(world.set_box_cylinder_faces(true));
    let saved = world.checkpoint().unwrap();
    assert_eq!(saved.len(), original.len() + 4);
    let mut resumed = System::from_checkpoint(&saved).unwrap();
    assert!(resumed.box_cylinder_faces());
    assert_eq!(resumed.contacts().unwrap()[0].contact.depth, -1. / 256.);
    assert!(resumed.set_box_cylinder_faces(false));
    assert_eq!(resumed.checkpoint().unwrap(), original);
}
