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
