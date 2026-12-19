//! Replay mesh-mixed-direct.sh with mutual box-cylinder contacts enabled.
#[path = "common/mesh_mixed.rs"]
mod mesh_mixed;

#[test]
fn direct_contacts_share_dispatcher_slots_with_fan_across_restore() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-direct.csv"), 11),
        570
    );
}

#[test]
fn jumps_can_retain_a_side_witness_until_the_proxy_is_released() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-jump.csv"), 5),
        228
    );
}
