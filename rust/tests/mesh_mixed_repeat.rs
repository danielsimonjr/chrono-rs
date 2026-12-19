//! Compare Bullet's shared dispatcher order against mesh-mixed-repeat.sh.
//! The probes overlap one another but their family masks admit only the floor.
#[path = "common/mesh_mixed.rs"]
mod mesh_mixed;

#[test]
fn mixed_fan_preserves_interleaved_contacts_across_restore() {
    assert_eq!(
        mesh_mixed::replay(include_str!("mesh-mixed-repeat.csv"), 9),
        384
    );
}
