//! Motion and contact impulses of a tilted, rounded box on a swept BST shell.
#[path = "common/shell_primitive.rs"]
mod shell_primitive;
use chrono_rs::{
    math::{Quat, Vec3},
    physics::Body,
    shell::Mesh,
};
use shell_primitive::{filtered_group, replay, rollback, MARGIN, SWEEP};

fn tilted_box(margin: f64) -> Body {
    // The tilted core corner has a vertical support of 5/3 of its half length.
    let z = (0.125 - margin) * (5. / 3.) + margin;
    let mut body = Body::cuboid(1., Vec3::Z * z, Vec3::new(0.25, 0.25, 0.25)).unwrap();
    body.mesh_box_margin = margin;
    body.orientation = Quat::new(2., 1., 1., 0.).normalized();
    body
}

#[test]
fn tilted_box_matches_chrono_and_transfers_linear_and_angular_impulses() {
    let hit = replay(
        tilted_box(MARGIN),
        Mesh::box_contacts,
        include_str!("shell-box.csv"),
        145..153,
    );
    let foot = (Vec3::Y - Vec3::X) * (5. / 128.);
    assert!((hit.point_b - foot).norm() < 2e-8);
    assert!((hit.point_a - foot - SWEEP * Vec3::Z).norm() < 2e-8);
    assert_eq!(hit.normal, Vec3::Z);
    assert_eq!(hit.depth, -SWEEP);
    assert_eq!(hit.force, Vec3::new(-1.125, 0., 4.125));
}

#[test]
fn box_filtering_preserves_face_and_body_ids_in_group_steps() {
    let hit = filtered_group(tilted_box(MARGIN), tilted_box(0.), Mesh::box_contacts);
    let foot = Vec3::new(4. - 1. / 24., 1. / 24., 0.);
    assert!((hit.point_b - foot).norm() < 1e-12);
    assert!((hit.depth + SWEEP).abs() < 1e-12);
}

#[test]
fn last_shell_failure_rolls_back_the_box() {
    rollback(tilted_box(MARGIN));
}
