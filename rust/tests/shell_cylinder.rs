//! Motion and contact impulses of a tilted cylinder on a swept BST shell.
#[path = "common/shell_primitive.rs"]
mod shell_primitive;
use chrono_rs::{
    math::{Quat, Vec3},
    physics::Body,
    shell::Mesh,
};
use shell_primitive::{filtered_group, replay, rollback, MARGIN, SWEEP};

fn cylinder(margin: f64) -> Body {
    // Axis (4/5, 0, 3/5). Both core dimensions shrink by the rim radius.
    let z = (0.125 - margin) * (7. / 5.) + margin;
    let mut body = Body::cylinder(1., Vec3::Z * z, 0.125, 0.25).unwrap();
    body.mesh_cylinder_margin = margin;
    body.orientation = Quat::new(2., 0., 1., 0.).normalized();
    body
}

#[test]
fn tilted_cylinder_matches_chrono_and_transfers_both_impulses() {
    let body = cylinder(MARGIN);
    let (orientation, center) = (body.orientation, body.position);
    let hit = replay(
        body,
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder.csv"),
        154..162,
    );
    // Bullet's witness lies on a chord across the rounded lower rim.
    let local = orientation.conjugate().rotate(hit.point_b - center);
    let core = 0.125 - MARGIN;
    let radial = local.x.hypot(local.y) - core;
    let axial = -local.z - core;
    assert!(radial > 0. && axial > 0. && radial.hypot(axial) < MARGIN);
    assert!(hit.normal.z > 0.999 && hit.force.z > 4.);
}

#[test]
fn sharp_rim_preserves_face_and_body_ids_through_filtering() {
    let hit = filtered_group(cylinder(MARGIN), cylinder(0.), Mesh::cylinder_contacts);
    let foot = Vec3::X * (4. - 1. / 40.);
    assert!((hit.point_b - foot).norm() < 1e-10);
    assert!((hit.depth + SWEEP).abs() < 1e-10);
}

#[test]
fn last_shell_failure_rolls_back_the_cylinder() {
    rollback(cylinder(MARGIN));
}
