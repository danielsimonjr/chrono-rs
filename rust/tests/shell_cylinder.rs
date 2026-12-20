//! Motion and contact impulses of cylinders and capsules on a swept BST shell.
#[path = "common/shell_panel.rs"]
mod shell_panel;
#[path = "common/shell_primitive.rs"]
mod shell_primitive;
use chrono_rs::{
    math::{Quat, Vec3},
    physics::Body,
    shell::Mesh,
};
use shell_panel::{replay_bending_panel, replay_panel};
use shell_primitive::{filtered_group, replay, replay_with_witnesses, rollback, MARGIN, SWEEP};

const CORE: f64 = 0.125 - MARGIN;

fn cylinder(margin: f64) -> Body {
    // Axis (4/5, 0, 3/5). Both core dimensions shrink by the rim radius.
    let z = (0.125 - margin) * (7. / 5.) + margin;
    let mut body = Body::cylinder(1., Vec3::Z * z, 0.125, 0.25).unwrap();
    body.mesh_cylinder_margin = margin;
    body.orientation = Quat::new(2., 0., 1., 0.).normalized();
    body
}

fn aligned_cylinder(orientation: Quat) -> Body {
    let mut body = cylinder(MARGIN);
    body.position.z = 0.125;
    body.orientation = orientation;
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
    let radial = local.x.hypot(local.y) - CORE;
    let axial = -local.z - CORE;
    assert!(radial > 0. && axial > 0. && radial.hypot(axial) < MARGIN);
    assert!(hit.normal.z > 0.999 && hit.force.z > 4.);
}

#[test]
fn upright_cylinder_keeps_the_witness_on_the_bottom_cap() {
    replay_with_witnesses(
        aligned_cylinder(Quat::IDENTITY),
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-cap.csv"),
        160..168,
        6e-9,
        |step, p| {
            let radius = p.x.hypot(p.y);
            assert!((p.z + 0.125).abs() < 3e-8 && radius < CORE, "step {step}");
            // The support point moves out and back without reaching the rim.
            match step {
                8 | 11 => assert!(radius < 0.03),
                9 | 10 => assert!(radius > 0.1),
                _ => {}
            }
        },
    );
}

#[test]
fn tipping_cylinder_crosses_the_cap_and_reaches_the_opposite_rim() {
    let mut body = aligned_cylinder(Quat::IDENTITY);
    body.angular_velocity = Vec3::Y;
    replay_with_witnesses(
        body,
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-tip.csv"),
        154..162,
        6e-9,
        |step, p| {
            // The first rim carries load. The opposite rim is reached after unloading.
            let rim = matches!(step, 4..=133 | 156..=159);
            assert!(p.z < -CORE, "step {step}");
            assert_eq!(p.x.hypot(p.y) > CORE, rim, "step {step}");
            assert_eq!(p.x < 0., step >= 145, "step {step}");
        },
    );
}

#[test]
fn horizontal_cylinder_alternates_between_the_barrel_and_both_rims() {
    let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
    replay_with_witnesses(
        aligned_cylinder(rotation),
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-side.csv"),
        160..168,
        6e-9,
        |step, p| {
            assert!((p.x.hypot(p.y) - 0.125).abs() < 3.2e-5, "step {step}");
            // The last unloaded witness is on the opposite rim.
            let lower = matches!(
                step,
                12 | 14 | 29..=30 | 42..=43 | 59..=61 | 84..=86 | 109..=110
            );
            assert_eq!(p.z < -CORE, lower, "step {step}");
            assert_eq!(p.z > CORE, step == 167, "step {step}");
        },
    );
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

fn horizontal_cylinder() -> Body {
    aligned_cylinder(Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2))
}

#[test]
fn upright_capsule_crosses_the_shared_edge_of_a_bending_panel() {
    let count = replay_bending_panel(
        include_str!("shell-capsule-seam.csv"),
        Body::capsule(1., Vec3::Z * 0.25, 0.125, 0.25).unwrap(),
        [(-1. / 64., 0., 0.25)],
        [[108, 108]],
    );
    // Both faces retain unloaded witnesses for eight more steps.
    assert_eq!(count, 2 * 116);
}

#[test]
fn horizontal_cylinder_loads_both_faces_of_a_bending_panel() {
    let count = replay_bending_panel(
        include_str!("shell-cylinder-pair.csv"),
        horizontal_cylinder(),
        [(0., 0., 0.25)],
        [[109, 108]],
    );
    assert_eq!(count, 233);
}

#[test]
fn two_cylinders_transfer_impulses_to_both_faces_of_one_panel() {
    let count = replay_bending_panel(
        include_str!("shell-cylinder-two.csv"),
        horizontal_cylinder(),
        [(-0.25, -0.25, 0.25), (0.25, 0.25, -0.25)],
        [[106, 105], [105, 106]],
    );
    assert_eq!(count, 454);
}

#[test]
fn colliding_cylinders_exchange_impulses_while_loading_the_panel() {
    let x = 17. / 128.;
    let y = 14. / 128.;
    let counts = replay_panel(
        include_str!("shell-cylinder-impact.csv"),
        horizontal_cylinder(),
        [(-x, -y, 0.25), (x, y, -0.25)],
        [[106, 105], [105, 106]],
        true,
    );
    // Four initial shell contacts, plus a persistent cylinder pair from steps 38 to 139.
    assert_eq!(counts, (454, 268));
}
