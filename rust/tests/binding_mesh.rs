//! Exercise ownership and error paths used by the two foreign language clients.
#![cfg(not(target_arch = "wasm32"))]

use chrono_rs::native::*;

fn triangle() -> u32 {
    let draft = chrono_rs_mesh_begin();
    assert_ne!(draft, 0);
    assert_eq!(chrono_rs_vertex(draft, f64::MAX, 0., 0.), 0);
    for (x, y) in [(0., 0.), (1., 0.), (0., 1.)] {
        assert_eq!(chrono_rs_vertex(draft, x, y, 0.), 1);
    }
    assert_eq!(chrono_rs_triangle(draft, 0, 1, 3), 0);
    assert_eq!(chrono_rs_triangle(draft, 0, 1, 2), 1);
    assert_eq!(chrono_rs_vertex(draft, 1., 1., 0.), 0);
    draft
}

#[test]
fn consumed_drafts_and_overflow_leave_world_usable() {
    let world = chrono_rs_create(0., 0., 0., 50, 0.);
    assert_ne!(world, 0);
    assert_eq!(
        chrono_rs_body(world, 1., 0, 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.),
        0
    );
    let draft = triangle();
    assert_eq!(chrono_rs_mesh_attach(world, 0, draft, 1e100), 0);
    assert_eq!(chrono_rs_mesh_attach(world, 0, triangle(), 2e38), 0);
    assert_eq!(chrono_rs_mesh_attach(world, 0, draft, 0.01), 0);
    assert_eq!(chrono_rs_mesh_attach(world, 0, triangle(), 0.01), 1);
    assert_eq!(chrono_rs_mesh_attach(world, 0, triangle(), 0.02), 0);
    assert_eq!(chrono_rs_mesh_contact(world, 1, 0., 0.), 1);
    assert_eq!(chrono_rs_mesh_contact(world, 0, -1., 0.), 0);
    assert_eq!(chrono_rs_force(world, 0, f64::MAX, 0., 0.), 1);
    assert_eq!(chrono_rs_force(world, 0, f64::MAX, 0., 0.), 0);
    assert_eq!(chrono_rs_force(world, 0, -f64::MAX, 0., 0.), 1);
    assert_eq!(chrono_rs_step(world, 0.01), 1);
    assert_eq!(chrono_rs_contact_load(world, 0).fx, 0.);
    assert_eq!(chrono_rs_motion(world, 0).vx, 0.);
    assert_eq!(chrono_rs_mesh_contact(world, 0, 0.5, 0.1), 0);
    assert_eq!(chrono_rs_destroy(world), 1);
    assert!(chrono_rs_contact_load(world, 0).time.is_nan());
}

#[test]
fn witness_copies_are_bound_to_one_accepted_step() {
    let world = chrono_rs_create(0., 0., 0., 50, 0.);
    assert_eq!(chrono_rs_mesh_contact(world, 1, 0., 0.), 1);
    for i in 0..2 {
        assert_eq!(
            chrono_rs_body(
                world,
                1.,
                0,
                i as f64 * 0.25,
                i as f64 * 0.125,
                i as f64 * 0.019,
                1.,
                0.,
                0.,
                0.,
                1.,
                1.,
                1.
            ),
            i
        );
        assert_eq!(chrono_rs_mesh_attach(world, i as u32, triangle(), 0.01), 1);
    }
    assert_eq!(chrono_rs_contact_count(world).count, 0);
    assert_eq!(chrono_rs_contact_resistance(world, 0, 0.25, 0.125), 1);
    assert_eq!(chrono_rs_contact_resistance(world, 1, -1., 0.), 0);
    assert_eq!(chrono_rs_contact_resistance(world, 2, 0., 0.), 0);
    assert_eq!(chrono_rs_collision_envelope(world, 0, 0.), 1);
    for bad in [-1e-9, f64::NAN, f64::INFINITY] {
        assert_eq!(chrono_rs_collision_envelope(world, 0, bad), 0);
    }
    assert_eq!(chrono_rs_collision_envelope(world, 2, 0.), 0);
    let rotation = chrono_rs_rotation(world, 0);
    assert_eq!([rotation.time, rotation.w, rotation.wx], [0., 1., 0.]);
    assert_eq!(chrono_rs_step(world, 1e-5), 1);
    let batch = chrono_rs_contact_count(world);
    assert!(batch.count > 0);
    assert_eq!(batch.time, 1e-5);
    let record = chrono_rs_contact_report(world, batch.time, 0);
    assert_eq!(record.time, batch.time);
    assert!((record.depth + 0.001).abs() < 1e-9);
    assert_ne!(record.a, record.b);
    assert!(
        chrono_rs_contact_report(world, batch.time, batch.count as u32)
            .time
            .is_nan()
    );
    assert!(chrono_rs_contact_report(world, f64::NAN, 0).time.is_nan());
    assert_eq!(chrono_rs_step(world, -1.), 0);
    assert_eq!(
        chrono_rs_contact_report(world, batch.time, 0).time,
        batch.time
    );
    assert_eq!(chrono_rs_step(world, 1e-5), 1);
    assert!(chrono_rs_contact_count(world).count > 0);
    assert!(chrono_rs_contact_report(world, batch.time, 0).time.is_nan());
    assert_eq!(chrono_rs_destroy(world), 1);
    assert_eq!(chrono_rs_contact_count(world).count, -1);
    assert!(chrono_rs_rotation(world, 0).time.is_nan());
    assert_eq!(chrono_rs_contact_resistance(world, 1, 0., 0.), 0);
    assert!(chrono_rs_contact_report(world, batch.time, 0).time.is_nan());
}
