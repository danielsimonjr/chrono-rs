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
