//! Reference-frame loads, history and diagnostics for SCMTerrain.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, ContactLoad, System},
    scm::{Grid, Stats},
    soil::{Soil, Stress},
};

fn terrain() -> Grid {
    let soil = Soil {
        k_phi: 1024.,
        elastic: 4096.,
        n: 1.,
        ..Soil::default()
    };
    Grid::new(Vec3::new(-0.25, -0.25, 0.), 3, 3, 0.25, soil).unwrap()
}

#[test]
fn local_z_can_be_world_x_and_history_moves_with_the_grid() {
    // Cyclic permutation XYZ -> YZX. Local columns advance along world Y.
    let origin = Vec3::new(7., 5., 2.);
    let frame = Frame::new(origin, Quat::new(0.5, 0.5, 0.5, 0.5));
    let mut grid = terrain().with_reference_frame(frame).unwrap();
    let mut world = System::default();
    let mut stamp = Body::cuboid(
        1.,
        origin + Vec3::new(0.125, 0.0625, 0.),
        Vec3::new(0.5, 0.2, 0.2),
    )
    .unwrap();
    stamp.fixed = true;
    let id = world.add_body(stamp);
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world.step(0.001).unwrap();
    let grid = world.scm().unwrap();
    let center = grid.world_surface(1, 1).unwrap();
    assert_eq!(center.initial_position, origin);
    assert_eq!(center.position, origin - 0.125 * Vec3::X);
    assert_eq!(center.normal, Vec3::X);
    assert_eq!(
        grid.world_surface(2, 1).unwrap().position,
        origin + 0.25 * Vec3::Y
    );
    assert_eq!(
        grid.world_surface(1, 2).unwrap().position,
        origin + 0.25 * Vec3::Z
    );
    assert_eq!(grid.world_surface(3, 2), None);
    let cell = grid.node(1, 1).unwrap();
    assert_eq!(grid.stats().active, 1);
    assert_eq!(cell.history.plastic_sinkage, 0.09375);
    assert_eq!(cell.stress.pressure, 128.);
    let load = world.scm_load(id).unwrap();
    assert_eq!(load.force, 8. * Vec3::X);
    assert_eq!(load.torque, 0.5 * Vec3::Z);

    let moved = grid.clone().with_reference_frame(Frame::IDENTITY).unwrap();
    assert_eq!(moved.stats(), Stats::default());
    let moved_cell = moved.node(1, 1).unwrap();
    assert_eq!(moved_cell.level, cell.level);
    assert_eq!(moved_cell.history, cell.history);
    assert_eq!(moved_cell.stress, Stress::default());
    assert_eq!(moved_cell.body, None);
    assert_eq!(
        moved.world_surface(1, 1).unwrap().position,
        -0.125 * Vec3::Z
    );
    assert!(world.set_scm(Some(moved)));
    assert_eq!(world.scm_load(id), Some(ContactLoad::default()));
}

#[test]
fn invalid_placements_cannot_hide_bad_rotations_or_overflow() {
    for rotation in [
        Quat::new(0., 0., 0., 0.),
        Quat::new(1.00001, 0., 0., 0.),
        Quat::new(f64::NAN, 0., 0., 0.),
    ] {
        let frame = Frame {
            rotation,
            ..Frame::IDENTITY
        };
        assert!(terrain().with_reference_frame(frame).is_none());
    }
    let mut frame = Frame::IDENTITY;
    frame.position.z = f64::INFINITY;
    assert!(terrain().with_reference_frame(frame).is_none());
    frame.position.z = f64::MAX;
    let high = Grid::new(frame.position, 1, 1, 1., Soil::default()).unwrap();
    assert!(high.with_reference_frame(frame).is_none());
}
