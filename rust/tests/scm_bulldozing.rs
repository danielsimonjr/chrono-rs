//! Analytic checks on the transfer of material beyond the SCM footprint.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::{Bulldozing, Grid},
    soil::Soil,
};

fn unsmoothed() -> Bulldozing {
    Bulldozing {
        flow_factor: 1.,
        iterations: 0,
        propagations: 0,
        ..Bulldozing::default()
    }
}

fn ground(cols: usize, rows: usize) -> Grid {
    let soil = Soil {
        k_phi: 1024.,
        n: 1.,
        elastic: 4096.,
        ..Soil::default()
    };
    Grid::new(Vec3::ZERO, cols, rows, 0.25, soil).unwrap()
}

fn stamp(x: f64, y: f64, bottom: f64) -> Body {
    let mut body = Body::cuboid(
        1.,
        Vec3::new(x, y, bottom + 0.25),
        Vec3::new(0.125, 0.125, 0.5),
    )
    .unwrap();
    body.fixed = true;
    body
}

fn scene(mut grid: Grid, bodies: impl IntoIterator<Item = Body>) -> System {
    let mut world = System::default();
    for body in bodies {
        grid.add_body(world.add_body(body), None, None).unwrap();
    }
    assert!(world.set_scm(Some(grid)));
    world
}

fn volume(grid: &Grid) -> f64 {
    let [width, height] = grid.dimensions();
    let mut amount = 0.;
    for j in 0..height {
        for i in 0..width {
            let movement = grid.soil_movement(i, j).unwrap();
            let surface = grid.surface(i, j).unwrap();
            assert!(movement.remainder >= 0.);
            assert!(surface.level <= movement.reference_level);
            amount += movement.reference_level - surface.initial_level + movement.remainder;
        }
    }
    amount * grid.spacing().powi(2)
}

#[test]
fn shared_boundary_gets_one_contribution_from_each_patch() {
    let grid = ground(5, 3).with_bulldozing(unsmoothed()).unwrap();
    let mut world = scene(
        grid,
        [stamp(0.25, 0.25, -0.125), stamp(0.75, 0.25, -0.0625)],
    );
    world.step(1. / 128.).unwrap();
    let grid = world.scm().unwrap();
    assert_eq!(grid.stats().patches, 2);
    assert_eq!(grid.erosion_node_count(), 7);
    // With elastic stiffness 4 times the pressure modulus, three quarters
    // of each penetration is plastic. Each patch has four neighbors.
    assert_eq!(grid.node(0, 1).unwrap().level, 3. / 128.);
    assert_eq!(grid.node(4, 1).unwrap().level, 3. / 256.);
    assert_eq!(grid.node(2, 1).unwrap().level, 9. / 256.);
    assert_eq!(volume(grid), 9. / 1024.);
    let saved = world.checkpoint().unwrap();
    let mut replay = System::from_checkpoint(&saved).unwrap();
    assert_eq!(replay.scm().unwrap().erosion_node_count(), 0);
    // A stationary load produces no new plastic flow.
    replay.step(1. / 128.).unwrap();
    assert_eq!(volume(replay.scm().unwrap()), 9. / 1024.);
}

#[test]
fn displaced_soil_changes_the_next_contact_reference() {
    let grid = ground(3, 3).with_bulldozing(unsmoothed()).unwrap();
    let mut world = scene(grid, [stamp(0.25, 0.25, -0.125)]);
    world.step(0.01).unwrap();
    let g = world.scm().unwrap();
    assert_eq!(g.surface(2, 1).unwrap().initial_level, 0.);
    let rise = g.node(2, 1).unwrap().level;
    assert_eq!(rise, 3. / 128.);
    // Move onto a berm at the original surface. The new reference level
    // causes contact even though the stamp never crosses the old ground.
    *world.body_mut(0).unwrap() = stamp(0.5, 0.25, 0.);
    world.step(0.01).unwrap();
    assert_eq!(world.scm_load(0).unwrap().force.z, rise * 1024. / 16.);
    assert_eq!(
        world
            .scm()
            .unwrap()
            .node(2, 1)
            .unwrap()
            .history
            .plastic_sinkage,
        0.75 * rise
    );
}

#[test]
fn blocked_material_survives_restart_and_releases_only_once() {
    for width in [1, 2] {
        let grid = ground(width, 1).with_bulldozing(unsmoothed()).unwrap();
        let mut world = scene(grid, [stamp(0., 0., -0.125), stamp(0.25, 0., 1. / 64.)]);
        world.step(0.01).unwrap();
        let i = width - 1;
        let grid = world.scm().unwrap();
        assert_eq!(grid.erosion_node_count(), i);
        assert_eq!(volume(grid), 3. / 512.);
        let remainder = grid.soil_movement(i, 0).unwrap().remainder;
        assert_eq!(remainder, if width == 1 { 3. / 32. } else { 5. / 64. });
        let old = grid.node(i, 0).unwrap().level;
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for id in 0..2 {
            replay.body_mut(id).unwrap().position.z = 2.;
        }
        for _ in 0..3 {
            replay.step(0.01).unwrap();
            let grid = replay.scm().unwrap();
            assert_eq!(grid.soil_movement(i, 0).unwrap().remainder, 0.);
            assert_eq!(grid.node(i, 0).unwrap().level, old + remainder);
            assert_eq!(volume(grid), 3. / 512.);
        }
    }
}

#[test]
fn smoothing_conserves_flow_and_keeps_the_footprint_fixed() {
    for iterations in [0, 1, 3, 16] {
        let config = Bulldozing {
            erosion_angle_deg: 0.,
            iterations,
            propagations: 1,
            ..unsmoothed()
        };
        let grid = ground(7, 7).with_bulldozing(config).unwrap();
        let mut world = scene(grid, [stamp(0.75, 0.75, -0.125)]);
        world.step(0.001).unwrap();
        let grid = world.scm().unwrap();
        assert_eq!(grid.erosion_node_count(), 12);
        assert_eq!(grid.node(3, 3).unwrap().level, -0.125);
        assert_eq!(grid.node(6, 3).unwrap().level, 0.);
        assert_eq!(grid.node(5, 3).unwrap().level > 0., iterations > 0);
        assert!((volume(grid) - 3. / 512.).abs() < 1e-16);
    }
}

#[test]
fn nonfinite_patch_flow_rejects_the_whole_step() {
    let config = Bulldozing {
        flow_factor: f64::MAX,
        ..unsmoothed()
    };
    let grid = ground(6, 6).with_bulldozing(config).unwrap();
    let body = Body::cuboid(1., Vec3::new(0.625, 0.625, 0.125), Vec3::new(1., 1., 0.5)).unwrap();
    let mut world = scene(grid, [body]);
    let saved = world.checkpoint().unwrap();
    assert!(world.step(0.001).is_err());
    assert_eq!(world.checkpoint().unwrap(), saved);
    assert_eq!(world.scm().unwrap().erosion_node_count(), 0);
    assert_eq!(volume(world.scm().unwrap()), 0.);
}
