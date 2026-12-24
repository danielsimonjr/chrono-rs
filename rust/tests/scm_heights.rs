//! SCM height fields and contact mechanics. The undeformed node normal
//! governs sinkage and traction even when a neighboring node has sunk.
use chrono_rs::{
    joints::Joint,
    math::Vec3,
    physics::{Body, ContactLoad, Error, System},
    scm::{Grid, HeightMap, Material, Stats},
    soil::Soil,
};

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-11, "{actual} vs {expected}");
}

fn vector(actual: Vec3, expected: Vec3) {
    near((actual - expected).norm(), 0.);
}

fn soil() -> Soil {
    Soil {
        k_phi: 1000.,
        k_c: 0.,
        n: 1.,
        elastic: 10000.,
        damping: 20.,
        cohesion: 10.,
        friction_deg: 0.,
        janosi: 0.01,
    }
}

#[test]
fn image_rows_flip_and_bilinear_resampling_matches_bottom_up_offsets() {
    let map = HeightMap {
        width: 2,
        height: 2,
        pixels: &[0, 255, 51, 153],
        min: -1.,
        max: 4.,
    };
    let origin = Vec3::new(-1., 2., 2.);
    let image = Grid::from_height_map(origin, 3, 3, 0.5, soil(), map).unwrap();
    let offsets = [0., 1., 2., -0.5, 1.25, 3., -1., 1.5, 4.];
    let direct = Grid::from_heights(origin, 3, 3, 0.5, soil(), &offsets).unwrap();
    for grid in [&image, &direct] {
        for (i, offset) in offsets.iter().enumerate() {
            let (x, y) = (i % 3, i / 3);
            let s = grid.surface(x, y).unwrap();
            assert_eq!((s.column, s.row), (x, y));
            near(s.initial_level, origin.z + offset);
            near(s.level, s.initial_level);
            near(grid.node(x, y).unwrap().level, s.level);
            vector(s.normal, s.initial_normal);
        }
        // SCMLoader::GetInitNormal uses (west-east, south-north, 2*spacing).
        vector(
            grid.surface(1, 1).unwrap().normal,
            Vec3::new(-3.5, -0.5, 1.).normalized(),
        );
        vector(
            grid.surface(0, 0).unwrap().normal,
            Vec3::new(-1., 0.5, 1.).normalized(),
        );
        for (x, y, col, row) in [
            (-1., 2., 0, 0),
            (0., 3., 2, 2),
            (-0.751, 2.249, 0, 0),
            (-0.75, 2.25, 1, 1),
            (-0.25, 2.75, 2, 2),
        ] {
            let s = grid.sample(x, y).unwrap();
            assert_eq!((s.column, s.row), (col, row));
            near(s.level, origin.z + offsets[3 * row + col]);
        }
        assert!(grid.surface(3, 1).is_none());
        assert!(grid.surface(1, usize::MAX).is_none());
        for (x, y) in [
            (-1.01, 2.),
            (0.01, 2.),
            (0., 1.99),
            (0., 3.01),
            (f64::NAN, 2.),
            (0., f64::INFINITY),
        ] {
            assert!(grid.sample(x, y).is_none());
        }
    }
}

const ORIGIN: Vec3 = Vec3::new(-0.25, -0.25, 1.);
const STEP: f64 = 0.25;
const DT: f64 = 0.01;

fn incline() -> Grid {
    // z = 1 + 3x/4, giving N = (-3, 0, 4)/5 at the central node.
    let heights = [-0.1875, 0., 0.1875].repeat(3);
    Grid::from_heights(ORIGIN, 3, 3, STEP, soil(), &heights).unwrap()
}

fn scene(mut grid: Grid, velocity: Vec3) -> System {
    let mut world = System::default();
    // Only the central ray intersects this pad. Its bottom is at z = 0.875.
    let mut body = Body::cuboid(2., 1.125 * Vec3::Z, Vec3::new(0.2, 0.2, 0.5)).unwrap();
    body.velocity = velocity;
    let id = world.add_body(body);
    let material = Material {
        cohesion: 30.,
        friction_deg: 0.,
        janosi: 0.02,
        area_ratio: 0.25,
    };
    grid.add_body(id, None, Some(material)).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

#[test]
fn inclined_contact_projects_sinkage_damping_and_blended_shear() {
    let mut world = scene(incline(), -Vec3::Z);
    world.step(DT).unwrap();
    let grid = world.scm().unwrap();
    assert_eq!(
        grid.stats(),
        Stats {
            hits: 1,
            patches: 1,
            active: 1,
            // No active domain: every node is a candidate.
            ray_casts: grid.dimensions()[0] * grid.dimensions()[1],
        }
    );
    let cell = grid.node(1, 1).unwrap();
    near(cell.level, 0.875);
    // SCMTerrain.cpp:1742-1822. The 0.125 m vertical penetration
    // projects onto 0.1 m normal sinkage, Vn = -0.8 and slip = 0.6.
    near(cell.history.yield_pressure, 100.);
    near(cell.history.plastic_sinkage, 0.09);
    near(cell.history.shear_displacement, 0.006);
    near(cell.stress.pressure, 116.);
    near(cell.stress.elastic_sinkage, 0.01);
    let shear = 0.75 * 10. * (1. - (-0.6_f64).exp()) + 0.25 * 30. * (1. - (-0.3_f64).exp());
    near(cell.stress.shear, shear);
    let normal = Vec3::new(-0.6, 0., 0.8);
    let tangent = Vec3::new(0.8, 0., 0.6);
    let force = (116. * normal + shear * tangent) * STEP.powi(2);
    let load = world.scm_load(0).unwrap();
    vector(load.force, force);
    // Contact torque uses the previous level, not the bottom of the pad.
    vector(load.torque, (-0.125 * Vec3::Z).cross(force));
    vector(
        world.body(0).unwrap().velocity,
        -Vec3::Z + force * (DT / 2.),
    );
}

#[test]
fn rut_changes_sampled_normal_but_next_contact_uses_original_normal_even_after_retry() {
    let mut world = scene(incline(), Vec3::ZERO);
    world.body_mut(0).unwrap().fixed = true;
    world.step(DT).unwrap();
    let grid = world.scm().unwrap();
    let east = grid.sample(STEP, 0.).unwrap();
    let original = Vec3::new(-0.1875, 0., 0.5).normalized();
    vector(east.initial_normal, original);
    vector(east.normal, Vec3::new(-0.3125, 0., 0.5).normalized());
    near(east.level, 1.1875);
    let previous = grid.node(1, 1).unwrap();
    let load = world.scm_load(0);
    // Move the pad to the eastern node. Reject the mechanical solve after
    // trial soil contact, then retry with the same geometry and history.
    world.body_mut(0).unwrap().position = Vec3::new(STEP, 0., 1.3125);
    world.joints.push(Joint::Guide {
        body: 99,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    assert_eq!(world.step(DT), Err(Error::ConstraintFailure));
    assert_eq!(world.time(), DT);
    assert_eq!(world.scm_load(0), load);
    let grid = world.scm().unwrap();
    assert_eq!(grid.node(1, 1), Some(previous));
    let after = grid.sample(STEP, 0.).unwrap();
    near(after.level, east.level);
    vector(after.normal, east.normal);
    world.joints.clear();
    world.step(DT).unwrap();
    let pressure = 1000. * 0.125 * original.z;
    vector(
        world.scm_load(0).unwrap().force,
        original * (STEP.powi(2) * pressure),
    );
    let east = world.scm().unwrap().surface(2, 1).unwrap();
    near(east.level, 1.0625);
    near(east.initial_level, 1.1875);
    vector(east.initial_normal, original);
    // Outside the map, GetHeight falls back to the clamped *initial*
    // height. Lowering the eastern node does not move its exterior neighbor.
    vector(east.normal, Vec3::new(-0.3125, 0., 0.5).normalized());
}

#[test]
fn flat_grid_keeps_vertical_normals_and_lifted_pad_exerts_no_load() {
    let mut flat = scene(Grid::new(ORIGIN, 3, 3, STEP, soil()).unwrap(), Vec3::ZERO);
    flat.step(DT).unwrap();
    let grid = flat.scm().unwrap();
    near(grid.sample(0., 0.).unwrap().level, 0.875);
    vector(grid.surface(2, 1).unwrap().normal, Vec3::Z);

    let mut raised = scene(incline(), Vec3::Z);
    // Bottom is 5 cm above the undeformed center but within the ray window.
    raised.body_mut(0).unwrap().position.z = 1.3;
    raised.step(DT).unwrap();
    let grid = raised.scm().unwrap();
    assert_eq!(grid.stats().hits, 1);
    assert_eq!(grid.stats().active, 0);
    near(grid.surface(1, 1).unwrap().level, 1.);
    assert_eq!(raised.scm_load(0), Some(ContactLoad::default()));
}

#[test]
fn malformed_heights_and_images_are_rejected() {
    for heights in [
        &[0.; 3][..],
        &[0.; 5],
        &[1., 0., f64::NAN, 0.],
        &[0., 0., 0., f64::INFINITY],
    ] {
        assert!(Grid::from_heights(ORIGIN, 2, 2, STEP, soil(), heights).is_none());
    }
    assert!(Grid::from_heights(f64::MAX * Vec3::Z, 2, 2, STEP, soil(), &[f64::MAX; 4]).is_none());
    let map = |width, height, pixels: &'static [u8], min, max| {
        Grid::from_height_map(
            ORIGIN,
            2,
            2,
            STEP,
            soil(),
            HeightMap {
                width,
                height,
                pixels,
                min,
                max,
            },
        )
    };
    assert!(map(2, 2, &[0, 255, 42, 125], -0.5, -0.5).is_some());
    assert!(map(1, 4, &[0; 4], 0., 1.).is_none());
    assert!(map(4, 1, &[0; 4], 0., 1.).is_none());
    assert!(map(usize::MAX, 2, &[], 0., 1.).is_none());
    assert!(map(2, 2, &[0; 3], 0., 1.).is_none());
    assert!(map(2, 2, &[0; 4], 1., 0.).is_none());
    assert!(map(2, 2, &[0; 4], f64::NAN, 1.).is_none());
    assert!(map(2, 2, &[0; 4], 0., f64::INFINITY).is_none());
    let image = HeightMap {
        width: 2,
        height: 2,
        pixels: &[0; 4],
        min: 0.,
        max: 1.,
    };
    assert!(Grid::from_height_map(ORIGIN, 1, 3, STEP, soil(), image).is_none());
}

#[test]
fn constant_map_has_no_artificial_slope_at_fine_resolution() {
    let map = HeightMap {
        width: 2,
        height: 2,
        pixels: &[0, 189, 123, 255],
        min: 0.1,
        max: 0.1,
    };
    for image in [
        map,
        HeightMap {
            pixels: &[255; 4],
            min: 0.,
            ..map
        },
    ] {
        let grid = Grid::from_height_map(Vec3::ZERO, 18, 15, 1e-12, soil(), image).unwrap();
        for row in 0..15 {
            for col in 0..18 {
                let surface = grid.surface(col, row).unwrap();
                assert_eq!(surface.level, 0.1);
                assert_eq!(surface.normal, Vec3::Z);
            }
        }
    }
}
