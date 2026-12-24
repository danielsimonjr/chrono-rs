//! Analytic fixtures for SCMLoader::Initialize(trimesh, delta) in
//! src/chrono_vehicle/terrain/SCMTerrain.cpp, plus the original irregular terrain asset.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::Grid,
    soil::Soil,
    surface::TriangleMesh,
};

const CENTER: Vec3 = Vec3::new(4., -3., 7.);

fn close(value: f64, expected: f64) {
    assert!((value - expected).abs() < 1e-11, "{value} vs {expected}");
}

fn ramp() -> Grid {
    // Off-center mesh: z = 2 + (x - 10)/2 + (y + 9)/4.
    let surface = TriangleMesh::new(
        vec![
            Vec3::new(10., -9., 2.),
            Vec3::new(15., -9., 4.5),
            Vec3::new(15., -1., 6.5),
            Vec3::new(10., -1., 4.),
        ],
        vec![[0, 1, 2], [0, 2, 3]],
    )
    .unwrap();
    Grid::from_mesh(CENTER, 1., Soil::default(), &surface, -20.).unwrap()
}

#[test]
fn trimmed_extents_and_x_spacing_recenter_the_projected_plane() {
    let grid = ramp();
    // Strip one requested delta per side, leaving 3 by 6. The half
    // division counts round up to 2 and 3. Both axes use 3 / 4 m.
    assert_eq!(grid.dimensions(), [5, 7]);
    assert_eq!(grid.spacing(), 0.75);
    assert_eq!(grid.origin(), Vec3::new(2.5, -5.25, 7.));
    for row in 0..7 {
        for col in 0..5 {
            let x = (col as f64 - 2.) * 0.75;
            let y = (row as f64 - 3.) * 0.75;
            // Chrono adds mesh minZ to the interpolated mesh Z, even
            // when all vertices already have a nonzero elevation.
            let expected = CENTER.z + 2. + 4.25 + x / 2. + y / 4.;
            let sample = grid.sample(CENTER.x + x, CENTER.y + y).unwrap();
            assert_eq!((sample.column, sample.row), (col, row));
            close(sample.initial_level, expected);
            close(sample.level, expected);
        }
    }
    let normal = Vec3::new(-0.5, -0.25, 1.).normalized();
    close((grid.surface(2, 3).unwrap().normal - normal).norm(), 0.);
}

#[test]
fn last_covering_face_wins_on_shared_edges_and_overlaps_in_either_winding() {
    // A lower-left triangle at z=3, an upper-right one at z=-2,
    // and a vertical face cutting through the middle column.
    let vertices = vec![
        Vec3::new(-4., -4., 3.),
        Vec3::new(4., -4., 3.),
        Vec3::new(-4., 4., 3.),
        Vec3::new(4., 4., -2.),
        Vec3::new(-4., 4., -2.),
        Vec3::new(4., -4., -2.),
        Vec3::new(0., -4., 8.),
        Vec3::new(0., 4., 8.),
        Vec3::new(0., 0., 10.),
        Vec3::new(-4., -4., -1.),
        Vec3::new(4., -4., -1.),
        Vec3::new(-4., 4., -1.),
    ];
    for reversed in [false, true] {
        let mut faces = vec![[0, 1, 2], [3, 4, 5]];
        if reversed {
            faces.reverse();
        }
        faces.push([6, 7, 8]);
        let mesh = TriangleMesh::new(vertices.clone(), faces).unwrap();
        let grid = Grid::from_mesh(CENTER, 1., Soil::default(), &mesh, -10.).unwrap();
        assert_eq!(grid.dimensions(), [7, 7]);
        let offset = CENTER.z - 2.;
        for row in 0..7 {
            for col in 0..7 {
                let lower_left = col + row < 6 || (col + row == 6 && reversed);
                let expected = offset + if lower_left { 3. } else { -2. };
                close(grid.node(col, row).unwrap().level, expected);
            }
        }
    }
    // A later, lower, clockwise triangle overwrites the entire first
    // triangle. The uncovered half uses minZ + base_height. As in
    // SCMLoader, minimum Z includes even the unreferenced z=-2 vertices.
    let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2], [9, 11, 10], [6, 7, 8]]).unwrap();
    let grid = Grid::from_mesh(CENTER, 1., Soil::default(), &mesh, 0.25).unwrap();
    for (col, row) in [(0, 0), (1, 2), (3, 3)] {
        close(grid.node(col, row).unwrap().level, CENTER.z - 2. - 1.);
    }
    close(grid.node(6, 6).unwrap().level, CENTER.z - 2. + 0.25);
}

#[test]
fn terrain_and_rut_survive_checkpoint_without_the_source_mesh() {
    let mut grid = ramp();
    let mut world = System::default();
    let mut pad = Body::cuboid(
        1.,
        Vec3::new(CENTER.x, CENTER.y, 13.375),
        Vec3::new(0.25, 0.25, 0.5),
    )
    .unwrap();
    pad.fixed = true;
    let id = world.add_body(pad);
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world.step(0.001).unwrap();
    let original = world.scm().unwrap().surface(2, 3).unwrap();
    close(original.initial_level, 13.25);
    close(original.level, 13.125);
    let bytes = world.checkpoint().unwrap();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.scm().unwrap().surface(2, 3), Some(original));
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    for system in [&mut world, &mut replay] {
        system.body_mut(id).unwrap().position.z -= 0.03125;
        system.step(0.001).unwrap();
    }
    assert!(replay.scm_load(id).unwrap().force.x < 0.);
    assert_eq!(replay.scm_load(id), world.scm_load(id));
    assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
}

fn triangle(side: f64, height: f64, copies: usize) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            Vec3::new(0., 0., height),
            Vec3::new(side, 0., height),
            Vec3::new(0., side, height),
        ],
        vec![[0, 1, 2]; copies],
    )
    .unwrap()
}

#[test]
fn rejects_empty_projections_invalid_scales_and_overflow() {
    let vertical = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::new(4., 4., 0.), Vec3::new(0., 0., 1.)],
        vec![[0, 1, 2]],
    )
    .unwrap();
    // Neither corner patch reaches a node after the one-delta border trim.
    let holes = TriangleMesh::new(
        vec![
            Vec3::ZERO,
            0.25 * Vec3::X,
            0.25 * Vec3::Y,
            Vec3::new(4., 4., 0.),
            Vec3::new(3.75, 4., 0.),
            Vec3::new(4., 3.75, 0.),
        ],
        vec![[0, 1, 2], [3, 4, 5]],
    )
    .unwrap();
    for mesh in [vertical, holes, triangle(2., 0., 1), triangle(4., 1e308, 1)] {
        assert!(Grid::from_mesh(CENTER, 1., Soil::default(), &mesh, 0.).is_none());
    }
    let mesh = triangle(4., 0., 1);
    for delta in [0., -1., f64::NAN, f64::INFINITY, 1e-300, 0.001, 3.] {
        assert!(Grid::from_mesh(CENTER, delta, Soil::default(), &mesh, 0.).is_none());
    }
    for center in [Vec3::new(f64::MAX, 0., 0.), Vec3::new(0., 0., f64::NAN)] {
        assert!(Grid::from_mesh(center, 1., Soil::default(), &mesh, 0.).is_none());
    }
    assert!(Grid::from_mesh(CENTER, 1., Soil::default(), &mesh, f64::NAN).is_none());
    let bad_soil = Soil {
        janosi: 0.,
        ..Soil::default()
    };
    assert!(Grid::from_mesh(CENTER, 1., bad_soil, &mesh, 0.).is_none());
}

#[test]
fn bounds_projection_work_even_for_a_valid_grid_size() {
    // 257^2 nodes fit, but 256 full-grid face bounding boxes require
    // 16,908,544 barycentric tests, exceeding the 2^24 work budget.
    let single = triangle(258., 0., 1);
    assert_eq!(
        Grid::from_mesh(CENTER, 1., Soil::default(), &single, 0.)
            .unwrap()
            .dimensions(),
        [257, 257]
    );
    let mesh = triangle(258., 0., 256);
    assert!(Grid::from_mesh(CENTER, 1., Soil::default(), &mesh, 0.).is_none());
}

#[test]
fn loads_irregular_terrain_with_empty_obj_attribute_slots() {
    let mesh = TriangleMesh::from_obj(include_str!(
        "../../data/vehicle/terrain/meshes/test_terrain_irregular.obj"
    ))
    .unwrap();
    assert_eq!((mesh.vertices().len(), mesh.faces().len()), (100, 187));
    let grid = Grid::from_mesh(Vec3::ZERO, 0.25, Soil::default(), &mesh, -1000.).unwrap();
    assert_eq!(grid.dimensions(), [7, 23]);
    // The original XY midpoint lies in the triangle with OBJ indices 50, 3, 100.
    close(
        grid.surface(3, 11).unwrap().initial_level,
        0.3696070383515622,
    );
}

#[test]
fn roundoff_at_a_shared_diagonal_does_not_open_a_hole() {
    // At (-2, -2) the third weight is 1 - 5/6 - 1/6 on both faces.
    // Its floating point value is slightly negative.
    let mesh = TriangleMesh::new(
        vec![
            Vec3::new(-3., -3., 0.),
            Vec3::new(3., 3., 6.),
            Vec3::new(3., -3., 6.),
            Vec3::new(-3., 3., 0.),
        ],
        vec![[0, 1, 2], [0, 1, 3]],
    )
    .unwrap();
    let grid = Grid::from_mesh(Vec3::ZERO, 1., Soil::default(), &mesh, -1000.).unwrap();
    close(grid.node(0, 0).unwrap().level, 1.);
}
