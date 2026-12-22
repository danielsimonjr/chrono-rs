//! Replay ChBroadphase::Process (one-level grid) on 31 scenes.
use chrono_rs::{
    collision::broadphase::{grid_broadphase, GridBody, GridOutcome, GridShape, GridType},
    math::Vec3,
};

// Bin sizes and the origin are one subtraction and one division from the
// AABB corners; the pair list and the bin counts must match exactly.
const TOL: f64 = 1e-12;

struct Scene {
    shapes: Vec<GridShape>,
    bodies: Vec<GridBody>,
    grid: GridType,
    expected: Vec<f64>,
}

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn scenes() -> Vec<Scene> {
    let csv = include_str!("collision-grid.csv");
    let mut scenes: Vec<Scene> = Vec::new();
    for line in csv.lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let scene = r[0] as usize;
        if scenes.len() == scene {
            scenes.push(Scene {
                shapes: Vec::new(),
                bodies: Vec::new(),
                grid: GridType::FixedDensity(1.),
                expected: Vec::new(),
            });
        }
        let s = &mut scenes[scene];
        match r[1] as i32 {
            0 => {
                assert_eq!(r[2] as usize, s.shapes.len());
                s.shapes.push(GridShape {
                    aabb_min: v(&r[6..9]),
                    aabb_max: v(&r[9..12]),
                    body: (r[3] >= 0.).then_some(r[3] as usize),
                    family: r[4] as i16,
                    mask: r[5] as i16,
                });
            }
            1 => s.bodies.push(GridBody {
                active: r[3] != 0.,
                collide: r[4] != 0.,
            }),
            _ => {
                s.grid = match r[2] as i32 {
                    0 => GridType::FixedResolution([r[3] as u32, r[4] as u32, r[5] as u32]),
                    1 => GridType::FixedBinSize(v(&r[3..6])),
                    _ => GridType::FixedDensity(r[3]),
                };
                s.expected = r[6..].to_vec();
            }
        }
    }
    scenes
}

fn check(scene: &Scene, out: &GridOutcome) -> f64 {
    let e = &scene.expected;
    assert_eq!(out.bins_per_axis.map(f64::from), [e[0], e[1], e[2]]);
    let real = [
        out.bin_size.x,
        out.bin_size.y,
        out.bin_size.z,
        out.origin.x,
        out.origin.y,
        out.origin.z,
    ];
    // f64::max drops NaN: compare each value so that NaN fails.
    let mut worst = 0f64;
    for (a, b) in real.iter().zip(&e[3..9]) {
        assert!((a - b).abs() <= TOL, "{a} vs {b}");
        worst = worst.max((a - b).abs());
    }
    let pairs: Vec<(usize, usize)> = e[10..]
        .chunks(2)
        .map(|p| (p[0] as usize, p[1] as usize))
        .collect();
    assert_eq!(e[9] as usize, pairs.len());
    assert_eq!(out.pairs, pairs);
    worst
}

#[test]
fn every_scene_matches_cpp() {
    let scenes = scenes();
    assert_eq!(scenes.len(), 31);
    let mut worst = 0f64;
    let mut pairs = 0;
    for (i, scene) in scenes.iter().enumerate() {
        for quirks in [false, true] {
            let out = grid_broadphase(&scene.shapes, &scene.bodies, scene.grid, quirks)
                .unwrap_or_else(|| panic!("scene {i}"));
            worst = worst.max(check(scene, &out));
            pairs += out.pairs.len();
        }
    }
    assert_eq!(pairs, 2 * 1198);
    println!("largest difference {worst:e}");
    assert!(worst <= TOL);
}

#[test]
fn rejected_inputs() {
    let scene = &scenes()[0];
    let mut shapes = scene.shapes.clone();
    shapes[0].body = Some(scene.bodies.len());
    assert!(grid_broadphase(&shapes, &scene.bodies, scene.grid, false).is_none());
    shapes[0] = scene.shapes[0];
    shapes[0].aabb_min.y = f64::INFINITY;
    assert!(grid_broadphase(&shapes, &scene.bodies, scene.grid, false).is_none());
    assert!(grid_broadphase(
        &scene.shapes,
        &scene.bodies,
        GridType::FixedBinSize(Vec3::new(0., 1., 1.)),
        false
    )
    .is_none());
    assert!(grid_broadphase(
        &scene.shapes,
        &scene.bodies,
        GridType::FixedDensity(f64::NAN),
        false
    )
    .is_none());
    // Bin counts whose product exceeds 64 bits: 2^22 * 2^22 * 2^20 wraps to
    // zero, and 2^31 - 1 bins per axis from a tiny bin size wrap as well.
    for grid in [
        GridType::FixedResolution([1 << 22, 1 << 22, 1 << 20]),
        GridType::FixedResolution([u32::MAX; 3]),
        GridType::FixedBinSize(Vec3::new(1e-300, 1e-300, 1e-300)),
    ] {
        assert!(grid_broadphase(&scene.shapes, &scene.bodies, grid, false).is_none());
    }
}

#[test]
fn shape_and_body_limits() {
    // 65536 shapes on 65536 bodies, one bin each along x: accepted. One
    // shape or one body more: rejected.
    let body = GridBody {
        active: true,
        collide: true,
    };
    let shape = |i: usize| GridShape {
        aabb_min: Vec3::new(i as f64 + 0.25, 0., 0.),
        aabb_max: Vec3::new(i as f64 + 0.75, 1., 1.),
        body: Some(i),
        family: 1,
        mask: 0x7fff,
    };
    let n = 1 << 16;
    let grid = GridType::FixedResolution([n as u32, 1, 1]);
    let shapes: Vec<GridShape> = (0..n).map(shape).collect();
    let bodies = vec![body; n];
    let g = grid_broadphase(&shapes, &bodies, grid, false).unwrap();
    assert_eq!((g.bins_per_axis, g.pairs.len()), ([n as u32, 1, 1], 0));
    let mut more = shapes.clone();
    more.push(GridShape {
        body: Some(0),
        ..shape(0)
    });
    assert!(grid_broadphase(&more, &bodies, grid, false).is_none());
    let mut many = bodies.clone();
    many.push(body);
    assert!(grid_broadphase(&shapes, &many, grid, false).is_none());
}
