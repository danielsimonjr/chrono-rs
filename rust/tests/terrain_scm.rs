//! Replays `terrain-scm.csv` from the compiled SCMTerrain (SCMTerrain.cpp,
//! src/tests/rust/terrain-scm.sh): triangle-mesh bodies with imposed motion on
//! a flat patch, through the double-precision reference ray cast of the active
//! domains. Each step compares the body force and torque, the ray hit, patch
//! and active node counts and every loaded node; the end of each scene
//! compares the history of every recorded node. Scene 7 adds the test
//! height, plot types, colour maps, SetModifiedNodes, co-simulation and the
//! visualization mesh; scene 8 the boundary of the Bullet ray loop.
use chrono_rs::{
    color::Colormap,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    scm::{ActiveDomain, Bulldozing, Grid, Material, Mesh},
    scm::{PlotType, VisualSettings},
    soil::Soil,
    synchrono::messages::NodeLevel,
};
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// Closed-form chain from the same doubles. Hits and sinkages agree to a few
/// ulps; forces sum the nodes in another order (the C++ iterates an unordered
/// map). Errors are scaled by max(1, |reference|). The elastic trial pressure
/// K (s - s_p) cancels two sinkages of a few centimetres, so pressures and
/// shears are scaled by the larger of that and K s, the size of its terms.
const TOL: f64 = 1e-11;
const DELTA: f64 = 0.0625;
const DT: f64 = 0.01;
const ENVELOPE: f64 = 0.0078125;
/// Vertex colours are f32 (ChColor): the map interpolates in single precision.
const COLOR_TOL: f64 = 1e-6;
/// Nodes on the grazing domain face of scene 2, step 0 (see kind 6 below).
const RAY_TIE_NODES: usize = 9;
const NX: i64 = 20;
const NY: i64 = 12;

fn rows() -> Vec<Vec<f64>> {
    include_str!("terrain-scm.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn close(what: &str, actual: f64, expected: f64) -> f64 {
    scaled(what, actual, expected, 1.)
}

fn scaled(what: &str, actual: f64, expected: f64, scale: f64) -> f64 {
    let err = (actual - expected).abs() / expected.abs().max(scale);
    assert!(err <= TOL, "{what}: {actual} vs {expected}");
    err
}

fn wheel(r: f64, w: f64, n: usize) -> Mesh {
    let mut v = Vec::new();
    for k in 0..n {
        let a = TAU * (k as f64 + 0.5) / n as f64;
        v.push(Vec3::new(r * a.cos(), -w, r * a.sin()));
        v.push(Vec3::new(r * a.cos(), w, r * a.sin()));
    }
    let mut f = Vec::new();
    for k in 0..n {
        let (a, b) = (2 * k, 2 * ((k + 1) % n));
        f.push([a, b, a + 1]);
        f.push([b, b + 1, a + 1]);
    }
    for k in 1..n - 1 {
        f.push([0, 2 * (k + 1), 2 * k]);
        f.push([1, 2 * k + 1, 2 * (k + 1) + 1]);
    }
    Mesh::new(v, f, ENVELOPE).unwrap()
}

fn cuboid(h: Vec3) -> Mesh {
    let s = |bit: usize, k: usize| if k & bit != 0 { 1. } else { -1. };
    let v = (0..8)
        .map(|k| Vec3::new(s(1, k) * h.x, s(2, k) * h.y, s(4, k) * h.z))
        .collect();
    let f = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    Mesh::new(v, f, ENVELOPE).unwrap()
}

fn qx(a: f64) -> Quat {
    Quat::from_axis_angle(Vec3::X, a)
}

fn wheel_pose(k: usize, x0: f64, y0: f64) -> Pose {
    let t = k as f64 * DT;
    let (depth, rate) = match k {
        0..20 => (0.002 * k as f64, 0.2),
        20..30 => (0.04 - 0.003 * (k - 20) as f64, -0.3),
        30..36 => (-0.2, 0.),
        _ => (0.004 * (k - 36) as f64, 0.4),
    };
    (
        Vec3::new(x0 + 0.5 * t, y0 + 0.03 * t, 0.3 - depth),
        Vec3::new(0.5, 0.03, -rate),
        Vec3::new(0.1, 1.2, 0.02),
        qx(0.05 + 0.1 * t) * Quat::from_axis_angle(Vec3::Y, 1.2 * t),
    )
}

fn box_pose(k: usize) -> Pose {
    let t = k as f64 * DT;
    let depth = if k < 25 {
        0.0015 * k as f64
    } else {
        0.0375 - 0.0005 * (k - 25) as f64
    };
    (
        Vec3::new(-0.5 + 0.3 * t, 0.2 - 0.2 * t, 0.05 - depth),
        Vec3::new(0.3, -0.2, if k < 25 { -0.15 } else { 0.05 }),
        Vec3::new(0., 0.05, 0.5),
        Quat::from_axis_angle(Vec3::Z, 0.3 + 0.5 * t) * qx(-0.04),
    )
}

type Pose = (Vec3, Vec3, Vec3, Quat);

// Rotation first, then the velocities, as in the generator.
fn guest_pose(k: usize) -> Pose {
    let t = k as f64 * DT;
    (
        Vec3::new(-0.1 + 0.5 * t, 0.07 + 0.03 * t, 0.05 - 0.001 * k as f64),
        Vec3::new(0.5, 0.03, -0.1),
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::Z, 0.6),
    )
}

fn dozer_pose(k: usize) -> Pose {
    let t = k as f64 * DT;
    (
        Vec3::new(-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k as f64),
        Vec3::new(0.4, -0.1, -0.08),
        Vec3::new(0., 0., 0.2),
        Quat::from_axis_angle(Vec3::Z, 0.3 + 0.2 * t),
    )
}

fn slide_pose(k: usize) -> Pose {
    let t = k.min(20) as f64 * DT;
    (
        Vec3::new(-0.3 + 0.5 * t, 0.1 + 0.2 * t, 0.05 - 0.001 * k as f64),
        if k < 20 {
            Vec3::new(0.5, 0.2, -0.1)
        } else {
            Vec3::new(0., 0., -0.1)
        },
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::Z, 0.2),
    )
}

fn impose(world: &mut System, id: usize, scm: Frame, (pos, vel, angvel, rot): Pose) {
    let body = world.body_mut(id).unwrap();
    body.orientation = scm.rotation * rot;
    body.position = scm.transform_point(pos);
    body.velocity = scm.rotation.rotate(vel);
    body.angular_velocity = scm.rotation.rotate(angvel);
}

fn soil(scene: usize) -> Soil {
    let [k_phi, k_c, n, cohesion, friction_deg, janosi, elastic, damping] = if scene == 1 {
        [3e5, 5e4, 0.8, 800., 25., 0.02, 2e7, 2e4]
    } else {
        [2e5, 0., 1.1, 0., 30., 0.01, 4e7, 3e4]
    };
    Soil {
        k_phi,
        k_c,
        n,
        cohesion,
        friction_deg,
        janosi,
        elastic,
        damping,
    }
}

fn frame(scene: usize) -> Frame {
    if scene == 2 {
        Frame::new(
            Vec3::new(1., -2., 0.5),
            Quat::from_axis_angle(Vec3::Z, 0.5) * qx(0.2),
        )
    } else {
        Frame::IDENTITY
    }
}

fn index(i: f64, j: f64) -> (usize, usize) {
    ((i as i64 + NX) as usize, (j as i64 + NY) as usize)
}

struct Run {
    world: System,
    bodies: Vec<usize>,
}

fn setup(scene: usize, grid_scale: f64) -> Run {
    let mut world = System::default();
    let mut bodies = vec![world.add_body(Body::new(1000., Vec3::ZERO).unwrap())];
    let origin = Vec3::new(-(NX as f64) * DELTA, -(NY as f64) * DELTA, 0.);
    let mut s = soil(scene);
    s.k_phi *= grid_scale;
    let mut grid = Grid::new(
        origin,
        (2 * NX + 1) as usize,
        (2 * NY + 1) as usize,
        DELTA,
        s,
    )
    .unwrap()
    .with_reference_frame(frame(scene))
    .unwrap();
    let blade = cuboid(Vec3::new(0.15, 0.1, 0.05));
    if scene == 4 || scene == 6 {
        // Scene 6 smooths three times; its generator sweeps the nodes by
        // row, then column, as `Bulldozing` does.
        let settings = Bulldozing {
            erosion_angle_deg: 40.,
            flow_factor: 1.2,
            iterations: if scene == 6 { 3 } else { 0 },
            propagations: 2,
        };
        grid = grid.with_bulldozing(settings).unwrap();
    }
    // Scene 7 runs the reference ray cast, which ignores the boundary.
    grid.set_compiled_quirks(scene == 5 || scene == 7);
    if scene == 7 {
        assert!(grid.set_test_height(0.06));
        assert!(grid.set_boundary(Vec3::new(-0.3, -0.2, -1.), Vec3::new(0.6, 0.4, 1.)));
        grid.enable_visualization_mesh(true);
        assert!(grid.set_visual_settings(VisualSettings {
            colormap: Colormap::Viridis,
            ..VisualSettings::default()
        }));
    }
    if scene == 8 {
        assert!(grid.set_boundary(Vec3::new(-0.5, -0.3, -1.), Vec3::new(0.3, 0.25, 1.)));
    }
    let shape = if (4..7).contains(&scene) {
        blade
    } else {
        wheel(0.3, 0.125, 20)
    };
    grid.add_body(bodies[0], Some(shape), None).unwrap();
    let domain = |body, center, dimensions| ActiveDomain {
        body,
        center,
        dimensions,
    };
    let domains = if scene == 3 {
        let id = world.add_body(Body::new(1000., Vec3::ZERO).unwrap());
        grid.add_body(id, Some(cuboid(Vec3::new(0.15, 0.1, 0.05))), None)
            .unwrap();
        bodies.push(id);
        vec![
            domain(0, Vec3::new(0.12, 0., -0.1), Vec3::new(0.35, 0.3, 0.5)),
            domain(0, Vec3::new(-0.1, 0., 0.), Vec3::splat(0.2)),
            domain(id, Vec3::new(0.05, 0., 0.), Vec3::new(0.2, 0.06, 0.3)),
            domain(id, Vec3::new(0., 0., -0.6), Vec3::new(0.4, 0.3, 0.2)),
        ]
    } else if (4..7).contains(&scene) {
        vec![domain(0, Vec3::ZERO, Vec3::new(0.5, 0.4, 0.3))]
    } else {
        vec![domain(0, Vec3::ZERO, Vec3::new(0.8, 0.5, 0.8))]
    };
    for d in domains {
        assert!(grid.add_active_domain(d));
    }
    if scene == 1 {
        let id = world.add_body(Body::new(1000., Vec3::ZERO).unwrap());
        let material = Material {
            cohesion: 500.,
            friction_deg: 25.,
            janosi: 0.02,
            area_ratio: 0.4,
        };
        grid.add_body(id, Some(cuboid(Vec3::new(0.15, 0.1, 0.05))), Some(material))
            .unwrap();
        assert!(grid.add_active_domain(domain(id, Vec3::ZERO, Vec3::new(0.5, 0.4, 0.3))));
        bodies.push(id);
    }
    assert!(world.set_scm(Some(grid)));
    Run { world, bodies }
}

fn step(run: &mut Run, scene: usize, k: usize) {
    let scm = frame(scene);
    let (x0, y0) = if scene == 1 {
        (0.2, -0.3)
    } else {
        (-0.4, 0.05)
    };
    let pose = match scene {
        4 | 6 => dozer_pose(k),
        5 => slide_pose(k),
        _ => wheel_pose(k, x0, y0),
    };
    impose(&mut run.world, run.bodies[0], scm, pose);
    match scene {
        1 => impose(&mut run.world, run.bodies[1], scm, box_pose(k)),
        3 => impose(&mut run.world, run.bodies[1], scm, guest_pose(k)),
        _ => {}
    }
    if scene == 7 {
        let mut grid = run.world.scm().unwrap().clone();
        let mut settings = grid.visual_settings().unwrap().clone();
        settings.plot = PlotType::from_index(k as u32 % 14).unwrap();
        (settings.min, settings.max) = (-0.01, 0.06);
        if k == 25 {
            settings.colormap = Colormap::Inferno;
        }
        assert!(grid.set_visual_settings(settings));
        if k == 30 {
            let node = |x, y, level| NodeLevel { x, y, level };
            let list = [
                node(-6, 1, -0.01),
                node(-3, 4, 0.015),
                node(10, -5, 0.),
                node(-6, 1, -0.02),
            ];
            assert!(grid.set_modified_nodes(&list));
        }
        if k == 45 {
            grid.set_cosimulation_mode(true);
        }
        assert!(run.world.set_scm(Some(grid)));
    }
    run.world.step(DT).unwrap();
}

/// Replays every row of one scene and returns the largest scaled error.
fn replay(scene: usize, rows: &[Vec<f64>], grid_scale: f64) -> f64 {
    let mut run = setup(scene, grid_scale);
    let mut worst = 0f64;
    let mut checked = 0;
    let mut k = usize::MAX;
    let mut active = BTreeMap::new();
    let mut recorded = std::collections::BTreeSet::new();
    let mut solid = false;
    for r in rows.iter().filter(|r| r[1] as usize == scene) {
        let kind = r[0] as usize;
        let stepped = matches!(kind, 0 | 1 | 2 | 4 | 5 | 6 | 10);
        if stepped && r[2] as usize != k {
            k = r[2] as usize;
            step(&mut run, scene, k);
            // The count row and the node rows make the active sets equal.
            active.clear();
            let grid = run.world.scm().unwrap();
            let [columns, rows] = grid.dimensions();
            for row in 0..rows {
                for column in 0..columns {
                    if grid.node(column, row).unwrap().body.is_some() {
                        active.insert((column, row), false);
                    }
                }
            }
        }
        if !stepped && scene == 7 && !solid {
            // After the last step the generator turns the mesh solid and sets
            // two nodes that are not neighbours: their normals are the mean of
            // the current face normals around them, summed in the order of
            // SCMLoader::GetMeshFaceIndices.
            solid = true;
            let mut grid = run.world.scm().unwrap().clone();
            let settings = grid.visual_settings().unwrap().clone();
            assert!(grid.set_visual_settings(VisualSettings {
                wireframe: false,
                ..settings
            }));
            let node = |x, y, level| NodeLevel { x, y, level };
            assert!(grid.set_modified_nodes(&[node(-6, 1, -0.03), node(2, -2, 0.01)]));
            assert!(run.world.set_scm(Some(grid)));
        }
        let grid = run.world.scm().unwrap();
        match kind {
            0 => {
                let load = run.world.scm_load(run.bodies[r[3] as usize]).unwrap();
                for (a, e) in [load.force, load.torque]
                    .iter()
                    .flat_map(|v| [v.x, v.y, v.z])
                    .zip(&r[4..10])
                {
                    worst = worst.max(close("load", a, *e));
                }
            }
            1 => {
                let stats = grid.stats();
                assert_eq!(
                    [stats.hits, stats.patches, stats.active],
                    [r[3], r[4], r[5]].map(|v| v as usize),
                    "scene {scene} step {k}"
                );
            }
            2 => {
                let (c, w) = index(r[3], r[4]);
                assert_eq!(active.insert((c, w), true), Some(false), "node {c} {w}");
                let cell = grid.node(c, w).unwrap();
                let h = cell.history;
                let s = cell.stress;
                let body = cell.body.unwrap();
                // The C++ node keeps the soil-only shear stress; the body
                // with contactable data is checked through its load.
                let stiff = soil(scene).elastic * r[6];
                for (a, e) in [(s.pressure, r[9])]
                    .into_iter()
                    .chain((body == run.bodies[0]).then_some((s.shear, r[12])))
                {
                    worst = worst.max(scaled(&format!("stress {scene} {k} {c} {w}"), a, e, stiff));
                }
                let pairs = [
                    (cell.level, r[5]),
                    (h.plastic_sinkage + s.elastic_sinkage, r[6]),
                    (h.plastic_sinkage, r[7]),
                    (s.elastic_sinkage, r[8]),
                    (h.yield_pressure, r[10]),
                    (h.shear_displacement, r[11]),
                ];
                for (a, e) in pairs {
                    worst = worst.max(close(&format!("node {scene} {k} {c} {w}"), a, e));
                }
                checked += 1;
            }
            4 => {
                let (c, w) = index(r[3], r[4]);
                let cell = grid.node(c, w).unwrap();
                assert!(cell.stress.pressure <= 0., "raised node {c} {w} is loaded");
                worst = worst.max(close(&format!("raised {k} {c} {w}"), cell.level, r[5]));
            }
            5 => assert_eq!(grid.erosion_node_count(), r[3] as usize, "step {k}"),
            6 => {
                assert_eq!(
                    grid.deformed_node_count(),
                    r[4] as usize,
                    "deformed nodes, scene {scene} step {k}"
                );
                // At step 0 of the tilted scene a column of nine nodes lies
                // on the domain face x = 0, parallel to the rays: the slab
                // test divides by a direction component of rounding size
                // (about 1e-17), so either side of the face is a valid
                // answer. Every other count is exact.
                let slack = if scene == 2 && k == 0 {
                    RAY_TIE_NODES
                } else {
                    0
                };
                let casts = grid.stats().ray_casts;
                assert!(
                    casts.abs_diff(r[3] as usize) <= slack,
                    "ray casts, scene {scene} step {k}: {casts} vs {}",
                    r[3]
                );
            }
            7 => {
                let mesh = grid.visualization_mesh().unwrap();
                let i = r[2] as usize;
                let (p, n, c, uv) = (
                    mesh.mesh.vertices()[i],
                    mesh.normals[i],
                    mesh.colors[i],
                    mesh.uv[i],
                );
                for (a, e) in [p.x, p.y, p.z, n.x, n.y, n.z, uv[0], uv[1]]
                    .into_iter()
                    .zip(
                        &r[3..6]
                            .iter()
                            .chain(&r[6..9])
                            .chain(&r[12..14])
                            .copied()
                            .collect::<Vec<_>>(),
                    )
                {
                    worst = worst.max(close(&format!("vertex {i}"), a, *e));
                }
                for (a, e) in c.iter().zip(&r[9..12]) {
                    assert!(
                        (f64::from(*a) - e).abs() <= COLOR_TOL,
                        "colour {i}: {c:?} vs {:?}",
                        &r[9..12]
                    );
                }
                checked += 1;
            }
            8 => {
                let text = grid.write_mesh().unwrap();
                let hash = text.bytes().fold(0xcbf29ce484222325u64, |h, b| {
                    (h ^ u64::from(b)).wrapping_mul(0x100000001b3)
                });
                assert_eq!(
                    [text.len() as u64, hash & ((1 << 48) - 1)],
                    [r[2] as u64, r[3] as u64],
                    "WriteMesh"
                );
            }
            9 => {
                assert_eq!(grid.test_height(), r[2]);
                assert_eq!(grid.visual_settings().unwrap().colormap as u8, r[3] as u8);
                let at = Vec3::new(0.5, 0.25, 0.);
                assert_eq!(f64::from(grid.coefficient_friction(at)), r[4]);
                let mut g = grid.clone();
                g.register_friction_functor(Some(std::sync::Arc::new(|p: Vec3| {
                    (0.5 + 0.1 * p.x - 0.2 * p.y) as f32
                })));
                assert_eq!(f64::from(g.coefficient_friction(at)), r[5]);
            }
            10 => {
                let outside = grid
                    .modified_nodes(true)
                    .unwrap()
                    .iter()
                    .filter(|n| {
                        let (x, y) = (f64::from(n.x) * DELTA, f64::from(n.y) * DELTA);
                        !(-0.5..=0.3).contains(&x) || !(-0.3..=0.25).contains(&y)
                    })
                    .count();
                assert_eq!(
                    [grid.stats().ray_casts, outside],
                    [r[3] as usize, r[4] as usize],
                    "scene 8 step {k}"
                );
                checked += 1;
            }
            _ => {
                let (c, w) = index(r[2], r[3]);
                recorded.insert((c, w));
                let cell = grid.node(c, w).unwrap();
                for (a, e) in [
                    (cell.level, r[4]),
                    (cell.history.plastic_sinkage, r[5]),
                    (cell.history.yield_pressure, r[6]),
                    (cell.history.shear_displacement, r[7]),
                ] {
                    worst = worst.max(close("history", a, e));
                }
            }
        }
    }
    // Scene 6 lists its loaded nodes every tenth step only; scene 8 has a
    // row per step.
    let least = match scene {
        6 => 50,
        8 => 59,
        _ => 100,
    };
    assert!(checked > least, "scene {scene}: {checked} nodes");
    if scene == 8 {
        return worst;
    }
    // The recorded nodes are the sparse node map of the C++.
    let listed: std::collections::BTreeSet<_> = run
        .world
        .scm()
        .unwrap()
        .modified_nodes(true)
        .unwrap()
        .iter()
        .map(|n| index(f64::from(n.x), f64::from(n.y)))
        .collect();
    assert_eq!(listed, recorded, "recorded nodes of scene {scene}");
    // Every node that the C++ never recorded is untouched.
    let grid = run.world.scm().unwrap();
    let [columns, rows] = grid.dimensions();
    for row in 0..rows {
        for column in 0..columns {
            if !recorded.contains(&(column, row)) {
                let cell = grid.node(column, row).unwrap();
                assert_eq!((cell.level, cell.history), (0., Default::default()));
            }
        }
    }
    worst
}

#[test]
fn compiled_scm_terrain_matches_every_step_and_node() {
    let rows = rows();
    assert_eq!(rows.len(), include_str!("terrain-scm.csv").lines().count());
    for scene in 0..9 {
        let worst = replay(scene, &rows, 1.);
        println!("scene {scene}: largest scaled error {worst:.3e}");
    }
}

#[test]
fn a_changed_soil_modulus_fails_the_replay() {
    let rows = rows();
    let failed = std::panic::catch_unwind(|| replay(0, &rows, 1. + 1e-6));
    assert!(failed.is_err());
}

#[test]
fn invalid_domains_are_rejected_without_changing_the_grid() {
    let mut grid = Grid::new(Vec3::ZERO, 3, 3, 0.1, soil(0)).unwrap();
    let good = ActiveDomain {
        body: 0,
        center: Vec3::new(0.1, 0., 0.),
        dimensions: Vec3::new(0.2, 0., 0.3),
    };
    for bad in [
        Vec3::new(-1e-9, 1., 1.),
        Vec3::new(f64::NAN, 1., 1.),
        Vec3::new(1., f64::INFINITY, 1.),
    ] {
        assert!(!grid.add_active_domain(ActiveDomain {
            dimensions: bad,
            ..good
        }));
    }
    assert!(!grid.add_active_domain(ActiveDomain {
        center: Vec3::new(0., f64::NAN, 0.),
        ..good
    }));
    assert!(grid.active_domains().is_empty());
    for body in 0..1024 {
        assert!(grid.add_active_domain(ActiveDomain { body, ..good }));
    }
    assert!(!grid.add_active_domain(good));
    assert_eq!(grid.active_domains().len(), 1024);
    assert_eq!(grid.remove_active_domains(7), 1);
    assert_eq!(grid.remove_active_domains(7), 0);
    assert_eq!(grid.active_domains().len(), 1023);
}

#[test]
fn domains_survive_a_checkpoint_and_a_missing_body_rejects_the_grid() {
    let mut run = setup(3, 1.);
    for k in 0..5 {
        step(&mut run, 3, k);
    }
    let bytes = run.world.checkpoint().unwrap();
    let copy = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(
        copy.scm().unwrap().active_domains(),
        run.world.scm().unwrap().active_domains()
    );
    assert_eq!(copy.checkpoint().unwrap(), bytes);
    // Without domains the same step casts below the whole box.
    let mut open = copy.scm().unwrap().clone();
    assert_eq!(open.remove_active_domains(0), 2);
    assert_eq!(open.remove_active_domains(1), 2);
    let mut free = System::from_checkpoint(&bytes).unwrap();
    assert!(free.set_scm(Some(open)));
    let mut later = Run {
        world: copy,
        bodies: run.bodies.clone(),
    };
    step(&mut later, 3, 5);
    step(&mut run, 3, 5);
    assert_eq!(later.world.checkpoint(), run.world.checkpoint());
    let mut free = Run {
        world: free,
        bodies: run.bodies.clone(),
    };
    step(&mut free, 3, 5);
    assert!(free.world.scm().unwrap().stats().hits > run.world.scm().unwrap().stats().hits);

    // A domain on a body outside the world is refused; the grid stays.
    let mut grid = run.world.scm().unwrap().clone();
    assert!(grid.add_active_domain(ActiveDomain {
        body: 2,
        center: Vec3::ZERO,
        dimensions: Vec3::splat(1.),
    }));
    let before = run.world.checkpoint();
    assert!(!run.world.set_scm(Some(grid)));
    assert_eq!(run.world.checkpoint(), before);
}

#[test]
fn without_quirks_a_pressed_node_with_shear_history_has_no_traction() {
    let mut quirky = setup(5, 1.);
    let mut plain = setup(5, 1.);
    let mut grid = plain.world.scm().unwrap().clone();
    assert!(grid.compiled_quirks());
    grid.set_compiled_quirks(false);
    assert!(plain.world.set_scm(Some(grid)));
    for k in 0..30 {
        step(&mut quirky, 5, k);
        step(&mut plain, 5, k);
        let a = quirky.world.scm_load(0).unwrap();
        let b = plain.world.scm_load(0).unwrap();
        if k < 20 {
            assert_eq!((a.force, a.torque), (b.force, b.torque));
            continue;
        }
        // Straight down: only the normal stress remains without quirks.
        assert_eq!((b.force.x, b.force.y), (0., 0.));
        assert!(b.force.z > 0.);
        assert_eq!((a.force.y, a.force.z), (b.force.y, b.force.z));
        // The compiled class pushes along +X with the full Janosi stress
        // of every loaded node: tau = sigma tan(30°) (1 - exp(-j / 0.01)).
        let grid = quirky.world.scm().unwrap();
        let [columns, rows] = grid.dimensions();
        let mut expected = 0.;
        for row in 0..rows {
            for column in 0..columns {
                let cell = grid.node(column, row).unwrap();
                if cell.body.is_some() {
                    let j = cell.history.shear_displacement;
                    assert!(j > 0.);
                    expected += cell.stress.pressure
                        * 30f64.to_radians().tan()
                        * -(-j / 0.01f64).exp_m1()
                        * DELTA
                        * DELTA;
                }
            }
        }
        assert!((a.force.x - expected).abs() <= 1e-12 * expected, "{k}");
        assert!(a.force.x > 1.);
    }
    let bytes = quirky.world.checkpoint().unwrap();
    assert!(System::from_checkpoint(&bytes)
        .unwrap()
        .scm()
        .unwrap()
        .compiled_quirks());
}

// A primitive box pressed 2 cm into a flat 11 x 11 grid of 0.1 m spacing.
fn pressed_box(configure: impl FnOnce(&mut Grid)) -> System {
    let mut world = System::default();
    let id = world
        .add_body(Body::cuboid(100., Vec3::new(0., 0., 0.03), Vec3::new(0.3, 0.3, 0.1)).unwrap());
    world.body_mut(id).unwrap().velocity = Vec3::new(0.1, 0., -0.1);
    let mut grid = Grid::new(Vec3::new(-0.5, -0.5, 0.), 11, 11, 0.1, soil(0)).unwrap();
    grid.add_body(id, None, None).unwrap();
    configure(&mut grid);
    assert!(world.set_scm(Some(grid)));
    world.step(DT).unwrap();
    world
}

#[test]
fn test_height_boundary_and_node_lists_reject_bad_input_unchanged() {
    let mut grid = Grid::new(Vec3::new(-0.5, -0.5, 0.), 11, 11, 0.1, soil(0)).unwrap();
    grid.enable_visualization_mesh(true);
    let before = format!("{grid:?}");
    assert!(!grid.set_test_height(f64::NAN));
    assert!(!grid.set_test_height(f64::INFINITY));
    // ChAABB::IsInverted needs all three axes inverted.
    assert!(!grid.set_boundary(Vec3::splat(1.), Vec3::splat(-1.)));
    assert!(!grid.set_boundary(Vec3::new(f64::NAN, 0., 0.), Vec3::splat(1.)));
    let node = |x, y, level| NodeLevel { x, y, level };
    for bad in [
        vec![node(0, 0, 0.01), node(6, 0, 0.)],
        vec![node(0, -6, 0.)],
        vec![node(0, 0, f64::NAN)],
        vec![node(0, 0, 0.); chrono_rs::scm::MAX_NODE_LEVELS + 1],
    ] {
        assert!(!grid.set_modified_nodes(&bad));
    }
    assert!(chrono_rs::scm::PlotType::from_index(14).is_none());
    let settings = grid.visual_settings().unwrap().clone();
    for bad in [
        VisualSettings {
            min: f64::NAN,
            ..settings.clone()
        },
        VisualSettings {
            texture: Some((String::new(), 1., 1.)),
            ..settings.clone()
        },
        VisualSettings {
            texture: Some(("sand.png".into(), f32::NAN, 1.)),
            ..settings.clone()
        },
    ] {
        assert!(!grid.set_visual_settings(bad));
    }
    assert_eq!(format!("{grid:?}"), before);
    assert!(Grid::new(Vec3::ZERO, 3, 3, 0.1, soil(0))
        .unwrap()
        .visual_settings()
        .is_none());
    // Valid edits: the lattice of a centred grid puts node (0, 0) at the centre.
    assert!(grid.set_modified_nodes(&[node(-5, 5, -0.03), node(0, 0, 0.02)]));
    assert_eq!(grid.node(0, 10).unwrap().level, -0.03);
    assert_eq!(grid.node(5, 5).unwrap().level, 0.02);
    assert_eq!(grid.deformed_node_count(), 2);
    assert_eq!(grid.lattice_index(10, 0), Some([5, -5]));
    assert!(grid.modified_nodes(false).unwrap().is_empty());
}

#[test]
fn boundary_limits_the_rays_and_a_box_inverted_on_x_stops_them_all() {
    let open = pressed_box(|_| {});
    let stats = open.scm().unwrap().stats();
    assert_eq!(stats.ray_casts, 121);
    assert!(stats.hits >= 9);
    // Nodes with x <= 0.05 only: columns 0 to 5.
    let half = pressed_box(|g| assert!(g.set_boundary(Vec3::splat(-1.), Vec3::new(0.05, 1., 1.))));
    let grid = half.scm().unwrap();
    assert_eq!(grid.stats().ray_casts, 66);
    assert!(grid.stats().hits > 0 && grid.stats().hits < stats.hits);
    assert!(grid
        .modified_nodes(true)
        .unwrap()
        .iter()
        .all(|n| f64::from(n.x) * 0.1 <= 0.05));
    let none =
        pressed_box(|g| assert!(g.set_boundary(Vec3::new(1., -1., -1.), Vec3::new(-1., 1., 1.))));
    assert_eq!(none.scm().unwrap().stats(), Default::default());
}

#[test]
fn set_modified_nodes_clears_the_stress_and_history_of_a_loaded_node() {
    // SetModifiedNodes replaces the node record: NodeRecord(level, level, n).
    let world = pressed_box(|_| {});
    let mut grid = world.scm().unwrap().clone();
    let loaded = grid.node(5, 5).unwrap();
    assert!(loaded.stress.pressure > 0. && loaded.history.plastic_sinkage > 0.);
    assert!(grid.set_modified_nodes(&[NodeLevel {
        x: 0,
        y: 0,
        level: -0.01
    }]));
    let reset = grid.node(5, 5).unwrap();
    assert_eq!(reset.level, -0.01);
    assert_eq!(reset.stress, Default::default());
    assert_eq!(reset.history, Default::default());
}

#[test]
fn each_side_of_the_boundary_limits_its_own_axis() {
    // Distinct limits on the four sides: x in [-0.25, 0.32] keeps columns
    // -0.2 to 0.3 (6), y in [-0.15, 0.12] rows -0.1 to 0.1 (3).
    let boxed = pressed_box(|g| {
        assert!(g.set_boundary(Vec3::new(-0.25, -0.15, -1.), Vec3::new(0.32, 0.12, 1.)))
    });
    let grid = boxed.scm().unwrap();
    assert_eq!(grid.stats().ray_casts, 18);
    assert!(grid.modified_nodes(true).unwrap().iter().all(|n| {
        let (x, y) = (f64::from(n.x) * 0.1, f64::from(n.y) * 0.1);
        (-0.25..=0.32).contains(&x) && (-0.15..=0.12).contains(&y)
    }));
}

#[test]
fn a_higher_test_height_records_nodes_under_a_body_further_above() {
    // The box bottom is 2 cm below the surface: a 1 cm test height still
    // casts from below it, a -3 cm one starts the rays under the box.
    let low = pressed_box(|g| assert!(g.set_test_height(-0.03)));
    assert_eq!(low.scm().unwrap().stats().hits, 0);
    let high = pressed_box(|g| assert!(g.set_test_height(0.01)));
    assert_eq!(high.scm().unwrap().test_height(), 0.01);
    assert!(high.scm().unwrap().stats().hits >= 9);
}

#[test]
fn cosimulation_reports_loads_without_applying_them() {
    let applied = pressed_box(|_| {});
    let cosim = pressed_box(|g| g.set_cosimulation_mode(true));
    let id = 0;
    assert_eq!(applied.scm_load(id), cosim.scm_load(id));
    assert!(applied.scm_load(id).unwrap().force.z > 0.);
    let v = |w: &System| w.body(id).unwrap().velocity;
    assert_eq!(v(&cosim), Vec3::new(0.1, 0., -0.1));
    assert!(v(&applied).z > -0.1);
}

#[test]
fn settings_mesh_and_set_nodes_survive_a_checkpoint() {
    let mut run = setup(7, 1.);
    for k in 0..35 {
        step(&mut run, 7, k);
    }
    let bytes = run.world.checkpoint().unwrap();
    let copy = System::from_checkpoint(&bytes).unwrap();
    let (a, b) = (run.world.scm().unwrap(), copy.scm().unwrap());
    assert_eq!(copy.checkpoint().unwrap(), bytes);
    assert_eq!(b.test_height(), 0.06);
    assert_eq!(b.boundary(), a.boundary());
    assert_eq!(b.visual_settings(), a.visual_settings());
    assert_eq!(b.modified_nodes(true), a.modified_nodes(true));
    assert_eq!(b.write_mesh(), a.write_mesh());
    let mut later = Run {
        world: copy,
        bodies: run.bodies.clone(),
    };
    for k in 35..60 {
        step(&mut later, 7, k);
        step(&mut run, 7, k);
    }
    assert_eq!(later.world.checkpoint(), run.world.checkpoint());
}

#[test]
fn without_wireframe_a_set_node_takes_the_mean_of_its_face_normals() {
    let node = |x, y, level| NodeLevel { x, y, level };
    let mut grid = Grid::new(Vec3::new(-1., -1., 0.), 3, 3, 1., soil(0)).unwrap();
    grid.enable_visualization_mesh(true);
    let mut solid = grid.clone();
    let settings = solid.visual_settings().unwrap().clone();
    assert!(solid.set_visual_settings(VisualSettings {
        wireframe: false,
        ..settings
    }));
    for g in [&mut grid, &mut solid] {
        assert!(g.set_modified_nodes(&[node(0, 0, 1.)]));
    }
    assert_eq!(grid.visualization_mesh().unwrap().normals[4], Vec3::Z);
    // Centre of a 3 x 3 grid of unit spacing raised by 1: of its six faces
    // four tilt along one axis, unit normals (±1, 0, 1)/√2 and (0, ±1, 1)/√2,
    // and two along a diagonal, (1, -1, 1)/√3 and (-1, 1, 1)/√3. X and Y cancel.
    let n = solid.visualization_mesh().unwrap().normals[4];
    let r = std::f64::consts::FRAC_1_SQRT_2;
    let s3 = 1. / 3f64.sqrt();
    let expected = Vec3::new(0., 0., (2. * s3 + 4. * r) / 6.);
    assert!((n - expected).norm() < 1e-15, "{n:?} vs {expected:?}");
}

#[test]
fn island_plot_marks_loaded_nodes_red_and_the_erosion_domain_black() {
    let mut run = setup(4, 1.);
    let mut grid = run.world.scm().unwrap().clone();
    grid.enable_visualization_mesh(true);
    assert!(grid.set_visual_settings(VisualSettings {
        plot: PlotType::IslandId,
        ..VisualSettings::default()
    }));
    assert!(run.world.set_scm(Some(grid)));
    for k in 0..30 {
        step(&mut run, 4, k);
    }
    let grid = run.world.scm().unwrap();
    assert!(grid.erosion_node_count() > 0);
    let mesh = grid.visualization_mesh().unwrap();
    let modified = grid.modified_nodes(false).unwrap();
    let (mut red, mut black) = (0, 0);
    for n in &modified {
        let (c, w) = index(f64::from(n.x), f64::from(n.y));
        let colour = mesh.colors[w * (2 * NX as usize + 1) + c];
        if grid.node(c, w).unwrap().stress.pressure > 0. {
            assert_eq!(colour, [1., 0., 0.]);
            red += 1;
        } else {
            assert_eq!(colour, [0., 0., 0.]);
            black += 1;
        }
    }
    assert!(red > 0 && black > 0, "{red} loaded, {black} eroded");
}

#[test]
fn the_domain_test_casts_from_the_test_height() {
    // A domain from z = -0.58 to -0.42 below a body at the surface: rays
    // reach upward only, so a ray from 0.4 m below the surface (default
    // 10 cm test height) starts above the box and is not cast, while one
    // from 0.44 m below (6 cm) starts inside it.
    let casts = |height: f64| {
        let world = pressed_box(|g| {
            assert!(g.set_test_height(height));
            assert!(g.add_active_domain(ActiveDomain {
                body: 0,
                center: Vec3::new(0., 0., -0.53),
                dimensions: Vec3::new(0.45, 0.45, 0.16),
            }));
        });
        world.scm().unwrap().stats().ray_casts
    };
    assert_eq!(casts(0.1), 0);
    // Nodes within ±0.225 m of the box centre: 5 x 5.
    assert_eq!(casts(0.06), 25);
}
