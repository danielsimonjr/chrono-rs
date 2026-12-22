//! Replays `terrain-scm.csv` from the compiled SCMTerrain (SCMTerrain.cpp,
//! src/tests/rust/terrain-scm.sh): triangle-mesh bodies with imposed motion on
//! a flat patch, through the double-precision reference ray cast of the active
//! domains. Each step compares the body force and torque, the ray hit, patch
//! and active node counts and every loaded node; the end of each scene
//! compares the history of every recorded node.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    scm::{Grid, Material, Mesh},
    soil::Soil,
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
    grid.add_body(bodies[0], Some(wheel(0.3, 0.125, 20)), None)
        .unwrap();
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
    impose(&mut run.world, run.bodies[0], scm, wheel_pose(k, x0, y0));
    if scene == 1 {
        impose(&mut run.world, run.bodies[1], scm, box_pose(k));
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
    for r in rows.iter().filter(|r| r[1] as usize == scene) {
        let kind = r[0] as usize;
        if kind != 3 && r[2] as usize != k {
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
            _ => {
                let (c, w) = index(r[2], r[3]);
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
    assert!(checked > 100, "scene {scene}: {checked} nodes");
    worst
}

#[test]
fn compiled_scm_terrain_matches_every_step_and_node() {
    let rows = rows();
    assert_eq!(rows.len(), include_str!("terrain-scm.csv").lines().count());
    for scene in 0..3 {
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
