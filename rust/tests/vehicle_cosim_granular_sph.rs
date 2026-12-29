//! The granular SPH terrain node of the vehicle co-simulation behind the
//! [Terrain] interface, against src/tests/rust/vehicle-cosim-granular-sph.sh
//! (vehicle-cosim-granular-sph.csv). Every exchange writes the reference
//! state of each proxy; the particles and the obstacle run free through the
//! 48 terrain steps of a scene, or through two steps of the cohesive soil: see
//! the generator for the noise that the compiled code amplifies after it.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::utils::{BoxShape, ContactMaterial, CylinderShape, SphereShape};
use chrono_rs::physics::System;
use chrono_rs::surface::TriangleMesh;
use chrono_rs::vehicle_cosim::*;

const CSV: &str = include_str!("vehicle-cosim-granular-sph.csv");
/// Step of an exchange and of the terrain, in s.
const DT: f64 = 1e-3;
const STEP: f64 = 2.5e-4;

/// Bounds of the entries of [Errors] in their order. Measured: 7.2e-16,
/// 3.3e-15, 1.0e-15, 2.6e-14, 6.2e-17, 1.1e-14 and 2.5e-5. The last is the
/// exchange after the second step of the cohesive soil. The compiled forces
/// themselves move by 1.4e-3 N and 3.5e-5 N m there when the generator contracts
/// multiply-adds (-mfma -ffp-contract=fast), the port differs by 2.0e-3 N and
/// 8.9e-5 N m, and a tenth of the cohesion moves them by 0.6 N.
const TOL: [f64; 7] = [5e-15, 2e-14, 1e-14, 2e-13, 5e-16, 1e-13, 1e-4];

const PATCH: &str = r#"{ "Type": "GRANULAR_SPH",
  "Patch dimensions": { "Length": 0.48, "Width": 0.32, "Depth": 0.12 },
  "Granular material": { "Radius": 0.02, "Density": 1700, "Cohesion": 0 } }"#;
const FILES: &str = r#"{ "Type": "GRANULAR_SPH",
  "Patch data files": { "SPH particles file": "sph.txt", "BCE markers file": "bce.txt", "Path file": "path.txt" },
  "Granular material": { "Radius": 0.02, "Density": 1500, "Cohesion": 0 } }"#;
const PATH: &str = "3 3\n0 0 0\n0.2 0.01 0.02\n0.4 0.05 0.04\n";

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn body_state(v: &[f64]) -> BodyState {
    BodyState {
        pos: vec3(v),
        rot: Quat::new(v[3], v[4], v[5], v[6]),
        lin_vel: vec3(&v[7..]),
        ang_vel: vec3(&v[10..]),
    }
}

/// Rows of a kind and scene, without these two columns.
fn rows(kind: &str, scene: usize) -> Vec<Vec<&'static str>> {
    let head = format!("{kind},{scene},");
    let rows = CSV.lines().filter_map(|l| l.strip_prefix(&head));
    rows.map(|l| l.split(',').filter(|x| !x.is_empty()).collect())
        .collect()
}

fn numbers(kind: &str, scene: usize) -> Vec<Vec<f64>> {
    let rows = rows(kind, scene);
    let row = |r: &Vec<&str>| r.iter().map(|x| x.parse().unwrap()).collect();
    rows.iter().map(row).collect()
}

fn decode(hex: &str) -> String {
    let byte = |i: usize| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
    String::from_utf8((0..hex.len() / 2).map(byte).collect()).unwrap()
}

/// The lines after the first in sorted order.
fn sorted(text: &str) -> String {
    let mut lines: Vec<&str> = text.lines().collect();
    if let Some(rest) = lines.get_mut(1..) {
        rest.sort_unstable();
    }
    lines.iter().map(|l| format!("{l}\n")).collect()
}

const SOFT: ContactMaterial = ContactMaterial {
    mu: 0.7,
    cr: 0.2,
    young: 1e6,
    poisson: 0.3,
    kn: 4e4,
    gn: 60.,
    kt: 3e4,
    gt: 25.,
};
const HARD: ContactMaterial = ContactMaterial {
    mu: 0.4,
    cr: 0.1,
    young: 5e6,
    poisson: 0.25,
    kn: 9e4,
    gn: 80.,
    kt: 5e4,
    gt: 40.,
};

fn sphere(pos: Vec3, radius: f64) -> SphereShape {
    SphereShape {
        pos,
        radius,
        material: 0,
        color: None,
    }
}

fn wheel() -> CosimGeometry {
    CosimGeometry {
        materials: vec![SOFT],
        cylinders: vec![CylinderShape {
            pos: Vec3::ZERO,
            rot: Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
            radius: 0.09,
            length: 0.1,
            material: 0,
            color: None,
        }],
        ..CosimGeometry::default()
    }
}

fn block() -> CosimGeometry {
    CosimGeometry {
        materials: vec![HARD],
        boxes: vec![BoxShape {
            pos: Vec3::new(0.01, 0., 0.),
            rot: Quat::from_axis_angle(Vec3::Z, 0.3),
            dims: Vec3::new(0.1, 0.08, 0.06),
            material: 0,
            color: None,
        }],
        spheres: vec![sphere(Vec3::new(0., 0., 0.04), 0.05)],
        ..CosimGeometry::default()
    }
}

fn ball() -> CosimGeometry {
    CosimGeometry {
        materials: vec![HARD],
        spheres: vec![sphere(Vec3::ZERO, 0.06)],
        ..CosimGeometry::default()
    }
}

/// The bent sheet of the generator; `ordered` numbers the vertices in the
/// order of the faces.
fn sheet(s: f64, ordered: bool) -> CosimGeometry {
    let mut vertices = Vec::new();
    for j in 0..3 {
        for i in 0..4 {
            let (x, y) = ((f64::from(i) - 1.5) * s, (f64::from(j) - 1.) * s);
            vertices.push(Vec3::new(x, y, 0.4 * (x * x + 0.7 * y * y)));
        }
    }
    let mut faces = Vec::new();
    for a in [0, 1, 2, 4, 5, 6] {
        faces.push([a, a + 1, a + 5]);
        faces.push([a, a + 5, a + 4]);
    }
    if ordered {
        let mut order: Vec<i32> = Vec::new();
        for &v in faces.iter().flatten() {
            if !order.contains(&v) {
                order.push(v);
            }
        }
        vertices = order.iter().map(|&v| vertices[v as usize]).collect();
        for v in faces.iter_mut().flatten() {
            *v = order.iter().position(|o| o == v).unwrap() as i32;
        }
    }
    CosimGeometry {
        materials: vec![SOFT],
        meshes: vec![CosimMesh {
            vertices,
            face_vertices: faces,
            ..CosimMesh::default()
        }],
        ..CosimGeometry::default()
    }
}

fn setup(mesh: bool, geometry: Vec<CosimGeometry>, locations: Vec<Vec3>) -> TerrainSetup {
    let kind = if mesh {
        InterfaceType::Mesh
    } else {
        InterfaceType::Body
    };
    TerrainSetup {
        wheeled: true,
        interface: Some(kind),
        object_map: (0..geometry.len()).collect(),
        load_mass: (0..geometry.len()).map(|i| 20. + 5. * i as f64).collect(),
        geometry,
        locations,
    }
}

/// block.obj of the generator, in single precision as Chrono reads it.
fn cube() -> TriangleMesh {
    let at = |b: usize| f64::from(if b == 0 { -0.075_f32 } else { 0.075 });
    let v = (0..8).map(|i| Vec3::new(at(i & 1), at(i & 2), at(i & 4)));
    let faces = [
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
    TriangleMesh::new(v.collect(), faces.to_vec()).unwrap()
}

fn obstacle() -> RigidObstacle {
    RigidObstacle {
        mesh: cube(),
        name: "block".into(),
        density: 900.,
        position: Vec3::new(0.34, 0., 0.13),
        rotation: Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
        box_center: Vec3::ZERO,
        box_dimensions: Vec3::splat(0.15),
        material: HARD,
    }
}

/// sph.txt and bce.txt of the generator: a bed with a step in its floor.
fn point_files() -> [String; 2] {
    let (mut sph, mut bce) = (String::new(), String::new());
    for i in -2..13 {
        for j in -6..7i32 {
            for k in -2..4 {
                let floor = i32::from(i > 5);
                let column = (1..=9).contains(&i) && j.abs() <= 3;
                let line = format!("{i} {j} {k}\n");
                if column && (floor..=2 + floor).contains(&k) {
                    sph += &line;
                } else if !column || k < floor {
                    bce += &line;
                }
            }
        }
    }
    [sph, bce]
}

fn patch(quirks: bool) -> GranularSphTerrain {
    let mut t = GranularSphTerrain::from_json(PATCH, quirks).unwrap();
    t.step_size = STEP;
    t
}

/// cohesive.json of the generator.
fn cohesive() -> GranularSphTerrain {
    let mut t = patch(false);
    t.cohesion = 300.;
    t
}

/// The terrain, not initialized, and the objects of a scene.
fn scene(k: usize) -> (GranularSphTerrain, TerrainSetup) {
    let v = Vec3::new;
    match k {
        0 | 6 => (
            if k == 0 { patch(false) } else { cohesive() },
            setup(
                false,
                vec![wheel(), block()],
                vec![v(0.14, 0.04, 0.19), v(0.36, -0.04, 0.15)],
            ),
        ),
        1 | 2 => {
            let mut t = patch(k == 2);
            t.add_obstacle(obstacle()).unwrap();
            let at = vec![v(0.34, 0.01, 0.273), v(0.12, 0.04, 0.19)];
            (t, setup(false, vec![ball(), wheel()], at))
        }
        3 | 4 => {
            let sheets = vec![sheet(0.07, k == 3), sheet(0.05, k == 3)];
            let at = vec![v(0.14, 0., 0.12), v(0.36, 0.02, 0.13)];
            (patch(k == 4), setup(true, sheets, at))
        }
        _ => {
            let mut t = GranularSphTerrain::from_json(FILES, false).unwrap();
            t.step_size = STEP;
            let [sph, bce] = point_files();
            assert!(t.set_patch_files(&sph, &bce, PATH));
            (t, setup(false, vec![ball()], vec![v(0.2, 0., 0.13)]))
        }
    }
}

/// The largest errors of a scene.
#[derive(Clone, Copy, Debug, Default)]
struct Errors {
    /// Force and moment on an object, or force on a vertex, over the largest
    /// reference of the scene.
    force: f64,
    moment: f64,
    /// Obstacle: position (m) and quaternion, velocity (m/s, rad/s).
    pose: f64,
    speed: f64,
    /// Particles: position (m), then velocity (m/s) and density and pressure
    /// over 1000 kg/m³ and the largest pressure.
    particle: f64,
    flow: f64,
    /// Force and moment that depend on the cohesion.
    cohesive: f64,
}

fn replay(k: usize) -> Errors {
    let (mut t, objects) = scene(k);
    let n = objects.locations.len();
    let mesh = objects.interface == Some(InterfaceType::Mesh);
    t.on_initialize(&objects).unwrap();
    let p = &numbers("P", k)[0];
    let path: Vec<f64> = t.path().iter().flat_map(|v| [v.x, v.y, v.z]).collect();
    assert_eq!(p[0] != 0., t.supports_mesh());
    assert_eq!(p[1..4], [t.length, t.width, t.init_height()]);
    assert_eq!(path, p[4..], "scene {k} path");
    assert_eq!(t.settings_info(), decode(rows("J", k)[0][0]));
    // The files before the first exchange. The C++ numbers them by a counter of the process.
    let mut files = t.output_files(k as u32).unwrap();
    files.push(("vis_00000.csv".into(), t.visualization_file().unwrap()));
    let want = rows("Q", k);
    for row in &want {
        let file = files.iter().find(|f| f.0 == row[0]);
        let text = &file
            .unwrap_or_else(|| panic!("scene {k}: no file {}", row[0]))
            .1;
        let hex = row.get(1).copied().unwrap_or("");
        assert_eq!(sorted(text), decode(hex), "scene {k} {}", row[0]);
    }
    assert_eq!(files.len(), want.len(), "scene {k}");

    let before = t.fluid().unwrap().state().position.clone();
    let states = numbers(if mesh { "V" } else { "X" }, k);
    // With the quirks the compiled node reports no vertex force.
    let kind = match (mesh, k) {
        (true, 4) => "N",
        (true, _) => "A",
        _ => "F",
    };
    let forces = numbers(kind, k);
    let obstacles = numbers("O", k);
    let largest = |at: usize| {
        let each = forces
            .iter()
            .flat_map(|f| f[2..].chunks(if mesh { 4 } else { 9 }));
        each.map(|f| vec3(&f[at..]).norm()).fold(1e-3, f64::max)
    };
    let (force, moment) = (
        largest(if mesh { 1 } else { 3 }),
        if mesh { 1. } else { largest(6) },
    );
    let mut e = Errors::default();
    let count = states.len() / n;
    assert_eq!(count, if k == 6 { 3 } else { 12 });
    let mut flow = None;
    for step in 0..count {
        for i in 0..n {
            let row = step * n + i;
            assert_eq!(states[row][..2], [step as f64, i as f64]);
            assert_eq!(forces[row][..2], [step as f64, i as f64]);
            let (s, f) = (&states[row][2..], &forces[row][2..]);
            if mesh {
                let v: Vec<Vec3> = s.chunks(3).map(vec3).collect();
                let (vpos, vvel) = v.split_at(v.len() / 2);
                let (vpos, vvel) = (vpos.to_vec(), vvel.to_vec());
                assert!(t.move_mesh(i, &MeshState { vpos, vvel }));
                let c = t.mesh_force(i);
                let ids: Vec<f64> = c.vidx.iter().map(|&v| f64::from(v)).collect();
                let want: Vec<f64> = f.chunks(4).map(|c| c[0]).collect();
                assert_eq!(ids, want, "scene {k} exchange {step} object {i}");
                for (a, b) in c.vforce.iter().zip(f.chunks(4)) {
                    e.force = e.force.max((*a - vec3(&b[1..])).norm() / force);
                }
            } else {
                assert!(t.move_body(i, &body_state(s)));
                let c = t.rigid_force(i);
                assert_eq!(c.point, vec3(f));
                let df = (c.force - vec3(&f[3..])).norm() / force;
                let dm = (c.moment - vec3(&f[6..])).norm() / moment;
                if k == 6 && step == 2 {
                    e.cohesive = e.cohesive.max(df).max(dm);
                } else {
                    e.force = e.force.max(df);
                    e.moment = e.moment.max(dm);
                }
            }
        }
        if k == 6 && step == 1 {
            flow = Some(t.fluid().unwrap().state().clone());
        } else if k == 6 && step == 2 {
            break;
        }
        t.advance(if k == 6 { STEP } else { DT }).unwrap();
        if let Some(row) = obstacles.get(step) {
            let (a, b) = (t.obstacle(0).unwrap(), body_state(&row[2..]));
            let turn = (a.rot.conjugate() * b.rot).vector().norm();
            e.pose = e.pose.max((a.pos - b.pos).norm()).max(2. * turn);
            let speed = (a.lin_vel - b.lin_vel)
                .norm()
                .max((a.ang_vel - b.ang_vel).norm());
            e.speed = e.speed.max(speed);
        }
    }
    let particles = numbers("D", k);
    let now = flow.unwrap_or_else(|| t.fluid().unwrap().state().clone());
    let count = t.fluid().unwrap().counts().fluid;
    assert_eq!(count, particles.len(), "scene {k}");
    let key = |p: Vec3| [p.x, p.y, p.z].map(|x| (x * 1e6).round() as i64);
    let mut order: Vec<usize> = (0..count).collect();
    order.sort_by_key(|&i| key(before[i]));
    let pressure = particles.iter().map(|r| r[10].abs()).fold(1., f64::max);
    for (row, &i) in particles.iter().zip(&order) {
        assert_eq!(key(vec3(row)), key(before[i]));
        e.particle = e.particle.max((now.position[i] - vec3(&row[3..])).norm());
        let rho = now.rho_pres_mu[i];
        e.flow = e
            .flow
            .max((now.velocity[i] - vec3(&row[6..])).norm())
            .max((rho[0] - row[9]).abs() / 1e3)
            .max((rho[1] - row[10]).abs() / pressure);
    }
    // The obstacle in vis_00003.dat, six digits of the state after the last exchange.
    if let Some(row) = rows("K", k).first() {
        let want = decode(row[0]);
        // The header, an empty line and the row of the body.
        let body = want.lines().nth(2).unwrap();
        let id = body.split(',').next().unwrap().parse().unwrap();
        let text = t.obstacle_file(id).unwrap();
        compare_text(&text, &want);
    }
    e
}

/// Equal words, and numbers within one unit of the sixth digit.
fn compare_text(a: &str, b: &str) {
    assert_eq!(a.lines().count(), b.lines().count());
    for (a, b) in a.lines().zip(b.lines()) {
        let (a, b): (Vec<_>, Vec<_>) = (a.split(',').collect(), b.split(',').collect());
        assert_eq!(a.len(), b.len());
        for (a, b) in a.iter().zip(&b) {
            match (a.trim().parse::<f64>(), b.trim().parse::<f64>()) {
                (Ok(x), Ok(y)) => assert!((x - y).abs() <= 1e-5 * y.abs().max(1e-6), "{a} {b}"),
                _ => assert_eq!(a, b),
            }
        }
    }
}

fn check(k: usize) {
    let e = replay(k);
    let all = [
        e.force, e.moment, e.pose, e.speed, e.particle, e.flow, e.cohesive,
    ];
    for (i, (e, tol)) in all.iter().zip(TOL).enumerate() {
        assert!(*e <= tol, "scene {k} entry {i}: {e:e} above {tol:e}");
    }
}

#[test]
fn primitive_proxies_match_the_compiled_node() {
    check(0);
}

#[test]
fn obstacle_with_contact_matches_the_compiled_node_with_a_collision_system() {
    check(1);
}

#[test]
fn obstacle_without_contact_matches_the_compiled_node() {
    check(2);
}

#[test]
fn mesh_proxies_match_the_compiled_accumulators() {
    check(3);
}

#[test]
fn mesh_proxies_with_the_quirks_match_the_compiled_node() {
    check(4);
}

#[test]
fn particle_files_match_the_compiled_node() {
    check(5);
}

#[test]
fn two_steps_of_cohesive_soil_matches_the_compiled_node() {
    check(6);
}

/// Everything that a refused call could change.
fn snapshot(t: &GranularSphTerrain) -> String {
    let fluid = t.fluid().map(|f| (f.state().position.clone(), f.counts()));
    let bodies = t.system().map(System::bodies);
    let sizes = [t.length, t.width, t.depth, t.radius, t.density, t.cohesion];
    format!("{sizes:?} {:?} {fluid:?} {bodies:?}", t.path())
}

#[test]
fn new_has_the_default_material() {
    let t = GranularSphTerrain::new(2., 1., 0.5).unwrap();
    assert_eq!([t.radius, t.density, t.cohesion], [0.01, 2000., 0.]);
    assert_eq!((t.init_height(), t.supports_mesh()), (0.5, true));
    let path = [0., 1., 2.].map(|x| Vec3::new(x, 0., 0.5));
    assert_eq!(t.path(), path);
}

/// `m_specfile` is stored and never read.
#[test]
fn sph_sections_change_nothing() {
    let sections = "\"SPH Parameters\": {\"Epsilon\": 0.5, \"Artificial viscosity alpha\": 0.9}, \
                    \"Elastic SPH\": {\"Young modulus\": 5e6}, \"Type\"";
    let run = |text: &str| {
        let mut t = GranularSphTerrain::from_json(text, false).unwrap();
        t.step_size = STEP;
        t.on_initialize(&scene(0).1).unwrap();
        t.advance(DT).unwrap();
        (t.fluid().unwrap().state().clone(), t.rigid_force(0).force)
    };
    assert!(run(PATCH) == run(&PATCH.replacen("\"Type\"", sections, 1)));
}

#[test]
fn refused_specifications() {
    let parse = |text: &str| GranularSphTerrain::from_json(text, false);
    assert!(parse(PATCH).is_ok() && parse(FILES).is_ok());
    for (from, to) in [
        ("GRANULAR_SPH", "GRANULAR_DEM"),
        ("\"Length\": 0.48", "\"Length\": 0"),
        ("\"Width\": 0.32", "\"Width\": -1"),
        (", \"Depth\": 0.12", ""),
        ("\"Radius\": 0.02", "\"Radius\": 0"),
        ("\"Density\": 1700", "\"Density\": 1e999"),
        ("\"Cohesion\": 0", "\"Cohesion\": -1"),
        (", \"Cohesion\": 0", ""),
        ("Granular material", "Material"),
        ("Patch dimensions", "Dimensions"),
    ] {
        assert!(PATCH.contains(from));
        assert!(parse(&PATCH.replace(from, to)).is_err(), "{from} -> {to}");
    }
    assert!(parse(&FILES.replace("Path file", "Path")).is_err());
    assert!(parse("").is_err());
    for size in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(GranularSphTerrain::new(1., 1., size).is_none());
    }
}

#[test]
fn refused_calls_leave_the_terrain_unchanged() {
    // Before the initialization.
    let (mut t, objects) = scene(1);
    let before = snapshot(&t);
    assert!(t.advance(DT).is_err());
    assert!(!t.move_body(0, &BodyState::default()));
    assert!(!t.set_obstacle(0, &BodyState::default()));
    assert!(!t.set_patch_files("0 0 0\n", "", PATH));
    assert!(t.obstacle(0).is_none() && t.obstacle_file(1).is_none());
    assert!(t.output_files(0).is_none() && t.visualization_file().is_none());
    for density in [0., -1., f64::NAN] {
        let bad = RigidObstacle {
            density,
            ..obstacle()
        };
        assert!(t.add_obstacle(bad).is_err());
    }
    let mut hull = objects.clone();
    hull.geometry[0].hulls = 1;
    let mut far = objects.clone();
    far.locations[0].x = f64::NAN;
    let mut unmapped = objects.clone();
    unmapped.object_map[1] = 2;
    for bad in [hull, far, unmapped] {
        assert!(t.on_initialize(&bad).is_err());
    }
    // More particles than the solver holds.
    let mut large = patch(false);
    (large.length, large.radius) = (1e3, 1e-3);
    assert!(large.on_initialize(&objects).is_err());
    // An obstacle below the particle spacing.
    let mut thin = patch(false);
    let small = cube().vertices().iter().map(|&v| v * 0.1).collect();
    thin.add_obstacle(RigidObstacle {
        mesh: TriangleMesh::new(small, cube().faces().to_vec()).unwrap(),
        ..obstacle()
    })
    .unwrap();
    let error = thin.on_initialize(&objects).unwrap_err();
    assert!(format!("{error:?}").contains("not watertight"), "{error:?}");
    assert_eq!(snapshot(&t), before);

    // After it.
    t.on_initialize(&objects).unwrap();
    t.advance(DT).unwrap();
    let before = snapshot(&t);
    let good = body_state(&numbers("X", 1)[0][2..]);
    let bad = BodyState {
        pos: Vec3::new(f64::INFINITY, 0., 0.),
        ..good
    };
    assert!(t.on_initialize(&objects).is_err());
    assert!(t.add_obstacle(obstacle()).is_err());
    assert!(!t.move_body(0, &bad) && !t.move_body(2, &good));
    assert!(!t.set_obstacle(0, &bad) && !t.set_obstacle(1, &good));
    assert!(!t.move_mesh(0, &MeshState::default()));
    // The last one takes one substep more than MAX_HEAVY_SUBSTEPS.
    for step in [0., -1., f64::NAN, f64::INFINITY, 4097. * STEP] {
        assert!(t.advance(step).is_err(), "{step}");
    }
    assert!(t.obstacle_file(i32::MAX).is_some() && t.obstacle(1).is_none());
    assert_eq!(snapshot(&t), before);
    // A step that fails gives the state before it back.
    let fast = BodyState {
        lin_vel: Vec3::new(1e200, 0., 0.),
        ..good
    };
    assert!(t.move_body(0, &fast));
    let before = snapshot(&t);
    assert!(t.advance(DT).is_err());
    assert_eq!(snapshot(&t), before);
    assert!(t.move_body(0, &good));
    t.advance(DT).unwrap();

    // Mesh states and patch files.
    let (mut t, objects) = scene(3);
    t.on_initialize(&objects).unwrap();
    let before = snapshot(&t);
    let state = |n: usize, x: f64| MeshState {
        vpos: vec![Vec3::new(x, 0., 0.); n],
        vvel: vec![Vec3::ZERO; n],
    };
    assert!(!t.move_mesh(0, &state(11, 0.)) && !t.move_mesh(2, &state(12, 0.)));
    assert!(!t.move_mesh(0, &state(12, f64::NAN)) && !t.move_body(0, &good));
    assert_eq!(snapshot(&t), before);
    let mut t = GranularSphTerrain::from_json(FILES, false).unwrap();
    let objects = scene(5).1;
    assert!(t.on_initialize(&objects).is_err(), "no files yet");
    let [sph, bce] = point_files();
    for (sph, path) in [
        ("", PATH),
        ("1 2\n", PATH),
        (&sph[..], "1 3\n0 0 0\n"),
        (&sph, "x"),
    ] {
        assert!(!t.set_patch_files(sph, &bce, path));
        assert!(t.path().is_empty());
    }
    assert!(t.set_patch_files(&sph, &bce, PATH));
}

#[test]
fn sph_obstacle_markers_and_embedded_particles_are_independent_of_obj_origin() {
    let (_, setup) = scene(1);
    let build = |shift: Vec3| {
        let mut t = patch(false);
        let mut o = obstacle();
        let vertices = o.mesh.vertices().iter().map(|&p| p + shift).collect();
        o.mesh.replace_vertices(vertices).unwrap();
        o.position -= o.rotation.rotate(shift);
        o.box_center += shift;
        t.add_obstacle(o.clone()).unwrap();
        t.on_initialize(&setup).unwrap();
        assert!((t.obstacle(0).unwrap().pos - o.position).norm() < 1e-12);
        let b = t.system().unwrap().body(0).unwrap();
        assert!((b.position - obstacle().position).norm() < 1e-12);
        let fluid = t.fluid().unwrap();
        assert!(fluid.num_body_markers(0).unwrap() > 0);
        fluid.state().position.clone()
    };
    let centered = build(Vec3::ZERO);
    let shifted = build(Vec3::X);
    assert_eq!(centered.len(), shifted.len());
    for (a, b) in centered.into_iter().zip(shifted) {
        assert!((a - b).norm() < 1e-12);
    }
}
