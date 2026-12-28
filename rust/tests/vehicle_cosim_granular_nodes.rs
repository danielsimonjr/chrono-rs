//! `ChVehicleCosimTerrainNodeGranularOMP` with rigid obstacles, rigid proxies
//! and a mesh object, and its settings, against
//! src/tests/rust/vehicle-cosim-granular-nodes.sh
//! (vehicle-cosim-granular-nodes.csv): one free run of each scene from its
//! generated bed, no state taken from the reference but those of the proxies.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::utils::{ContactMaterial, SphereShape};
use chrono_rs::multicore_contact::smc::{Displacement, ForceModel};
use chrono_rs::physics::contact_material::ContactMethod;
use chrono_rs::surface::ConnectedAsset;
use chrono_rs::synchrono::lanes::barycentric;
use chrono_rs::vehicle_cosim::*;

const LEGACY: &str = include_str!("vehicle-cosim-granular-nodes-legacy.txt");
const CSV: &str = include_str!("vehicle-cosim-granular-nodes.csv");
/// Largest error of a force or moment over the largest one of its object.
/// Measured: 0.
const LOAD_TOL: f64 = 1e-12;
/// Largest error of an obstacle in position (m), quaternion, velocity (m/s)
/// and angular velocity (rad/s), and of the bed in height (m), kinetic
/// energy (J), packing density and depth (m). The corrected wedge differs by less than 1e-15.
const STATE_TOL: f64 = 1e-12;
const DT: f64 = 1e-3;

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
fn rows(csv: &'static str, kind: &str, scene: usize) -> Vec<Vec<&'static str>> {
    let head = format!("{kind},{scene},");
    let rows = csv.lines().filter_map(|l| l.strip_prefix(&head));
    rows.map(|l| l.split(',').collect()).collect()
}

fn numbers(csv: &'static str, kind: &str, scene: usize) -> Vec<Vec<f64>> {
    let rows = rows(csv, kind, scene);
    let row = |r: &Vec<&str>| r.iter().map(|x| x.parse().unwrap()).collect();
    rows.iter().map(row).collect()
}

/// The text of the `k`-th hex row of a kind.
fn text(csv: &'static str, kind: &str, scene: usize, k: usize) -> String {
    unhex(rows(csv, kind, scene)[k][0])
}

fn unhex(hex: &str) -> String {
    let byte = |i: usize| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
    String::from_utf8((0..hex.len() / 2).map(byte).collect()).unwrap()
}

fn soft() -> ContactMaterial {
    ContactMaterial {
        mu: 0.7,
        cr: 0.2,
        young: 1e6,
        poisson: 0.3,
        kn: 4e4,
        gn: 60.,
        kt: 3e4,
        gt: 25.,
    }
}

fn hard() -> ContactMaterial {
    ContactMaterial {
        mu: 0.4,
        cr: 0.1,
        young: 5e6,
        poisson: 0.25,
        kn: 9e4,
        gn: 80.,
        kt: 5e4,
        gt: 40.,
    }
}

fn dry(m: ContactMaterial) -> ContactMaterial {
    ContactMaterial { cr: 0., ..m }
}

/// The bent sheet of the generator, its faces turned down.
fn plate(material: ContactMaterial) -> CosimGeometry {
    let s = 0.045;
    let mut vertices = Vec::new();
    for j in 0..3 {
        for i in 0..4 {
            let (x, y) = ((i as f64 - 1.5) * s, (j as f64 - 1.) * s);
            vertices.push(Vec3::new(x, y, 0.4 * (x * x + 0.7 * y * y)));
        }
    }
    let face_vertices = [0, 1, 2, 4, 5, 6]
        .iter()
        .flat_map(|&a| [[a, a + 5, a + 1], [a, a + 4, a + 5]])
        .collect();
    CosimGeometry {
        materials: vec![material],
        meshes: vec![CosimMesh {
            vertices,
            face_vertices,
            ..CosimMesh::default()
        }],
        ..CosimGeometry::default()
    }
}

fn setup(
    interface: InterfaceType,
    geometry: Vec<CosimGeometry>,
    load_mass: &[f64],
) -> TerrainSetup {
    TerrainSetup {
        wheeled: true,
        interface: Some(interface),
        locations: vec![Vec3::ZERO; geometry.len()],
        object_map: (0..geometry.len()).collect(),
        load_mass: load_mass.to_vec(),
        geometry,
    }
}

/// The sphere and the sheet as bodies.
fn bodies(f: fn(ContactMaterial) -> ContactMaterial) -> TerrainSetup {
    let ball = CosimGeometry {
        materials: vec![f(hard())],
        spheres: vec![SphereShape {
            pos: Vec3::ZERO,
            radius: 0.05,
            material: 0,
            color: None,
        }],
        ..CosimGeometry::default()
    };
    setup(InterfaceType::Body, vec![ball, plate(f(soft()))], &[8., 5.])
}

fn obstacle(scene: usize, material: ContactMaterial) -> RigidObstacle {
    let half: f64 = 0.2;
    RigidObstacle {
        // The reader of the C++ rounds the vertices to single precision.
        mesh: ConnectedAsset::from_obj(&text(CSV, "K", scene, 0), false, false)
            .unwrap()
            .mesh,
        name: "wedge".into(),
        density: 900.,
        position: Vec3::new(if scene == 0 { 0.29 } else { 0.315 }, 0.02, 0.1355),
        rotation: Quat::new(half.cos(), 0., 0., half.sin()),
        box_center: Vec3::ZERO,
        box_dimensions: Vec3::new(0.1, 0.1, 0.1),
        material,
    }
}

/// The node of the specification of `scene`.
fn node(scene: usize, method: ContactMethod, step: f64, settling: f64) -> GranularOmpTerrain {
    let spec = text(CSV, "J", scene, 0);
    let mut t = GranularOmpTerrain::from_json_with(&spec, method, true).unwrap();
    t.step_size = step;
    t.settling_time = settling;
    t
}

fn close(a: f64, b: f64, tol: f64, what: &str) -> f64 {
    let e = (a - b).abs();
    assert!(e < tol, "{what}: {a} against {b}");
    e
}

/// Compare the lines of two files: words equal, numbers within one unit of
/// the last of their six digits.
fn same_text(got: &str, want: &str) {
    assert_eq!(got.lines().count(), want.lines().count());
    for (g, w) in got.split_whitespace().zip(want.split_whitespace()) {
        match (g.parse::<f64>(), w.parse::<f64>()) {
            (Ok(a), Ok(b)) => assert!((a - b).abs() <= 1.01e-5 * b.abs().max(1e-9), "{g} {w}"),
            _ => assert_eq!(g, w),
        }
    }
}

/// Settle, initialize and run a scene. Returns the largest errors of the
/// loads, of the obstacle and of the bed.
fn replay(
    scene: usize,
    t: &mut GranularOmpTerrain,
    setup: &TerrainSetup,
    obstacles: usize,
) -> [f64; 3] {
    let quirks = t.compiled_quirks;
    // The archived C++ terrain treated the OBJ origin as the mass center.
    let csv = if quirks { LEGACY } else { CSV };
    let stats = t.settle().unwrap();
    let files = rows(csv, "K", scene);
    let first = usize::from(files[0][0].starts_with("76202d302e")); // the text "v -0."
    assert_eq!(first, obstacles);
    assert_eq!(t.settings_info().unwrap(), text(csv, "K", scene, first));
    let info = text(csv, "K", scene, first + 1);
    let time: f64 = info.split_whitespace().last().unwrap().parse().unwrap();
    if quirks {
        same_text(&t.settling_info(time).unwrap(), &info);
    }
    let p = &numbers(csv, "P", scene)[0];
    assert_eq!(p[0] == 1., t.supports_mesh());
    assert_eq!([t.length, t.width], p[1..3]);
    assert_eq!([t.num_particles() as f64, t.num_contacts() as f64], p[3..5]);
    assert!(stats.steps > 0);

    let mut worst = [0f64; 3];
    let q = numbers(csv, "Q", scene);
    let o = numbers(csv, "O", scene);
    let bed = |t: &GranularOmpTerrain, k: usize, worst: &mut [f64; 3]| {
        if quirks {
            let (eta, depth) = t.packing_density().unwrap();
            let got = [
                t.init_height(),
                t.kinetic_energy().unwrap(),
                t.current_height().unwrap(),
                eta,
                depth,
            ];
            for (g, w) in got.iter().zip(&q[k][1..]) {
                worst[2] = worst[2].max(close(*g, *w, STATE_TOL, &format!("bed {scene} {k}")));
            }
        }
        for j in 0..obstacles {
            let s = t.obstacle(j).unwrap();
            let w = body_state(&o[k * obstacles + j][2..]);
            let e = [
                (s.pos - w.pos).norm(),
                (s.rot - w.rot).norm(),
                (s.lin_vel - w.lin_vel).norm(),
                (s.ang_vel - w.ang_vel).norm(),
            ];
            for e in e {
                worst[1] = worst[1].max(close(e, 0., STATE_TOL, &format!("obstacle {scene} {k}")));
            }
        }
        assert!(t.obstacle(obstacles).is_none());
    };
    bed(t, 0, &mut worst);

    t.on_initialize(setup).unwrap();
    let mesh = setup.interface == Some(InterfaceType::Mesh);
    let n = setup.geometry.len();
    let states = numbers(csv, if mesh { "V" } else { "X" }, scene);
    let loads = numbers(csv, if mesh { "N" } else { "F" }, scene);
    let counts = numbers(csv, "C", scene);
    let mut report = String::new();
    // The largest load of each object.
    let largest = |i: usize| {
        let of = loads.iter().filter(|r| r[1] == i as f64);
        let norms = of.flat_map(|r| {
            let v: Vec<f64> = if mesh {
                r[2..].chunks(4).map(|c| vec3(&c[1..]).norm()).collect()
            } else {
                vec![vec3(&r[5..]).norm(), vec3(&r[8..]).norm()]
            };
            v
        });
        norms.fold(0., f64::max)
    };
    let scale: Vec<f64> = (0..n).map(largest).collect();
    assert!(scale.iter().all(|&s| s > 1.), "loads of {scene}: {scale:?}");
    assert_eq!(states.len(), n * counts.len());
    for (k, c) in counts.iter().enumerate() {
        for i in 0..n {
            let s = &states[k * n + i][2..];
            let want = (k > 0).then(|| &loads[(k - 1) * n + i][2..]);
            if mesh {
                let (p, v) = s.split_at(s.len() / 2);
                let state = MeshState {
                    vpos: p.chunks(3).map(vec3).collect(),
                    vvel: v.chunks(3).map(vec3).collect(),
                };
                assert!(t.move_mesh(i, &state));
                report += &t.mesh_proxy_report(i, &state).unwrap();
                let Some(want) = want else { continue };
                let f = t.mesh_force(i);
                let index: Vec<f64> = f.vidx.iter().map(|&k| f64::from(k)).collect();
                let wanted: Vec<f64> = want.chunks(4).map(|c| c[0]).collect();
                assert_eq!(index, wanted, "vertices of {scene} {k}");
                for (f, w) in f.vforce.iter().zip(want.chunks(4)) {
                    let e = (*f - vec3(&w[1..])).norm() / scale[i];
                    worst[0] = worst[0].max(close(e, 0., LOAD_TOL, &format!("{scene} {k} {i}")));
                }
                continue;
            }
            assert!(t.move_body(i, &body_state(s)));
            let Some(want) = want else { continue };
            let f = t.rigid_force(i);
            assert_eq!(f.point, vec3(want));
            for (a, b) in [(f.force, &want[3..]), (f.moment, &want[6..])] {
                let e = (a - vec3(b)).norm() / scale[i];
                worst[0] = worst[0].max(close(e, 0., LOAD_TOL, &format!("{scene} {k} {i}")));
            }
        }
        t.advance(DT).unwrap();
        assert_eq!(t.num_contacts() as f64, c[1], "contacts of {scene} {k}");
        bed(t, k + 1, &mut worst);
    }
    if mesh {
        assert_eq!(report, text(csv, "K", scene, first + 2));
    }
    same_text(&t.write_checkpoint().unwrap(), &text(csv, "L", scene, 0));
    let id: i32 = rows(csv, "W", scene)[0][0].parse().unwrap();
    let file = t.visualization_file(id).unwrap();
    let want = unhex(rows(csv, "W", scene)[0][1]);
    same_text(&file.replace(',', " "), &want.replace(',', " "));
    assert!(t.visualization_file(i32::MAX).is_none());
    println!(
        "scene {scene}, quirks {quirks}: load {:.1e}, obstacle {:.1e}, bed {:.1e}",
        worst[0], worst[1], worst[2]
    );
    worst
}

fn smc_scene(quirks: bool) -> GranularOmpTerrain {
    let mut t = node(0, ContactMethod::Smc, 1e-4, 5e-4);
    t.compiled_quirks = quirks;
    t.wall_thickness = 0.05;
    t.settling_output = true;
    t.settling_fps = 4000.;
    t.add_obstacle(obstacle(0, hard())).unwrap();
    t
}

#[test]
fn an_obstacle_and_bodies_with_smc_contact() {
    let mut t = smc_scene(true);
    replay(0, &mut t, &bodies(|m| m), 1);
    // A file of the first step and of each third one.
    assert_eq!(t.settling_files().len(), 2);

    // By default the same run, and the obstacle is not counted in the bed.
    let mut t = smc_scene(false);
    let top = t.init_height();
    t.construct().unwrap();
    assert_eq!(t.init_height(), top);
    assert!(t.obstacle(0).unwrap().pos.z > t.current_height().unwrap());
    replay(0, &mut t, &bodies(|m| m), 1);
    assert!(t.init_height() < 0.12);
}

#[test]
fn every_setting_from_the_fields() {
    let mut t = GranularOmpTerrain::with_method(0.36, 0.2, ContactMethod::Smc).unwrap();
    assert!(t.set_granular_material(0.02, 2000.));
    let f = &mut t.material.friction;
    (f.sliding_friction, f.static_friction, f.restitution) = (0.8, 0.8, 0.1);
    (t.material.kn, t.material.gn) = (1e5, 1e2);
    (t.material.kt, t.material.gt) = (1e5, 1e2);
    t.wall_thickness = 0.1;
    t.use_material_properties = false;
    t.model = ForceModel::Hooke;
    t.tangential = Displacement::OneStep;
    t.sampling = Sampling::RegularGrid;
    (t.init_depth, t.separation_factor, t.in_layers) = (0.12, 1.001, false);
    t.proxy_radius = 0.003;
    t.fixed_proxies = true;
    t.step_size = 5e-4;
    t.settling_energy = Some(1.5e-3);
    t.compiled_quirks = true;
    t.num_threads = 3;
    replay(1, &mut t, &bodies(|m| m), 0);
}

#[test]
fn an_obstacle_and_bodies_with_nsc_contact() {
    for quirks in [true, false] {
        let mut t = node(2, ContactMethod::Nsc, 5e-4, 1e-3);
        t.compiled_quirks = quirks;
        t.add_obstacle(obstacle(2, dry(hard()))).unwrap();
        replay(2, &mut t, &bodies(dry), 1);
    }
}

fn sheet_scene(quirks: bool, height: Option<f64>) -> GranularOmpTerrain {
    let mut t = node(3, ContactMethod::Smc, 1e-4, 5e-4);
    t.compiled_quirks = quirks;
    if let Some(z) = height {
        let mut o = obstacle(3, hard());
        o.position.z = z;
        t.add_obstacle(o).unwrap();
    }
    t
}

fn sheet_setup() -> TerrainSetup {
    setup(InterfaceType::Mesh, vec![plate(soft())], &[6.])
}

/// The compiled node writes the faces of the sheet over the obstacle.
#[test]
fn an_obstacle_and_a_mesh_object() {
    replay(3, &mut sheet_scene(true, Some(0.1355)), &sheet_setup(), 1);

    // By default an obstacle that touches nothing changes no force.
    let force = |quirks: bool, height: Option<f64>| {
        let mut t = sheet_scene(quirks, height);
        t.settle().unwrap();
        t.on_initialize(&sheet_setup()).unwrap();
        for s in &numbers(CSV, "V", 3)[..12] {
            let (p, v) = s[2..].split_at((s.len() - 2) / 2);
            let state = MeshState {
                vpos: p.chunks(3).map(vec3).collect(),
                vvel: v.chunks(3).map(vec3).collect(),
            };
            assert!(t.move_mesh(0, &state));
            t.advance(DT).unwrap();
        }
        t.mesh_force(0)
    };
    let alone = force(false, None);
    assert!(alone.vforce.iter().any(|f| f.norm() > 1.));
    assert_eq!(force(false, Some(1.5)), alone);
    assert_ne!(force(true, Some(1.5)), alone);
}

#[test]
fn barycentric_coordinates() {
    let table = numbers(CSV, "B", 0);
    assert_eq!(table.len(), 6);
    for r in table {
        let [a, b, c, p, want] = [0, 3, 6, 9, 12].map(|k| vec3(&r[k..]));
        let got = barycentric(p, a, b, c).unwrap();
        assert!((vec3(&got) - want).norm() < 1e-14, "{got:?}");
    }
}

#[test]
fn refused_obstacles_and_states() {
    let mut t = node(0, ContactMethod::Smc, 1e-4, 1e-4);
    let good = obstacle(0, hard());
    for bad in [
        RigidObstacle {
            density: 0.,
            ..good.clone()
        },
        RigidObstacle {
            position: Vec3::new(f64::NAN, 0., 0.),
            ..good.clone()
        },
        RigidObstacle {
            rotation: Quat::new(1., 1., 0., 0.),
            ..good.clone()
        },
    ] {
        assert!(t.add_obstacle(bad).is_err());
    }
    t.add_obstacle(good.clone()).unwrap();
    // The triangles count against the limit of the particles, beyond the
    // estimate of the sampler.
    let mut full = t.clone();
    full.construct().unwrap();
    let n = full.num_particles();
    let built = |obstacles: usize, limit: usize| {
        let mut u = node(0, ContactMethod::Smc, 1e-4, 1e-4);
        for _ in 0..obstacles {
            u.add_obstacle(good.clone()).unwrap();
        }
        assert!(u.set_limits(limit, 1000));
        let ok = u.construct().is_ok();
        assert_eq!(u.system().is_some(), ok);
        ok
    };
    let estimate = (n..).find(|&k| built(0, k)).unwrap();
    let count = (estimate - n) / 12 + 1;
    assert!(built(count, n + 12 * count) && !built(count, n + 12 * count - 1));
    assert!(full.add_obstacle(good).is_err());
    let before = full.obstacle(0).unwrap();
    let mut state = before;
    state.lin_vel.x = f64::INFINITY;
    assert!(!full.set_obstacle(0, &state) && !full.set_obstacle(1, &before));
    assert!(!full.move_body(0, &before));
    assert_eq!(full.obstacle(0).unwrap(), before);
    state.lin_vel.x = 0.5;
    assert!(full.set_obstacle(0, &state));
    assert_eq!(full.obstacle(0).unwrap().lin_vel.x, 0.5);

    let mut sheet = sheet_scene(false, None);
    sheet.on_initialize(&sheet_setup()).unwrap();
    let at = |z: f64| MeshState {
        vpos: vec![Vec3::new(0., 0., z); 12],
        vvel: vec![Vec3::ZERO; 12],
    };
    assert!(sheet.mesh_proxy_report(0, &at(1.)).is_some());
    assert!(sheet.mesh_proxy_report(1, &at(1.)).is_none());
    assert!(sheet.mesh_proxy_report(0, &at(f64::NAN)).is_none());
    assert!(sheet.mesh_proxy_report(0, &MeshState::default()).is_none());
}

#[test]
fn omp_obstacle_pose_tracks_mesh_origin_while_body_tracks_centroid() {
    let mut o = obstacle(0, hard());
    let vertices = o.mesh.vertices().iter().map(|&p| p + Vec3::X).collect();
    o.mesh.replace_vertices(vertices).unwrap();
    o.position -= o.rotation.rotate(Vec3::X);
    let center = o.mesh.mass_properties_unchecked(true, 1.).unwrap().center;
    for quirks in [false, true] {
        let mut t = node(0, ContactMethod::Smc, 1e-4, 1e-4);
        t.compiled_quirks = quirks;
        t.add_obstacle(o.clone()).unwrap();
        t.construct().unwrap();
        let offset = if quirks { Vec3::ZERO } else { center };
        let com = |t: &GranularOmpTerrain| t.system().unwrap().bodies().last().unwrap().position();
        assert!((com(&t) - o.position - o.rotation.rotate(offset)).norm() < 1e-12);
        let mut state = t.obstacle(0).unwrap();
        assert!((state.pos - o.position).norm() < 1e-12);
        state.pos = Vec3::Z;
        state.rot = Quat::from_axis_angle(Vec3::Y, 0.75);
        assert!(t.set_obstacle(0, &state));
        assert!((com(&t) - state.pos - state.rot.rotate(offset)).norm() < 1e-12);
        assert!((t.obstacle(0).unwrap().pos - state.pos).norm() < 1e-12);
    }
}
