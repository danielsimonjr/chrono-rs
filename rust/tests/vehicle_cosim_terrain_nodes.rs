//! The rigid and the SCM terrain nodes of the vehicle co-simulation behind
//! the [Terrain] interface, against
//! src/tests/rust/vehicle-cosim-terrain-nodes.sh
//! (vehicle-cosim-terrain-nodes.csv). Every exchange writes the reference
//! state of each proxy; an obstacle starts each exchange from the reference.
use chrono_rs::joints::Solver;
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::utils::{ContactMaterial, CylinderShape, SphereShape};
use chrono_rs::physics::contact_material::ContactMethod;
use chrono_rs::physics::SmcModel;
use chrono_rs::soil::Soil;
use chrono_rs::solver::Apgd;
use chrono_rs::surface::TriangleMesh;
use chrono_rs::vehicle_cosim::*;

const CSV: &str = include_str!("vehicle-cosim-terrain-nodes.csv");
const CUBE: &str = include_str!("../../data/models/cube.obj");
/// Step of an exchange, in s.
const DT: f64 = 2e-3;

/// Largest error of a force or moment over the largest one of its object in
/// the scene, for SCM terrain. Measured: 3.2e-15.
const TOL: f64 = 3e-14;
/// The same for rigid terrain. The container box and the wheel cylinder have
/// a frame, and in Bullet each is the child of a compound. Measured: 1.2e-13
/// with the NSC solver (scene 7), and 5.4e-15 in the other scenes.
const RIGID_TOL: f64 = 1e-12;
/// Errors of the obstacle on rigid terrain after one exchange from the
/// reference: position (m), quaternion, velocity (m/s) and angular velocity
/// (rad/s). Measured: 0, 3.4e-16, 1.2e-16 and 5e-17.
const RIGID_OBSTACLE_TOL: [f64; 4] = [1e-14; 4];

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
    rows.map(|l| l.split(',').collect()).collect()
}

fn numbers(kind: &str, scene: usize) -> Vec<Vec<f64>> {
    let rows = rows(kind, scene);
    let row = |r: &Vec<&str>| r.iter().map(|x| x.parse().unwrap()).collect();
    rows.iter().map(row).collect()
}

fn text(kind: &str, scene: usize) -> String {
    let hex = rows(kind, scene)[0][0];
    let byte = |i: usize| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
    String::from_utf8((0..hex.len() / 2).map(byte).collect()).unwrap()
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

/// The bent sheet of the generator; `ordered` numbers the vertices in the
/// order of the faces.
fn sheet(s: f64, material: ContactMaterial, ordered: bool) -> CosimGeometry {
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
        materials: vec![material],
        meshes: vec![CosimMesh {
            vertices,
            face_vertices: faces,
            ..CosimMesh::default()
        }],
        ..CosimGeometry::default()
    }
}

fn sheets(sizes: [f64; 2], materials: [ContactMaterial; 2], ordered: bool) -> TerrainSetup {
    TerrainSetup {
        wheeled: true,
        interface: Some(InterfaceType::Mesh),
        locations: vec![Vec3::ZERO; 2],
        geometry: vec![
            sheet(sizes[0], materials[0], ordered),
            sheet(sizes[1], materials[1], ordered),
        ],
        object_map: vec![0, 1],
        load_mass: vec![12., 7.],
    }
}

/// The cylinder (`rolling`) or the sheet as a rigid body, and the sphere.
fn wheels(rolling: bool, cr: Option<f32>) -> TerrainSetup {
    let with = |m: ContactMaterial| ContactMaterial {
        cr: cr.unwrap_or(m.cr),
        ..m
    };
    let wheel = CosimGeometry {
        materials: vec![with(SOFT)],
        cylinders: vec![CylinderShape {
            pos: Vec3::ZERO,
            rot: Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
            radius: 0.3,
            length: 0.2,
            material: 0,
            color: None,
        }],
        ..CosimGeometry::default()
    };
    let ball = CosimGeometry {
        materials: vec![with(HARD)],
        spheres: vec![SphereShape {
            pos: Vec3::ZERO,
            radius: 0.2,
            material: 0,
            color: None,
        }],
        ..CosimGeometry::default()
    };
    let first = if rolling {
        wheel
    } else {
        sheet(0.16, with(SOFT), false)
    };
    TerrainSetup {
        wheeled: true,
        interface: Some(InterfaceType::Body),
        locations: vec![Vec3::ZERO; 2],
        geometry: vec![first, ball],
        object_map: vec![0, 1],
        load_mass: vec![150., 90.],
    }
}

fn obstacle(x: f64, z: f64) -> RigidObstacle {
    RigidObstacle {
        mesh: TriangleMesh::from_obj(CUBE).unwrap(),
        name: "cube".into(),
        density: 300.,
        position: Vec3::new(x, 0.2, z),
        rotation: Quat::from_axis_angle(Vec3::Z, 0.3) * Quat::from_axis_angle(Vec3::X, 0.05),
        box_center: Vec3::ZERO,
        box_dimensions: Vec3::splat(2.1),
        material: HARD,
    }
}

/// The largest errors of a scene.
#[derive(Debug, Default)]
struct Errors {
    /// Relative to the largest reference force of the object in the scene.
    force: f64,
    moment: f64,
    /// Force on a vertex, relative to the largest reference force.
    vertex: f64,
    /// Obstacle position, rotation, velocity and angular velocity (SI).
    obstacle: [f64; 4],
}

/// The parts of the nodes that are not in [Terrain].
trait Node: Terrain {
    /// The file of `OutputVisualizationData` from the identifier `id`.
    fn visualization(&self, _id: i32) -> Option<String> {
        None
    }
    fn info(&self) -> String;
    fn body(&self, k: usize) -> Option<BodyState>;
    fn set_body(&mut self, k: usize, s: &BodyState) -> bool;
    fn contacts(&self) -> usize;
    /// The caller initialized the node, to change the solver.
    fn started(&self) -> bool {
        false
    }
}

impl Node for RigidTerrain {
    fn visualization(&self, id: i32) -> Option<String> {
        self.visualization_file(id)
    }
    fn info(&self) -> String {
        self.settings_info()
    }
    fn body(&self, k: usize) -> Option<BodyState> {
        self.obstacle(k)
    }
    fn set_body(&mut self, k: usize, s: &BodyState) -> bool {
        self.set_obstacle(k, s)
    }
    fn contacts(&self) -> usize {
        self.num_contacts()
    }
    fn started(&self) -> bool {
        self.system().is_some()
    }
}

impl Node for ScmTerrain {
    fn info(&self) -> String {
        self.settings_info()
    }
    fn body(&self, k: usize) -> Option<BodyState> {
        self.obstacle(k)
    }
    fn set_body(&mut self, k: usize, s: &BodyState) -> bool {
        self.set_obstacle(k, s)
    }
    fn contacts(&self) -> usize {
        // `ChVehicleCosimTerrainNode::GetNumContacts` of the base class.
        0
    }
}

fn replay<T: Node>(scene: usize, node: &mut T, setup: &TerrainSetup, contacts: bool) -> Errors {
    if !node.started() {
        node.on_initialize(setup).unwrap();
    }
    let p = &numbers("P", scene)[0];
    assert_eq!(p[0], 1.);
    assert!(node.supports_mesh());
    assert_eq!(p[3], node.init_height());
    let path: Vec<f64> = straight_path(p[1])
        .iter()
        .flat_map(|v| [v.x, v.y, v.z])
        .collect();
    assert_eq!(path, p[4..], "scene {scene} path");
    assert_eq!(node.info(), text("J", scene), "scene {scene} settings");

    let mesh = setup.interface == Some(InterfaceType::Mesh);
    let states = numbers(if mesh { "V" } else { "X" }, scene);
    let forces = numbers(if mesh { "N" } else { "F" }, scene);
    let (counts, obstacles) = (numbers("C", scene), numbers("O", scene));
    assert_eq!(states.len(), 2 * counts.len());
    assert_eq!(forces.len(), states.len() - 2);
    let largest = |object: f64| {
        let rows = forces.iter().filter(|r| r[1] == object);
        rows.flat_map(|r| {
            let r = &r[2..];
            let n = if mesh { 4 } else { 9 };
            let at = if mesh { 1 } else { 3 };
            r.chunks(n)
                .map(|c| vec3(&c[at..]).norm())
                .collect::<Vec<_>>()
        })
        .fold(0., f64::max)
    };
    let scale = [largest(0.).max(1.), largest(1.).max(1.)];
    let mut e = Errors::default();
    for k in 0..counts.len() {
        for i in 0..2 {
            let s = &states[2 * k + i][2..];
            if mesh {
                let v: Vec<Vec3> = s.chunks(3).map(vec3).collect();
                let (p, dp) = v.split_at(v.len() / 2);
                node.update_mesh_proxy(
                    i,
                    &MeshState {
                        vpos: p.to_vec(),
                        vvel: dp.to_vec(),
                    },
                );
            } else {
                node.update_rigid_proxy(i, &body_state(s));
            }
            if k == 0 {
                continue;
            }
            let f = &forces[2 * (k - 1) + i];
            assert_eq!(f[..2], [k as f64, i as f64]);
            let f = &f[2..];
            if mesh {
                let c = node.mesh_force(i);
                let ids: Vec<f64> = c.vidx.iter().map(|&v| f64::from(v)).collect();
                let want: Vec<f64> = f.chunks(4).map(|c| c[0]).collect();
                assert_eq!(ids, want, "scene {scene} exchange {k} object {i}");
                for (a, b) in c.vforce.iter().zip(f.chunks(4)) {
                    e.vertex = e.vertex.max((*a - vec3(&b[1..])).norm() / scale[i]);
                }
            } else {
                let c = node.rigid_force(i);
                assert!(
                    (c.point - vec3(f)).norm() < 1e-14,
                    "scene {scene} exchange {k}: point {:?} {f:?}",
                    c.point
                );
                e.force = e.force.max((c.force - vec3(&f[3..])).norm() / scale[i]);
                e.moment = e.moment.max((c.moment - vec3(&f[6..])).norm() / scale[i]);
            }
        }
        if k > 0 {
            if let Some(o) = obstacles.get(k - 1) {
                assert!(node.set_body(0, &body_state(&o[2..])));
            }
        }
        node.advance(DT).unwrap();
        if contacts {
            assert_eq!(
                node.contacts() as f64,
                counts[k][1],
                "scene {scene} exchange {k}: contacts"
            );
        }
        if let Some(o) = obstacles.get(k) {
            let (a, b) = (node.body(0).unwrap(), body_state(&o[2..]));
            let q = |q: Quat, s: f64| {
                let d = [
                    q.w - s * b.rot.w,
                    q.x - s * b.rot.x,
                    q.y - s * b.rot.y,
                    q.z - s * b.rot.z,
                ];
                d.iter().map(|x| x * x).sum::<f64>().sqrt()
            };
            let d = [
                (a.pos - b.pos).norm(),
                q(a.rot, 1.).min(q(a.rot, -1.)),
                (a.lin_vel - b.lin_vel).norm(),
                (a.ang_vel - b.ang_vel).norm(),
            ];
            for (m, d) in e.obstacle.iter_mut().zip(d) {
                *m = m.max(d);
            }
        }
    }
    if let Some(row) = rows("K", scene).first() {
        assert!(!row.is_empty());
        let want = text("K", scene);
        let id = want.lines().nth(2).unwrap().split(',').next().unwrap();
        let id: i32 = id.parse().unwrap();
        same_file(&node.visualization(id).unwrap(), &want);
        assert_eq!(node.visualization(i32::MAX).is_some(), obstacles.is_empty());
    }
    e
}

/// Compare two files of `WriteVisualizationAssets`: words equal, numbers
/// within one unit of the last of their six digits.
fn same_file(got: &str, want: &str) {
    assert_eq!(got.lines().count(), want.lines().count());
    for (g, w) in got.lines().zip(want.lines()) {
        assert_eq!(g.split(',').count(), w.split(',').count());
        for (g, w) in g.split(',').zip(w.split(',')) {
            match (g.parse::<f64>(), w.parse::<f64>()) {
                (Ok(a), Ok(b)) => {
                    assert!((a - b).abs() <= 1.01e-5 * b.abs().max(1e-9), "{g} {w}")
                }
                _ => assert_eq!(g, w),
            }
        }
    }
}

fn rigid(method: ContactMethod) -> RigidTerrain {
    let mut t = RigidTerrain::with_method(4., 2., method).unwrap();
    t.step_size = 1e-3;
    t.material = TerrainMaterial {
        friction: 0.8,
        restitution: 0.3,
        young: 3e6,
        poisson: 0.2,
        kn: 6e4,
        gn: 50.,
        kt: 4e4,
        gt: 30.,
    };
    if method == ContactMethod::Nsc {
        t.material.restitution = 0.;
    }
    t
}

#[test]
fn rigid_mesh_proxies_with_smc_contact() {
    let models = [
        SmcModel::Hertz,
        SmcModel::Hooke,
        SmcModel::Flores,
        SmcModel::PlainCoulomb,
        SmcModel::Hertz,
    ];
    for (scene, model) in models.into_iter().enumerate() {
        let mut t = rigid(ContactMethod::Smc);
        t.model = model;
        if scene == 1 {
            t.proxy_radius = 0.012;
        }
        t.use_material_properties = scene != 4;
        t.fixed_proxies = scene == 4;
        let setup = sheets([0.08, 0.05], [SOFT, HARD], false);
        let e = replay(scene, &mut t, &setup, true);
        assert!(e.vertex < RIGID_TOL, "scene {scene}: {e:?}");
    }
}

#[test]
fn rigid_bodies_with_smc_contact() {
    let e = replay(
        6,
        &mut rigid(ContactMethod::Smc),
        &wheels(false, None),
        true,
    );
    assert!(e.force < RIGID_TOL && e.moment < RIGID_TOL, "{e:?}");
}

// The solver of the generator: 2000 APGD iterations without a tolerance.
fn converged(t: &mut RigidTerrain, setup: &TerrainSetup) {
    t.on_initialize(setup).unwrap();
    let sys = t.system_mut().unwrap();
    sys.joint_solver = Solver::Apgd;
    assert!(sys.set_apgd_settings(Apgd {
        max_iterations: 2000,
        tolerance: 0.,
        ..Apgd::default()
    }));
}

#[test]
fn archived_apgd_is_opt_in_for_rigid_nsc_terrain() {
    let setup = wheels(false, Some(0.));
    let mut terrain = rigid(ContactMethod::Nsc);
    for archived in [false, true, false] {
        terrain.compiled_quirks = archived;
        converged(&mut terrain, &setup);
        assert_eq!(
            terrain.system().unwrap().compiled_quirks().apgd_search,
            archived
        );
    }
}

#[test]
fn rigid_terrain_with_nsc_contact() {
    let dry = ContactMaterial { cr: 0., ..SOFT };
    for (scene, setup) in [
        (5, sheets([0.08, 0.05], [dry, dry], false)),
        (7, wheels(false, Some(0.))),
    ] {
        let mut t = rigid(ContactMethod::Nsc);
        // The archived contact IDs were generated by the pre-fix APGD search.
        t.compiled_quirks = true;
        converged(&mut t, &setup);
        let e = replay(scene, &mut t, &setup, true);
        assert!(
            e.vertex < RIGID_TOL && e.force < RIGID_TOL && e.moment < RIGID_TOL,
            "scene {scene}: {e:?}"
        );
    }
}

#[test]
fn rigid_mesh_proxies_and_an_obstacle() {
    let mut t = rigid(ContactMethod::Smc);
    t.add_obstacle(obstacle(3., 1.056)).unwrap();
    let setup = sheets([0.08, 0.05], [SOFT, HARD], false);
    let e = replay(8, &mut t, &setup, true);
    assert!(e.vertex < RIGID_TOL, "{e:?}");
    assert!(
        e.obstacle
            .iter()
            .zip(RIGID_OBSTACLE_TOL)
            .all(|(&x, tol)| x < tol),
        "{e:?}"
    );
}

fn scm() -> ScmTerrain {
    let mut t = ScmTerrain::new(4., 2.).unwrap();
    t.step_size = 1e-3;
    t.spacing = 0.05;
    t.soil = Soil {
        k_phi: 2e6,
        k_c: 0.,
        n: 1.1,
        cohesion: 0.,
        friction_deg: 30.,
        janosi: 0.01,
        elastic: 2e8,
        damping: 3e4,
    };
    t
}

#[test]
fn scm_mesh_objects() {
    // The C++ numbers the vertices in the order of the faces: scene 13 has
    // them so, and both readings agree.
    for (scene, ordered, quirks) in [(9, false, true), (13, true, true), (13, true, false)] {
        let mut t = scm();
        t.proxy_radius = 0.;
        t.compiled_quirks = quirks;
        let setup = sheets([0.16, 0.11], [SOFT, HARD], ordered);
        let e = replay(scene, &mut t, &setup, true);
        assert!(e.vertex < TOL, "scene {scene}: {e:?}");
    }
    // Faces with a radius.
    let mut t = scm();
    t.proxy_radius = 0.008;
    let mut setup = sheets([0.16, 0.11], [SOFT, HARD], true);
    for g in &mut setup.geometry {
        for v in &mut g.meshes[0].vertices {
            v.z = -v.z;
        }
    }
    let e = replay(15, &mut t, &setup, true);
    assert!(e.vertex < TOL, "{e:?}");
}

#[test]
fn scm_rigid_bodies_and_checkpoints() {
    let sorted = |t: &str| {
        let mut lines: Vec<String> = t.lines().map(str::to_owned).collect();
        lines[2..].sort();
        lines
    };
    let mut t = scm();
    t.proxy_radius = 0.008;
    let e = replay(10, &mut t, &wheels(true, None), true);
    assert!(e.force < TOL && e.moment < TOL, "{e:?}");
    let checkpoint = t.write_checkpoint().unwrap();
    assert_eq!(sorted(&checkpoint), sorted(&text("L", 10)));

    let mut next = scm();
    assert!(next.set_checkpoint(&text("L", 10)));
    next.num_threads = 4;
    let e = replay(11, &mut next, &wheels(true, None), true);
    assert!(e.force < TOL && e.moment < TOL, "{e:?}");
    let again = next.write_checkpoint().unwrap();
    assert_eq!(sorted(&again), sorted(&text("L", 11)));
    let threads = |t: &ScmTerrain| t.system().unwrap().num_threads_chrono();
    assert_eq!([threads(&t), threads(&next)], [1, 4]);
}

#[test]
fn scm_with_an_obstacle() {
    let mut t = scm();
    t.add_obstacle(obstacle(3.1, 1.045)).unwrap();
    let e = replay(12, &mut t, &wheels(true, None), true);
    assert!(e.force < TOL && e.moment < TOL, "{e:?}");
    assert!(e.obstacle.iter().all(|&x| x < TOL), "{e:?}");

    let setup = sheets([0.16, 0.11], [SOFT, HARD], true);
    let mut t = scm();
    t.proxy_radius = 0.008;
    t.compiled_quirks = true;
    t.add_obstacle(obstacle(3.1, 1.045)).unwrap();
    let e = replay(14, &mut t, &setup, true);
    assert!(e.vertex < TOL, "{e:?}");
    assert!(e.obstacle.iter().all(|&x| x < TOL), "{e:?}");
}

/// The forces of one mesh object after `n` advances from `states`.
fn pressed(node: &mut ScmTerrain, setup: &TerrainSetup, z: f64) -> [MeshContact; 2] {
    node.on_initialize(setup).unwrap();
    for (i, x) in [1., 2.].into_iter().enumerate() {
        let vertices = &setup.geometry[i].meshes[0].vertices;
        let state = MeshState {
            vpos: vertices.iter().map(|&v| v + Vec3::new(x, 0., z)).collect(),
            vvel: vec![-Vec3::Z * 0.1; vertices.len()],
        };
        node.update_mesh_proxy(i, &state);
    }
    node.advance(DT).unwrap();
    [node.mesh_force(0), node.mesh_force(1)]
}

#[test]
fn scm_mesh_objects_as_documented() {
    let total = |c: &MeshContact| c.vforce.iter().fold(0., |s, f| s + f.z);
    let vertices = |c: &MeshContact| c.vidx.clone();
    // A mesh state is in the order of the vertices. The C++ reads it in the
    // order of the faces, which tears the sheet; both agree on an ordered mesh.
    let run = |ordered: bool, quirks: bool, block: bool| {
        let mut t = scm();
        t.compiled_quirks = quirks;
        if block {
            t.add_obstacle(obstacle(3.1, 1.045)).unwrap();
        }
        pressed(&mut t, &sheets([0.16, 0.11], [SOFT, HARD], ordered), -0.02)
    };
    let (plain, sorted) = (run(false, false, false), run(true, false, false));
    let torn = run(false, true, false);
    for i in 0..2 {
        assert!(total(&plain[i]) > 100.);
        assert!((total(&plain[i]) - total(&sorted[i])).abs() < 1e-9 * total(&plain[i]));
        assert!((total(&plain[i]) - total(&torn[i])).abs() > 1e-2 * total(&plain[i]));
    }
    // With an obstacle the C++ casts rays below the box of the obstacle only,
    // here above no node of the first sheet.
    let (all, below) = (run(true, false, true), run(true, true, true));
    assert_eq!(vertices(&all[0]), vertices(&sorted[0]));
    assert!((total(&all[0]) - total(&sorted[0])).abs() < 1e-9 * total(&sorted[0]));
    assert!(vertices(&below[0]).is_empty());
}

#[test]
fn invalid_input_is_refused() {
    // Fixed proxies would press on both sides of an NSC contact.
    let setup = sheets([0.08, 0.05], [SOFT, HARD], false);
    let mut t = rigid(ContactMethod::Nsc);
    t.fixed_proxies = true;
    assert!(t.on_initialize(&setup).is_err());
    assert!(t.system().is_none());
    // Vertex spheres need a radius, and a mesh.
    let mut t = rigid(ContactMethod::Smc);
    t.proxy_radius = 0.;
    assert!(t.on_initialize(&setup).is_err());
    t.proxy_radius = 0.01;
    let mut round = wheels(true, None);
    round.interface = Some(InterfaceType::Mesh);
    assert!(t.on_initialize(&round).is_err());
    assert!(scm().on_initialize(&round).is_err());

    // Obstacles.
    let good = obstacle(3., 1.056);
    let bad = [
        RigidObstacle {
            density: 0.,
            ..good.clone()
        },
        RigidObstacle {
            rotation: Quat::new(2., 0., 0., 0.),
            ..good.clone()
        },
        RigidObstacle {
            position: Vec3::new(f64::NAN, 0., 0.),
            ..good.clone()
        },
        RigidObstacle {
            box_dimensions: Vec3::new(1., -1., 1.),
            ..good.clone()
        },
        RigidObstacle {
            name: "a\"b".into(),
            ..good.clone()
        },
        RigidObstacle {
            name: "a".repeat(MAX_OBSTACLE_NAME + 1),
            ..good.clone()
        },
        RigidObstacle {
            mesh: TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap(),
            ..good.clone()
        },
    ];
    for o in bad {
        assert!(rigid(ContactMethod::Smc).add_obstacle(o.clone()).is_err());
        assert!(scm().add_obstacle(o).is_err());
    }
    let mut t = rigid(ContactMethod::Smc);
    assert_eq!(t.obstacle(0), None);
    for _ in 0..MAX_OBSTACLES {
        t.add_obstacle(good.clone()).unwrap();
    }
    assert!(t.add_obstacle(good.clone()).is_err());

    // The states of an initialized node.
    let mut t = rigid(ContactMethod::Smc);
    let mut s = scm();
    assert_eq!(
        [t.terrain_type(), s.terrain_type()],
        [ChronoTerrainType::Rigid, ChronoTerrainType::Scm]
    );
    t.add_obstacle(good.clone()).unwrap();
    s.add_obstacle(good.clone()).unwrap();
    t.on_initialize(&setup).unwrap();
    s.on_initialize(&setup).unwrap();
    assert!(t.add_obstacle(good.clone()).is_err() && s.add_obstacle(good).is_err());
    assert!(
        !s.set_checkpoint(&text("L", 10)),
        "after the initialization"
    );
    // Mesh objects: the vertices of the first sheet, and states that are refused.
    let vertices = &setup.geometry[0].meshes[0].vertices;
    let still = MeshState {
        vpos: vertices.iter().map(|&v| v + Vec3::Z).collect(),
        vvel: vec![Vec3::ZERO; vertices.len()],
    };
    let mut broken = still.clone();
    broken.vpos[3].x = f64::NAN;
    let mut short = still.clone();
    short.vvel.pop();
    let body = BodyState::default();
    assert!(t.move_mesh(0, &still) && s.move_mesh(0, &still));
    for (i, state) in [(0, &broken), (0, &short), (2, &still)] {
        assert!(!t.move_mesh(i, state) && !s.move_mesh(i, state));
    }
    assert!(!t.move_body(0, &body) && !s.move_body(0, &body));
    let (mut a, mut b) = (rigid(ContactMethod::Smc), scm());
    assert!(!a.move_body(0, &body) && !b.move_body(0, &body));
    a.on_initialize(&wheels(true, None)).unwrap();
    b.on_initialize(&wheels(true, None)).unwrap();
    assert!(a.move_body(1, &body) && b.move_body(1, &body));
    let turned = BodyState {
        rot: Quat::new(1.1, 0., 0., 0.),
        ..body
    };
    for (i, state) in [(0, &turned), (2, &body)] {
        assert!(!a.move_body(i, state) && !b.move_body(i, state));
    }
    assert!(!a.move_mesh(0, &still) && !b.move_mesh(0, &still));

    for node in [&mut t as &mut dyn Node, &mut s] {
        let before = node.body(0).unwrap();
        for broken in [
            BodyState {
                pos: Vec3::new(f64::INFINITY, 0., 0.),
                ..before
            },
            BodyState {
                rot: Quat::new(0.5, 0., 0., 0.),
                ..before
            },
            BodyState {
                ang_vel: Vec3::new(0., f64::NAN, 0.),
                ..before
            },
        ] {
            assert!(!node.set_body(0, &broken));
        }
        assert!(!node.set_body(1, &before));
        assert_eq!(node.body(0), Some(before));
        // A state of another number of vertices, and an object that is not there.
        let short = MeshState {
            vpos: vec![Vec3::ZERO; 3],
            vvel: vec![Vec3::ZERO; 3],
        };
        node.update_mesh_proxy(0, &short);
        node.update_mesh_proxy(2, &short);
        assert!(node.mesh_force(2).vidx.is_empty());
        node.advance(DT).unwrap();
        assert!(node.advance(f64::NAN).is_err());
    }

    // Checkpoints.
    let mut s = scm();
    for bad in [
        "",
        "a",
        "a\n2\n1 1 0\n",
        "a\n1\n1 1 x\n",
        "a\n1\n1 1 inf\n",
        "a\n99999999999\n",
    ] {
        assert!(!s.set_checkpoint(bad), "{bad:?}");
    }
    assert!(s.write_checkpoint().is_none(), "before the initialization");
    assert!(s.set_checkpoint("a\n1\n4000 4000 -0.01\n"));
    assert!(
        s.on_initialize(&wheels(true, None)).is_err(),
        "off the grid"
    );
}

#[test]
fn obstacle_dynamics_and_scm_box_are_independent_of_obj_origin() {
    let setup = wheels(true, None);
    let cube = TriangleMesh::from_obj(CUBE).unwrap();
    for rot in [
        Quat::IDENTITY,
        Quat::from_axis_angle(Vec3::Y, 0.47) * Quat::from_axis_angle(Vec3::Z, 0.31),
    ] {
        for center in [Vec3::ZERO, Vec3::X] {
            // Two descriptions of the same unit cube centered on world X.
            let mut o = obstacle(1., 0.);
            let vertices = cube.vertices().iter().map(|&p| p * 0.5 + center).collect();
            o.mesh = TriangleMesh::new(vertices, cube.faces().to_vec()).unwrap();
            o.density = 1.;
            o.position = Vec3::X - rot.rotate(center);
            o.rotation = rot;
            o.box_center = center;
            o.box_dimensions = Vec3::splat(1.);
            let mut t = rigid(ContactMethod::Smc);
            let mut s = scm();
            t.add_obstacle(o.clone()).unwrap();
            s.add_obstacle(o.clone()).unwrap();
            t.on_initialize(&setup).unwrap();
            s.on_initialize(&setup).unwrap();
            let domain = s.soil_grid().unwrap().active_domains().last().unwrap();
            let soil_body = s.system().unwrap().body(domain.body).unwrap();
            let world = soil_body.collision_frame().transform_point(domain.center);
            assert!((world - Vec3::X).norm() < 1e-12);
            for state in [t.obstacle(0).unwrap(), s.obstacle(0).unwrap()] {
                assert!((state.pos - o.position).norm() < 1e-12);
            }
            for body in [t.system().unwrap().bodies().last().unwrap(), soil_body] {
                assert!((body.position - Vec3::X).norm() < 1e-12);
                assert!((body.mass() - 1.).abs() < 1e-12);
                assert!((body.inertia - Vec3::splat(1. / 6.)).norm() < 1e-12);
                let mesh = body.mesh.as_ref().unwrap();
                for &p in cube.vertices() {
                    let expected = Vec3::X + rot.rotate(p * 0.5);
                    assert!(mesh.vertices().iter().any(|&v| (body
                        .collision_frame()
                        .transform_point(v)
                        - expected)
                        .norm()
                        < 1e-12));
                }
                // Isolate the body from gravity and contacts. A unit force
                // through the COM cannot spin it. At a 0.5 m lever arm it
                // produces -3 rad/s² about Y.
                for arm in [0., 0.5] {
                    let mut sys = chrono_rs::physics::System::new(Vec3::ZERO);
                    let mut b = body.clone();
                    b.apply_force_at(Vec3::Z, Vec3::X * (1. + arm));
                    let id = sys.add_body(b);
                    sys.step(1e-3).unwrap();
                    let b = sys.body(id).unwrap();
                    assert!((b.acceleration - Vec3::Z).norm() < 1e-12);
                    assert!((b.angular_acceleration + Vec3::Y * (6. * arm)).norm() < 1e-12);
                }
            }
            let state = BodyState {
                pos: Vec3::Z,
                rot: Quat::from_axis_angle(Vec3::Y, 1.),
                lin_vel: Vec3::X,
                ang_vel: Vec3::Y,
            };
            assert!(t.set_obstacle(0, &state));
            let b = t.system().unwrap().bodies().last().unwrap();
            assert!((b.position - state.pos - state.rot.rotate(center)).norm() < 1e-12);
            assert_eq!(b.velocity, state.lin_vel);
            assert!((t.obstacle(0).unwrap().pos - state.pos).norm() < 1e-12);
        }
    }
}
