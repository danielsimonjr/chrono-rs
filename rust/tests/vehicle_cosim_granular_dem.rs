//! ChVehicleCosimTerrainNodeGranularDEM against the host reference of
//! src/tests/rust/vehicle-cosim-granular-dem.sh (vehicle-cosim-granular-dem.csv):
//! the specification reads, the `float` sampling of `Construct`, the initial
//! height, the packing density and the material coefficients of grain and
//! mesh contacts, for five specifications. The class itself needs a CUDA
//! device; its physics is the DEM of chrono_rs::dem, compared with the
//! granular OMP node in vehicle_cosim_granular_compare.rs. The obstacles, the
//! coefficients of the mesh contacts and the files of the node are checked
//! against the statements of the class and the law of the contacts.
use chrono_rs::dem::Integrator;
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::utils::ContactMaterial;
use chrono_rs::physics::contact_material::ContactMaterialSmc;
use chrono_rs::surface::TriangleMesh;
use chrono_rs::vehicle_cosim::*;

const TABLE: &str = include_str!("vehicle-cosim-granular-dem.csv");

/// Tolerances, declared before any comparison. The C++ samplers run in
/// `float` and so do the Rust single-precision samplers, step for step:
/// positions, the height and the depth are exact.
const POSITION: f64 = 0.; // m
/// Packing density, relative: the same closed form in another order
/// (a few units in the last place).
const DENSITY: f64 = 1e-15;

fn unhex(hex: &str) -> String {
    let bytes: Vec<u8> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn rows(kind: &str, case: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.starts_with(kind))
        .map(|l| {
            l.split(',')
                .skip(1)
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] as usize == case)
        .collect()
}

/// The contact material of data/vehicle/cosim/tire/RigidTire_mesh_coarse.json.
fn tire_material() -> ContactMaterialSmc {
    let mut m = ContactMaterialSmc::default();
    assert!(m.friction.set_friction(0.9));
    m.friction.restitution = 0.1;
    m.young_modulus = 2e7;
    m.poisson_ratio = 0.3;
    m.kn = 2e5;
    m.gn = 40.;
    m.kt = 2e5;
    m.gt = 20.;
    m
}

#[test]
fn host_statements_match_the_compiled_replay() {
    let specs: Vec<String> = TABLE
        .lines()
        .filter(|l| l.starts_with("J,"))
        .map(|l| unhex(l.rsplit(',').next().unwrap()))
        .collect();
    assert_eq!(specs.len(), 5);
    let mut worst = [0f64; 2];
    for (case, spec) in specs.iter().enumerate() {
        let s = &rows("S", case)[0];
        let mut t = GranularDemTerrain::from_json(spec, true).unwrap();
        let mode = match t.tangential {
            DemFriction::Frictionless => 0.,
            DemFriction::SingleStep => 1.,
            DemFriction::MultiStep => 2.,
        };
        assert_eq!(mode, s[1], "case {case}: friction mode");
        let [r, delta, dim_z] = t.construct_lengths();
        assert_eq!(
            [dim_z, r, delta],
            [s[3], s[4], s[5]],
            "case {case}: lengths"
        );
        assert_eq!(
            t.grain_coefficients().to_vec(),
            s[9..14].to_vec(),
            "case {case}"
        );
        let mesh = t.mesh_coefficients(&tire_material()).unwrap();
        assert_eq!(mesh.to_vec(), s[14..19].to_vec(), "case {case}: mesh");
        let points = t.sample().unwrap();
        let expected = rows("P", case);
        assert_eq!(points.len(), s[2] as usize, "case {case}: count");
        assert_eq!(points.len(), expected.len());
        for (p, e) in points.iter().zip(&expected) {
            for (a, b) in [p.x, p.y, p.z].iter().zip(&e[2..5]) {
                worst[0] = worst[0].max((a - b).abs());
                assert!((a - b).abs() <= POSITION, "case {case}: {a} vs {b}");
            }
        }
        t.construct().unwrap();
        let h = Terrain::init_height(&t);
        worst[0] = worst[0].max((h - s[6]).abs());
        assert!(
            (h - s[6]).abs() <= POSITION,
            "case {case}: height {h} vs {}",
            s[6]
        );
        let (eta, depth) = t.packing_density().unwrap();
        assert!((depth - s[7]).abs() <= POSITION, "case {case}: depth");
        let rel = ((eta - s[8]) / s[8]).abs();
        worst[1] = worst[1].max(rel);
        assert!(
            rel <= DENSITY,
            "case {case}: packing density {eta} vs {}",
            s[8]
        );
    }
    println!(
        "measured: position {:e} m, packing density {:e}",
        worst[0], worst[1]
    );
}

/// A bed of one layer of a regular grid, at rest.
fn layer(quirks: bool) -> GranularDemTerrain {
    let mut t = GranularDemTerrain::new(0.4, 0.2).unwrap();
    (t.radius, t.density) = (0.02, 2000.);
    (t.sampling, t.init_depth) = (Sampling::RegularGrid, 0.05);
    t.tangential = DemFriction::SingleStep;
    t.compiled_quirks = quirks;
    t
}

/// A plate of two triangles that face down, `half` m around its origin.
fn plate(half: f64) -> CosimMesh {
    let v = |x: f64, y: f64| Vec3::new(x * half, y * half, 0.);
    CosimMesh {
        vertices: vec![v(-1., -1.), v(1., -1.), v(1., 1.), v(-1., 1.)],
        face_vertices: vec![[0, 2, 1], [0, 3, 2]],
        ..CosimMesh::default()
    }
}

fn material(kn: f32) -> ContactMaterial {
    ContactMaterial {
        mu: 0.5,
        cr: 0.1,
        young: 2e7,
        poisson: 0.3,
        kn,
        gn: 40.,
        kt: 2e5,
        gt: 20.,
    }
}

fn object(kn: f32) -> TerrainSetup {
    TerrainSetup {
        wheeled: true,
        interface: Some(InterfaceType::Body),
        locations: vec![Vec3::ZERO],
        geometry: vec![CosimGeometry {
            materials: vec![material(kn)],
            meshes: vec![plate(0.08)],
            ..CosimGeometry::default()
        }],
        object_map: vec![0],
        load_mass: vec![50.],
    }
}

fn at(z: f64) -> BodyState {
    BodyState {
        pos: Vec3::new(0.03, 0.01, z),
        rot: Quat::new(1., 0., 0., 0.),
        lin_vel: Vec3::ZERO,
        ang_vel: Vec3::ZERO,
    }
}

const TETRAHEDRON: &str =
    "v 0 0 0\nv 0.06 0 0\nv 0 0.06 0\nv 0 0 0.06\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";

fn obstacle() -> RigidObstacle {
    RigidObstacle {
        mesh: TriangleMesh::from_obj(TETRAHEDRON).unwrap(),
        name: "rock".into(),
        density: 1500.,
        position: Vec3::new(-0.1, 0.02, 0.3),
        rotation: Quat::new(0.6, 0., 0., 0.8),
        box_center: Vec3::ZERO,
        box_dimensions: Vec3::new(0.1, 0.1, 0.1),
        material: material(1e5),
    }
}

/// `SetMatPropertiesExternal`: grains at rest push the plate by
/// `sqrt(d / R) Kn d` with the stiffness of the two materials, whatever the
/// stiffness between grains.
#[test]
fn a_rigid_proxy_with_a_material_of_its_own() {
    for kn in [1e5f32, 6e5] {
        let mut t = layer(false);
        t.integrator = Integrator::ForwardEuler;
        t.on_initialize(&object(kn)).unwrap();
        let depth = 2e-4;
        // The grains of the layer lie at one height.
        let state = at(t.init_height() - depth);
        assert!(t.move_body(0, &state));
        let touching: usize = (0..t.num_particles())
            .filter(|&p| !t.dem().unwrap().mesh_contacts(p, 0).unwrap().is_empty())
            .count();
        assert!(touching > 4);
        let stiffness = {
            let own = t.material.kn;
            f64::from((own + kn) / 2.)
        };
        t.step_size = 1e-9;
        t.advance(1e-9).unwrap();
        let f = t.rigid_force(0);
        let n = t.dem().unwrap();
        let each: f64 = (0..t.num_particles())
            .flat_map(|p| n.mesh_contacts(p, 0).unwrap())
            .map(|c| (c.overlap / t.radius).sqrt() * stiffness * c.overlap)
            .sum();
        assert!(each > 1., "{each}");
        let e = (f.force.z - each).abs() / each;
        println!("Kn {kn}: {e:.1e} of {each} N");
        // The grains move by about 1e-15 m in the step; the height is a float.
        assert!(e < 1e-6, "{} against {each}", f.force.z);
        assert_eq!(f.point, Vec3::ZERO);
        // A refused state leaves the mesh.
        let mut bad = state;
        bad.pos.x = f64::NAN;
        assert!(!t.move_body(0, &bad) && !t.move_body(1, &state));
        assert_eq!(t.dem().unwrap().meshes()[0].frame.position, state.pos);
    }
}

#[test]
fn obstacles_and_the_meshes_of_the_objects() {
    let mut t = layer(false);
    t.add_obstacle(obstacle()).unwrap();
    let mut bad = obstacle();
    bad.density = -1.;
    assert!(t.add_obstacle(bad).is_err());
    assert!(t.obstacle(0).is_none());
    t.on_initialize(&object(1e5)).unwrap();
    assert!(t.add_obstacle(obstacle()).is_err());
    // Volume 0.06^3 / 6 m^3 at 1500 kg/m^3; the mesh of the object follows.
    let volume = 3.6e-5;
    let meshes = t.dem().unwrap().meshes();
    assert_eq!(meshes.len(), 2);
    assert!((meshes[0].mass - 1500. * volume).abs() < 1e-8);
    assert_eq!(meshes[1].mass, 50.);
    let o = t.obstacle(0).unwrap();
    assert_eq!((o.pos, o.rot), (obstacle().position, obstacle().rotation));
    let state = at(0.4);
    assert!(t.move_body(0, &state));
    assert_eq!(t.obstacle(0), Some(o));
    assert_eq!(t.dem().unwrap().meshes()[1].frame.position, state.pos);
    // The obstacle stays at rest until it is moved.
    t.advance(2e-4).unwrap();
    assert_eq!(t.obstacle(0), Some(o));
    let mut next = o;
    next.lin_vel.z = -0.5;
    assert!(t.set_obstacle(0, &next) && !t.set_obstacle(1, &next));
    assert_eq!(t.obstacle(0), Some(next));

    // ChVehicleCosimTerrainNodeGranularDEM.cpp:352-386 leaves the mesh at the
    // origin with the volume for its mass; :689 and :696 take mesh i.
    let mut t = layer(true);
    t.add_obstacle(obstacle()).unwrap();
    t.on_initialize(&object(1e5)).unwrap();
    let mesh = &t.dem().unwrap().meshes()[0];
    assert!((mesh.mass - volume).abs() < 1e-10);
    assert_eq!(mesh.frame.position, Vec3::ZERO);
    assert!(t.move_body(0, &state));
    assert_eq!(t.obstacle(0).unwrap().pos, state.pos);
    assert_eq!(t.dem().unwrap().meshes()[1].frame.position, Vec3::ZERO);
}

/// The file of the obstacles in `OutputVisualizationData`, against the
/// compiled statements of the class.
#[test]
fn obstacle_file_matches_the_compiled_text() {
    let line = |kind: &str| TABLE.lines().find_map(|l| l.strip_prefix(kind)).unwrap();
    let (id, hex) = line("V,").split_once(',').unwrap();
    let (id, want): (i32, _) = (id.parse().unwrap(), unhex(hex));
    let peak = RigidObstacle {
        name: "peak".into(),
        position: Vec3::new(0.05, -0.03, 0.4),
        rotation: Quat::IDENTITY,
        ..obstacle()
    };
    let moved = BodyState {
        pos: Vec3::new(0.1, 0.05, 0.5),
        rot: Quat::IDENTITY,
        lin_vel: Vec3::ZERO,
        ang_vel: Vec3::ZERO,
    };
    for quirks in [true, false] {
        let mut t = GranularDemTerrain::from_json(&unhex(line("J,0,")), quirks).unwrap();
        t.compiled_quirks = quirks;
        t.add_obstacle(obstacle()).unwrap();
        t.add_obstacle(peak.clone()).unwrap();
        assert!(t.obstacle_file(id).is_none());
        t.construct().unwrap();
        assert_eq!(t.obstacle_file(id).unwrap(), want);
        assert!(t.obstacle_file(i32::MAX).is_none());
        // The compiled file never moves an obstacle.
        assert!(t.set_obstacle(0, &moved));
        let file = t.obstacle_file(id).unwrap();
        assert_eq!(file == want, quirks);
        assert_eq!(file.contains("0.1,0.05,0.5,1,0,0,0,"), !quirks);
    }
    let mut bare = layer(false);
    bare.construct().unwrap();
    assert!(bare.obstacle_file(0).is_none());
}

#[test]
fn files_of_the_node() {
    let mut t = layer(false);
    assert!(t.settings_info().is_none() && t.particle_file().is_none());
    t.settling_time = 9.5e-4;
    t.settling_output = true;
    for fps in [0., -1., f64::NAN, f64::INFINITY] {
        t.settling_fps = fps;
        assert!(t.settle().is_err() && t.dem().is_none(), "{fps}");
    }
    t.settling_fps = 3000.;
    assert!(t.settling_info(0.).is_none() && t.visualization_file().is_none());
    let steps = t.settle().unwrap().steps;
    assert_eq!(steps, 10);
    // ceil(1 / (3000 * 1e-4)) = 4: the files of steps 1, 5 and 9.
    let files = t.settling_files().to_vec();
    assert_eq!(files.len(), 3);
    let head = "x,y,z,vx,vy,vz,wx,wy,wz,fx,fy,fz";
    let n = t.num_particles();
    for f in &files {
        assert_eq!((f.lines().next(), f.lines().count()), (Some(head), n + 1));
    }
    let g = 9.81 * 1e-4;
    let falling: Vec<f64> = files[0]
        .lines()
        .nth(1)
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    assert!((falling[5] + g).abs() < 1e-6, "{falling:?}");
    let last = t.particle_file().unwrap();
    assert_eq!(last.lines().next(), Some(head));
    assert_ne!(last, files[2]);
    // The columns stay those of the last output.
    assert_eq!(t.visualization_file().unwrap(), last);
    let mut fresh = layer(false);
    fresh.construct().unwrap();
    let vis = fresh.visualization_file().unwrap();
    assert_eq!(
        (vis.lines().next(), vis.lines().count()),
        (Some("x,y,z,absv"), n + 1)
    );

    let info = t.settling_info(1.5).unwrap();
    assert!(info.starts_with(&format!("Number particles:           {n}\n")));
    assert!(info.ends_with("Output?                     YES\nOutput frequency (FPS):     3000\nSettling duration:          0.001\nSettling simulation time:   1.5\n"));
    assert!(t.settling_info(f64::NAN).is_none());
    let want = format!(
        "System settings\n   Integration step size = 0.0001\nTerrain patch dimensions\n   X = 0.4  Y = 0.2\n\
         Terrain material properties\n   Coefficient of friction    = 0.6\n   Coefficient of restitution = 0.4\n   \
         Young modulus              = 200000\n   Poisson ratio              = 0.3\n   Adhesion force             = 0\n   \
         Kn = 200000\n   Gn = 40\n   Kt = 200000\n   Gt = 20\nGranular material properties\n   \
         particle radius  = 0.02\n   particle density = 2000\n   number particles = {n}\n"
    );
    assert_eq!(t.settings_info().unwrap(), want);
    assert!(!t.supports_mesh());
}
