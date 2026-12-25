//! ChFeeder in the NSC step of `physics::System`. Reference: src/tests/rust/core-feeder.sh, which writes
//! rust/tests/core-feeder.csv. A sphere rests on, or drops on, a fixed floor that is the feeder object; the feeder
//! vibrates in a frame at (0.5, -0.2, 0.1) turned 0.3 rad about Z. Columns: scene, step, position, rotation (w, x, y,
//! z), velocity and angular velocity in world axes.
use chrono_rs::{
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, Feeder, Material, MeshContactMode, Nsc, System, MAX_FEEDERS},
};

/// The closed-form contact of core_nsc_restitution, which matches at 1e-11 over 300 steps. Friction 0.4f is the
/// single-precision value of the compiled material: the sliding rows saturate at it.
const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-feeder.csv");
const REST: f64 = 0.5 - 1. / 2048.;

/// Start height and vertical speed, linear and angular speed of the vibration of each scene.
const SCENES: [(f64, f64, [f64; 3], [f64; 3]); 8] = [
    (REST, 0., [0.3, 0.1, 0.05], [0., 0., 0.5]),
    (0.505, -0.5, [0.3, 0.1, 0.05], [0., 0., 0.5]),
    (REST, 0., [0.3, 0., -0.05], [0., 0., -0.25]),
    (REST, 0., [0.; 3], [0.; 3]),
    (0.505, -0.5, [0.3, 0.1, 0.05], [0.4, -0.3, 0.5]),
    (0.505, -0.5, [0.3, 0.1, 0.05], [0.4, -0.3, 0.5]),
    (REST, 0., [0.3, 0.1, 0.], [0., 0., 0.5]),
    (REST, 0., [0.3, 0.1, 0.], [0., 0., 0.5]),
];
/// The index of the sphere: scenes 5 and 7 add it before the floor and make it the feeder object. Bullet then takes the
/// sphere as body A, so the point B and the sign of a zero normal speed change.
const SPHERE: [usize; 8] = [1, 1, 1, 1, 1, 0, 1, 0];

fn reference() -> Frame {
    let (s, c) = 0.15f64.sin_cos();
    Frame {
        position: Vec3::new(0.5, -0.2, 0.1),
        rotation: Quat::new(c, 0., 0., s),
    }
}

/// The scene `id` and the index of its feeder.
fn scene(id: usize, quirks: bool) -> (System, usize) {
    let (z, vz, v, w) = SCENES[id];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::ChronoPsor;
    world.mesh_contact_mode = MeshContactMode::Auto;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.4,
        bounce_threshold: 0.15,
        ..Nsc::default()
    })));
    let surface = Material {
        friction: Some(f64::from(0.4f32)),
        ..Material::default()
    };
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    floor.material = surface;
    floor.collision_envelope = 0.01;
    assert!(floor.set_safe_margin(0.));
    if SPHERE[id] == 1 {
        world.add_body(floor.clone());
    }
    let mut sphere = Body::new(1., Vec3::new(0., 0., z)).unwrap();
    sphere.radius = 0.5;
    sphere.inertia = Vec3::new(0.1, 0.1, 0.1);
    sphere.collision_envelope = 0.01;
    sphere.material = surface;
    sphere.velocity = Vec3::new(0., 0., vz);
    world.add_body(sphere);
    if SPHERE[id] == 0 {
        world.add_body(floor);
    }
    // The body that was added first: the floor, or the sphere in scenes 5 and 7.
    let feeder = world.add_feeder(0).unwrap();
    let [vx, vy, vz] = v;
    let [wx, wy, wz] = w;
    world
        .set_feeder_vibration(
            feeder,
            reference(),
            Vec3::new(vx, vy, vz),
            Vec3::new(wx, wy, wz),
        )
        .unwrap();
    world.set_feeder_compiled_quirks(feeder, quirks).unwrap();
    (world, feeder)
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// Largest error of one scene against its rows.
fn replay(id: usize, rows: &[&Vec<f64>]) -> f64 {
    let (mut world, _) = scene(id, true);
    assert_eq!(rows.len(), 300);
    let mut worst = 0f64;
    for (step, row) in rows.iter().enumerate() {
        world.step(DT).unwrap();
        assert_eq!([row[0], row[1]], [id as f64, step as f64]);
        for (k, (&x, &y)) in state(world.body(SPHERE[id]).unwrap())
            .iter()
            .zip(&row[2..])
            .enumerate()
        {
            let error = (x - y).abs();
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "scene {id} step {step} column {k}: {x} vs {y}"
            );
        }
    }
    worst
}

#[test]
fn feeder_matches_the_compiled_chfeeder() {
    let rows = rows();
    assert_eq!(rows.len(), 2400);
    for id in 0..SCENES.len() {
        let scene: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == id as f64).collect();
        let worst = replay(id, &scene);
        println!("scene {id}: largest error {worst:e}");
    }
}

#[test]
fn the_feeder_drives_the_sphere_and_the_default_keeps_the_gap_term() {
    // Without the feeder the resting sphere of scene 0 stays still; with it the sphere moves along the floor.
    let (mut world, feeder) = scene(0, false);
    world
        .set_feeder_vibration(feeder, Frame::IDENTITY, Vec3::ZERO, Vec3::ZERO)
        .unwrap();
    for _ in 0..50 {
        world.step(DT).unwrap();
    }
    assert_eq!(world.body(1).unwrap().velocity.x, 0.);
    let (mut driven, _) = scene(0, false);
    for _ in 0..50 {
        driven.step(DT).unwrap();
    }
    assert!(driven.body(1).unwrap().velocity.norm() > 1e-3);
    // Scene 1 hovers at the gap with the compiled feeder; the default lets the sphere land on the floor.
    let (mut landed, _) = scene(1, false);
    for _ in 0..300 {
        landed.step(DT).unwrap();
    }
    let rows = rows();
    let last = rows.iter().find(|r| r[0] == 1. && r[1] == 299.).unwrap();
    assert!(
        last[4] > 0.5049,
        "the compiled feeder holds the sphere at {}",
        last[4]
    );
    assert!(
        landed.body(1).unwrap().position.z < 0.5001,
        "{}",
        landed.body(1).unwrap().position.z
    );
    // Scene 3: the default recovers the overlap that the compiled feeder keeps.
    let (mut recovered, _) = scene(3, false);
    for _ in 0..300 {
        recovered.step(DT).unwrap();
    }
    assert!(recovered.body(1).unwrap().position.z > REST + 1e-4);
}

#[test]
fn feeder_rejections_leave_the_system_unchanged() {
    let (mut world, feeder) = scene(0, true);
    let before = *world.feeder(feeder).unwrap();
    assert_eq!(world.add_feeder(2), None);
    assert!(world.set_feeder_object(feeder, 2).is_err());
    assert!(world.set_feeder_object(1, 0).is_err());
    let bad = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0.5, 0., 0., 0.),
    };
    assert!(world
        .set_feeder_vibration(feeder, bad, Vec3::ZERO, Vec3::ZERO)
        .is_err());
    assert!(world
        .set_feeder_vibration(feeder, reference(), Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO)
        .is_err());
    assert!(world
        .set_feeder_vibration(7, reference(), Vec3::ZERO, Vec3::ZERO)
        .is_err());
    assert!(world.set_feeder_compiled_quirks(7, false).is_err());
    assert_eq!(world.feeders(), &[before]);
    assert_eq!(world.feeder(1), None);
    // The getters read back what the scene set.
    let (frame, v, w) = before.vibration();
    assert_eq!(frame, reference());
    assert_eq!((v, w), (Vec3::new(0.3, 0.1, 0.05), Vec3::new(0., 0., 0.5)));
    assert_eq!(before.body(), 0);
    // The step calls feed, which writes contact_ct into the normal and tangent rows of each contact on the floor.
    // At the frame origin with the normal +Z the screw speed is the rotated (0.3, 0.1, 0.05), ascending.
    let rotated = reference().rotation.rotate(Vec3::new(0.3, 0.1, 0.05));
    let ct = before.contact_ct(reference().position, [Vec3::Z, Vec3::X, Vec3::Y]);
    assert!(
        (ct - Vec3::new(0., -rotated.x, -rotated.y)).norm() < 1e-16,
        "{ct:?}"
    );
    assert!(before.compiled_quirks());
    assert_eq!(
        Feeder::new(4).vibration(),
        (Frame::IDENTITY, Vec3::ZERO, Vec3::ZERO)
    );
    assert_eq!(
        [
            Feeder::NUM_COORDS_POS_LEVEL,
            Feeder::NUM_COORDS_VEL_LEVEL,
            Feeder::NUM_CONSTRAINTS_BILATERAL
        ],
        [0; 3]
    );
    // The feeder body stays in the system while a feeder uses it.
    assert!(!world.remove_body(0));
    assert!(world.body(0).is_some());
    world.set_feeder_object(feeder, 1).unwrap();
    assert_eq!(world.feeder(feeder).unwrap().body(), 1);
    // The checkpoint holds the feeder with its object, which the compiled archive drops.
    let copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert_eq!(copy.feeder(feeder), world.feeder(feeder));
    let mut full = System::new(Vec3::ZERO);
    full.add_body(Body::new(1., Vec3::ZERO).unwrap());
    for _ in 0..MAX_FEEDERS {
        full.add_feeder(0).unwrap();
    }
    assert_eq!(full.add_feeder(0), None);
}
