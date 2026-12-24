//! ChConveyor as a [Conveyor] of a fixed truss and a fixed plate body that carries the belt velocity, in the SMC step
//! of `physics::System`. Reference: src/tests/rust/conveyor.sh, which writes rust/tests/conveyor.csv: two spheres of
//! radius 0.05 m on the belt (top face z = 0.05) with the Hooke law of ChContactForcePhysicalSMC, step 1e-3 s, 400
//! steps per scene, the exact sphere-plane witnesses of its narrowphase callback. Rows: scene, step, item (spheres 0
//! and 1, plate 2), position, rotation (w, x, y, z), velocity and angular velocity in world axes; step -1 holds the
//! getters. A free body without collision takes the misplaced plate reaction of the C++ (see conveyor.rs) and is not
//! compared.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{
        Body, Conveyor, Material, MeshContactMode, PhysicalSmcLaw, Smc, SmcMaterial, System,
        CONVEYOR_PLATE_MASS,
    },
};

const DT: f64 = 1e-3;
const STEPS: usize = 400;
const RADIUS: f64 = 0.05;
const TOP: f64 = 0.05;
const TABLE: &str = include_str!("conveyor.csv");
/// Relative bound of the replay (relative to max(1, |value|)); the largest deviation is printed by the test.
const TOL: f64 = 1e-11;

fn smc(kn: f64, kt: f64, gn: f64, gt: f64) -> SmcMaterial {
    SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        ..SmcMaterial::default()
    }
}

fn friction(mu: f64) -> Material {
    Material {
        friction: Some(mu),
        ..Material::default()
    }
}

fn rotation(yaw: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Z, yaw)
        * Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2)
}

/// The scene of the generator: the system, the conveyor and the two spheres.
fn scene(id: usize) -> (System, Conveyor, [usize; 2]) {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    assert!(world.set_smc(Some(Smc::default())));
    assert!(world.set_smc_force_law(Some(PhysicalSmcLaw::Hooke)));
    world.mesh_contact_mode = MeshContactMode::Auto;
    let mut conveyor = Conveyor::new(&mut world, 2., 0.1, 0.5).unwrap();
    conveyor.set_fixed(&world, true).unwrap();
    conveyor
        .set_material_surface(&mut world, friction(0.5), smc(3e4, 1.2e4, 30., 12.))
        .unwrap();
    let plate = world.body_mut(conveyor.plate()).unwrap();
    plate.collision_envelope = 0.01;
    assert!(plate.set_safe_margin(0.));
    let rot = rotation(if id == 0 { 0.3 } else { -0.7 });
    if id == 0 {
        conveyor.set_pos(&mut world, Vec3::ZERO).unwrap();
        conveyor.set_rot(&mut world, rot).unwrap();
        conveyor.set_conveyor_speed(&mut world, 0.5).unwrap();
    } else {
        conveyor
            .set_coordsys(&mut world, Frame::new(Vec3::ZERO, rot))
            .unwrap();
        conveyor.set_conveyor_speed(&mut world, 1.2).unwrap();
    }
    let mut sentinel = Body::new(1., Vec3::new(0., 0., 10.)).unwrap();
    sentinel.collide = false;
    world.add_body(sentinel);
    let spheres = [
        Vec3::new(0.1, -0.2, TOP + RADIUS - 1e-3),
        Vec3::new(0.3, -0.1, TOP + 0.08),
    ]
    .map(|p| {
        let mut s = Body::new(0.2, p).unwrap();
        s.radius = RADIUS;
        s.inertia = Vec3::new(2e-3, 2e-3, 2e-3);
        s.collision_envelope = 0.01;
        s.smc_material = smc(1e4, 8e3, 10., 8.);
        s.material = friction(0.4);
        world.add_body(s)
    });
    let s = world.body_mut(spheres[1]).unwrap();
    s.velocity = Vec3::new(0., 0.1, -0.3);
    s.angular_velocity = Vec3::new(2., -1., 4.);
    (world, conveyor, spheres)
}

fn rows(scene: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == scene as f64)
        .collect()
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

fn replay(id: usize) -> f64 {
    let table = rows(id);
    let (mut world, mut conveyor, spheres) = scene(id);
    let mut worst = 0f64;
    for step in 0..STEPS {
        if id == 0 && step == 200 {
            conveyor.set_conveyor_speed(&mut world, -0.3).unwrap();
        }
        world.step(DT).unwrap();
        let items = [spheres[0], spheres[1], conveyor.plate()];
        for (item, &body) in items.iter().enumerate() {
            let row = table
                .iter()
                .find(|r| r[1] == step as f64 && r[2] == item as f64)
                .unwrap();
            let mut actual = state(world.body(body).unwrap());
            if actual[3..7]
                .iter()
                .zip(&row[6..10])
                .map(|(a, e)| a * e)
                .sum::<f64>()
                < 0.
            {
                actual[3..7].iter_mut().for_each(|x| *x = -*x);
            }
            for (a, e) in actual.iter().zip(&row[3..]) {
                let error = (a - e).abs() / e.abs().max(1.);
                assert!(
                    error < TOL,
                    "scene {id} step {step} item {item}: {a} against {e}"
                );
                worst = worst.max(error);
            }
        }
    }
    let info = table.iter().find(|r| r[1] == -1.).unwrap();
    let frame = conveyor.coordsys(&world).unwrap();
    let truss = world.body(conveyor.truss()).unwrap();
    let plate = world.body(conveyor.plate()).unwrap();
    let actual = [
        conveyor.conveyor_speed(),
        f64::from(u8::from(conveyor.is_fixed())),
        conveyor.num_coords_pos_level() as f64,
        conveyor.num_coords_vel_level() as f64,
        conveyor.num_constraints_bilateral() as f64,
        f64::from(u8::from(conveyor.is_collision_enabled())),
        frame.position.x,
        frame.position.y,
        frame.position.z,
        frame.rotation.w,
        frame.rotation.x,
        frame.rotation.y,
        frame.rotation.z,
        truss.mass(),
        plate.mass(),
    ];
    for (a, e) in actual.iter().zip(&info[2..]) {
        assert!((a - e).abs() < 1e-15, "scene {id} getters: {a} against {e}");
    }
    assert_eq!(conveyor.pos(&world), Some(frame.position));
    assert_eq!(conveyor.rot(&world), Some(frame.rotation));
    worst
}

#[test]
fn conveyor_steps_match_the_compiled_conveyor() {
    let worst: Vec<f64> = (0..2).map(replay).collect();
    println!("largest relative deviation per scene: {worst:?}");
}

#[test]
fn conveyor_rejections_leave_the_conveyor_and_the_system_unchanged() {
    let (mut world, mut conveyor, _) = scene(0);
    let before = (
        format!("{:?}", world.bodies().iter().map(state).collect::<Vec<_>>()),
        conveyor.clone(),
    );
    assert!(Conveyor::new(&mut world, 0., 0.1, 0.5).is_err());
    assert!(Conveyor::new(&mut world, 1., f64::NAN, 0.5).is_err());
    assert!(conveyor.set_fixed(&world, false).is_err());
    assert!(conveyor
        .set_conveyor_speed(&mut world, f64::INFINITY)
        .is_err());
    assert!(conveyor
        .set_pos(&mut world, Vec3::new(f64::NAN, 0., 0.))
        .is_err());
    assert!(conveyor
        .set_rot(&mut world, Quat::new(0., 0., 0., 0.))
        .is_err());
    assert!(conveyor
        .set_coordsys(
            &mut world,
            Frame {
                position: Vec3::ZERO,
                rotation: Quat::new(f64::NAN, 0., 0., 0.)
            }
        )
        .is_err());
    let bad = SmcMaterial {
        kn: -1.,
        ..SmcMaterial::default()
    };
    assert!(conveyor
        .set_material_surface(&mut world, friction(0.5), bad)
        .is_err());
    assert_eq!(
        before,
        (
            format!("{:?}", world.bodies().iter().map(state).collect::<Vec<_>>()),
            conveyor.clone()
        )
    );
    assert_eq!(
        conveyor
            .material_surface(&world)
            .map(|(m, s)| (m.friction, s.kn)),
        Some((Some(0.5), 3e4))
    );
    // A system without the conveyor bodies is refused.
    let mut other = System::new(Vec3::ZERO);
    assert!(conveyor.set_conveyor_speed(&mut other, 1.).is_err());
    assert!(conveyor.coordsys(&other).is_none());
    assert!(conveyor.material_surface(&other).is_none());
}

#[test]
fn conveyor_belt_velocity_follows_the_truss_axis_away_from_the_origin() {
    // The C++ adds the truss position to the belt velocity; the plate here moves along the truss X axis only.
    let mut world = System::new(Vec3::ZERO);
    let mut conveyor = Conveyor::new(&mut world, 2., 0.1, 0.5).unwrap();
    assert_eq!(
        (conveyor.conveyor_speed(), conveyor.truss() + 1),
        (1., conveyor.plate())
    );
    conveyor
        .set_coordsys(
            &mut world,
            Frame::new(
                Vec3::new(0.1, -0.2, -0.05),
                Quat::from_axis_angle(Vec3::Z, 0.3),
            ),
        )
        .unwrap();
    conveyor.set_conveyor_speed(&mut world, 0.5).unwrap();
    let plate = world.body(conveyor.plate()).unwrap();
    let expected = Vec3::new(0.5 * 0.3f64.cos(), 0.5 * 0.3f64.sin(), 0.);
    assert!((plate.velocity - expected).norm() < 1e-15);
    assert!(plate.fixed && plate.collide && plate.mass() == CONVEYOR_PLATE_MASS);
    assert_eq!(plate.position, Vec3::new(0.1, -0.2, -0.05));
    let truss = world.body(conveyor.truss()).unwrap();
    assert!(truss.fixed && truss.velocity == Vec3::ZERO);
    // A step keeps the fixed conveyor with its belt velocity.
    world.step(1e-3).unwrap();
    assert!((world.body(conveyor.plate()).unwrap().velocity - expected).norm() < 1e-15);
}

// C++ defect, ChConveyor.cpp:281: the plate velocity is (speed, 0, 0) >> truss, a point transform that adds the
// truss position. The default moves the plate along the truss X axis; compiled_quirks gives the compiled velocity.
#[test]
fn compiled_quirks_add_the_truss_position_to_the_belt_velocity() {
    let mut world = System::new(Vec3::ZERO);
    let mut conveyor = Conveyor::new(&mut world, 2., 0.1, 0.5).unwrap();
    let pose = Frame::new(
        Vec3::new(0.1, -0.2, -0.05),
        Quat::from_axis_angle(Vec3::Z, 0.3),
    );
    conveyor.set_coordsys(&mut world, pose).unwrap();
    conveyor.set_conveyor_speed(&mut world, 0.5).unwrap();
    let along = Vec3::new(0.5 * 0.3f64.cos(), 0.5 * 0.3f64.sin(), 0.);
    let plate = conveyor.plate();
    let belt = |w: &System| w.body(plate).unwrap().velocity;
    assert!((belt(&world) - along).norm() < 1e-15 && !conveyor.compiled_quirks());
    conveyor.set_compiled_quirks(&mut world, true).unwrap();
    let compiled = along + pose.position;
    assert!((belt(&world) - compiled).norm() < 1e-15 && conveyor.compiled_quirks());
    // The quirk stays through the setters; off restores the documented velocity.
    conveyor.set_conveyor_speed(&mut world, 0.5).unwrap();
    assert!((belt(&world) - compiled).norm() < 1e-15);
    conveyor.set_compiled_quirks(&mut world, false).unwrap();
    assert!((belt(&world) - along).norm() < 1e-15);
    // A conveyor of another world is refused with no change.
    let mut other = System::new(Vec3::ZERO);
    assert!(conveyor.set_compiled_quirks(&mut other, true).is_err());
    assert!(!conveyor.compiled_quirks());
}

// SetPos moves truss and plate and keeps the rotation; SetRot keeps the position.
#[test]
fn conveyor_set_pos_and_set_rot_keep_the_other_part() {
    let mut world = System::new(Vec3::ZERO);
    let conveyor = Conveyor::new(&mut world, 2., 0.1, 0.5).unwrap();
    let turn = Quat::from_axis_angle(Vec3::Z, 0.3);
    conveyor.set_rot(&mut world, turn).unwrap();
    conveyor
        .set_pos(&mut world, Vec3::new(0.4, -0.3, 0.2))
        .unwrap();
    assert_eq!(conveyor.pos(&world), Some(Vec3::new(0.4, -0.3, 0.2)));
    assert!((conveyor.rot(&world).unwrap().w - turn.w).abs() < 1e-15);
    let plate = world.body(conveyor.plate()).unwrap();
    assert_eq!(plate.position, Vec3::new(0.4, -0.3, 0.2));
    conveyor.set_rot(&mut world, Quat::IDENTITY).unwrap();
    assert_eq!(conveyor.pos(&world), Some(Vec3::new(0.4, -0.3, 0.2)));
}
