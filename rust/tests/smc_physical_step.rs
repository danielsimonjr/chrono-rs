//! ChSystemSMC with ChContactForcePhysicalSMC installed by SetContactForceTorqueAlgorithm, in the rigid SMC step of
//! `physics::System`. Reference: src/tests/rust/smc-physical-step.sh, which writes rust/tests/smc-physical-step.csv.
//! A sphere of radius 0.5 m on a fixed box (top face z = 0), step 1e-3 s, 400 steps per scene. Columns: scene,
//! step, overlapping contacts, position, rotation (w, x, y, z), velocity and angular velocity in world axes.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, Material, MeshContactMode, PhysicalSmcLaw, Smc, SmcMaterial, System},
};

const DT: f64 = 1e-3;
const STEPS: usize = 400;
const TABLE: &str = include_str!("smc-physical-step.csv");

fn material(kn: f64, kt: f64, gn: f64, gt: f64) -> SmcMaterial {
    SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        ..SmcMaterial::default()
    }
}

/// The scene of one table block: law, tangential model, slip threshold, gravity and the initial state.
fn scene(id: usize) -> System {
    let gravity = if id == 1 {
        Vec3::new(2., 0., -9.81)
    } else {
        Vec3::new(0., 0., -9.81)
    };
    let mut world = System::new(gravity);
    let settings = Smc {
        one_step: id != 2,
        slip_threshold: if id == 3 { 0.5 } else { 1e-4 },
        ..Smc::default()
    };
    assert!(world.set_smc(Some(settings)));
    let law = if id == 1 || id == 3 {
        PhysicalSmcLaw::Hertz
    } else {
        PhysicalSmcLaw::Hooke
    };
    assert!(world.set_smc_force_law(Some(law)));
    world.mesh_contact_mode = MeshContactMode::Auto;
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    floor.smc_material = material(3e4, 1.2e4, 30., 12.);
    floor.material = Material {
        friction: Some(0.5),
        ..Material::default()
    };
    // Envelope 0.01 m and margin 0 of the generator, and the exact sphere-plane point of its narrowphase callback.
    floor.collision_envelope = 0.01;
    assert!(floor.set_safe_margin(0.));
    world.add_body(floor);
    let z = if id == 4 {
        0.5 + 1. / 256.
    } else {
        0.5 - 1. / 2048.
    };
    let mut sphere = Body::new(1., Vec3::new(0., 0., z)).unwrap();
    sphere.radius = 0.5;
    sphere.inertia = Vec3::new(0.1, 0.1, 0.1);
    sphere.velocity = [
        Vec3::new(2., 0., 0.),
        Vec3::new(1., 0., 0.),
        Vec3::new(1., 0., 0.),
        Vec3::new(2., 0., 0.),
        Vec3::new(0.3, 0., -1.),
    ][id];
    sphere.angular_velocity = [
        Vec3::ZERO,
        Vec3::new(0., 2., 0.),
        Vec3::new(0., -6., 0.),
        Vec3::ZERO,
        Vec3::ZERO,
    ][id];
    sphere.collision_envelope = 0.01;
    sphere.smc_material = material(1e4, 8e3, 10., 8.);
    sphere.material = Material {
        friction: Some(0.4),
        ..Material::default()
    };
    world.add_body(sphere);
    world
}

fn rows(id: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == id as f64)
        .collect()
}

fn state(world: &System) -> [f64; 13] {
    let b = world.body(1).unwrap();
    let q: Quat = b.orientation;
    [
        b.position.x,
        b.position.y,
        b.position.z,
        q.w,
        q.x,
        q.y,
        q.z,
        b.velocity.x,
        b.velocity.y,
        b.velocity.z,
        b.angular_velocity.x,
        b.angular_velocity.y,
        b.angular_velocity.z,
    ]
}

/// Largest deviation of the state over the scene, after checking the overlapping contacts of each step.
fn replay(id: usize) -> f64 {
    let mut world = scene(id);
    let table = rows(id);
    assert_eq!(table.len(), STEPS);
    let mut worst = 0f64;
    for (step, row) in table.iter().enumerate() {
        assert_eq!(row[1], step as f64);
        let overlapping = world
            .contacts()
            .unwrap()
            .iter()
            .filter(|hit| hit.contact.depth < 0.)
            .count();
        assert_eq!(overlapping as f64, row[2], "scene {id} step {step}");
        world.step(DT).unwrap();
        let mut actual = state(&world);
        // q and -q are one rotation: compare with the sign of the reference.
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
            worst = worst.max((a - e).abs());
        }
    }
    worst
}

// Closed-form force law and semi-implicit Euler on exact sphere-plane geometry: the tolerance of
// closed-form code.
const TOLERANCE: f64 = 1e-11;

#[test]
fn physical_smc_matches_the_compiled_rigid_step() {
    for id in 0..5 {
        let error = replay(id);
        eprintln!("scene {id}: {error:e}");
        assert!(error < TOLERANCE, "scene {id}: {error}");
    }
}

#[test]
fn scenes_cover_rolling_sign_changes_threshold_and_separation() {
    let column = |id: usize, k: usize| rows(id).iter().map(|r| r[k]).collect::<Vec<f64>>();
    // Sliding to rolling: the contact speed vx - 0.5 wy falls from 2 m/s to zero.
    let (vx, wy) = (column(0, 10), column(0, 14));
    assert!((vx[STEPS - 1] - 0.5 * wy[STEPS - 1]).abs() < 1e-3);
    // Backspin: the sphere turns back; past the Coulomb cap the damping of the None model takes the slip
    // toward rolling without the cap.
    let (vx, wy) = (column(2, 10), column(2, 14));
    let slip: Vec<f64> = vx.iter().zip(&wy).map(|(v, w)| v - 0.5 * w).collect();
    assert!(vx[0] > 0. && vx[STEPS - 1] < 0.);
    assert!(slip[0] > 3. && slip[STEPS - 1] > 0. && slip[STEPS - 1] < 0.01);
    // Above the threshold friction acts; once the slip is below 0.5 m/s the velocities stay constant.
    let (vx, wy) = (column(3, 10), column(3, 14));
    let slip: Vec<f64> = vx.iter().zip(&wy).map(|(v, w)| v - 0.5 * w).collect();
    assert!(slip[0] > 0.5 && slip[STEPS - 1] < 0.5 && slip[STEPS - 1] > 0.);
    assert_eq!(vx[STEPS - 1], vx[STEPS - 2]);
    assert!((wy[STEPS - 1] - wy[STEPS - 2]).abs() < 1e-12);
    // The drop separates: some steps have no overlapping contact after the first touch.
    let contacts = column(4, 2);
    let first = contacts.iter().position(|&c| c == 1.).unwrap();
    assert!(contacts[first..].contains(&0.));
}

#[test]
fn a_force_law_needs_smc_and_rejection_keeps_the_state() {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    assert!(!world.set_smc_force_law(Some(PhysicalSmcLaw::Hooke)));
    assert_eq!(world.smc_force_law(), None);
    assert!(world.set_smc(Some(Smc::default())));
    assert!(world.set_smc_force_law(Some(PhysicalSmcLaw::Hertz)));
    assert_eq!(world.smc_force_law(), Some(PhysicalSmcLaw::Hertz));
    // Disabling SMC removes the law; the default force is back when SMC returns.
    assert!(world.set_smc(None));
    assert_eq!(world.smc_force_law(), None);
    assert!(world.set_smc(Some(Smc::default())));
    assert_eq!(world.smc_force_law(), None);
}

#[test]
fn the_physical_law_differs_from_the_default_force_and_rejects_adhesion() {
    // The default ChContactSMC force on the same scene leaves a different state after one step.
    let mut physical = scene(0);
    let mut default = scene(0);
    assert!(default.set_smc_force_law(None));
    physical.step(DT).unwrap();
    default.step(DT).unwrap();
    assert!((state(&physical)[9] - state(&default)[9]).abs() > 1e-3);
    // Adhesion is not supported by ChContactForcePhysicalSMC: the step fails and leaves the state as it was.
    // The composite takes the smaller adhesion, so both surfaces need one.
    let mut world = scene(0);
    for id in 0..2 {
        world.body_mut(id).unwrap().smc_material.adhesion = 1.;
    }
    let before = state(&world);
    assert!(world.step(DT).is_err());
    assert_eq!(state(&world), before);
}

#[test]
fn checkpoints_keep_the_force_law() {
    let mut world = scene(3);
    for _ in 0..10 {
        world.step(DT).unwrap();
    }
    let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert_eq!(copy.smc_force_law(), Some(PhysicalSmcLaw::Hertz));
    for _ in 0..10 {
        world.step(DT).unwrap();
        copy.step(DT).unwrap();
    }
    assert_eq!(state(&copy), state(&world));
}
