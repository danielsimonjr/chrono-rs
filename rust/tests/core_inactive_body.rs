//! Fixed and sleeping bodies (ChBody::SetFixed, ChBody::SetSleeping, ChSystem::ManageSleepingBodies) in the step of
//! `physics::System`. Reference: src/tests/rust/core-inactive-body.sh, which writes rust/tests/core-inactive-body.csv.
//! An inactive body keeps its pose and stored velocities; springs and SMC contacts read them, the NSC solver does
//! not. Columns: scene, step, body, asleep, position, rotation (w, x, y, z), velocity, angular velocity,
//! acceleration and angular acceleration in world axes. An inactive body keeps its stored acceleration.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{
        Body, Material, MeshContactMode, Nsc, PhysicalSmcLaw, Smc, SmcMaterial, Spring, System,
    },
};

const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-inactive-body.csv");

fn body(position: Vec3, velocity: Vec3, spin: Vec3) -> Body {
    let mut b = Body::new(1., position).unwrap();
    b.velocity = velocity;
    b.angular_velocity = spin;
    b
}

fn spring(world: &mut System, a: usize, b: usize, local_a: Vec3, stiffness: f64, damping: f64) {
    world
        .add_link(Spring {
            a,
            b,
            local_a,
            local_b: Vec3::ZERO,
            rest_length: 1.,
            stiffness,
            damping,
        })
        .unwrap();
}

fn smc_material(kn: f64, kt: f64, gn: f64, gt: f64) -> SmcMaterial {
    SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        ..SmcMaterial::default()
    }
}

/// The world of one scene, the bodies it prints and its step count.
fn scene(id: usize) -> (System, Vec<usize>, usize) {
    let gravity = if (1..=4).contains(&id) || id == 7 {
        Vec3::new(0., 0., -9.81)
    } else {
        Vec3::ZERO
    };
    let mut world = System::new(gravity);
    if id == 2 {
        world.joint_solver = Solver::ChronoPsor;
        // The generator replaces the Bullet point by the exact sphere-plane point in double precision.
        world.mesh_contact_mode = MeshContactMode::Auto;
        // The default restitution 0.4f with the minimum bounce speed of 0.15 m/s that the generator sets.
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.4,
            ..Nsc::default()
        })));
    } else {
        assert!(world.set_smc(Some(Smc::default())));
    }
    match id {
        0 => {
            let mut anchor = body(Vec3::ZERO, Vec3::new(0.5, 0., 0.), Vec3::Z);
            anchor.fixed = true;
            world.add_body(anchor);
            let mut b = Body::new(2., Vec3::new(1.2, 0.2, 0.)).unwrap();
            b.inertia = Vec3::new(0.1, 0.2, 0.3);
            world.add_body(b);
            spring(&mut world, 0, 1, Vec3::new(0., 0.2, 0.), 50., 4.);
            (world, vec![1], 300)
        }
        1 | 2 | 7 => {
            world.set_sleeping_allowed(id == 7);
            if id != 2 {
                assert!(world.set_smc_force_law(Some(PhysicalSmcLaw::Hooke)));
            }
            let mut floor =
                Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
            floor.fixed = true;
            if id != 7 {
                floor.velocity = Vec3::new(1., 0., 0.);
            }
            floor.smc_material = smc_material(3e4, 1.2e4, 30., 12.);
            floor.material = Material {
                friction: Some(if id == 2 { 0.4 } else { 0.5 }),
                ..Material::default()
            };
            floor.collision_envelope = 0.01;
            // SetDefaultSuggestedMargin(0) of the generator.
            assert!(floor.set_safe_margin(0.));
            world.add_body(floor);
            let mut sphere = Body::new(1., Vec3::new(0., 0., 0.5 - 1. / 2048.)).unwrap();
            sphere.radius = 0.5;
            sphere.inertia = Vec3::new(0.1, 0.1, 0.1);
            sphere.collision_envelope = 0.01;
            sphere.smc_material = smc_material(1e4, 8e3, 10., 8.);
            sphere.material = Material {
                friction: Some(0.4),
                ..Material::default()
            };
            world.add_body(sphere);
            (world, vec![1], if id == 7 { 800 } else { 300 })
        }
        3 | 4 => {
            world.add_body(body(Vec3::ZERO, Vec3::new(1., 0., 2.), Vec3::Z));
            (world, vec![0], 300)
        }
        5 => {
            world.set_sleeping_allowed(true);
            world.add_body(body(
                Vec3::ZERO,
                Vec3::new(0.05, 0.02, 0.),
                Vec3::new(0., 0., 0.01),
            ));
            let mut ground = body(Vec3::new(0., 3., 0.), Vec3::ZERO, Vec3::ZERO);
            ground.fixed = true;
            world.add_body(ground);
            world.add_body(body(
                Vec3::new(0., 2., 0.),
                Vec3::new(0.05, 0., 0.),
                Vec3::ZERO,
            ));
            spring(&mut world, 1, 2, Vec3::ZERO, 0., 0.5);
            (world, vec![0, 2], 800)
        }
        _ => {
            world.set_sleeping_allowed(true);
            let mut asleep = body(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
            asleep.sleep.asleep = true;
            world.add_body(asleep);
            world.add_body(body(
                Vec3::new(1., 0., 0.),
                Vec3::new(0.5, 0., 0.),
                Vec3::ZERO,
            ));
            spring(&mut world, 0, 1, Vec3::ZERO, 10., 1.);
            (world, vec![0, 1], 300)
        }
    }
}

fn state(b: &Body) -> [f64; 19] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    let (a, aw) = (b.acceleration, b.angular_acceleration);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, aw.x, aw.y,
        aw.z,
    ]
}

fn replay(id: usize, rows: &[Vec<f64>]) -> f64 {
    let (mut world, shown, steps) = scene(id);
    let mut rows = rows.iter();
    let mut worst = 0f64;
    for step in 0..steps {
        if (3..=4).contains(&id) && (step == 10 || step == 20) {
            let b = world.body_mut(0).unwrap();
            if id == 3 {
                b.fixed = step == 10;
            } else {
                b.sleep.asleep = step == 10;
            }
        }
        world.step(DT).unwrap();
        for &body in &shown {
            let b = world.body(body).unwrap();
            if b.fixed {
                continue;
            }
            let row = rows.next().expect("a table row");
            let label = (id, step, body, u8::from(b.sleep.asleep));
            assert_eq!(
                [row[0], row[1], row[2], row[3]],
                [
                    label.0 as f64,
                    label.1 as f64,
                    label.2 as f64,
                    f64::from(label.3)
                ],
                "{label:?}"
            );
            for (k, (&x, &y)) in state(b).iter().zip(&row[4..]).enumerate() {
                // The accelerations are velocity differences over one step: compare them as velocity changes.
                let error = (x - y).abs() * if k < 13 { 1. } else { DT };
                worst = worst.max(error);
                assert!(
                    error <= TOLERANCE,
                    "scene {id} step {step} body {body} column {k}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none(), "scene {id}: rows left over");
    worst
}

#[test]
fn inactive_bodies_match_chsystem() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 4490);
    for id in 0..8 {
        let block: Vec<Vec<f64>> = rows.iter().filter(|r| r[0] == id as f64).cloned().collect();
        let worst = replay(id, &block);
        println!("scene {id}: {} rows, largest error {worst:e}", block.len());
    }
}

#[test]
fn sleep_settings_have_the_chbody_defaults_and_gate_sleeping() {
    // ChBody defaults: IsSleepingAllowed true, GetSleepTime 0.6 s, GetSleepMinLinVel 0.1 m/s, GetSleepMinAngVel 0.04.
    let slow = body(Vec3::ZERO, Vec3::new(0.05, 0., 0.), Vec3::ZERO);
    assert!(slow.sleep.allowed);
    assert_eq!(
        (
            slow.sleep.time,
            slow.sleep.min_speed,
            slow.sleep.min_angular_speed
        ),
        (0.6, 0.1, 0.04)
    );
    for allowed in [true, false] {
        let mut world = System::new(Vec3::ZERO);
        world.set_sleeping_allowed(true);
        world.add_body(slow.clone());
        world.body_mut(0).unwrap().sleep.allowed = allowed;
        world.body_mut(0).unwrap().sleep.time = 0.1;
        // Body::try_sleeping counts the time below both thresholds; IsActive turns false when the body falls asleep.
        for _ in 0..200 {
            world.step(DT).unwrap();
        }
        assert_eq!(world.body(0).unwrap().is_active(), !allowed);
        assert_eq!(world.body(0).unwrap().sleep.asleep, allowed);
    }
    // A speed above min_speed keeps the body awake.
    let mut world = System::new(Vec3::ZERO);
    world.set_sleeping_allowed(true);
    world.add_body(body(Vec3::ZERO, Vec3::new(0.2, 0., 0.), Vec3::ZERO));
    for _ in 0..400 {
        world.step(DT).unwrap();
    }
    assert!(world.body(0).unwrap().is_active());
}

#[test]
fn rejected_sleep_settings_leave_the_state_unchanged() {
    // A negative or non-finite threshold fails the step.
    let mut world = System::new(Vec3::ZERO);
    world.add_body(body(Vec3::ZERO, Vec3::X, Vec3::ZERO));
    world.body_mut(0).unwrap().sleep.time = -1.;
    assert!(world.step(DT).is_err());
    world.body_mut(0).unwrap().sleep.time = 0.6;
    world.body_mut(0).unwrap().sleep.min_speed = f32::NAN;
    assert!(world.step(DT).is_err());
    assert_eq!(world.body(0).unwrap().position, Vec3::ZERO);
    // The checkpoint holds no sleep state, as ChBody::SupportsCheckpoint.
    world.body_mut(0).unwrap().sleep.min_speed = 0.1;
    assert!(world.checkpoint().is_some());
    world.body_mut(0).unwrap().sleep.asleep = true;
    assert!(world.checkpoint().is_none());
    world.body_mut(0).unwrap().sleep.asleep = false;
    world.set_sleeping_allowed(true);
    assert!(world.checkpoint().is_none());
}

#[test]
fn a_sphere_asleep_on_a_fixed_floor_stays_and_reports_no_contact() {
    for nsc in [false, true] {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        if nsc {
            world.joint_solver = Solver::ChronoPsor;
            // The generator replaces the Bullet point by the exact sphere-plane point in double precision.
            world.mesh_contact_mode = MeshContactMode::Auto;
            assert!(world.set_nsc(Some(Nsc::default())));
        } else {
            assert!(world.set_smc(Some(Smc::default())));
        }
        world.set_sleeping_allowed(true);
        let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
        floor.fixed = true;
        floor.collision_envelope = 0.01;
        assert!(floor.set_safe_margin(0.));
        world.add_body(floor);
        let mut sphere = Body::new(1., Vec3::new(0., 0., 0.5)).unwrap();
        sphere.radius = 0.5;
        sphere.collision_envelope = 0.01;
        world.add_body(sphere);
        let mut asleep_at = None;
        for step in 0..1500 {
            world.step(DT).unwrap();
            if asleep_at.is_none() && world.body(1).unwrap().sleep.asleep {
                asleep_at = Some(step);
            }
        }
        let step = asleep_at.expect("the sphere falls asleep");
        assert!(step > 600, "nsc {nsc}: asleep at step {step}");
        let rest = world.body(1).unwrap().position;
        world.step(DT).unwrap();
        assert_eq!(world.body(1).unwrap().position, rest, "nsc {nsc}");
        assert!(world.body(1).unwrap().sleep.asleep, "nsc {nsc}");
        assert!(world.contact_reports().is_empty(), "nsc {nsc}");
        // State vectors leave the asleep body out, as ChAssembly::IntStateGather.
        assert!(world.state_gather().unwrap().x.is_empty(), "nsc {nsc}");
        assert!(world.step_explicit(DT, Default::default()).is_err());
    }
}
