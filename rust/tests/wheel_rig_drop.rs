//! Replay of the compiled ChWheelTestRig in DROP mode with the HMMWV wheel and rigid tire on a rigid patch.
//! Generator: src/tests/rust/wheel-rig-drop.sh, which describes the rows. The rig runs a ChSystemSMC with
//! ChCollisionSystemBullet: the mechanism of the rig (a carrier on a prismatic joint along X, a chassis on a
//! prismatic joint along Z, a slip body locked to the chassis and the hub on a revolute joint about Y) is built
//! here from the masses, inertias and poses of the table, and the hub carries the tire cylinder with the default
//! contact mode of this crate, the Bullet path.
//!
//! Replayed: the free fall of the first 45 steps of 1 ms, at ten times the 2.8e-14 measured (the PSOR solution of
//! the four joints), and the step of the first contact (step 45 in both). Not replayed: the steps after the first
//! contact. The rig attaches the tire cylinder to the hub with a shape frame, so ChCollisionModelBullet places it in
//! a cbtCompoundShape whose margin is the full margin (ChCollisionModelBullet.cpp:288-291). Its proxy then overlaps
//! the patch one step before the cylinder does, and cbtCompoundCollisionAlgorithm tests the bounds of the child
//! before its convex query, so Bullet stores no point at a positive distance and reports one contact in step 45.
//! The scalar path of this crate has no compound for a single primitive: it queries the pair as soon as the proxies
//! overlap, keeps the point found 3e-4 m above the patch and reports two contacts in step 45, where the hub speed
//! then differs by 2.1e-3 m/s. Culling the pair by the exact child bounds at the direct dispatch
//! (physics/contact.rs, the `scalar_direct` call) gives one contact in step 45 and lowers that difference to
//! 6.2e-4 m/s; the rest is not explained.
use chrono_rs::{
    geometry::Cylinder,
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, HertzMaterial, Material, Smc, SmcMaterial, System},
};
use std::f64::consts::FRAC_PI_2;

const ROWS: &str = include_str!("wheel-rig-drop.csv");
const STEPS: usize = 100;
const FIRST_CONTACT: usize = 45;

fn rows(tag: &str) -> Vec<Vec<f64>> {
    ROWS.lines()
        .filter(|l| l.split(',').next() == Some(tag))
        .map(|l| l.split(',').skip(1).map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The hub axis is local Z turned onto world Y, so the rig revolute and the cylinder share it.
fn hub_turn() -> Quat {
    Quat::from_axis_angle(Vec3::X, -FRAC_PI_2)
}

fn apply_material(body: &mut Body, m: &[f64]) {
    body.material = Material {
        friction: Some(m[1]),
        restitution: Some(m[2]),
        ..Material::default()
    };
    body.hertz_material = HertzMaterial {
        young: m[3],
        poisson: m[4],
    };
    body.smc_material = SmcMaterial {
        kn: m[5],
        kt: m[6],
        gn: m[7],
        gt: m[8],
        adhesion: m[9],
        adhesion_dmt: m[10],
    };
}

fn scene() -> (System, f64) {
    let info = &rows("0")[0];
    let bodies = rows("1");
    let materials = rows("2");
    let (dt, gravity, terrain, center, offset, radius) =
        (info[0], info[1], info[2], info[3], info[4], info[5]);
    let mut world = System::new(Vec3::new(0., 0., -gravity));
    world.joint_solver = Solver::ChronoPsor;
    assert_eq!(info[6..12], [1., 0., 1., 1., 1., 1e-4]);
    assert!(world.set_smc(Some(Smc::default())));
    let make = |b: &[f64]| {
        let mut body = Body::new(b[1], Vec3::new(b[5], b[6], b[7])).unwrap();
        body.inertia = Vec3::new(b[2], b[3], b[4]);
        body.fixed = b[14] != 0.;
        body
    };
    // Ground, carrier, chassis and slip body.
    for b in &bodies[..4] {
        world.add_body(make(b));
    }
    let h = &bodies[4];
    let mut hub = make(h);
    hub.orientation = hub_turn();
    hub.inertia = Vec3::new(h[2], h[4], h[3]);
    hub.cylinder = Some(Cylinder::new(radius, 0.254).unwrap());
    assert!(hub.set_safe_margin(Body::SAFE_MARGIN));
    assert_eq!(hub.mesh_cylinder_margin as f32, h[13] as f32);
    apply_material(&mut hub, &materials[0]);
    let hub = world.add_body(hub);
    let p = &bodies[5];
    let mut patch = Body::cuboid(
        p[1],
        Vec3::new(center, offset, terrain - 0.05),
        Vec3::new(1.6, 1., 0.1),
    )
    .unwrap();
    patch.fixed = true;
    assert_eq!(patch.mesh_box_margin as f32, p[13] as f32);
    apply_material(&mut patch, &materials[1]);
    world.add_body(patch);
    let all = world.bodies().to_vec();
    let hub_point = all[hub].position;
    world
        .joints
        .push(Joint::prismatic(1, 0, Vec3::ZERO, Vec3::X, &all).unwrap());
    world
        .joints
        .push(Joint::prismatic(1, 2, Vec3::ZERO, Vec3::Z, &all).unwrap());
    world.joints.push(Joint::weld(2, 3, &all).unwrap());
    world
        .joints
        .push(Joint::revolute(hub, 3, hub_point, Vec3::Y, &all).unwrap());
    (world, dt)
}

/// Hub state in the columns of the table: position, rotation, velocity and angular velocity in
/// world axes. The hub frame of this replay is the C++ hub frame turned by [hub_turn].
fn state(world: &System) -> [f64; 13] {
    let b = world.body(4).unwrap();
    let q = b.orientation * hub_turn().conjugate();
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

#[test]
fn free_fall_and_first_contact_step_match_the_rig() {
    const TOLERANCE: f64 = 2.8e-13;
    let (mut world, dt) = scene();
    let table = rows("3");
    assert_eq!(table.len(), STEPS);
    for (step, row) in table.iter().enumerate().take(FIRST_CONTACT + 1) {
        world.step(dt).unwrap();
        assert_eq!(row[0], step as f64);
        assert!((row[1] - (step + 1) as f64 * dt).abs() < 1e-12);
        let contacts = world.contact_reports().len();
        if step < FIRST_CONTACT {
            assert_eq!((row[2], contacts), (0., 0), "step {step}");
            let worst = state(&world)
                .iter()
                .zip(&row[3..])
                .map(|(a, e)| (a - e).abs())
                .fold(0., f64::max);
            assert!(worst < TOLERANCE, "step {step}: {worst:e}");
        } else {
            assert!(row[2] > 0. && contacts > 0, "step {step}");
        }
    }
}

/// The table is sensitive to the set-up: with a rig step of 2 ms, or the patch 1 mm higher, the replay parts
/// from it before the first contact.
#[test]
fn replay_departs_with_another_step_or_patch_height() {
    let table = rows("3");
    let (mut slow, dt) = scene();
    slow.step(2. * dt).unwrap();
    assert!((state(&slow)[9] - table[0][12]).abs() > 1e-3);
    let (mut raised, dt) = scene();
    raised.body_mut(5).unwrap().position.z += 1e-3;
    let mut first = None;
    for step in 0..FIRST_CONTACT {
        raised.step(dt).unwrap();
        if first.is_none() && !raised.contact_reports().is_empty() {
            first = Some(step);
        }
    }
    assert!(first.is_some_and(|s| s < FIRST_CONTACT), "{first:?}");
}
