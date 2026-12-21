//! HMMWV wheel kinematics and tire loads on a rigid spindle.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    wheel::{FialaTire, WheelSpec},
};
use std::f64::consts::FRAC_PI_2;

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const TIRE: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json");
const LINEAR: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Fiala_converted.json");

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}
fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}
fn wheel() -> WheelSpec {
    WheelSpec::from_json(WHEEL).unwrap()
}
fn mounted(position: Vec3, offset: f64, tire: &str) -> (System, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(10., position).unwrap());
    let id = world
        .add_wheel(
            0,
            wheel(),
            offset,
            Some(FialaTire::from_json(tire).unwrap()),
        )
        .unwrap();
    (world, id)
}

#[test]
fn bare_wheel_uses_signed_local_offset_and_spindle_point_velocity() {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(10., Vec3::new(1., 2., 3.)).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    body.velocity = Vec3::new(4., 5., 6.);
    body.angular_velocity = Vec3::new(2., 3., 4.);
    world.add_body(body);
    let id = world.add_wheel(0, wheel(), -0.5, None).unwrap();
    let state = world.wheel_state(id).unwrap();
    near(state.position, Vec3::new(1.5, 2., 3.));
    near(state.orientation.rotate(Vec3::Y), -Vec3::X);
    near(state.velocity, Vec3::new(4., 7., 4.5));
    near(state.angular_velocity, Vec3::new(2., 3., 4.));
    close(state.omega, -2.);
    near(state.force, Vec3::ZERO);
    near(state.moment, Vec3::ZERO);
    let spindle = world.body(0).unwrap();
    close(spindle.mass(), 28.8);
    near(spindle.inertia, Vec3::new(1.4634, 1.6243, 1.4634));
}

#[test]
fn moving_tire_applies_patch_moment_and_offset_force_exactly_once_each_step() {
    let (mut world, id) = mounted(0.45 * Vec3::Z, 0.2, TIRE);
    let spindle = world.body_mut(0).unwrap();
    close(spindle.mass(), 66.4);
    near(spindle.inertia, Vec3::new(5.3034, 8.3143, 5.3034));
    spindle.velocity = Vec3::new(4.5, 0., -0.1);
    spindle.angular_velocity = 10.01 * Vec3::Y;
    // 20 mm compression uses the vertical table, plus 750 N of damping.
    // 0.1% longitudinal slip stays in the linear branch of the Fiala law.
    let fz = 3477. + 750.;
    let fx = 193929. * 0.001;
    let force = Vec3::new(fx, 0., fz);
    let my = -0.45 * fx - 0.015 * fz;
    let state = world.wheel_state(id).unwrap();
    close(state.depth, 0.02);
    near(state.force, force);
    near(state.moment, my * Vec3::Y);
    let dt = 0.0001;
    for step in 0..4 {
        let v = world.body(0).unwrap().velocity;
        let load = world.wheel_state(id).unwrap().force;
        world.step(dt).unwrap();
        let spindle = world.body(0).unwrap();
        near(spindle.velocity, v + dt * load / 66.4);
        if step == 0 {
            near(
                spindle.angular_velocity,
                10.01 * Vec3::Y
                    + dt * Vec3::new(0.2 * fz / 5.3034, my / 8.3143, -0.2 * fx / 5.3034),
            );
        }
    }
}

#[test]
fn normal_load_follows_translated_inclined_road_and_vanishes_in_flight() {
    let origin = Vec3::new(2., 3., 1.);
    let normal = Vec3::new(-0.6, 0., 0.8);
    let (mut world, id) = mounted(origin + 0.45 * normal, 0., TIRE);
    let off = world.wheel_state(id).unwrap();
    close(off.depth, 0.);
    near(off.force, Vec3::ZERO);
    near(off.moment, Vec3::ZERO);
    assert!(world.set_wheel_road(id, origin, 5. * normal, 0.4));
    let state = world.wheel_state(id).unwrap();
    close(state.depth, 0.02);
    near(state.force, 3477. * normal);
    near(state.moment, Vec3::ZERO);
    world.body_mut(0).unwrap().velocity = normal;
    near(world.wheel_state(id).unwrap().force, Vec3::ZERO);
    world.body_mut(0).unwrap().position = origin + 0.5 * normal;
    close(world.wheel_state(id).unwrap().depth, 0.);
}

#[test]
fn camber_reduces_projected_radius_and_shifts_the_normal_load() {
    // Local Y is tilted upwards, so the low point lies on the +Y side.
    let (mut world, id) = mounted((0.8 * 0.464 - 0.01) * Vec3::Z, 0., LINEAR);
    world.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::X, 0.6_f64.asin());
    // ChTire::DiscTerrainCollision1pt uses AB = 0.8 R and measures
    // AP along the projected normal (0, -0.6, 0.8) through the terrain
    // sample beneath the low point. Here AP = 0.456 m exceeds AB.
    let clear = world.wheel_state(id).unwrap();
    close(clear.depth, 0.);
    near(clear.force, Vec3::ZERO);

    world.body_mut(0).unwrap().position.z = 0.24;
    let state = world.wheel_state(id).unwrap();
    let ap = 0.6 * (0.6 * 0.464) + 0.8 * 0.24;
    let depth = 0.8 * 0.464 - ap;
    // Single-point ChTire constructs a matrix diag(0.8,0.8,1).
    // Its non-unit quaternion has w²=0.9 and scales vectors by 2w²−1.
    let fz = 0.8 * 326332.4234 * depth;
    close(state.depth, depth);
    near(state.force, fz * Vec3::Z);
    // The second terrain query is at y = 0.6 AP, not the disc low point.
    near(state.moment, (0.6 * ap * fz) * Vec3::X);
}

#[test]
fn bad_inputs_roll_back_and_checkpoint_replays_nondefault_road_and_pending_load() {
    let (mut world, id) = mounted(0.65 * Vec3::Z, -0.15, TIRE);
    assert!(world.set_wheel_road(id, 0.2 * Vec3::Z, Vec3::Z, 0.31));
    let spindle = world.body_mut(0).unwrap();
    spindle.velocity = 4. * Vec3::X;
    spindle.apply_force(5. * Vec3::Y);
    let initial = world.checkpoint().unwrap();
    let bad = Vec3::new(f64::NAN, 1., 1.);
    for (point, normal, mu) in [
        (bad, Vec3::Z, 0.5),
        (Vec3::ZERO, bad, 0.5),
        (Vec3::ZERO, Vec3::ZERO, 1.),
        (Vec3::ZERO, Vec3::X, 1.),
        (Vec3::ZERO, -Vec3::Z, 1.),
        (Vec3::ZERO, Vec3::Z, -0.1),
        (Vec3::ZERO, Vec3::Z, f64::INFINITY),
    ] {
        assert!(!world.set_wheel_road(id, point, normal, mu));
    }
    assert!(!world.set_wheel_road(usize::MAX, Vec3::ZERO, Vec3::Z, 1.));
    assert!(world.wheel_state(usize::MAX).is_none());
    assert!(world.add_wheel(1, wheel(), 0., None).is_none());
    assert!(world.add_wheel(0, wheel(), f64::NAN, None).is_none());
    assert!(world.step(f64::MAX).is_err());
    assert_eq!(initial, world.checkpoint().unwrap());
    let mut replay = System::from_checkpoint(&initial).unwrap();
    let limit = 0.5568 * 3477. * f64::from(0.31_f32) / 0.8;
    close(
        replay.wheel_state(id).unwrap().force.x,
        -limit + limit * limit / (4. * 193929.),
    );
    for _ in 0..5 {
        world.step(0.0001).unwrap();
        replay.step(0.0001).unwrap();
    }
    assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
}

#[test]
fn yawed_wheel_rotates_combined_slip_forces_and_aligning_moment_into_world() {
    let (mut world, id) = mounted(0.45 * Vec3::Z, 0., TIRE);
    let spindle = world.body_mut(0).unwrap();
    spindle.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    spindle.velocity = Vec3::new(-4.5 * 0.05_f64.tan(), 4.5, -523. / 7500.);
    spindle.angular_velocity = -11. * Vec3::X;
    assert!(world.set_wheel_road(id, Vec3::ZERO, Vec3::Z, 0.6));
    // ChFialaTire::FialaPatchForces at 4 kN, 10% slip and 0.05 rad side slip.
    // The wheel rolls along +Y and has its axle along -X. The terrain
    // supplies 0.6f before conversion to double in the Fiala model.
    let state = world.wheel_state(id).unwrap();
    let force = Vec3::new(1832.3607971553715, 2705.756991333471, 4000.);
    let patch_moment = Vec3::new(60., 0., 92.11135891975005);
    near(state.force, force);
    near(state.moment, patch_moment + (-0.45 * Vec3::Z).cross(force));
}

#[test]
fn moving_wheel_crosses_friction_boundary_during_checkpoint_replay() {
    let (mut world, id) = mounted(Vec3::new(-0.002, 0., 0.45), 0., TIRE);
    for (x, mu) in [(-1., 0.2), (1., 0.9)] {
        world
            .wheel_terrain_mut()
            .add_patch(Frame::new(x * Vec3::X, Quat::IDENTITY), 2., 2., mu)
            .unwrap();
    }
    world.body_mut(0).unwrap().velocity = 4. * Vec3::X;
    let before = world.wheel_state(id).unwrap();
    let limit = 0.5568 * 3477. * f64::from(0.2_f32) / 0.8;
    close(before.force.x, -limit + limit * limit / (4. * 193929.));
    let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for s in [&mut world, &mut restored] {
        s.step(0.001).unwrap();
        let after = s.wheel_state(id).unwrap();
        assert!(after.position.x > 0.);
        close(
            s.wheel_terrain()
                .sample(after.position.x, 0.)
                .unwrap()
                .friction,
            0.9,
        );
        // The wheel is still sliding, with roughly four times more grip.
        assert!(after.force.x < 3.5 * before.force.x);
        let vx = after.velocity.x;
        s.step(0.001).unwrap();
        close(
            s.body(0).unwrap().velocity.x,
            vx + 0.001 * after.force.x / 66.4,
        );
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

#[test]
fn road_override_hides_shared_heightfield_until_cleared() {
    let (mut world, id) = mounted(0.5 * Vec3::Z, 0., TIRE);
    world
        .wheel_terrain_mut()
        .add_heightfield(Vec3::ZERO, 2., 2., 2, vec![0.05; 4], 0.7)
        .unwrap();
    close(world.wheel_state(id).unwrap().depth, 0.02);
    assert!(world.set_wheel_road(id, Vec3::ZERO, Vec3::Z, 0.25));
    near(world.wheel_state(id).unwrap().force, Vec3::ZERO);
    world
        .wheel_terrain_mut()
        .add_plane(0.06 * Vec3::Z, Vec3::Z, 0.45)
        .unwrap();
    let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert!(!copy.use_wheel_terrain(usize::MAX));
    near(copy.wheel_state(id).unwrap().force, Vec3::ZERO);
    assert!(copy.use_wheel_terrain(id));
    let shared = copy.wheel_state(id).unwrap();
    close(shared.depth, 0.03);
    near(shared.force, 6190. * Vec3::Z);
    close(copy.wheel_terrain().sample(0., 0.).unwrap().friction, 0.45);
}

#[test]
fn cambered_tire_uses_friction_at_projected_contact_not_first_query() {
    let (mut world, id) = mounted(0.24 * Vec3::Z, 0., LINEAR);
    let body = world.body_mut(0).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::X, 0.6_f64.asin());
    body.velocity = 4. * Vec3::X;
    // The first query at y=.2784 misses this strip. The projection
    // samples it at y=.215424, so its friction controls the patch force.
    world
        .wheel_terrain_mut()
        .add_patch(Frame::new(0.215 * Vec3::Y, Quat::IDENTITY), 2., 0.04, 0.25)
        .unwrap();
    let state = world.wheel_state(id).unwrap();
    let fz = 326332.4234 * 0.01216;
    let limit = 0.7547287500000001 * fz * 0.25 / 0.8;
    let fx = -limit + limit * limit / (4. * 436568.16935231946);
    near(state.force, 0.8 * Vec3::new(fx, 0., fz));
    near(
        state.moment,
        Vec3::new(0., 0.215424, -0.24).cross(state.force),
    );
}
