use super::{Joint, Mode};
use crate::{
    math::{Quat, Vec3},
    physics::{Body, System},
};

fn mechanism(mode: Mode, speed: f64) -> System {
    let mut world = System::new(Vec3::ZERO);
    let mut a = Body::new(1., -Vec3::Y).unwrap();
    let mut b = Body::new(1., Vec3::new(2., -2., 0.)).unwrap();
    a.orientation = Quat::from_axis_angle(Vec3::X, 0.8);
    b.orientation = Quat::from_axis_angle(Vec3::Y, -0.6);
    b.velocity = speed * Vec3::X;
    world.add_body(a);
    world.add_body(b);
    let link =
        Joint::distance_at(0, 1, Vec3::ZERO, 2. * Vec3::X, 2., mode, world.bodies()).unwrap();
    world.joints.push(link);
    world
}

fn close(observed: Vec3, expected: Vec3) {
    assert!(
        (observed - expected).norm() < 1e-11,
        "{observed:?} vs {expected:?}"
    );
}

#[test]
fn rotated_anchors_transfer_axial_impulse_and_both_moments() {
    let mut world = mechanism(Mode::Rod, 7.);
    world.step(0.001).unwrap();
    // The axial inverse mass is 1 + 1 + 1² + 2² = 7, so the 7 m/s
    // opening speed produces a unit impulse. Both anchor speeds become 2.
    let a = world.body(0).unwrap();
    let b = world.body(1).unwrap();
    close(a.velocity, Vec3::X);
    close(b.velocity, 6. * Vec3::X);
    close(a.angular_velocity, -Vec3::Z);
    close(b.angular_velocity, 2. * Vec3::Z);
}

#[test]
fn one_sided_limits_allow_separation_or_approach() {
    for (mode, sign) in [(Mode::MaxDistance, 1.), (Mode::MinDistance, -1.)] {
        let mut active = mechanism(mode, 7. * sign);
        active.step(0.001).unwrap();
        close(active.body(0).unwrap().angular_velocity, -sign * Vec3::Z);
        close(active.body(1).unwrap().velocity, 6. * sign * Vec3::X);

        let mut free = mechanism(mode, -7. * sign);
        free.step(0.001).unwrap();
        close(free.body(0).unwrap().angular_velocity, Vec3::ZERO);
        close(free.body(1).unwrap().velocity, -7. * sign * Vec3::X);
    }
}

#[test]
fn coincident_anchors_are_valid_only_for_a_slack_maximum() {
    let mut world = System::new(Vec3::ZERO);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let mut slider = Body::new(1., Vec3::X).unwrap();
    slider.velocity = 2. * Vec3::X;
    world.add_body(slider);
    let link =
        |mode, length| Joint::distance_at(0, 1, Vec3::X, Vec3::X, length, mode, world.bodies());
    assert!(link(Mode::Rod, 1.).is_none());
    assert!(link(Mode::MinDistance, 1.).is_none());
    assert!(link(Mode::MaxDistance, 0.).is_none());
    assert!(link(Mode::MaxDistance, f64::NAN).is_none());
    world.joints.push(link(Mode::MaxDistance, 0.5).unwrap());
    world.step(0.5).unwrap();
    close(world.body(1).unwrap().velocity, Vec3::X);
}
