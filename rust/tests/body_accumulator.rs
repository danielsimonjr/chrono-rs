//! Independent persistent body loads and interaction with one-step loads.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, BodyAccumulator, System},
};

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn loads_are_converted_once_and_slots_are_reusable() {
    let mut b = Body::new(2., Vec3::X * 10.).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    let a = b.add_accumulator().unwrap();
    let other = b.add_accumulator().unwrap();
    assert!(b.accumulate_force(a, Vec3::X, Vec3::Z, true));
    assert!(b.accumulate_force(a, Vec3::Y, b.position + Vec3::Z, false));
    assert!(b.accumulate_torque(other, -Vec3::X, false));
    assert!(b.accumulate_torque(other, Vec3::Y, true));
    let first = b.accumulator(a).unwrap();
    close(first.force, 2. * Vec3::Y);
    close(first.torque, 2. * Vec3::Y);
    close(b.accumulator(other).unwrap().torque, 2. * Vec3::Y);
    assert!(b.empty_accumulator(other));
    assert_eq!(b.accumulator(other), Some(BodyAccumulator::default()));
    assert_eq!(b.accumulator_count(), 2);
    assert!(b.accumulate_torque(other, Vec3::X, true));
    b.orientation = Quat::IDENTITY;
    b.apply_force(Vec3::Y);
    b.clear_loads();
    b.apply_force(Vec3::X * 2.);
    let mut s = System::new(Vec3::ZERO);
    s.add_body(b);
    s.step(0.1).unwrap();
    let b = s.body(0).unwrap();
    close(b.velocity, (Vec3::X + Vec3::Y) * 0.1);
    close(b.angular_velocity, (Vec3::X + Vec3::Y * 2.) * 0.1);
    s.step(0.1).unwrap();
    let b = s.body(0).unwrap();
    close(b.velocity, Vec3::X * 0.1 + Vec3::Y * 0.2);
    assert_eq!(b.accumulator(a), Some(first));
}

#[test]
fn invalid_addition_and_failed_step_preserve_all_loads() {
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    let i = b.add_accumulator().unwrap();
    assert!(b.accumulate_torque(i, Vec3::Z * f64::MAX, true));
    let old = b.accumulator(i);
    // The torque would overflow even though the force alone is valid.
    assert!(!b.accumulate_force(i, Vec3::Y * f64::MAX, Vec3::X, false));
    assert!(!b.accumulate_torque(i, Vec3::X * f64::NAN, true));
    assert!(!b.empty_accumulator(i + 1));
    assert_eq!(b.accumulator(i), old);
    b.apply_force(Vec3::X);
    let mut s = System::new(Vec3::ZERO);
    s.add_body(b);
    let before = s.checkpoint().unwrap();
    assert!(s.step(2.).is_err());
    assert_eq!(s.checkpoint().unwrap(), before);
    assert!(s.body_mut(0).unwrap().empty_accumulator(i));
    s.step(0.25).unwrap();
    close(s.body(0).unwrap().velocity, 0.25 * Vec3::X);
}

#[test]
fn full_accumulator_table_rejects_growth_without_losing_indices() {
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    for slot in 0..Body::MAX_ACCUMULATORS {
        assert_eq!(b.add_accumulator(), Some(slot));
    }
    assert_eq!(b.add_accumulator(), None);
    assert!(b.empty_accumulator(Body::MAX_ACCUMULATORS - 1));
    assert_eq!(b.accumulator_count(), Body::MAX_ACCUMULATORS);
}
