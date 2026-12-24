//! `SetFixedStepSize`, `GetFixedStepSize` and `AdvanceSimulation(duration)`
//! of `ChSystemDem`: round(duration / step) steps of the f32 step size,
//! compared with the same steps taken one by one. Exact.
use chrono_rs::{
    dem::{Dem, Error, MAX_ADVANCE_STEPS},
    math::Vec3,
};

fn system() -> Dem {
    let mut d = Dem::new(
        0.5,
        1.,
        1e4,
        2.,
        Vec3::new(0., 0., -9.81),
        Vec3::new(-2., -2., 0.),
        Vec3::new(2., 2., 4.),
    )
    .unwrap();
    d.add_particle(Vec3::new(0., 0., 1.), Vec3::new(0.5, 0., 0.))
        .unwrap();
    d
}

#[test]
fn advance_simulation_takes_rounded_fixed_steps() {
    let mut d = system();
    assert_eq!(d.fixed_step_size(), f64::from(1e-4_f32));
    assert!(d.set_fixed_step_size(1e-3));
    assert_eq!(d.fixed_step_size(), f64::from(1e-3_f32));
    // 0.0104 s is 10.4 steps: ten are taken.
    assert_eq!(d.advance_steps(0.0104), Some(10));
    assert_eq!(d.advance_steps(0.0106), Some(11));
    let mut manual = d.clone();
    let advanced = d.advance_simulation(0.0104).unwrap();
    assert_eq!(advanced, 10. * f64::from(1e-3_f32));
    for _ in 0..10 {
        manual.step(f64::from(1e-3_f32)).unwrap();
    }
    assert_eq!(d.checkpoint(), manual.checkpoint());
    assert!(d.time() > 0.);
    // The size survives checkpoints.
    let back = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(back.fixed_step_size(), f64::from(1e-3_f32));
}

#[test]
fn invalid_sizes_and_durations_leave_the_state_unchanged() {
    let mut d = system();
    let before = d.checkpoint().unwrap();
    for bad in [0., -1., f64::NAN, f64::INFINITY, 1e-50, 1e40] {
        assert!(!d.set_fixed_step_size(bad), "{bad}");
    }
    assert_eq!(d.checkpoint().unwrap(), before);
    for bad in [-1e-3, f64::NAN, f64::INFINITY] {
        assert_eq!(d.advance_steps(bad), None);
        assert_eq!(d.advance_simulation(bad), Err(Error::InvalidStep));
    }
    // The largest accepted count and one above.
    let limit = MAX_ADVANCE_STEPS as f64 * d.fixed_step_size();
    assert_eq!(d.advance_steps(limit), Some(MAX_ADVANCE_STEPS));
    assert_eq!(d.advance_steps(limit + d.fixed_step_size()), None);
    assert_eq!(d.advance_simulation(0.), Ok(0.));
    assert_eq!(d.checkpoint().unwrap(), before);
}

#[test]
fn the_step_count_divides_in_f32_as_the_cpp_does() {
    // ChDemSMC.cu:623-624: float duration over float step, then
    // std::round. 0.00075 / 3e-4 is exactly 2.5 in f32 (three steps) and
    // 2.4999999 in f64.
    let mut d = system();
    assert!(d.set_fixed_step_size(3e-4));
    assert_eq!(0.00075_f32 / 3e-4_f32, 2.5);
    assert!(0.00075 / f64::from(3e-4_f32) < 2.5);
    assert_eq!(d.advance_steps(0.00075), Some(3));
}
