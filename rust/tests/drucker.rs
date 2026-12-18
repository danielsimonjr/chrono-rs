//! Tension-positive Drucker–Prager stress paths with engineering shear.
use chrono_rs::plasticity::DruckerPrager;

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-10 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

fn tensor(actual: [f64; 6], expected: [f64; 6]) {
    for (x, y) in actual.into_iter().zip(expected) {
        near(x, y);
    }
}

// G = λ = 1000 Pa. A common normal strain e gives mean stress 5000 e.
fn model(dilatancy: f64) -> DruckerPrager {
    DruckerPrager::new(2500., 0.25, 12., 0.2, dilatancy).unwrap()
}

#[test]
fn mohr_coulomb_inner_and_outer_conversions_match_chrono() {
    // ChContinuumDruckerPrager::SetFromMohrCoulomb uses 3−sin φ for
    // inner and 3+sin φ for outer. At 30 degrees these reduce to 2.5 and 3.5.
    let sqrt3 = 3_f64.sqrt();
    for (inner, denominator) in [(true, 2.5), (false, 3.5)] {
        let dp = DruckerPrager::from_mohr_coulomb(
            2500.,
            0.25,
            10.,
            std::f64::consts::FRAC_PI_6,
            inner,
            0.,
        )
        .unwrap();
        let intercept = 30. / denominator;
        let alpha = 1. / (sqrt3 * denominator);
        near(dp.yield_function(dp.state()), -intercept);
        near(dp.state().yield_stress, sqrt3 * intercept);
        let compressed = dp.trial([-0.001, -0.001, -0.001, 0.002, 0., 0.]).unwrap();
        near(dp.mean_stress(&compressed), -5.);
        near(dp.yield_function(&compressed), 2. - 15. * alpha - intercept);
        near(compressed.yield_stress, sqrt3 * (intercept + 15. * alpha));
    }
}

#[test]
fn pressure_controls_shear_strength_without_dilation() {
    let dp = model(0.);
    for (e, mean, limit, stress) in [
        (-0.002, -10., 18., 9.),
        (0., 0., 12., 9.),
        (0.002, 10., 6., 6.),
    ] {
        let state = dp.trial([e, e, e, 0.009, 0., 0.]).unwrap();
        near(dp.mean_stress(&state), mean);
        near(dp.radius(&state), stress);
        near(dp.yield_function(&state), stress - limit);
        near(state.equivalent_stress, 3_f64.sqrt() * stress);
        near(state.yield_stress, 3_f64.sqrt() * limit);
        tensor(state.stress, [mean, mean, mean, stress, 0., 0.]);
        tensor(state.plastic, [0., 0., 0., (9. - stress) / 1000., 0., 0.]);
    }
}

#[test]
fn nonassociated_flow_unloads_elastically_and_accumulates_work_on_reversal() {
    let mut dp = model(0.1);
    let virgin = *dp.state();
    let load = [0., 0., 0., 0.025, 0., 0.];
    let trial = dp.trial(load).unwrap();
    assert_eq!(*dp.state(), virgin);
    let state = dp.update(load).unwrap();
    assert_eq!(trial, state);
    // Plastic multiplier = (25−12)/(G + 9 K alpha dilatancy) = 0.01.
    tensor(state.plastic, [0.001, 0.001, 0.001, 0.01, 0., 0.]);
    tensor(state.stress, [-5., -5., -5., 15., 0., 0.]);
    near(dp.yield_function(&state), 0.);
    near(state.elastic_energy, 0.12);
    // End stress contracted with the plastic increment, including dilation.
    near(state.dissipated, 15. * 0.01 - 3. * 5. * 0.001);

    let unloaded = dp.update(state.plastic).unwrap();
    tensor(unloaded.stress, [0.; 6]);
    tensor(unloaded.plastic, state.plastic);
    near(unloaded.dissipated, state.dissipated);
    let mut reverse = state.plastic;
    reverse[3] -= 0.025;
    let reversed = dp.update(reverse).unwrap();
    tensor(reversed.stress, [-5., -5., -5., -15., 0., 0.]);
    tensor(reversed.plastic, [0.002, 0.002, 0.002, 0., 0., 0.]);
    near(reversed.dissipated, 2. * state.dissipated);
    dp.reset();
    assert_eq!(*dp.state(), virgin);
}

#[test]
fn apex_caps_hydrostatic_tension_and_removes_deviatoric_stress() {
    // The vertex has mean stress 12/(3 × 0.2) = 20 Pa.
    for dilation in [0., 0.1, 0.2] {
        let dp = model(dilation);
        for shear in [0., 0.001] {
            let state = dp.trial([0.008, 0.008, 0.008, 0., shear, 0.]).unwrap();
            tensor(state.stress, [20., 20., 20., 0., 0., 0.]);
            tensor(state.elastic, [0.004, 0.004, 0.004, 0., 0., 0.]);
            tensor(state.plastic, [0.004, 0.004, 0.004, 0., shear, 0.]);
            near(state.yield_stress, 0.);
            near(state.equivalent_stress, 0.);
            near(state.dissipated, 0.24);
            near(dp.yield_function(&state), 0.);
        }
    }
}

#[test]
fn pressure_independent_and_cohesionless_limits() {
    let cylinder = DruckerPrager::new(2500., 0.25, 12., 0., 0.).unwrap();
    let state = cylinder.trial([0.01, 0.01, 0.01, 0., 0., -0.025]).unwrap();
    tensor(state.stress, [50., 50., 50., 0., 0., -12.]);
    let cone = DruckerPrager::new(2500., 0.25, 0., 0.2, 0.1).unwrap();
    let tension = cone.trial([0.01, 0.01, 0.01, 0., 0., 0.]).unwrap();
    tensor(tension.stress, [0.; 6]);
    near(tension.dissipated, 0.);
}

#[test]
fn invalid_inputs_do_not_alter_committed_history() {
    for (intercept, alpha, dilation) in [
        (0., 0., 0.),
        (-1., 0.2, 0.),
        (12., -0.1, 0.),
        (12., 0.2, -0.01),
        (12., 0.2, 0.21),
        (f64::NAN, 0.2, 0.),
        (12., f64::INFINITY, 0.),
        (12., 0.2, f64::NAN),
    ] {
        assert!(DruckerPrager::new(2500., 0.25, intercept, alpha, dilation).is_err());
    }
    for (c, phi) in [(-1., 0.5), (1., -0.1), (1., f64::NAN), (f64::INFINITY, 0.5)] {
        assert!(DruckerPrager::from_mohr_coulomb(2500., 0.25, c, phi, true, 0.).is_err());
    }
    let mut dp = model(0.1);
    let committed = dp.update([0., 0., 0., 0.025, 0., 0.]).unwrap();
    for value in [f64::NAN, f64::INFINITY, f64::MAX] {
        let invalid = [value, 0., 0., 0., 0., 0.];
        assert!(dp.trial(invalid).is_err());
        assert!(dp.update(invalid).is_err());
        assert_eq!(*dp.state(), committed);
    }
}
