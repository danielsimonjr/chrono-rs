//! Independent checks of the strain-space von Mises return mapping.
use chrono_rs::plasticity::VonMises;

fn material() -> VonMises {
    // G = λ = 1000 Pa. Equivalent stress at yield is 2 G × 0.015 = 30 Pa.
    VonMises::new(2500., 0.25, 0.015).unwrap()
}

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-11 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

fn same_tensor(actual: [f64; 6], expected: [f64; 6]) {
    for (x, y) in actual.into_iter().zip(expected) {
        near(x, y);
    }
}

const EXTENSION: [f64; 6] = [0.02, -0.01, -0.01, 0., 0., 0.];

#[test]
fn unloading_leaves_permanent_set_and_reversal_dissipates_more_work() {
    let mut model = material();
    let virgin = *model.state();
    let predicted = model.trial(EXTENSION).unwrap();
    assert_eq!(*model.state(), virgin);
    let loaded = model.update(EXTENSION).unwrap();
    assert_eq!(loaded, predicted);
    assert_eq!(*model.state(), loaded);
    near(loaded.yield_stress, 30.);
    near(loaded.equivalent_stress, 30.);
    same_tensor(loaded.stress, [20., -10., -10., 0., 0., 0.]);
    same_tensor(loaded.elastic, EXTENSION.map(|x| x * 0.5));
    same_tensor(loaded.plastic, loaded.elastic);
    near(loaded.elastic_energy, 0.15);
    near(loaded.dissipated, 0.3);

    let unloaded = model.update(loaded.plastic).unwrap();
    same_tensor(unloaded.stress, [0.; 6]);
    same_tensor(unloaded.plastic, loaded.plastic);
    near(unloaded.elastic_energy, 0.);
    near(unloaded.dissipated, loaded.dissipated);

    let reverse = model.update(EXTENSION.map(|x| -x)).unwrap();
    same_tensor(reverse.stress, loaded.stress.map(|x| -x));
    same_tensor(reverse.plastic, loaded.plastic.map(|x| -x));
    near(reverse.dissipated, 0.9);
    near(reverse.elastic_energy, 0.15);
    model.reset();
    assert_eq!(*model.state(), virgin);
}

#[test]
fn superposed_shear_returns_along_trial_deviator_and_preserves_volume() {
    let mut model = material();
    let previous = model.update(EXTENSION).unwrap();
    let shear = 0.04 / 3_f64.sqrt();
    let total = [0.024, -0.006, -0.006, shear, 0., 0.];
    let state = model.update(total).unwrap();
    // Trial normal and shear parts have equivalent strain 0.015 and
    // 0.020 respectively. Their norm is 0.025, giving a return factor 0.6.
    same_tensor(state.strain, total);
    same_tensor(state.elastic, [0.010, 0.001, 0.001, 0.6 * shear, 0., 0.]);
    same_tensor(state.plastic, [0.014, -0.007, -0.007, 0.4 * shear, 0., 0.]);
    same_tensor(state.stress, [32., 14., 14., 600. * shear, 0., 0.]);
    near(state.equivalent_stress, 30.);
    near(state.dissipated - previous.dissipated, 0.2);
    // The added volumetric strain contributes 1/2 × 20 Pa × 0.012.
    near(state.elastic_energy, 0.27);
}

// Rotate through 45 degrees about Z, accounting for the factor of two
// in engineering shear strains but not in shear stresses.
fn rotated([xx, yy, zz, xy, yz, xz]: [f64; 6], shear_factor: f64) -> [f64; 6] {
    let mean = 0.5 * (xx + yy);
    [
        mean - xy / shear_factor,
        mean + xy / shear_factor,
        zz,
        0.5 * shear_factor * (xx - yy),
        (xz + yz) / 2_f64.sqrt(),
        (xz - yz) / 2_f64.sqrt(),
    ]
}

#[test]
fn rotation_of_the_whole_loading_path_rotates_stresses_and_plastic_strains() {
    let mut original = material();
    let mut turned = material();
    for load in [
        EXTENSION,
        [0.01, 0.02, 0.01, 0.015, -0.03, 0.005],
        [-0.02, 0., 0.03, -0.02, 0., 0.01],
    ] {
        let a = original.update(load).unwrap();
        let b = turned.update(rotated(load, 2.)).unwrap();
        same_tensor(b.stress, rotated(a.stress, 1.));
        same_tensor(b.elastic, rotated(a.elastic, 2.));
        same_tensor(b.plastic, rotated(a.plastic, 2.));
        near(b.equivalent_stress, a.equivalent_stress);
        near(b.elastic_energy, a.elastic_energy);
        near(b.dissipated, a.dissipated);
    }
}

#[test]
fn tangent_matches_total_strain_perturbations_at_fixed_history() {
    let mut model = material();
    let history = model.update(EXTENSION).unwrap();
    let h = 1e-7;
    for load in [history.plastic, [0.03, 0.01, -0.01, 0.022, 0.008, -0.005]] {
        let tangent = model.trial(load).unwrap().tangent;
        for j in 0..6 {
            let (mut plus, mut minus) = (load, load);
            plus[j] += h;
            minus[j] -= h;
            let p = model.trial(plus).unwrap().stress;
            let m = model.trial(minus).unwrap().stress;
            for (i, row) in tangent.iter().enumerate() {
                let derivative = (p[i] - m[i]) / (2. * h);
                assert!(
                    (row[j] - derivative).abs() < 1e-5,
                    "tangent ({i},{j}): {} vs {derivative}",
                    row[j]
                );
            }
        }
    }
    assert_eq!(*model.state(), history);
}

#[test]
fn invalid_materials_and_strains_cannot_corrupt_committed_history() {
    for (young, nu, limit) in [
        (0., 0.25, 0.01),
        (1., -1., 0.01),
        (1., 0.5, 0.01),
        (1., 0.25, -0.01),
        (f64::INFINITY, 0.25, 0.01),
        (1., f64::NAN, 0.01),
        (1., 0.25, f64::INFINITY),
    ] {
        assert!(VonMises::new(young, nu, limit).is_err());
    }
    let mut model = material();
    let history = model.update(EXTENSION).unwrap();
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, f64::MAX] {
        let mut strain = EXTENSION;
        strain[1] = invalid;
        assert!(model.trial(strain).is_err());
        assert!(model.update(strain).is_err());
        assert_eq!(*model.state(), history);
    }
}
