//! Replays field-properties.csv: the getters of the stress materials, the
//! thermal materials, the heat loaders and ChMaterial3DThermalStress of
//! src/chrono/fea/multiphysics after their constructors and setters,
//! through `chrono_rs::field::stress`, `chrono_rs::field::heat` and
//! `chrono_rs::field::thermal_model::ElementLoad`.
//!
//! Tolerance, declared before the comparison: 1e-15 relative to the
//! largest magnitude of each compared row. The getters return stored
//! values or one quotient (G = E / (2 (1 + ν)), ν = E / (2 G) − 1, the
//! linear interpolation of a table), evaluated in the order of the class.
//! A NaN in the table marks a getter that the class does not have: the
//! Rust getter returns None there.
use chrono_rs::field::heat::{HeatLoad, ThermalMaterial, ThermoelasticMaterial};
use chrono_rs::field::stress::{Elastic, StressMaterial, Viscous};
use chrono_rs::field::thermal_model::ElementLoad;

const TOLERANCE: f64 = 1e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-properties.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn compare(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let scale = expected
        .iter()
        .filter(|v| v.is_finite())
        .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
    let mut worst = 0f64;
    for (a, b) in actual.iter().zip(expected) {
        if b.is_nan() {
            assert!(a.is_nan(), "{what}: {a} where the class has no getter");
            continue;
        }
        let error = (a - b).abs() / scale;
        assert!(error <= TOLERANCE, "{what}: {a} vs {b}");
        worst = worst.max(error);
    }
    worst
}

// The getters of a material and its parts in preorder, as the table.
fn getters(m: &StressMaterial, out: &mut Vec<f64>) {
    let nan = f64::NAN;
    let kind = match m {
        StressMaterial::StVenant(_) => 1.,
        StressMaterial::NeoHookean(_) => 2.,
        StressMaterial::ViscoLinear(_) => 4.,
        StressMaterial::ViscoNewton(_) => 5.,
        StressMaterial::Parallel(..) => 6.,
        _ => unreachable!(),
    };
    let e = m.elastic().map_or([nan; 5], |e| {
        let (alpha, beta) = e.rayleigh();
        [
            e.young_modulus(),
            e.poisson_ratio(),
            e.shear_modulus(),
            alpha,
            beta,
        ]
    });
    let v = m
        .viscous()
        .map_or([nan; 2], |v| [v.volumetric, v.deviatoric]);
    out.extend([kind, e[0], e[1], e[2], m.density(), e[3], e[4], v[0], v[1]]);
    if let (Some(a), Some(b)) = (m.material_a(), m.material_b()) {
        getters(a, out);
        getters(b, out);
    }
}

fn stress_case(id: usize) -> StressMaterial {
    let steel = || {
        // The compiled constructor drops the density argument.
        let mut e = Elastic::with_quirks(2.1e11, 0.3, 7800., true).unwrap();
        e.set_rayleigh(0.5, 1e-3).unwrap();
        e.set_density(7800.).unwrap();
        e
    };
    let parallel = || {
        let mut a = Elastic::new(1e6, 0.25, 1000.).unwrap();
        a.set_rayleigh(0., 0.02).unwrap();
        StressMaterial::parallel(
            StressMaterial::StVenant(a),
            StressMaterial::ViscoLinear(Viscous::new(2., 4.).unwrap()),
        )
        .unwrap()
    };
    match id {
        1 => StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap()),
        2 => StressMaterial::StVenant(Elastic::with_quirks(2.1e11, 0.3, 7800., true).unwrap()),
        3 => StressMaterial::StVenant(steel()),
        4 => {
            let mut e = steel();
            e.set_shear_modulus(7.5e10).unwrap();
            StressMaterial::StVenant(e)
        }
        5 => StressMaterial::NeoHookean(Elastic::new(1e7, 0.4, 1000.).unwrap()),
        6 => {
            let mut m =
                StressMaterial::NeoHookean(Elastic::with_quirks(5e6, 0.45, 1200., true).unwrap());
            let e = m.elastic_mut().unwrap();
            e.set_rayleigh(-2., 3e-4).unwrap();
            m.set_density(1100.).unwrap();
            m.elastic_mut().unwrap().set_young_modulus(6e6).unwrap();
            m
        }
        7 => StressMaterial::ViscoLinear(Viscous::new(0., 0.).unwrap()),
        8 => StressMaterial::ViscoLinear(Viscous::new(-7., 3.).unwrap()),
        9 => {
            let mut m = StressMaterial::ViscoNewton(Viscous::new(1.5, 0.5).unwrap());
            m.set_density(900.).unwrap();
            m
        }
        10 => parallel(),
        11 => {
            let mut m = parallel();
            m.set_density(1500.).unwrap();
            m
        }
        _ => panic!("stress case {id}"),
    }
}

fn thermal_case(id: usize) -> ThermalMaterial {
    match id {
        1 => ThermalMaterial::default(),
        2 => ThermalMaterial::linear(2.5, 900., 2700.).unwrap(),
        // ChMaterial3DThermalNonlinear starts with constant functions.
        3 => ThermalMaterial::linear(1., 1000., 1000.).unwrap(),
        4 => ThermalMaterial::nonlinear(
            &[(0., 1.5), (100., 2.5), (300., 2.)],
            &[(0., 400.), (200., 500.), (400., 700.)],
            7800.,
        )
        .unwrap(),
        5 => ThermalMaterial::linear(4.5, 450., 7800.).unwrap(),
        _ => panic!("thermal case {id}"),
    }
}

fn load_getters(row: &[f64]) -> Vec<f64> {
    let (kind, defaults, a, b) = (row[2], row[3] == 1., row[4], row[5]);
    let get = |v: Option<f64>| v.unwrap_or(f64::NAN);
    if kind == 4. {
        let load = ElementLoad::Volume {
            element: 0,
            source: if defaults { 0. } else { a },
            order: 1,
            compiled_quirks: false,
        };
        assert_eq!(load.surface_load(), None);
        let mut out = vec![f64::NAN; 5];
        out.push(get(load.volume_heat_flux()));
        return out;
    }
    let load = match (kind as u8, defaults) {
        (1, true) => HeatLoad::DEFAULT_FLUX,
        (2, true) => HeatLoad::DEFAULT_CONVECTION,
        (3, true) => HeatLoad::DEFAULT_RADIATION,
        (1, false) => HeatLoad::Flux(a),
        (2, false) => HeatLoad::Convection {
            coefficient: a,
            fluid: b,
        },
        (3, false) => HeatLoad::Radiation {
            emissivity: a,
            environment: b,
        },
        _ => panic!("loader {kind}"),
    }
    .checked()
    .unwrap();
    let face = ElementLoad::Face {
        element: 0,
        face: 0,
        load,
        order: 1,
        compiled_quirks: false,
    };
    assert_eq!(face.surface_load(), Some(load));
    assert_eq!(face.volume_heat_flux(), None);
    vec![
        get(load.surface_heat_flux()),
        get(load.surface_convection_coeff()),
        get(load.fluid_temperature()),
        get(load.surface_emissivity()),
        get(load.environment_temperature()),
        f64::NAN,
    ]
}

fn thermo_getters(row: &[f64]) -> Vec<f64> {
    let stress = match row[1] as usize {
        1 => StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap()),
        2 => StressMaterial::StVenant(Elastic::new(7e10, 0.33, 1000.).unwrap()),
        3 => StressMaterial::ViscoNewton(Viscous::new(0., 0.).unwrap()),
        id => panic!("thermal stress case {id}"),
    };
    let mut m = ThermoelasticMaterial::new(stress, ThermalMaterial::default());
    let (e, r, rho) = (row[2], row[3], row[4]);
    if !e.is_nan() {
        m.set_expansion(e).unwrap();
    }
    if !r.is_nan() {
        m.set_rest_temperature(r).unwrap();
    }
    if !rho.is_nan() {
        m.set_density(rho).unwrap();
    }
    vec![
        m.expansion(),
        m.rest_temperature(),
        m.density(),
        m.stress.density(),
        m.thermal.density(),
        f64::from(u8::from(m.stress.needs_velocity_gradient())),
    ]
}

#[test]
fn properties_replay() {
    let rows = rows();
    let (mut counts, mut worst) = ([0usize; 4], 0f64);
    for row in &rows {
        let kind = row[0] as usize;
        let id = row[1] as usize;
        let error = match kind {
            0 => {
                let mut out = Vec::new();
                getters(&stress_case(id), &mut out);
                compare(&out, &row[2..], &format!("stress {id}"))
            }
            1 => {
                let m = thermal_case(id);
                let t = row[2];
                compare(
                    &[m.conductivity(t), m.specific_heat(t), m.density()],
                    &row[3..],
                    &format!("thermal {id} at {t}"),
                )
            }
            2 => compare(&load_getters(row), &row[6..], &format!("loader {id}")),
            3 => compare(
                &thermo_getters(row),
                &row[5..],
                &format!("thermal stress {id}"),
            ),
            _ => panic!("row kind {kind}"),
        };
        counts[kind] += 1;
        worst = worst.max(error);
    }
    assert_eq!(counts, [11, 12, 8, 3], "rows per kind");
    println!("{} rows, largest relative error {worst:e}", rows.len());
}

#[test]
fn rejected_setters_keep_the_state() {
    let mut m = stress_case(3);
    let before = m.clone();
    let e = m.elastic_mut().unwrap();
    assert!(e.set_rayleigh(f64::NAN, 0.).is_err());
    assert!(e.set_young_modulus(-1.).is_err());
    assert!(e.set_shear_modulus(1e3).is_err(), "ν far above 0.5");
    assert!(m.set_density(0.).is_err());
    assert_eq!(m, before);
    assert!(m.material_a().is_none() && m.material_b().is_none() && m.viscous().is_none());
    // ChFieldDataNONE: materials without history keep no point data; the
    // parallel material keeps those of its parts.
    for id in 1..=11 {
        assert_eq!(stress_case(id).point_width(), 0, "case {id}");
    }
    let mut v = stress_case(8);
    assert!(v.elastic_mut().is_none() && v.elastic().is_none());
    assert!(HeatLoad::Radiation {
        emissivity: 1.5,
        environment: 0.
    }
    .checked()
    .is_err());
    assert!(HeatLoad::Convection {
        coefficient: -1.,
        fluid: 0.
    }
    .checked()
    .is_err());
    assert!(HeatLoad::Flux(f64::INFINITY).checked().is_err());
    let mut t = ThermoelasticMaterial::new(stress_case(1), ThermalMaterial::default());
    t.set_expansion(1e-5).unwrap();
    assert!(t.set_expansion(f64::NAN).is_err());
    assert!(t.set_rest_temperature(f64::INFINITY).is_err());
    assert!(t.set_density(-5.).is_err());
    assert_eq!(
        (t.expansion(), t.rest_temperature(), t.density()),
        (1e-5, 0., 1000.)
    );
    assert_eq!(t.stress.density(), 1000.);
}
