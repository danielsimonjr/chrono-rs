//! Replays field-heat.csv: thermal materials, the older scalar continua and
//! the heat loaders of src/chrono/fea/multiphysics through
//! `chrono_rs::field::heat`.
//!
//! Tolerance, declared before the comparison: 1e-13 relative to the
//! largest entry of each compared group. All values are closed-form sums of
//! at most a few dozen products; radiation raises a temperature difference
//! to the fourth power, which can change the last bits of std::pow.
//! Face 3 replays with `compiled_quirks` (the compiled Jacobian uses the
//! edges of face 2), radiation with `compiled_quirks` (−εσ(T − T_env)⁴).
use chrono_rs::{
    field::heat::{
        tetra_face_jacobian, tetra_face_load, tetra_face_normal, tetra_volume_source, Continuum,
        HeatLoad, ThermalMaterial,
    },
    math::Vec3,
};

const TOLERANCE: f64 = 1e-13;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-heat.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn compare(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let scale = expected
        .iter()
        .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
    let mut worst = 0f64;
    for (a, b) in actual.iter().zip(expected) {
        let error = (a - b).abs() / scale;
        assert!(error <= TOLERANCE, "{what}: {a} vs {b}");
        worst = worst.max(error);
    }
    worst
}

fn nodes(v: &[f64]) -> [Vec3; 4] {
    std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]))
}

#[test]
fn heat_replay() {
    let materials = [
        ThermalMaterial::linear(2.5, 900., 2700.).unwrap(),
        ThermalMaterial::nonlinear(
            &[(0., 1.5), (100., 2.5), (300., 2.)],
            &[(0., 800.), (200., 1000.), (400., 950.)],
            7800.,
        )
        .unwrap(),
        ThermalMaterial::default(),
    ];
    let (mut compared, mut worst) = (0, 0f64);
    // A tabulated material gives its values at 0 degrees, not at another temperature.
    let table = Continuum::Thermal(materials[1].clone());
    assert_eq!([table.constant(), table.specific_heat()], [1.5, 800.]);
    let rows = rows();
    let count = |k: f64| rows.iter().filter(|r| r[0] == k).count();
    assert_eq!(
        [count(0.), count(1.), count(2.), count(3.)],
        [63, 3, 144, 6]
    );
    for row in &rows {
        let (actual, expected): (Vec<f64>, &[f64]) = match row[0] {
            0. => {
                let m = &materials[row[1] as usize - 1];
                let (t, g) = (row[2], Vec3::new(row[3], row[4], row[5]));
                let q = m.heat_flux(g, t).unwrap();
                let mut v = vec![q.x, q.y, q.z];
                v.extend(m.tangent(t).iter().flatten());
                v.push(m.dt_multiplier(t));
                (v, &row[6..])
            }
            1. => {
                let c = match row[1] {
                    1. => {
                        let mut c = Continuum::poisson();
                        c.set_density(1500.).unwrap();
                        c
                    }
                    2. => Continuum::Thermal(ThermalMaterial::linear(3.5, 450., 7850.).unwrap()),
                    _ => Continuum::electrostatics_relative(4.5).unwrap(),
                };
                let scalar = match &c {
                    Continuum::Thermal(t) => t.conductivity(0.),
                    Continuum::Electrostatics { permittivity, .. } => *permittivity,
                    Continuum::Poisson { .. } => 0.,
                };
                // The absolute permittivity gives the continuum of the compiled relative one.
                if row[1] == 3. {
                    let absolute = Continuum::electrostatics(scalar).unwrap();
                    assert_eq!(absolute.matrix(), c.matrix());
                    assert!(Continuum::electrostatics(0.).is_err());
                }
                assert!(row[1] == 1. && c.constant().is_nan() || c.constant() == scalar);
                let heat = c.specific_heat();
                assert!(row[1] != 2. && heat.is_nan() || heat == 450.);
                let mut v = vec![c.density()];
                v.extend(c.matrix().iter().flatten());
                v.extend([c.dt_multiplier(), scalar]);
                (v, &row[2..])
            }
            2. => {
                let (face, order, a, b) = (row[2] as usize, row[3] as usize, row[4], row[5]);
                let load = match row[1] {
                    1. => HeatLoad::Flux(a),
                    2. => HeatLoad::Convection {
                        coefficient: a,
                        fluid: b,
                    },
                    _ => HeatLoad::Radiation {
                        emissivity: a,
                        environment: b,
                    },
                };
                let x = nodes(&row[6..18]);
                let t = [row[18], row[19], row[20], row[21]];
                let compiled = face == 3 || row[1] == 3.;
                let q = tetra_face_load(&x, &t, face, load, order, compiled).unwrap();
                if face == 3 {
                    // The documented Jacobian differs on both test tetrahedra.
                    let (j, k) = (
                        tetra_face_jacobian(&x, 3, true).unwrap(),
                        tetra_face_jacobian(&x, 3, false).unwrap(),
                    );
                    assert!((j - k).abs() > 1e-3 * k);
                }
                let n = tetra_face_normal(&x, face).unwrap();
                worst = worst.max(compare(&[n.x, n.y, n.z], &row[25..28], "normal"));
                (q.to_vec(), &row[22..25])
            }
            _ => {
                let q = tetra_volume_source(&nodes(&row[3..15]), row[2], row[1] as usize).unwrap();
                (q.to_vec(), &row[15..19])
            }
        };
        worst = worst.max(compare(
            &actual,
            expected,
            &format!("row kind {} {}", row[0], row[1]),
        ));
        compared += actual.len();
    }
    println!("field-heat: {compared} values, largest scaled error {worst:e}");
}
