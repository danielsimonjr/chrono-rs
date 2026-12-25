//! Replays field-thermo-plastic.csv: the point data of
//! ChFEModelThermoDeformation with a plastic stress part, made by
//! ChMaterial3DThermalStress::CreateMaterialPointData and committed by
//! PointUpdateEndStep and ComputeUpdateEndStep, and the private ComputeB of
//! the model.
//!
//! Iteration counts and converged flags must match exactly. Tolerances,
//! relative to the largest entry of the quantity, with the measured error:
//! temperature changes 1e-15 (0), positions 1e-14 (1.1e-15), displacements
//! 3e-13 (3.1e-14), velocities 5e-13 (5.6e-14), committed plastic strains
//! 4e-13 (4.3e-14); ComputeB 1e-15 absolute (0).
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        deformation::thermo_strain_matrix,
        heat::{ThermalMaterial, ThermoelasticMaterial},
        stress::{Elastic, StressMaterial, VonMisesPlastic},
        thermal_model::ThermoDeformationModel,
    },
    math::Vec3,
};

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("field-thermo-plastic.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == kind)
        .collect()
}

fn reference() -> Vec<Vec3> {
    let mut nodes = Vec::new();
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let (i, j, k) = (f64::from(i), f64::from(j), f64::from(k));
                nodes.push(Vec3::new(
                    0.5 * i + 0.02 * j * k,
                    0.3 * j + 0.01 * i * k,
                    0.25 * k - 0.015 * i * j,
                ));
            }
        }
    }
    nodes.push(Vec3::new(1.25, 0.15, 0.12));
    nodes
}

fn material() -> ThermoelasticMaterial {
    let plastic = StressMaterial::Plastic(
        VonMisesPlastic::new(Elastic::new(2e7, 0.3, 900.).unwrap(), 5e-3).unwrap(),
    );
    let mut m =
        ThermoelasticMaterial::new(plastic, ThermalMaterial::linear(40., 500., 1000.).unwrap());
    m.set_density(900.).unwrap();
    m.set_expansion(2e-4).unwrap();
    m.set_rest_temperature(300.).unwrap();
    m
}

fn model() -> ThermoDeformationModel {
    let mut m = ThermoDeformationModel::new(&material()).unwrap();
    m.set_compiled_quirks(true);
    for p in reference() {
        m.add_node(p, 300.).unwrap();
    }
    for i in [0, 4] {
        m.add_hexahedron([0, 4, 6, 2, 1, 5, 7, 3].map(|n| n + i))
            .unwrap();
    }
    let t = m.add_tetrahedron([10, 8, 9, 12]).unwrap();
    m.set_quadrature_order(t, Some(2)).unwrap();
    for n in 0..4 {
        m.set_temperature(n, 350.).unwrap();
        m.set_temperature_fixed(n, true).unwrap();
        m.set_fixed(n, true).unwrap();
    }
    m.set_heat_load(12, 40.).unwrap();
    m
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

#[test]
fn coupled_steps_commit_the_point_data() {
    let rows = rows(1.);
    assert_eq!(rows.len(), 12);
    let settings = ImplicitSettings {
        max_iterations: 10,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    let x0 = flat(&reference());
    let zero = vec![0.; 120];
    let t0 = vec![300.; 13];
    let mut m = model();
    let mut worst = [0f64; 5];
    for row in &rows {
        let load = if row[1] <= 6. {
            Vec3::new(0., -800., 100.)
        } else {
            Vec3::ZERO
        };
        m.set_load(10, load).unwrap();
        let r = m.step_euler_implicit(0.01, settings).unwrap();
        assert_eq!((r.iterations as f64, r.converged), (row[3], row[4] == 1.));
        assert!((m.time() - row[2]).abs() < 1e-15);
        let points: Vec<f64> = (0..3)
            .flat_map(|e| m.mechanics().point_data(e).unwrap().to_vec())
            .collect();
        assert_eq!(points.len(), 6 * (8 + 8 + 4));
        let x = flat(m.mechanics().positions());
        let v = flat(m.mechanics().velocities());
        type Check<'a> = (&'a str, &'a [f64], usize, &'a [f64], f64);
        let checks: [Check; 5] = [
            ("T", m.heat().temperatures(), 5, &t0, 1e-15),
            ("x", &x, 18, &zero, 1e-14),
            ("dx", &x, 18, &x0, 3e-13),
            ("v", &v, 57, &zero, 5e-13),
            ("plastic", &points, 96, &zero, 4e-13),
        ];
        for (k, (what, got, at, base, tolerance)) in checks.into_iter().enumerate() {
            let scale = rows
                .iter()
                .flat_map(|r| {
                    let want = &r[at..at + got.len()];
                    want.iter().zip(base).map(|(w, b)| (w - b).abs())
                })
                .fold(0., f64::max);
            for (i, (g, w)) in got.iter().zip(&row[at..]).enumerate() {
                let e = (g - w).abs() / scale;
                assert!(e <= tolerance, "step {} {what} {i}: {g} vs {w}", row[1]);
                worst[k] = worst[k].max(e);
            }
        }
    }
    println!(
        "field-thermo-plastic: 12 states, largest relative errors T, x, dx, v, plastic {worst:?}"
    );
}

#[test]
fn thermal_stress_material_forwards_its_point_data() {
    let row = &rows(2.)[0];
    let m = material();
    assert_eq!(f64::from(u8::from(m.point_width() > 0)), row[1]);
    let neo = ThermoelasticMaterial::new(
        StressMaterial::NeoHookean(Elastic::new(1e7, 0.3, 1000.).unwrap()),
        ThermalMaterial::default(),
    );
    assert_eq!(f64::from(u8::from(neo.point_width() == 0)), row[2]);
    let mut committed = vec![0.; m.point_width()];
    assert_eq!(committed, row[3..9]);
    let trial: Vec<f64> = (1..7).map(|i| f64::from(i) * 1e-3).collect();
    // Another number of points is refused with the committed data unchanged.
    assert!(m.end_step(&mut committed, &trial[1..]).is_err());
    assert!(m.end_step(&mut committed[1..], &trial[1..]).is_err());
    assert!(neo.end_step(&mut committed, &trial).is_err());
    assert_eq!(committed, row[3..9]);
    m.end_step(&mut committed, &trial).unwrap();
    assert_eq!(committed, row[9..15]);
    neo.end_step(&mut [], &[]).unwrap();
}

#[test]
fn thermo_strain_matrix_matches_compute_b() {
    let rows = rows(3.);
    assert_eq!(rows.len(), 2);
    let mut worst = 0f64;
    for row in &rows {
        let n = row[1] as usize;
        let (dndx, rest) = row[2..].split_at(3 * n);
        let (f, b) = rest.split_at(9);
        let dndx = dndx.as_chunks::<3>().0;
        let f: [[f64; 3]; 3] = f.as_chunks::<3>().0.try_into().unwrap();
        let got = thermo_strain_matrix(dndx, &f).unwrap();
        assert_eq!(b.len(), 9 * got.len());
        for (i, w) in b.iter().enumerate() {
            let e = (got[i % (4 * n)][i / (4 * n)] - w).abs();
            assert!(e <= 1e-15, "{i}: {e:e}");
            worst = worst.max(e);
        }
        let mut bad = f;
        bad[1][2] = f64::NAN;
        assert!(thermo_strain_matrix(dndx, &bad).is_none());
        // Also without a node, where no output shows it.
        assert!(thermo_strain_matrix(&[], &bad).is_none());
        assert!(thermo_strain_matrix(&[[f64::INFINITY, 0., 0.]], &f).is_none());
        assert!(thermo_strain_matrix(&[[f64::MAX, 1., 1.]], &[[9.; 3]; 3]).is_none());
    }
    println!("ComputeB: largest absolute error {worst:e}");
}
