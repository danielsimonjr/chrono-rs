//! Full TetGen beam of demo_FEA_thermal.cpp. Regenerate the assembled
//! ChElementTetraCorot_4_P reference with src/tests/rust/field-thermal.sh.
use chrono_rs::{
    field::{CapacityMode, Field},
    math::Vec3,
    mesh_io::MeshData,
};

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} vs {expected} (tolerance {tolerance})"
    );
}

#[test]
fn thermal_beam_matches_chrono_lumped_elements() {
    const N: usize = 208;
    const DT: f64 = 0.01;
    let mut mesh = MeshData::tetgen(
        include_str!("../../data/fea/beam.node"),
        include_str!("../../data/fea/beam.ele"),
    )
    .unwrap();
    assert_eq!((mesh.points.len(), mesh.tetrahedra.len()), (N, 450));
    let mut fixed = [None; N];
    for (i, p) in mesh.points.iter_mut().enumerate() {
        p.x *= 3.;
        p.z *= 3.;
        if i >= N - 2 {
            fixed[i] = Some(0.5);
        } else if p.y < 0.01 {
            fixed[i] = Some(10.);
        }
    }
    let mut sources = [0.; N];
    sources[180] = 20.;
    let mut previous = fixed.map(|t| t.unwrap_or(0.)).to_vec();
    let model = Field::with_capacity_mode(&mesh, 200., 2000., CapacityMode::Lumped).unwrap();
    near(model.thermal_energy(&[1.; N]).unwrap(), 86.4, 1e-12);
    let mut heat = model.thermal_energy(&previous).unwrap();
    near(heat, 17.376, 1e-12);
    let rows = include_str!("field-thermal.csv");
    assert_eq!(rows.lines().count(), 501);
    for (i, line) in rows.lines().enumerate() {
        let row: Vec<_> = line.split(',').map(|x| x.parse::<f64>().unwrap()).collect();
        let step = i + 1;
        let snapshot = step == 1 || step == 501 || step.is_multiple_of(50);
        assert_eq!(row.len(), if snapshot { 9 + 2 * N } else { 9 });
        assert_eq!(row[0], step as f64);
        near(row[1], step as f64 * DT, 1e-13);
        let solved = model
            .solve(&fixed, &sources, Some((&previous, DT)), 1e-12, 1000)
            .unwrap();
        let next_heat = model.thermal_energy(&solved.values).unwrap();
        let mut base = 0.;
        for (j, &prescribed) in fixed.iter().enumerate() {
            if let Some(t) = prescribed {
                assert_eq!(solved.values[j], t);
                if t == 10. {
                    base += solved.reactions[j];
                }
            } else {
                near(solved.reactions[j], 0., 1e-9);
            }
            if snapshot {
                near(solved.values[j], row[9 + j], 1e-10);
                near(solved.reactions[j], row[9 + N + j], 1e-9);
            }
        }
        let tip: f64 = solved.reactions[N - 2..].iter().sum();
        near(next_heat - heat, DT * (base + tip + sources[180]), 1e-10);
        near(next_heat, row[2], 1e-9);
        near(solved.energy, row[3], 1e-8);
        near(base, row[4], 1e-9);
        near(tip, row[5], 1e-9);
        near(solved.values[180], row[6], 1e-10);
        near(
            solved.values.iter().copied().reduce(f64::min).unwrap(),
            row[7],
            1e-10,
        );
        near(
            solved.values.iter().copied().reduce(f64::max).unwrap(),
            row[8],
            1e-10,
        );
        heat = next_heat;
        previous = solved.values;
    }
}

#[test]
fn consistent_default_and_lumped_boundary_temperature_step() {
    // Unit conductance to each outer corner, total heat capacity 4 J/K.
    // Free temperature satisfies 2T = 1 lumped or 1.8T = 1 - 0.2 consistent.
    let mesh = MeshData {
        points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        tetrahedra: vec![[0, 1, 2, 3]],
        ..Default::default()
    };
    let consistent = Field::with_capacity_mode(&mesh, 6., 24., CapacityMode::Consistent).unwrap();
    let lumped = Field::with_capacity_mode(&mesh, 6., 24., CapacityMode::Lumped).unwrap();
    for (model, t) in [
        (Field::new(&mesh, 6., 24.).unwrap(), 4. / 9.),
        (consistent, 4. / 9.),
        (lumped, 0.5),
    ] {
        let result = model
            .solve(
                &[Some(1.), None, None, None],
                &[0.; 4],
                Some((&[0.; 4], 1.)),
                1e-12,
                10,
            )
            .unwrap();
        for &value in &result.values[1..] {
            near(value, t, 1e-14);
        }
        near(
            model.thermal_energy(&result.values).unwrap(),
            1. + 3. * t,
            1e-14,
        );
        near(result.reactions[0], 1. + 3. * t, 1e-14);
        assert!(model.thermal_energy(&[1.; 3]).is_err());
        assert!(model.thermal_energy(&[f64::NAN; 4]).is_err());
        assert!(model.thermal_energy(&[f64::MAX; 4]).is_err());
    }
    assert!(Field::new(&mesh, 6., 0.)
        .unwrap()
        .thermal_energy(&[0.; 4])
        .is_err());
    assert!(Field::with_capacity_mode(&mesh, 6., 0., CapacityMode::Lumped).is_err());
    let quadratic = MeshData::abaqus_quadratic(include_str!("../web/quadratic.inp")).unwrap();
    assert!(Field::with_capacity_mode(&quadratic, 6., 24., CapacityMode::Lumped).is_err());
}
