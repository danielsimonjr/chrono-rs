//! Replay src/tests/rust/field-pressure.sh. The two archived face-3 rows come
//! from Chrono at 1877b8c3cd, before #557. Geometry and local forces allow
//! 1e-12 relative to max(1,|Q|). The six-step solve allows 1e-11 m,
//! 1e-10 m/s and 1e-7 N (roundoff in displacement times 2 MPa).
use chrono_rs::{
    field::{
        deformation::FieldElement,
        face::FieldFace,
        fe_model::FieldModel,
        heat::{ThermalMaterial, ThermoelasticMaterial},
        model::{DeformationModel, FacePressure},
        stress::{Elastic, StressMaterial},
        thermal_model::ThermoDeformationModel,
    },
    math::Vec3,
};

#[path = "common/csv.rs"]
mod csv;

const REFERENCE: &str = include_str!("field-pressure.csv");

fn coordinates(n: usize) -> Vec<Vec3> {
    let (x, y, z, o) = (Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO);
    match n {
        4 => vec![x, y, z, o],
        8 => vec![o, x, x + y, y, z, x + z, Vec3::new(1.2, 1., 1.3), y + z],
        _ => panic!("invalid fixture"),
    }
}

fn face(n: usize, side: usize) -> FieldFace {
    let x = coordinates(n);
    let e = if n == 4 {
        FieldElement::Tetrahedron4(x.try_into().unwrap())
    } else {
        FieldElement::Hexahedron8(x.try_into().unwrap())
    };
    FieldFace::new(e, side).unwrap()
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn check(actual: &[f64], expected: &[f64], tol: f64) {
    assert_eq!(actual.len(), expected.len());
    for (i, (&a, &b)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (a - b).abs() <= tol * b.abs().max(1.),
            "column {i}: {a} vs {b}"
        );
    }
}

fn material() -> StressMaterial {
    StressMaterial::StVenant(Elastic::new(2e6, 0.25, 1000.).unwrap())
}

#[test]
fn every_face_matches_the_reference_and_archived_areas() {
    for (fixture, legacy, count) in [
        (REFERENCE, false, 20),
        (include_str!("field-pressure-legacy.csv"), true, 2),
    ] {
        let mut samples = 0;
        for r in csv::rows(fixture).into_iter().filter(|r| r[1] >= 0.) {
            let f = face(r[0] as usize, r[1] as usize);
            let (u, v) = (r[4], r[5]);
            let mut values = vec![f.jacobian(u, v, legacy).unwrap().1];
            values.extend(xyz(f.normal(u, v).unwrap()));
            values.extend(f.node_indices().into_iter().map(|i| i as f64));
            let q = f.pressure_load(r[3], r[2] as usize, legacy).unwrap();
            values.extend(q.into_iter().flat_map(xyz));
            check(&values, &r[6..], 1e-12);
            samples += 1;
        }
        assert_eq!(samples, count);
    }
}

#[test]
fn assembled_forces_and_trajectories_match_the_compiled_system() {
    for n in [4, 8] {
        let mut m = DeformationModel::new(material()).unwrap();
        for (i, p) in coordinates(n).into_iter().enumerate() {
            m.add_node(p).unwrap();
            m.set_fixed(i, if n == 4 { i != 2 } else { i <= 4 })
                .unwrap();
        }
        if n == 4 {
            m.add_tetrahedron([0, 1, 2, 3]).unwrap();
        } else {
            m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
        }
        let load = FacePressure {
            element: 0,
            face: if n == 4 { 0 } else { 5 },
            pressure: 1500.,
            order: 3,
            compiled_quirks: false,
        };
        m.add_pressure(load).unwrap();
        let q = face(n, load.face)
            .pressure_load(load.pressure, load.order, false)
            .unwrap();
        let forces: Vec<_> = q.into_iter().flat_map(xyz).collect();
        let states: Vec<_> = csv::rows(REFERENCE)
            .into_iter()
            .filter(|r| r[0] == n as f64 && r[1] == -1.)
            .collect();
        assert_eq!(states.len(), 7);
        for (step, r) in states.iter().enumerate() {
            assert_eq!(r[2] as usize, step);
            if step > 0 {
                m.step_euler_implicit_linearized(0.002).unwrap();
            }
            assert_eq!(m.time(), r[3]);
            let residual = m.residual().unwrap();
            let mut start = 4;
            for (vectors, tol) in [
                (m.positions(), 1e-11),
                (m.velocities(), 1e-10),
                (residual.as_slice(), 1e-7),
            ] {
                let values: Vec<_> = vectors.iter().copied().flat_map(xyz).collect();
                check(&values, &r[start..start + 3 * n], tol);
                start += 3 * n;
            }
            check(&forces, &r[start..], 1e-12);
        }
    }
}

fn unit() -> FacePressure {
    FacePressure {
        element: 0,
        face: 2,
        pressure: 2.,
        order: 1,
        compiled_quirks: false,
    }
}

#[test]
fn pressure_adds_to_mechanical_forces_only() {
    let thermal = ThermalMaterial::linear(10., 200., 1000.).unwrap();
    let mat = ThermoelasticMaterial::new(material(), thermal);
    let mut m = ThermoDeformationModel::new(&mat).unwrap();
    // Rotate the bottom face normal from -z to -x and permute global IDs.
    for p in [Vec3::ZERO, Vec3::Y, Vec3::Z, Vec3::X] {
        m.add_node(p, 300.).unwrap();
    }
    m.add_tetrahedron([1, 2, 3, 0]).unwrap();
    m.set_load(3, Vec3::Y).unwrap();
    let heat = m.heat().residual().unwrap();
    m.add_pressure(unit()).unwrap();
    m.add_pressure(FacePressure {
        pressure: 0.,
        ..unit()
    })
    .unwrap();
    let r = m.residual().unwrap();
    for &f in &r[..3] {
        check(&xyz(f), &[1. / 3., 0., 0.], 1e-14);
    }
    assert_eq!(r[3], Vec3::Y);
    assert_eq!(m.heat().residual().unwrap(), heat);
    m.set_fixed(0, true).unwrap();
    m.add_pressure(unit()).unwrap();
    let r = m.residual().unwrap();
    assert_eq!(r[0], Vec3::ZERO);
    check(&xyz(r[1]), &[2. / 3., 0., 0.], 1e-14);
}

#[test]
fn rejected_pressures_leave_the_model_unchanged() {
    let mut m = DeformationModel::new(material()).unwrap();
    for p in coordinates(4) {
        m.add_node(p).unwrap();
    }
    m.add_tetrahedron([0, 1, 2, 3]).unwrap();
    m.add_pressure(unit()).unwrap();
    let before = m.residual().unwrap();
    check(
        &xyz(before.iter().copied().fold(Vec3::ZERO, |a, b| a + b)),
        &[0., 0., 1.],
        1e-14,
    );
    for load in [
        FacePressure {
            element: 1,
            ..unit()
        },
        FacePressure { face: 4, ..unit() },
        FacePressure {
            pressure: f64::NAN,
            ..unit()
        },
        FacePressure { order: 0, ..unit() },
        FacePressure { order: 6, ..unit() },
    ] {
        assert!(m.add_pressure(load).is_err());
        assert_eq!(m.residual().unwrap(), before);
    }
    let flat = FieldFace::new(FieldElement::Tetrahedron4([Vec3::ZERO; 4]), 0).unwrap();
    assert!(flat.pressure_load(2., 1, false).is_err());

    // Removing the volume element does not detach an existing surface load.
    assert!(m.remove_element(0));
    assert!(m.add_pressure(unit()).is_err());
    assert_eq!(m.residual().unwrap(), before);
}
