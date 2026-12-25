//! Replays field-extractors.csv: the material-point extractors of
//! ChFEModelDeformation, ChFEModelThermal and ChFEModelThermoDeformation of
//! src/chrono/fea/multiphysics (ExtractDeformationGradientF,
//! ExtractRightCauchyGreenC, ExtractLeftCauchyGreenB,
//! ExtractGreenLagrangeStrain, ExtractEulerAlmansiStrain,
//! ExtractStress2ndPiolaKirchhoff, ExtractStressCauchy and ExtractHeatFlux)
//! on the auxiliary point data after the internal loads, through
//! `chrono_rs::field::deformation::PointTensor` and the `point_tensors` and
//! `heat_flux_points` of the models.
//!
//! Tolerance, declared before the comparison: 1e-13 relative to the
//! largest entry of each tensor or flux (at least 1). F comes from the
//! shape gradients and the inverse reference Jacobian, the stress
//! multiplies the strain by the moduli, and the small entries of a tensor
//! carry the rounding of its large ones.
//!
//! The class keeps its elements in a map, so rows are compared by element
//! and point.
use chrono_rs::field::deformation::{PointTensor, PointTensors};
use chrono_rs::field::heat::{ThermalMaterial, ThermoelasticMaterial};
use chrono_rs::field::model::DeformationModel;
use chrono_rs::field::stress::{Elastic, StressMaterial};
use chrono_rs::field::thermal_model::{ThermalModel, ThermoDeformationModel};
use chrono_rs::math::Vec3;

const TENSOR: f64 = 1e-13;
const FLUX: f64 = TENSOR;

const AT: [(f64, f64, f64); 12] = [
    (0., 0., 0.),
    (0., 1., 0.),
    (1., 0., 0.),
    (0., 0., 1.),
    (1., 1., 1.),
    (2., 1., 1.),
    (2., 2., 1.),
    (1., 2., 1.),
    (1., 1., 2.),
    (2., 1., 2.),
    (2., 2., 2.),
    (1., 2., 2.),
];

fn reference(k: usize) -> Vec3 {
    let (x, y, z) = AT[k];
    Vec3::new(x, y, z)
}

fn position(k: usize) -> Vec3 {
    let (x, y, z) = AT[k];
    let f = k as f64;
    Vec3::new(
        x + 0.05 * y + 0.01 * f,
        y + 0.03 * z * x,
        z - 0.04 * x + 0.002 * f * f,
    )
}

fn temperature(k: usize) -> f64 {
    let (x, y, _) = AT[k];
    300. + 10. * k as f64 + 5. * x * y
}

fn stress() -> StressMaterial {
    StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap())
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-extractors.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn tensors(t: &PointTensors, thermo: bool) -> Vec<f64> {
    PointTensor::ALL
        .iter()
        .flat_map(|x| match x.extract(t, thermo, true) {
            Some(m) => m.iter().flatten().copied().collect::<Vec<_>>(),
            None => vec![f64::NAN; 9],
        })
        .collect()
}

#[derive(Default)]
struct Worst(f64, f64, f64);

fn compare(what: &str, got: &[f64], want: &[f64], worst: &mut Worst) {
    assert_eq!(got.len(), want.len(), "{what}: length");
    // Each tensor is scaled by its largest entry (at least 1).
    for (k, (g9, w9)) in got.chunks(9).zip(want.chunks(9)).enumerate() {
        let scale = w9
            .iter()
            .fold(1f64, |m, v| if v.is_nan() { m } else { m.max(v.abs()) });
        for (i, (g, w)) in g9.iter().zip(w9).enumerate() {
            if w.is_nan() {
                assert!(g.is_nan(), "{what} tensor {k}[{i}]: {g} against NaN");
                continue;
            }
            let e = (g - w).abs() / scale;
            assert!(
                e <= TENSOR,
                "{what} tensor {k}[{i}]: {g} against {w} ({e:e})"
            );
            // Tensor 4 is the Euler–Almansi strain, reported apart.
            let slot = if k == 4 { &mut worst.1 } else { &mut worst.0 };
            *slot = slot.max(e);
        }
    }
}

#[test]
fn point_extractors_match_the_class() {
    let rows = rows();
    let mut d = DeformationModel::new(stress()).unwrap();
    let mut t = ThermalModel::new(ThermalMaterial::default());
    let mut material = ThermoelasticMaterial::new(stress(), ThermalMaterial::default());
    material.set_expansion(1e-4).unwrap();
    material.set_rest_temperature(300.).unwrap();
    let mut c = ThermoDeformationModel::new(&material).unwrap();
    for k in 0..12 {
        d.add_node(reference(k)).unwrap();
        d.set_state(k, position(k), Vec3::ZERO).unwrap();
        t.add_node(reference(k), temperature(k)).unwrap();
        c.add_node(reference(k), temperature(k)).unwrap();
        c.set_state(k, position(k), Vec3::ZERO).unwrap();
    }
    d.add_tetrahedron([0, 1, 2, 3]).unwrap();
    d.add_hexahedron([4, 5, 6, 7, 8, 9, 10, 11]).unwrap();
    t.add_tetrahedron([0, 1, 2, 3]).unwrap();
    t.add_hexahedron([4, 5, 6, 7, 8, 9, 10, 11]).unwrap();
    c.add_tetrahedron([0, 1, 2, 3]).unwrap();
    c.add_hexahedron([4, 5, 6, 7, 8, 9, 10, 11]).unwrap();
    let mut worst = Worst::default();
    let mut counts = [0; 3];
    for row in &rows {
        let (kind, element, point) = (row[0] as usize, row[1] as usize, row[2] as usize);
        counts[kind] += 1;
        let what = format!("{kind},{element},{point}");
        match kind {
            0 => {
                let p = d.point_tensors(element).unwrap().unwrap();
                compare(&what, &tensors(&p[point], false), &row[3..], &mut worst);
            }
            1 => {
                let q = t.heat_flux_points(element).unwrap().unwrap()[point];
                let scale = row[3..].iter().fold(1f64, |m, v| m.max(v.abs()));
                for (g, w) in [q.x, q.y, q.z].iter().zip(&row[3..]) {
                    let e = (g - w).abs() / scale;
                    assert!(e <= FLUX, "{what}: {g} against {w}");
                    worst.2 = worst.2.max(e);
                }
            }
            _ => {
                let p = c.point_tensors(element).unwrap().unwrap();
                compare(&what, &tensors(&p[point], true), &row[3..66], &mut worst);
                let q = c.heat_flux_points(element).unwrap().unwrap()[point];
                let scale = row[66..].iter().fold(1f64, |m, v| m.max(v.abs()));
                for (g, w) in [q.x, q.y, q.z].iter().zip(&row[66..]) {
                    assert!(
                        (g - w).abs() / scale <= FLUX,
                        "{what} flux: {g} against {w}"
                    );
                }
            }
        }
    }
    // One tetrahedron point and eight hexahedron points per model.
    assert_eq!(counts, [9, 9, 9]);
    println!(
        "largest relative errors: tensors {:e}, Euler–Almansi {:e}, flux {:e}",
        worst.0, worst.1, worst.2
    );
}

/// The documented stress of the thermo-deformation extractors, which the
/// compiled class does not return, and the relations between the tensors.
#[test]
fn documented_extractors_and_their_relations() {
    let mut material = ThermoelasticMaterial::new(stress(), ThermalMaterial::default());
    material.set_expansion(1e-4).unwrap();
    material.set_rest_temperature(300.).unwrap();
    let mut c = ThermoDeformationModel::new(&material).unwrap();
    for k in 0..4 {
        c.add_node(reference(k), temperature(k)).unwrap();
        c.set_state(k, position(k), Vec3::ZERO).unwrap();
    }
    c.add_tetrahedron([0, 1, 2, 3]).unwrap();
    let p = c.point_tensors(0).unwrap().unwrap()[0];
    assert!(PointTensor::Stress2ndPiolaKirchhoff
        .extract(&p, true, true)
        .is_none());
    let s = PointTensor::Stress2ndPiolaKirchhoff
        .extract(&p, true, false)
        .unwrap();
    assert_eq!(s[1][2], p.s[3]);
    assert_eq!(s[0][1], p.s[5]);
    // The thermal stretch: F_m = F / (1 + α (T − T₀)) with T > T₀.
    assert!(p.f_m[0][0] < p.f[0][0]);
    // E = (C − I) / 2.
    let cc = PointTensor::RightCauchyGreenC
        .extract(&p, true, false)
        .unwrap();
    let e = PointTensor::GreenLagrangeStrain
        .extract(&p, true, false)
        .unwrap();
    assert!((e[0][0] - 0.5 * (cc[0][0] - 1.)).abs() < 1e-15);
    // Unknown elements.
    assert!(c.point_tensors(1).is_none() && c.heat_flux_points(1).is_none());
    // The extractors in the order of the class declarations, as replayed.
    assert_eq!(
        PointTensor::ALL,
        [
            PointTensor::DeformationGradientF,
            PointTensor::RightCauchyGreenC,
            PointTensor::LeftCauchyGreenB,
            PointTensor::GreenLagrangeStrain,
            PointTensor::EulerAlmansiStrain,
            PointTensor::Stress2ndPiolaKirchhoff,
            PointTensor::StressCauchy,
        ]
    );
}
