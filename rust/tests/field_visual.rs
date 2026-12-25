//! Replays field-visual.csv: the extractors of
//! src/chrono/fea/multiphysics/ChVisualDataExtractor.h through
//! `chrono_rs::field::visual`: the node extractors (NodeQuantity::extract:
//! ExtractPos, ExtractPosDt, ExtractPosDt2, ExtractTemperature,
//! ExtractElectricPotential) on four data types, their X, Y, Z and Length
//! wrappers (VectorComponent), the TensorScalar conversions (VonMises,
//! Principal1, Principal2, Principal3, Invariant1, Invariant2, Invariant3,
//! as VisualExtractor::von_mises, principal1, principal2, principal3, i1,
//! i2, i3) and is_data_at_node, is_data_at_materialpoint.
//!
//! Tolerance, declared before the comparison: 9e-17 relative to the
//! largest entry of the row's tensor or vector (1 at least; measured 9.3e-18); NaN where the
//! class gives NaN (√ of a negative eigenvalue).
use chrono_rs::field::deformation::{PointTensor, PointTensors};
use chrono_rs::field::node_field::{FieldData, FieldKind};
use chrono_rs::field::stress::Voigt;
use chrono_rs::field::visual::{
    DataLocation, NodeQuantity, TensorScalar, VectorComponent, VisualExtractor, VisualSource,
    VisualValue,
};
use chrono_rs::math::Vec3;

const TOLERANCE: f64 = 9e-17;

fn rows(tag: &str) -> Vec<Vec<f64>> {
    include_str!("field-visual.csv")
        .lines()
        .filter(|l| l.starts_with(&format!("{tag},")))
        .map(|l| l.split(',').skip(2).map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn close(got: &[f64], want: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let scale = want
        .iter()
        .filter(|x| x.is_finite())
        .fold(1f64, |a, x| a.max(x.abs()));
    let mut worst = 0f64;
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        if w.is_nan() {
            assert!(g.is_nan(), "{what} {k}: {g} for NaN");
            continue;
        }
        let e = (g - w).abs() / scale;
        assert!(e <= TOLERANCE, "{what} {k}: {g} vs {w}");
        worst = worst.max(e);
    }
    worst
}

fn data(d: usize) -> FieldData {
    match d {
        0 => {
            let mut p = FieldData::new(FieldKind::Displacement3D).unwrap();
            p.set_pos(Vec3::new(1., 2., 3.)).unwrap();
            p.set_pos_dt(Vec3::new(-0.5, 0.25, 4.)).unwrap();
            p.set_pos_dt2(Vec3::new(0.125, -2., 0.75)).unwrap();
            p
        }
        1 => {
            let mut t = FieldData::new(FieldKind::Temperature).unwrap();
            t.set_state_dt(&[300.5]).unwrap();
            t
        }
        2 => {
            let mut v = FieldData::new(FieldKind::ElectricPotential).unwrap();
            v.set_state_dt(&[-12.25]).unwrap();
            v
        }
        _ => {
            let mut s = FieldData::new(FieldKind::Scalar).unwrap();
            s.set_state(&[7.]).unwrap();
            s
        }
    }
}

#[test]
fn node_extractors_match_the_classes() {
    let mut worst = 0f64;
    for (d, want) in rows("0").iter().enumerate() {
        let fd = data(d);
        let src = VisualSource::Node(&fd);
        let mut got = Vec::new();
        for q in NodeQuantity::ALL {
            match q.extract(&fd) {
                Some(VisualValue::Vector(v)) => got.extend([1., v.x, v.y, v.z]),
                Some(VisualValue::Scalar(s)) => got.extend([1., s, 0., 0.]),
                _ => got.extend([0.; 4]),
            }
            // Extract of the extractor is the same quantity.
            assert_eq!(VisualExtractor::Node(q).extract(src, false), q.extract(&fd));
        }
        for q in [NodeQuantity::Pos, NodeQuantity::PosDt, NodeQuantity::PosDt2] {
            let e = VisualExtractor::Node(q);
            for w in [e.x(), e.y(), e.z(), e.length()] {
                got.push(match w.unwrap().extract(src, false) {
                    Some(VisualValue::Scalar(s)) => s,
                    _ => 0.,
                });
            }
        }
        worst = worst.max(close(&got, want, &format!("node {d}")));
    }
    assert_eq!(VectorComponent::Length.apply(Vec3::new(3., 4., 12.)), 13.);
    assert!(worst < TOLERANCE);
}

#[test]
fn tensor_scalars_match_the_class() {
    let mut worst = 0f64;
    for (k, row) in rows("1").iter().enumerate() {
        let a: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| row[3 * i + j]));
        let t = PointTensors {
            f: a,
            f_m: a,
            s: Voigt::default(),
        };
        let f = VisualExtractor::Point(PointTensor::DeformationGradientF);
        let wrappers = [
            f.von_mises(),
            f.principal1(),
            f.principal2(),
            f.principal3(),
            f.i1(),
            f.i2(),
            f.i3(),
        ];
        let got: Vec<f64> = wrappers
            .iter()
            .map(|w| {
                match w
                    .as_ref()
                    .unwrap()
                    .extract(VisualSource::Point(&t, false), false)
                {
                    Some(VisualValue::Scalar(s)) => s,
                    _ => f64::INFINITY,
                }
            })
            .collect();
        let direct: Vec<f64> = TensorScalar::ALL
            .iter()
            .map(|w| w.apply(&a).unwrap())
            .collect();
        let mut want = row[..9].to_vec();
        want.extend(&row[9..]);
        let mut entries = a.iter().flatten().copied().collect::<Vec<_>>();
        entries.extend(&got);
        worst = worst.max(close(&entries, &want, &format!("tensor {k}")));
        assert_eq!(
            got.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
            direct.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
        );
    }
    assert!(worst < TOLERANCE);
}

#[test]
fn locations_match_the_classes_with_compiled_quirks() {
    let want = &rows("2")[0];
    let p = VisualExtractor::Node(NodeQuantity::Pos);
    let t = VisualExtractor::Point(PointTensor::DeformationGradientF);
    let (px, tv) = (p.x().unwrap(), t.von_mises().unwrap());
    let flags = |q: bool| -> Vec<f64> {
        [&p, &px, &t, &tv]
            .iter()
            .flat_map(|e| {
                [
                    e.is_data_at_node(q) as u8 as f64,
                    e.is_data_at_materialpoint() as u8 as f64,
                ]
            })
            .collect()
    };
    assert_eq!(&flags(true), want);
    // The documented answer: a wrapper lives where its extractor does.
    assert_eq!(flags(false), [1., 0., 1., 0., 0., 1., 0., 1.]);
    assert_eq!(tv.location(), DataLocation::MaterialPoint);
}

#[test]
fn extractors_refuse_other_data_and_kinds() {
    let pos = VisualExtractor::Node(NodeQuantity::Pos);
    let temp = VisualExtractor::Node(NodeQuantity::Temperature);
    let f = VisualExtractor::Point(PointTensor::DeformationGradientF);
    // Components only of vectors, scalars only of tensors.
    assert!(temp.x().is_none() && pos.von_mises().is_none() && f.length().is_none());
    assert!(VisualExtractor::vector_to_scalar(f.clone(), VectorComponent::Y).is_none());
    assert!(VisualExtractor::tensor_to_scalar(pos.clone(), TensorScalar::Invariant3).is_none());
    // A node extractor finds nothing at a material point and back.
    let t = PointTensors {
        f: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        f_m: [[0.; 3]; 3],
        s: Voigt::default(),
    };
    let fd = data(0);
    assert!(pos.extract(VisualSource::Point(&t, false), false).is_none());
    assert!(f.extract(VisualSource::Node(&fd), false).is_none());
    assert!(
        f.z().is_none()
            && pos
                .z()
                .unwrap()
                .extract(VisualSource::Point(&t, false), false)
                .is_none()
    );
    // Non-finite tensors give nothing.
    assert!(TensorScalar::VonMises
        .apply(&[[f64::NAN, 0., 0.], [0.; 3], [0.; 3]])
        .is_none());
    // The wrappers of the fluent methods, and the tensor of a point.
    assert!(matches!(
        pos.x(),
        Some(VisualExtractor::VectorToScalar(_, VectorComponent::X))
    ));
    assert!(matches!(
        f.i2(),
        Some(VisualExtractor::TensorToScalar(_, TensorScalar::Invariant2))
    ));
    assert!(matches!(
        f.extract(VisualSource::Point(&t, false), false),
        Some(VisualValue::Tensor(_))
    ));
    // The derived clone is the virtual clone of the class.
    assert_eq!(f.clone(), f);
}

#[test]
fn quaternion_extractor_matches_the_class() {
    let flag = |b: bool| f64::from(u8::from(b));
    for (k, row) in rows("3").iter().enumerate() {
        let (mut data, mut at) = (Vec::new(), 1);
        for _ in 0..row[0] as usize {
            let n = row[at] as usize;
            let mut d = FieldData::new(FieldKind::Generic(n)).unwrap();
            d.set_state(&row[at + 1..=at + n]).unwrap();
            data.push(d);
            at += n + 1;
        }
        let mut got = Vec::new();
        let node = VisualExtractor::Quaternion(DataLocation::Node);
        let point = VisualExtractor::Quaternion(DataLocation::MaterialPoint);
        for e in [node.clone(), point.clone()] {
            assert!(e.is_quaternion() && !e.is_vector() && !e.is_tensor());
            assert_eq!(e.x(), None);
            let value = e.extract(VisualSource::States(&data), true);
            if let [one] = &data[..] {
                assert_eq!(e.extract(VisualSource::Node(one), false), value);
            }
            match value {
                Some(VisualValue::Quaternion(q)) => got.extend([1., q.w, q.x, q.y, q.z]),
                None => got.extend([0.; 5]),
                other => panic!("{other:?}"),
            }
        }
        assert_eq!(got, row[at..], "quaternion {k}");
        let flags = [&node, &point].map(|e| {
            [
                flag(e.is_data_at_node(true)),
                flag(e.is_data_at_materialpoint()),
            ]
        });
        assert_eq!(flags.concat(), rows("4")[0]);
    }
    // The default stops at the first datum of its type, as documented; the class goes on to the
    // siblings and keeps the last.
    let mut second = data(1);
    second.set_state_dt(&[280.]).unwrap();
    let all = [data(3), data(1), data(0), second];
    let t = VisualExtractor::Node(NodeQuantity::Temperature);
    let value = t.extract(VisualSource::States(&all), false);
    assert_eq!(value, Some(VisualValue::Scalar(300.5)));
    let value = t.extract(VisualSource::States(&all), true);
    assert_eq!(value, Some(VisualValue::Scalar(280.)));
}
