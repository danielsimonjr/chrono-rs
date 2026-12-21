//! Three Chrono tensor types from src/tests/rust/core-tensor-ops.sh.
use chrono_rs::tensor::Tensor;

const ROTATION: [[f64; 3]; 3] = [[0.36, -0.8, 0.48], [0.48, 0.6, 0.64], [-0.8, 0., 0.6]];

fn close(a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() < 1e-12, "{x} vs {y}");
    }
}

#[test]
fn chrono_component_updates_and_principal_axes() {
    let rows = include_str!("core-tensor-ops.csv").lines();
    assert_eq!(rows.clone().count(), 36);
    let mut undefined = 0;
    for (index, line) in rows.enumerate() {
        let r = line
            .split(',')
            .map(|v| v.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(r.len(), 62);
        assert_eq!(&r[..2], &[(index / 12) as f64, (index % 12) as f64]);
        let (i, j) = (r[2] as usize, r[3] as usize);
        let engineering = r[0] == 2.;
        let encode = if engineering {
            Tensor::engineering
        } else {
            Tensor::voigt
        };
        let decode = if engineering {
            Tensor::from_engineering
        } else {
            Tensor::from_voigt
        };
        let initial = decode(r[5..11].try_into().unwrap()).unwrap();
        let t = initial.with_component(i, j, r[4]).unwrap();
        assert_eq!(t.component(j, i), Some(r[4]));
        assert_eq!(encode(t), r[11..17]);
        assert_eq!(t.voigt(), r[17..23]);
        for (k, (a, b)) in [(0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1)]
            .into_iter()
            .enumerate()
        {
            assert_eq!(t.component(a, b), Some(r[17 + k]));
            assert_eq!(t.component(b, a), Some(r[17 + k]));
        }
        let mut upper = t.matrix();
        upper[1][0] = 77.;
        upper[2][0] = -12.;
        upper[2][1] = 88.;
        assert_eq!(Tensor::from_upper_triangle(upper), Some(t));
        assert_eq!(Tensor::from_matrix(upper), None);
        close(&encode(t.deviator()), &r[23..29]);
        close(
            &[
                t.trace(),
                t.octahedral_normal(),
                t.octahedral_shear(),
                t.von_mises(),
            ],
            &r[29..33],
        );
        close(&t.invariants(), &r[33..36]);
        close(&t.deviatoric_invariants(), &r[36..39]);
        let values = t.principal_values().unwrap();
        let (ascending, axes) = t.principal().unwrap();
        assert_eq!(values, [ascending[2], ascending[0], ascending[1]]);
        if r[39] == 1. {
            close(&values, &r[40..43]);
        } else {
            // The C++ closed form has a zero denominator for hydrostatic
            // tensors. The reference's symmetric eigensolver stays finite.
            undefined += 1;
            assert!(r[1] < 2.);
            assert_eq!(values, [r[17]; 3]);
        }
        close(&ascending, &r[43..46]);
        // Sign choices and bases inside repeated eigenspaces may differ.
        // Compare projectors onto the corresponding eigenspace.
        for (axis, &lambda) in ascending.iter().enumerate() {
            for a in 0..3 {
                for b in 0..3 {
                    let mut expected = 0.;
                    let mut actual = 0.;
                    for k in 0..3 {
                        if (r[43 + k] - r[43 + axis]).abs() < 1e-12 {
                            expected += r[46 + 3 * a + k] * r[46 + 3 * b + k];
                            actual += axes[a][k] * axes[b][k];
                        }
                    }
                    assert!(
                        (expected - actual).abs() < 1e-12,
                        "eigenvalue {lambda} row {index}"
                    );
                }
            }
        }
        let rotated = t.rotate(ROTATION).unwrap();
        close(&encode(rotated), &r[55..61]);
        close(&[t.work(t), rotated.work(rotated)], &[r[61]; 2]);
    }
    assert_eq!(undefined, 6);
}

#[test]
fn robust_principal_values_and_input_validation() {
    let zero = Tensor::default();
    assert_eq!(zero.voigt(), [0.; 6]);
    let large = Tensor::from_voigt([1e300, -1e300, 0., 0., 0., 0.]).unwrap();
    assert_eq!(large.principal_values(), Some([1e300, -1e300, 0.]));
    for (i, j) in [(3, 0), (0, 3), (usize::MAX, usize::MAX)] {
        assert!(zero.component(i, j).is_none());
        assert!(zero.with_component(i, j, 0.).is_none());
    }
    assert!(zero.with_component(0, 1, f64::INFINITY).is_none());
    assert!(Tensor::from_upper_triangle([[f64::NAN; 3]; 3]).is_none());
}
