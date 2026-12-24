use chrono_rs::tensor::Tensor;

const ROTATION: [[f64; 3]; 3] = [[0.36, -0.8, 0.48], [0.48, 0.6, 0.64], [-0.8, 0., 0.6]];
const STRAIN: [f64; 6] = [0.125, -0.25, 0.0625, 0.5, -0.75, 0.25];

fn close(a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() < 1e-12, "{x} != {y}");
    }
}

#[test]
fn chrono_tensor_measures() {
    let csv = include_str!("core-tensor.csv");
    assert_eq!(csv.lines().count(), 8);
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 52);
        let t = Tensor::from_voigt(row[..6].try_into().unwrap()).unwrap();
        let m = t.matrix();
        assert_eq!(Tensor::from_matrix(m), Some(t));
        assert_eq!(
            Tensor::from_engineering(row[15..21].try_into().unwrap()),
            Some(t)
        );
        close(m.as_flattened(), &row[6..15]);
        close(&t.engineering(), &row[15..21]);
        close(&t.deviator().voigt(), &row[21..27]);
        close(&t.invariants(), &row[27..30]);
        close(&t.deviatoric_invariants(), &row[30..33]);
        close(
            &[t.von_mises(), t.mean(), t.octahedral_shear()],
            &row[33..36],
        );
        let (principal, q) = t.principal().unwrap();
        close(&principal, &row[36..39]);
        for (i, r) in m.iter().enumerate() {
            for (j, value) in principal.iter().enumerate() {
                let v: f64 = r.iter().zip(q).map(|(x, axis)| x * axis[j]).sum();
                close(&[v], &[value * q[i][j]]);
            }
        }
        let rotated = t.rotate(ROTATION).unwrap();
        close(&rotated.voigt(), &row[39..45]);
        close(&rotated.engineering(), &row[45..51]);
        close(&rotated.principal().unwrap().0, &principal);
        let strain = Tensor::from_engineering(STRAIN).unwrap();
        close(&[t.work(strain)], &row[51..]);
        close(
            &[rotated.work(strain.rotate(ROTATION).unwrap())],
            &row[51..],
        );
    }
}

#[test]
fn reject_invalid_tensor_inputs() {
    assert!(Tensor::from_engineering([f64::NAN; 6]).is_none());
    assert!(Tensor::from_matrix(ROTATION).is_none());
    let t = Tensor::from_voigt(STRAIN).unwrap();
    assert!(t.rotate([[0.; 3]; 3]).is_none());
    let mut reflected = ROTATION;
    reflected.swap(0, 1);
    assert!(t.rotate(reflected).is_none());
}
