use chrono_rs::eigen3::symmetric_eigen;

#[test]
fn chrono_eigenvalues_and_eigenspaces() {
    let rows = include_str!("core-eigen.csv").lines();
    assert_eq!(rows.clone().count(), 12);
    for row in rows {
        let row: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 21);
        let a = [0, 3, 6].map(|k| [row[k], row[k + 1], row[k + 2]]);
        let scale = row[..9]
            .iter()
            .fold(f64::MIN_POSITIVE, |s, x| s.max(x.abs()));
        let (values, v) = symmetric_eigen(a).unwrap();
        assert!(values.is_sorted());
        for (i, &lambda) in values.iter().enumerate() {
            assert!(((lambda - row[9 + i]) / scale).abs() < 1e-13);
            for j in [0, 1, 2] {
                let dot = v.iter().map(|r| r[i] * r[j]).sum::<f64>();
                assert!((dot - f64::from(i == j)).abs() < 1e-14);
                let av = (0..3).map(|k| a[j][k] * v[k][i]).sum::<f64>();
                assert!(((av - lambda * v[j][i]) / scale).abs() < 1e-14);
                // Vectors from distinct eigenspaces must be orthogonal even
                // if the bases have independent signs or a repeated root.
                let gap = ((row[9 + i] - row[9 + j]) / scale).abs();
                let overlap = (0..3).map(|k| v[k][i] * row[12 + 3 * k + j]).sum::<f64>();
                assert!(gap * overlap.abs() < 1e-13);
            }
        }
        let [[a, b, c], [d, e, f], [g, h, i]] = v;
        assert!(
            (a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g) - 1.).abs() < 1e-14
        );
    }
}

#[test]
fn extreme_ranges_and_invalid_inputs() {
    let big = 1.2e308;
    let small = 1e-300;
    let (values, _) = symmetric_eigen([[big, 0., 0.], [0., 0., small], [0., small, 0.]]).unwrap();
    assert_eq!(values, [-small, small, big]);
    let (values, _) = symmetric_eigen([[big, 1e307, 0.], [1e307, -big, 0.], [0., 0., 0.]]).unwrap();
    assert!((values[2] / big.hypot(1e307) - 1.).abs() < 1e-14);
    let sub = f64::from_bits(1);
    let (values, _) = symmetric_eigen([[0., sub, 0.], [sub, 0., 0.], [0., 0., 0.]]).unwrap();
    assert_eq!(values, [-sub, 0., sub]);
    assert!(symmetric_eigen([[1., 0., 0.], [1., 1., 0.], [0., 0., 1.]]).is_none());
    assert!(symmetric_eigen([[f64::NAN; 3]; 3]).is_none());
    assert!(symmetric_eigen([[f64::MAX; 3]; 3]).is_none());
}
