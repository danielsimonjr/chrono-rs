use chrono_rs::bspline::Basis;

#[test]
fn matches_chrono_local_derivative_tables() {
    let csv = include_str!("core-basis.csv");
    assert_eq!(csv.lines().count(), 31);
    for line in csv.lines() {
        let data: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let degree = data[0] as usize;
        let count = data[1] as usize;
        let (knots, table) = data[4..].split_at(count + degree + 1);
        let basis = Basis::new(degree, count, Some(knots.to_vec())).unwrap();
        let (first, rows) = basis.evaluate(data[2], degree).unwrap();
        assert_eq!(first, data[3] as usize);
        assert_eq!(rows.len(), degree + 1);
        assert_eq!(rows.concat(), table, "{line}");
        if count == 6 && (degree != 2 || knots[3] != 0.5) {
            assert_eq!(Basis::new(degree, count, None).unwrap(), basis);
        }
    }
}

#[test]
fn high_orders_are_zero_and_invalid_inputs_fail() {
    let basis = Basis::new(1, 2, None).unwrap();
    let (_, rows) = basis.evaluate(0.25, 3).unwrap();
    assert_eq!(rows, [[0.75, 0.25], [-1., 1.], [0.; 2], [0.; 2]]);
    assert!(basis.evaluate(0., 1025).is_none());
    assert!(basis.evaluate(f64::INFINITY, 1).is_none());
    assert!(Basis::new(2, 3, Some(vec![0., 0., 0., 2., 1., 1.])).is_none());
}
