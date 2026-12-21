use chrono_rs::functions::sample;

#[test]
fn nested_forward_differences_match_chrono_lambda() {
    let csv = include_str!("core-lambda.csv");
    assert_eq!(csv.lines().count(), 24);
    let f: [fn(f64) -> f64; 3] = [|x| x * (x * x - 3.) + 0.5, f64::abs, |x| (x - 1e10) * 0.25];
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let values = sample(f[row[0] as usize], row[1]);
        assert_eq!(values, row[2..], "{line}");
    }
    assert!(sample(|_| unreachable!(), f64::NAN)
        .iter()
        .all(|v| v.is_nan()));
}
