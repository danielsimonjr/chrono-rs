use chrono_rs::function_analysis::{analyze, sample_up_to};
use chrono_rs::functions::Sample;

fn cubic(x: f64) -> Sample {
    [
        ((x - 2.) * x + 1.) * x - 4.,
        (3. * x - 4.) * x + 1.,
        6. * x - 4.,
        6.,
    ]
}

#[test]
fn matches_chrono_statistics_and_sampling() {
    let csv = include_str!("core-analysis.csv");
    assert_eq!(csv.lines().count(), 36);
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|n| n.parse().unwrap()).collect();
        let (a, b, h) = (row[0], row[1], row[2]);
        let stats = analyze(cubic, a, b, h, row[3] as i32).unwrap();
        assert_eq!(
            [
                stats.max,
                stats.min,
                stats.mean,
                stats.squared_mean,
                stats.integral
            ],
            row[4..9]
        );
        let table = sample_up_to(cubic, a, b, h, 3).unwrap();
        assert_eq!(table.len(), row[9] as usize);
        assert_eq!(table.concat(), row[10..]);
    }
}

#[test]
fn distinguishes_inclusive_sampling_from_truncated_tables() {
    let stats = analyze(cubic, 0., 0.3, 0.1, 0).unwrap();
    assert_eq!(stats.count, 3);
    assert_eq!(stats.max, f64::MIN_POSITIVE);
    assert_eq!(
        sample_up_to(cubic, 0., 0.3, 0.1, 1).unwrap(),
        [vec![0., -4., 1.], vec![0.1, cubic(0.1)[0], cubic(0.1)[1]]]
    );
    assert_eq!(analyze(cubic, 1., 1., 1., 0).unwrap().count, 1);
    assert_eq!(sample_up_to(cubic, 1., 1., 1., 0).unwrap().len(), 0);
}

#[test]
fn limits_work_and_rejects_invalid_values() {
    for (a, b, h) in [
        (2., 1., 1.),
        (0., 1., 0.),
        (0., 1., -1.),
        (0., f64::INFINITY, 1.),
        (1e20, 2e20, 1.),
    ] {
        assert!(analyze(cubic, a, b, h, 0).is_none());
        assert!(sample_up_to(cubic, a, b, h, 0).is_none());
    }
    assert!(sample_up_to(cubic, 0., 1., 1., 4).is_none());
    assert!(sample_up_to(cubic, 0., 1_000_001., 1., 0).is_none());
    assert!(analyze(|_| [f64::NAN; 4], 0., 1., 1., 0).is_none());
    assert!(analyze(|_| [f64::MAX; 4], 0., 1., 1., 0).is_none());
}
