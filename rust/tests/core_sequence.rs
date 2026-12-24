use chrono_rs::{
    functions::{polynomial, Sample},
    sequence::{Segment, Sequence},
};

fn raw(i: usize, t: f64) -> Sample {
    if i == 1 {
        polynomial(t, &[-3., 2., -1.])
    } else {
        polynomial(t, &[2., -1., 0.5, 0.25])
    }
}

#[test]
fn chrono_sequence() {
    let mut lines = include_str!("core-sequence.csv").lines();
    for id in 0..6 {
        let segments = [
            Segment {
                weight: 0.5,
                c0: id == 2,
                c1: id == 2,
                c2: id == 2,
                fillet: id == 5,
                ..Segment::default()
            },
            Segment {
                duration: 0.5,
                weight: 2.,
                c0: matches!(id, 1 | 3),
                c1: matches!(id, 1 | 2),
                c2: matches!(id, 1 | 3),
                fillet: id == 4,
            },
            Segment {
                weight: -1.,
                c0: id != 0,
                c1: id != 0,
                c2: id != 0,
                fillet: id == 5,
                ..Segment::default()
            },
        ];
        let sequence = Sequence::new(-0.5, id % 2 != 0, &segments, raw).unwrap();
        assert_eq!((sequence.start(), sequence.end()), (-0.5, 2.));
        for _ in 0..15 {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 7);
            assert_eq!(row[0], id as f64);
            let x = row[1];
            assert_eq!(sequence.weight(x), Some(row[6]));
            let sample = sequence.sample(x, raw).unwrap();
            for j in 0..4 {
                // Third derivative amplifies the QR solve's last-bit error.
                let tolerance = if j == 3 { 5e-8 } else { 1e-12 };
                assert!(
                    (sample[j] - row[j + 2]).abs() <= tolerance,
                    "{id} {x} d{j}: {sample:?} vs {row:?}"
                );
            }
        }
    }
    assert_eq!(lines.next(), None);
}

#[test]
fn invalid_setup_and_samples() {
    let segment = Segment::default();
    assert!(Sequence::new(0., false, &[], raw).is_none());
    for duration in [0., -1., f64::INFINITY, f64::NAN] {
        assert!(Sequence::new(
            0.,
            false,
            &[Segment {
                duration,
                ..segment
            }],
            raw
        )
        .is_none());
    }
    let bad = |_, _| [f64::NAN; 4];
    assert!(Sequence::new(f64::MAX, false, &[segment], raw).is_none());
    assert!(Sequence::new(0., false, &[segment], bad).is_none());
    let seq = Sequence::new(0., false, &[segment], raw).unwrap();
    assert!(seq.sample(0.5, bad).is_none());
    assert!(seq.sample(f64::INFINITY, raw).is_none());
    assert!(seq.weight(f64::NAN).is_none());
}
