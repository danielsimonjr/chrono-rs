// Replay ChFunctionSequence before and after explicit Setup calls.
use chrono_rs::{
    functions::polynomial,
    sequence::{Segment, Sequence},
};
use std::cell::Cell;

#[test]
fn live_windows_and_continuity() {
    let edited = Cell::new(false);
    let raw = |index, t| match index {
        0 | 3 if edited.get() => polynomial(t, &[5., 0.25, -0.5]),
        0 | 3 => polynomial(t, &[2., -1., 0.5]),
        2 => polynomial(t, &[-3., 2., -1.]),
        _ => panic!("callback for automatic fillet"),
    };
    let mut segments = [
        Segment {
            weight: 0.5,
            ..Segment::default()
        },
        Segment {
            duration: 0.75,
            weight: 2.,
            fillet: true,
            ..Segment::default()
        },
        Segment {
            duration: 0.5,
            weight: -1.,
            c1: true,
            c2: true,
            ..Segment::default()
        },
        Segment {
            weight: 3.,
            c0: true,
            c1: true,
            c2: true,
            ..Segment::default()
        },
    ];
    let mut sequence = Sequence::new(-4., true, &segments, raw).unwrap();
    let mut lines = include_str!("core-sequence-live.csv").lines();
    for phase in 0..9 {
        match phase {
            0 => (),
            1 => {
                edited.set(true);
                sequence.set_start(-2.5).unwrap();
            }
            2 => sequence.setup(raw).unwrap(),
            3 => {
                segments[2] = Segment {
                    duration: 1.25,
                    weight: -2.,
                    c0: true,
                    c1: false,
                    ..segments[2]
                };
                sequence.configure(&segments, raw).unwrap();
            }
            4 => {
                segments[0].fillet = true;
                sequence.configure(&segments, raw).unwrap();
            }
            5 | 7 => {
                let node = &sequence.nodes()[3];
                let end = if phase == 5 { node.start + 0.75 } else { -10. };
                segments[3] = node.ending_at(end).unwrap();
                sequence.configure(&segments, raw).unwrap();
            }
            6 => {
                segments[2].duration = -0.5;
                sequence.configure(&segments, raw).unwrap();
            }
            8 => sequence.set_clamped(false),
            _ => unreachable!(),
        }
        assert_eq!(sequence.nodes().len(), 4);
        for (i, node) in sequence.nodes().iter().enumerate() {
            let s = node.segment;
            for _ in 0..4 {
                let row: Vec<f64> = lines
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 21);
                let flag = |v| f64::from(u8::from(v));
                assert_eq!(
                    row[..12],
                    [
                        f64::from(phase),
                        i as f64,
                        sequence.start(),
                        flag(sequence.clamped()),
                        node.start,
                        node.end,
                        s.duration,
                        s.weight,
                        flag(s.c0),
                        flag(s.c1),
                        flag(s.c2),
                        flag(s.fillet),
                    ]
                );
                assert_eq!(node.offsets(), row[12..15]);
                let x = row[15];
                let sample = sequence.sample(x, raw).unwrap();
                assert_eq!(sequence.weight(x), Some(row[20]));
                for (j, actual) in sample.into_iter().enumerate() {
                    // Eigen's cubic fit differs at the last bits, amplified by the jerk stencil.
                    let tolerance = if j == 3 { 1e-7 } else { 1e-12 };
                    assert!(
                        (actual - row[16 + j]).abs() < tolerance,
                        "phase {phase} x={x} d{j}: {actual} vs {}",
                        row[16 + j]
                    );
                }
            }
        }
        assert_eq!(sequence.end(), sequence.nodes()[3].end);
    }
    assert!(lines.next().is_none());
}

#[test]
fn failed_setup_preserves_active_fit() {
    let raw = |_, t| [t, 1., 0., 0.];
    let mut segment = Segment::default();
    let mut seq = Sequence::new(-1., true, &[segment], raw).unwrap();
    let snapshot = seq.clone();
    assert!(seq.nodes()[0].ending_at(f64::NAN).is_none());
    assert!(seq.set_start(f64::INFINITY).is_none());
    assert_eq!(seq.start(), -1.);
    seq.set_start(-2.).unwrap();
    assert!(seq.setup(|_, _| [f64::NAN; 4]).is_none());
    assert!(seq.configure(&[], raw).is_none());
    segment.fillet = true;
    for width in [-1., 0., f64::NAN, f64::INFINITY, f64::MIN_POSITIVE] {
        segment.duration = width;
        assert!(seq.configure(&[segment], raw).is_none());
    }
    assert_eq!(
        (seq.start(), seq.nodes()[0].start, seq.end()),
        (-2., -1., 0.)
    );
    assert_eq!(seq.sample(-0.5, raw), snapshot.sample(-0.5, raw));
    assert_eq!(seq.requests(1.), Some([Some((0, 1.)), None, None]));
    assert_eq!(seq.sample(1., raw), Some([1., 0., 0., 0.]));
    seq.setup(raw).unwrap();
    assert_eq!((seq.nodes()[0].start, seq.end()), (-2., -1.));
    assert_eq!(seq.sample(-1.5, raw), Some([0.5, 1., 0., 0.]));
}
