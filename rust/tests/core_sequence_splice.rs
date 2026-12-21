use chrono_rs::{
    functions::{polynomial, Sample},
    sequence::{Segment, Sequence},
};

// Callbacks use the destination list's indices, including both occurrences
// of the shared polynomial in the last phase.
fn sample(order: &str) -> impl Fn(usize, f64) -> Sample + '_ {
    move |i, t| match order.as_bytes()[i] {
        b'a' => polynomial(t, &[2., -1., 0.5]),
        b'b' => polynomial(t, &[-3., 2., -1.]),
        _ => panic!("unexpected sample of a fillet"),
    }
}

#[test]
fn edit_callback_list() {
    let a = Segment {
        weight: 0.5,
        ..Segment::default()
    };
    let b = Segment {
        duration: 0.5,
        weight: -1.,
        c0: true,
        c1: true,
        c2: true,
        fillet: false,
    };
    let cubic = Segment {
        duration: 0.75,
        weight: 2.,
        fillet: true,
        ..Segment::default()
    };
    let head = Segment {
        duration: 0.25,
        weight: 4.,
        c1: true,
        ..Segment::default()
    };
    let mut seq = Sequence::new(-2.5, true, &[a], sample("a")).unwrap();
    let mut rows = include_str!("core-sequence-splice.csv").lines();
    let orders = [
        "a", "ab", "a-b", "a--b", "ba--b", "a--b", "a--", "a--b", "a-b", "a-", "a-", "-", "-",
        "b-", "b-b",
    ];
    for (phase, order) in orders.into_iter().enumerate() {
        let raw = sample(order);
        match phase {
            0 => (),
            1 | 7 | 14 => seq.insert(seq.nodes().len(), b, &raw).unwrap(),
            2 => seq.insert(1, cubic, &raw).unwrap(),
            3 => seq
                .insert(
                    1,
                    Segment {
                        duration: 1.,
                        weight: 3.,
                        ..cubic
                    },
                    &raw,
                )
                .unwrap(),
            4 => seq.insert(0, head, &raw).unwrap(),
            5 => {
                seq.set_start(-1.25).unwrap();
                seq.remove(0, &raw).unwrap();
            }
            6 | 9 => seq.remove(seq.nodes().len() - 1, &raw).unwrap(),
            8 => seq.remove(1, &raw).unwrap(),
            10 | 12 => seq.setup(&raw).unwrap(),
            11 => seq.remove(0, &raw).unwrap(),
            13 => seq.insert(0, b, &raw).unwrap(),
            _ => unreachable!(),
        }
        assert_eq!(seq.nodes().len(), order.len());
        for (i, n) in seq.nodes().iter().enumerate() {
            let s = n.segment;
            for _ in 0..4 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                let flag = |b| f64::from(u8::from(b));
                assert_eq!(row.len(), 22);
                assert_eq!(
                    row[..13],
                    [
                        phase as f64,
                        order.len() as f64,
                        i as f64,
                        seq.start(),
                        flag(seq.clamped()),
                        n.start,
                        n.end,
                        s.duration,
                        s.weight,
                        flag(s.c0),
                        flag(s.c1),
                        flag(s.c2),
                        flag(s.fillet)
                    ]
                );
                assert_eq!(n.offsets(), row[13..16]);
                let x = row[16];
                let values = seq.sample(x, &raw).unwrap();
                assert_eq!(seq.weight(x), Some(row[21]));
                for (k, actual) in values.into_iter().enumerate() {
                    let tolerance = if k == 3 { 1e-7 } else { 1e-12 };
                    assert!(
                        (actual - row[17 + k]).abs() < tolerance,
                        "phase {phase} x={x} d{k}: {actual} vs {}",
                        row[17 + k]
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_edits_do_not_shift_nodes() {
    let node = Segment::default();
    let mut seq = Sequence::new(0., false, &[node; 3], sample("aba")).unwrap();
    let bad = |_, _| [f64::NAN; 4];
    assert!(seq.remove(usize::MAX, bad).is_none());
    assert!(seq.insert(usize::MAX, node, bad).is_none());
    assert!(seq.remove(1, bad).is_none());
    assert!(seq.insert(1, node, bad).is_none());
    assert!(seq
        .insert(
            0,
            Segment {
                duration: 0.,
                ..node
            },
            sample("aaba")
        )
        .is_none());
    assert_eq!(seq.nodes().len(), 3);
    assert_eq!(seq.sample(1., sample("aba")).unwrap()[0], -3.);
    let unused = |_, _| panic!("edge removal must not trigger Setup");
    seq.remove(0, unused).unwrap();
    seq.remove(1, unused).unwrap();
    assert!(seq.remove(0, unused).is_none());
    assert_eq!((seq.nodes()[0].start, seq.end()), (1., 2.));
    assert_eq!(seq.sample(1., sample("b")).unwrap()[0], -3.);
}
