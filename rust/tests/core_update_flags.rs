//! Replay the UpdateFlags operators and has_flag over the six named sets
//! and two raw patterns. Integer results: exact comparison.
use chrono_rs::physics::update_flags::UpdateFlags;

#[test]
fn operators_match_cpp() {
    let rows: Vec<Vec<u8>> = include_str!("core-update-flags.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 64);
    let named = [
        UpdateFlags::NONE,
        UpdateFlags::DYNAMICS,
        UpdateFlags::JACOBIANS,
        UpdateFlags::VISUAL_ASSETS,
        UpdateFlags::UPDATE_ALL,
        UpdateFlags::UPDATE_ALL_NO_VISUAL,
        UpdateFlags(8),
        UpdateFlags(255),
    ];
    for (i, row) in rows.iter().enumerate() {
        let (a, b) = (named[i / 8], named[i % 8]);
        assert_eq!([a.0, b.0], row[..2], "row {i}");
        let (mut o, mut n, mut x) = (a, a, a);
        o |= b;
        n &= b;
        x ^= b;
        let actual = [
            (a | b).0,
            (a & b).0,
            (a ^ b).0,
            (!a).0,
            u8::from(a.has(b)),
            o.0,
            n.0,
            x.0,
        ];
        assert_eq!(actual, row[2..], "row {i}");
    }
}
