//! UpdateFlags of ChUpdateFlags.h (the constants, operator|, operator&, operator^, operator~, operator|=,
//! operator&=, operator^= and has_flag), replayed against `core-update-flags.csv` (src/tests/rust/core-update-flags.sh).
//! The values are 8-bit integers: they match exactly.
use chrono_rs::physics::UpdateFlags;

fn apply(op: i64, a: u8, b: u8) -> u8 {
    let (mut x, y) = (UpdateFlags(a), UpdateFlags(b));
    match op {
        0 => (x | y).0,
        1 => (x & y).0,
        2 => (x ^ y).0,
        3 => (!x).0,
        4 => u8::from(x.has_flag(y)),
        5 => {
            x |= y;
            x.0
        }
        6 => {
            x &= y;
            x.0
        }
        7 => {
            x ^= y;
            x.0
        }
        _ => unreachable!("operator {op}"),
    }
}

#[test]
fn update_flags_replay_compiled_header() {
    let rows: Vec<Vec<i64>> = include_str!("core-update-flags.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 864);
    let constants = [
        UpdateFlags::NONE,
        UpdateFlags::DYNAMICS,
        UpdateFlags::JACOBIANS,
        UpdateFlags::VISUAL_ASSETS,
        UpdateFlags::UPDATE_ALL,
        UpdateFlags::UPDATE_ALL_NO_VISUAL,
    ];
    for row in &rows {
        let got = if row[0] == -1 {
            constants[row[1] as usize].0
        } else {
            apply(row[0], row[1] as u8, row[2] as u8)
        };
        assert_eq!(i64::from(got), row[3], "{row:?}");
    }
    assert_eq!(UpdateFlags::default(), UpdateFlags::NONE);
    assert!(UpdateFlags::UPDATE_ALL.has_flag(UpdateFlags::VISUAL_ASSETS));
    assert!(!UpdateFlags::UPDATE_ALL_NO_VISUAL.has_flag(UpdateFlags::VISUAL_ASSETS));
}

#[test]
fn operator_methods_are_the_operators() {
    use std::ops::{BitAnd, BitAndAssign, BitOr, BitOrAssign, BitXor, BitXorAssign, Not};
    let (a, b) = (UpdateFlags(0b1010_0110), UpdateFlags::UPDATE_ALL);
    assert_eq!(a.bitor(b), UpdateFlags(0b1010_0111));
    assert_eq!(a.bitand(b), UpdateFlags(0b0000_0110));
    assert_eq!(a.bitxor(b), UpdateFlags(0b1010_0001));
    assert_eq!(a.not(), UpdateFlags(0b0101_1001));
    let mut x = a;
    x.bitor_assign(b);
    assert_eq!(x, a | b);
    x.bitand_assign(UpdateFlags::JACOBIANS);
    assert_eq!(x, UpdateFlags::JACOBIANS);
    x.bitxor_assign(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    assert_eq!(x, UpdateFlags::DYNAMICS);
}
