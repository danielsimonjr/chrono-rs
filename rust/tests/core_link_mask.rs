//! Replay the ChLinkMask sequence of core-link-mask.sh: counts, per-row
//! flags, modes, compliance terms and GetActiveConstraint. Integers and
//! two compliance terms printed with 17 digits: exact comparison.
//! Step 8 copies a mask. The C++ copy constructor of ChConstraint leaves
//! the active flag indeterminate, so the generator sets each copied flag
//! from the source mask before it prints; the Rust copy keeps it.
use chrono_rs::physics::link_mask::{ConstraintFlags, ConstraintMode, LinkMask};

fn emit(step: usize, value: f64, m: &LinkMask) -> Vec<f64> {
    let n = m.len();
    let mut out = vec![
        step as f64,
        value,
        n as f64,
        m.active() as f64,
        m.unilateral_active() as f64,
        m.bilateral_active() as f64,
    ];
    for i in 0..n {
        let r = m.row(i).unwrap();
        let b = |x: bool| f64::from(u8::from(x));
        out.extend([
            b(r.is_valid()),
            b(r.is_disabled()),
            b(r.is_redundant()),
            b(r.is_broken()),
            b(r.is_active()),
            f64::from(r.mode().code()),
            r.compliance(),
        ]);
    }
    for k in 0..=n {
        out.push(m.active_row(k).map_or(-1., |i| i as f64));
    }
    out
}

fn sequence() -> Vec<Vec<f64>> {
    let mut rows = Vec::new();
    let mut m = LinkMask::lf();
    rows.push(emit(0, -1., &m));
    assert!(m.set_lock_mask([true, true, true, false, true, true, false]));
    rows.push(emit(1, -1., &m));
    for i in 0..7 {
        m.row_mut(i).unwrap().set_valid(true);
    }
    rows.push(emit(2, -1., &m));
    m.row_mut(2).unwrap().set_mode(ConstraintMode::Unilateral);
    m.row_mut(3).unwrap().set_mode(ConstraintMode::Friction);
    assert!(m.row_mut(5).unwrap().set_compliance(1e-6));
    rows.push(emit(3, -1., &m));
    let n = m.set_all_disabled(true) as f64;
    rows.push(emit(4, n, &m));
    let n = m.set_all_disabled(true) as f64;
    rows.push(emit(5, n, &m));
    m.set_all_disabled(false);
    let n = m.set_all_broken(true) as f64;
    rows.push(emit(6, n, &m));
    m.set_all_broken(false);
    m.row_mut(1).unwrap().set_redundant(true);
    m.row_mut(0).unwrap().set_active(false);
    rows.push(emit(7, -1., &m));
    let mut c = LinkMask::default();
    c.copy_from(&m);
    for i in 0..c.len() {
        let active = m.row(i).unwrap().is_active();
        assert_eq!(c.row(i).unwrap().is_active(), active, "row {i}");
        c.row_mut(i).unwrap().set_active(active);
    }
    rows.push(emit(8, f64::from(u8::from(c.is_equal(&m))), &c));
    c.row_mut(1).unwrap().set_broken(true);
    rows.push(emit(9, f64::from(u8::from(c.is_equal(&m))), &c));
    c.row_mut(1).unwrap().set_broken(false);
    assert!(c.row_mut(2).unwrap().set_compliance(2e-6));
    rows.push(emit(10, f64::from(u8::from(c.is_equal(&m))), &c));
    assert!(m.set_len(7));
    rows.push(emit(11, -1., &m));
    assert!(m.set_len(3));
    rows.push(emit(12, -1., &m));
    let mut extra = ConstraintFlags::default();
    extra.set_valid(true);
    extra.set_mode(ConstraintMode::Unilateral);
    assert!(m.add(extra));
    rows.push(emit(13, -1., &m));
    let mut d = LinkMask::new(2).unwrap();
    d.row_mut(0).unwrap().set_valid(true);
    rows.push(emit(14, -1., &d));
    rows
}

fn table() -> Vec<Vec<f64>> {
    include_str!("core-link-mask.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[test]
fn mask_sequence_matches_cpp() {
    let expected = table();
    assert_eq!(expected.len(), 15);
    let actual = sequence();
    // The copy equals its source: IsEqual is 1 after the copy.
    assert_eq!(actual[8][1], 1.);
    assert_eq!(actual, expected);
}
