//! ChConstraintNgeneric, ChConstraintTwoGeneric, ChConstraintThreeGeneric, ChConstraintTwoBodies,
//! ChConstraintThreeBBShaft, ChConstraintTwoGenericBoxed, ChConstraintTwoTuples with the tuple templates and the contact
//! and rolling rows against solver-constraint-rows.sh: UpdateAuxiliary, the Jacobian products, IncrementState, the
//! pastes, Project, Violation, the cone projections, the defaults, assignment and the archives.
//! The products are closed-form sums of a few terms: each value must agree within 1e-14 relative to max(1, |value|).
//! Projections, flags, counts and paste coordinates must agree exactly.
use chrono_rs::{
    descriptor::ConstraintMode,
    solver::{project_rows, ConstraintClass, ConstraintRow},
    sparsity::SparseMatrix,
    variables::{canonical_archive, Variables},
};

const TOLERANCE: f64 = 1e-14;
const N: usize = 27;
const CSV: &str = include_str!("solver-constraint-rows.csv");
const ARCHIVES: [&str; 11] = [
    include_str!("solver-constraint-rows-0.json"),
    include_str!("solver-constraint-rows-1.json"),
    include_str!("solver-constraint-rows-2.json"),
    include_str!("solver-constraint-rows-3.json"),
    include_str!("solver-constraint-rows-4.json"),
    include_str!("solver-constraint-rows-5.json"),
    include_str!("solver-constraint-rows-6.json"),
    include_str!("solver-constraint-rows-7.json"),
    include_str!("solver-constraint-rows-8.json"),
    include_str!("solver-constraint-rows-9.json"),
    include_str!("solver-constraint-rows-10.json"),
];

fn lines(kind: u32) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] as u32 == kind)
        .collect()
}

/// The pool of solver-constraint-rows.sh with the C++ inverse of the dense block.
fn pool() -> Vec<Variables> {
    let inverse = &lines(0)[0][1..];
    let mut g = Variables::dense(3).unwrap();
    g.set_mass(&[4., 1., 0.5, 1., 3., 0.2, 0.5, 0.2, 2.])
        .unwrap();
    g.set_inverse_mass(inverse).unwrap();
    let mut b1 = Variables::body();
    b1.set_body_mass(2.5).unwrap();
    b1.set_body_inertia([[0.3, 0.01, 0.02], [0.01, 0.4, 0.03], [0.02, 0.03, 0.5]])
        .unwrap();
    let mut b2 = Variables::body();
    b2.set_body_mass(1.5).unwrap();
    b2.set_body_inertia([[0.2, -0.02, 0.], [-0.02, 0.25, 0.01], [0., 0.01, 0.3]])
        .unwrap();
    let mut sh = Variables::shaft();
    sh.set_shaft_inertia(0.8).unwrap();
    let mut nd = Variables::node();
    nd.set_node_mass(3.).unwrap();
    let mut dg = Variables::diagonal(2).unwrap();
    dg.set_mass(&[1.5, 0.7]).unwrap();
    let mut b6 = Variables::body();
    b6.set_body_mass(4.).unwrap();
    b6.set_disabled(true);
    let mut pool = vec![g, b1, b2, sh, nd, dg, b6];
    let mut offset = 0;
    for v in &mut pool {
        v.set_offset(offset);
        offset += v.dof() as u32;
    }
    pool
}

fn reset_states(pool: &mut [Variables]) {
    for v in pool {
        let start = v.offset() as usize;
        let q: Vec<f64> = (start..start + v.dof())
            .map(|i| 0.1 * ((7 * i) % 11) as f64 - 0.45)
            .collect();
        v.set_state(&q).unwrap();
    }
}

/// The rows of solver-constraint-rows.sh, in order.
fn rows(pool: &[Variables]) -> Vec<ConstraintRow> {
    use ConstraintClass::*;
    let generic = |class, blocks: &[usize]| {
        let blocks: Vec<_> = blocks.iter().map(|&i| Some(i)).collect();
        ConstraintRow::with_variables(class, &blocks, pool).unwrap()
    };
    let tuples = |class, a: &[usize], b: &[usize]| {
        let mut row = ConstraintRow::new(class);
        row.set_tuples(a, b, pool).unwrap();
        row
    };
    let mut boxed = generic(TwoGenericBoxed, &[4, 5]);
    boxed.set_boxed_min_max(-0.3, 0.2).unwrap();
    vec![
        generic(Ngeneric, &[0, 1, 3, 4, 5, 6]),
        generic(TwoGeneric, &[0, 5]),
        generic(ThreeGeneric, &[1, 3, 4]),
        generic(TwoBodies, &[1, 6]),
        generic(ThreeBBShaft, &[1, 2, 3]),
        boxed,
        tuples(TwoTuples, &[2], &[4, 3]),
        tuples(ContactNormal, &[1], &[0, 4, 5]),
        tuples(ContactTangential, &[1, 2], &[3]),
        tuples(RollingNormal, &[0], &[6]),
        tuples(RollingTangential, &[2, 3, 5], &[4]),
    ]
}

fn entries(m: &SparseMatrix, out: &mut Vec<f64>) {
    let mut e: Vec<_> = m.entries().map(|(i, j, x, _)| (i, j, x)).collect();
    e.sort_by_key(|&(i, j, _)| (i, j));
    out.push(e.len() as f64);
    for (i, j, x) in e {
        out.extend([i as f64, j as f64, x]);
    }
}

/// The values of a line 1 of solver-constraint-rows.sh for row `c`.
fn run(row: &mut ConstraintRow, c: usize, pool: &mut [Variables]) -> Vec<f64> {
    let cf = c as f64;
    for p in 0..row.variables().len() {
        let n = row.jacobian(p).unwrap().len();
        let cq: Vec<f64> = (0..n)
            .map(|j| (1.3 * cf + 0.7 * p as f64 + 0.31 * j as f64).cos())
            .collect();
        row.set_jacobian(p, &cq).unwrap();
    }
    row.set_right_hand_side(0.05 * cf - 0.1).unwrap();
    row.set_lagrange_multiplier(0.3 - 0.11 * cf).unwrap();
    if c % 2 == 1 {
        assert!(row.flags_mut().set_compliance(1e-3 * (cf + 1.)));
    }
    reset_states(pool);
    row.update_auxiliary(pool).unwrap();
    let mut out = vec![1., cf, row.class().code() as f64, row.schur_complement()];
    out.push(row.jacobian_times_state(pool).unwrap());
    out.push(row.compute_residual(pool).unwrap());
    assert_eq!(row.residual(), out[5]);
    let x: Vec<f64> = (0..N).map(|i| 0.02 * i as f64 - 0.2).collect();
    out.push(row.add_jacobian_times_vector_into(0.25, &x, pool).unwrap());
    for p in 0..row.variables().len() {
        out.extend(row.eq(p).unwrap());
    }
    let mut r: Vec<f64> = (0..N).map(|i| 0.01 * i as f64).collect();
    row.add_jacobian_transposed_times_scalar_into(&mut r, -1.3, pool)
        .unwrap();
    out.extend(&r);
    row.increment_state(pool, 0.4).unwrap();
    for v in pool.iter() {
        out.extend(v.state());
    }
    let mut m = SparseMatrix::new(8, 32, false).unwrap();
    let mut mt = SparseMatrix::new(32, 8, false).unwrap();
    row.paste_jacobian_into(&mut m, 2, 3, pool).unwrap();
    row.paste_jacobian_transposed_into(&mut mt, 3, 2, pool)
        .unwrap();
    entries(&m, &mut out);
    entries(&mt, &mut out);
    out
}

fn close(ours: &[f64], theirs: &[f64], what: &str) -> f64 {
    assert_eq!(ours.len(), theirs.len(), "{what}: length");
    let mut worst = 0f64;
    for (k, (a, b)) in ours.iter().zip(theirs).enumerate() {
        let e = (a - b).abs() / b.abs().max(1.);
        assert!(e <= TOLERANCE, "{what}[{k}]: {a} vs {b}");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn rows_match_compiled_chrono() {
    let mut pool = pool();
    let mut rows = rows(&pool);
    let reference = lines(1);
    let modes = lines(2);
    let copies = lines(6);
    let mut worst = 0f64;
    let mut samples = 0;
    for (c, row) in rows.iter_mut().enumerate() {
        let ours = run(row, c, &mut pool);
        worst = worst.max(close(&ours, &reference[c], &format!("row {c}")));
        samples += ours.len();
        for line in modes.iter().filter(|l| l[1] as usize == c) {
            row.flags_mut()
                .set_mode(ConstraintMode::from_code(line[2] as u32).unwrap());
            row.set_lagrange_multiplier(line[3]).unwrap();
            row.project().unwrap();
            let got = [
                row.lagrange_multiplier(),
                row.violation(-0.2),
                row.violation(0.3),
            ];
            assert_eq!(got, line[4..7], "row {c} projection {line:?}");
            samples += 3;
        }
        let flags = row.flags_mut();
        flags.set_mode(ConstraintMode::Unilateral);
        flags.set_redundant(c % 3 == 0);
        flags.set_broken(c % 4 == 1);
        flags.set_disabled(c % 5 == 2);
        if let Some(line) = copies.iter().find(|l| l[1] as usize == c) {
            let mut copy = ConstraintRow::new(row.class());
            copy.assign_from(row, false).unwrap();
            let f = copy.flags();
            let got = [
                row.same_flags(&copy) as u8 as f64,
                f.is_valid() as u8 as f64,
                f.is_disabled() as u8 as f64,
                f.is_redundant() as u8 as f64,
                f.is_broken() as u8 as f64,
                f.is_active() as u8 as f64,
                f.mode().code() as f64,
            ];
            assert_eq!(got, line[2..], "row {c} assignment");
        }
        // Archives: the same text, and a record read back into a new row writes it again.
        let ours = row.archive_json().unwrap();
        assert_eq!(
            Some(ours.clone()),
            canonical_archive(ARCHIVES[c]),
            "row {c} archive"
        );
        let mut back = ConstraintRow::new(row.class());
        back.read_archive(ARCHIVES[c]).unwrap();
        assert_eq!(back.archive_json(), Some(ours));
        assert!(back.same_flags(row));
    }
    assert_eq!(copies.len(), 6);
    println!("{samples} values, largest relative error {worst:e}");
}

#[test]
fn cone_projections_match_compiled_chrono() {
    for line in lines(3) {
        let mut rows = vec![
            ConstraintRow::new(ConstraintClass::ContactNormal),
            ConstraintRow::new(ConstraintClass::ContactTangential),
            ConstraintRow::new(ConstraintClass::ContactTangential),
        ];
        rows[0].set_friction_cohesion(line[1], line[2]).unwrap();
        for k in 0..3 {
            rows[k].set_lagrange_multiplier(line[3 + k]).unwrap();
        }
        rows[0].set_links([Some(1), Some(2), None]).unwrap();
        assert_eq!(rows[0].links(), [Some(1), Some(2), None]);
        project_rows(&mut rows, 0).unwrap();
        let got: Vec<f64> = rows
            .iter()
            .map(ConstraintRow::lagrange_multiplier)
            .collect();
        assert_eq!(got, line[6..], "contact {line:?}");
    }
    for line in lines(4) {
        // Spinning row, its U and V rolling rows, the contact normal row.
        let mut rows = vec![
            ConstraintRow::new(ConstraintClass::RollingNormal),
            ConstraintRow::new(ConstraintClass::RollingTangential),
            ConstraintRow::new(ConstraintClass::RollingTangential),
            ConstraintRow::new(ConstraintClass::ContactNormal),
        ];
        rows[0].set_rolling_spinning(line[1], line[2]).unwrap();
        rows[3].set_lagrange_multiplier(line[3]).unwrap();
        rows[0].set_lagrange_multiplier(line[4]).unwrap();
        rows[1].set_lagrange_multiplier(line[5]).unwrap();
        rows[2].set_lagrange_multiplier(line[6]).unwrap();
        rows[0].set_links([Some(1), Some(2), Some(3)]).unwrap();
        assert_eq!(rows[0].links(), [Some(1), Some(2), Some(3)]);
        project_rows(&mut rows, 0).unwrap();
        let got = [3, 0, 1, 2].map(|k| rows[k].lagrange_multiplier());
        assert_eq!(got, line[7..], "rolling {line:?}");
    }
}

#[test]
fn defaults_match_compiled_chrono() {
    for line in lines(5) {
        let row = ConstraintRow::new(ConstraintClass::from_code(line[1] as u32).unwrap());
        let f = row.flags();
        let got = [
            f.mode().code() as f64,
            f.is_valid() as u8 as f64,
            f.is_active() as u8 as f64,
            row.is_linear() as u8 as f64,
        ];
        assert_eq!(got, line[2..6], "{}", row.class_name());
        if let Some([min, max]) = row.boxed_min_max() {
            assert_eq!([min, max], line[6..8]);
        } else {
            assert_eq!(line.len(), 6);
        }
    }
}

#[test]
fn compiled_quirks_of_tuple_assignment() {
    let pool = pool();
    let mut source = ConstraintRow::new(ConstraintClass::ContactNormal);
    source.set_tuples(&[1], &[2], &pool).unwrap();
    source.set_lagrange_multiplier(0.7).unwrap();
    source.flags_mut().set_mode(ConstraintMode::Unilateral);
    source.set_friction_cohesion(0.4, 0.1).unwrap();
    let mut documented = ConstraintRow::new(ConstraintClass::ContactNormal);
    documented.set_offset(5);
    documented.assign_from(&source, false).unwrap();
    assert_eq!(documented.lagrange_multiplier(), 0.7);
    assert!(documented.same_flags(&source));
    assert_eq!(documented.offset(), 5);
    let mut compiled = ConstraintRow::new(ConstraintClass::ContactNormal);
    compiled.assign_from(&source, true).unwrap();
    assert_eq!(compiled.lagrange_multiplier(), 0.);
    assert_eq!(compiled.flags().mode(), ConstraintMode::Friction);
    assert_eq!(compiled.friction_cohesion(), Some([0.4, 0.1]));
    assert_eq!(compiled.variables(), &[1, 2]);
    // Another class is refused.
    assert!(compiled
        .assign_from(&ConstraintRow::new(ConstraintClass::TwoTuples), false)
        .is_err());
}

#[test]
fn rejected_archives_leave_the_row_unchanged() {
    let mut row = ConstraintRow::new(ConstraintClass::TwoGenericBoxed);
    let before = row.archive_json();
    for text in [
        ARCHIVES[1],
        &ARCHIVES[5].replace("\"l_max\"\t: 0.2", "\"l_max\"\t: -0.5"),
        &ARCHIVES[5].replace("0.006", "-0.006"),
        &ARCHIVES[5].replace("UNILATERAL", "SIDEWAYS"),
        &ARCHIVES[5].replace(
            "\"_version_ChConstraintTwoGenericBoxed\"\t: 0",
            "\"_version_ChConstraintTwoGenericBoxed\"\t: 1",
        ),
        "{}",
    ] {
        assert!(row.read_archive(text).is_err(), "{text}");
        assert_eq!(row.archive_json(), before);
    }
}

#[test]
fn settings_are_stored_and_the_update_replaces_the_diagonal() {
    let pool = pool();
    let mut row = ConstraintRow::new(ConstraintClass::TwoGeneric);
    row.set_offset(7);
    row.set_schur_complement(3.5).unwrap();
    assert_eq!((row.offset(), row.schur_complement()), (7, 3.5));
    assert!(row.set_schur_complement(f64::NAN).is_err());
    row.set_variables(&[Some(1), Some(2)], &pool).unwrap();
    assert_eq!(row.variables(), &[1, 2]);
    row.set_jacobian(0, &vec![0.5; pool[1].dof()]).unwrap();
    assert!(row.jacobian(0).unwrap().iter().all(|&v| v == 0.5));
    row.update_auxiliary(&pool).unwrap();
    assert_ne!(row.schur_complement(), 3.5);
    assert_eq!(row.eq(0).unwrap().len(), pool[1].dof());
}
