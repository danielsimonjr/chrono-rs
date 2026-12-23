//! ChVariablesBodyOwnMass, ChVariablesBodySharedMass with ChSharedMassBody, ChVariablesNode and ChVariablesShaft against
//! solver-variable-kinds.sh: the getters, the four mass products, the paste into a sparse matrix, the assignment and the
//! JSON archives. The products are closed-form: the replay must agree to 1 ulp of each value (relative 2.3e-16, the
//! values reach 7e31 for the zero mass of case 2).
use chrono_rs::{
    sparsity::SparseMatrix,
    variables::{canonical_archive, BodyMass, Matrix3, SharedBodyMass, Variables},
};
use std::{cell::Cell, rc::Rc};

const ARCHIVES: [(usize, &str); 6] = [
    (0, include_str!("solver-variable-kinds-0.json")),
    (1, include_str!("solver-variable-kinds-1.json")),
    (5, include_str!("solver-variable-kinds-5.json")),
    (6, include_str!("solver-variable-kinds-6.json")),
    (8, include_str!("solver-variable-kinds-8.json")),
    (11, include_str!("solver-variable-kinds-11.json")),
];

fn inertia(s: f64) -> Matrix3 {
    [[2. * s, 0.3, -0.1], [0.3, 3. * s, 0.2], [-0.1, 0.2, 4. * s]]
}

/// The products of solver-variable-kinds.sh for one block.
fn products(v: &Variables, out: &mut Vec<f64>) {
    let n = v.dof();
    let x: Vec<f64> = (0..n).map(|i| 0.3 * i as f64 - 0.7).collect();
    let mut r: Vec<f64> = (0..n).map(|i| 0.1 * i as f64).collect();
    let big: Vec<f64> = (0..10)
        .map(|k| k as f64)
        .map(|k| 0.05 * k * k - 0.4 * k + 1.)
        .collect();
    let g: Vec<f64> = (0..10).map(|k| 0.2 - 0.03 * k as f64).collect();
    let ca = -1.75;
    out.extend(v.inverse_times(&x).unwrap());
    v.add_mass_times(&mut r, &x).unwrap();
    out.extend(&r);
    let mut h = g.clone();
    v.add_mass_times_into(&mut h, &big, ca).unwrap();
    out.extend(&h);
    let mut h = g.clone();
    v.add_mass_diagonal_into(&mut h, ca).unwrap();
    out.extend(&h);
    let mut m = SparseMatrix::new(12, 12, false).unwrap();
    v.paste_mass_into(&mut m, 1, 2, ca).unwrap();
    let mut entries: Vec<_> = m.entries().map(|(i, j, x, _)| (i, j, x)).collect();
    entries.sort_by_key(|&(i, j, _)| (i, j));
    out.push(entries.len() as f64);
    for (i, j, x) in entries {
        out.extend([i as f64, j as f64, x]);
    }
}

fn body(id: usize, kind: usize, v: &Variables) -> Vec<f64> {
    let mut out = vec![
        id as f64,
        kind as f64,
        v.dof() as f64,
        v.offset() as f64,
        v.body_mass().unwrap(),
    ];
    out.extend(v.body_inertia().unwrap().concat());
    out.extend(v.body_inverse_inertia().unwrap().concat());
    products(v, &mut out);
    out
}

fn head(id: usize, kind: usize, v: &Variables, getters: &[f64]) -> Vec<f64> {
    let mut out = vec![id as f64, kind as f64, v.dof() as f64, v.offset() as f64];
    out.extend(getters);
    products(v, &mut out);
    out
}

/// The blocks of the C++ cases, in order, with the shared record of cases 4 to 6.
fn cases() -> (Vec<Vec<f64>>, Vec<(usize, Variables)>, SharedBodyMass) {
    let mut rows = vec![];
    let mut blocks = vec![];
    let v = Variables::body();
    rows.push(body(0, 0, &v));
    blocks.push((0, v));
    let mut w = Variables::body();
    w.set_body_mass(2.5).unwrap();
    w.set_body_inertia(inertia(1.)).unwrap();
    w.set_offset(2);
    w.set_disabled(true);
    rows.push(body(1, 0, &w));
    let mut z = Variables::body();
    z.set_body_mass(0.).unwrap();
    z.set_offset(1);
    rows.push(body(2, 0, &z));
    let mut a = Variables::body();
    a.assign_from(&w, false).unwrap();
    rows.push(body(3, 0, &a));
    blocks.push((1, w));

    let mut record = BodyMass::default();
    record.set_mass(3.).unwrap();
    record.set_inertia(inertia(2.)).unwrap();
    let shared: SharedBodyMass = Rc::new(Cell::new(record));
    let (mut a, mut b) = (Variables::shared_body(), Variables::shared_body());
    a.set_shared_mass(shared.clone()).unwrap();
    b.set_shared_mass(shared.clone()).unwrap();
    b.set_offset(4);
    rows.push(body(4, 1, &a));
    rows.push(body(5, 1, &b));
    let mut edit = shared.get();
    edit.set_mass(5.).unwrap();
    edit.set_inertia(inertia(0.5)).unwrap();
    shared.set(edit);
    rows.push(body(6, 1, &a));
    // Both blocks read the record through their handles.
    let record = b.shared_mass().unwrap().get();
    assert_eq!(Some(record.inverse_inertia()), b.body_inverse_inertia());
    assert_eq!(record.inverse_mass(), 1. / record.mass());
    blocks.push((5, b));

    let v = Variables::node();
    rows.push(head(7, 2, &v, &[v.node_mass().unwrap()]));
    let mut w = Variables::node();
    w.set_node_mass(1.5).unwrap();
    w.set_offset(3);
    rows.push(head(8, 2, &w, &[w.node_mass().unwrap()]));
    let mut a = Variables::node();
    a.assign_from(&w, false).unwrap();
    rows.push(head(9, 2, &a, &[a.node_mass().unwrap()]));
    blocks.push((8, w));

    let shaft = |v: &Variables| {
        [
            v.shaft_inertia().unwrap(),
            v.shaft_inverse_inertia().unwrap(),
        ]
    };
    let v = Variables::shaft();
    rows.push(head(10, 3, &v, &shaft(&v)));
    let mut w = Variables::shaft();
    w.set_shaft_inertia(0.4).unwrap();
    w.set_offset(5);
    rows.push(head(11, 3, &w, &shaft(&w)));
    // C++ assignment keeps the inverse inertia of the target: compiled_quirks reproduces it.
    let mut a = Variables::shaft();
    a.assign_from(&w, true).unwrap();
    rows.push(head(12, 3, &a, &shaft(&a)));
    blocks.push((11, w));
    (rows, blocks, shared)
}

#[test]
fn kinds_match_the_cpp_products() {
    let table: Vec<Vec<f64>> = include_str!("solver-variable-kinds.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let (rows, _, _) = cases();
    assert_eq!(table.len(), 13);
    let mut worst = 0_f64;
    for (expected, actual) in table.iter().zip(&rows) {
        assert_eq!(expected.len(), actual.len(), "case {}", expected[0]);
        for (k, (e, a)) in expected.iter().zip(actual).enumerate() {
            let error = (e - a).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(
                error <= f64::EPSILON,
                "case {} column {k}: {a} and {e}",
                expected[0]
            );
        }
    }
    println!("largest relative error {worst:e}");
}

#[test]
fn archives_match_cpp_and_read_back() {
    let (_, blocks, shared) = cases();
    for (id, text) in ARCHIVES {
        if id == 6 {
            // ChSharedMassBody writes its mass only.
            assert_eq!(shared.get().archive_json("shared"), canonical_archive(text));
            let mut record = BodyMass::default();
            record.read_archive(text, "shared").unwrap();
            assert_eq!(record.mass(), 5.);
            assert_eq!(record.inertia(), BodyMass::default().inertia());
            continue;
        }
        let v = &blocks.iter().find(|(i, _)| *i == id).unwrap().1;
        assert_eq!(v.archive_json(), canonical_archive(text), "case {id}");
        let mut fresh = match id {
            0 | 1 => Variables::body(),
            5 => Variables::shared_body(),
            8 => Variables::node(),
            _ => Variables::shaft(),
        };
        fresh.read_archive(text).unwrap();
        assert_eq!(fresh.archive_json(), v.archive_json(), "case {id}");
        if id == 5 {
            // C++ allocates a new ChSharedMassBody for the pointer: the archived mass and a unit inertia.
            assert_eq!(fresh.body_mass(), v.body_mass());
            assert_eq!(fresh.body_inertia(), BodyMass::default().inertia().into());
        } else {
            assert_eq!(fresh.mass(), v.mass());
        }
        assert_eq!(fresh.offset(), v.offset());
    }
}

#[test]
fn refused_inputs_leave_the_block() {
    let mut v = Variables::body();
    v.set_body_inertia(inertia(1.)).unwrap();
    let before = v.clone();
    // A singular inertia, nonfinite values, setters of other kinds and archives of other classes.
    assert!(v
        .set_body_inertia([[1., 2., 3.], [2., 4., 6.], [0., 0., 1.]])
        .is_err());
    assert!(v
        .set_body_inertia([[f64::NAN, 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        .is_err());
    assert!(v.set_body_mass(f64::INFINITY).is_err());
    assert!(v.set_node_mass(2.).is_err());
    assert!(v.set_shaft_inertia(2.).is_err());
    assert!(v.set_shaft_index(Some(1)).is_err());
    assert!(v.set_mass(&[1.; 36]).is_err());
    assert!(v.set_inverse_mass(&[1.; 36]).is_err());
    assert!(v.read_archive(ARCHIVES[4].1).is_err());
    assert!(v.read_archive(&"x".repeat(5000)).is_err());
    assert!(v.assign_from(&Variables::node(), false).is_err());
    let mut small = SparseMatrix::new(6, 6, false).unwrap();
    assert!(v.paste_mass_into(&mut small, 1, 0, 1.).is_err());
    assert_eq!(small.entries().len(), 0);
    assert_eq!(v, before);
    v.paste_mass_into(&mut small, 0, 0, 1.).unwrap();
    assert_eq!(small.entries().len(), 12);

    let mut node = Variables::node();
    assert!(node.set_node_mass(f64::NAN).is_err());
    node.set_node_mass(0.).unwrap();
    assert!(node.inverse_times(&[1., 0., 0.]).is_err());
    node.set_user_data(Some(7)).unwrap();
    assert_eq!(node.user_data(), Some(7));
    let mut shaft = Variables::shaft();
    assert!(shaft.set_shaft_inertia(0.).is_err());
    assert!(shaft.set_user_data(Some(1)).is_err());
    shaft.set_shaft_index(Some(3)).unwrap();
    assert_eq!(shaft.shaft_index(), Some(3));
    assert_eq!(shaft.shaft_inverse_inertia(), Some(1.));
    // Without compiled_quirks the assignment copies the inverse inertia too.
    let mut source = Variables::shaft();
    source.set_shaft_inertia(0.4).unwrap();
    shaft.assign_from(&source, false).unwrap();
    assert_eq!(shaft.shaft_inverse_inertia(), Some(2.5));
    assert_eq!(shaft.shaft_index(), None);

    let mut lone = Variables::shared_body();
    assert!(lone.inverse_times(&[0.; 6]).is_err());
    assert!(lone.body_mass().is_none() && lone.shared_mass().is_none() && lone.mass().is_empty());
    assert!(lone.archive_json().is_none());
    let mut record = BodyMass::default();
    assert!(record.set_mass(0.).is_err() && record.set_inertia([[0.; 3]; 3]).is_err());
    assert!(record.read_archive(ARCHIVES[0].1, "shared").is_err());
    assert_eq!(record, BodyMass::default());
    lone.set_shared_mass(Rc::new(Cell::new(record))).unwrap();
    lone.set_user_data(Some(9)).unwrap();
    assert_eq!(lone.body_mass(), Some(1.));
    assert_eq!(Variables::default().class_name(), "ChVariablesGeneric");
    assert_eq!(lone.class_name(), "ChVariablesBodySharedMass");
}
