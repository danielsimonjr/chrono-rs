//! Replays field-scalar-link.csv: the constraint terms of ChLinkField and
//! ChLinkFieldField of src/chrono/fea/multiphysics on a temperature and a
//! scalar field, and their exchange with the solver, through
//! `chrono_rs::field::scalar_link`.
//!
//! Tolerance: exact, since each value is a sum of a few products in the
//! order of the class; 1e-14 relative for those of a sine offset.
use chrono_rs::field::node_field::{Error, FieldKind, NodeField};
use chrono_rs::field::scalar_link::ScalarFieldLink;
use chrono_rs::field::thermal_model::TemperatureLink;
use chrono_rs::function_law::SineFunction;

const OFFSET: f64 = 0.375;
const RATE: f64 = -1.25;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-scalar-link.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn field(kind: FieldKind) -> NodeField {
    let mut f = NodeField::new(kind).unwrap();
    for (n, x, v) in [(0, 1.5, 2.25), (1, -0.75, 0.5)] {
        f.add_node(n).unwrap();
        let d = f.node_data_mut(n).unwrap();
        d.set_state(&[x]).unwrap();
        d.set_state_dt(&[v]).unwrap();
    }
    f
}

fn node() -> TemperatureLink {
    TemperatureLink::Node {
        node: 0,
        offset: OFFSET,
        rate: RATE,
    }
}

fn pair() -> TemperatureLink {
    TemperatureLink::Pair {
        a: 0,
        b: 1,
        offset: OFFSET,
        rate: RATE,
    }
}

fn state(l: &mut ScalarFieldLink, fields: [&NodeField; 2], quirks: bool) -> Vec<f64> {
    l.update(0.7).unwrap();
    let mut out = vec![l.time(), l.constraint_violation(fields, quirks).unwrap()];
    for clamp in [None, Some(0.125)] {
        let mut qc = [1., 2., 3.];
        l.load_constraint_c(fields, 1, &mut qc, 3., 5., clamp, quirks)
            .unwrap();
        out.extend(qc);
    }
    let mut qc = [1., 2., 3.];
    l.load_constraint_ct(fields, 1, &mut qc, 3., 5.).unwrap();
    out.extend(qc);
    l.bi_load_ct(9.).unwrap();
    l.bi_reset();
    out.push(l.right_hand_side());
    l.bi_load_c(fields, 2., quirks).unwrap();
    out.push(l.right_hand_side());
    l.bi_load_ct(3.).unwrap();
    out.push(l.right_hand_side());
    for f in [l.frame1_abs(), l.frame2_abs()] {
        let (p, q) = (f.position, f.rotation);
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    out
}

#[test]
fn scalar_links_match_the_classes() {
    let fields = [field(FieldKind::Temperature), field(FieldKind::Scalar)];
    let rows = rows();
    assert_eq!(rows.len(), 12);
    for row in rows.iter().filter(|r| r[0] < 10.) {
        let on = [&fields[row[1] as usize - 1], &fields[row[2] as usize - 1]];
        let link = if row[0] == 1. { node() } else { pair() };
        let mut l = ScalarFieldLink::new(link, on).unwrap();
        let got = state(&mut l, on, true);
        assert_eq!(got, row[3..row.len() - 3], "{:?}", &row[..3]);
        // The compiled archive writes no character and reads nothing: the
        // other link keeps its reaction -8. Here the offset and the reaction
        // come back.
        assert_eq!(row[row.len() - 3..row.len() - 1], [0., -8.]);
        l.set_reaction(0.625).unwrap();
        // GetReactionOnNode of one node has the opposite sign of the pair.
        assert_eq!(l.reaction_on_node(true), row[row.len() - 1]);
        // The documented value is what Cqᵀ L adds to the node.
        assert_eq!(l.reaction_on_node(false), 0.625);
        assert_eq!(l.archive_out(), [OFFSET, RATE, 0.625]);
        let plain = match link {
            TemperatureLink::Node { .. } => TemperatureLink::Node {
                node: 0,
                offset: 0.,
                rate: 0.,
            },
            TemperatureLink::Pair { .. } => TemperatureLink::Pair {
                a: 0,
                b: 1,
                offset: 0.,
                rate: 0.,
            },
        };
        let mut other = ScalarFieldLink::new(plain, on).unwrap();
        other.set_reaction(-8.).unwrap();
        other.archive_in(&l.archive_out()).unwrap();
        assert_eq!((other.link(), other.reaction()), (link, 0.625));
    }
}

/// The rows of the solver exchange: a sine offset, IntLoadResidual_CqL before
/// and after LoadConstraintJacobians and with node 0 fixed, the reactions and
/// the descriptor. The compiled copy keeps the offset and the reaction but
/// neither node nor field.
#[test]
fn solver_exchange_matches_the_classes() {
    let mut fields = [field(FieldKind::Temperature), field(FieldKind::Scalar)];
    for f in &mut fields {
        f.node_data_mut(0).unwrap().set_offset_vel_level(2);
        f.node_data_mut(1).unwrap().set_offset_vel_level(1);
    }
    let mut fixed = fields.clone();
    for f in &mut fixed {
        f.node_data_mut(0).unwrap().set_fixed(true);
    }
    let sine = SineFunction::new(0.5, 1.5, 0.25, 0.125).unwrap();
    let mut worst = 0f64;
    let rows = rows();
    for row in rows.iter().filter(|r| r[0] > 10.) {
        let on = |f: &[NodeField; 2]| {
            [
                f[row[1] as usize - 1].clone(),
                f[row[2] as usize - 1].clone(),
            ]
        };
        let (on, held) = (on(&fields), on(&fixed));
        let (on, held) = ([&on[0], &on[1]], [&held[0], &held[1]]);
        let mut l = ScalarFieldLink::new(if row[0] == 11. { node() } else { pair() }, on).unwrap();
        let mut got = vec![
            l.num_affected_coords() as f64,
            ScalarFieldLink::NUM_CONSTRAINTS_BILATERAL as f64,
        ];
        l.update_function(0.7, &sine).unwrap();
        got.push(l.constraint_violation(on, true).unwrap());
        let (mut c, mut ct) = ([0.], [0.]);
        l.load_constraint_c(on, 0, &mut c, 3., 5., None, true)
            .unwrap();
        l.load_constraint_ct(on, 0, &mut ct, 3., 5.).unwrap();
        got.extend([c[0], ct[0]]);
        for step in 0..3 {
            if step == 1 {
                l.load_constraint_jacobians();
            }
            let mut r = [1., 2., 3., 4.];
            l.load_residual_cql(
                if step == 2 { held } else { on },
                1,
                &mut r,
                &[9., 0.75],
                2.,
            )
            .unwrap();
            got.extend(r);
        }
        let mut g = [7.; 2];
        l.state_scatter_reactions(1, &[9., -1.5]).unwrap();
        l.state_gather_reactions(1, &mut g).unwrap();
        got.extend(g);
        l.to_descriptor(1, &[9., 0.5], &[8., 0.25]).unwrap();
        let mut g = [7.; 2];
        l.from_descriptor(1, &mut g).unwrap();
        got.extend([g[1], l.right_hand_side(), g[0], g[1]]);
        l.fetch_react(3.).unwrap();
        got.extend([l.reaction(), -l.reaction(), l.reaction_on_node(true)]);
        got.push(l.reaction_on_node2().unwrap_or(0.));
        let copy = &row[row.len() - 4..];
        assert_eq!(copy[..2], [1., 0.]);
        assert_eq!(l.reaction(), copy[3]);
        got.push(sine.sample(0.7)[0]);
        let want: Vec<f64> = row[3..row.len() - 4]
            .iter()
            .chain(&copy[2..3])
            .copied()
            .collect();
        assert_eq!(got.len(), want.len());
        for (i, (g, w)) in got.iter().zip(want).enumerate() {
            // The sine is not exact; all other values are.
            let e = (g - w).abs() / w.abs().max(1.);
            let sine = [2, 3, 4, got.len() - 1].contains(&i);
            assert!(
                e <= if sine { 1e-14 } else { 0. },
                "{:?}[{i}]: {g} instead of {w}",
                &row[..3]
            );
            worst = worst.max(e);
        }
    }
    println!("largest relative error {worst:e}");
}

/// The documented results: IntLoadConstraint_C clamps on one node too, and the
/// violation of a pair is the one its IntLoadConstraint_C loads.
#[test]
fn documented_loads_clamp_and_agree_with_the_violation() {
    let t = field(FieldKind::Temperature);
    let on = [&t, &t];
    for link in [node(), pair()] {
        let mut l = ScalarFieldLink::new(link, on).unwrap();
        l.update(0.7).unwrap();
        let mut qc = [0.];
        l.load_constraint_c(on, 0, &mut qc, 3., 5., Some(0.125), false)
            .unwrap();
        assert_eq!(qc, [0.125]);
        let mut qc = [0.];
        l.load_constraint_c(on, 0, &mut qc, 3., 1., None, false)
            .unwrap();
        assert_eq!(l.constraint_violation(on, false).unwrap(), qc[0]);
        l.bi_load_c(on, 2., false).unwrap();
        assert_eq!(l.right_hand_side(), 2. * qc[0]);
    }
}

#[test]
fn scalar_links_reject_bad_input() {
    let t = field(FieldKind::Temperature);
    let d = field(FieldKind::Scalar);
    let empty = NodeField::new(FieldKind::Scalar).unwrap();
    let mut wide = NodeField::new(FieldKind::Vector).unwrap();
    wide.add_node(0).unwrap();
    assert_eq!(
        ScalarFieldLink::new(node(), [&empty, &t]),
        Err(Error::UnknownNode)
    );
    assert_eq!(
        ScalarFieldLink::new(node(), [&wide, &t]),
        Err(Error::WrongKind)
    );
    let own = |offset| TemperatureLink::Pair {
        a: 0,
        b: 0,
        offset,
        rate: 0.,
    };
    assert_eq!(
        ScalarFieldLink::new(own(0.), [&t, &t]),
        Err(Error::InvalidInput)
    );
    // One node in two fields is a pair.
    assert!(ScalarFieldLink::new(own(0.), [&t, &d]).is_ok());
    assert_eq!(
        ScalarFieldLink::new(own(f64::NAN), [&t, &d]),
        Err(Error::InvalidInput)
    );
    let mut l = ScalarFieldLink::new(node(), [&t, &t]).unwrap();
    let before = l;
    assert!(l.update(f64::INFINITY).is_err());
    assert!(l.set_reaction(f64::NAN).is_err());
    assert!(l.archive_in(&[1., 2.]).is_err());
    assert!(l.archive_in(&[1., f64::NAN, 2.]).is_err());
    assert!(l.bi_load_c([&empty, &t], 1., false).is_err());
    let on = [&t, &t];
    assert!(l.bi_load_c(on, f64::NAN, false).is_err());
    assert!(l.bi_load_c(on, f64::MAX, false).is_err());
    assert!(l.bi_load_ct(f64::INFINITY).is_err());
    assert!(l.update_offset(f64::NAN, 0., 0.).is_err());
    assert!(l.update_offset(0., f64::NAN, 0.).is_err());
    assert!(l.update_function(1., &|x: f64| 1. / (x - 1.)).is_err());
    assert_eq!(l.to_descriptor(1, &[1.], &[1., 1.]), Err(Error::OutOfRange));
    assert_eq!(
        l.to_descriptor(0, &[f64::NAN], &[1.]),
        Err(Error::InvalidInput)
    );
    assert!(l.fetch_react(f64::NAN).is_err());
    assert_eq!(l.state_scatter_reactions(1, &[1.]), Err(Error::OutOfRange));
    assert_eq!(l, before);
    let mut qc = [1.];
    for c in [f64::NAN, f64::MAX] {
        let load = l.load_constraint_c(on, 0, &mut qc, c, c, None, false);
        assert_eq!(load, Err(Error::InvalidInput));
        let load = l.load_constraint_ct(on, 0, &mut qc, c, c * 2.);
        assert_eq!(load, Err(Error::InvalidInput));
    }
    // Residuals: a node without an offset, a short R or L, a result that is
    // not finite on the second node of a pair.
    let mut r = [1., 2.];
    let cql = |l: &ScalarFieldLink, on, r: &mut [f64], c| l.load_residual_cql(on, 0, r, &[2.], c);
    l.load_constraint_jacobians();
    assert_eq!(cql(&l, on, &mut r, 1.), Err(Error::OutOfRange));
    let mut placed = t.clone();
    placed.setup();
    let two = [&placed, &placed];
    assert_eq!(
        l.load_residual_cql(two, 1, &mut r, &[2.], 1.),
        Err(Error::OutOfRange)
    );
    let mut p = ScalarFieldLink::new(pair(), two).unwrap();
    p.load_constraint_jacobians();
    assert_eq!(cql(&p, two, &mut r[..1], 1.), Err(Error::OutOfRange));
    assert_eq!(cql(&p, two, &mut r, f64::MAX), Err(Error::InvalidInput));
    assert_eq!(r, [1., 2.]);
    cql(&p, two, &mut r, 1.).unwrap();
    assert_eq!(r, [3., 0.]);
    assert_eq!(l.state_gather_reactions(2, &mut r), Err(Error::OutOfRange));
    assert_eq!(l.from_descriptor(2, &mut r), Err(Error::OutOfRange));
    assert_eq!(r, [3., 0.]);
    assert_eq!(
        l.load_constraint_c(on, 1, &mut qc, 1., 1., None, false),
        Err(Error::OutOfRange)
    );
    assert_eq!(
        l.load_constraint_c(on, 0, &mut qc, 1., 1., Some(-1.), false),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        l.load_constraint_ct(on, 1, &mut qc, 1., 1.),
        Err(Error::OutOfRange)
    );
    assert_eq!(qc, [1.]);
}
