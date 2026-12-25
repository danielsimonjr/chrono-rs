//! Replays field-scalar-link.csv: the constraint terms of ChLinkField and
//! ChLinkFieldField of src/chrono/fea/multiphysics on a temperature and a
//! scalar field, through `chrono_rs::field::scalar_link`.
//!
//! Tolerance: exact for all values (measured error 0): each is a sum of a
//! few products in the order of the class.
use chrono_rs::field::node_field::{Error, FieldKind, NodeField};
use chrono_rs::field::scalar_link::ScalarFieldLink;
use chrono_rs::field::thermal_model::TemperatureLink;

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
    l.bi_load_ct(9.);
    l.bi_reset();
    out.push(l.right_hand_side());
    l.bi_load_c(fields, 2., quirks).unwrap();
    out.push(l.right_hand_side());
    l.bi_load_ct(3.);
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
    assert_eq!(rows.len(), 6);
    for row in &rows {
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
    assert_eq!(l, before);
    let mut qc = [1.];
    let on = [&t, &t];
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
