//! Replays field-frame-link.csv: ChLinkFieldFrame of
//! src/chrono/fea/multiphysics through `chrono_rs::field::frame_link`, a
//! node of a displacement field joined to a body: Initialize, the
//! violation, the frames, the Jacobians through IntLoadResidual_CqL,
//! IntLoadConstraint_C with and without clamping, the reactions, the
//! descriptor exchange, the right-hand sides and the attachment setters.
//!
//! Tolerance, declared before the comparison: 1e-15 relative (absolute
//! below 1). The rotations are products of a few matrices or quaternions
//! in the order of the class.
use chrono_rs::field::frame_link::FieldFrameLink;
use chrono_rs::field::node_field::{Error, FieldKind, FieldNode, NodeField};
use chrono_rs::math::{Coordsys, Frame, Quat, Vec3};

const TOL: f64 = 1e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-frame-link.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn q(angle: f64, axis: Vec3) -> Quat {
    Quat::from_axis_angle(axis, angle)
}

fn field(pos: Vec3) -> NodeField {
    let mut f = NodeField::new(FieldKind::Displacement3D).unwrap();
    f.add_field_node(0, &FieldNode::new(Vec3::new(1., 2., 3.)))
        .unwrap();
    f.node_data_mut(0).unwrap().set_pos(pos).unwrap();
    f
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn q4(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

fn compare(what: &str, got: &[f64], want: &[f64]) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}: length");
    let mut worst = 0f64;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let e = (g - w).abs() / w.abs().max(1.);
        assert!(e <= TOL, "{what}[{i}]: {g} against {w}");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn frame_link_matches_the_class() {
    let rows = rows();
    let mut worst = 0f64;
    for case in [1., 2.] {
        let row = |kind: f64| rows.iter().find(|r| r[0] == kind && r[1] == case).unwrap();
        let mut f = field(Vec3::new(1.1, 2.2, 2.9));
        let body0 = Frame::new(Vec3::new(0.1, 0.2, 0.3), q(0.3, Vec3::new(0., 0., 1.)));
        let at = (case == 2.).then_some(Vec3::new(0.5, -1., 2.));
        let mut l = FieldFrameLink::new(&f, 0, body0, at).unwrap();
        assert_eq!(l.node(), 0);
        let mut got = vec![
            FieldFrameLink::NUM_AFFECTED_COORDS as f64,
            FieldFrameLink::NUM_CONSTRAINTS_BILATERAL as f64,
        ];
        got.extend(v3(l.attach_position()));
        got.extend(q4(l.attach_reference().rotation));
        f.node_data_mut(0)
            .unwrap()
            .set_pos(Vec3::new(1.3, 2.1, 2.7))
            .unwrap();
        let body = Frame::new(
            Vec3::new(0.2, 0.4, -0.3),
            q(0.4, Vec3::new(1., 2., 2.) / 3.),
        );
        got.extend(l.constraint_violation(&f, body).unwrap());
        let node_abs = l.frame_node_abs(body).unwrap();
        got.extend(v3(node_abs.position));
        got.extend(q4(node_abs.rotation));
        got.extend(v3(l.frame2_abs().position));
        got.extend(q4(l.frame2_abs().rotation));
        worst = worst.max(compare("initialize", &got, &row(0.)[2..]));

        l.load_constraint_jacobians(&f, body).unwrap();
        let lam = [0., 0.7, -1.1, 2.3];
        let mut r: Vec<f64> = (0..9).map(|i| 0.1 * i as f64).collect();
        l.load_residual_cql(0, 3, 1, &mut r, &lam, 0.5).unwrap();
        let mut got = r.clone();
        let mut qc = [1., 2., 3., 4.];
        l.load_constraint_c(&f, body, 1, &mut qc, 0.5, false, 0.1)
            .unwrap();
        got.extend(qc);
        let mut qc = [1., 2., 3., 4.];
        l.load_constraint_c(&f, body, 1, &mut qc, 0.5, true, 0.01)
            .unwrap();
        got.extend(qc);
        worst = worst.max(compare("residuals", &got, &row(1.)[2..]));

        let l3 = [0.7, -1.1, 2.3];
        l.state_scatter_reactions(0, &l3).unwrap();
        let mut got = Vec::new();
        got.extend(v3(l.reaction_on_node()));
        got.extend(v3(l.reaction_on_body()));
        // GetReaction1 and GetReaction2: the forces of the node and the body.
        got.extend(v3(l.reaction_on_node()));
        got.extend(v3(l.reaction_on_body()));
        let mut g = [0.; 5];
        l.state_gather_reactions(2, &mut g).unwrap();
        got.extend(g);
        l.to_descriptor(0, &l3, &[0.25, 0.5, 0.75]).unwrap();
        got.extend(l.right_hand_sides());
        let mut back = [0.; 3];
        l.from_descriptor(0, &mut back).unwrap();
        got.extend(back);
        l.bi_reset();
        got.extend(l.right_hand_sides());
        l.bi_load_c(&f, body, 2.).unwrap();
        got.extend(l.right_hand_sides());
        l.bi_load_ct(2.);
        got.extend(l.right_hand_sides());
        l.fetch_react(0.5).unwrap();
        got.extend(v3(l.reaction_on_node()));
        worst = worst.max(compare("reactions", &got, &row(2.)[2..]));

        let mut got = Vec::new();
        l.set_attach_position_in_body_coords(Vec3::new(0.1, 0.2, 0.3))
            .unwrap();
        got.extend(v3(l.attach_position()));
        l.set_attach_position_in_absolute_coords(body, Vec3::new(1., 1., 1.))
            .unwrap();
        got.extend(v3(l.attach_position()));
        let local = Coordsys::new(Vec3::new(0., 0.5, 0.), q(0.2, Vec3::new(1., 0., 0.)));
        l.set_attach_reference_in_body_coords(local).unwrap();
        got.extend(v3(l.attach_reference().position));
        got.extend(q4(l.attach_reference().rotation));
        let abs = Coordsys::new(Vec3::new(1., 0., 0.), q(0.6, Vec3::new(0., 1., 0.)));
        l.set_attach_reference_in_absolute_coords(body, abs)
            .unwrap();
        got.extend(v3(l.attach_reference().position));
        got.extend(q4(l.attach_reference().rotation));
        // Clone and the copy constructor: the attachment and the reaction.
        let copy = l.clone();
        for _ in 0..2 {
            got.extend(v3(copy.attach_reference().position));
            got.extend(q4(copy.attach_reference().rotation));
            got.extend(v3(copy.reaction_on_node()));
        }
        worst = worst.max(compare("attachment", &got, &row(3.)[2..]));

        // GetConstrainedBodyFrame is the body of the link; Update stores the
        // time. The compiled ArchiveOut writes no character and ArchiveIn
        // reads nothing; the archive here holds the attachment and the
        // reaction.
        let row = row(4.);
        let mut l = l.with_body(7);
        assert_eq!((row[2], l.constrained_body()), (1., 7));
        l.update(0.25).unwrap();
        assert_eq!(l.time(), row[3]);
        assert_eq!(row[4], 0.);
        assert_eq!(v3(l.reaction_on_node()), row[5..8]);
        let saved = l.archive_out();
        let mut other = FieldFrameLink::new(&f, 0, body, None).unwrap();
        other.archive_in(&saved).unwrap();
        assert_eq!(other.attach_reference(), l.attach_reference());
        assert_eq!(other.reaction_on_node(), l.reaction_on_node());
    }
    println!("largest relative error {worst:e}");
}

#[test]
fn frame_link_rejects_bad_input() {
    let f = field(Vec3::new(1.1, 2.2, 2.9));
    let body = Frame::new(Vec3::new(0.1, 0.2, 0.3), Quat::default());
    assert_eq!(
        FieldFrameLink::new(&f, 1, body, None),
        Err(Error::UnknownNode)
    );
    let t = NodeField::new(FieldKind::Temperature).unwrap();
    assert_eq!(
        FieldFrameLink::new(&t, 0, body, None),
        Err(Error::WrongKind)
    );
    assert_eq!(
        FieldFrameLink::new(&f, 0, body, Some(Vec3::new(f64::NAN, 0., 0.))),
        Err(Error::InvalidInput)
    );
    let mut l = FieldFrameLink::new(&f, 0, body, None).unwrap();
    let before = l.clone();
    assert!(l
        .set_attach_position_in_body_coords(Vec3::new(f64::INFINITY, 0., 0.))
        .is_err());
    assert!(l.update(f64::NAN).is_err());
    let saved = l.archive_out();
    assert!(l.archive_in(&saved[1..]).is_err());
    for (i, v) in [(0, f64::NAN), (3, 2.), (9, f64::INFINITY)] {
        let mut bad = saved;
        bad[7] = 5.;
        bad[i] = v;
        assert!(l.archive_in(&bad).is_err());
    }
    assert_eq!(l, before);
    // Out-of-range offsets leave the vectors unchanged.
    let mut r = [1.; 8];
    l.load_constraint_jacobians(&f, body).unwrap();
    assert_eq!(
        l.load_residual_cql(0, 3, 0, &mut r, &[1., 1., 1.], 1.),
        Err(Error::OutOfRange)
    );
    assert_eq!(r, [1.; 8]);
    let mut qc = [0.; 2];
    assert_eq!(
        l.load_constraint_c(&f, body, 0, &mut qc, 1., false, 0.),
        Err(Error::OutOfRange)
    );
    let mut g = [0.; 3];
    assert_eq!(l.state_gather_reactions(1, &mut g), Err(Error::OutOfRange));
    assert_eq!(
        l.state_scatter_reactions(usize::MAX, &g),
        Err(Error::OutOfRange)
    );
    assert_eq!(l.to_descriptor(1, &g, &g), Err(Error::OutOfRange));
    assert_eq!(l.right_hand_sides(), [0.; 3]);
    // Values that are not finite, given or computed, change nothing.
    l.to_descriptor(0, &[2.; 3], &[3.; 3]).unwrap();
    let (before, mut full, big) = (l.clone(), [1.; 9], f64::MAX);
    let mut qc = [1.; 3];
    let invalid = Err(Error::InvalidInput);
    for bad in [f64::NAN, f64::INFINITY] {
        assert_eq!(l.state_scatter_reactions(0, &[1., bad, 1.]), invalid);
        assert_eq!(l.to_descriptor(0, &[1., bad, 1.], &[1.; 3]), invalid);
        assert_eq!(l.to_descriptor(0, &[1.; 3], &[1., 1., bad]), invalid);
        assert_eq!(l.bi_load_c(&f, body, bad), invalid);
        assert_eq!(l.fetch_react(bad), invalid);
        let l3 = [bad, 1., 1.];
        assert_eq!(l.load_residual_cql(0, 3, 0, &mut full, &l3, 1.), invalid);
        let load = l.load_constraint_c(&f, body, 0, &mut qc, bad, false, 0.);
        assert_eq!(load, invalid);
    }
    assert_eq!(l.fetch_react(big), invalid);
    assert_eq!(
        l.load_residual_cql(0, 3, 0, &mut full, &[big; 3], 2.),
        invalid
    );
    for clamp in [f64::NAN, -0.1] {
        let load = l.load_constraint_c(&f, body, 0, &mut qc, 1., true, clamp);
        assert_eq!(load, invalid);
    }
    assert_eq!((&l, full, qc), (&before, [1.; 9], [1.; 3]));
    // Before LoadConstraintJacobians the residual takes nothing.
    let fresh = FieldFrameLink::new(&f, 0, body, None).unwrap();
    let mut r = [0.; 9];
    fresh
        .load_residual_cql(0, 3, 0, &mut r, &[1., 1., 1.], 1.)
        .unwrap();
    assert_eq!(r, [0.; 9]);
    // A satisfied constraint: no violation at the attachment.
    assert_eq!(
        fresh
            .constraint_violation(&f, body)
            .unwrap()
            .map(|c| c.abs() < 1e-15),
        [true; 3]
    );
}

// The three Jacobian blocks against central differences of
// constraint_violation, with the node away from its attachment point, so
// that the constraint does not hold. The body rotation is perturbed in
// body axes, as the rotation coordinates of the class. Tolerance, declared
// before the comparison: 1e-8 (the truncation error of a step of 1e-6 is
// about 1e-12 and the rounding error about 1e-10).
#[test]
fn jacobians_match_differences_of_the_violation_away_from_the_attachment() {
    const TOL: f64 = 1e-8;
    const H: f64 = 1e-6;
    let node = Vec3::new(1.3, 2.1, 2.7);
    let body = Frame::new(
        Vec3::new(0.4, -0.2, 0.5),
        q(0.7, Vec3::new(1., 2., -1.).normalized()),
    );
    let f = field(node);
    let mut l = FieldFrameLink::new(&f, 0, body, Some(Vec3::new(0.9, 1.7, 2.2))).unwrap();
    l.set_attach_reference_in_body_coords(Coordsys::new(
        Vec3::new(0.3, -0.6, 0.8),
        q(0.4, Vec3::new(0., 1., 1.).normalized()),
    ))
    .unwrap();
    let c0 = l.constraint_violation(&f, body).unwrap();
    assert!(
        c0.iter().any(|c| c.abs() > 0.1),
        "the constraint must not hold"
    );
    let (jxn, jxb, jrb) = l.load_constraint_jacobians(&f, body).unwrap();
    let axis = |k: usize| {
        [
            Vec3::new(1., 0., 0.),
            Vec3::new(0., 1., 0.),
            Vec3::new(0., 0., 1.),
        ][k]
    };
    let mut worst = 0f64;
    for k in 0..3 {
        let d = axis(k) * H;
        let cn = |s: f64| l.constraint_violation(&field(node + d * s), body).unwrap();
        let cb = |s: f64| {
            l.constraint_violation(&f, Frame::new(body.position + d * s, body.rotation))
                .unwrap()
        };
        let cr = |s: f64| {
            let r = body.rotation * Quat::from_axis_angle(axis(k), s * H);
            l.constraint_violation(&f, Frame::new(body.position, r))
                .unwrap()
        };
        for (block, c) in [
            (&jxn, &cn as &dyn Fn(f64) -> [f64; 3]),
            (&jxb, &cb),
            (&jrb, &cr),
        ] {
            let (p, m) = (c(1.), c(-1.));
            for i in 0..3 {
                let fd = (p[i] - m[i]) / (2. * H);
                let e = (fd - block[i][k]).abs();
                assert!(e <= TOL, "row {i} column {k}: {} vs {fd}", block[i][k]);
                worst = worst.max(e);
            }
        }
    }
    println!("largest difference {worst:.1e}");
}

// ConstraintsBiLoad_C adds factor C to the right-hand sides that are
// already there (ChLinkFieldNode.cpp:599 to 601), here those that
// IntToDescriptor wrote, without ConstraintsBiReset in between. Exact.
#[test]
fn bi_load_c_adds_to_the_right_hand_sides() {
    let f = field(Vec3::new(1.3, 2.1, 2.7));
    let body = Frame::new(Vec3::new(0.4, -0.2, 0.5), q(0.7, Vec3::new(0., 0., 1.)));
    let mut l = FieldFrameLink::new(&f, 0, body, Some(Vec3::new(0.9, 1.7, 2.2))).unwrap();
    let qc = [0.25, -0.5, 2.];
    l.to_descriptor(0, &[0.; 3], &qc).unwrap();
    let c = l.constraint_violation(&f, body).unwrap();
    l.bi_load_c(&f, body, 0.5).unwrap();
    let want: [f64; 3] = std::array::from_fn(|i| qc[i] + 0.5 * c[i]);
    assert_eq!(l.right_hand_sides(), want);
    l.bi_load_c(&f, body, 0.5).unwrap();
    let want: [f64; 3] = std::array::from_fn(|i| want[i] + 0.5 * c[i]);
    assert_eq!(l.right_hand_sides(), want);
}
