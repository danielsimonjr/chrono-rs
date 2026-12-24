//! Replay ChLinkBeamIGAFrame against src/tests/rust/fea-beam-iga-frame.sh: the nearest point search over
//! three cubic IGA elements, the outlet setters, the constraint right-hand sides and Jacobian, the residual
//! of IntLoadConstraint_C and the reactions.
use chrono_rs::fea::contact::link::{
    BeamIgaFrameLink, IgaElement, LinkError, LinkState, MAX_IGA_ELEMENTS, MAX_IGA_ORDER,
};
use chrono_rs::math::{Coordsys, Quat, Vec3};

// The same formulas in the same order; a matrix product may round in the
// last bit.
const TOL: f64 = 1e-12;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-beam-iga-frame.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn csys(d: &[f64]) -> Coordsys {
    Coordsys::new(
        Vec3::new(d[0], d[1], d[2]),
        Quat::new(d[3], d[4], d[5], d[6]),
    )
}

fn flat(c: Coordsys) -> [f64; 7] {
    let (p, q) = (c.position, c.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn elements(rows: &[Vec<f64>]) -> Vec<IgaElement> {
    rows.iter()
        .filter(|r| r[0] == 1.)
        .map(|r| {
            let e = r[1] as usize;
            IgaElement::new((e..e + 4).collect(), r[2..10].to_vec()).unwrap()
        })
        .collect()
}

#[test]
fn link_matches_the_compiled_class() {
    let rows = rows();
    let nodes: Vec<Vec3> = rows
        .iter()
        .filter(|r| r[0] == 0.)
        .map(|r| Vec3::new(r[2], r[3], r[4]))
        .collect();
    let cases: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 2.).collect();
    let mut link = BeamIgaFrameLink::new();
    link.set_compiled_quirks(true);
    assert!(link.compiled_quirks());
    assert_eq!(link.num_affected_coords(), 7);
    assert_eq!(link.num_constraints_bilateral(), 2);
    let mut largest: f64 = 0.;
    for (k, row) in cases.iter().enumerate() {
        let bodies = [csys(&row[2..9])];
        let state = LinkState {
            nodes: &nodes,
            slopes: &[],
            bodies: &bodies,
        };
        let outlet = csys(&row[9..16]);
        match k {
            0 => link.initialize(&state, elements(&rows), 0, None).unwrap(),
            1 => link
                .initialize(&state, elements(&rows), 0, Some(outlet.position))
                .unwrap(),
            2 => link
                .set_attach_reference_in_absolute_coords(&state, outlet)
                .unwrap(),
            3 => link.update(&state).unwrap(),
            4 => {
                link.set_attach_position_in_absolute_coords(&state, Vec3::new(4.5, -0.2, 2.0))
                    .unwrap();
                link.update(&state).unwrap();
            }
            _ => {
                link.set_attach_position_in_body_coords(Vec3::new(2.0, 0.3, 0.6))
                    .unwrap();
                link.update(&state).unwrap();
            }
        }
        assert_eq!(link.constrained_body_frame(), Some(0));
        assert_eq!(link.constrained_elements().len(), 3);
        assert_eq!(link.attach_position(), link.attach_reference().position);
        let mut out = vec![
            link.active_element() as f64,
            link.num_affected_coords() as f64,
        ];
        out.extend(flat(link.attach_reference()));
        out.extend(flat(link.frame_body_abs(&state).unwrap()));
        out.extend(link.constraint_violation(&state).unwrap());
        let [a, b] = link.jacobian(&state).unwrap();
        out.extend(a.iter().chain(&b));
        let mut qc = [0.; 2];
        link.load_constraint_c(&state, &mut qc, 1., None).unwrap();
        out.extend(qc);
        link.constraints_fetch_react([0.7, -1.3], 2.).unwrap();
        let (s, b) = (link.reaction_on_spline(), link.reaction_on_body());
        out.extend([s.x, s.y, s.z, b.x, b.y, b.z]);
        out.extend(link.state_gather_reactions());
        let expected = &row[16..];
        assert_eq!(out.len(), expected.len());
        for (i, (x, e)) in out.iter().zip(expected).enumerate() {
            largest = largest.max((x - e).abs());
            assert!((x - e).abs() <= TOL, "case {k} value {i}: {x} vs {e}");
        }
        // The documented residual is the right-hand side of BiLoad_C.
        let mut plain = link.clone();
        plain.set_compiled_quirks(false);
        let mut qc = [0.; 2];
        plain.load_constraint_c(&state, &mut qc, 1., None).unwrap();
        assert_eq!(qc, plain.constraint_violation(&state).unwrap());
        let mut clamped = [0.; 2];
        plain
            .load_constraint_c(&state, &mut clamped, 1., Some(1e-3))
            .unwrap();
        assert!(clamped
            .iter()
            .zip(qc)
            .all(|(c, q)| (*c - q.clamp(-1e-3, 1e-3)).abs() == 0.));
    }
    eprintln!("fea_beam_iga_frame: largest error {largest:e}");
    assert!(
        cases.iter().any(|r| r[16] == 2.),
        "a case on the last element"
    );
}

#[test]
fn rejected_calls_leave_the_link_unchanged() {
    let rows = rows();
    let nodes: Vec<Vec3> = rows
        .iter()
        .filter(|r| r[0] == 0.)
        .map(|r| Vec3::new(r[2], r[3], r[4]))
        .collect();
    let bodies = [Coordsys::IDENTITY];
    let state = LinkState {
        nodes: &nodes,
        slopes: &[],
        bodies: &bodies,
    };
    let mut link = BeamIgaFrameLink::default();
    assert_eq!(link.update(&state), Err(LinkError::Uninitialized));
    assert_eq!(
        link.constraint_violation(&state),
        Err(LinkError::Uninitialized)
    );
    assert_eq!(link.jacobian(&state).err(), Some(LinkError::Uninitialized));
    assert_eq!(
        link.initialize(&state, Vec::new(), 0, None),
        Err(LinkError::Value)
    );
    assert_eq!(
        link.initialize(&state, elements(&rows), 1, None),
        Err(LinkError::Index)
    );
    let mixed = vec![
        IgaElement::new(vec![0, 1, 2, 3], vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap(),
        IgaElement::new(vec![3, 4], vec![0., 0., 1., 1.]).unwrap(),
    ];
    assert_eq!(
        link.initialize(&state, mixed, 0, None),
        Err(LinkError::Value)
    );
    let far = vec![IgaElement::new(vec![0, 9], vec![0., 0., 1., 1.]).unwrap()];
    assert_eq!(link.initialize(&state, far, 0, None), Err(LinkError::Index));
    assert_eq!(link, BeamIgaFrameLink::new());
    // Element limits: order, knot count and order, and the element count.
    assert!(IgaElement::new(vec![0], vec![0., 1.]).is_err());
    assert!(IgaElement::new(vec![0, 1], vec![0., 0., 1.]).is_err());
    assert!(IgaElement::new(vec![0, 1], vec![0., 1., 0., 1.]).is_err());
    assert!(IgaElement::new(vec![0, 1], vec![0., f64::NAN, 1., 1.]).is_err());
    let top: Vec<usize> = (0..=MAX_IGA_ORDER).collect();
    let knots = |n: usize| {
        (0..2 * n)
            .map(|k| (k >= n) as u8 as f64)
            .collect::<Vec<_>>()
    };
    let e = IgaElement::new(top.clone(), knots(top.len())).unwrap();
    assert_eq!(e.order(), MAX_IGA_ORDER);
    assert_eq!((e.u1(), e.u2()), (0., 1.));
    assert_eq!(e.nodes().len(), MAX_IGA_ORDER + 1);
    assert_eq!(e.knots().len(), 2 * MAX_IGA_ORDER + 2);
    let over: Vec<usize> = (0..MAX_IGA_ORDER + 2).collect();
    assert!(IgaElement::new(over.clone(), knots(over.len())).is_err());
    let one = IgaElement::new(vec![0, 1], vec![0., 0., 1., 1.]).unwrap();
    link.initialize(&state, vec![one.clone(); MAX_IGA_ELEMENTS], 0, None)
        .unwrap();
    assert_eq!(link.constrained_elements().len(), MAX_IGA_ELEMENTS);
    let before = link.clone();
    assert_eq!(
        link.initialize(&state, vec![one; MAX_IGA_ELEMENTS + 1], 0, None),
        Err(LinkError::Value)
    );
    // Setters, reactions and archive.
    assert_eq!(
        link.set_attach_position_in_body_coords(Vec3::new(f64::NAN, 0., 0.)),
        Err(LinkError::Value)
    );
    let bad = Coordsys::new(Vec3::ZERO, Quat::new(2., 0., 0., 0.));
    assert_eq!(
        link.set_attach_reference_in_body_coords(bad),
        Err(LinkError::Value)
    );
    assert_eq!(
        link.set_attach_reference_in_absolute_coords(&state, bad),
        Err(LinkError::Value)
    );
    assert_eq!(link.state_scatter_reactions(&[1.]), Err(LinkError::Value));
    assert_eq!(
        link.state_scatter_reactions(&[f64::INFINITY, 0.]),
        Err(LinkError::Value)
    );
    assert_eq!(
        link.load_constraint_c(&state, &mut [0.], 1., None),
        Err(LinkError::Value)
    );
    assert_eq!(link.archive_in(&[0.; 11]), Err(LinkError::Value));
    assert_eq!(link, before);
    link.set_attach_reference_in_body_coords(Coordsys::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY))
        .unwrap();
    link.state_scatter_reactions(&[2., -3.]).unwrap();
    let saved = link.archive_out();
    let mut copy = before.clone();
    copy.archive_in(&saved).unwrap();
    assert_eq!(copy, link);
    assert_eq!(link.reaction_on_body(), Vec3::new(0., -2., 3.));
}
