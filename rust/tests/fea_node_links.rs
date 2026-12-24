//! Replay the FEA node links (ChLinkNodeFrame, ChLinkNodeFrameGeneric,
//! ChLinkNodeSlopeFrame, ChLinkNodeNode, ChLinkNodeFace) against
//! src/tests/rust/fea-node-links.sh, step by step in the order of the script.
use chrono_rs::fea::contact::{
    link::{LinkError, LinkState, NodeFaceLink, NodeFrameLink, NodeNodeLink, NodeSlopeFrameLink},
    NodeKind,
};
use chrono_rs::math::{Coordsys, Quat, Vec3, Wrench};

// Closed-form arithmetic in the C++ order; the attachment rotation of the
// slope link is rebuilt from a product in the generator: rounding only.
const TOL: f64 = 1e-11;

struct Replay {
    rows: Vec<Vec<f64>>,
    at: usize,
    nodes: Vec<Vec3>,
    slopes: Vec<Vec3>,
    bodies: Vec<Coordsys>,
    steps: usize,
    worst: f64,
}

impl Replay {
    fn new() -> Self {
        let rows = include_str!("fea-node-links.csv")
            .lines()
            .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
            .collect();
        Self {
            rows,
            at: 0,
            nodes: vec![Vec3::ZERO; 9],
            slopes: vec![Vec3::ZERO; 9],
            bodies: vec![Coordsys::IDENTITY; 2],
            steps: 0,
            worst: 0.,
        }
    }

    /// Apply the state rows before the next link row.
    fn sync(&mut self) {
        while let Some(r) = self.rows.get(self.at).filter(|r| r[0] == 0. || r[0] == 9.) {
            let i = r[1] as usize;
            if r[0] == 0. {
                self.nodes[i] = Vec3::new(r[2], r[3], r[4]);
                self.slopes[i] = Vec3::new(r[5], r[6], r[7]);
            } else {
                self.bodies[i] =
                    Coordsys::from_components([r[2], r[3], r[4], r[5], r[6], r[7], r[8]]);
            }
            self.at += 1;
        }
    }

    fn step(&mut self, tag: f64, f: impl FnOnce(&LinkState) -> Vec<f64>) {
        self.sync();
        let values = f(&LinkState {
            nodes: &self.nodes,
            slopes: &self.slopes,
            bodies: &self.bodies,
        });
        let r = &self.rows[self.at];
        assert_eq!((r[0], r[1]), (tag, self.steps as f64), "row {}", self.at);
        let expected = &r[2..];
        assert_eq!(values.len(), expected.len(), "step {}: length", self.steps);
        for (i, (a, e)) in values.iter().zip(expected).enumerate() {
            assert!(
                (a - e).abs() <= TOL,
                "step {} [{i}]: {a} vs {e}",
                self.steps
            );
            self.worst = self.worst.max((a - e).abs());
        }
        self.at += 1;
        self.steps += 1;
    }
}

fn v(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn w(r: Wrench) -> [f64; 6] {
    [
        r.force.x, r.force.y, r.force.z, r.torque.x, r.torque.y, r.torque.z,
    ]
}

fn frame_row(link: &NodeFrameLink, s: &LinkState) -> Vec<f64> {
    let mut out = vec![
        link.num_constraints_bilateral() as f64,
        link.num_affected_coords() as f64,
    ];
    out.extend(
        [
            link.is_constrained_x(),
            link.is_constrained_y(),
            link.is_constrained_z(),
        ]
        .map(|c| c as u8 as f64),
    );
    assert_eq!(link.attach_position(), link.attach_reference().position);
    out.extend(link.attach_reference().components());
    out.extend(link.constraint_violation(s).unwrap());
    out.extend(link.frame_node_abs(s).unwrap().components());
    out.extend(v(link.reaction_on_node()));
    out.extend(v(link.reaction_on_body()));
    out.extend(w(link.reaction1()));
    out.extend(w(link.reaction2()));
    out.extend(link.state_gather_reactions());
    out
}

fn slope_row(link: &NodeSlopeFrameLink, s: &LinkState) -> Vec<f64> {
    let mut out = vec![
        link.num_constraints_bilateral() as f64,
        link.num_affected_coords() as f64,
    ];
    out.extend(v(link.direction()));
    out.extend(link.attach_reference().components());
    out.extend(link.constraint_violation(s).unwrap());
    out.extend(link.frame_node_abs(s).unwrap().components());
    out.extend(v(link.reaction_on_node(s).unwrap()));
    out.extend(v(link.reaction_on_body(s).unwrap()));
    out.extend(w(link.reaction1(s).unwrap()));
    out.extend(w(link.reaction2(s).unwrap()));
    out.extend(link.state_gather_reactions());
    out
}

fn pair_row(link: &NodeNodeLink, s: &LinkState) -> Vec<f64> {
    let mut out = vec![
        link.num_constraints_bilateral() as f64,
        link.num_affected_coords() as f64,
    ];
    out.extend(link.constraint_violation(s).unwrap());
    out.extend(link.frame_node1_abs(s).unwrap().components());
    out.extend(link.frame_node2_abs(s).unwrap().components());
    out.extend(v(link.reaction_on_node1()));
    out.extend(v(link.reaction_on_node2()));
    out.extend(w(link.reaction1()));
    out.extend(w(link.reaction2()));
    out.extend(link.state_gather_reactions());
    out
}

fn face_row(link: &NodeFaceLink, s: &LinkState) -> Vec<f64> {
    let (s2, s3) = link.area_coords();
    let mut out = vec![
        link.num_constraints_bilateral() as f64,
        link.num_affected_coords().unwrap() as f64,
        s2,
        s3,
        link.offset(),
    ];
    out.extend(link.frame_node_abs(s).unwrap().components());
    out.extend(v(link.reaction_on_node()));
    out.extend(v(link.reaction_on_triangle()));
    out.extend(w(link.reaction1(s).unwrap()));
    out.extend(w(link.reaction2()));
    out.extend(link.state_gather_reactions());
    out
}

fn csys(p: Vec3, angle: f64, axis: Vec3) -> Coordsys {
    Coordsys::from_angle_axis(p, angle, axis).unwrap()
}

#[test]
fn links_match_the_compiled_classes() {
    let mut r = Replay::new();
    // ChLinkNodeFrame
    let mut frame = NodeFrameLink::new();
    assert!(!frame.is_generic());
    r.step(1., |s| {
        frame.initialize(s, 0, 0, None).unwrap();
        assert_eq!(
            (frame.constrained_node(), frame.constrained_body_frame()),
            (Some(0), Some(0))
        );
        frame_row(&frame, s)
    });
    r.step(1., |s| frame_row(&frame, s));
    r.step(1., |s| {
        frame
            .set_attach_position_in_body_coords(Vec3::new(0.1, 0.2, -0.3))
            .unwrap();
        frame_row(&frame, s)
    });
    r.step(1., |s| {
        frame
            .set_attach_position_in_absolute_coords(s, Vec3::new(0.4, -0.1, 0.2))
            .unwrap();
        frame_row(&frame, s)
    });
    r.step(1., |s| {
        frame
            .set_attach_reference_in_body_coords(csys(
                Vec3::new(0.05, 0.1, 0.15),
                0.4,
                Vec3::new(0., 0.6, 0.8),
            ))
            .unwrap();
        frame_row(&frame, s)
    });
    r.step(1., |s| {
        frame
            .set_attach_reference_in_absolute_coords(
                s,
                csys(Vec3::new(0.2, 0.3, 0.4), -0.6, Vec3::new(0.8, 0., 0.6)),
            )
            .unwrap();
        frame_row(&frame, s)
    });
    r.step(1., |s| {
        frame.state_scatter_reactions(&[1.5, -2., 0.25]).unwrap();
        frame_row(&frame, s)
    });
    let mut frame2 = NodeFrameLink::default();
    r.step(1., |s| {
        frame2
            .initialize(s, 1, 1, Some(Vec3::new(0.9, -0.1, 0.4)))
            .unwrap();
        frame_row(&frame2, s)
    });

    // ChLinkNodeFrameGeneric
    let mut generic = NodeFrameLink::new_generic([true, false, true]);
    assert!(generic.is_generic());
    r.step(1., |s| {
        generic
            .initialize(s, 2, 0, Some(Vec3::new(0.3, 1.0, -0.1)))
            .unwrap();
        frame_row(&generic, s)
    });
    r.step(1., |s| {
        generic
            .initialize_csys(
                s,
                2,
                1,
                csys(Vec3::new(0.25, 1.05, -0.15), 0.9, Vec3::new(0.6, 0., 0.8)),
            )
            .unwrap();
        frame_row(&generic, s)
    });
    r.step(1., |s| {
        generic.state_scatter_reactions(&[3., -1.]).unwrap();
        frame_row(&generic, s)
    });
    r.step(1., |s| {
        generic.set_constrained_coords(false, true, true).unwrap();
        frame_row(&generic, s)
    });
    r.step(1., |s| {
        generic.state_scatter_reactions(&[0.5, 0.75]).unwrap();
        frame_row(&generic, s)
    });
    let mut generic2 = NodeFrameLink::new_generic([true; 3]);
    r.step(1., |s| {
        generic2.initialize(s, 3, 0, None).unwrap();
        frame_row(&generic2, s)
    });

    // ChLinkNodeSlopeFrame
    let mut slope = NodeSlopeFrameLink::new();
    r.step(2., |s| {
        slope.initialize(s, 4, 0, None).unwrap();
        assert_eq!(
            (slope.constrained_node(), slope.constrained_body_frame()),
            (Some(4), Some(0))
        );
        slope_row(&slope, s)
    });
    r.step(2., |s| {
        slope
            .initialize(s, 4, 1, Some(Vec3::new(0.2, -0.5, 0.9)))
            .unwrap();
        slope_row(&slope, s)
    });
    r.step(2., |s| {
        slope
            .set_direction_in_body_coords(Vec3::new(1., 1., 0.))
            .unwrap();
        slope_row(&slope, s)
    });
    r.step(2., |s| {
        slope
            .set_direction_in_absolute_coords(s, Vec3::new(0.3, 0.2, -0.7))
            .unwrap();
        slope_row(&slope, s)
    });
    r.step(2., |s| slope_row(&slope, s));
    r.step(2., |s| {
        slope.state_scatter_reactions(&[2.5, -1.5]).unwrap();
        slope_row(&slope, s)
    });

    // ChLinkNodeNode
    let mut pair = NodeNodeLink::new();
    r.step(3., |s| {
        pair.initialize(s, 0, 3).unwrap();
        assert_eq!((pair.node1(), pair.node2()), (Some(0), Some(3)));
        pair_row(&pair, s)
    });
    r.step(3., |s| {
        pair.state_scatter_reactions(&[0.1, 0.2, -0.3]).unwrap();
        pair_row(&pair, s)
    });

    // ChLinkNodeFace: the reaction on the triangle with the compiled sign.
    let quirky = || {
        let mut f = NodeFaceLink::new();
        f.set_compiled_quirks(true);
        assert!(f.compiled_quirks());
        f
    };
    let (xyz, rot) = (NodeKind::Xyz, NodeKind::XyzRot);
    let mut a = quirky();
    r.step(4., |s| {
        a.initialize(s, (3, xyz), ([0, 1, 2], xyz)).unwrap();
        assert_eq!(
            (a.point(), a.triangle()),
            (Some((3, xyz)), Some(([0, 1, 2], xyz)))
        );
        face_row(&a, s)
    });
    r.step(4., |s| {
        a.set_area_coords(0.2, 0.3).unwrap();
        a.set_offset(-0.05).unwrap();
        face_row(&a, s)
    });
    r.step(4., |s| {
        a.state_scatter_reactions(&[1., -2., 3.]).unwrap();
        face_row(&a, s)
    });
    let mut b = quirky();
    r.step(4., |s| {
        b.initialize(s, (3, xyz), ([5, 6, 7], rot)).unwrap();
        face_row(&b, s)
    });
    let mut c = quirky();
    r.step(4., |s| {
        c.initialize(s, (8, rot), ([0, 1, 2], xyz)).unwrap();
        face_row(&c, s)
    });
    let mut d = quirky();
    r.step(4., |s| {
        d.initialize(s, (8, rot), ([5, 6, 7], rot)).unwrap();
        d.state_scatter_reactions(&[-0.5, 0.25, 1.]).unwrap();
        face_row(&d, s)
    });
    assert_eq!(r.at, r.rows.len());
    println!("{} link steps, largest error {:e}", r.steps, r.worst);

    // The documented reaction on the triangle opposes the one on the node.
    d.set_compiled_quirks(false);
    assert_eq!(d.reaction_on_triangle(), -d.reaction_on_node());
    assert_eq!(d.reaction2().force, Vec3::new(-0.5, 0.25, 1.));
}

fn state_parts() -> (Vec<Vec3>, Vec<Vec3>, Vec<Coordsys>) {
    let nodes = vec![
        Vec3::ZERO,
        Vec3::X,
        Vec3::Y,
        Vec3::new(0.2, 0.2, 0.5),
        Vec3::X * 2.,
    ];
    let slopes = vec![Vec3::X; 5];
    let bodies = vec![
        Coordsys::IDENTITY,
        Coordsys::new(Vec3::ZERO, Quat::new(2., 0., 0., 0.)),
    ];
    (nodes, slopes, bodies)
}

#[test]
fn rejected_calls_leave_the_link_unchanged() {
    let (nodes, slopes, bodies) = state_parts();
    let s = LinkState {
        nodes: &nodes,
        slopes: &slopes,
        bodies: &bodies,
    };
    // Queries before Initialize.
    let frame = NodeFrameLink::new();
    assert_eq!(
        frame.constraint_violation(&s),
        Err(LinkError::Uninitialized)
    );
    assert_eq!(frame.frame_node_abs(&s), Err(LinkError::Uninitialized));
    assert_eq!(
        NodeSlopeFrameLink::new().reaction_on_body(&s),
        Err(LinkError::Uninitialized)
    );
    assert_eq!(
        NodeNodeLink::new().constraint_violation(&s),
        Err(LinkError::Uninitialized)
    );
    assert_eq!(NodeFaceLink::new().num_affected_coords(), None);

    let mut frame = NodeFrameLink::new();
    frame.initialize(&s, 0, 0, None).unwrap();
    let before = frame;
    assert_eq!(frame.initialize(&s, 9, 0, None), Err(LinkError::Index));
    assert_eq!(frame.initialize(&s, 0, 1, None), Err(LinkError::Value));
    assert_eq!(
        frame.initialize(&s, 0, 0, Some(Vec3::new(f64::NAN, 0., 0.))),
        Err(LinkError::Value)
    );
    assert_eq!(
        frame.initialize_csys(&s, 0, 0, Coordsys::IDENTITY),
        Err(LinkError::Kind)
    );
    assert_eq!(
        frame.set_constrained_coords(true, false, true),
        Err(LinkError::Kind)
    );
    assert_eq!(
        frame.set_attach_position_in_body_coords(Vec3::new(f64::INFINITY, 0., 0.)),
        Err(LinkError::Value)
    );
    assert_eq!(
        frame.set_attach_reference_in_body_coords(Coordsys::NULL),
        Err(LinkError::Value)
    );
    assert_eq!(
        frame.set_attach_reference_in_absolute_coords(&s, Coordsys::NULL),
        Err(LinkError::Value)
    );
    assert_eq!(
        frame.state_scatter_reactions(&[1., 2.]),
        Err(LinkError::Value)
    );
    assert_eq!(
        frame.state_scatter_reactions(&[1., 2., f64::NAN]),
        Err(LinkError::Value)
    );
    assert_eq!(frame, before);

    let mut generic = NodeFrameLink::new_generic([false, true, false]);
    generic.initialize(&s, 3, 0, None).unwrap();
    assert_eq!(generic.num_constraints_bilateral(), 1);
    assert_eq!(generic.constraint_violation(&s).unwrap().len(), 3);
    assert_eq!(
        generic.state_scatter_reactions(&[1., 2.]),
        Err(LinkError::Value)
    );
    generic.state_scatter_reactions(&[4.]).unwrap();
    assert_eq!(generic.reaction_on_node(), Vec3::new(0., 4., 0.));

    let mut slope = NodeSlopeFrameLink::new();
    // SetFromAxisX falls back to +X for a zero direction, as compiled.
    slope.set_direction_in_body_coords(Vec3::ZERO).unwrap();
    assert_eq!(slope.direction(), Vec3::X);
    assert_eq!(
        slope.set_direction_in_body_coords(Vec3::new(f64::NAN, 0., 0.)),
        Err(LinkError::Value)
    );
    assert_eq!(
        slope.set_direction_in_absolute_coords(&s, Vec3::X),
        Err(LinkError::Uninitialized)
    );
    slope.initialize(&s, 0, 0, None).unwrap();
    let before = slope;
    assert_eq!(
        slope.state_scatter_reactions(&[1., 2., 3.]),
        Err(LinkError::Value)
    );
    assert_eq!(slope, before);

    let mut pair = NodeNodeLink::new();
    assert_eq!(pair.initialize(&s, 0, 5), Err(LinkError::Index));
    assert_eq!(pair, NodeNodeLink::new());

    let mut face = NodeFaceLink::new();
    let (xyz, rot) = (NodeKind::Xyz, NodeKind::XyzRot);
    // Degenerate (collinear) triangle, field nodes, missing nodes.
    assert_eq!(
        face.initialize(&s, (3, xyz), ([0, 1, 4], xyz)),
        Err(LinkError::Kind)
    );
    assert_eq!(
        face.initialize(&s, (3, NodeKind::FieldXyz), ([0, 1, 2], xyz)),
        Err(LinkError::Kind)
    );
    assert_eq!(
        face.initialize(&s, (3, xyz), ([0, 1, 7], xyz)),
        Err(LinkError::Index)
    );
    assert_eq!(face, NodeFaceLink::new());
    face.initialize(&s, (3, rot), ([0, 1, 2], rot)).unwrap();
    assert_eq!(face.num_affected_coords(), Some(6 + 18));
    assert_eq!(face.area_coords(), (0.2, 0.2));
    assert_eq!(face.offset(), 0.5);
    let before = face;
    assert_eq!(
        face.initialize(&s, (3, xyz), ([0, 1, 2], xyz)),
        Err(LinkError::Kind)
    );
    assert_eq!(face.set_area_coords(f64::NAN, 0.), Err(LinkError::Value));
    assert_eq!(face.set_offset(f64::INFINITY), Err(LinkError::Value));
    assert_eq!(face.state_scatter_reactions(&[]), Err(LinkError::Value));
    assert_eq!(face, before);
}
