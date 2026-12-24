//! WebAssembly access to `crate::fea::contact::link`: one link state (node
//! positions, slopes and body coordinate systems) and a list of links
//! (ChLinkNodeFrame, ChLinkNodeFrameGeneric, ChLinkNodeSlopeFrame,
//! ChLinkNodeNode, ChLinkNodeFace) kept between calls. Inputs come in DATA
//! (`mesh_values`); results go to DATA (`output_buffer`). A rejected call
//! returns 0 or false and changes nothing.
use super::geometry::{index, Input};
use crate::fea::contact::{
    link::{
        BeamIgaFrameLink, IgaElement, LinkError, LinkState, NodeFaceLink, NodeFrameLink,
        NodeNodeLink, NodeSlopeFrameLink, MAX_IGA_ELEMENTS, MAX_IGA_ORDER,
    },
    surface::MAX_NODES,
    NodeKind,
};
use crate::math::{Coordsys, Quat, Vec3, Wrench};
use std::cell::RefCell;

/// Most links kept at once.
pub const MAX_LINKS: usize = 100_000;

enum Link {
    Frame(NodeFrameLink),
    Slope(NodeSlopeFrameLink),
    Pair(NodeNodeLink),
    Face(NodeFaceLink),
}

#[derive(Default)]
struct Links {
    nodes: Vec<Vec3>,
    slopes: Vec<Vec3>,
    bodies: Vec<Coordsys>,
    links: Vec<Link>,
    iga: Option<BeamIgaFrameLink>,
}

impl Links {
    fn state(&self) -> LinkState<'_> {
        LinkState {
            nodes: &self.nodes,
            slopes: &self.slopes,
            bodies: &self.bodies,
        }
    }
}

thread_local! {
    static LINKS: RefCell<Links> = RefCell::new(Links::default());
}

fn v(d: &[f64], k: usize) -> Vec3 {
    Vec3::new(d[k], d[k + 1], d[k + 2])
}

fn csys(d: &[f64], k: usize) -> Coordsys {
    Coordsys::new(v(d, k), Quat::new(d[k + 3], d[k + 4], d[k + 5], d[k + 6]))
}

fn flag(x: f64) -> Option<bool> {
    (x == 0. || x == 1.).then_some(x == 1.)
}

fn kind(x: f64) -> Option<NodeKind> {
    [NodeKind::Xyz, NodeKind::XyzRot].get(index(x)?).copied()
}

/// Replace the state: DATA holds `nodes` rows of position and slope (6
/// values; a zero slope for a node without one), then `bodies` coordinate
/// systems (position, quaternion wxyz). The links are kept.
#[no_mangle]
pub extern "C" fn fea_link_state(nodes: usize, bodies: usize) -> bool {
    let input = Input::take();
    let d = &input[..];
    if nodes > MAX_NODES
        || bodies > MAX_NODES
        || d.len() != 6 * nodes + 7 * bodies
        || d.iter().any(|x| !x.is_finite())
    {
        return false;
    }
    let (n, b) = d.split_at(6 * nodes);
    LINKS.with_borrow_mut(|l| {
        l.nodes = (0..nodes).map(|i| v(n, 6 * i)).collect();
        l.slopes = (0..nodes).map(|i| v(n, 6 * i + 3)).collect();
        l.bodies = (0..bodies).map(|i| csys(b, 7 * i)).collect();
    });
    true
}

/// A new link: kind 0 `ChLinkNodeFrame`, 1 `ChLinkNodeFrameGeneric(a, b,
/// c)`, 2 `ChLinkNodeSlopeFrame`, 3 `ChLinkNodeNode`, 4 `ChLinkNodeFace`
/// (`a` = compiled quirks). Returns its index + 1, 0 when refused.
#[no_mangle]
pub extern "C" fn fea_link_new(kind: u32, a: bool, b: bool, c: bool) -> usize {
    let link = match kind {
        0 => Link::Frame(NodeFrameLink::new()),
        1 => Link::Frame(NodeFrameLink::new_generic([a, b, c])),
        2 => Link::Slope(NodeSlopeFrameLink::new()),
        3 => Link::Pair(NodeNodeLink::new()),
        4 => {
            let mut f = NodeFaceLink::new();
            f.set_compiled_quirks(a);
            Link::Face(f)
        }
        _ => return 0,
    };
    LINKS.with_borrow_mut(|l| {
        if l.links.len() >= MAX_LINKS {
            return 0;
        }
        l.links.push(link);
        l.links.len()
    })
}

/// Number of links.
#[no_mangle]
pub extern "C" fn fea_link_count() -> usize {
    LINKS.with_borrow(|l| l.links.len())
}

/// Drop every link and the state.
#[no_mangle]
pub extern "C" fn fea_link_clear() {
    LINKS.set(Links::default());
}

/// Largest number of links.
#[no_mangle]
pub extern "C" fn fea_link_max() -> usize {
    MAX_LINKS
}

fn with_link(i: usize, f: impl FnOnce(&mut Link, &LinkState) -> Result<(), LinkError>) -> bool {
    LINKS.with_borrow_mut(|l| {
        let Links {
            nodes,
            slopes,
            bodies,
            links,
            ..
        } = l;
        let state = LinkState {
            nodes,
            slopes,
            bodies,
        };
        links.get_mut(i).is_some_and(|link| f(link, &state).is_ok())
    })
}

/// `Initialize` of link `i` with DATA: frame links `[node, body, has_pos, x,
/// y, z]` (op 0) or the generic `[node, body, x, y, z, qw, qx, qy, qz]`
/// (op 1); slope links `[node, body, has_dir, x, y, z]`; node pairs `[node1,
/// node2]`; face links `[node, kind, n1, n2, n3, kind]` with kind 0 xyz, 1
/// xyzrot.
#[no_mangle]
pub extern "C" fn fea_link_initialize(i: usize, op: u32) -> bool {
    let input = Input::take();
    let d = &input[..];
    if d.iter().any(|x| !x.is_finite()) {
        return false;
    }
    let ids = |k: usize| -> Option<Vec<usize>> { d.get(..k)?.iter().map(|&x| index(x)).collect() };
    let optional =
        |k: usize| -> Option<Option<Vec3>> { flag(d[k]).map(|on| on.then(|| v(d, k + 1))) };
    with_link(i, |link, s| {
        let bad = LinkError::Value;
        match (link, op, d.len()) {
            (Link::Frame(f), 0, 6) => {
                let n = ids(2).ok_or(bad)?;
                f.initialize(s, n[0], n[1], optional(2).ok_or(bad)?)
            }
            (Link::Frame(f), 1, 9) => {
                let n = ids(2).ok_or(bad)?;
                f.initialize_csys(s, n[0], n[1], csys(d, 2))
            }
            (Link::Slope(f), 0, 6) => {
                let n = ids(2).ok_or(bad)?;
                f.initialize(s, n[0], n[1], optional(2).ok_or(bad)?)
            }
            (Link::Pair(f), 0, 2) => {
                let n = ids(2).ok_or(bad)?;
                f.initialize(s, n[0], n[1])
            }
            (Link::Face(f), 0, 6) => {
                let n = ids(5).ok_or(bad)?;
                let (pk, tk) = (kind(d[1]).ok_or(bad)?, kind(d[5]).ok_or(bad)?);
                f.initialize(s, (n[0], pk), ([n[2], n[3], n[4]], tk))
            }
            _ => Err(LinkError::Kind),
        }
    })
}

/// A setter of link `i` with DATA: 0 attachment position in body
/// coordinates (3), 1 in absolute coordinates (3), 2 attachment reference
/// in body coordinates (7), 3 in absolute coordinates (7), 4 constrained
/// coordinates (3 flags), 5 slope direction in body coordinates (3), 6 in
/// absolute coordinates (3), 7 area coordinates (2), 8 offset (1), 9
/// `IntStateScatterReactions` (one value per constraint), 10 compiled
/// quirks of a face link (1 flag).
#[no_mangle]
pub extern "C" fn fea_link_set(i: usize, what: u32) -> bool {
    let input = Input::take();
    let d = &input[..];
    if d.iter().any(|x| !x.is_finite()) {
        return false;
    }
    with_link(i, |link, s| {
        let n = d.len();
        match (link, what) {
            (Link::Frame(f), 0) if n == 3 => f.set_attach_position_in_body_coords(v(d, 0)),
            (Link::Frame(f), 1) if n == 3 => f.set_attach_position_in_absolute_coords(s, v(d, 0)),
            (Link::Frame(f), 2) if n == 7 => f.set_attach_reference_in_body_coords(csys(d, 0)),
            (Link::Frame(f), 3) if n == 7 => {
                f.set_attach_reference_in_absolute_coords(s, csys(d, 0))
            }
            (Link::Frame(f), 4) if n == 3 => match [flag(d[0]), flag(d[1]), flag(d[2])] {
                [Some(x), Some(y), Some(z)] => f.set_constrained_coords(x, y, z),
                _ => Err(LinkError::Value),
            },
            (Link::Slope(f), 5) if n == 3 => f.set_direction_in_body_coords(v(d, 0)),
            (Link::Slope(f), 6) if n == 3 => f.set_direction_in_absolute_coords(s, v(d, 0)),
            (Link::Face(f), 7) if n == 2 => f.set_area_coords(d[0], d[1]),
            (Link::Face(f), 8) if n == 1 => f.set_offset(d[0]),
            (Link::Face(f), 10) if n == 1 => {
                f.set_compiled_quirks(flag(d[0]).ok_or(LinkError::Value)?);
                Ok(())
            }
            (Link::Frame(f), 9) => f.state_scatter_reactions(d),
            (Link::Slope(f), 9) => f.state_scatter_reactions(d),
            (Link::Pair(f), 9) => f.state_scatter_reactions(d),
            (Link::Face(f), 9) => f.state_scatter_reactions(d),
            _ => Err(LinkError::Kind),
        }
    })
}

fn opt(i: Option<usize>) -> f64 {
    i.map_or(-1., |i| i as f64)
}

fn v3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn wrench(w: Wrench) -> [f64; 6] {
    [
        w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z,
    ]
}

/// What a query reads from one link, state-dependent parts included.
#[derive(Default)]
struct Report {
    kind: f64,
    constraints: usize,
    affected: Option<usize>,
    ids: [Option<usize>; 5],
    toggles: [f64; 3],
    csys: Option<Coordsys>,
    direction: Option<Vec3>,
    face: [f64; 4],
    state: Option<StateReport>,
    reactions: [Vec3; 2],
    wrenches: [Wrench; 2],
    gathered: Vec<f64>,
}

#[derive(Default)]
struct StateReport {
    violation: Vec<f64>,
    frames: [Option<Coordsys>; 2],
}

fn report(link: &Link, s: &LinkState) -> Report {
    match link {
        Link::Frame(f) => Report {
            kind: if f.is_generic() { 1. } else { 0. },
            constraints: f.num_constraints_bilateral(),
            affected: Some(f.num_affected_coords()),
            ids: [
                f.constrained_node(),
                None,
                None,
                None,
                f.constrained_body_frame(),
            ],
            toggles: [
                f.is_constrained_x(),
                f.is_constrained_y(),
                f.is_constrained_z(),
            ]
            .map(|c| c as u8 as f64),
            csys: Some(f.attach_reference()),
            state: (|| {
                Ok::<_, LinkError>(StateReport {
                    violation: f.constraint_violation(s)?,
                    frames: [Some(f.frame_node_abs(s)?), None],
                })
            })()
            .ok(),
            reactions: [f.reaction_on_node(), f.reaction_on_body()],
            wrenches: [f.reaction1(), f.reaction2()],
            gathered: f.state_gather_reactions(),
            ..Report::default()
        },
        Link::Slope(f) => Report {
            kind: 2.,
            constraints: f.num_constraints_bilateral(),
            affected: Some(f.num_affected_coords()),
            ids: [
                f.constrained_node(),
                None,
                None,
                None,
                f.constrained_body_frame(),
            ],
            csys: Some(f.attach_reference()),
            direction: Some(f.direction()),
            state: (|| {
                Ok::<_, LinkError>(StateReport {
                    violation: f.constraint_violation(s)?,
                    frames: [Some(f.frame_node_abs(s)?), None],
                })
            })()
            .ok(),
            reactions: [
                f.reaction_on_node(s).unwrap_or_default(),
                f.reaction_on_body(s).unwrap_or_default(),
            ],
            wrenches: [
                f.reaction1(s).unwrap_or_default(),
                f.reaction2(s).unwrap_or_default(),
            ],
            gathered: f.state_gather_reactions(),
            ..Report::default()
        },
        Link::Pair(f) => Report {
            kind: 3.,
            constraints: f.num_constraints_bilateral(),
            affected: Some(f.num_affected_coords()),
            ids: [f.node1(), f.node2(), None, None, None],
            state: (|| {
                Ok::<_, LinkError>(StateReport {
                    violation: f.constraint_violation(s)?,
                    frames: [Some(f.frame_node1_abs(s)?), Some(f.frame_node2_abs(s)?)],
                })
            })()
            .ok(),
            reactions: [f.reaction_on_node1(), f.reaction_on_node2()],
            wrenches: [f.reaction1(), f.reaction2()],
            gathered: f.state_gather_reactions(),
            ..Report::default()
        },
        Link::Face(f) => {
            let code = |k: NodeKind| if k == NodeKind::Xyz { 0. } else { 1. };
            let (s2, s3) = f.area_coords();
            let tri = f.triangle().map(|t| t.0);
            Report {
                kind: 4.,
                constraints: f.num_constraints_bilateral(),
                affected: f.num_affected_coords(),
                ids: [
                    f.point().map(|p| p.0),
                    tri.map(|t| t[0]),
                    tri.map(|t| t[1]),
                    tri.map(|t| t[2]),
                    None,
                ],
                toggles: [
                    f.point().map_or(-1., |p| code(p.1)),
                    f.triangle().map_or(-1., |t| code(t.1)),
                    0.,
                ],
                face: [s2, s3, f.offset(), f.compiled_quirks() as u8 as f64],
                state: (|| {
                    Ok::<_, LinkError>(StateReport {
                        violation: Vec::new(),
                        frames: [Some(f.frame_node_abs(s)?), None],
                    })
                })()
                .ok(),
                reactions: [f.reaction_on_node(), f.reaction_on_triangle()],
                wrenches: [f.reaction1(s).unwrap_or_default(), f.reaction2()],
                gathered: f.state_gather_reactions(),
                ..Report::default()
            }
        }
    }
}

/// The values of link `i`, 66 of them: kind (0 frame, 1 generic, 2 slope, 3
/// node pair, 4 face), constraints, affected coordinates (-1 unknown),
/// indices [node or point, node 2 or triangle (3), body] (-1 none), the
/// toggles (the point and triangle kinds of a face link), attachment csys
/// (7), direction (3), s2, s3, offset, compiled quirks, a ready flag for
/// the state queries, the violation count and values (3), frame 1 (7),
/// frame 2 (7), reaction A (on the node) (3), reaction B (on the body,
/// node 2 or triangle) (3), GetReaction1 (6), GetReaction2 (6) (zeros for
/// the parts that need the state when it is not ready), the count
/// and values (3) of the gathered reactions. Absent parts are zeros.
#[no_mangle]
pub extern "C" fn fea_link_query(i: usize) -> usize {
    let input = Input::take();
    let Some(r) = LINKS.with_borrow(|l| l.links.get(i).map(|link| report(link, &l.state()))) else {
        return 0;
    };
    let mut out = vec![
        r.kind,
        r.constraints as f64,
        r.affected.map_or(-1., |n| n as f64),
    ];
    out.extend(r.ids.map(opt));
    out.extend(r.toggles);
    out.extend(r.csys.map_or([0.; 7], Coordsys::components));
    out.extend(r.direction.map_or([0.; 3], v3));
    out.extend(r.face);
    out.push(r.state.is_some() as u8 as f64);
    let st = r.state.unwrap_or_default();
    out.push(st.violation.len() as f64);
    out.extend((0..3).map(|k| st.violation.get(k).copied().unwrap_or(0.)));
    for f in st.frames {
        out.extend(f.map_or([0.; 7], Coordsys::components));
    }
    out.extend(r.reactions.iter().flat_map(|&p| v3(p)));
    out.extend(r.wrenches.iter().flat_map(|&w| wrench(w)));
    out.push(r.gathered.len() as f64);
    out.extend((0..3).map(|k| r.gathered.get(k).copied().unwrap_or(0.)));
    input.publish_within(out, 66)
}

/// A new `ChLinkBeamIGAFrame` (one kept, beside the list), replacing the
/// one kept; `quirks` leaves `IntLoadConstraint_C` empty as compiled.
#[no_mangle]
pub extern "C" fn fea_iga_link_new(quirks: bool) {
    let mut link = BeamIgaFrameLink::new();
    link.set_compiled_quirks(quirks);
    LINKS.with_borrow_mut(|l| l.iga = Some(link));
}

/// `Initialize(elements, body, pos)`: DATA holds the position (3, with
/// `has_pos`), then per element its `order + 1` node indices and its
/// `2 (order + 1)` knots.
#[no_mangle]
pub extern "C" fn fea_iga_link_initialize(
    body: usize,
    has_pos: bool,
    elements: usize,
    order: usize,
) -> bool {
    let input = Input::take();
    if elements > MAX_IGA_ELEMENTS || !(1..=MAX_IGA_ORDER).contains(&order) {
        return false;
    }
    let (n, start) = (order + 1, 3 * has_pos as usize);
    if input.len() != start + elements * 3 * n {
        return false;
    }
    let pos = has_pos.then(|| v(&input, 0));
    let Some(list) = input[start..]
        .chunks_exact(3 * n)
        .map(|c| {
            let nodes = c[..n]
                .iter()
                .map(|&x| index(x))
                .collect::<Option<Vec<_>>>()?;
            IgaElement::new(nodes, c[n..].to_vec()).ok()
        })
        .collect::<Option<Vec<_>>>()
    else {
        return false;
    };
    LINKS.with_borrow_mut(|l| {
        let state = LinkState {
            nodes: &l.nodes,
            slopes: &l.slopes,
            bodies: &l.bodies,
        };
        l.iga
            .as_mut()
            .is_some_and(|link| link.initialize(&state, list, body, pos).is_ok())
    })
}

/// `what` 0 `SetAttachPositionInBodyCoords` (3 values in DATA), 1
/// `SetAttachPositionInAbsoluteCoords` (3), 2
/// `SetAttachReferenceInBodyCoords` (7), 3
/// `SetAttachReferenceInAbsoluteCoords` (7), 4 `Update` (none), 5
/// `IntStateScatterReactions` (2), 6 `ConstraintsFetch_react` (two
/// multipliers and the factor), 7 `ArchiveIn` (12).
#[no_mangle]
pub extern "C" fn fea_iga_link_set(what: u32) -> bool {
    let input = Input::take();
    let d = &input[..];
    let size = [3, 3, 7, 7, 0, 2, 3, 12].get(what as usize).copied();
    if size != Some(d.len()) {
        return false;
    }
    LINKS.with_borrow_mut(|l| {
        let state = LinkState {
            nodes: &l.nodes,
            slopes: &l.slopes,
            bodies: &l.bodies,
        };
        let Some(link) = l.iga.as_mut() else {
            return false;
        };
        match what {
            0 => link.set_attach_position_in_body_coords(v(d, 0)),
            1 => link.set_attach_position_in_absolute_coords(&state, v(d, 0)),
            2 => link.set_attach_reference_in_body_coords(csys(d, 0)),
            3 => link.set_attach_reference_in_absolute_coords(&state, csys(d, 0)),
            4 => link.update(&state),
            5 => link.state_scatter_reactions(d),
            6 => {
                if d[2].is_finite() {
                    link.constraints_fetch_react([d[0], d[1]], d[2])
                } else {
                    Err(LinkError::Value)
                }
            }
            _ => link.archive_in(d),
        }
        .is_ok()
    })
}

/// `op` 0: active element, `GetNumAffectedCoords`, the constraint count,
/// tau, the quirks flag, the attachment (7), the reactions on the spline
/// and the body (3 each), the gathered reactions (2), the archive (12), the
/// element count, then 1 and `GetFrameBodyAbs` (7), the violation (2) and
/// the two Jacobian rows (count, then values) when the state allows, or 0.
/// 1: `IntLoadConstraint_C` on a zero Qc with DATA `c` and a clamp (none
/// for a negative value). 2: per element its node count, nodes and knots.
#[no_mangle]
pub extern "C" fn fea_iga_link_query(op: u32) -> usize {
    let input = Input::take();
    let out = LINKS.with_borrow(|l| -> Option<Vec<f64>> {
        let link = l.iga.as_ref()?;
        let state = l.state();
        match op {
            0 => {
                let mut out = vec![
                    link.active_element() as f64,
                    link.num_affected_coords() as f64,
                    link.num_constraints_bilateral() as f64,
                    link.tau(),
                    link.compiled_quirks() as u8 as f64,
                ];
                let c = link.attach_reference();
                let (p, q) = (c.position, c.rotation);
                out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                let (a, b) = (link.reaction_on_spline(), link.reaction_on_body());
                out.extend([a.x, a.y, a.z, b.x, b.y, b.z]);
                out.extend(link.state_gather_reactions());
                out.extend(link.archive_out());
                out.push(link.constrained_elements().len() as f64);
                let ready = (|| -> Result<Vec<f64>, LinkError> {
                    let f = link.frame_body_abs(&state)?;
                    let (p, q) = (f.position, f.rotation);
                    let mut r = vec![1., p.x, p.y, p.z, q.w, q.x, q.y, q.z];
                    r.extend(link.constraint_violation(&state)?);
                    let [j0, j1] = link.jacobian(&state)?;
                    r.push(j0.len() as f64);
                    r.extend(j0.iter().chain(&j1));
                    Ok(r)
                })();
                out.extend(ready.unwrap_or_else(|_| vec![0.]));
                Some(out)
            }
            1 => {
                let [c, clamp] = <[f64; 2]>::try_from(&input[..]).ok()?;
                let mut qc = [0.; 2];
                let clamp = (clamp >= 0.).then_some(clamp);
                link.load_constraint_c(&state, &mut qc, c, clamp).ok()?;
                Some(qc.to_vec())
            }
            2 => Some(
                link.constrained_elements()
                    .iter()
                    .flat_map(|e| {
                        std::iter::once(e.nodes().len() as f64)
                            .chain(e.nodes().iter().map(|&n| n as f64))
                            .chain(e.knots().iter().copied())
                    })
                    .collect(),
            ),
            _ => None,
        }
    });
    out.map_or(0, |o| {
        input.publish_within(o, 4 * MAX_IGA_ELEMENTS * (MAX_IGA_ORDER + 1))
    })
}
