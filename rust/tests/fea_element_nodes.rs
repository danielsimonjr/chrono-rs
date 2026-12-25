//! Replays src/tests/rust/fea-element-nodes.sh: the node bookkeeping and the `ChLoadable` interface of the 19 element
//! classes of `src/chrono/fea` with free nodes, a fixed node and a fixed slope, through `ElementNodes`.
use chrono_rs::fea::elements::{
    ElementClass, ElementNodes, FeaFrameNode, FeaNode, NodeKind, NodeRef,
};
use chrono_rs::math::{Frame, Quat, Vec3};
use std::collections::BTreeMap;

// Counts, offsets and the copied states of the vector nodes are equal. A frame node normalizes its quaternion again
// when it is built and keeps its angular velocity as a quaternion rate (measured 1.1e-16); its increment multiplies
// the exponential of the rotation (measured 1.1e-16).
const STATE: f64 = 1e-15;
const INCREMENT: f64 = 2e-15;

enum Node {
    Point(FeaNode),
    Frame(Box<FeaFrameNode>),
}

type Blocks = BTreeMap<usize, Vec<f64>>;

fn cases() -> BTreeMap<(usize, usize), Blocks> {
    let mut all: BTreeMap<_, Blocks> = BTreeMap::new();
    for line in include_str!("fea-element-nodes.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let case = all.entry((v[0] as usize, v[1] as usize)).or_default();
        assert!(case.insert(v[2] as usize, v[3..].to_vec()).is_none());
    }
    all
}

fn nodes(class: ElementClass, variant: usize, count: usize, values: &[f64]) -> Vec<Node> {
    let sizes = |n: usize| match class.node_kind(n) {
        None => (7, 6),
        Some(NodeKind::XyzP) => (4, 1),
        Some(NodeKind::Xyz) => (3, 3),
        Some(NodeKind::XyzD) => (6, 6),
        Some(NodeKind::XyzDD | NodeKind::Curv) => (9, 9),
        Some(NodeKind::XyzDDD) => (12, 12),
    };
    let mut rates = &values[(0..count).map(|n| sizes(n).0).sum()..];
    let mut at = 0;
    let made = (0..count)
        .map(|n| {
            let (np, nv) = sizes(n);
            let p = &values[at..at + np];
            at += np;
            let (r, rest) = rates.split_at(nv);
            rates = rest;
            let v = |s: &[f64], k: usize| Vec3::new(s[3 * k], s[3 * k + 1], s[3 * k + 2]);
            let offsets = (11 + 7 * n as u32, 3 + 5 * n as u32);
            let Some(kind) = class.node_kind(n) else {
                let q = Quat::new(p[3], p[4], p[5], p[6]);
                let mut f = FeaFrameNode::new(Frame::new(v(p, 0), q)).unwrap();
                f.set_pos_dt(v(r, 0)).unwrap();
                f.set_ang_vel_local(v(r, 1)).unwrap();
                f.set_offsets(offsets.0, offsets.1);
                f.set_fixed(variant == 1 && n == 1);
                return Node::Frame(Box::new(f));
            };
            let mut f = match kind {
                NodeKind::Xyz => FeaNode::xyz(v(p, 0)),
                NodeKind::XyzD => FeaNode::xyz_d(v(p, 0), v(p, 1)),
                NodeKind::XyzDD => FeaNode::xyz_dd(v(p, 0), v(p, 1), v(p, 2)),
                NodeKind::XyzDDD => FeaNode::xyz_ddd(v(p, 0), v(p, 1), v(p, 2), v(p, 3)),
                NodeKind::Curv => FeaNode::curv(v(p, 0), v(p, 1), v(p, 2)),
                NodeKind::XyzP => FeaNode::xyz_p(v(p, 0)),
            }
            .unwrap();
            if kind == NodeKind::XyzP {
                f.set_field_value(p[3]).unwrap();
                f.set_field_rate(r[0]).unwrap();
            } else {
                for k in 0..nv / 3 {
                    f.set_rate(k, v(r, k)).unwrap();
                }
            }
            if variant == 2 && n == 0 {
                f.set_block_fixed(f.num_blocks() - 1, true).unwrap();
            }
            if variant == 1 && n == 1 {
                f.set_fixed(true);
            }
            f.set_offsets(offsets.0, offsets.1);
            Node::Point(f)
        })
        .collect();
    assert!(rates.is_empty());
    made
}

fn refs(nodes: &[Node]) -> Vec<NodeRef<'_>> {
    nodes
        .iter()
        .map(|n| match n {
            Node::Point(n) => NodeRef::Point(n),
            Node::Frame(n) => NodeRef::Frame(n),
        })
        .collect()
}

fn dv(len: usize) -> Vec<f64> {
    (0..len)
        .map(|i| (if i % 2 == 1 { -0.01 } else { 0.01 }) * (i + 1) as f64)
        .collect()
}

#[test]
fn replays_the_compiled_classes() {
    let cases = cases();
    assert_eq!(cases.len(), 45);
    let (mut state, mut largest) = (0_f64, 0_f64);
    let mut classes = std::collections::BTreeSet::new();
    for ((c, variant), rows) in &cases {
        classes.insert(*c);
        let class = ElementClass::ALL[*c];
        let list = nodes(class, *variant, rows[&1][0] as usize, &rows[&0]);
        let el = ElementNodes::new(class, refs(&list))
            .unwrap()
            .with_compiled_quirks(true);
        assert_eq!(el.class(), class);
        let counts = [
            el.num_nodes(),
            el.num_coords_pos_level(),
            el.num_coords_pos_level_active(),
            el.loadable_num_coords_pos_level(),
            el.loadable_num_coords_vel_level(),
            el.num_field_coords(),
            el.num_sub_blocks(),
        ];
        assert_eq!(counts.map(|n| n as f64).to_vec(), rows[&1], "{class:?}");
        assert_eq!(rows[&2].len(), 6 * list.len());
        for (n, want) in rows[&2].chunks(6).enumerate() {
            let active = f64::from(u8::from(el.is_sub_block_active(n).unwrap()));
            let got = [
                el.node_num_coords_pos_level(n).unwrap() as f64,
                el.node_num_coords_pos_level_active(n).unwrap() as f64,
                f64::from(el.sub_block_offset(n).unwrap()),
                el.sub_block_size(n).unwrap() as f64,
                // The compiled brick reads past its node list for block 8.
                if class == ElementClass::HexaAncf3813x9 && n == 8 {
                    -1.
                } else {
                    active
                },
                n as f64,
            ];
            assert_eq!(got.to_vec(), want, "{class:?} node {n}");
            let same = match (el.node(n).unwrap(), &list[n]) {
                (NodeRef::Point(a), Node::Point(b)) => std::ptr::eq(a, b),
                (NodeRef::Frame(a), Node::Frame(b)) => std::ptr::eq(a, &**b),
                _ => false,
            };
            assert!(same);
        }
        let len = rows[&3].len();
        let (mut x, mut w, mut x_new) = (vec![-1.; len], vec![-1.; len], vec![0.5; len]);
        el.loadable_get_state_block_pos_level(2, &mut x).unwrap();
        el.loadable_get_state_block_vel_level(3, &mut w).unwrap();
        let copied = x.iter().zip(&rows[&3]).chain(w.iter().zip(&rows[&4]));
        for (got, want) in copied {
            state = state.max((got - want).abs());
            assert!(got == want || class.node_kind(0).is_none(), "{class:?}");
        }
        el.loadable_state_increment(2, &mut x_new, &x, 3, &dv(len))
            .unwrap();
        for (got, want) in x_new.iter().zip(&rows[&5]) {
            largest = largest.max((got - want).abs());
        }
        let variables: Vec<f64> = el
            .loadable_get_variables()
            .iter()
            .flat_map(|&(n, k)| [n as f64, k as f64])
            .collect();
        assert_eq!(variables, rows[&6], "{class:?}");
    }
    assert_eq!(classes.len(), ElementClass::ALL.len());
    println!("largest state error {state:e}, increment {largest:e}");
    assert!(state <= STATE, "{state:e}");
    assert!(largest <= INCREMENT, "{largest:e}");
}

#[test]
fn documented_results_replace_the_compiled_ones() {
    let cases = cases();
    let of = |class: ElementClass, variant: usize| {
        let c = ElementClass::ALL.iter().position(|&k| k == class).unwrap();
        let rows = &cases[&(c, variant)];
        (nodes(class, variant, rows[&1][0] as usize, &rows[&0]), rows)
    };
    // ChElementHexaANCF_3813.cpp:1830: every node of the compiled brick goes to the entries of node 1.
    let (list, rows) = of(ElementClass::HexaAncf3813, 0);
    let el = ElementNodes::new(ElementClass::HexaAncf3813, refs(&list)).unwrap();
    let len = rows[&3].len();
    let mut x_new = vec![0.5; len];
    el.loadable_state_increment(2, &mut x_new, &rows[&3], 3, &dv(len))
        .unwrap();
    let step = dv(len);
    for i in 0..24 {
        assert_eq!(x_new[2 + i], rows[&3][2 + i] + step[3 + i]);
        assert_eq!(rows[&5][2 + i] == 0.5, !(3..6).contains(&i));
    }
    // ChElementTetraCorot_4.h:306: 12 coordinates are declared for the four that the state blocks hold.
    let (list, rows) = of(ElementClass::TetraCorot4P, 0);
    let el = ElementNodes::new(ElementClass::TetraCorot4P, refs(&list)).unwrap();
    assert_eq!(el.loadable_num_coords_pos_level(), 4);
    assert_eq!(el.loadable_num_coords_vel_level(), 4);
    assert_eq!((rows[&1][3], rows[&1][4]), (12., 12.));
    assert_eq!(rows[&3][2..6], [3.5, 4.5, 5.5, 6.5]);
    assert_eq!(rows[&3][6], -1.);
    // GetNumCoordsPosLevelActive: the sum of the counts of the nodes, which the compiled classes report node by node.
    for &class in ElementClass::ALL.iter().filter(|c| c.is_ancf()) {
        for variant in 0..=2 {
            let c = ElementClass::ALL.iter().position(|&k| k == class).unwrap();
            if !cases.contains_key(&(c, variant)) {
                continue;
            }
            let (list, rows) = of(class, variant);
            let el = ElementNodes::new(class, refs(&list)).unwrap();
            let sum: f64 = rows[&2].chunks(6).map(|n| n[1]).sum();
            assert_eq!(el.num_coords_pos_level_active() as f64, sum, "{class:?}");
            // ChNodeFEAxyz and ChNodeFEAcurv count their coordinates also when they are fixed.
            let slopes = class.node_kind(0) != Some(NodeKind::Xyz);
            assert_eq!(sum < rows[&1][1], variant > 0 && slopes, "{class:?}");
        }
    }
}

#[test]
fn rejects_wrong_nodes_and_vectors() {
    let point = |x: f64| FeaNode::xyz(Vec3::new(x, 0., 0.)).unwrap();
    let list: Vec<FeaNode> = (0..11).map(|i| point(f64::from(i))).collect();
    let take = |n: usize| list[..n].iter().map(NodeRef::Point).collect::<Vec<_>>();
    let class = ElementClass::TetraCorot10;
    for n in [0, 9, 11] {
        assert!(ElementNodes::new(class, take(n)).is_none());
    }
    // A node of another kind, and frame nodes in place of position nodes.
    assert!(ElementNodes::new(ElementClass::CableAncf, take(2)).is_none());
    assert!(ElementNodes::new(ElementClass::BeamEuler, take(2)).is_none());
    let frame = FeaFrameNode::new(Frame::IDENTITY).unwrap();
    let frames = |n: usize| vec![NodeRef::Frame(&frame); n];
    assert!(ElementNodes::new(ElementClass::ShellBst, frames(3)).is_none());
    assert!(ElementNodes::new(ElementClass::BeamIga, frames(64)).is_some());
    assert!(ElementNodes::new(ElementClass::BeamIga, frames(65)).is_none());
    assert!(ElementNodes::new(ElementClass::BeamIga, frames(1)).is_none());

    let el = ElementNodes::new(class, take(10)).unwrap();
    assert!(el.node(10).is_none() && el.sub_block_offset(10).is_none());
    assert!(el.sub_block_size(10).is_none() && el.is_sub_block_active(10).is_none());
    assert!(el.node_num_coords_pos_level(10).is_none());
    assert!(el.node_num_coords_pos_level_active(10).is_none());
    let mut s = vec![7.; 30];
    assert!(el.loadable_get_state_block_pos_level(1, &mut s).is_none());
    assert!(el
        .loadable_get_state_block_vel_level(usize::MAX, &mut s)
        .is_none());
    let zero = vec![0.; 30];
    assert!(el
        .loadable_state_increment(0, &mut s, &zero[..29], 0, &zero)
        .is_none());
    assert!(el
        .loadable_state_increment(0, &mut s, &zero, 1, &zero)
        .is_none());
    assert!(el
        .loadable_state_increment(usize::MAX - 2, &mut s, &zero, 0, &zero)
        .is_none());
    // The last node overflows after the first nine were added.
    let mut large = zero.clone();
    large[29] = f64::MAX;
    assert!(el
        .loadable_state_increment(0, &mut s, &large, 0, &large)
        .is_none());
    assert_eq!(s, vec![7.; 30]);
    assert!(el
        .loadable_state_increment(0, &mut s, &zero, 0, &zero)
        .is_some());
    assert_eq!(s, zero);
}
