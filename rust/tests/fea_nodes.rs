//! Replays src/tests/rust/fea-nodes.sh: ChNodeFEAxyz, ChNodeFEAxyzD,
//! ChNodeFEAxyzDD, ChNodeFEAxyzDDD, ChNodeFEAxyzP and ChNodeFEAcurv run one
//! script of setters, queries and state hooks. Each row holds the case, the
//! operation code, the arguments and the outputs of the compiled class.
use chrono_rs::fea::elements::{node::MAX_ACCUMULATORS, FeaNode, NodeKind};
use chrono_rs::math::Vec3;
use chrono_rs::variables::canonical_archive;

const ARCHIVES: [&str; 6] = [
    include_str!("fea-nodes-0.json"),
    include_str!("fea-nodes-1.json"),
    include_str!("fea-nodes-2.json"),
    include_str!("fea-nodes-3.json"),
    include_str!("fea-nodes-4.json"),
    include_str!("fea-nodes-5.json"),
];

// Every value is a copy, a sum or a product of two or three inputs, in the
// C++ order: 1e-13 absolute is far below any change of the script.
const TOL: f64 = 1e-13;

fn v3(a: &[f64], i: usize) -> Vec3 {
    Vec3::new(a[i], a[i + 1], a[i + 2])
}

fn push(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn nodes() -> Vec<FeaNode> {
    let mut list = vec![
        FeaNode::xyz(Vec3::new(1., 2., 3.)).unwrap(),
        FeaNode::xyz_d(Vec3::new(-1., 0.5, 2.), Vec3::new(0.6, 0.8, 0.)).unwrap(),
        FeaNode::xyz_dd(Vec3::new(0.25, -2., 1.), Vec3::Y, Vec3::Z).unwrap(),
        FeaNode::xyz_ddd(Vec3::new(3., 1., -1.), Vec3::X, Vec3::Y, Vec3::Z).unwrap(),
        FeaNode::xyz_p(Vec3::new(0.5, -1., 2.)).unwrap(),
        FeaNode::curv(
            Vec3::new(0.1, 0.2, 0.3),
            Vec3::new(-0.4, 0.5, 0.6),
            Vec3::new(0.7, -0.8, 0.9),
        )
        .unwrap(),
    ];
    for n in &mut list {
        n.set_compiled_quirks(true);
    }
    list
}

// The state dump of the generator.
fn dump(n: &FeaNode) -> Vec<f64> {
    let mut o = Vec::new();
    let proxy = |o: &mut Vec<f64>, k: usize| {
        let v = n.variables(k).unwrap();
        o.extend(v.state());
        o.extend(v.force());
        o.push(f64::from(u8::from(v.is_disabled())));
    };
    match n.kind() {
        NodeKind::XyzP => {
            o.extend([n.field_value(), n.field_rate(), n.load(), n.mass().unwrap()]);
            proxy(&mut o, 0);
            push(&mut o, n.x0());
            o.push(f64::from(u8::from(n.is_fixed())));
        }
        NodeKind::Curv => {
            for k in 0..3 {
                push(&mut o, n.value(k).unwrap());
            }
            for k in 0..3 {
                push(&mut o, n.rate(k).unwrap());
            }
            for k in 0..3 {
                push(&mut o, n.acceleration(k).unwrap());
            }
            proxy(&mut o, 0);
            for k in 0..3 {
                o.extend(n.block_mass(k).unwrap());
            }
            o.push(f64::from(u8::from(n.is_fixed())));
        }
        _ => {
            for k in 0..n.num_blocks() {
                push(&mut o, n.value(k).unwrap());
                push(&mut o, n.rate(k).unwrap());
                push(&mut o, n.acceleration(k).unwrap());
                proxy(&mut o, k);
                if k == 0 {
                    o.push(n.mass().unwrap());
                } else {
                    o.extend(n.block_mass(k).unwrap());
                }
            }
            push(&mut o, n.x0());
            push(&mut o, n.force());
            o.push(f64::from(u8::from(n.is_fixed())));
            o.push(n.num_coords_pos_level_active() as f64);
        }
    }
    o
}

fn counts(n: &FeaNode) -> Vec<f64> {
    let b = |x: bool| f64::from(u8::from(x));
    let head = [
        n.num_coords_pos_level(),
        n.num_coords_vel_level(),
        n.num_coords_pos_level_active(),
        n.num_coords_vel_level_active(),
    ]
    .map(|x| x as f64);
    if matches!(n.kind(), NodeKind::XyzP | NodeKind::Curv) {
        return [&head[..], &[b(n.is_fixed())]].concat();
    }
    let tail = [
        n.loadable_num_coords_pos_level() as f64,
        n.loadable_num_coords_vel_level() as f64,
        n.num_field_coords() as f64,
        n.num_sub_blocks() as f64,
        f64::from(n.sub_block_offset(0)),
        n.sub_block_size(0) as f64,
        b(n.is_sub_block_active(0)),
        n.density(),
        b(n.is_fixed()),
        b(n.is_all_coords_active()),
    ];
    [&head[..], &tail[..]].concat()
}

fn fill(n: usize, base: f64, step: f64) -> Vec<f64> {
    (0..n).map(|i| base + step * i as f64).collect()
}

// Run one operation of the script by name and return its outputs.
fn run(n: &mut FeaNode, op: u32, a: &[f64]) -> Vec<f64> {
    let u = |i: usize| a[i] as usize;
    let mut o = Vec::new();
    match op {
        0 => {}
        1 => {
            let (mut x, mut v) = (vec![-9.; u(2)], vec![-9.; u(3)]);
            n.node_int_state_gather(u(0), &mut x, u(1), &mut v).unwrap();
            o = [x, v].concat();
        }
        2 => {
            let (nx, nv) = (u(2), u(3));
            n.node_int_state_scatter(u(0), &a[4..4 + nx], u(1), &a[4 + nx..4 + nx + nv])
                .unwrap();
        }
        3 => {
            let mut s = vec![-9.; u(1)];
            n.node_int_state_gather_acceleration(u(0), &mut s).unwrap();
            o = s;
        }
        4 => n
            .node_int_state_scatter_acceleration(u(0), &a[2..2 + u(1)])
            .unwrap(),
        5 | 34 => {
            let m = u(2);
            let mut xn = vec![-9.; m];
            let (x, dv) = (&a[3..3 + m], &a[3 + m..3 + 2 * m]);
            if op == 5 {
                n.node_int_state_increment(u(0), &mut xn, x, u(1), dv)
                    .unwrap();
            } else {
                n.loadable_state_increment(u(0), &mut xn, x, u(1), dv)
                    .unwrap();
            }
            o = xn;
        }
        6 => {
            let m = u(2);
            let mut dv = vec![-9.; m];
            n.node_int_state_get_increment(u(0), &a[3..3 + m], &a[3 + m..3 + 2 * m], u(1), &mut dv)
                .unwrap();
            o = dv;
        }
        7 | 8 => {
            let mut r = fill(u(1), 0.5, 1.);
            if op == 7 {
                n.node_int_load_residual_f(u(0), &mut r, a[2]).unwrap();
            } else {
                n.node_int_load_residual_f_applied(u(0), &mut r, a[2])
                    .unwrap();
            }
            o = r;
        }
        9 => {
            let mut r = fill(u(1), 0.5, 1.);
            n.node_int_load_residual_mv(u(0), &mut r, &a[3..3 + u(1)], a[2])
                .unwrap();
            o = r;
        }
        10 => {
            let (mut md, mut error) = (fill(u(1), 0., 0.25), 0.125);
            n.node_int_load_lumped_mass_md(u(0), &mut md, &mut error, a[2])
                .unwrap();
            o = md;
            o.push(error);
        }
        11 => {
            let m = u(1);
            n.node_int_to_descriptor(u(0), &a[2..2 + m], &a[2 + m..2 + 2 * m])
                .unwrap();
        }
        12 => {
            let mut v = vec![-9.; u(1)];
            n.node_int_from_descriptor(u(0), &mut v).unwrap();
            o = v;
        }
        13 => n.variables_fb_reset(),
        14 => n.variables_fb_load_forces(a[0]).unwrap(),
        15 => n.variables_qb_load_speed(),
        16 => n.variables_qb_set_speed(a[0]).unwrap(),
        17 => n.variables_fb_increment_mq(),
        18 => n.variables_qb_increment_position(a[0]).unwrap(),
        19 => n.set_fixed(a[0] != 0.),
        20 => n.set_block_fixed(u(0), a[1] != 0.).unwrap(),
        21 => match n.kind() {
            NodeKind::XyzP => n.set_field_value(a[1]).unwrap(),
            _ => n.set_value(u(0), v3(a, 1)).unwrap(),
        },
        22 => match n.kind() {
            NodeKind::XyzP => n.set_field_rate(a[1]).unwrap(),
            _ => n.set_rate(u(0), v3(a, 1)).unwrap(),
        },
        23 => {
            if n.kind() != NodeKind::XyzP {
                n.set_acceleration(u(0), v3(a, 1)).unwrap();
            }
        }
        24 => n.set_mass(a[0]).unwrap(),
        25 => n.set_block_mass(u(0), [a[1], a[2], a[3]]).unwrap(),
        26 => {
            if n.kind() != NodeKind::Curv {
                n.set_x0(v3(a, 0)).unwrap();
            }
        }
        27 => match n.kind() {
            NodeKind::XyzP => n.set_load(a[0]).unwrap(),
            NodeKind::Curv => {}
            _ => n.set_force(v3(a, 0)).unwrap(),
        },
        28 => n.relax(),
        29 => n.force_to_rest(),
        30 => n.setup_initial(),
        31 => o = counts(n),
        32 | 33 => {
            let mut s = vec![-9.; u(1)];
            if op == 32 {
                n.loadable_get_state_block_pos_level(u(0), &mut s).unwrap();
            } else {
                n.loadable_get_state_block_vel_level(u(0), &mut s).unwrap();
            }
            o = s;
        }
        35 => {
            let m = u(3);
            let mut q = vec![-9.; m];
            let det = n.compute_nf(v3(a, 0), &mut q, &a[4..4 + m]).unwrap();
            o = q;
            o.push(det);
        }
        36 => o = vec![n.add_accumulator().unwrap() as f64],
        37 => n.accumulate_force(u(0), v3(a, 1)).unwrap(),
        38 => n.empty_accumulator(u(0)).unwrap(),
        39 => push(&mut o, n.accumulated_force(u(0)).unwrap()),
        40 => {
            n.set_index(a[0] as u32);
            o = vec![f64::from(n.index())];
        }
        41 | 42 => {
            let list = if op == 41 {
                n.loadable_get_variables()
            } else {
                n.inject_variables()
            };
            o.push(list.len() as f64);
            o.extend(list.iter().map(|v| v.dof() as f64));
        }
        43 => n.set_offsets(a[0] as u32, a[1] as u32),
        44 => {
            o = vec![f64::from(u8::from(n.supports_checkpoint()))];
            let saved = n.save_internal_state();
            assert!(saved.is_empty());
            n.load_internal_state(&saved).unwrap();
            assert!(n.load_internal_state(&[1.]).is_none());
        }
        45 => {
            // The archive of the compiled class at this point of the script.
            let cpp = ARCHIVES[n.kind() as usize];
            assert_eq!(n.archive_json("node"), canonical_archive(cpp));
            if let Some(out) = std::env::var_os("CHRONO_FEA_NODES_EXPORT") {
                let path = std::path::Path::new(&out)
                    .join(format!("fea-nodes-{}.json", n.kind() as usize));
                std::fs::write(path, n.archive_json("node").unwrap()).unwrap();
            }
            let saved = n.clone();
            run(n, 21, &[0., 9., 9., 9.]);
            run(n, 22, &[0., 9., 9., 9.]);
            n.read_archive(cpp, "node").unwrap();
            assert_eq!(n, &saved);
        }
        _ => panic!("unknown operation {op}"),
    }
    if o.is_empty() && op != 36 {
        o = dump(n);
    }
    o
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-nodes.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[test]
fn replay_matches_the_compiled_node_classes() {
    let mut nodes = nodes();
    let mut worst = 0f64;
    let rows = rows();
    for (line, row) in rows.iter().enumerate() {
        let (case, op, nargs) = (row[0] as usize, row[1] as u32, row[2] as usize);
        let args = &row[3..3 + nargs];
        let expected = &row[3 + nargs..];
        let got = run(&mut nodes[case], op, args);
        assert_eq!(got.len(), expected.len(), "row {line}: op {op} case {case}");
        for (i, (g, e)) in got.iter().zip(expected).enumerate() {
            let err = (g - e).abs();
            worst = worst.max(err);
            assert!(
                err <= TOL,
                "row {line} op {op} case {case} entry {i}: {g} vs {e}"
            );
        }
    }
    assert!(rows.len() > 600);
    eprintln!("{} rows, largest error {worst:e}", rows.len());
}

#[test]
fn defaults_follow_the_cpp_constructors() {
    let d = FeaNode::new(NodeKind::XyzDDD);
    assert_eq!(d.value(1), Some(Vec3::X));
    assert_eq!(d.value(2), Some(Vec3::Y));
    assert_eq!(d.value(3), Some(Vec3::Z));
    assert_eq!(d.num_coords_pos_level_active(), 12);
    let mut e = d.clone();
    e.set_block_fixed(2, true).unwrap();
    e.update_active_coords();
    assert_eq!(e.num_coords_pos_level_active(), 6);
    assert_eq!(FeaNode::new(NodeKind::XyzDD).value(2), Some(Vec3::ZERO));
    assert_eq!(FeaNode::new(NodeKind::XyzD).value(1), Some(Vec3::X));
    assert_eq!(FeaNode::new(NodeKind::Xyz).mass(), Some(0.));
    assert_eq!(FeaNode::new(NodeKind::XyzP).field_value(), 0.);
    assert_eq!(FeaNode::new(NodeKind::Curv).block_mass(2), Some([0.; 3]));
    assert_eq!(FeaNode::new(NodeKind::Curv).mass(), None);
    let mut n = FeaNode::new(NodeKind::Xyz);
    assert!(n.set_total_mass(4.5).is_some());
    assert_eq!(n.total_mass(), 4.5);
    assert_eq!(n.offsets(), (0, 0));
    assert_eq!(n.applied_force(), Vec3::ZERO);
    assert_eq!(n.num_accumulators(), 0);
    assert_eq!(n.is_block_fixed(1), None);
    assert_eq!(FeaNode::new(NodeKind::XyzD).is_block_fixed(1), Some(false));
}

#[test]
fn rejected_calls_leave_the_node_unchanged() {
    for mut n in nodes() {
        let before = n.clone();
        // The field members of ChNodeFEAxyzP exist on no other node class.
        if n.kind() != NodeKind::XyzP {
            assert!(n.set_field_value(5.).is_none() && n.set_field_rate(5.).is_none());
            assert_eq!(n, before);
        }
        let reach = n.num_coords_pos_level();
        let mut short = vec![0.; reach - 1];
        let mut full = vec![0.; reach];
        assert!(n
            .node_int_state_gather(0, &mut short, 0, &mut full)
            .is_none());
        assert!(n.node_int_state_scatter(1, &full, 0, &full).is_none());
        assert!(n
            .node_int_state_scatter(0, &[f64::NAN; 12][..reach], 0, &full)
            .is_none());
        assert!(n
            .node_int_load_residual_mv(usize::MAX, &mut full, &short, 1.)
            .is_none());
        assert!(n.node_int_to_descriptor(0, &short, &full).is_none());
        assert!(n.node_int_from_descriptor(1, &mut full).is_none());
        assert!(n
            .node_int_load_residual_f(0, &mut full, f64::INFINITY)
            .is_none());
        assert!(n.variables_qb_set_speed(f64::NAN).is_none());
        assert!(n.variables_qb_increment_position(f64::NAN).is_none());
        assert!(n.variables_fb_load_forces(f64::NAN).is_none());
        assert!(n.set_value(9, Vec3::X).is_none());
        assert!(n.set_value(0, Vec3::new(f64::NAN, 0., 0.)).is_none());
        assert!(n.set_rate(0, Vec3::new(0., f64::INFINITY, 0.)).is_none());
        assert!(n.set_mass(f64::NAN).is_none());
        if n.kind() != NodeKind::Curv {
            assert!(n.set_block_mass(0, [1.; 3]).is_none());
        }
        assert!(n.set_block_fixed(0, true).is_none());
        assert!(n.empty_accumulator(0).is_none());
        assert!(n.accumulate_force(0, Vec3::X).is_none());
        assert!(n.compute_nf(Vec3::ZERO, &mut short, &full).is_none() || n.kind() == NodeKind::Xyz);
        assert_eq!(n, before, "{:?}", n.kind());
    }
    let mut n = FeaNode::new(NodeKind::Xyz);
    for i in 0..MAX_ACCUMULATORS {
        assert_eq!(n.add_accumulator(), Some(i));
    }
    // The applied force is the force of the node and every accumulator.
    n.set_force(Vec3::X).unwrap();
    n.accumulate_force(0, Vec3::Y).unwrap();
    n.accumulate_force(MAX_ACCUMULATORS - 1, Vec3::Z * 2.)
        .unwrap();
    assert_eq!(n.applied_force(), Vec3::new(1., 1., 2.));
    let full = n.clone();
    assert_eq!(n.add_accumulator(), None);
    assert!(n.accumulate_force(0, Vec3::new(f64::NAN, 0., 0.)).is_none());
    assert_eq!(n, full);
    assert!(FeaNode::new(NodeKind::XyzP).add_accumulator().is_none());
    assert!(FeaNode::new(NodeKind::Curv).set_force(Vec3::X).is_none());
    assert!(FeaNode::new(NodeKind::Xyz).set_load(1.).is_none());
    assert!(FeaNode::new(NodeKind::XyzP)
        .set_acceleration(0, Vec3::X)
        .is_none());
    assert!(FeaNode::xyz(Vec3::new(f64::NAN, 0., 0.)).is_none());
}

#[test]
fn a_fixed_third_gradient_keeps_its_acceleration_by_default() {
    // ChNodeFEAxyzDDD.cpp:145 writes the acceleration of a fixed third
    // gradient from entries that belong to the next node.
    let mut n = FeaNode::new(NodeKind::XyzDDD);
    n.set_block_fixed(3, true).unwrap();
    n.set_acceleration(3, Vec3::new(1., 2., 3.)).unwrap();
    let a: Vec<f64> = (0..12).map(f64::from).collect();
    n.node_int_state_scatter_acceleration(0, &a).unwrap();
    assert_eq!(n.acceleration(3), Some(Vec3::new(1., 2., 3.)));
    assert_eq!(n.acceleration(2), Some(Vec3::new(6., 7., 8.)));
    assert!(n.node_int_state_scatter_acceleration(0, &a[..9]).is_some());
    n.set_compiled_quirks(true);
    assert!(n.compiled_quirks());
    assert!(n.node_int_state_scatter_acceleration(0, &a[..9]).is_none());
    n.node_int_state_scatter_acceleration(0, &a).unwrap();
    assert_eq!(n.acceleration(3), Some(Vec3::new(9., 10., 11.)));
}

#[test]
fn archives_round_trip_and_reject_foreign_records() {
    for (kind, text) in ARCHIVES.into_iter().enumerate() {
        let mut node = nodes().swap_remove(kind);
        node.read_archive(text, "node").unwrap();
        let own = node.archive_json("other").unwrap();
        let mut copy = nodes().swap_remove(kind);
        copy.read_archive(&own, "other").unwrap();
        assert_eq!(copy.archive_json("node"), node.archive_json("node"));
        let before = copy.clone();
        assert!(copy.read_archive(text, "nodes").is_none());
        assert!(copy
            .read_archive(
                &text.replace("\"node\"", "\"node\", \"x\": 1, \"y\""),
                "node"
            )
            .is_none());
        assert!(copy
            .read_archive(&text.replacen(": 0,", ": 1,", 1), "node")
            .is_none());
        // A record of another node class.
        assert!(copy
            .read_archive(ARCHIVES[(kind + 1) % 6], "node")
            .is_none());
        assert!(copy.archive_json("").is_none());
        assert!(copy.read_archive(&" ".repeat(70_000), "node").is_none());
        assert_eq!(copy, before);
    }
}
