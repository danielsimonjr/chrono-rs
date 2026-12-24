//! Replays src/tests/rust/fea-node-rot.sh: a ChNodeFEAxyzrot runs a script of
//! setters, queries, state and solver hooks, loadable hooks, accumulators, its
//! checkpoint state and its archive. Each row holds the operation code, the
//! arguments and the outputs of the compiled class.
//!
//! Operation codes: 0 dump, 1 gather, 2 scatter, 3 and 4 acceleration gather
//! and scatter, 5 increment, 6 get increment, 7 and 8 residual F and F
//! applied, 9 residual Mv, 10 lumped mass, 11 and 12 to and from descriptor,
//! 13 to 18 the Variables hooks, 19 fixed, 21 to 23 position and its rates,
//! 24 mass, 25 inertia, 26 X0, 27 force, 28 relax, 29 force to rest, 31
//! counts, 32 and 33 state blocks, 34 loadable increment, 35 ComputeNF, 36 to
//! 38 accumulators, 40 index, 41 and 42 variables, 43 offsets, 44 checkpoint
//! support, 45 archive, 46 checkpoint state, 50 to 52 rotation and its rates,
//! 53 and 54 local angular velocity and acceleration, 55 torque, 56 local
//! accumulated torque.
use chrono_rs::fea::elements::{node_rot::MAX_ACCUMULATORS, FeaFrameNode};
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::variables::canonical_archive;

// Quaternion products, rotation vectors and sines differ from the compiled
// class by a few ulps; 1e-12 absolute on values below 50 is far below any
// change of a sign, factor or branch of the script.
const TOL: f64 = 1e-12;
const ARCHIVE: &str = include_str!("fea-node-rot.json");

fn v3(a: &[f64], i: usize) -> Vec3 {
    Vec3::new(a[i], a[i + 1], a[i + 2])
}
fn q4(a: &[f64], i: usize) -> Quat {
    Quat::new(a[i], a[i + 1], a[i + 2], a[i + 3])
}
fn push(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}
fn pushq(o: &mut Vec<f64>, q: Quat) {
    o.extend([q.w, q.x, q.y, q.z]);
}
fn fill(n: usize, base: f64, step: f64) -> Vec<f64> {
    (0..n).map(|i| base + step * i as f64).collect()
}

fn node() -> FeaFrameNode {
    let axis = Vec3::new(1., 2., -1.);
    let axis = axis * (1. / axis.norm_squared().sqrt());
    FeaFrameNode::new(Frame::new(
        Vec3::new(1., -2., 0.5),
        Quat::from_axis_angle(axis, 0.7),
    ))
    .unwrap()
}

fn dump(n: &FeaFrameNode) -> Vec<f64> {
    let mut o = Vec::new();
    push(&mut o, n.pos());
    pushq(&mut o, n.rot());
    push(&mut o, n.pos_dt());
    pushq(&mut o, n.rot_dt());
    push(&mut o, n.pos_dt2());
    pushq(&mut o, n.rot_dt2());
    push(&mut o, n.ang_vel_local());
    push(&mut o, n.ang_acc_local());
    let p = n.variables();
    o.extend(p.state);
    o.extend(p.force);
    o.push(f64::from(u8::from(p.disabled)));
    o.push(n.mass());
    o.extend(n.inertia().into_iter().flatten());
    push(&mut o, n.x0().position);
    pushq(&mut o, n.x0().rotation);
    let mut copy = n.clone();
    push(&mut o, copy.x0_ref().position);
    push(&mut o, n.force());
    push(&mut o, n.torque());
    o.push(f64::from(u8::from(n.is_fixed())));
    o
}

fn run(n: &mut FeaFrameNode, op: u32, a: &[f64]) -> Vec<f64> {
    let u = |i: usize| a[i] as usize;
    let b = |x: bool| f64::from(u8::from(x));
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
            let (nx, nv) = (u(2), u(3));
            let mut xn = vec![-9.; nx];
            let (x, dv) = (&a[4..4 + nx], &a[4 + nx..4 + nx + nv]);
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
            let (nx, nv) = (u(2), u(3));
            let mut dv = vec![-9.; nv];
            n.node_int_state_get_increment(
                u(0),
                &a[4..4 + nx],
                &a[4 + nx..4 + 2 * nx],
                u(1),
                &mut dv,
            )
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
        11 => n
            .node_int_to_descriptor(u(0), &a[2..2 + u(1)], &a[2 + u(1)..2 + 2 * u(1)])
            .unwrap(),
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
        21 => n.set_pos(v3(a, 0)).unwrap(),
        22 => n.set_pos_dt(v3(a, 0)).unwrap(),
        23 => n.set_pos_dt2(v3(a, 0)).unwrap(),
        24 => n.set_mass(a[0]).unwrap(),
        25 => n
            .set_inertia([[a[0], a[1], a[2]], [a[3], a[4], a[5]], [a[6], a[7], a[8]]])
            .unwrap(),
        26 => n.set_x0(Frame::new(v3(a, 0), q4(a, 3))).unwrap(),
        27 => n.set_force(v3(a, 0)).unwrap(),
        28 => n.relax(),
        29 => n.force_to_rest(),
        31 => {
            o = vec![
                n.num_coords_pos_level() as f64,
                n.num_coords_vel_level() as f64,
                n.num_coords_pos_level_active() as f64,
                n.num_coords_vel_level_active() as f64,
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
        }
        32 => {
            let mut s = vec![-9.; u(1)];
            n.loadable_get_state_block_pos_level(u(0), &mut s).unwrap();
            o = s;
        }
        33 => {
            let mut s = vec![-9.; u(1)];
            n.loadable_get_state_block_vel_level(u(0), &mut s).unwrap();
            o = s;
        }
        35 => {
            let mut q = vec![-9.; 6];
            let state = (a[9] != 0.).then(|| &a[10..17]);
            let det = n.compute_nf(v3(a, 0), &mut q, &a[3..9], state).unwrap();
            o = q;
            o.push(det);
        }
        36 => o = vec![n.add_accumulator().unwrap() as f64],
        37 => n.accumulate_wrench(u(0), v3(a, 1), Vec3::ZERO).unwrap(),
        56 => n.accumulate_wrench(u(0), Vec3::ZERO, v3(a, 1)).unwrap(),
        38 => n.empty_accumulator(u(0)).unwrap(),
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
            o.extend(list.iter().map(|&d| d as f64));
        }
        43 => n.set_offsets(a[0] as u32, a[1] as u32),
        44 => o = vec![b(n.supports_checkpoint())],
        45 => {
            assert_eq!(n.archive_json("node"), canonical_archive(ARCHIVE));
            let saved = n.clone();
            n.set_pos(Vec3::new(9., 9., 9.)).unwrap();
            n.set_force(Vec3::new(9., 9., 9.)).unwrap();
            n.read_archive(ARCHIVE, "node").unwrap();
            assert_eq!(n, &saved);
        }
        46 => {
            o = n.save_internal_state();
            n.set_rot_dt(Quat::new(9., 9., 9., 9.)).unwrap();
            n.set_rot_dt2(Quat::new(9., 9., 9., 9.)).unwrap();
            n.load_internal_state(&o.clone()).unwrap();
            o.extend(dump(n));
        }
        50 => n.set_rot(q4(a, 0)).unwrap(),
        51 => n.set_rot_dt(q4(a, 0)).unwrap(),
        52 => n.set_rot_dt2(q4(a, 0)).unwrap(),
        53 => n.set_ang_vel_local(v3(a, 0)).unwrap(),
        54 => n.set_ang_acc_local(v3(a, 0)).unwrap(),
        55 => n.set_torque(v3(a, 0)).unwrap(),
        _ => panic!("operation {op}"),
    }
    if o.is_empty() && op != 36 {
        o = dump(n);
    }
    o
}

#[test]
fn replay_matches_the_compiled_frame_node() {
    let rows: Vec<Vec<f64>> = include_str!("fea-node-rot.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut n = node();
    let mut worst = 0f64;
    for (line, row) in rows.iter().enumerate() {
        let (op, nargs) = (row[0] as u32, row[1] as usize);
        let (args, expected) = (&row[2..2 + nargs], &row[2 + nargs..]);
        let got = run(&mut n, op, args);
        assert_eq!(got.len(), expected.len(), "row {line} op {op}");
        for (i, (g, e)) in got.iter().zip(expected).enumerate() {
            worst = worst.max((g - e).abs());
            assert!(
                (g - e).abs() <= TOL,
                "row {line} op {op} entry {i}: {g} vs {e}"
            );
        }
    }
    assert!(rows.len() > 90);
    eprintln!("{} rows, largest error {worst:e}", rows.len());
}

#[test]
fn rejected_calls_leave_the_frame_node_unchanged() {
    let mut n = node();
    n.add_accumulator().unwrap();
    let before = n.clone();
    let (mut s6, mut s7) = (vec![0.; 6], vec![0.; 7]);
    assert!(n.node_int_state_gather(1, &mut s7, 0, &mut s6).is_none());
    assert!(n.node_int_state_scatter(0, &s7, 1, &s6).is_none());
    assert!(n
        .node_int_state_scatter(0, &[f64::NAN; 7], 0, &s6)
        .is_none());
    assert!(n
        .node_int_state_increment(0, &mut s6.clone(), &s7, 0, &s6)
        .is_none());
    assert!(n.node_int_load_residual_f(1, &mut s6, 1.).is_none());
    assert!(n.node_int_load_residual_f(0, &mut s6, f64::NAN).is_none());
    assert!(n.node_int_to_descriptor(0, &s6, &s6[..5]).is_none());
    assert!(n.variables_qb_set_speed(f64::INFINITY).is_none());
    assert!(n
        .compute_nf(Vec3::ZERO, &mut s6, &s7, Some(&[0.; 6]))
        .is_none());
    assert!(n.set_rot(Quat::new(f64::NAN, 0., 0., 0.)).is_none());
    assert!(n.set_mass(f64::NAN).is_none());
    assert!(n.load_internal_state(&[0.; 7]).is_none());
    assert!(n.accumulate_wrench(1, Vec3::X, Vec3::ZERO).is_none());
    assert!(n
        .accumulate_wrench(0, Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO)
        .is_none());
    assert!(n.read_archive(ARCHIVE, "other").is_none());
    assert!(n
        .read_archive(&ARCHIVE.replace("Torque", "Torques"), "node")
        .is_none());
    assert!(n.archive_json("").is_none());
    assert_eq!(n, before);
    for i in 1..MAX_ACCUMULATORS {
        assert_eq!(n.add_accumulator(), Some(i));
    }
    let full = n.clone();
    assert!(n.add_accumulator().is_none());
    assert_eq!(n, full);
    assert_eq!(n.accumulated_wrench(0), Some((Vec3::ZERO, Vec3::ZERO)));
    assert!(n.set_total_mass(1.5).is_some());
    assert_eq!(n.total_mass(), 1.5);
    assert_eq!(n.offsets(), (0, 0));
    assert_eq!(n.frame(), Frame::new(n.pos(), n.rot()));
    assert_eq!(FeaFrameNode::default().frame(), Frame::IDENTITY);
    // A round trip of the own archive.
    let mut copy = node();
    copy.read_archive(&n.archive_json("x").unwrap(), "x")
        .unwrap();
    assert_eq!(copy.archive_json("x"), n.archive_json("x"));
}
