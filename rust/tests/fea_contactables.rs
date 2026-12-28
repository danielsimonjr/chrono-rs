//! Replay the contactable proxies of the FEA contact surfaces (ChContactNodeXYZ,
//! ChContactNodeXYZRot, ChContactNodeFieldXYZ, ChContactSegmentXYZ,
//! ChContactSegmentXYZRot, ChContactTriangleXYZ, ChContactTriangleXYZRot,
//! ChContactTriangleFieldXYZ) against src/tests/rust/fea-contactables.sh.
use chrono_rs::fea::contact::{
    surface::{ContactSurface, SurfaceError, SurfaceKind},
    triangle_plane_uv, ContactError, ContactNode, ContactableType, NodeKind,
};
use chrono_rs::math::{Quat, Vec3};

// Closed-form arithmetic in the C++ order: the values agree to rounding.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-contactables.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn row(rows: &[Vec<f64>], proxy: usize, kind: usize, index: usize) -> &[f64] {
    rows.iter()
        .find(|r| r[0] == proxy as f64 && r[1] == kind as f64 && r[2] == index as f64)
        .unwrap_or_else(|| panic!("row {proxy} {kind} {index}"))
}

static WORST: std::sync::Mutex<f64> = std::sync::Mutex::new(0.);

fn near(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    let mut worst = WORST.lock().unwrap();
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!((a - e).abs() <= TOL, "{what}[{i}]: {a} vs {e}");
        *worst = worst.max((a - e).abs());
    }
}

fn v3(r: &[f64], k: usize) -> Vec3 {
    Vec3::new(r[k], r[k + 1], r[k + 2])
}

fn flat(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

const POINTS: [[f64; 3]; 4] = [
    [0.31, 0.27, 0.42],
    [-0.45, 0.6, -0.2],
    [1.3, -0.4, 0.05],
    [0.1, 1.2, 0.9],
];

struct Fixture {
    cloud: ContactSurface,
    segments: ContactSurface,
    mesh: ContactSurface,
}

/// The nodes of the generator: three xyz nodes, three xyzrot nodes, three
/// field nodes and the two extra xyz nodes of the degenerate triangle, with
/// their states from the state blocks of the C++ proxies.
fn nodes(rows: &[Vec<f64>]) -> Vec<ContactNode> {
    let mut out = Vec::new();
    let block = |proxy: usize| row(rows, proxy, 0, 0);
    for (proxy, kind, ox, ow, fixed) in [
        (5, NodeKind::Xyz, [2, 9, 20], [1, 7, 15], 2),
        (6, NodeKind::XyzRot, [30, 40, 50], [25, 34, 43], 1),
        (7, NodeKind::FieldXyz, [60, 64, 68], [52, 56, 60], 0),
    ] {
        let r = block(proxy);
        let (np, nv) = (kind.pos_coords(), kind.vel_coords());
        let (xb, wb) = (18, 18 + 3 * np);
        for i in 0..3 {
            let mut n = ContactNode::new(kind, v3(r, xb + i * np));
            n.pos_dt = v3(r, wb + i * nv);
            if kind == NodeKind::XyzRot {
                let k = xb + i * np + 3;
                n.rot = Quat::new(r[k], r[k + 1], r[k + 2], r[k + 3]);
                n.ang_vel_local = v3(r, wb + i * nv + 3);
            }
            n.offset_x = ox[i];
            n.offset_w = ow[i];
            n.fixed = i == fixed;
            out.push(n);
        }
    }
    let r = block(8);
    for (i, (ox, ow)) in [(77, 69), (74, 66)].into_iter().enumerate() {
        let mut n = ContactNode::new(NodeKind::Xyz, v3(r, 18 + 3 * (i + 1)));
        n.offset_x = ox;
        n.offset_w = ow;
        out.push(n);
    }
    out
}

fn fixture(compiled_quirks: bool) -> Fixture {
    let rows = rows();
    let table = nodes(&rows);
    let make = |kind| {
        let mut s = ContactSurface::new(kind, None, Some(7));
        s.set_compiled_quirks(compiled_quirks);
        for n in &table {
            s.add_node(*n).unwrap();
        }
        s
    };
    let mut cloud = make(SurfaceKind::NodeCloud);
    for n in [0, 3, 7] {
        cloud.add_cloud_node(n, 0.001).unwrap();
    }
    let mut segments = make(SurfaceKind::SegmentSet);
    segments.add_segment([0, 1], [true, true], 0.).unwrap();
    segments.add_segment([3, 4], [true, true], 0.).unwrap();
    let mut mesh = make(SurfaceKind::Mesh);
    for t in [[0, 1, 2], [3, 4, 5], [6, 7, 8], [0, 9, 10]] {
        mesh.add_face(t, [None; 3], [true; 3], [true; 3], 0.)
            .unwrap();
    }
    Fixture {
        cloud,
        segments,
        mesh,
    }
}

impl Fixture {
    fn surface(&self, proxy: usize) -> (&ContactSurface, usize) {
        match proxy {
            0..=2 => (&self.cloud, proxy),
            3 | 4 => (&self.segments, proxy - 3),
            _ => (&self.mesh, proxy - 5),
        }
    }
}

#[test]
fn proxies_match_the_compiled_contactables() {
    let rows = rows();
    let mut f = fixture(true);
    f.segments.set_compiled_quirks(false);
    let p = row(&rows, 9, 5, 0);
    let plane = [
        Vec3::new(p[3], p[6], p[9]),
        Vec3::new(p[4], p[7], p[10]),
        Vec3::new(p[5], p[8], p[11]),
    ];
    let mut compared = 0;
    // Recorded from the uncorrected C++ rotational segment at 47d2a9b0d1.
    // Rows store the trial point, speed and the 12 entries of Q.
    let legacy_rows = [
        [
            0.3563849570033145,
            -0.21085241207214844,
            0.43749323155494046,
            -0.04905096660808432,
            0.30224956063268893,
            0.4867311072056239,
            0.8492354225961091,
            -1.132313896794812,
            0.39630986387818423,
            0.6507645774038908,
            -0.8676861032051878,
            0.3036901361218157,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
        [
            -0.15344003437313605,
            -0.4367029215792233,
            0.6289102035908238,
            0.362829525483304,
            -0.2714411247803163,
            0.928031634446397,
            0.44750763333654525,
            -1.3425229000096357,
            0.6265106866711633,
            0.3863128909504986,
            0.15557522864328985,
            -0.24261878228127406,
            0.0,
            0.0,
            0.0,
            0.052628607729782555,
            0.0030509178845018227,
            -0.02042649934977022,
        ],
    ];
    let archive = fixture(true);
    let old = archive.segments.contactable(1).unwrap();
    let mut reused = [0.; 12];
    for proxy in 0..9 {
        let (surface, index) = f.surface(proxy);
        let c = surface.contactable(index).unwrap();
        let r0 = row(&rows, proxy, 0, 0);
        let (np, nv) = (c.num_coords_pos(), c.num_coords_vel());
        assert_eq!(
            c.contactable_type().code() as f64,
            r0[3],
            "proxy {proxy} type"
        );
        assert_eq!(
            [np as f64, nv as f64],
            [r0[4], r0[5]],
            "proxy {proxy} coords"
        );
        assert_eq!(c.contactable_mass(), r0[6]);
        assert_eq!(c.is_contact_active() as u8 as f64, r0[7]);
        let tuple = c.constraint_tuple();
        for k in 0..3 {
            assert_eq!(
                tuple.get(k).map_or(0., |t| t.1 as f64),
                r0[8 + k],
                "proxy {proxy} tuple"
            );
        }
        let frame = c.collision_model_frame();
        let q = frame.rotation;
        near(
            &[
                frame.position.x,
                frame.position.y,
                frame.position.z,
                q.w,
                q.x,
                q.y,
                q.z,
            ],
            &r0[11..18],
            "frame",
        );
        let x = c.state_block_pos();
        let w = c.state_block_vel();
        near(&x, &r0[18..18 + np], &format!("proxy {proxy} pos block"));
        near(
            &w,
            &r0[18 + np..18 + np + nv],
            &format!("proxy {proxy} vel block"),
        );
        let dw: Vec<f64> = (0..nv)
            .map(|i| 0.01 * (i + 1) as f64 * if i % 2 == 1 { -1. } else { 1. })
            .collect();
        let xn = c.increment_state(&x, &dw).unwrap();
        near(
            &xn,
            &row(&rows, proxy, 1, 0)[3..],
            &format!("proxy {proxy} increment"),
        );
        let wn: Vec<f64> = (0..nv)
            .map(|i| w[i] + 0.05 * (i + 2) as f64 * if i % 3 != 0 { 1. } else { -1. })
            .collect();
        for (ip, p) in POINTS.iter().enumerate() {
            let r = row(&rows, proxy, 2, ip);
            let p = Vec3::new(p[0], p[1], p[2]);
            let (u, v) = match proxy {
                3 | 4 => (c.compute_u_from_p(p).unwrap(), 0.),
                5..=8 => c.compute_uv_from_p(p).unwrap(),
                _ => (0., 0.),
            };
            near(&[u, v], &r[3..5], &format!("proxy {proxy} point {ip} uv"));
            near(
                &flat(c.contact_point(p, &xn).unwrap()),
                &r[5..8],
                &format!("proxy {proxy} point {ip} contact point"),
            );
            near(
                &flat(c.contact_point_speed(p, &xn, &wn).unwrap()),
                &r[8..11],
                &format!("proxy {proxy} point {ip} speed"),
            );
            near(
                &flat(c.contact_point_speed_abs(p)),
                &r[11..14],
                &format!("proxy {proxy} point {ip} abs speed"),
            );
            let force = Vec3::new(1.5 - ip as f64, -2. + 0.5 * ip as f64, 0.7);
            let torque = if ip == 0 {
                Vec3::ZERO
            } else {
                Vec3::new(0.3, 0.2 * ip as f64, -0.4)
            };
            if proxy == 4 && ip < legacy_rows.len() {
                let expected = &legacy_rows[ip];
                near(
                    &flat(old.contact_point(p, &xn).unwrap()),
                    &expected[..3],
                    "archived position",
                );
                near(
                    &flat(old.contact_point_speed(p, &xn, &wn).unwrap()),
                    &expected[3..6],
                    "archived speed",
                );
                old.compute_q(force, torque, p, &xn, &mut reused, 0)
                    .unwrap();
                near(&reused, &expected[6..], "archived force and torque");
                if ip == 1 {
                    // Zero torque writes node 2's force at offset 3. The old
                    // torque at offset 9 remains untouched in a reused output.
                    let first = POINTS[0];
                    old.compute_q(
                        Vec3::new(1.5, -2., 0.7),
                        Vec3::ZERO,
                        Vec3::new(first[0], first[1], first[2]),
                        &xn,
                        &mut reused,
                        0,
                    )
                    .unwrap();
                    near(&reused[..9], &legacy_rows[0][6..15], "archived zero torque");
                    near(&reused[9..], &expected[15..], "archived retained torque");
                }
            }
            let mut residual = vec![0.; 80];
            c.load_residual_f(force, torque, p, &mut residual).unwrap();
            near(
                &residual,
                &r[14..94],
                &format!("proxy {proxy} point {ip} residual"),
            );
            let mut q = vec![0.; 22];
            c.compute_q(force, torque, p, &xn, &mut q, 2).unwrap();
            near(&q, &r[94..116], &format!("proxy {proxy} point {ip} Q"));
            let jac = c.jacobian_for_contact_part(p, plane, ip % 2 == 1).unwrap();
            for (k, rowv) in [&jac.n, &jac.u, &jac.v].into_iter().enumerate() {
                let mut padded = rowv.clone();
                padded.resize(18, 0.);
                near(
                    &padded,
                    &r[116 + 18 * k..134 + 18 * k],
                    &format!("proxy {proxy} point {ip} jacobian {k}"),
                );
            }
            compared += 1;
        }
        if proxy >= 5 {
            let r = row(&rows, proxy, 3, 0);
            let head = [
                c.loadable_num_coords_pos().unwrap() as f64,
                c.loadable_num_coords_vel().unwrap() as f64,
                c.num_field_coords().unwrap() as f64,
                c.num_sub_blocks().unwrap() as f64,
            ];
            near(&head, &r[3..7], "loadable counts");
            for b in 0..3 {
                let got = [
                    c.sub_block_offset(b).unwrap() as f64,
                    c.sub_block_size(b).unwrap() as f64,
                    c.is_sub_block_active(b).unwrap() as u8 as f64,
                ];
                near(
                    &got,
                    &r[7 + 3 * b..10 + 3 * b],
                    &format!("proxy {proxy} block {b}"),
                );
            }
            assert_eq!(c.loadable_variables().unwrap().len() as f64, r[16]);
            let mut lx = vec![0.; 22];
            c.loadable_state_block_pos(1, &mut lx).unwrap();
            near(&lx, &r[17..39], "loadable pos block");
            let mut lw = vec![0.; 19];
            c.loadable_state_block_vel(1, &mut lw).unwrap();
            near(&lw, &r[39..58], "loadable vel block");
            let dv: Vec<f64> = (0..20)
                .map(|i| 0.02 * (i + 1) as f64 * if i % 2 == 1 { 1. } else { -1. })
                .collect();
            let mut lxn = vec![0.; 22];
            c.loadable_state_increment(1, &mut lxn, &lx, 2, &dv)
                .unwrap();
            near(
                &lxn,
                &r[58..80],
                &format!("proxy {proxy} loadable increment"),
            );
            for (k, (uu, vv)) in [(0.2, 0.3), (0.6, 0.1), (-0.1, 0.5)]
                .into_iter()
                .enumerate()
            {
                let r = row(&rows, proxy, 4, k);
                let nf = c.num_field_coords().unwrap();
                let force: Vec<f64> = (0..nf)
                    .map(|i| 1.25 * (i + 1) as f64 - 3.5 + k as f64)
                    .collect();
                let (mut qi, det_j) = c.compute_nf(uu, vv, &force).unwrap();
                qi.resize(18, 0.);
                near(&qi, &r[3..21], "ComputeNF");
                near(&[det_j], &r[21..22], "detJ");
                near(
                    &flat(c.compute_normal(uu, vv).unwrap()),
                    &r[22..25],
                    "normal",
                );
                assert_eq!(
                    c.is_triangle_integration_needed().unwrap() as u8 as f64,
                    r[25]
                );
            }
        }
    }
    assert_eq!(compared, 36);
    println!("largest error {:e}", *WORST.lock().unwrap());
}

#[test]
fn documented_rotation_node_and_segment() {
    let f = fixture(false);
    let quirky = fixture(true);
    // ChContactNodeXYZRot: ONE_6 with the full seven and six coordinates.
    let node = f.cloud.contactable(1).unwrap();
    assert_eq!(node.contactable_type(), ContactableType::One6);
    assert_eq!(
        quirky.cloud.contactable(1).unwrap().contactable_type(),
        ContactableType::One3
    );
    let n = f.cloud.nodes()[3];
    let x = node.state_block_pos();
    assert_eq!(
        x,
        vec![n.pos.x, n.pos.y, n.pos.z, n.rot.w, n.rot.x, n.rot.y, n.rot.z]
    );
    let w = node.state_block_vel();
    assert_eq!(&w[3..], &flat(n.ang_vel_local));
    // An increment of the full block keeps a unit rotation; the compiled
    // block of zeros gives the zero quaternion.
    let xn = node
        .increment_state(&x, &[0., 0., 0., 0.1, 0., 0.])
        .unwrap();
    let norm: f64 = xn[3..].iter().map(|v| v * v).sum::<f64>().sqrt();
    assert!((norm - 1.).abs() < 1e-12);
    let qx = quirky.cloud.contactable(1).unwrap().state_block_pos();
    assert_eq!(&qx[3..], &[0.; 4]);
    // ChContactSegmentXYZRot: the second node sits at offset 7 (6 for speeds).
    let seg = f.segments.contactable(1).unwrap();
    let x = seg.state_block_pos();
    let p = Vec3::new(0.7, 0.1, 0.5);
    let u = seg.compute_u_from_p(p).unwrap();
    let a = Vec3::new(x[0], x[1], x[2]);
    let b = Vec3::new(x[7], x[8], x[9]);
    let expected = a * (1. - u) + b * u;
    let got = seg.contact_point(p, &x).unwrap();
    assert!((got - expected).norm() < 1e-15);
    let quirk = quirky
        .segments
        .contactable(1)
        .unwrap()
        .contact_point(p, &x)
        .unwrap();
    assert!(
        (quirk - expected).norm() > 1e-3,
        "the archived C++ point reads the rotation of node 1"
    );
    let w = seg.state_block_vel();
    let speed = seg.contact_point_speed(p, &x, &w).unwrap();
    let ws = Vec3::new(w[0], w[1], w[2]) * (1. - u) + Vec3::new(w[6], w[7], w[8]) * u;
    assert!((speed - ws).norm() < 1e-15);
    // ContactComputeQ puts the force of node 2 at offset 6 and keeps it.
    let mut q = vec![0.; 12];
    seg.compute_q(
        Vec3::new(1., 2., 3.),
        Vec3::new(0., 0., 1.),
        p,
        &x,
        &mut q,
        0,
    )
    .unwrap();
    // Reuse the vector with a vanishing moment. The two old torque blocks must disappear.
    seg.compute_q(Vec3::new(1., 2., 3.), Vec3::ZERO, p, &x, &mut q, 0)
        .unwrap();
    assert_eq!(&q[3..6], &[0.; 3]);
    assert_eq!(&q[9..12], &[0.; 3]);
    let qu = seg.compute_u_from_p(p).unwrap();
    for k in 0..3 {
        assert!((q[6 + k] - [1., 2., 3.][k] * qu).abs() < 1e-15);
    }
}

#[test]
fn degenerate_triangle_and_rejections() {
    let f = fixture(true);
    // Collinear vertices: u = v = -1, so the first weight is 3.
    let t = f.mesh.contactable(3).unwrap();
    assert_eq!(
        t.compute_uv_from_p(Vec3::new(0.3, 0.2, 0.1)).unwrap(),
        (-1., -1.)
    );
    assert_eq!(
        triangle_plane_uv(Vec3::X, Vec3::ZERO, Vec3::X, Vec3::X * 2.),
        (-1., -1.)
    );
    let c = f.mesh.contactable(0).unwrap();
    let x = c.state_block_pos();
    assert_eq!(c.contact_point(Vec3::X, &x[..8]), Err(ContactError::Length));
    let mut bad = x.clone();
    bad[4] = f64::NAN;
    assert_eq!(c.contact_point(Vec3::X, &bad), Err(ContactError::NonFinite));
    let mut short = vec![0.; 16];
    assert_eq!(
        c.load_residual_f(Vec3::X, Vec3::ZERO, Vec3::X, &mut short),
        Err(ContactError::Index)
    );
    assert_eq!(short, vec![0.; 16], "a rejected residual is unchanged");
    let mut q = vec![0.; 9];
    assert_eq!(
        c.compute_q(Vec3::X, Vec3::ZERO, Vec3::X, &x, &mut q, 1),
        Err(ContactError::Index)
    );
    let seg = f.segments.contactable(0).unwrap();
    assert_eq!(
        seg.compute_uv_from_p(Vec3::X),
        Err(ContactError::NotTriangle)
    );
    assert_eq!(seg.num_field_coords(), Err(ContactError::NotTriangle));
    assert!(f
        .cloud
        .contactable(0)
        .unwrap()
        .compute_u_from_p(Vec3::X)
        .is_none());
    assert!(f.mesh.contactable(9).is_none());
    // Ownership, nodes and containers.
    assert_eq!(c.node(2), Some(2));
    assert_eq!(c.node(3), None);
    assert_eq!(c.pos(1), Some(f.mesh.nodes()[1].pos));
    assert_eq!(c.owns_node(0), Some(true));
    assert_eq!(c.owns_edge(2), Some(true));
    assert_eq!(seg.owns_edge(0), None);
    assert_eq!(c.physics_item(), Some(7));
    assert!(c.has_contact_surface());
    let mut mesh = f.mesh.clone();
    mesh.set_node_ownership(0, [false, true, false]).unwrap();
    mesh.set_edge_ownership(0, [true, false, false]).unwrap();
    mesh.set_contact_surface(0, false).unwrap();
    let c = mesh.contactable(0).unwrap();
    assert_eq!(
        (c.owns_node(0), c.owns_node(1), c.owns_edge(1)),
        (Some(false), Some(true), Some(false))
    );
    assert_eq!(c.physics_item(), None);
    assert!(!c.has_contact_surface());
    mesh.set_nodes(0, &[1, 2, 0]).unwrap();
    assert_eq!(mesh.contactable(0).unwrap().node(0), Some(1));
    let before = mesh.proxies().to_vec();
    assert_eq!(
        mesh.set_nodes(0, &[1, 2, 3]),
        Err(SurfaceError::Node),
        "mixed kinds"
    );
    assert_eq!(mesh.set_nodes(0, &[1, 2]), Err(SurfaceError::Node));
    assert_eq!(
        mesh.set_edge_ownership(9, [true; 3]),
        Err(SurfaceError::Proxy)
    );
    assert_eq!(mesh.proxies(), &before[..]);
    let mut segs = f.segments.clone();
    assert_eq!(
        segs.set_edge_ownership(0, [true; 3]),
        Err(SurfaceError::Kind)
    );
}
