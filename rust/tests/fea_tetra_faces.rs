//! Replay ChTetrahedronFace on the four faces of a tetrahedron against
//! src/tests/rust/fea-tetra-faces.sh: GetNode, ShapeFunctions and the
//! ChLoadableUV interface through `TetrahedronFace::loadable`.
use chrono_rs::fea::contact::{ContactError, ContactNode, NodeKind, TetrahedronFace};
use chrono_rs::math::Vec3;

// Closed-form arithmetic in the C++ order: the values agree to rounding.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-tetra-faces.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn near(actual: &[f64], expected: &[f64], what: &str, worst: &mut f64) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!((a - e).abs() <= TOL, "{what}[{i}]: {a} vs {e}");
        *worst = worst.max((a - e).abs());
    }
}

fn table(rows: &[Vec<f64>]) -> Vec<ContactNode> {
    rows.iter()
        .filter(|r| r[0] == -1.)
        .map(|r| {
            let mut n = ContactNode::new(NodeKind::Xyz, Vec3::new(r[2], r[3], r[4]));
            n.pos_dt = Vec3::new(r[5], r[6], r[7]);
            n.offset_x = r[8] as usize;
            n.offset_w = r[9] as usize;
            n.fixed = r[10] == 1.;
            n
        })
        .collect()
}

#[test]
fn faces_match_the_compiled_class() {
    let rows = rows();
    let table = table(&rows);
    let row = |f: usize, k: usize| {
        rows.iter()
            .find(|r| r[0] == f as f64 && r[1] == k as f64)
            .unwrap()[2..]
            .to_vec()
    };
    let mut worst = 0f64;
    for f in 0..4 {
        // The table holds the compiled node-order normal.
        let mut face = TetrahedronFace::new([0, 1, 2, 3], f).unwrap();
        face.set_compiled_quirks(true);
        assert_eq!(face.face(), f);
        let mut info: Vec<f64> = (0..3).map(|i| face.node(i).unwrap() as f64).collect();
        assert_eq!(face.node(3), None);
        info.extend(TetrahedronFace::shape_functions(0.2, 0.3));
        near(&info, &row(f, 0), "nodes", &mut worst);

        let l = face.loadable(&table).unwrap();
        let mut out = vec![
            l.loadable_num_coords_pos().unwrap() as f64,
            l.loadable_num_coords_vel().unwrap() as f64,
            l.num_field_coords().unwrap() as f64,
            l.num_sub_blocks().unwrap() as f64,
        ];
        for b in 0..3 {
            out.extend([
                l.sub_block_offset(b).unwrap() as f64,
                l.sub_block_size(b).unwrap() as f64,
                l.is_sub_block_active(b).unwrap() as u8 as f64,
            ]);
        }
        out.push(l.loadable_variables().unwrap().len() as f64);
        let mut x = vec![0.; 22];
        l.loadable_state_block_pos(1, &mut x).unwrap();
        let mut w = vec![0.; 19];
        l.loadable_state_block_vel(1, &mut w).unwrap();
        let dv: Vec<f64> = (0..20)
            .map(|i| 0.02 * (i + 1) as f64 * if i % 2 == 1 { 1. } else { -1. })
            .collect();
        let mut xn = vec![0.; 22];
        l.loadable_state_increment(1, &mut xn, &x, 2, &dv).unwrap();
        out.extend(x);
        out.extend(w);
        out.extend(xn);
        near(&out, &row(f, 1), "loadable", &mut worst);

        for (k, (u, v)) in [(0.2, 0.3), (0.6, 0.1), (-0.1, 0.5)]
            .into_iter()
            .enumerate()
        {
            let force: Vec<f64> = (0..3)
                .map(|i| 1.25 * (i + 1) as f64 - 3.5 + k as f64)
                .collect();
            let (mut q, det_j) = l.compute_nf(u, v, &force).unwrap();
            let n = face.compute_normal(&table, u, v).unwrap();
            q.extend([
                det_j,
                n.x,
                n.y,
                n.z,
                l.is_triangle_integration_needed().unwrap() as u8 as f64,
            ]);
            near(&q, &row(f, 2 + k), "ComputeNF", &mut worst);
        }
    }
    println!("4 faces, largest error {worst:e}");
}

#[test]
fn rejects_other_faces_and_node_kinds() {
    assert_eq!(TetrahedronFace::new([0, 1, 2, 3], 4), None);
    let mut table = table(&rows());
    let face = TetrahedronFace::new([0, 1, 2, 3], 3).unwrap();
    assert!(TetrahedronFace::new([0, 1, 2, 9], 0)
        .unwrap()
        .loadable(&table)
        .is_none());
    table[1].kind = NodeKind::XyzRot;
    assert!(face.loadable(&table).is_none());
    table[1].kind = NodeKind::Xyz;
    let l = face.loadable(&table).unwrap();
    assert_eq!(l.compute_nf(0.2, 0.3, &[1., 2.]), Err(ContactError::Length));
    let mut short = vec![0.; 4];
    assert!(l.loadable_state_block_pos(0, &mut short).is_err());
}

// ChLoadableUV::ComputeNormal documents an outward normal for the boundary of
// a volume. ChTetrahedronFace::ComputeNormal (ChTetrahedronFace.h:160-165)
// returns the node-order normal, which points inward on a right-handed
// element: face 0 of nodes [2, 1, 3] of the unit tetrahedron gives
// -(1, 1, 1) / sqrt(3), toward node 0. The documented normal is the default;
// compiled_quirks gives the compiled one.
#[test]
fn normal_points_outward_unless_compiled_quirks() {
    let unit = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let s = 1. / 3f64.sqrt();
    for (handed, nodes) in [("right", [0, 1, 2, 3]), ("left", [0, 2, 1, 3])] {
        let table: Vec<ContactNode> = nodes
            .iter()
            .map(|&i| ContactNode::new(NodeKind::Xyz, unit[i]))
            .collect();
        let mut face = TetrahedronFace::new([0, 1, 2, 3], 0).unwrap();
        assert!(!face.compiled_quirks());
        let outward = face.compute_normal(&table, 0.2, 0.3).unwrap();
        assert!(
            (outward - Vec3::new(s, s, s)).norm() < 1e-15,
            "{handed}: {outward:?}"
        );
        face.set_compiled_quirks(true);
        let compiled = face.compute_normal(&table, 0.2, 0.3).unwrap();
        let node_order = face
            .loadable(&table)
            .unwrap()
            .compute_normal(0.2, 0.3)
            .unwrap();
        assert_eq!(compiled, node_order);
        let sign = if handed == "right" { -1. } else { 1. };
        assert!(
            (compiled - Vec3::new(s, s, s) * sign).norm() < 1e-15,
            "{handed}: {compiled:?}"
        );
    }
    let table: Vec<ContactNode> = unit
        .iter()
        .map(|&p| ContactNode::new(NodeKind::Xyz, p))
        .collect();
    assert_eq!(
        TetrahedronFace::new([0, 1, 2, 9], 3)
            .unwrap()
            .compute_normal(&table, 0., 0.),
        None
    );
}
