//! Replays field-nodes.csv: ChField and ChFieldData of
//! src/chrono/fea/multiphysics (the scalar, vector, temperature, electric
//! potential, displacement and two-state generic fields) through
//! `chrono_rs::field::node_field`, with the gather and scatter of every
//! system vector, the residuals, the lumped mass, the descriptor exchange,
//! the removal and the iteration, and the ChNodeFEAfieldXYZ getters.
//!
//! Tolerance, declared before the comparison: exact (0). Every value is a
//! copy, a sum or one product of the inputs, in the order of the class.
//!
//! The class keeps its nodes in an unordered map, so its node order and
//! thus the offsets of the nodes differ from the insertion order of the
//! port. The table prints each vector node by node at the offsets of the
//! node, and the replay reads its own vectors at its own offsets; the
//! offsets themselves are compared as a set (the free nodes take the
//! slots 0, n, 2n, ... and a fixed node an offset within them).
use chrono_rs::field::node_field::{Error, FieldData, FieldKind, FieldNode, NodeField};
use chrono_rs::math::Vec3;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-nodes.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn kind(field: usize) -> FieldKind {
    [
        FieldKind::Scalar,
        FieldKind::Vector,
        FieldKind::Temperature,
        FieldKind::ElectricPotential,
        FieldKind::Displacement3D,
        FieldKind::Generic(2),
    ][field - 1]
}

fn nodes() -> [FieldNode; 3] {
    std::array::from_fn(|k| {
        let k = k as f64;
        FieldNode::new(Vec3::new(3. * k + 1., 3. * k + 2., 3. * k + 3.))
    })
}

#[derive(Default)]
struct Out {
    rows: Vec<Vec<f64>>,
}

impl Out {
    fn push(&mut self, row: impl IntoIterator<Item = f64>) {
        self.rows.push(row.into_iter().collect());
    }
    fn values(&mut self, field: usize, op: usize, k: usize, v: &[f64]) {
        self.push(
            [2., field as f64, op as f64, k as f64]
                .into_iter()
                .chain(v.iter().copied()),
        );
    }
}

fn data(f: &NodeField, k: usize) -> &FieldData {
    f.node_data(k).unwrap()
}

fn run(field: usize, out: &mut Out) {
    let nodes = nodes();
    let mut f = NodeField::new(kind(field)).unwrap();
    for (k, node) in nodes.iter().enumerate() {
        f.add_field_node(k, node).unwrap();
    }
    let n = f.num_field_coords_pos_level();
    for k in 0..3 {
        if kind(field) == FieldKind::Displacement3D {
            out.values(field, 0, k, data(&f, k).state());
        }
        let kf = k as f64;
        let d = f.node_data_mut(k).unwrap();
        let state: Vec<f64> = (0..n).map(|j| 10. * kf + j as f64 + 0.5).collect();
        let rate: Vec<f64> = (0..n).map(|j| -(10. * kf + j as f64) / 4.).collect();
        let load: Vec<f64> = (0..n).map(|j| kf + j as f64 / 10.).collect();
        d.set_state(&state).unwrap();
        d.set_state_dt(&rate).unwrap();
        d.set_load(&load).unwrap();
        if d.kind() == FieldKind::Displacement3D {
            d.set_pos_dt2(Vec3::new(3. * kf, 3. * kf - 1., 3. * kf - 2.))
                .unwrap();
            d.set_node_mass(1.5 + kf).unwrap();
        }
    }
    f.node_data_mut(1).unwrap().set_fixed(true);
    f.set_offsets(2, 1);
    f.setup();
    out.push([
        0.,
        field as f64,
        f.num_nodes() as f64,
        f.num_field_coords_pos_level() as f64,
        f.num_field_coords_vel_level() as f64,
        f64::from(u8::from(f.is_first_order_field())),
        f.num_coords_pos_level() as f64,
        f.num_coords_vel_level() as f64,
    ]);
    for k in 0..3 {
        let d = data(&f, k);
        out.push([
            1.,
            field as f64,
            k as f64,
            f64::from(u8::from(d.is_fixed())),
            (d.offset_pos_level().unwrap() - 2) as f64,
            (d.offset_vel_level().unwrap() - 1) as f64,
        ]);
    }
    let (nx, nv) = (
        2 + f.num_coords_pos_level() + 2,
        1 + f.num_coords_vel_level() + 2,
    );
    let ox = |f: &NodeField, k: usize| data(f, k).offset_pos_level().unwrap();
    let ov = |f: &NodeField, k: usize| data(f, k).offset_vel_level().unwrap();
    let free = |f: &NodeField, k: usize| !data(f, k).is_fixed();
    let free_nodes: Vec<usize> = (0..3).filter(|&k| free(&f, k)).collect();
    // Gather.
    let (mut x, mut v) = (vec![-1.; nx], vec![-1.; nv]);
    let t = f.int_state_gather(2, &mut x, 1, &mut v).unwrap();
    out.push([3., field as f64, 0., t]);
    let untouched = x.iter().chain(&v).filter(|&&e| e == -1.).count();
    out.push([3., field as f64, 2., untouched as f64]);
    for &k in &free_nodes {
        out.values(field, 1, k, &x[ox(&f, k)..ox(&f, k) + n]);
        out.values(field, 2, k, &v[ov(&f, k)..ov(&f, k) + n]);
    }
    // Scatter.
    for &k in &free_nodes {
        for j in 0..n {
            x[ox(&f, k) + j] = 100. + 10. * k as f64 + j as f64;
            v[ov(&f, k) + j] = 200. + 10. * k as f64 + j as f64;
        }
    }
    f.int_state_scatter(2, &x, 1, &v, 1.25).unwrap();
    out.push([3., field as f64, 1., f.time()]);
    for k in 0..3 {
        out.values(field, 3, k, data(&f, k).state());
        out.values(field, 4, k, data(&f, k).state_dt());
    }
    // Accelerations.
    let mut a = vec![-1.; nv];
    f.int_state_gather_acceleration(1, &mut a).unwrap();
    for &k in &free_nodes {
        out.values(field, 5, k, &a[ov(&f, k)..ov(&f, k) + n]);
    }
    for &k in &free_nodes {
        for j in 0..n {
            a[ov(&f, k) + j] = 300. + 10. * k as f64 + j as f64;
        }
    }
    f.int_state_scatter_acceleration(1, &a).unwrap();
    a.fill(-1.);
    f.int_state_gather_acceleration(1, &mut a).unwrap();
    for &k in &free_nodes {
        out.values(field, 6, k, &a[ov(&f, k)..ov(&f, k) + n]);
    }
    // Increments.
    let (mut xa, mut xn, mut dv) = (vec![0.; nx], vec![0.; nx], vec![0.; nv]);
    for &k in &free_nodes {
        for j in 0..n {
            xa[ox(&f, k) + j] = 10. * k as f64 + j as f64;
            dv[ov(&f, k) + j] = 0.5 - j as f64;
        }
    }
    f.int_state_increment(2, &mut xn, &xa, 1, &dv).unwrap();
    for &k in &free_nodes {
        out.values(field, 7, k, &xn[ox(&f, k)..ox(&f, k) + n]);
    }
    dv.fill(0.);
    for &k in &free_nodes {
        for j in 0..n {
            xn[ox(&f, k) + j] = 3. * k as f64 * j as f64;
            xa[ox(&f, k) + j] = k as f64 - j as f64;
        }
    }
    f.int_state_get_increment(2, &xn, &xa, 1, &mut dv).unwrap();
    for &k in &free_nodes {
        out.values(field, 8, k, &dv[ov(&f, k)..ov(&f, k) + n]);
    }
    // Residuals and masses.
    let mut r = vec![0.; nv];
    f.int_load_residual_f(1, &mut r, 2.5).unwrap();
    for &k in &free_nodes {
        out.values(field, 9, k, &r[ov(&f, k)..ov(&f, k) + n]);
    }
    r.fill(0.);
    let mut w = vec![0.; nv];
    for &k in &free_nodes {
        for j in 0..n {
            w[ov(&f, k) + j] = 1. + k as f64 + j as f64;
        }
    }
    f.int_load_residual_mv(1, &mut r, &w, -1.5).unwrap();
    for &k in &free_nodes {
        out.values(field, 10, k, &r[ov(&f, k)..ov(&f, k) + n]);
    }
    let mut md = vec![0.; nv];
    let err = f.int_load_lumped_mass_md(1, &mut md, 3.).unwrap();
    for &k in &free_nodes {
        out.values(field, 11, k, &md[ov(&f, k)..ov(&f, k) + n]);
    }
    out.push([3., field as f64, 3., err]);
    // Descriptor.
    let (mut vd, mut rd) = (vec![0.; nv], vec![0.; nv]);
    for &k in &free_nodes {
        for j in 0..n {
            vd[ov(&f, k) + j] = 7. * k as f64 + j as f64;
            rd[ov(&f, k) + j] = -(k as f64) - j as f64;
        }
    }
    f.int_to_descriptor(1, &vd, &rd).unwrap();
    for &k in &free_nodes {
        let (q, force) = data(&f, k).variables();
        out.values(field, 12, k, q);
        out.values(field, 13, k, force);
    }
    vd.fill(0.);
    f.int_from_descriptor(1, &mut vd).unwrap();
    for &k in &free_nodes {
        out.values(field, 14, k, &vd[ov(&f, k)..ov(&f, k) + n]);
    }
    for k in 0..3 {
        let d = data(&f, k);
        if let Some(p) = d.vpos() {
            out.values(field, 15, k, &[p.x, p.y, p.z]);
        }
        if let (Some(dummy), Some(value)) = (d.dummy(), d.temperature().or(d.potential())) {
            out.values(field, 16, k, &[dummy, value]);
        }
    }
    // Removal and iteration.
    assert!(f.remove_node(1));
    out.push([3., field as f64, 4., f.num_nodes() as f64]);
    out.push([
        3.,
        field as f64,
        5.,
        f64::from(u8::from(f.is_node_added(1))),
    ]);
    let count = f.iter().count();
    let sum: f64 = f.iter().map(|(_, d)| d.state().iter().sum::<f64>()).sum();
    out.push([3., field as f64, 6., count as f64]);
    out.push([3., field as f64, 7., sum]);
}

fn node_row(out: &mut Out) {
    let mut node = FieldNode::new(Vec3::new(1., 2., 3.));
    node.set_reference_pos(Vec3::new(-4., 5.5, 6.));
    node.relax();
    node.force_to_rest();
    node.set_fixed(true);
    let copy = node.compiled_copy();
    let (r, c) = (node.reference_pos(), copy.reference_pos());
    out.push([
        4.,
        r.x,
        r.y,
        r.z,
        f64::from(u8::from(node.is_fixed())),
        node.num_coords_pos_level() as f64,
        f64::from(u8::from(node.supports_checkpoint())),
        c.x,
        c.y,
        c.z,
    ]);
    assert_eq!(node.clone().reference_pos(), r, "Clone copies the position");
}

// The row with its offsets (row kind 1) reduced to what is independent of
// the node order: kind, field, node and fixed flag.
fn order_free(row: &[f64]) -> Vec<f64> {
    if row[0] == 1. {
        row[..4].to_vec()
    } else {
        row.to_vec()
    }
}

#[test]
fn nodes_replay() {
    let mut out = Out::default();
    for field in 1..=6 {
        run(field, &mut out);
    }
    node_row(&mut out);
    let expected = rows();
    assert_eq!(out.rows.len(), expected.len(), "row count");
    // Rows of one field come in a node order that differs between the two;
    // compare them as sorted lists.
    let sort = |rows: &[Vec<f64>]| {
        let mut r: Vec<Vec<f64>> = rows.iter().map(|r| order_free(r)).collect();
        r.sort_by(|a, b| a.partial_cmp(b).unwrap());
        r
    };
    let (a, b) = (sort(&out.rows), sort(&expected));
    for (x, y) in a.iter().zip(&b) {
        assert_eq!(x, y, "row");
    }
    // The offsets: per field, the free nodes take 0 and n (minus the field
    // offsets), the fixed node an offset within [0, n].
    for field in 1..=6 {
        let n = kind(field).num_coords_pos_level() as f64;
        for rows in [&out.rows, &expected] {
            let mut free: Vec<f64> = rows
                .iter()
                .filter(|r| r[0] == 1. && r[1] == field as f64 && r[3] == 0.)
                .flat_map(|r| [r[4], r[5]])
                .collect();
            free.sort_by(|a, b| a.partial_cmp(b).unwrap());
            assert_eq!(free, vec![0., 0., n, n], "field {field}");
            let fixed = rows
                .iter()
                .find(|r| r[0] == 1. && r[1] == field as f64 && r[3] == 1.)
                .unwrap();
            assert!(fixed[4] >= 0. && fixed[4] <= n && fixed[4] == fixed[5]);
        }
    }
    println!("{} rows, exact", out.rows.len());
}

#[test]
fn rejected_vectors_change_nothing() {
    let mut f = NodeField::new(FieldKind::Temperature).unwrap();
    for k in 0..3 {
        f.add_node(k).unwrap();
    }
    f.set_offsets(2, 1);
    f.setup();
    let before = f.clone();
    // Three temperatures from offset 1 need four values.
    let mut v = vec![-1.; 3];
    let mut x = vec![-1.; 10];
    assert_eq!(
        f.int_state_gather(2, &mut x, 1, &mut v),
        Err(Error::OutOfRange)
    );
    assert_eq!((x[2], v[1]), (-1., -1.));
    assert_eq!(
        f.int_state_scatter(2, &x, 1, &v, 3.),
        Err(Error::OutOfRange)
    );
    assert_eq!(f.int_load_residual_f(1, &mut v, 1.), Err(Error::OutOfRange));
    assert_eq!(f.int_to_descriptor(1, &x, &v), Err(Error::OutOfRange));
    assert_eq!(
        f.int_state_scatter_acceleration(0, &x),
        Ok(()),
        "temperature has no acceleration"
    );
    assert_eq!(f, before);
    assert_eq!(f.time(), 0.);
}

#[test]
fn data_accessors() {
    let mut d = FieldData::new(FieldKind::Displacement3D).unwrap();
    assert_eq!(d.kind(), FieldKind::Displacement3D);
    assert!(!d.is_first_order());
    assert_eq!((d.num_coords_pos_level(), d.num_coords_vel_level()), (3, 3));
    assert_eq!(d.offset_pos_level(), None);
    d.set_offset_pos_level(4);
    d.set_offset_vel_level(2);
    assert_eq!(
        (d.offset_pos_level(), d.offset_vel_level()),
        (Some(4), Some(2))
    );
    d.set_pos(Vec3::new(1., 2., 3.)).unwrap();
    d.set_pos_dt(Vec3::new(-1., 0., 1.)).unwrap();
    d.set_load3(Vec3::new(0., 0., -9.81)).unwrap();
    assert_eq!(d.pos(), Some(Vec3::new(1., 2., 3.)));
    assert_eq!(d.vpos(), d.pos(), "SetPos also sets Vpos");
    assert_eq!(d.pos_dt(), Some(Vec3::new(-1., 0., 1.)));
    d.set_pos_dt2(Vec3::new(0., 2., 0.)).unwrap();
    assert_eq!(d.pos_dt2(), Some(Vec3::new(0., 2., 0.)));
    assert_eq!(d.load3(), Some(Vec3::new(0., 0., -9.81)));
    assert_eq!(d.state_dt(), &[-1., 0., 1.]);
    assert_eq!(d.load(), &[0., 0., -9.81]);
    // A write of State() leaves Vpos.
    d.set_state(&[5., 6., 7.]).unwrap();
    assert_eq!(
        (d.pos(), d.vpos()),
        (Some(Vec3::new(5., 6., 7.)), Some(Vec3::new(1., 2., 3.)))
    );
    d.set_variables_state(&[1., 1., 1.]).unwrap();
    let mut v = vec![0.; 4];
    d.int_from_descriptor(1, &mut v).unwrap();
    assert_eq!(v, [0., 1., 1., 1.]);
    d.set_node_mass(2.).unwrap();
    assert_eq!(d.node_mass(), Some(2.));
    let mut md = vec![0.; 3];
    d.int_load_lumped_mass_md(0, &mut md, 0.5).unwrap();
    assert_eq!(md, [1., 1., 1.]);
    let mut p = FieldData::new(FieldKind::ElectricPotential).unwrap();
    p.set_state_dt(&[12.]).unwrap();
    p.set_state(&[0.25]).unwrap();
    assert!(p.is_first_order());
    assert_eq!(
        (p.potential(), p.dummy(), p.temperature()),
        (Some(12.), Some(0.25), None)
    );
    assert_eq!((p.pos_dt(), p.load3(), p.node_mass()), (None, None, None));
    // Generic data have no acceleration and no mass in their residuals.
    let g = FieldData::new(FieldKind::Generic(2)).unwrap();
    let mut a = vec![-1.; 2];
    g.int_state_gather_acceleration(0, &mut a).unwrap();
    let mut r = vec![0.; 2];
    g.int_load_residual_mv(0, &mut r, &[1., 1.], 1.).unwrap();
    assert_eq!((a, r), (vec![-1.; 2], vec![0.; 2]));
    let mut f = NodeField::new(FieldKind::Vector).unwrap();
    f.add_node(4).unwrap();
    f.update(0.5);
    f.force_to_rest();
    assert_eq!(f.time(), 0.5);
    assert!(f.iter_mut().all(|(n, d)| n == 4 && !d.is_fixed()));
    assert_eq!(f.kind(), FieldKind::Vector);
}
