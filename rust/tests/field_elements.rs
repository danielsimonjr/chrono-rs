//! Replays field-elements.csv: the queries of ChFieldElementTetrahedron4,
//! ChFieldElementHexahedron8, their faces ChFieldTetrahedron4Face and
//! ChFieldHexahedron8Face, the fallback ComputeJ of ChFieldElementLine and
//! ChFieldElementSurface, and the loadable wrappers
//! ChFieldElementLoadableVolume and ChFieldElementLoadableSurface of
//! src/chrono/fea/multiphysics, through `chrono_rs::field::deformation`
//! and `chrono_rs::field::face`.
//!
//! Tolerance, declared before the comparison: 4 ulp relative (1e-15 with
//! an absolute floor of 1e-15) for the Jacobians, normals and shape values,
//! which sum a few products in the order of the class; exact for counts,
//! flags, copied positions and states, and the state increment.
use chrono_rs::field::deformation::FieldElement;
use chrono_rs::field::face::{
    line_jacobian, surface_jacobian, FieldFace, FieldLoadable, LoadableElement,
    LINE_MANIFOLD_DIMENSIONS, SURFACE_MANIFOLD_DIMENSIONS,
};
use chrono_rs::field::node_field::{Error, FieldKind, NodeField};
use chrono_rs::math::Vec3;

const TOL: f64 = 1e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-elements.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn tet() -> FieldElement {
    let p = [
        (0.1, 0., 0.),
        (1.2, 0.1, -0.1),
        (0.2, 0.9, 0.1),
        (-0.1, 0.2, 1.1),
    ];
    FieldElement::Tetrahedron4(p.map(|(x, y, z)| Vec3::new(x, y, z)))
}

fn hex() -> FieldElement {
    let p = [
        (-1., -1., -1.),
        (1.1, -0.9, -1.),
        (1., 1.2, -0.9),
        (-1., 1., -1.1),
        (-0.9, -1., 1.),
        (1., -1.1, 1.2),
        (1.2, 1., 1.),
        (-1., 0.9, 1.),
    ];
    FieldElement::Hexahedron8(p.map(|(x, y, z)| Vec3::new(x, y, z)))
}

fn element(id: f64) -> FieldElement {
    if id == 1. {
        tet()
    } else {
        hex()
    }
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

fn compare(what: &str, got: &[f64], want: &[f64], tol: f64) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}: length");
    let mut worst = 0f64;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        if w.is_nan() {
            assert!(g.is_nan(), "{what}[{i}]: {g} against NaN");
            continue;
        }
        let e = (g - w).abs() / w.abs().max(1.);
        assert!(e <= tol, "{what}[{i}]: {g} against {w}");
        worst = worst.max(e);
    }
    worst
}

fn put_matrix(out: &mut Vec<f64>, j: &[[f64; 3]; 3]) {
    out.extend(j.iter().flatten());
}

fn element_row(e: &mut FieldElement) -> Vec<f64> {
    e.update();
    e.setup_initial();
    let mut out = vec![
        e.spatial_dimensions() as f64,
        e.manifold_dimensions() as f64,
        e.nodes().len() as f64,
        e.num_faces() as f64,
        flag(e.is_tetrahedron_integration_compatible()),
        flag(e.is_triangle_prism_integration_compatible()),
        e.default_order() as f64,
    ];
    for n in 0..e.nodes().len() {
        let p = e.node(n).unwrap();
        out.extend([p.x, p.y, p.z]);
    }
    out
}

fn face_row(f: &FieldFace, u: f64, v: f64, compiled_quirks: bool) -> Vec<f64> {
    let (j, r) = f.jacobian(u, v, compiled_quirks).unwrap();
    let mut out = vec![
        f.spatial_dimensions() as f64,
        f.manifold_dimensions() as f64,
        f.num_nodes() as f64,
        flag(f.is_triangle_integration_compatible()),
        r,
    ];
    put_matrix(&mut out, &j);
    let normal = f.normal(u, v).unwrap();
    out.extend([normal.x, normal.y, normal.z]);
    out.extend(f.shape(u, v));
    for n in 0..f.num_nodes() {
        let p = f.node(n).unwrap();
        out.extend([p.x, p.y, p.z]);
    }
    out.extend([
        flag(f.shape_derivatives(u, v).is_none()),
        flag(f.jacobian_inverse(u, v).is_none()),
        flag(f.quadrature_point_count(1).is_none()),
        flag(f.material_point_weight(1, 0).is_none()),
    ]);
    out
}

fn displacement_field(count: usize) -> NodeField {
    let mut field = NodeField::new(FieldKind::Displacement3D).unwrap();
    for k in 0..count {
        field.add_node(k).unwrap();
        let d = field.node_data_mut(k).unwrap();
        let k = k as f64;
        d.set_state(&[k, k + 0.1, k + 0.2]).unwrap();
        d.set_state_dt(&[-k, -k + 1., -k + 2.]).unwrap();
    }
    field
}

fn temperature_field(count: usize) -> NodeField {
    let mut field = NodeField::new(FieldKind::Temperature).unwrap();
    for k in 0..count {
        field.add_node(k).unwrap();
        let d = field.node_data_mut(k).unwrap();
        d.set_state(&[0.5 * k as f64]).unwrap();
        d.set_state_dt(&[300. + k as f64]).unwrap();
    }
    field
}

fn loadable_row(l: &FieldLoadable, field: &NodeField) -> Vec<f64> {
    let n = l.num_coords_pos_level(field);
    let volume = matches!(l.element(), LoadableElement::Volume(_));
    let mut out = vec![
        n as f64,
        l.num_coords_vel_level(field) as f64,
        if volume { l.density() } else { f64::NAN },
        flag(l.is_tetrahedron_integration_needed()),
        flag(l.is_triangle_prism_integration_needed()),
        flag(l.is_triangle_integration_needed()),
        l.variables(field).unwrap().len() as f64,
        l.num_field_coords(field) as f64,
    ];
    let mut x = vec![-1.; n + 2];
    let mut v = vec![-1.; n + 2];
    l.state_block_pos_level(field, 1, &mut x).unwrap();
    l.state_block_vel_level(field, 1, &mut v).unwrap();
    out.extend(&x);
    out.extend(&v);
    let mut xa = vec![0.; n + 2];
    let mut dv = vec![0.; n + 2];
    for i in 0..n {
        xa[2 + i] = 0.5 * i as f64;
        dv[1 + i] = 1. - i as f64;
    }
    let mut xn = vec![0.; n + 2];
    l.state_increment(field, 2, &mut xn, &xa, 1, &dv).unwrap();
    out.extend(&xn);
    out
}

fn loadable(id: f64, kind: f64) -> FieldLoadable {
    let e = element(id);
    if kind == 1. {
        FieldLoadable::new(LoadableElement::Volume(e), (0..e.nodes().len()).collect()).unwrap()
    } else {
        let f = e.face(1).unwrap();
        FieldLoadable::new(LoadableElement::Surface(f), f.node_indices()).unwrap()
    }
}

#[test]
fn element_face_and_loadable_queries_match_the_class() {
    let mut worst = 0f64;
    let mut count = [0usize; 5];
    for row in rows() {
        let section = row[0] as usize;
        count[section] += 1;
        let what = format!("{row:?}").chars().take(40).collect::<String>();
        match section {
            0 => {
                let got = element_row(&mut element(row[1]));
                compare(&what, &got, &row[2..], 0.);
            }
            1 => {
                let f = element(row[1]).face(row[2] as usize).unwrap();
                assert_eq!(f.face_id(), row[2] as usize);
                let got = face_row(&f, row[3], row[4], true);
                worst = worst.max(compare(&what, &got, &row[5..], TOL));
            }
            2 => {
                let (manifold, (j, r)) = if row[1] == 1. {
                    // One tangent: the second and third columns follow from it.
                    (
                        LINE_MANIFOLD_DIMENSIONS,
                        line_jacobian(
                            &[Vec3::new(0.5, 1., -1.), Vec3::new(2., 1.5, 0.)],
                            &[-0.5, 0.5],
                        )
                        .unwrap(),
                    )
                } else {
                    let nodes = [
                        Vec3::new(0., 0., 0.5),
                        Vec3::new(2., 0.5, 0.),
                        Vec3::new(0.5, 1.5, 1.),
                    ];
                    (
                        SURFACE_MANIFOLD_DIMENSIONS,
                        surface_jacobian(&nodes, &[[-1., -1.], [1., 0.], [0., 1.]], true).unwrap(),
                    )
                };
                let mut got = vec![manifold as f64, r];
                put_matrix(&mut got, &j);
                worst = worst.max(compare(&what, &got, &row[2..], TOL));
            }
            section => {
                // SetField is the field argument of each query: the same
                // wrapper answers for the temperature field in section 4.
                let nodes = element(row[1]).nodes().len();
                let field = if section == 3 {
                    displacement_field(nodes)
                } else {
                    temperature_field(nodes)
                };
                let got = loadable_row(&loadable(row[1], row[2]), &field);
                compare(&what, &got, &row[3..], 0.);
            }
        }
    }
    assert_eq!(count, [2, 16, 2, 4, 2]);
    println!("largest relative error {worst:e}");
}

/// The documented results where the compiled classes differ: the
/// tetrahedron face 3 takes its own tangents, and the surface fallback
/// returns the area scale.
#[test]
fn documented_face_jacobians_differ_from_the_compiled_quirks() {
    let e = tet();
    let f3 = e.face(3).unwrap();
    let (j, r) = f3.jacobian(0.2, 0.3, false).unwrap();
    let (jq, rq) = f3.jacobian(0.2, 0.3, true).unwrap();
    assert_ne!(j, jq);
    assert_ne!(r, rq);
    // The tangents of face 3 span its plane: both are normal to its normal.
    let n = f3.normal(0.2, 0.3).unwrap();
    for c in 0..2 {
        let t = Vec3::new(j[0][c], j[1][c], j[2][c]);
        assert!(t.dot(n).abs() < 1e-14, "tangent {c} leaves face 3");
    }
    let nodes = [
        Vec3::new(0., 0., 0.5),
        Vec3::new(2., 0.5, 0.),
        Vec3::new(0.5, 1.5, 1.),
    ];
    let d = [[-1., -1.], [1., 0.], [0., 1.]];
    let (j, r) = surface_jacobian(&nodes, &d, false).unwrap();
    let j0 = Vec3::new(j[0][0], j[1][0], j[2][0]);
    let j1 = Vec3::new(j[0][1], j[1][1], j[2][1]);
    assert_eq!(r, j0.cross(j1).norm());
    assert_eq!(surface_jacobian(&nodes, &d, true).unwrap().1, j0.norm());
    // Twice the area of the triangle.
    let area2 = (nodes[1] - nodes[0]).cross(nodes[2] - nodes[0]).norm();
    assert!((r - area2).abs() < 1e-15 * area2);
}

#[test]
fn element_face_and_loadable_reject_bad_input() {
    let e = tet();
    assert!(e.face(4).is_none() && hex().face(6).is_none());
    assert!(e.node(4).is_none());
    assert!(FieldFace::new(e, 4).is_none());
    assert!(line_jacobian(&[], &[]).is_none());
    assert!(line_jacobian(&[Vec3::ZERO], &[1., 2.]).is_none());
    assert!(line_jacobian(&[Vec3::new(f64::NAN, 0., 0.)], &[1.]).is_none());
    assert!(surface_jacobian(&[Vec3::ZERO], &[], false).is_none());
    // A wrapper takes one field node per element node.
    assert!(FieldLoadable::new(LoadableElement::Volume(e), vec![0, 1, 2]).is_none());
    let mut l = loadable(1., 1.);
    let before = l.clone();
    assert_eq!(
        l.set_element(LoadableElement::Volume(hex()), vec![0]),
        Err(Error::WrongKind)
    );
    assert_eq!(l, before);
    assert!(l
        .set_element(LoadableElement::Volume(hex()), (0..8).collect())
        .is_ok());
    assert_eq!(l.nodes().len(), 8);
    // A node missing from the field, and blocks out of range, leave the
    // output unchanged.
    let field = displacement_field(3);
    let l = loadable(1., 1.);
    let mut x = vec![7.; 14];
    assert_eq!(
        l.state_block_pos_level(&field, 1, &mut x),
        Err(Error::UnknownNode)
    );
    assert!(x.iter().all(|&v| v == 7.));
    let field = displacement_field(4);
    assert_eq!(
        l.state_block_vel_level(&field, 3, &mut x),
        Err(Error::OutOfRange)
    );
    assert!(x.iter().all(|&v| v == 7.));
    let (xa, dv) = (vec![0.; 14], vec![0.; 13]);
    assert_eq!(
        l.state_increment(&field, 2, &mut x, &xa, 2, &dv),
        Err(Error::OutOfRange)
    );
    assert!(x.iter().all(|&v| v == 7.));
    // The surface wrapper of a hexahedron face needs no triangle rule.
    let s = loadable(2., 2.);
    assert!(!s.is_triangle_integration_needed() && !s.is_tetrahedron_integration_needed());
}
