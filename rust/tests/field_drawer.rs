//! Replays field-drawer.csv: the triangle mesh of ChVisualModelMesh::Update
//! of src/chrono/fea/multiphysics/ChDrawer.h, built through
//! ChElementDrawerDispatcher, ChDrawerTetrahedron_4, ChDrawerHexahedron_8
//! and ChDrawer::AutoComputeNormals, by `chrono_rs::field::drawer`:
//! MeshModel::update, DrawerDispatcher, ElementDrawer::buffer_sizes,
//! ElementDrawer::update_buffers and auto_compute_normals. The class takes
//! the elements in the order of an unordered map; the replay adds them in
//! the order that row 1 of each case gives.
//!
//! Tolerance, declared before the comparison: indices and buffer sizes
//! exact; positions, normals and properties 4e-15 absolute (all of order
//! 1, measured 4.4e-16; the lengths of the port use hypot, the class a square root of the
//! sum of squares).
use chrono_rs::field::drawer::{
    auto_compute_normals, DrawMesh, DrawerDispatcher, ElementDrawer, MeshModel,
};
use chrono_rs::field::fe_model::FieldModel;
use chrono_rs::field::model::DeformationModel;
use chrono_rs::field::stress::{Elastic, StressMaterial};
use chrono_rs::field::visual::{NodeQuantity, VisualExtractor};
use chrono_rs::math::Vec3;

const TOLERANCE: f64 = 4e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-drawer.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn row(rows: &[Vec<f64>], tag: f64, case: f64) -> Vec<f64> {
    rows.iter()
        .find(|r| r[0] == tag && r[1] == case)
        .map(|r| r[2..].to_vec())
        .unwrap_or_default()
}

fn model(case: usize, order: &[f64]) -> DeformationModel {
    let mut at = [
        [0., 0., 0.],
        [0., 1., 0.],
        [1., 0., 0.],
        [0., 0., 1.],
        [1., 1., 1.],
        [2., 1., 1.],
        [2., 2., 1.],
        [1., 2., 1.],
        [1., 1., 2.],
        [2., 1., 2.],
        [2., 2., 2.],
        [1., 2., 2.],
    ]
    .map(|[x, y, z]| Vec3::new(x, y, z));
    if case == 4 {
        at[5] = at[4];
    }
    let stress = StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap());
    let mut m = DeformationModel::new(stress).unwrap();
    for (k, p) in at.iter().enumerate() {
        let kf = k as f64;
        let i = m.add_node(*p).unwrap();
        m.set_state(
            i,
            *p + Vec3::new(kf / 50., -kf / 100., kf / 200.),
            Vec3::new(kf, 1., -kf),
        )
        .unwrap();
    }
    for &n in order {
        if n == 4. {
            m.add_tetrahedron([0, 1, 2, 3]).unwrap();
        } else {
            m.add_hexahedron([4, 5, 6, 7, 8, 9, 10, 11]).unwrap();
        }
    }
    m
}

fn flat3(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

fn close(got: &[f64], want: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let mut worst = 0f64;
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let e = (g - w).abs();
        assert!(e <= TOLERANCE, "{what} {k}: {g} vs {w}");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn mesh_matches_the_class() {
    let rows = rows();
    let mut worst = 0f64;
    for case in 1..=4usize {
        let c = case as f64;
        let m = model(case, &row(&rows, 1., c));
        let mut mesh = MeshModel::new();
        if case >= 3 {
            let pos = VisualExtractor::Node(NodeQuantity::Pos);
            mesh.add_position_extractor(pos.clone()).unwrap();
            mesh.set_shrink_elements(true, 0.75).unwrap();
            mesh.add_scalar_property(pos.length().unwrap(), 0., 1., "len")
                .unwrap();
            mesh.add_vector_property(VisualExtractor::Node(NodeQuantity::PosDt), 0., 1., "speed")
                .unwrap();
        }
        let d = mesh.update(&m, false).unwrap();
        let sizes = [
            d.mesh.vertices.len(),
            d.mesh.vertex_indices.len(),
            d.mesh.normals.len(),
        ];
        assert_eq!(
            sizes.map(|s| s as f64).to_vec(),
            row(&rows, 0., c),
            "case {case} sizes"
        );
        let ints = |t: &[[usize; 3]]| t.iter().flatten().map(|&i| i as f64).collect::<Vec<_>>();
        assert_eq!(
            ints(&d.mesh.vertex_indices),
            row(&rows, 2., c),
            "case {case} vertex indices"
        );
        assert_eq!(
            ints(&d.mesh.normal_indices),
            row(&rows, 3., c),
            "case {case} normal indices"
        );
        worst = worst.max(close(
            &flat3(&d.mesh.vertices),
            &row(&rows, 4., c),
            "vertices",
        ));
        worst = worst.max(close(
            &flat3(&d.mesh.normals),
            &row(&rows, 5., c),
            "normals",
        ));
        if case >= 3 {
            worst = worst.max(close(&d.scalars[0], &row(&rows, 6., c), "scalar property"));
            worst = worst.max(close(
                &flat3(&d.vectors[0]),
                &row(&rows, 7., c),
                "vector property",
            ));
        }
    }
    println!("field_drawer: largest error {worst:.1e}");
}

#[test]
fn drawers_and_dispatcher_follow_the_class() {
    assert_eq!(ElementDrawer::Tetrahedron4.buffer_sizes(), (4, 4, 4));
    assert_eq!(ElementDrawer::Hexahedron8.buffer_sizes(), (8, 12, 24));
    // A dispatcher without the hexahedron drawer leaves the hexahedron out.
    let m = model(2, &[4., 8.]);
    let mut mesh = MeshModel::new();
    *mesh.element_dispatcher() = DrawerDispatcher::default();
    mesh.element_dispatcher()
        .register(ElementDrawer::Tetrahedron4);
    mesh.element_dispatcher()
        .register(ElementDrawer::Tetrahedron4);
    let d = mesh.update(&m, false).unwrap();
    assert_eq!((d.mesh.vertices.len(), d.mesh.normals.len()), (4, 4));
    let mut sizes = (1, 2, 3);
    for (_, e, _) in m.elements() {
        mesh.element_dispatcher()
            .increment_buffer_sizes(e, &mut sizes);
    }
    assert_eq!(sizes, (5, 6, 7));
    // Too small buffers: refused, mesh and offsets unchanged.
    let mut small = DrawMesh::with_sizes(8, 11, 24);
    let before = small.clone();
    let (mut v, mut t, mut n) = (0, 0, 0);
    assert!(ElementDrawer::Hexahedron8
        .update_buffers(&mut small, &mut v, &mut t, &mut n)
        .is_none());
    assert_eq!((small == before, v, t, n), (true, 0, 0, 0));
    assert!(auto_compute_normals(&mut small, 10, 0, 2, 1).is_none());
    assert_eq!(small, before);
    // Rejected settings leave the mesh model unchanged.
    let fresh = MeshModel::new();
    let mut m2 = fresh.clone();
    assert!(m2.set_shrink_elements(true, f64::NAN).is_none());
    assert!(m2
        .add_scalar_property(VisualExtractor::Node(NodeQuantity::Pos), 0., 1., "v")
        .is_none());
    assert!(m2
        .add_vector_property(
            VisualExtractor::Node(NodeQuantity::Temperature),
            0.,
            1.,
            "t"
        )
        .is_none());
    assert!(m2
        .add_position_extractor(VisualExtractor::Node(NodeQuantity::Temperature))
        .is_none());
    assert_eq!(m2, fresh);
    assert_eq!(fresh.shrink_elements(), (false, 0.8));
}
