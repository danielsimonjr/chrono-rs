//! Replay ChMeshSurface::AddFacesFromNodeSet against src/tests/rust/fea-mesh-surface.sh: the faces of two
//! tetrahedra, a hexahedron and a shell element picked by node sets, in element order.
use chrono_rs::fea::contact::mesh_surface::{
    MeshFace, MeshSurface, MeshSurfaceError, SurfaceElement, MAX_FACES,
};

const SETS: [&[usize]; 5] = [
    &[0, 1, 2, 3],
    &[5, 6, 7, 8, 9, 10, 11, 12],
    &[9, 10, 11, 12],
    &[1, 2, 3, 4, 0],
    &[],
];

fn mesh() -> Vec<SurfaceElement> {
    vec![
        SurfaceElement::Tetrahedron([0, 1, 2, 3]),
        SurfaceElement::Hexahedron([5, 6, 7, 8, 9, 10, 11, 12]),
        SurfaceElement::Tetrahedron([1, 2, 3, 4]),
        SurfaceElement::Shell,
    ]
}

fn encode(s: &MeshSurface) -> Vec<i64> {
    let mesh = s.mesh().unwrap();
    let mut out = vec![s.faces().len() as i64];
    for f in s.faces() {
        let kind = match f {
            MeshFace::Tetrahedron { .. } => 0,
            MeshFace::Hexahedron { .. } => 1,
            MeshFace::Shell { .. } => 2,
        };
        let nodes = f.nodes(mesh).unwrap();
        out.extend([kind, f.element() as i64]);
        out.extend((0..4).map(|k| nodes.get(k).map_or(-1, |&n| n as i64)));
    }
    out
}

#[test]
fn node_sets_match_the_compiled_surface() {
    let rows: Vec<Vec<i64>> = include_str!("fea-mesh-surface.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), SETS.len());
    for (k, set) in SETS.iter().enumerate() {
        let mut s = MeshSurface::new(Some(mesh())).unwrap();
        s.set_compiled_quirks(true);
        assert!(s.compiled_quirks());
        s.add_faces_from_node_set(set).unwrap();
        assert_eq!(encode(&s), rows[k][1..], "set {k}");
    }
}

#[test]
fn documented_node_test_covers_all_hexahedron_nodes() {
    let mut s = MeshSurface::new(Some(mesh())).unwrap();
    s.add_faces_from_node_set(SETS[1]).unwrap();
    let hexa: Vec<_> = s
        .faces()
        .iter()
        .filter(|f| matches!(f, MeshFace::Hexahedron { .. }))
        .collect();
    assert_eq!(hexa.len(), 6);
    let mut s = MeshSurface::new(Some(mesh())).unwrap();
    s.add_faces_from_node_set(SETS[2]).unwrap();
    assert_eq!(
        s.faces()[0],
        MeshFace::Hexahedron {
            element: 1,
            face: 5
        }
    );
    assert_eq!(
        s.faces()[0].nodes(s.mesh().unwrap()),
        Some(vec![9, 10, 11, 12])
    );
}

#[test]
fn add_face_set_mesh_and_rejections() {
    let mut s = MeshSurface::new(None).unwrap();
    assert_eq!(s.mesh(), None);
    assert_eq!(
        s.add_face(MeshFace::Shell { element: 3 }),
        Err(MeshSurfaceError::NoMesh)
    );
    assert_eq!(
        s.add_faces_from_node_set(&[0]),
        Err(MeshSurfaceError::NoMesh)
    );
    s.set_mesh(Some(mesh())).unwrap();
    assert_eq!(s.mesh().unwrap().len(), 4);
    s.add_face(MeshFace::Tetrahedron {
        element: 2,
        face: 1,
    })
    .unwrap();
    s.add_face(MeshFace::Tetrahedron {
        element: 2,
        face: 1,
    })
    .unwrap();
    assert_eq!(s.faces().len(), 2);
    let before = s.clone();
    for bad in [
        MeshFace::Tetrahedron {
            element: 1,
            face: 0,
        },
        MeshFace::Tetrahedron {
            element: 0,
            face: 4,
        },
        MeshFace::Hexahedron {
            element: 1,
            face: 6,
        },
        MeshFace::Shell { element: 0 },
        MeshFace::Shell { element: 9 },
    ] {
        assert_eq!(s.add_face(bad), Err(MeshSurfaceError::Face));
    }
    assert_eq!(
        s.set_mesh(Some(vec![SurfaceElement::Shell; MAX_FACES + 1])),
        Err(MeshSurfaceError::Limit)
    );
    assert_eq!(s, before);
    // The largest mesh of shells fills the face list; one more face is refused.
    let mut big = MeshSurface::new(Some(vec![SurfaceElement::Shell; MAX_FACES])).unwrap();
    big.add_faces_from_node_set(&[]).unwrap();
    assert_eq!(big.faces().len(), MAX_FACES);
    assert_eq!(
        big.add_face(MeshFace::Shell { element: 0 }),
        Err(MeshSurfaceError::Limit)
    );
    assert_eq!(
        big.add_faces_from_node_set(&[]),
        Err(MeshSurfaceError::Limit)
    );
    assert_eq!(big.faces().len(), MAX_FACES);
}
