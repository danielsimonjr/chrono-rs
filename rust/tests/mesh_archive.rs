//! By-value ChTriangleMeshConnected, exported with ChArchiveOutJSON.
use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, PropertyKind},
};

const CPP: &str = include_str!("mesh-archive.json");

#[test]
fn connected_archive_round_trip() {
    let a = ConnectedAsset::from_archive(CPP).unwrap();
    assert_eq!(a.filename, "assets/panel.obj");
    assert_eq!(
        a.mesh.vertices(),
        [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Y + Vec3::Z]
    );
    assert_eq!(a.mesh.faces(), [[0, 1, 2], [0, 2, 3]]);
    assert_eq!(a.normals, [Vec3::Z, Vec3::X]);
    assert_eq!(a.normal_indices, [[Some(0); 3], [Some(1); 3]]);
    assert_eq!(a.uv.len(), 5);
    assert_eq!(a.uv_indices[1], [3, 2, 4].map(Some));
    assert_eq!(a.face_colors().unwrap()[3], [0., 0., 1.]);
    assert_eq!(a.material_indices, [7, -1]);
    assert_eq!(a.vertex_properties[0].kind, PropertyKind::Scalar);
    assert_eq!(a.vertex_properties[0].name, "temperature");
    assert_eq!(a.vertex_properties[0].data, [12., 25., 30., 16.]);
    assert_eq!(a.vertex_properties[1].kind, PropertyKind::Quaternion);
    assert_eq!(a.vertex_properties[1].data[12..], [0., 0., 0., 1.]);
    assert_eq!(a.face_properties[0].kind, PropertyKind::Vector);
    assert_eq!(a.face_properties[0].data, [1., 2., -1., -3., 0., 0.5]);
    assert_eq!(a.face_properties[1].kind, PropertyKind::Color);
    assert_eq!(a.face_properties[1].data, [1., 0.25, 0.5, 0., 0.75, 1.]);
    let text = a.to_archive().unwrap();
    if let Some(path) = std::env::var_os("CHRONO_MESH_ARCHIVE_DUMP") {
        std::fs::write(path, &text).unwrap();
    }
    let b = ConnectedAsset::from_archive(&text).unwrap();
    assert_eq!(b.to_archive().unwrap(), text);
    assert_eq!(b.face_properties, a.face_properties);
    assert_eq!(b.vertex_properties, a.vertex_properties);

    // Color and quaternion tags belong to the first data item across
    // both geometry and properties, regardless of empty channels.
    let mut edited = ConnectedAsset::new(a.mesh.clone());
    edited.filename = "新しい.obj".into();
    edited.vertex_properties = vec![a.vertex_properties[1].clone(); 2];
    edited.face_properties = vec![a.face_properties[1].clone(); 2];
    let text = edited.to_archive().unwrap();
    assert_eq!(text.matches("_version_ChColor").count(), 1);
    assert_eq!(
        text.matches("_version_N6chrono12ChQuaternionIdEE").count(),
        1
    );
    let parsed = ConnectedAsset::from_archive(&text).unwrap();
    assert_eq!(parsed.filename, edited.filename);
    assert_eq!(parsed.vertex_properties, edited.vertex_properties);
    assert_eq!(parsed.face_properties, edited.face_properties);
    assert!(parsed.uv.is_empty());
}

#[test]
fn rejects_versions_aliases_unknown_properties_and_invalid_meshes() {
    let mut a = ConnectedAsset::from_archive(CPP).unwrap();
    let text = a.to_archive().unwrap();
    for (old, new) in [
        ("TRIANGLEMESH_CONNECTED", "SPHERE"),
        (
            "\"_version_ChTriangleMeshConnected\":0",
            "\"_version_ChTriangleMeshConnected\":1",
        ),
        ("\"_version_ChColor\":0,", ""),
        ("\"_type\":\"ChPropertyScalar\",", ""),
        ("ChPropertyScalar", "ChProperty"),
        ("1000000004", "1000000002"),
        ("_object_ID", "_reference_ID"),
        ("\"m_colors\"", "\"_external_ID\""),
        (
            "\"m_face_mat_indices\":[7,-1]",
            "\"m_face_mat_indices\":[1.25,-1]",
        ),
        ("\"x\":0", "\"x\":0,\"x\":0"),
        (
            "\"m_face_v_indices\":[{\"x\":0",
            "\"m_face_v_indices\":[{\"x\":7",
        ),
        (
            "\"m_face_col_indices\":[{\"x\":0",
            "\"m_face_col_indices\":[{\"x\":-1",
        ),
        ("[12,25,", "[12,"),
    ] {
        let bad = text.replacen(old, new, 1);
        assert_ne!(bad, text);
        assert!(ConnectedAsset::from_archive(&bad).is_none(), "{old}");
    }
    a.color_indices[0][0] = None;
    assert!(a.to_archive().is_none());
    a.color_indices[0][0] = Some(0);
    a.filename = "quoted\"file".into();
    assert!(a.to_archive().is_none());
    a.filename.clear();
    a.vertex_properties[0].data.pop();
    assert!(a.to_archive().is_none());
}
