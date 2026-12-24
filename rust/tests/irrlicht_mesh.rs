//! ChIrrNodeShape triangle mesh snapshots captured by irrlicht-mesh.sh.
use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, IrrlichtMesh, TriangleMesh},
};

const RGBA: [[f32; 4]; 2] = [[1., 0.5, 0., 0.75], [0.25, 0., 1., 1.]];

fn patch() -> ConnectedAsset {
    let mut a = ConnectedAsset::new(
        TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., 0.75)],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap(),
    );
    a.normals = vec![Vec3::Z, Vec3::Z, Vec3::Z, Vec3::X];
    a.colors = vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [0.25, 0.5, 0.75]];
    a.uv = vec![[0., 0.125], [1., 0.125], [0., 0.75], [1., 0.75]];
    a
}
fn compare(b: &IrrlichtMesh, row: &str, mode: usize, k: usize, id: usize) {
    let mut actual = vec![
        mode as f64,
        k as f64,
        id as f64,
        f64::from(b.wireframe),
        f64::from(!b.wireframe),
        f64::from(b.backface_culling),
        b.vertices().len() as f64,
        b.indices().len() as f64,
    ];
    actual.extend(b.bounds().into_iter().flatten().map(f64::from));
    for v in b.vertices() {
        actual.extend(
            v.position
                .into_iter()
                .chain(v.normal)
                .chain(v.uv)
                .map(f64::from),
        );
        actual.push(f64::from(v.argb));
    }
    actual.extend(b.indices().iter().copied().map(f64::from));
    let expected: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
    assert_eq!(actual, expected);
}

#[test]
fn live_mesh_buffers() {
    let mut rows = include_str!("irrlicht-mesh.csv").lines();
    for mode in 0..3 {
        let mut a = patch();
        let mut fixed = a.irrlicht_mesh(true, false, false).unwrap();
        if mode == 2 {
            a.material_indices = vec![1, 0];
            a.uv_indices = a.mesh.faces().iter().map(|f| f.map(Some)).collect();
            a.uv_indices[1][2] = None;
        }
        for k in 0..3 {
            if k == 1 {
                let mut vertices = a.mesh.vertices().to_vec();
                vertices[1].x = 3.;
                vertices[3].z = 2.;
                a.mesh.replace_vertices(vertices).unwrap();
                a.normals[1] = Vec3::Y;
                a.colors[1] = [0.25, 0.5, 0.];
                a.uv[1] = [0.25, 0.25];
                if mode != 1 {
                    a.normal_indices = vec![[0, 0, 0].map(Some), [0, 3, 0].map(Some)];
                    a.color_indices = vec![[2, 1, 0].map(Some), [1, 0, 3].map(Some)];
                    a.uv_indices = a.mesh.faces().iter().map(|f| f.map(Some)).collect();
                }
                if mode == 2 {
                    a.material_indices = vec![0, 0];
                }
            }
            if k == 2 && mode == 0 {
                a.colors.clear();
                a.color_indices.clear();
                a.uv.clear();
                a.uv_indices.clear();
            }
            if k == 2 && mode == 2 {
                a.uv_indices[1][0] = Some(2);
            }
            match mode {
                0 => compare(
                    &a.irrlicht_mesh(false, k != 0, k != 0).unwrap(),
                    rows.next().unwrap(),
                    mode,
                    k,
                    0,
                ),
                1 => {
                    if k != 0 {
                        assert!(fixed.update(&a, &[2 * k - 1]));
                    }
                    assert!(fixed.fixed_connectivity());
                    compare(&fixed, rows.next().unwrap(), mode, k, 0);
                }
                _ => {
                    for (id, b) in a.irrlicht_materials(&RGBA).unwrap().iter().enumerate() {
                        compare(b, rows.next().unwrap(), mode, k, id);
                    }
                }
            }
        }
        if mode == 1 {
            assert_eq!(fixed.bounds()[1], [1., 1., 0.75]);
            assert_eq!(fixed.current_bounds()[1], [3., 1., 2.]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejected_edits_leave_setup_intact() {
    let mut a = patch();
    let mut fixed = a.irrlicht_mesh(true, false, false).unwrap();
    let before = fixed.clone();
    a.normals[0] = Vec3::Y;
    assert!(!fixed.update(&a, &[0, 4]));
    a.mesh.replace_faces(vec![[0, 2, 1], [1, 3, 2]]).unwrap();
    assert!(!fixed.update(&a, &[0]));
    assert_eq!(fixed, before);
    assert!(a.irrlicht_materials(&RGBA).is_none());
    a.material_indices = vec![-1, 0];
    assert!(a.irrlicht_materials(&RGBA).is_none());
    a.normal_indices = vec![[None; 3]; 2];
    assert!(a.irrlicht_mesh(false, true, false).is_none());
}
