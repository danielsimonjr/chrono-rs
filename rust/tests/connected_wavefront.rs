use chrono_rs::{
    math::Vec3,
    surface::{ConnectedAsset, ConnectedMeshBuilder, Triangle},
};

const TRACE: &str = include_str!("connected-wavefront.csv");
const OBJ: &str = include_str!("connected-wavefront.obj.txt");

fn check(step: usize, asset: Option<&ConnectedAsset>) {
    let expected: Vec<f64> = TRACE
        .lines()
        .nth(step)
        .unwrap()
        .split(',')
        .map(|x| x.parse().unwrap())
        .collect();
    let mut actual = vec![step as f64];
    if let Some(a) = asset {
        actual.extend(
            [
                a.mesh.vertices().len(),
                a.normals.len(),
                a.mesh.faces().len(),
                a.normal_indices.len(),
            ]
            .map(|x| x as f64),
        );
        for p in a.mesh.vertices().iter().chain(&a.normals) {
            actual.extend([p.x, p.y, p.z]);
        }
        actual.extend(a.mesh.faces().iter().flatten().map(|&i| i as f64));
        actual.extend(
            a.normal_indices
                .iter()
                .flatten()
                .map(|i| i.map_or(-1., |v| v as f64)),
        );
    } else {
        actual.extend([0.; 4]);
    }
    assert_eq!(actual, expected);
}

#[test]
fn mixed_normals_preserve_chrono_offsets_and_precision() {
    assert_eq!(TRACE.lines().count(), 6);
    let mut b = ConnectedMeshBuilder::default();
    assert_eq!(b.counts(), [0; 3]);
    check(0, b.build().as_ref());
    for (i, v) in [
        Vec3::new(-0., 0., 0.),
        Vec3::X / 3.,
        Vec3::X + Vec3::Y,
        Vec3::Y,
        Vec3::new(1.23e-7, -2.5e8, 999999.5),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(b.add_vertex(v), Some(i));
    }
    for (i, n) in [
        Vec3::Z * 2.,
        Vec3::new(0., -0.0001, 1.),
        Vec3::new(-1.234567, 0., 1.),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(b.add_normal(n), Some(i));
    }
    assert_eq!(b.add_face([0, 1, 2], Some([2, 0, 1])), Some(0));
    assert_eq!(b.add_face([0, 2, 3], Some([0, 2, 0])), Some(1));
    let first = b.build().unwrap();
    check(1, Some(&first));
    b.clear();
    assert_eq!(b.counts(), [0; 3]);
    check(2, b.build().as_ref());
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    assert_eq!(b.add_triangle(Triangle([z, x + z, y + z])), Some(0));
    assert_eq!(b.add_triangle(Triangle([y + z, x + z, x + y + z])), Some(1));
    let second = b.build().unwrap();
    check(3, Some(&second));
    b.clear();
    for v in [
        Vec3::new(1., 2., 3.),
        Vec3::new(2., 2., 3.),
        Vec3::new(2., 3., 3.),
    ] {
        b.add_vertex(v).unwrap();
    }
    b.add_normal(z).unwrap();
    b.add_normal(Vec3::new(0.00009999995, 0., 0.999999))
        .unwrap();
    b.add_face([2, 0, 1], Some([1, 0, 1])).unwrap();
    let third = b.build().unwrap();
    check(4, Some(&third));
    let text = ConnectedAsset::write_wavefront(&[first, second, third]).unwrap();
    assert_eq!(text, OBJ);
    let reloaded = ConnectedAsset::from_obj(&text, true, false).unwrap();
    check(5, Some(&reloaded));
    assert_eq!(ConnectedAsset::write_wavefront(&[reloaded]).unwrap(), text);
}

#[test]
fn invalid_edits_are_atomic_and_partial_normal_ids_are_explicit() {
    let mut b = ConnectedMeshBuilder::default();
    b.add_triangle(Triangle([Vec3::ZERO, Vec3::X, Vec3::Y]))
        .unwrap();
    assert_eq!(b.add_face([0, 1, 3], None), None);
    assert_eq!(b.add_face([0, 1, 2], Some([0, 0, 0])), None);
    assert_eq!(b.add_normal(Vec3::new(f64::INFINITY, 0., 1.)), None);
    assert_eq!(
        b.add_triangle(Triangle([Vec3::new(f64::NAN, 0., 0.); 3])),
        None
    );
    assert_eq!(b.counts(), [3, 0, 1]);
    let mut a = b.build().unwrap();
    a.normals = vec![Vec3::Z; 3];
    assert!(ConnectedAsset::write_wavefront(std::slice::from_ref(&a))
        .unwrap()
        .ends_with("f 1//1 2//2 3//3\n"));
    a.normal_indices = vec![[None, Some(2), Some(1)]];
    assert!(ConnectedAsset::write_wavefront(std::slice::from_ref(&a))
        .unwrap()
        .ends_with("f 1 2//3 3//2\n"));
    a.normal_indices[0][2] = Some(3);
    assert!(ConnectedAsset::write_wavefront(&[a]).is_none());
    assert!(ConnectedAsset::write_wavefront(&[]).is_none());
    b.add_face([0, 0, 1], None).unwrap();
    assert!(b.build().is_none());
}

#[test]
fn append_budget_is_checked_before_writing_any_corners() {
    let mut builder = ConnectedMeshBuilder::default();
    for i in 0..65534 {
        assert_eq!(builder.add_vertex(Vec3::ZERO), Some(i));
    }
    assert!(builder
        .add_triangle(Triangle([Vec3::ZERO, Vec3::X, Vec3::Y]))
        .is_none());
    assert_eq!(builder.counts(), [65534, 0, 0]);
    assert_eq!(builder.add_vertex(Vec3::X), Some(65534));
    assert_eq!(builder.add_vertex(Vec3::Y), Some(65535));
    assert!(builder.add_vertex(Vec3::Z).is_none());
    assert_eq!(builder.add_face([0, 65534, 65535], None), Some(0));
    let asset = builder.build().unwrap();
    assert_eq!(ConnectedAsset::TYPE_NAME, "TRIANGLEMESH_CONNECTED");
    assert!(ConnectedAsset::write_wavefront(&[asset.clone(), asset]).is_none());
}
