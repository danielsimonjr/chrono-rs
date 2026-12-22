use chrono_rs::{
    math::Vec3,
    mbd_matrix::Matrix,
    surface::{Triangle, TriangleSoup},
};

const OBJ: &str =
    "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv .125 .25 .75\ng panel\nf 1 2 3 4\ng side\nf -1 -3 -2";
const ARCHIVE: &str = include_str!("triangle-soup.json");
const TRACE: &str = include_str!("triangle-soup.csv");

fn binary() -> Vec<u8> {
    let mut bytes = vec![0; 80];
    bytes.extend(2u32.to_le_bytes());
    for corners in [
        [0f32, 0., 0., 2., 0., 0., 0., 1., 0.],
        [2., 0., 0., 0., 1., 0., 0., 0., -0.5],
    ] {
        for x in [0., 0., 1.].into_iter().chain(corners) {
            bytes.extend(x.to_le_bytes());
        }
        bytes.extend([0, 0]);
    }
    bytes
}

fn check(step: usize, soup: &TriangleSoup) {
    let expected: Vec<f64> = TRACE
        .lines()
        .nth(step)
        .unwrap()
        .split(',')
        .map(|x| x.parse().unwrap())
        .collect();
    let mut actual = vec![step as f64, soup.triangles().len() as f64];
    for t in soup.triangles() {
        for p in t.0 {
            actual.extend([p.x, p.y, p.z]);
        }
    }
    if let Some(b) = soup.bounds() {
        for p in [b.min, b.max] {
            actual.extend([p.x, p.y, p.z]);
        }
    }
    assert_eq!(actual, expected);
}

#[test]
fn ordered_faces_match_chrono_files_and_archive() {
    assert_eq!(TRACE.lines().count(), 10);
    let mut soup = TriangleSoup::from_obj(OBJ).unwrap();
    check(0, &soup);
    let stl = binary();
    check(1, &TriangleSoup::from_stl(&stl).unwrap());
    assert!(soup.add_triangle(Triangle([
        Vec3::new(3., 0., 0.),
        Vec3::new(2., 1., 0.),
        Vec3::new(1., 0., 1.)
    ])));
    assert!(soup.add_triangle(soup.triangles()[0]));
    check(2, &soup);
    assert!(soup.load_stl(&stl));
    check(3, &soup);
    assert!(soup.load_obj(OBJ));
    check(4, &soup);
    assert!(soup.transform(
        Vec3::new(0.25, -0.5, 1.),
        Matrix([[0., -2., 0.5], [1., 0., 0.], [0., 0.25, -0.5]])
    ));
    check(5, &soup);
    let copy = soup.clone();
    soup.clear();
    check(6, &soup);
    check(7, &copy);
    let mut restored = TriangleSoup::from_archive(ARCHIVE).unwrap();
    check(8, &restored);
    let encoded = copy.to_archive().unwrap();
    assert_eq!(TriangleSoup::from_archive(&encoded).unwrap(), restored);
    let mut t = restored.triangles()[2];
    t.0[0] = Vec3::new(4., -3., 1.);
    assert!(!restored.set_triangle(5, t));
    assert!(restored.set_triangle(2, t));
    check(9, &restored);
    let mesh = copy.indexed().unwrap();
    assert_eq!(mesh.vertices().len(), 7);
    for (&face, triangle) in mesh.faces().iter().zip(copy.triangles()) {
        assert_eq!(face.map(|i| mesh.vertices()[i]), triangle.0);
    }
}

#[test]
fn failed_updates_and_collapsed_faces_do_not_damage_soup() {
    let mut soup = TriangleSoup::from_stl(&binary()).unwrap();
    let before = soup.clone();
    assert!(!soup.load_obj("f 1 2 3"));
    assert!(!soup.load_stl(&binary()[..182]));
    assert!(!soup.transform(Vec3::ZERO, Matrix([[f64::MAX; 3]; 3])));
    assert!(!soup.add_triangle(Triangle([Vec3::new(f64::NAN, 0., 0.); 3])));
    assert_eq!(soup, before);
    assert!(soup.transform(Vec3::ZERO, Matrix([[0.; 3]; 3])));
    assert_eq!(soup.triangles(), &[Triangle::default(); 2]);
    assert!(soup.indexed().is_none());
    let mut stl = binary();
    stl[96..132].fill(0);
    assert!(soup.load_stl(&stl));
    assert_eq!(soup.triangles()[0], Triangle::default());
    assert!(soup.indexed().is_none());
    for document in [
        ARCHIVE.replace("TRIANGLEMESH_SOUP", "SPHERE"),
        ARCHIVE.replace("_version_ChTriangle\"", "bad\""),
        ARCHIVE.replace("\"p1\"", "\"p2\""),
    ] {
        assert!(TriangleSoup::from_archive(&document).is_none());
    }
    let empty = TriangleSoup::default();
    assert_eq!(
        TriangleSoup::from_archive(&empty.to_archive().unwrap()).unwrap(),
        empty
    );
    let mut full =
        TriangleSoup::new(vec![Triangle::default(); TriangleSoup::MAX_TRIANGLES]).unwrap();
    assert!(!full.add_triangle(Triangle::default()));
    assert!(!full.load_obj(OBJ));
    assert!(full.to_archive().is_none());
}
