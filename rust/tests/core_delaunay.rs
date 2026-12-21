//! Compare raw face order, connected winding, and independent normal indices
//! from the actual ChDelaunay2D build. First row is utest_CH_Delaunay2D.
use chrono_rs::{
    math::Vec3,
    surface::{bowyer_watson, ConnectedAsset, DelaunayError, MAX_DELAUNAY_POINTS},
};

fn points(row: &[f64]) -> Vec<Vec3> {
    row[4..4 + 3 * row[1] as usize]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect()
}

fn rows() -> impl Iterator<Item = Vec<f64>> {
    include_str!("core-delaunay.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
}

#[test]
fn exact_chrono_face_order_and_normals() {
    assert_eq!(rows().count(), 16);
    let mut total = 0;
    for (id, row) in rows().enumerate() {
        let p = points(&row);
        let n = row[3] as usize;
        total += n;
        assert_eq!(id, row[0] as usize);
        assert_eq!(row.len(), 4 + 3 * p.len() + 9 * n);
        let expected = row[4 + 3 * p.len()..].as_chunks::<9>().0;
        let raw = bowyer_watson(&p).unwrap();
        assert_eq!(raw.len(), n);
        let result = ConnectedAsset::delaunay_2d(&p);
        if row[2] == 0. {
            assert!(raw.is_empty());
            assert_eq!(result.unwrap_err(), DelaunayError::Empty);
            continue;
        }
        let asset = result.unwrap();
        assert!(asset.is_valid());
        assert_eq!(asset.mesh.vertices(), p);
        assert_eq!(asset.normals, vec![Vec3::Z; p.len()]);
        assert_eq!(asset.mesh.faces().len(), n);
        for (i, r) in expected.iter().enumerate() {
            assert_eq!(raw[i].map(|v| v as f64), r[..3], "cloud {id}, raw face {i}");
            assert_eq!(asset.mesh.faces()[i].map(|v| v as f64), r[3..6]);
            assert_eq!(asset.normal_indices[i].map(|v| v.unwrap() as f64), r[6..]);
        }
    }
    assert_eq!(total, 526);
}

// Independent monotone chain and shoelace area, without a supertriangle.
fn area(points: &[Vec3]) -> f64 {
    fn chain(points: impl Iterator<Item = Vec3>) -> Vec<Vec3> {
        let mut path: Vec<Vec3> = vec![];
        for c in points {
            while path.len() >= 2 {
                let b = path[path.len() - 1];
                let a = path[path.len() - 2];
                if (b - a).cross(c - a).z > 0. {
                    break;
                }
                path.pop();
            }
            path.push(c);
        }
        path.pop();
        path
    }
    let mut p = points.to_vec();
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let mut hull = chain(p.iter().copied());
    hull.extend(chain(p.iter().rev().copied()));
    hull.iter()
        .zip(hull.iter().cycle().skip(1))
        .map(|(&a, &b)| a.cross(b).z * 0.5)
        .sum()
}

#[test]
fn recover_missing_hull_faces_and_small_inputs() {
    for (id, row) in rows().enumerate() {
        let p = points(&row);
        let checked = ConnectedAsset::delaunay_hull(&p);
        if matches!(id, 4 | 6..=9) {
            // Duplicate, insufficient or collinear points.
            assert!(checked.is_err());
            continue;
        }
        let mesh = checked.unwrap().mesh;
        let hull_area = area(&p);
        assert!(
            (mesh.area() - hull_area).abs() < 2e-13 * hull_area,
            "cloud {id}"
        );
        let count = match id {
            10 | 11 => 1,
            12 => 6,
            14 | 15 => 187,
            _ => row[3] as usize,
        };
        assert_eq!(mesh.faces().len(), count);
        let edges = mesh.edge_faces();
        assert!(edges.values().all(|ids| ids.len() <= 2));
        assert_eq!(p.len() + count, edges.len() + 1);
        if id == 14 || id == 15 {
            assert_eq!(row[3], 186.);
            let original = ConnectedAsset::delaunay_2d(&p).unwrap();
            assert!(original.mesh.area() < 0.9995 * hull_area);
        }
    }
}

#[test]
fn offsets_limits_and_invalid_points() {
    let base = Vec3::new(1e10, -1e10, 0.);
    let square = [
        base,
        base + Vec3::X,
        base + Vec3::Y,
        base + Vec3::X + Vec3::Y,
    ];
    assert_eq!(
        ConnectedAsset::delaunay_hull(&square).unwrap().mesh.area(),
        1.
    );
    for point in [
        Vec3::Z,
        Vec3::new(f64::NAN, 0., 0.),
        Vec3::new(0., f64::INFINITY, 0.),
    ] {
        let p = [Vec3::ZERO, Vec3::X, point];
        assert_eq!(bowyer_watson(&p), Err(DelaunayError::InvalidPoint(2)));
        assert!(ConnectedAsset::delaunay_hull(&p).is_err());
    }
    assert_eq!(
        bowyer_watson(&vec![Vec3::ZERO; MAX_DELAUNAY_POINTS + 1]),
        Err(DelaunayError::Limit)
    );
    assert_eq!(
        bowyer_watson(&[Vec3::ZERO, Vec3::X * f64::MAX, Vec3::Y]),
        Err(DelaunayError::Precision)
    );
}
