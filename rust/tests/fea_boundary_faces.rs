//! Replay ChContactSurfaceMesh::AddFacesFromBoundary for every element type and
//! for a field model against src/tests/rust/fea-boundary-faces.sh.
use chrono_rs::fea::contact::{
    boundary::{BoundaryOptions, Outline, SkinElement, MAX_ELEMENTS},
    surface::{ContactSurface, SurfaceError, SurfaceKind, MAX_PROXIES},
    ContactNode, NodeKind,
};
use chrono_rs::math::Vec3;

// The nodes, flags and radii are compared as stored: exact.
fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-boundary-faces.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn surface(rows: &[Vec<f64>]) -> ContactSurface {
    let mut s = ContactSurface::new(SurfaceKind::Mesh, None, None);
    for r in rows.iter().filter(|r| r[0] == 0.) {
        let kind = [NodeKind::Xyz, NodeKind::XyzRot, NodeKind::FieldXyz][r[2] as usize];
        let i = s
            .add_node(ContactNode::new(kind, Vec3::new(r[3], r[4], r[5])))
            .unwrap();
        assert_eq!(i as f64, r[1]);
    }
    s
}

fn element(r: &[f64]) -> SkinElement {
    let n: Vec<usize> = r[3..11]
        .iter()
        .filter(|&&x| x >= 0.)
        .map(|&x| x as usize)
        .collect();
    let four = || [n[0], n[1], n[2], n[3]];
    let eight = || std::array::from_fn(|i| n[i]);
    let two = [n[0], n[1]];
    let numbers = [r[12], r[13], r[14], r[15]];
    let outline = [
        Outline::None,
        Outline::Box(numbers),
        Outline::Circle(numbers),
    ][r[11] as usize];
    match r[2] as usize {
        0 | 1 => SkinElement::Tetrahedron(four()),
        2 => SkinElement::Hexahedron(eight()),
        3 => SkinElement::Shell3423(four()),
        4 => SkinElement::Shell3443(four()),
        5 => SkinElement::Shell3833(eight()),
        6 => SkinElement::Reissner(four()),
        7 => SkinElement::Bst([n[0], n[1], n[2]]),
        8 => SkinElement::Euler(two, outline),
        9 => SkinElement::Ancf3243(two, [r[12], r[13]]),
        10 => SkinElement::Ancf3333(two, [r[12], r[13]]),
        11 => SkinElement::Cable(two, outline),
        12 => SkinElement::FieldTetrahedron(four()),
        13 => SkinElement::FieldHexahedron(eight()),
        t => panic!("type {t}"),
    }
}

fn elements(rows: &[Vec<f64>], field: bool) -> Vec<SkinElement> {
    rows.iter()
        .filter(|r| r[0] == 1. && (r[2] >= 12.) == field)
        .map(|r| element(r))
        .collect()
}

#[test]
fn skins_match_add_faces_from_boundary() {
    let rows = rows();
    let runs: Vec<_> = rows.iter().filter(|r| r[0] == 2.).collect();
    assert_eq!(runs.len(), 8);
    for run in runs {
        let mut s = surface(&rows);
        let list = elements(&rows, run[8] > 0.);
        let options = BoundaryOptions {
            sphere_swept: run[2],
            ccw: run[3] == 1.,
            include_cable_elements: run[4] == 1.,
            include_beam_elements: run[5] == 1.,
            ..Default::default()
        };
        if run[1] == 5. {
            let first = BoundaryOptions {
                sphere_swept: 0.01,
                include_cable_elements: false,
                include_beam_elements: false,
                ..Default::default()
            };
            s.add_faces_from_boundary(&list, first).unwrap();
        }
        s.add_faces_from_boundary(&list, options).unwrap();
        let lists = [
            s.triangles_xyz(),
            s.triangles_xyz_rot(),
            s.triangles_field(),
        ];
        assert_eq!(lists.each_ref().map(|l| l.len() as f64), run[6..9]);
        let expected: Vec<_> = rows
            .iter()
            .filter(|r| r[0] == 3. && r[1] == run[1])
            .collect();
        assert_eq!(lists.concat().len(), expected.len());
        for (i, r) in lists.concat().into_iter().zip(expected) {
            let c = s.contactable(i).unwrap();
            let mut got: Vec<f64> = (0..3).map(|k| c.node(k).unwrap() as f64).collect();
            got.extend((0..3).map(|k| c.owns_node(k).unwrap() as u8 as f64));
            got.extend((0..3).map(|k| c.owns_edge(k).unwrap() as u8 as f64));
            got.extend(s.wing_nodes(i).unwrap().map(|k| k as f64));
            got.push(s.radius(i).unwrap());
            assert_eq!(got, r[3..16], "run {} face {}", r[1], r[2]);
        }
    }
}

#[test]
fn rejected_skins_change_nothing() {
    let rows = rows();
    let mut s = surface(&rows);
    let list = elements(&rows, false);
    let options = BoundaryOptions::default();
    let refuse = |s: &mut ContactSurface, extra: SkinElement, o: BoundaryOptions, e| {
        let mut all = list.clone();
        all.push(extra);
        assert_eq!(s.add_faces_from_boundary(&all, o), Err(e), "{extra:?}");
        assert!(s.proxies().is_empty());
    };
    let nodes = s.nodes().len();
    use SkinElement::*;
    // A node past the table, and nodes of another kind.
    refuse(&mut s, Bst([0, 1, nodes]), options, SurfaceError::Node);
    refuse(&mut s, Reissner([0, 1, 2, 3]), options, SurfaceError::Node);
    refuse(
        &mut s,
        Euler([0, 1], Outline::None),
        options,
        SurfaceError::Node,
    );
    refuse(
        &mut s,
        Cable([9, 10], Outline::None),
        options,
        SurfaceError::Node,
    );
    refuse(
        &mut s,
        FieldTetrahedron([53, 54, 55, 56]),
        options,
        SurfaceError::Node,
    );
    for bad in [f64::NAN, f64::INFINITY] {
        refuse(
            &mut s,
            Ancf3243([0, 1], [bad, 0.1]),
            options,
            SurfaceError::Value,
        );
        refuse(
            &mut s,
            Cable([0, 1], Outline::Box([0., bad, 0., 1.])),
            options,
            SurfaceError::Value,
        );
    }
    // The square of the thickness overflows.
    refuse(
        &mut s,
        Ancf3333([0, 1], [1e300, 0.1]),
        options,
        SurfaceError::Value,
    );
    // A maximum ignores a NaN, so the box is checked itself.
    let circle = Outline::Circle([0., f64::NAN, 0., 1.]);
    refuse(&mut s, Euler([9, 10], circle), options, SurfaceError::Value);
    for bad in [f64::NAN, f64::INFINITY, -1.] {
        let o = BoundaryOptions {
            sphere_swept: bad,
            ..options
        };
        refuse(&mut s, list[0], o, SurfaceError::Value);
        let o = BoundaryOptions {
            default_margin: bad,
            ..options
        };
        refuse(&mut s, list[0], o, SurfaceError::Value);
    }
    let mut cloud = ContactSurface::new(SurfaceKind::NodeCloud, None, None);
    assert_eq!(
        cloud.add_faces_from_boundary(&[], options),
        Err(SurfaceError::Kind)
    );

    // The largest skin, and one face more.
    let tetrahedra = vec![Tetrahedron([53, 54, 55, 56])];
    s.add_faces_from_boundary(&tetrahedra, options).unwrap();
    assert_eq!(s.proxies().len(), 4);
    let mut shells = vec![Shell3423([35, 36, 39, 38]); MAX_PROXIES / 2 - 3];
    s.add_faces_from_boundary(&shells, options).unwrap();
    let (cable, face) = (Cable([0, 1], Outline::None), Bst([0, 1, 2]));
    s.add_faces_from_boundary(&[face], options).unwrap();
    assert_eq!(s.proxies().len(), MAX_PROXIES - 1);
    // The capsule alone would fit.
    assert_eq!(
        s.add_faces_from_boundary(&[cable, face], options),
        Err(SurfaceError::Limit)
    );
    assert_eq!(s.proxies().len(), MAX_PROXIES - 1);
    s.add_faces_from_boundary(&[cable], options).unwrap();
    assert_eq!(s.proxies().len(), MAX_PROXIES);
    assert_eq!(
        s.add_faces_from_boundary(&[face], options),
        Err(SurfaceError::Limit)
    );
    s.add_faces_from_boundary(&[], options).unwrap();
    let mut t = surface(&rows);
    shells.push(shells[0]);
    shells.push(shells[0]);
    shells.push(shells[0]);
    shells.push(shells[0]);
    assert_eq!(
        t.add_faces_from_boundary(&shells, options),
        Err(SurfaceError::Limit)
    );
    assert!(t.proxies().is_empty());
    let many = vec![tetrahedra[0]; MAX_ELEMENTS + 1];
    assert_eq!(
        t.add_faces_from_boundary(&many, options),
        Err(SurfaceError::Limit)
    );
    // Tetrahedra that share every face have no skin.
    t.add_faces_from_boundary(&vec![tetrahedra[0]; MAX_ELEMENTS], options)
        .unwrap();
    assert!(t.proxies().is_empty());
}
