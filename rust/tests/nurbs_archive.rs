//! Independent C++ reloading and surface samples in nurbs-archive.sh.
use chrono_rs::{
    math::Vec3,
    nurbs_surface::{Axis, NurbsSurface},
};

const RECORDS: [&str; 3] = [
    include_str!("nurbs-archive-0.json"),
    include_str!("nurbs-archive-1.json"),
    include_str!("nurbs-archive-2.json"),
];

#[test]
fn chrono_patch_roundtrips() {
    let patches = RECORDS.map(|text| NurbsSurface::from_archive(text).unwrap());
    assert_eq!(patches[0], NurbsSurface::default());
    let mut edited = patches[1].clone();
    assert!(edited.set_control(1, 1, Vec3::new(0.125, -0.625, 0.875), Some(4.25)));
    assert_eq!(edited, patches[2]);
    for surface in &patches {
        let text = surface.to_archive().unwrap();
        assert_eq!(NurbsSurface::from_archive(&text).as_ref(), Some(surface));
    }
    let mut counts = [0; 3];
    for row in include_str!("nurbs-archive.csv").lines() {
        let t: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(t.len(), 18);
        let i = t[0] as usize;
        counts[i] += 1;
        let p = &patches[i];
        assert_eq!(p.size(), [t[3] as usize, t[4] as usize]);
        assert_eq!(f64::from(p.is_wireframe()), t[5]);
        for (k, a) in [Axis::U, Axis::V].into_iter().enumerate() {
            assert_eq!(p.basis(a).degree(), t[1 + k] as usize);
            assert_eq!(p.to_knot(a, t[6 + k]), Some(t[8 + k]));
            assert_eq!(p.from_knot(a, t[8 + k]), Some(t[10 + k]));
        }
        let v = |i: usize| Vec3::new(t[i], t[i + 1], t[i + 2]);
        assert!((p.evaluate(t[6], t[7]).unwrap() - v(12)).norm() < 2e-15);
        assert!((p.display_normal(t[6], t[7]).unwrap() - v(15)).norm() < 2e-15);
    }
    assert_eq!(counts, [25; 3]);
}

#[test]
fn dimensions_tags_and_wireframe() {
    let p = NurbsSurface::from_archive(RECORDS[1]).unwrap();
    assert!(p.elevate_degree(Axis::U).unwrap().is_wireframe());
    assert_eq!(p.to_knot(Axis::U, -0.5), Some(-5.));
    assert_eq!(p.from_knot(Axis::V, 11.), Some(1.5));
    assert!(p.from_knot(Axis::U, f64::NAN).is_none());
    let text = p.to_archive().unwrap();
    for (pattern, replacement) in [
        (r#""rows":4"#, r#""rows":4294967295"#),
        (r#""columns":3"#, r#""columns":2"#),
        (r#""m_p_u":2"#, r#""m_p_u":0"#),
        (
            "ChMatrix_dense_version_tagE\":1",
            "ChMatrix_dense_version_tagE\":0",
        ),
        ("[0.5, 1.0,", "[-0.5, 1.0,"),
        ("ChVector3IdEE", "ChVector3IfEE"),
        ("NONE", "SURFACE"),
    ] {
        let bad = text.replacen(pattern, replacement, 1);
        assert_ne!(bad, text);
        assert!(NurbsSurface::from_archive(&bad).is_none(), "{pattern}");
    }
}
