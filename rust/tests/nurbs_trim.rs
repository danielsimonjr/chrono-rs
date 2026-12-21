//! ChSurfaceNurbs samples and independent OpenCascade face checks from nurbs-trim.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    math::{Frame, Vec3},
    nurbs_surface::{NurbsSurface, SurfaceMesh},
};

fn net(cylinder: bool) -> NurbsSurface {
    let mut p = vec![];
    if cylinder {
        for (x, y) in [(1., 0.), (1., 1.), (0., 1.)] {
            for z in [0., 2.] {
                p.push(Vec3::new(x, y, z))
            }
        }
        let w = std::f64::consts::FRAC_1_SQRT_2;
        NurbsSurface::new(
            [2, 1],
            [3, 2],
            p,
            [None, None],
            Some(vec![1., 1., w, w, 1., 1.]),
        )
        .unwrap()
    } else {
        for (x, y) in [(1., 2.), (1., 3.), (2., 3.), (2., 4.)] {
            p.push(Vec3::new(x, y, 3.));
            p.push(Vec3::new(if (x, y) == (2., 3.) { 3. } else { x }, y, 1.));
        }
        NurbsSurface::new([3, 1], [4, 2], p, [None, None], None).unwrap()
    }
}

fn square(a: f64, b: f64) -> Vec<[f64; 2]> {
    vec![[a, a], [b, a], [b, b], [a, b]]
}

fn verify_uv(t: &SurfaceMesh, area: f64, boundary: usize) {
    assert_eq!(t.mesh.vertices().len(), t.uv.len());
    let mut signed = 0.;
    for &[i, j, k] in t.mesh.faces() {
        let [a, b, c] = [i, j, k].map(|i| t.uv[i]);
        let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        assert!(det > 0.);
        signed += det / 2.;
    }
    assert!((signed - area).abs() < 1e-13);
    let edges = t.mesh.edge_faces();
    assert_eq!(edges.values().filter(|e| e.len() == 1).count(), boundary);
    assert!(edges.values().all(|e| e.len() <= 2));
}

#[test]
fn vsg_and_trimmed_cylinder() {
    let rings = [square(0., 1.), square(0.25, 0.75)];
    let records: Vec<Vec<f64>> = include_str!("nurbs-trim.csv")
        .lines()
        .map(|s| s.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(records.len(), 529);
    for (id, loops, levels, count, area) in [(0, &[][..], 4, 289, 1.), (1, &rings[..], 2, 80, 0.75)]
    {
        let s = net(id == 1);
        for r in records.iter().filter(|r| r[0] == id as f64) {
            assert!((s.evaluate(r[1], r[2]).unwrap() - Vec3::new(r[3], r[4], r[5])).norm() < 2e-14);
            assert!((s.normal(r[1], r[2]).unwrap() - Vec3::new(r[6], r[7], r[8])).norm() < 2e-7);
        }
        let t = s.tessellate(loops, levels, false).unwrap();
        assert_eq!(t.uv.len(), count);
        verify_uv(&t, area, if id == 0 { 64 } else { 32 });
        let back = s.tessellate(loops, levels, true).unwrap();
        assert_eq!(back.uv, t.uv);
        for (&[a, b, c], r) in t.mesh.faces().iter().zip(back.mesh.faces()) {
            assert_eq!(*r, [a, c, b]);
        }
        for (i, &[u, v]) in t.uv.iter().enumerate() {
            let r = records
                .iter()
                .find(|r| r[0] == id as f64 && r[1] == u && r[2] == v)
                .unwrap();
            assert!((t.mesh.vertices()[i] - Vec3::new(r[3], r[4], r[5])).norm() < 2e-14);
            assert!((t.normals[i] - Vec3::new(r[6], r[7], r[8])).norm() < 2e-7);
            assert_eq!(t.normals[i], -back.normals[i]);
        }
    }
}

#[test]
fn compare_trim_area_and_aperture_to_occt() {
    let s = net(true);
    let t = s
        .tessellate(&[square(0., 1.), square(0.25, 0.75)], 6, false)
        .unwrap();
    let area = t.mesh.area();
    assert_eq!(t.mesh.faces().len(), 32768);
    let collider = CollisionMesh::new(t.mesh).unwrap();
    let mut total = 0;
    for line in include_str!("cascade-trim.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert!((area - r[0]).abs() < 1e-5 && (area - r[1]).abs() < 3e-4);
        let p = Vec3::new(r[4], r[5], r[6]);
        assert!((s.evaluate(r[2], r[3]).unwrap() - p).norm() < 2e-14);
        let hits = collider.sphere_contacts(Frame::IDENTITY, p, 0.001).unwrap();
        assert_eq!(hits.is_empty(), r[7] == 0.);
        total += usize::from(!hits.is_empty());
    }
    assert_eq!(total, 4);
}

#[test]
fn multiple_holes_and_invalid_trims() {
    let s = net(true);
    let t = s
        .tessellate(
            &[square(1., 0.), square(0.125, 0.25), square(0.625, 0.875)],
            2,
            false,
        )
        .unwrap();
    verify_uv(&t, 1. - 0.125 * 0.125 - 0.25 * 0.25, 48);
    let notch = vec![
        [0., 0.],
        [1., 0.],
        [1., 0.5],
        [0.5, 0.5],
        [0.5, 1.],
        [0., 1.],
    ];
    let t = s
        .tessellate(&[notch, square(0.125, 0.25)], 2, false)
        .unwrap();
    verify_uv(&t, 0.75 - 0.125 * 0.125, 40);
    for loops in [
        vec![square(0., 1.1)],
        vec![square(0., 1.), square(0., 0.25)],
        vec![square(0., 1.), square(0.2, 0.6), square(0.3, 0.4)],
        vec![square(0., 0.6), square(0.75, 0.875)],
        vec![square(0.5, 0.5)],
        vec![vec![[0., 0.], [1., 1.], [0., 1.], [1., 0.]]],
        vec![vec![[f64::NAN, 0.]; 3]],
    ] {
        assert!(s.tessellate(&loops, 0, false).is_none());
    }
    assert!(s.tessellate(&[], usize::MAX, false).is_none());
    assert!(s
        .tessellate(&[square(0., 1.), square(0.25, 0.75)], 7, false)
        .is_none());
    let singular =
        NurbsSurface::new([1, 1], [2, 2], vec![Vec3::ZERO; 4], [None, None], None).unwrap();
    assert!(singular.tessellate(&[], 1, false).is_none());
    let huge = NurbsSurface::new(
        [1, 1],
        [2, 2],
        vec![
            Vec3::ZERO,
            Vec3::Y * 1e110,
            Vec3::X * 1e110,
            (Vec3::X + Vec3::Y + Vec3::Z) * 1e110,
        ],
        [None, None],
        None,
    )
    .unwrap();
    assert!(huge.tessellate(&[], 0, false).is_none());
    let jump = NurbsSurface::new(
        [1, 1],
        [4, 2],
        net(false).points().to_vec(),
        [Some(vec![0., 0., 0.5, 0.5, 1., 1.]), None],
        None,
    )
    .unwrap();
    assert!(jump.tessellate(&[], 2, false).is_none());
}
