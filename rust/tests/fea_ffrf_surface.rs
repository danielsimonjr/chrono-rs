//! Replay ffrf_surface::SurfaceBuilder (ChFfrfSurface.h) and ffrf_tolerances::ScaleOperator (ChFfrfTolerances.h)
//! from fea-ffrf-surface.csv (src/tests/rust/fea-ffrf-surface.sh).
use chrono_rs::{
    ffrf::{
        scale_operator,
        surface::{Face, SurfaceBuilder},
    },
    math::Vec3,
};

/// The triangles are integers and compare exactly; the scaled values are one product of two factors, so they agree
/// to one rounding (2.3e-16 relative), checked at 1e-15 relative.
const TOLERANCE: f64 = 1e-15;

struct Row {
    values: Vec<f64>,
    at: usize,
}

impl Row {
    fn next(&mut self) -> f64 {
        self.at += 1;
        self.values[self.at - 1]
    }
    fn count(&mut self) -> usize {
        self.next() as usize
    }
}

fn rows() -> impl Iterator<Item = Row> {
    include_str!("fea-ffrf-surface.csv").lines().map(|l| Row {
        values: l.split(',').map(|x| x.parse().unwrap()).collect(),
        at: 0,
    })
}

#[test]
fn replays_compiled_surfaces_and_scales() {
    let (mut faces, mut tets, mut scales) = (0, 0, 0);
    for mut row in rows() {
        let kind = row.count();
        let case = row.count();
        if kind == 2 {
            let size = row.count();
            let nnz = row.count();
            let mut entries: Vec<_> = (0..nnz)
                .map(|_| (row.count(), row.count(), row.next()))
                .collect();
            let scale: Vec<f64> = (0..size).map(|_| row.next()).collect();
            assert!(scale_operator(&mut entries, &scale));
            for (k, &(r, c, v)) in entries.iter().enumerate() {
                let (er, ec, ev) = (row.count(), row.count(), row.next());
                assert_eq!((r, c), (er, ec), "case {case} entry {k}");
                assert!(
                    (v - ev).abs() <= TOLERANCE * ev.abs(),
                    "case {case} entry {k}: {v} vs {ev}"
                );
            }
            scales += 1;
            assert_eq!(row.at, row.values.len());
            continue;
        }
        let n = row.count();
        let positions: Vec<[f64; 3]> = (0..n)
            .map(|_| [row.next(), row.next(), row.next()])
            .collect();
        let count = row.count();
        let mut builder = SurfaceBuilder::default();
        for _ in 0..count {
            let nodes = [0; 4].map(|_| row.count() as u32);
            if kind == 0 {
                let num = row.count();
                let center = Vec3::new(row.next(), row.next(), row.next());
                assert!(builder.add_solid_face(nodes, num, center));
            } else {
                assert!(builder.add_tetrahedron(nodes, &positions));
            }
        }
        assert_eq!(builder.faces().len(), count * if kind == 0 { 1 } else { 4 });
        assert!(builder
            .faces()
            .iter()
            .all(|f: &Face| matches!(f.num_nodes, 3 | 4) && f.center.is_finite()));
        let triangles = builder.build(&positions).unwrap();
        let expected = row.count();
        assert_eq!(triangles.len(), expected, "case {case}");
        for (t, tri) in triangles.iter().enumerate() {
            let e = [0; 3].map(|_| row.count() as u32);
            assert_eq!(*tri, e, "case {case} triangle {t}");
        }
        assert_eq!(row.at, row.values.len());
        if kind == 0 {
            faces += 1;
        } else {
            tets += 1;
        }
    }
    assert_eq!((faces, tets, scales), (4, 6, 3));
}

#[test]
fn outer_faces_point_away_from_their_element() {
    // A flipped tetrahedron gives the same triangles as the original in the opposite cyclic order.
    let p = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut b = SurfaceBuilder::default();
    assert!(b.add_tetrahedron([0, 1, 2, 3], &p));
    for t in b.build(&p).unwrap() {
        let [a, b, c] = t.map(|i| Vec3::new(p[i as usize][0], p[i as usize][1], p[i as usize][2]));
        let n = (b - a).cross(c - a);
        let centroid = (a + b + c) / 3.;
        assert!(n.dot(centroid - Vec3::new(0.25, 0.25, 0.25)) > 0.);
    }
}

#[test]
fn rejects_out_of_range_indices_without_change() {
    let mut entries = vec![(0, 1, 2.), (3, 0, 1.)];
    assert!(!scale_operator(&mut entries, &[1., 2., 3.]));
    assert_eq!(entries, vec![(0, 1, 2.), (3, 0, 1.)]);
    let mut b = SurfaceBuilder::default();
    assert!(!b.add_solid_face([0, 1, 2, 3], 2, Vec3::ZERO));
    assert!(!b.add_tetrahedron([0, 1, 2, 4], &[[0.; 3]; 4]));
    assert!(b.faces().is_empty());
}
