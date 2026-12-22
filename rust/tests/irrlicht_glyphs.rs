//! Real ChIrrNodeShape::UpdateGlyphs buffers from irrlicht-glyphs.sh.
use chrono_rs::{
    color::Color,
    glyphs::Glyphs,
    math::{Frame, Quat, Vec3},
};

#[test]
fn all_modes_and_live_changes() {
    let p = Vec3::new(0.1, -0.2, 0.4);
    let q = Vec3::new(-0.5, 0.75, 0.2);
    let v = Vec3::new(2., -3., 0.5);
    let r = Quat::new(0.8, 0., 0., 0.6);
    let a = Color::new(0.25, 0.5, 0.75);
    let b = Color::new(0.125, 0.375, 1.);
    let cases = [
        Glyphs::Points(vec![(p, a), (q, b)]),
        Glyphs::Vectors(vec![(p, v, a), (q, v, b)]),
        Glyphs::Frames(vec![Frame::new(q, r)]),
        Glyphs::Tensors(vec![
            (Frame::new(p, r), v),
            (Frame::new(q, Quat::IDENTITY), Vec3::new(-1., 0., 2.)),
        ]),
        Glyphs::Points(vec![(q, Color::new(1., 0., 0.))]),
        Glyphs::Points(vec![]),
    ];
    let rows = include_str!("irrlicht-glyphs.csv").lines();
    assert_eq!(rows.clone().count(), cases.len());
    for (k, (row, glyphs)) in rows.zip(cases).enumerate() {
        let data: Vec<f64> = row.split(',').map(|n| n.parse().unwrap()).collect();
        let size = if k < 2 { 0.002 } else { 0.75 };
        let view = glyphs.irrlicht(size, 0.1, !matches!(k, 1 | 2)).unwrap();
        let mut actual = vec![
            k as f64,
            [2., 2., 1., 2., 1., 0.][k],
            size,
            f64::from(view.wireframe),
            f64::from(!view.wireframe),
            f64::from(!view.wireframe),
            f64::from(view.zbuffer_hide),
            1.,
            view.positions.len() as f64,
            view.indices.len() as f64,
        ];
        actual.extend(view.bounds.into_iter().flatten().map(f64::from));
        for (i, p) in view.positions.into_iter().enumerate() {
            actual.extend(
                p.into_iter()
                    .chain(view.normals[i])
                    .chain(view.uv[i])
                    .map(f64::from),
            );
            actual.push(f64::from(view.argb[i]));
        }
        actual.extend(view.indices.into_iter().map(f64::from));
        assert_eq!(actual, data, "snapshot {k}");
    }
}

#[test]
fn invalid_and_oversized_inputs() {
    let overflow = Glyphs::Vectors(vec![(Vec3::X, Vec3::Y, Color::WHITE)]);
    assert!(overflow.irrlicht(0., 1e100, false).is_none());
    let bad = Glyphs::Frames(vec![Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    }]);
    assert!(bad.irrlicht(1., 1., true).is_none());
    let huge = Glyphs::Points(vec![(Vec3::ZERO, Color::WHITE); 65536 / 24 + 1]);
    assert!(huge.irrlicht(0.01, 0.1, true).is_none());
}
