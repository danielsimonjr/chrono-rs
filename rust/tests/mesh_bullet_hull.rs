//! Raw Chrono Bullet hull geometry followed by ChBodyEasy mass properties.
use chrono_rs::{math::Vec3, surface::HullPoints};

#[test]
fn ordered_triangles_and_body_mass() {
    let mut counts = [0; 4];
    for line in include_str!("mesh-bullet-hull.csv").lines() {
        let data: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let [g, i, n] = [data[0], data[1], data[2]].map(|v| v as usize);
        assert_eq!(counts[g], i);
        counts[g] += 1;
        let (raw, out) = data[3..].split_at(n * 3);
        let p = raw
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| Vec3::new(x, y, z))
            .collect();
        let input = HullPoints::new(p).unwrap();
        let (mesh, props) = input.bullet_solid(2.).unwrap();
        let (v, t) = (mesh.vertices().len(), mesh.faces().len());
        assert!(mesh.is_closed());
        assert_eq!(out.len(), 2 + 3 * (v + t) + 13);
        assert_eq!(out[..2], [v as f64, t as f64]);
        let (geometry, mass) = out[2..].split_at(3 * (v + t));
        let values = mesh
            .vertices()
            .iter()
            .flat_map(|v| [v.x, v.y, v.z])
            .chain(mesh.faces().iter().flatten().map(|&j| j as f64));
        assert!(values.eq(geometry.iter().copied()), "geometry {g}:{i}");
        let c = props.center;
        let body = [props.mass, c.x, c.y, c.z]
            .into_iter()
            .chain(props.inertia.into_iter().flatten());
        for (k, (a, b)) in body.zip(mass).enumerate() {
            // The C++ center on a thin off-origin wedge loses precision.
            let tol = if (1..=3).contains(&k) { 2e-9 } else { 1e-12 };
            assert!(
                (a - b).abs() < tol,
                "body {g}:{i} component {k}: {a} vs {b}"
            );
        }
        if g == 0 && i != 3 {
            assert_eq!((v, t), (8, 12));
            assert!(input.triangulate().is_none());
        }
    }
    assert_eq!(counts, [5, 4, 4, 33]);
}

#[test]
fn reject_invalid_density_and_unrepresentable_scalar_coordinates() {
    let point = HullPoints::new(vec![Vec3::ZERO]).unwrap();
    assert!(point.bullet_solid(0.).is_none());
    assert!(point.bullet_solid(f64::INFINITY).is_none());
    let bad = HullPoints::new(vec![Vec3::X * f64::MAX]).unwrap();
    assert!(bad.bullet_mesh().is_none());
    // All extents are nonzero, but no three-dimensional simplex exists.
    let line = HullPoints::new(vec![
        Vec3::ZERO,
        Vec3::new(1., 1., 1.),
        Vec3::new(2., 2., 2.),
    ])
    .unwrap();
    assert!(line.bullet_mesh().is_none());
}
