//! Implicit ChLinkNodeNode motion for two tetrahedra sharing a loaded tip.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn dynamic_tip_link_matches_chrono_in_both_endpoint_orders() {
    const DT: f64 = 1. / 128.;
    let load = Vec3::new(1., 2., -0.5);
    for link in [[3, 7], [7, 3]] {
        let mut mesh = Mesh::new(Vec3::ZERO);
        mesh.set_corotated(true);
        let top = Vec3::Z * 2.;
        for points in [
            [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            [top, top - Vec3::X, top + Vec3::Y, Vec3::Z],
        ] {
            let ids = points.map(|p| mesh.add_node(p, p != Vec3::Z).unwrap());
            mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
        }
        mesh.set_load(3, load).unwrap();
        let mut rows = include_str!("fea-dynamic-links.csv").lines();
        for step in 1..=32 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 23);
            assert_eq!(row[0], step as f64);
            let check = |column: usize, value: Vec3, tolerance: f64| {
                let expected = Vec3::new(row[column], row[column + 1], row[column + 2]);
                assert!(
                    (value - expected).norm() < tolerance,
                    "link {link:?}, step {step}, column {column}: {value:?} vs {expected:?}"
                );
            };
            for id in 0..2 {
                check(
                    17 + 3 * id,
                    mesh.tetra_corotated(id).unwrap().forces[3],
                    1e-9,
                );
            }
            let reactions = mesh.step_chrono_links(DT, &[link]).unwrap();
            assert_eq!(reactions.len(), 1);
            assert_eq!(mesh.time(), row[1]);
            let reaction = if link[0] == 3 {
                reactions[0]
            } else {
                -reactions[0]
            };
            check(14, reaction, 1e-9);
            let a = mesh.node(3).unwrap();
            let b = mesh.node(7).unwrap();
            check(2, a.position, 1e-11);
            check(5, a.velocity, 1e-10);
            check(8, b.position, 1e-11);
            check(11, b.velocity, 1e-10);
            assert!((a.position - b.position).norm() < 1e-12);
            assert!((a.velocity - b.velocity).norm() < 1e-12);
            if step == 1 {
                // Identical initial tip tangents share the external load equally.
                assert!((reaction + load * 0.5).norm() < 1e-12);
                let speed = |k| 0.5 * DT / (2. / 3. + DT * DT * k);
                let expected =
                    Vec3::new(speed(160. / 6.), 2. * speed(160. / 6.), -0.5 * speed(80.));
                assert!((a.velocity - expected).norm() < 1e-14);
            }
        }
        assert!(rows.next().is_none());
    }
}
