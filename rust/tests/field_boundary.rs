//! Replay the independent ten-node thermal assembly in src/tests/rust/field-boundary.sh.
use chrono_rs::{diffusion::gradient, field::Field, math::Vec3, mesh_io::MeshData};

const Q: Vec3 = Vec3::new(-12., 18., -30.);
const TOP: [usize; 6] = [18, 20, 26, 19, 23, 22];

fn near(x: f64, y: f64, tol: f64) {
    assert!((x - y).abs() < tol, "{x} vs {y}");
}

fn compare(a: &[f64], b: &[f64], tol: f64) {
    assert_eq!(a.len(), b.len());
    for (&x, &y) in a.iter().zip(b) {
        near(x, y, tol);
    }
}

#[test]
fn flux_follows_chrono_exterior_and_heats_one_quadratic_patch() {
    let mut rows = include_str!("field-boundary.csv").lines().map(|line| {
        line.split(',')
            .map(|s| s.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    });
    let mesh = MeshData::abaqus_quadratic(include_str!("../web/quadratic.inp")).unwrap();
    let exterior = mesh.quadratic_boundary().unwrap();
    assert_eq!(exterior.len(), 12);
    for bowed in [false, true] {
        let mut surface = mesh.clone();
        if bowed {
            surface.points[22].z += 0.125;
        }
        // Deliberately mix parent cell windings. Face orientation and
        // shared-edge midside ordering must still match the C++ boundary.
        for ids in surface.quadratic.iter_mut().step_by(2) {
            ids.swap(0, 1);
            ids.swap(5, 6);
            ids.swap(7, 8);
        }
        assert_eq!(surface.quadratic_boundary().unwrap(), exterior);
        let mut remaining = exterior.clone();
        for _ in 0..12 {
            let row = rows.next().unwrap();
            assert_eq!(row.len(), 37);
            assert_eq!(row[0], f64::from(bowed));
            let face = std::array::from_fn(|i| row[i + 1] as usize);
            let index = remaining.iter().position(|f| *f == face).unwrap();
            remaining.swap_remove(index);
            let [a, b, c, ab, bc, ca] = face;
            let [p, r, s] = [a, b, c].map(|i| surface.points[i]);
            let normal = (r - p).cross(s - p).normalized();
            compare(&[normal.x, normal.y, normal.z], &row[7..10], 1e-14);

            let load = surface.quadratic_directional_flux(&[face], Q).unwrap();
            compare(&load, &row[10..], 2e-12);
            let reverse = [a, c, b, ca, bc, ab];
            let reversed = surface.quadratic_directional_flux(&[reverse], Q).unwrap();
            for (i, q) in load.iter().enumerate() {
                near(-q, reversed[i], 2e-12);
            }
            let unsigned = surface.quadratic_surface_flux(&[face], 30.).unwrap();
            compare(
                &unsigned,
                &surface.quadratic_surface_flux(&[reverse], 30.).unwrap(),
                2e-12,
            );
            if face == TOP {
                near(load.iter().sum(), if bowed { 17.5 } else { 15. }, 2e-12);
                near(load[18], if bowed { 0.1 } else { 0. }, 2e-12);
            }
        }
        near(
            surface
                .quadratic_directional_flux(&exterior, Q)
                .unwrap()
                .iter()
                .sum(),
            0.,
            2e-12,
        );
    }

    let field = Field::new(&mesh, 6., 24.).unwrap();
    let all = mesh.quadratic_directional_flux(&exterior, Q).unwrap();
    let patch = mesh.quadratic_directional_flux(&[TOP], Q).unwrap();
    let mut previous = vec![20.; 27];
    let mut heat = 480.;
    for step in 0..=9 {
        let row = rows.next().unwrap();
        assert_eq!(row.len(), 85);
        assert_eq!(row[..2], [2., step as f64]);
        let transient = (1..=8).contains(&step);
        let from = transient.then_some((previous.as_slice(), 0.125));
        let mut fixed = [None; 27];
        fixed[..if step == 0 { 1 } else { 9 }].fill(Some(20.));
        let sources = if step == 0 { &all } else { &patch };
        compare(sources, &row[4..31], 2e-12);
        let solution = field.solve(&fixed, sources, from, 1e-13, 500).unwrap();
        let stored = field.thermal_energy(&solution.values).unwrap();
        near(stored, row[2], 1e-9);
        near(solution.energy, row[3], 1e-9);
        compare(&solution.values, &row[31..58], 1e-10);
        compare(&solution.reactions, &row[58..], 1e-10);
        let net = sources.iter().sum::<f64>() + solution.reactions.iter().sum::<f64>();
        if transient {
            near(stored - heat, net * 0.125, 1e-10);
            previous = solution.values;
            heat = stored;
        } else {
            near(net, 0., 1e-10);
            if step == 0 {
                // The prescribed flux is -6 times the gradient of this exact field.
                for (p, &value) in mesh.points.iter().zip(&solution.values) {
                    near(value, 20. - Q.dot(*p) / 6., 1e-10);
                }
                for i in 0..6 {
                    let g = gradient(&mesh, &solution.values, i, [0.25; 4]).unwrap();
                    assert!((g * -6. - Q).norm() < 1e-10);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn both_orders_check_connectivity_and_nonfinite_fluxes() {
    let linear = MeshData {
        points: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
        ..MeshData::default()
    };
    assert_eq!(linear.directional_flux(&[[0, 1, 2]], Q).unwrap(), [5.; 3]);
    assert_eq!(linear.directional_flux(&[[0, 2, 1]], Q).unwrap(), [-5.; 3]);
    assert!(linear.directional_flux(&[[0, 2, 3]], Q).is_err());
    let quad = MeshData::abaqus_quadratic(include_str!("../web/quadratic.inp")).unwrap();
    assert!(quad.quadratic_directional_flux(&[TOP, TOP], Q).is_err());
    for value in [f64::NAN, f64::INFINITY] {
        let q = Vec3::new(value, 0., 0.);
        assert!(quad.quadratic_directional_flux(&[TOP], q).is_err());
        assert!(linear.directional_flux(&[[0, 1, 2]], q).is_err());
    }
}
