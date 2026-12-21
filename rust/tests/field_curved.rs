//! Independent C++ scalar assembly with Chrono's ten-node shape functions,
//! Gauss tables and thermal material. See src/tests/rust/field-curved.sh.
use chrono_rs::{
    diffusion::{boundary_heat_flow, volume_sources},
    field::Field,
    math::Vec3,
    mesh_io::MeshData,
    quadratic::face_quadrature,
};

fn near(actual: f64, expected: f64, tol: f64) {
    assert!((actual - expected).abs() < tol, "{actual} vs {expected}");
}

fn compare(a: &[f64], b: &[f64], tol: f64) {
    assert_eq!(a.len(), b.len());
    for (&x, &y) in a.iter().zip(b) {
        near(x, y, tol);
    }
}

fn curved_block(n: usize) -> MeshData {
    // Parameter-space grid. Only corner x positions are graded, keeping
    // mid-edge points at the x midpoint before bending the volume.
    let mut mesh = MeshData::default();
    let width = 2 * n + 1;
    let grid = |i: usize| {
        let r = i as f64 / (2 * n) as f64;
        (r + r * r) * 0.5
    };
    for k in 0..width {
        for j in 0..width {
            for i in 0..width {
                let x = if i % 2 == 0 {
                    grid(i)
                } else {
                    (grid(i - 1) + grid(i + 1)) * 0.5
                };
                let y = j as f64 / (2 * n) as f64;
                let z = k as f64 / (2 * n) as f64 + 0.25 * x * y;
                mesh.points.push(Vec3::new(x, y, z));
            }
        }
    }
    let strides = [2, 2 * width, 2 * width * width];
    for k in 0..n {
        for j in 0..n {
            for i in 0..n {
                let a = 2 * (i + width * (j + width * k));
                let d = a + strides.iter().sum::<usize>();
                for &s in &strides {
                    for &t in &strides {
                        if s == t {
                            continue;
                        }
                        let b = a + s;
                        let c = b + t;
                        mesh.quadratic.push([
                            a,
                            b,
                            c,
                            d,
                            (a + b) / 2,
                            (b + c) / 2,
                            (a + c) / 2,
                            (a + d) / 2,
                            (b + d) / 2,
                            (c + d) / 2,
                        ]);
                    }
                }
            }
        }
    }
    mesh
}

#[test]
fn curved_heat_generation_flow_and_storage_under_refinement() {
    let mut csv = include_str!("field-curved.csv").lines();
    let mut previous_error = f64::INFINITY;
    for n in [1, 2, 4] {
        let mesh = curved_block(n);
        let count = mesh.points.len();
        let faces = mesh.quadratic_boundary().unwrap();
        assert_eq!(faces.len(), 12 * n * n);
        let field = Field::new(&mesh, 6., 24.).unwrap();
        let density: Vec<_> = mesh.points.iter().map(|p| 72. * p.x * p.x).collect();
        let graded = volume_sources(&mesh, &density).unwrap();
        let uniform = volume_sources(&mesh, &vec![12.; count]).unwrap();
        let off = vec![0.; count];
        let mut previous = vec![20.; count];
        let mut heat = 480.;
        near(graded.iter().sum(), 24., 1e-11);
        near(uniform.iter().sum(), 12., 1e-11);
        for stage in 0..6 {
            let row: Vec<f64> = csv
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 4 + 3 * count + faces.len());
            assert_eq!(row[..2], [n as f64, stage as f64]);
            let exact = |x: f64| match stage {
                0 => 20. + x - x * x,
                1 => 20. + x - x.powi(4),
                _ => 20.,
            };
            let mut prescribed = vec![None; count];
            for &id in faces.iter().flatten() {
                prescribed[id] = Some(exact(mesh.points[id].x));
            }
            let sources = match stage {
                0 => &uniform,
                1..=3 => &graded,
                _ => &off,
            };
            let time = (stage >= 2).then_some((previous.as_slice(), 1. / 16.));
            let solved = field
                .solve(&prescribed, sources, time, 1e-13, 2000)
                .unwrap();
            let flows = boundary_heat_flow(&mesh, &solved.values, 6.).unwrap();
            near(field.thermal_energy(&solved.values).unwrap(), row[2], 1e-9);
            near(solved.energy, row[3], 1e-9);
            compare(sources, &row[4..4 + count], 1e-11);
            compare(&solved.values, &row[4 + count..4 + 2 * count], 1e-10);
            compare(&solved.reactions, &row[4 + 2 * count..4 + 3 * count], 1e-10);
            compare(&flows, &row[4 + 3 * count..], 1e-10);
            let input = sources.iter().sum::<f64>() + solved.reactions.iter().sum::<f64>();
            if stage >= 2 {
                let energy = field.thermal_energy(&solved.values).unwrap();
                near(energy - heat, input / 16., 1e-10);
                assert_eq!(energy > heat, stage <= 3);
                heat = energy;
                previous = solved.values;
            } else {
                near(input, 0., 1e-10);
                let error = mesh
                    .points
                    .iter()
                    .zip(solved.values)
                    .map(|(p, t)| (t - exact(p.x)).abs())
                    .fold(0., f64::max);
                if stage == 0 {
                    near(error, 0., 1e-10);
                    near(flows.iter().sum(), 12., 1e-10);
                } else {
                    // The quartic solution is outside the P2 space. Raw
                    // integrated normal gradients do not conserve discretely.
                    assert!(error < previous_error);
                    previous_error = error;
                    if n == 4 {
                        assert!(error < 0.0006);
                        near(flows.iter().sum(), 24., 1.2);
                    }
                }
            }
        }
    }
    assert!(csv.next().is_none());
}

#[test]
fn linear_tetrahedron_uses_consistent_weights_and_outward_normals() {
    for cell in [[0, 1, 2, 3], [0, 2, 1, 3]] {
        let mesh = MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            tetrahedra: vec![cell],
            ..MeshData::default()
        };
        // Density 120 at one node, zero elsewhere. Integral 5 W.
        compare(
            &volume_sources(&mesh, &[120., 0., 0., 0.]).unwrap(),
            &[2., 1., 1., 1.],
            1e-14,
        );
        // T = 20 + x + 2y + 3z. Face order 012,013,023,123.
        let t = [20., 21., 22., 23.];
        compare(
            &boundary_heat_flow(&mesh, &t, 2.).unwrap(),
            &[3., 2., 1., -6.],
            1e-14,
        );
        assert!(boundary_heat_flow(&mesh, &t, 0.).is_err());
        assert!(volume_sources(&mesh, &[0.; 3]).is_err());
        assert!(volume_sources(&mesh, &[f64::NAN; 4]).is_err());
    }
}

#[test]
fn face_quadrature_tracks_the_outward_area_and_normal_derivative() {
    let mesh = curved_block(1);
    for &cell in &mesh.quadratic {
        let points = cell.map(|i| mesh.points[i]);
        let mut area = Vec3::ZERO;
        let mut volume3 = 0.;
        for corner in 0..4 {
            for s in face_quadrature(&points, corner).unwrap() {
                near(s.shape[corner], 0., 1e-14);
                near(s.shape.iter().sum(), 1., 1e-14);
                let mut p = Vec3::ZERO;
                let mut grad_z = Vec3::ZERO;
                for (i, node) in points.iter().enumerate() {
                    p += *node * s.shape[i];
                    grad_z += s.gradient[i] * node.z;
                }
                near((grad_z - Vec3::Z).norm(), 0., 1e-13);
                area += s.area;
                volume3 += s.area.dot(p);
            }
        }
        near(area.norm(), 0., 1e-13);
        near(volume3, 0.5, 1e-13);
        assert!(face_quadrature(&points, 4).is_err());
    }
    let mut bad = mesh.clone();
    bad.points[bad.quadratic[0][4]] = Vec3::ZERO;
    let t = vec![1.; mesh.points.len()];
    assert!(volume_sources(&bad, &t).is_err());
    assert!(boundary_heat_flow(&bad, &t, 1.).is_err());
    assert!(boundary_heat_flow(&mesh, &t, f64::INFINITY).is_err());
    assert!(boundary_heat_flow(&mesh, &t[1..], 1.).is_err());
    assert!(boundary_heat_flow(&mesh, &vec![f64::NAN; t.len()], 1.).is_err());
}
