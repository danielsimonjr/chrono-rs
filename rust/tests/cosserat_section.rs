use chrono_rs::beam::{
    cosserat::{Axes, Damping, Material, Matrix, Section},
    euler::Shape,
};
use std::array::from_fn;

fn material(trial: usize) -> Section {
    let axes = match trial {
        2 | 3 | 5 => Axes {
            rotation: 0.37,
            centroid: [0.004, -0.007],
            shear_rotation: -0.25,
            shear_center: [-0.01, 0.003],
        },
        _ => Axes::default(),
    };
    let damping = if trial.is_multiple_of(2) {
        Damping::Linear([1., 2., 3., 0.25, 0.375, 0.5])
    } else {
        Damping::Rayleigh(1. / 128.)
    };
    match trial {
        0 => Section::solid(Shape::Circular { diameter: 0.035 }, 2e7, 8e6, axes, damping),
        1 | 2 => {
            let [width_y, width_z] = if trial == 1 {
                [0.025, 0.04]
            } else {
                [0.04, 0.025]
            };
            Section::solid(
                Shape::Rectangular { width_y, width_z },
                2e7,
                8e6,
                axes,
                damping,
            )
        }
        3 => Section::principal([18000., 7400., 5100., 1.2, 1.35, 2.5], axes, damping),
        _ => {
            let matrix: Matrix = from_fn(|i| {
                from_fn(|j| {
                    if i == j {
                        100. + 10. * i as f64
                    } else {
                        0.125 * ((i + 1) * (j + 1)) as f64
                    }
                })
            });
            Section::full(matrix, axes, damping)
        }
    }
    .unwrap()
}

#[test]
fn transverse_shear_and_twist() {
    let mut rows = include_str!("cosserat-section.csv").lines();
    for trial in 0..6 {
        let section = material(trial);
        for sample in 0..8 {
            let data = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(data[..2], [trial as f64, sample as f64]);
            let r = section
                .evaluate(
                    data[2..8].try_into().unwrap(),
                    data[8..14].try_into().unwrap(),
                )
                .unwrap();
            let mut actual = Vec::new();
            for v in [r.force, r.torque, r.damping_force, r.damping_torque] {
                actual.extend([v.x, v.y, v.z]);
            }
            actual.extend_from_slice(section.stiffness().as_flattened());
            actual.extend_from_slice(section.damping().as_flattened());
            if trial == 5 {
                actual.extend_from_slice(section.transform().as_flattened());
            }
            assert_eq!(actual.len() + 14, data.len());
            for (i, (&x, &y)) in actual.iter().zip(&data[14..]).enumerate() {
                assert!(
                    (x - y).abs() <= 1e-13 * (1. + y.abs()),
                    "trial {trial} sample {sample} field {i}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn eccentric_wrench_and_invalid_inputs() {
    let axes = Axes {
        centroid: [0.25, -0.5],
        shear_center: [-0.25, 0.125],
        ..Axes::default()
    };
    let model = Section::principal([10., 4., 8., 1., 2., 3.], axes, Damping::default()).unwrap();
    let r = model
        .evaluate([0.5, 1., -0.5, 0., 0., 0.], [0.; 6])
        .unwrap();
    assert_eq!([r.force.x, r.force.y, r.force.z], [5., 4., -4.]);
    assert_eq!([r.torque.x, r.torque.y, r.torque.z], [0.5, -2.5, -1.25]);
    for invalid in [-1., f64::NAN, f64::INFINITY] {
        assert!(Section::principal([invalid; 6], axes, Damping::default()).is_none());
        assert!(Section::principal([1.; 6], axes, Damping::Linear([invalid; 6])).is_none());
        assert!(Section::principal([1.; 6], axes, Damping::Rayleigh(invalid)).is_none());
        assert!(Section::solid(
            Shape::Circular { diameter: invalid },
            1.,
            1.,
            axes,
            Damping::default()
        )
        .is_none());
    }
    assert!(Section::full([[f64::NAN; 6]; 6], axes, Damping::default()).is_none());
    assert!(Section::principal(
        [1.; 6],
        Axes {
            rotation: f64::NAN,
            ..axes
        },
        Damping::default()
    )
    .is_none());
    assert!(model.evaluate([f64::MAX; 6], [0.; 6]).is_none());
    assert!(model.evaluate([0.; 6], [f64::NAN; 6]).is_none());
}

fn mesh_section(trial: usize) -> Section {
    let standard = Material {
        young: 2e7,
        shear: 8e6,
    };
    let damping = Damping::Rayleigh(0.125);
    let mut vertices = vec![
        [0., 0.],
        [0.04, 0.],
        [0.04, 0.01],
        [0.01, 0.01],
        [0.01, 0.03],
        [0., 0.03],
    ];
    let mut triangles = vec![[0, 1, 3], [1, 2, 3], [0, 3, 5], [3, 4, 5]];
    match trial {
        0 => {
            return Section::mesh_solid(
                Shape::Rectangular {
                    width_y: 0.04,
                    width_z: 0.025,
                },
                standard,
                damping,
            )
            .unwrap()
        }
        1 => {
            return Section::mesh_solid(Shape::Circular { diameter: 0.035 }, standard, damping)
                .unwrap()
        }
        4 => triangles.iter_mut().for_each(|t| t.swap(1, 2)),
        5 => {
            vertices.extend([[-0.01, -0.02], [-0.02, -0.01], [-0.01, -0.01]]);
            triangles.push([6, 7, 8]);
        }
        _ => {}
    }
    let count = if trial == 2 { 1 } else { vertices.len() };
    let materials = (0..count)
        .map(|i| Material {
            young: 2e7 + 1e6 * i as f64,
            shear: 8e6 - 2e5 * i as f64,
        })
        .collect::<Vec<_>>();
    Section::mesh(&vertices, &triangles, &materials, damping).unwrap()
}

#[test]
fn triangulated_sections() {
    let mut rows = include_str!("cosserat-mesh.csv").lines();
    for (trial, n) in [4, 14, 6, 6, 6, 9].into_iter().enumerate() {
        let model = mesh_section(trial);
        assert_eq!(model.vertex_stresses([0.; 6]).unwrap().len(), n);
        for sample in 0..8 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 14);
            assert_eq!(row[..2], [trial as f64, sample as f64]);
            let input = row[2..8].try_into().unwrap();
            let r = model.evaluate(input, input).unwrap();
            for i in 0..6 {
                let expected = row[8 + i];
                let tol = 1e-13 * (1. + expected.abs());
                let actual = if i < 3 { r.force[i] } else { r.torque[i - 3] };
                let damped = if i < 3 {
                    r.damping_force[i]
                } else {
                    r.damping_torque[i - 3]
                };
                assert!(
                    (actual - expected).abs() < tol,
                    "case {trial}, sample {sample}, component {i}: {actual} vs {expected}"
                );
                assert!((8. * damped - expected).abs() < tol);
                if sample < 6 {
                    assert!((model.stiffness()[i][sample] - expected).abs() < tol);
                }
            }
        }
    }
    assert!(rows.next().is_none());
    // Vertex stresses are interpolated directly. A graded material
    // therefore need not give a symmetric integrated tangent.
    let k = *mesh_section(3).stiffness();
    assert!((k[0][4] - k[4][0]).abs() > 4.);
}

#[test]
fn vertex_stresses_and_mesh_validation() {
    use chrono_rs::math::Vec3;
    let m = Material {
        young: 10.,
        shear: 2.,
    };
    let v = [[0., 0.], [1., 0.], [0., 1.]];
    let t = [[0, 1, 2]];
    let make = |vertices: &[[f64; 2]], triangles: &[[usize; 3]], materials: &[Material]| {
        Section::mesh(vertices, triangles, materials, Damping::default())
    };
    let section = make(&v, &t, &[m]).unwrap();
    let s = section.vertex_stresses([1., 2., 3., 4., 5., 6.]).unwrap();
    assert_eq!(
        s,
        [
            Vec3::new(10., 4., 6.),
            Vec3::new(-50., 4., 14.),
            Vec3::new(60., -4., 6.)
        ]
    );
    assert!(section.vertex_stresses([f64::MAX; 6]).is_none());
    assert!(material(0).vertex_stresses([0.; 6]).is_none());
    assert!(make(&v, &t, &[]).is_none());
    assert!(make(&v, &t, &[m, m]).is_none());
    assert!(make(&v, &[], &[m]).is_none());
    assert!(make(&v, &[[0, 1, 3]], &[m]).is_none());
    assert!(make(&v, &[[0, 1, 1]], &[m]).is_none());
    assert!(make(&[[0., 0.], [1., 1.], [2., 2.]], &t, &[m]).is_none());
    assert!(make(&v, &t, &[Material { young: 0., ..m }]).is_none());
    assert!(make(
        &v,
        &t,
        &[Material {
            shear: f64::NAN,
            ..m
        }]
    )
    .is_none());
    assert!(make(&v, &vec![t[0]; Section::MAX_MESH_ITEMS + 1], &[m]).is_none());
}
