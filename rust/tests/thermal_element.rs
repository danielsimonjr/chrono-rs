//! Local ChElementTetraCorot_4_P data, operators and state exchange.
use chrono_rs::{
    math::Vec3,
    thermal::{Error, ThermalMesh},
};

const IDS: [[usize; 4]; 4] = [[0, 1, 2, 3], [3, 2, 0, 1], [1, 2, 3, 0], [2, 0, 1, 3]];
const UVW: [Vec3; 6] = [
    Vec3::X,
    Vec3::new(0., 0.5, 0.5),
    Vec3::new(0.25, 0.25, 0.25),
    Vec3::ZERO,
    Vec3::new(0.125, 0.25, 0.5),
    Vec3::new(0.6, 0.5, -0.2),
];
const WATTS: [f64; 6] = [4., -3., 9., 0.75, 1.125, -2.];

fn mesh(kind: usize) -> (ThermalMesh, [Vec3; 4]) {
    let xyz = if kind == 0 {
        [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
    } else {
        [
            Vec3::new(1., -2., 3.),
            Vec3::new(3., -1., 3.),
            Vec3::new(1., -0.25, 3.5),
            Vec3::new(0.5, -2.25, 4.125),
        ]
    };
    let mut mesh = ThermalMesh::default();
    for (i, x) in xyz.into_iter().enumerate() {
        let fixed = ([1, 10, 0, 12][kind] & (1 << i)) != 0;
        mesh.add_node(x, (10 + 4 * i * i) as f64, fixed).unwrap();
        mesh.set_temperature_rate(i, 0.25 - i as f64 * 0.125)
            .unwrap();
    }
    mesh.add_tetra(IDS[kind], 3., 4., 6.).unwrap();
    (mesh, IDS[kind].map(|i| xyz[i]))
}
fn components(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn compare_local_operators_and_loaded_motion_to_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("thermal-element.csv")
        .lines()
        .map(|s| s.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 24);
    for (kind, case) in rows.chunks(6).enumerate() {
        let (mut mesh, xyz) = mesh(kind);
        for (step, r) in case.iter().enumerate() {
            let s = step as f64;
            assert_eq!(r.len(), 101);
            assert_eq!(&r[..2], &[kind as f64, s]);
            if step == 3 {
                mesh.set_material(0, 7., 2., 5.).unwrap();
            }
            if step == 4 {
                mesh.set_fixed(0, !mesh.is_fixed(0).unwrap()).unwrap();
            }
            if step > 0 {
                mesh.step_direct(1. / 32.).unwrap();
            }
            let e = mesh.element(0).unwrap();
            let mut out = vec![kind as f64, s];
            out.extend(e.nodes.map(|id| id as f64));
            out.extend(e.active.map(f64::from));
            out.extend(e.offsets.map(|id| id as f64));
            out.extend(e.temperatures);
            out.extend(e.rates);
            out.extend(
                e.increment([-1.5, -0.5, 0.5, 1.5].map(|n| n * (s + 1.)))
                    .unwrap(),
            );
            out.extend([
                e.volume,
                e.conductivity,
                e.density,
                e.specific_heat,
                e.nodal_capacity,
            ]);
            out.extend(components(e.gradient));
            out.extend(e.gradients.into_iter().flat_map(components));
            out.extend(e.stiffness.into_iter().flatten());
            out.extend(e.internal);
            out.extend(
                e.krm(s - 2., 0.125 * s, -50.)
                    .unwrap()
                    .into_iter()
                    .flatten(),
            );
            let load = e.load(UVW[step], WATTS[step]).unwrap();
            out.extend(load.shape);
            out.extend(load.powers);
            out.extend([load.det_j, load.temperature]);
            let deformed = xyz.map(|p| {
                Vec3::new(
                    4. - p.y + 0.125 * s * p.x,
                    5. + p.x,
                    6. + p.z * (1. + 0.05 * s),
                )
            });
            out.extend(
                e.rotation(deformed)
                    .unwrap()
                    .into_iter()
                    .flat_map(components),
            );
            assert_eq!(out.len(), r.len());
            for (j, (&a, &b)) in out.iter().zip(r).enumerate() {
                assert!(
                    (a - b).abs() < 1e-10,
                    "case {kind}, step {step}, column {j}: {a} != {b}"
                );
            }
            assert!(e.internal.iter().sum::<f64>().abs() < 1e-11);
            if step < 5 {
                mesh.add_point_power(0, UVW[step], WATTS[step]).unwrap();
            }
        }
    }
}

#[test]
fn apply_only_physical_loads_and_keep_earlier_snapshots() {
    let (mut mesh, xyz) = mesh(0);
    let before = mesh.element(0).unwrap();
    assert!(before.rotation([Vec3::ZERO; 4]).is_err());
    // A mirrored cell gets the negated reflection, a proper rotation, as
    // ChElementTetraCorot_4_P::UpdateRotation.
    let [a, b, c] = before.rotation([xyz[1], xyz[0], xyz[2], xyz[3]]).unwrap();
    assert!((a.dot(b.cross(c)) - 1.).abs() < 1e-12);
    assert_eq!(before.rotation(xyz).unwrap(), [Vec3::X, Vec3::Y, Vec3::Z]);
    assert!(before.krm(1., 0., f64::NAN).is_err());
    assert!(before.load(Vec3::X, f64::INFINITY).is_err());
    assert!(before.increment([f64::NAN; 4]).is_err());
    assert!(mesh.set_temperature_rate(0, f64::NAN).is_err());
    assert!(mesh.set_temperature_rate(4, 0.).is_err());
    assert!(mesh.set_material(0, 1., 0., 1.).is_err());
    assert!(mesh.set_material(0, 1., f64::MAX, f64::MAX).is_err());
    assert_eq!(mesh.element(0).unwrap().nodal_capacity, 1.);
    assert_eq!(mesh.element(1).unwrap_err(), Error::InvalidElement);
    assert_eq!(
        mesh.add_point_power(0, UVW[5], 1.),
        Err(Error::InvalidCoordinate)
    );
    assert!(mesh.add_point_power(1, Vec3::ZERO, 1.).is_err());
    // The last node overflows. Earlier nodes must not receive partial powers.
    mesh.set_power(3, f64::MAX).unwrap();
    assert_eq!(
        mesh.add_point_power(0, UVW[2], f64::MAX),
        Err(Error::NonFinite)
    );
    mesh.set_power(3, 0.).unwrap();
    for i in 0..4 {
        mesh.set_fixed(i, true).unwrap();
    }
    mesh.add_point_power(0, UVW[2], 4.).unwrap();
    let result = mesh.step_prescribed(1., &[]).unwrap();
    assert_eq!(result.reactions, [-29., 1., 7., 17.]);
    assert_eq!(mesh.temperature_rate(3), Some(-0.125));
    assert_eq!(before.active, [false, true, true, true]);
    assert_eq!(mesh.element(0).unwrap().active, [false; 4]);
    mesh.set_conductivity_curve(0, Some(&[(10., 1.)])).unwrap();
    assert_eq!(mesh.element(0).unwrap_err(), Error::InvalidMaterial);
    mesh.set_material(0, 6., 3., 2.).unwrap();
    assert_eq!(mesh.element(0).unwrap().conductivity, 6.);
}

#[test]
fn fixed_field_derivative_is_distinct_from_the_imposed_temperature_jump() {
    let (mut mesh, _) = mesh(0);
    mesh.add_point_power(0, Vec3::new(0.8, 0.1, 0.1), 1.)
        .unwrap();
    let result = mesh.step_prescribed(0.25, &[(0, 12.)]).unwrap();
    let snapshot = mesh.element(0).unwrap();
    assert_eq!(snapshot.rates[0], 0.25);
    assert_eq!(result.rates[0], 8.);
    assert_eq!(&snapshot.rates[1..], &result.rates[1..]);
    assert_eq!(snapshot.temperatures[0], 12.);
    mesh.set_fixed(0, false).unwrap();
    mesh.set_conductivity_curve(0, Some(&[(0., 2.), (30., 3.)]))
        .unwrap();
    let result = mesh.step_implicit(0.05, 40, 1e-8).unwrap();
    assert_eq!(result.balance.rates.len(), 4);
    for (i, &rate) in result.balance.rates.iter().enumerate() {
        assert_eq!(mesh.temperature_rate(i), Some(rate));
    }
}
