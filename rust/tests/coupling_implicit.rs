//! Solid-first HHT rollback and sampled buoyancy from coupling-buoyancy.sh.
use chrono_rs::{
    coupling::{InterfaceMap, IterationSettings, SphereDrop, SphereDropConfig},
    math::Vec3,
};

#[test]
fn rejected_windows_restore_clocks_and_hht_acceleration() {
    let mut rows = include_str!("coupling-implicit.csv").lines();
    let mut count = 0;
    for (id, (height, velocity, width, solid_step, fluid_step, relaxation)) in [
        (0.124, -0.75, 1. / 256., 3. / 2048., 5. / 2048., 1.),
        (0.025, 1.5, 7. / 1024., 5. / 1024., 1. / 512., 0.75),
    ]
    .into_iter()
    .enumerate()
    {
        let mut model = SphereDrop::new(SphereDropConfig {
            height,
            velocity,
            solid_step,
            window_size: width,
            windows: 16,
            ..Default::default()
        })
        .unwrap();
        let settings = IterationSettings {
            fluid_step,
            relaxation,
            ..Default::default()
        };
        for window in 1..=16 {
            let initial = model.state();
            if window == 2 {
                let exhausted = model
                    .trial_implicit(IterationSettings {
                        max_iterations: 1,
                        ..settings
                    })
                    .unwrap();
                assert!(!exhausted.converged);
                assert_eq!(exhausted.iterations.len(), 1);
                assert_eq!(model.state(), initial);
                assert!(model.accept().is_none());
            }
            let trace = model.trial_implicit(settings).unwrap();
            assert!(trace.converged);
            assert_eq!(model.state(), initial);
            assert!(model.trial_implicit(settings).is_none());
            assert!(model.trial().is_none());
            for (steps, cap) in [
                (&trace.solid_steps, solid_step),
                (&trace.fluid_steps, fluid_step),
            ] {
                assert_eq!(steps.iter().sum::<f64>(), width);
                assert!(steps.iter().all(|&h| h > 0. && h <= cap));
            }
            for (i, trial) in trace.iterations.iter().enumerate() {
                let solid = trial.exchange;
                let end = solid.end;
                assert_eq!(solid.start, initial);
                assert_eq!(solid.substeps as usize, trace.solid_steps.len());
                assert_eq!(
                    trial.response,
                    model.fluid().sample(end.height, end.velocity).unwrap()
                );
                assert_eq!(trial.response.force - solid.force, trial.residual);
                let accepted = i + 1 == trace.iterations.len();
                assert_eq!(trial.residual.abs() <= settings.tolerance, accepted);
                let actual = [
                    id as f64,
                    window as f64,
                    (i + 1) as f64,
                    f64::from(accepted),
                    f64::from(solid.substeps),
                    *trace.solid_steps.last().unwrap(),
                    trace.fluid_steps.len() as f64,
                    *trace.fluid_steps.last().unwrap(),
                    initial.time,
                    end.time,
                    initial.time + trace.fluid_steps.iter().sum::<f64>(),
                    initial.height,
                    initial.velocity,
                    initial.acceleration,
                    solid.force,
                    end.height,
                    end.velocity,
                    end.acceleration,
                    trial.response.force,
                    trial.residual,
                ];
                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(actual.len(), expected.len());
                for (got, want) in actual.into_iter().zip(expected) {
                    assert!((got - want).abs() < 1e-11, "row {count}, {got} vs {want}");
                }
                count += 1;
            }
            if window == 2 {
                assert!(model.reject());
                assert_eq!(model.state(), initial);
                assert_eq!(model.trial_implicit(settings).unwrap(), trace);
            }
            let accepted = trace.iterations.last().unwrap().exchange;
            assert_eq!(model.accept().unwrap(), accepted);
            assert_eq!(model.state(), accepted.end);
        }
        assert!(model.trial_implicit(settings).is_none());
    }
    assert!(rows.next().is_none());
    assert_eq!(count, 270);
}

#[test]
fn failed_iteration_and_invalid_controls_cannot_stage_or_consume_a_window() {
    let settings = IterationSettings::default();
    let mut model = SphereDrop::new(SphereDropConfig::default()).unwrap();
    let initial = model.state();
    for bad in [
        IterationSettings {
            fluid_step: 0.,
            ..settings
        },
        IterationSettings {
            fluid_step: 1e-10,
            ..settings
        },
        IterationSettings {
            fluid_step: 0.011,
            ..settings
        },
        IterationSettings {
            tolerance: f64::INFINITY,
            ..settings
        },
        IterationSettings {
            tolerance: 0.,
            ..settings
        },
        IterationSettings {
            relaxation: 0.,
            ..settings
        },
        IterationSettings {
            relaxation: 1.1,
            ..settings
        },
        IterationSettings {
            max_iterations: 0,
            ..settings
        },
        IterationSettings {
            max_iterations: 1001,
            ..settings
        },
    ] {
        assert!(model.trial_implicit(bad).is_none());
        assert!(model.accept().is_none());
        assert_eq!(model.state(), initial);
    }
    let explicit = model.trial().unwrap();
    assert!(model.trial_implicit(settings).is_none());
    assert_eq!(model.accept().unwrap(), explicit);
    // This initially dry sphere enters the fluid at a speed whose square
    // overflows. The failure occurs after forming the tentative solid state.
    let mut fast = SphereDrop::new(SphereDropConfig {
        velocity: -1e200,
        ..Default::default()
    })
    .unwrap();
    let start = fast.state();
    assert!(fast.trial_implicit(settings).is_none());
    assert_eq!(fast.state(), start);
    assert!(!fast.reject());
}

#[test]
fn mapped_forces_preserve_total_force_and_interface_power() {
    let solid = [Vec3::ZERO, Vec3::Z, Vec3::X];
    let fluid = [
        Vec3::Z * 1.01,
        Vec3::X * 0.5,
        Vec3::Z * 2.,
        Vec3::new(0.1, 1., 0.),
    ];
    let map = InterfaceMap::new(&solid, &fluid).unwrap();
    assert_eq!(map.indices(), [1, 0, 1, 0]);
    let v = [
        Vec3::new(2., 3., -4.),
        Vec3::new(1., 5., 7.),
        Vec3::new(8., 8., 8.),
    ];
    let forces = [
        Vec3::new(1., 0., 4.),
        Vec3::new(2., 3., 4.),
        Vec3::new(-1., 2., -3.),
        Vec3::new(4., 1., 1.),
    ];
    let loads = map.conservative(&forces).unwrap();
    let samples = map.consistent(&v).unwrap();
    assert_eq!(samples, [v[1], v[0], v[1], v[0]]);
    assert_eq!(
        loads,
        [forces[1] + forces[3], forces[0] + forces[2], Vec3::ZERO]
    );
    let power = |a: &[Vec3], b: &[Vec3]| a.iter().zip(b).map(|(&x, &y)| x.dot(y)).sum::<f64>();
    assert_eq!(power(&loads, &v), power(&forces, &samples));
    assert!(map.consistent(&fluid).is_none());
    assert!(map.conservative(&v).is_none());
    assert!(map.conservative(&[Vec3::X * 1e308; 4]).is_none());
    assert!(InterfaceMap::new(&solid, &[]).is_none());
    assert!(InterfaceMap::new(&solid, &[Vec3::new(0., f64::NAN, 0.)]).is_none());
    assert!(InterfaceMap::new(&[Vec3::ZERO; 4001], &[Vec3::X; 4000]).is_none());
}

#[test]
fn moving_reference_vertices_match_chrono_force_and_moment() {
    let map = InterfaceMap::new(
        &[Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        &[
            Vec3::X * 1.1,
            Vec3::Z * 0.8,
            -Vec3::Y * 0.1,
            Vec3::new(1., 0.1, 0.),
            Vec3::Y * 1.1,
            Vec3::new(0.1, 0., 1.),
        ],
    )
    .unwrap();
    assert_eq!(map.indices(), [1, 3, 0, 1, 2, 3]);
    let csv = include_str!("coupling-map.csv");
    assert_eq!(csv.lines().count(), 4);
    for (i, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 88);
        assert_eq!(row[0], i as f64);
        let xyz = |j: usize| Vec3::new(row[j], row[j + 1], row[j + 2]);
        let positions: Vec<_> = (0..4).map(|j| xyz(4 + 6 * j)).collect();
        let speeds: Vec<_> = (0..4).map(|j| xyz(7 + 6 * j)).collect();
        let forces: Vec<_> = (0..6).map(|j| xyz(34 + 9 * j)).collect();
        let mapped = map.consistent(&positions).unwrap();
        let velocity = map.consistent(&speeds).unwrap();
        for j in 0..6 {
            assert_eq!(mapped[j], xyz(28 + 9 * j));
            assert_eq!(velocity[j], xyz(31 + 9 * j));
        }
        let (force, moment) = map.resultant(&forces, &positions, xyz(1)).unwrap();
        assert!((force - xyz(82)).norm() < 1e-12);
        assert!((moment - xyz(85)).norm() < 1e-12);
        let power = force.dot(Vec3::new(0.125, -1., 2.)) + moment.dot(Vec3::new(1., 0.5, -2.));
        let work_rate = forces
            .iter()
            .zip(&velocity)
            .map(|(f, v)| f.dot(*v))
            .sum::<f64>();
        assert!((power - work_rate).abs() < 1e-12);
        assert!(map.resultant(&forces, &positions[1..], xyz(1)).is_none());
    }
}
