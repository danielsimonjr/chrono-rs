//! Host replay of WaveFunction and CfdCalcDvDt_D, see src/tests/rust/fluid-piston.sh.
use chrono_rs::{
    fluid::{Error, Fluid, Marker, Piston},
    math::Vec3,
    sph::{Eos, Kernel},
};

const DT: f64 = 1. / 4096.;
const PISTON: Piston = Piston {
    delay: 0.125,
    stroke: 0.001,
    frequency: 2.,
};

fn channel(artificial: bool) -> Fluid {
    let mut fluid = Fluid::new(0.025, 0.015625, 1000., 40., 1., Vec3::ZERO).unwrap();
    fluid.configure(Kernel::CubicSpline, Eos::Tait, 0.).unwrap();
    assert!(fluid.set_stabilization(0.1, 0.));
    if artificial {
        assert!(fluid.set_artificial_viscosity(Some(0.02)));
    }
    for i in 1..=4 {
        fluid
            .add_particle(Vec3::X * (i as f64 * 0.025), Vec3::ZERO, 1000.)
            .unwrap();
    }
    fluid
}

#[test]
fn two_cycles_with_fixed_wall_and_both_viscosities() {
    let mut rows = include_str!("fluid-piston.csv").lines();
    for mode in 0..=1 {
        let mut fluid = channel(mode == 1);
        let mut impulse = 0.;
        for step in 1..=4608 {
            let load = fluid
                .step_piston(DT, PISTON, &[Vec3::ZERO], &[Vec3::X * 0.125])
                .unwrap();
            impulse += load.impulse.x;
            assert_eq!(load.impulse, load.force * DT);
            if step % 64 == 0 || step == 513 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 19);
                assert_eq!(&row[..2], &[mode as f64, step as f64]);
                let m = load.motion;
                let mut values = vec![
                    m.position.x,
                    m.velocity.x,
                    m.acceleration.x,
                    load.force.x,
                    impulse,
                ];
                for p in fluid.particles() {
                    values.extend([p.position.x, p.velocity.x, p.density]);
                }
                for (i, (&x, &y)) in values.iter().zip(&row[2..]).enumerate() {
                    assert!(
                        (x - y).abs() <= 1e-10 * (1. + y.abs()),
                        "{mode} step {step} field {i} {x} vs {y}"
                    );
                }
            }
            if step == 2560 {
                impulse = 0.;
            }
        }
        assert_eq!(fluid.time(), 4608. * DT);
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_motion_or_wall_preserves_channel() {
    let mut f = channel(false);
    let initial = f.particles().to_vec();
    for bad in [
        Piston {
            delay: -1.,
            ..PISTON
        },
        Piston {
            stroke: f64::NAN,
            ..PISTON
        },
        Piston {
            frequency: f64::MAX,
            ..PISTON
        },
        Piston {
            frequency: 0.,
            ..PISTON
        },
    ] {
        assert_eq!(
            f.step_piston(DT, bad, &[Vec3::ZERO], &[]),
            Err(Error::InvalidState)
        );
    }
    assert!(f.step_piston(DT, PISTON, &[], &[]).is_err());
    assert!(f
        .step_piston(DT, PISTON, &[Vec3::ZERO], &[Vec3::X * f64::INFINITY])
        .is_err());
    assert!(f.step_piston(0., PISTON, &[Vec3::ZERO], &[]).is_err());
    assert_eq!(f.particles(), initial);
    assert_eq!(f.time(), 0.);
    assert_eq!(PISTON.motion(0.).unwrap(), Marker::default());
    assert!(PISTON.motion(PISTON.delay).unwrap().acceleration.x > 0.);
}

#[test]
fn sum_reactions_on_translated_markers_excludes_fixed_wall() {
    let mut f = channel(false);
    let mut g = channel(false);
    let piston = Piston {
        delay: 0.,
        ..PISTON
    };
    let moving = [Vec3::Y * -0.01, Vec3::Y * 0.01];
    let fixed = Vec3::X * 0.12;
    for _ in 0..50 {
        let m = piston.motion(g.time()).unwrap();
        let reactions = g
            .step_markers(
                DT,
                &[
                    Marker {
                        position: m.position + moving[0],
                        ..m
                    },
                    Marker {
                        position: m.position + moving[1],
                        ..m
                    },
                    Marker {
                        position: fixed,
                        ..Marker::default()
                    },
                ],
            )
            .unwrap();
        let step = f.step_piston(DT, piston, &moving, &[fixed]).unwrap();
        assert_eq!(step.force, reactions[0] + reactions[1]);
        assert_eq!(f.particles(), g.particles());
    }
}

#[test]
fn periodic_translation_keeps_small_stroke_at_large_world_coordinates() {
    fn simulate(x: f64) -> Fluid {
        let mut f = Fluid::new(0.025, 0.015625, 1000., 40., 1., Vec3::ZERO).unwrap();
        assert!(f.set_periodic_domain(Vec3::ZERO, Vec3::new(1., 1., 1.), [true, false, false]));
        f.add_particle(Vec3::X * 0.025, Vec3::ZERO, 1000.).unwrap();
        let piston = Piston {
            delay: 0.,
            ..PISTON
        };
        for _ in 0..24 {
            f.step_piston(DT, piston, &[Vec3::X * x], &[]).unwrap();
        }
        f
    }
    let local = simulate(0.);
    assert!(local.particles()[0].velocity.x > 0.);
    assert_eq!(local.particles(), simulate(2f64.powi(50)).particles());
}
