// Host reference uses Chrono's CfdCalcDvDt_D and WaveFunction.
use chrono_rs::{
    fluid::{DensityMethod, Fluid, Marker, Piston, SurfaceGrid},
    math::Vec3,
    sph::{Eos, Kernel},
};

const H: f64 = 1. / 32.;
const MASS: f64 = 1000. * H * H * H;
const DT: f64 = 1. / 1024.;
const PISTON: Piston = Piston {
    delay: 1. / 16.,
    stroke: H / 8.,
    frequency: 4.,
};
const GRID: SurfaceGrid = SurfaceGrid {
    x_min: H / 2.,
    width: 2. * H,
    bins: 5,
    spacing: H,
    threshold: 2.4,
};

fn tank() -> (Fluid, Vec<Vec3>, Vec<Vec3>) {
    let mut f = Fluid::new(H, MASS, 1000., 10., 1., -9.81 * Vec3::Z).unwrap();
    f.configure(Kernel::CubicSpline, Eos::Tait, 0.).unwrap();
    assert!(f.set_stabilization(0.1, 0.));
    assert!(f.set_artificial_viscosity(Some(0.05)));
    let mut moving = vec![];
    let mut fixed = vec![];
    for x in 0..=11 {
        for y in 0..=4 {
            for z in 0..=5 {
                let p = Vec3::new(x as f64, y as f64, z as f64) * H;
                if x == 11 || y == 0 || y == 4 || z == 0 {
                    fixed.push(p);
                } else if x == 0 {
                    moving.push(p);
                } else if z <= 4 {
                    let pressure = (4.5 - z as f64) * H * 1000. * 9.81;
                    f.add_particle(
                        p,
                        Vec3::ZERO,
                        1000. * (1. + pressure / (1e5 / 7.)).powf(1. / 7.),
                    )
                    .unwrap();
                }
            }
        }
    }
    (f, moving, fixed)
}

#[test]
fn gravity_waves_and_wall_impulses() {
    let (mut f, moving, fixed) = tank();
    assert_eq!(
        (f.particles().len(), moving.len(), fixed.len()),
        (120, 15, 195)
    );
    let mut rows = include_str!("fluid-tank.csv").lines();
    let (mut drive, mut wall, mut momentum) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    for step in 1..=576 {
        let sample = step % 8 == 0 || step == 65;
        let load = f
            .step_wave_tank(DT, PISTON, &moving, &fixed, sample.then_some(GRID))
            .unwrap();
        drive += load.piston.impulse;
        wall += load.fixed_impulse;
        let next = f
            .particles()
            .iter()
            .fold(Vec3::ZERO, |p, s| p + MASS * s.velocity);
        let residual = next - momentum
            + load.piston.impulse
            + load.fixed_impulse
            + Vec3::Z * (9.81 * 120. * MASS * DT);
        assert!(residual.norm() < 1e-13);
        momentum = next;
        if !sample {
            assert!(load.surface.is_empty());
            continue;
        }
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 23);
        assert_eq!(row[0], step as f64);
        for (j, q) in [load.piston.force, load.fixed_force, drive, wall]
            .iter()
            .enumerate()
        {
            let k = 1 + 3 * j;
            let expected = Vec3::new(row[k], row[k + 1], row[k + 2]);
            assert!(
                (*q - expected).norm() < 1e-8,
                "step {step}, load {j} {q:?} vs {expected:?}"
            );
        }
        assert_eq!(load.surface.len(), 5);
        for (j, s) in load.surface.iter().enumerate() {
            assert_eq!(s.count as f64, row[13 + 2 * j]);
            assert!((s.height.unwrap() - row[14 + 2 * j]).abs() < 1e-10);
        }
        if step == 64 || step == 320 {
            drive = Vec3::ZERO;
            wall = Vec3::ZERO;
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_surface_measurements_restore_density_schedule() {
    let (mut f, moving, fixed) = tank();
    let (mut control, _, _) = tank();
    for sim in [&mut f, &mut control] {
        assert!(sim.set_density_reinitialization(Some((DensityMethod::Shepard, 2))));
    }
    for bad in [
        SurfaceGrid { bins: 0, ..GRID },
        SurfaceGrid {
            bins: 65537,
            ..GRID
        },
        SurfaceGrid {
            threshold: f64::NAN,
            ..GRID
        },
        SurfaceGrid { width: -1., ..GRID },
        SurfaceGrid {
            spacing: f64::MAX,
            ..GRID
        },
    ] {
        assert!(f
            .step_wave_tank(DT, PISTON, &moving, &fixed, Some(bad))
            .is_err());
        assert_eq!(f.particles(), control.particles());
        assert_eq!(f.time(), control.time());
        for sim in [&mut f, &mut control] {
            sim.step_wave_tank(DT, PISTON, &moving, &fixed, Some(GRID))
                .unwrap();
        }
        assert_eq!(f.particles(), control.particles());
    }
}

#[test]
fn strips_are_half_open_and_empty_bins_are_distinct_from_zero() {
    let mut f = Fluid::new(H, MASS, 1000., 10., 1., Vec3::ZERO).unwrap();
    for x in [0., 2., 3.] {
        f.add_particle(x * Vec3::X, Vec3::ZERO, 1000.).unwrap();
    }
    let grid = SurfaceGrid {
        x_min: 0.,
        width: 1.,
        bins: 3,
        ..GRID
    };
    let bins = f.surface_profile(grid, &[]).unwrap();
    assert_eq!(
        bins.iter().map(|b| b.height).collect::<Vec<_>>(),
        [Some(0.), None, Some(0.)]
    );
    let invalid = Marker {
        position: Vec3::Z * f64::NAN,
        ..Marker::default()
    };
    assert!(f.surface_profile(grid, &[invalid]).is_err());
}
