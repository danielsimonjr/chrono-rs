//! Independent lattice solutions for CfdCalcRHS_D in SphForceWCSPH.cu.
//! h = d0 = 1, cubic spline. The nominal cell volume is 1 but the
//! reference particle volume m/rho0 is deliberately slightly different.
use chrono_rs::{fluid::Fluid, math::Vec3};
use std::f64::consts::PI;

const RHO: f64 = 2.;
const MASS: f64 = 1.98;
const VOLUME: f64 = MASS / RHO;
const C: f64 = 3.;
const CENTER: usize = 13;

// By cubic symmetry -sum r (grad W)^T = T I. For the xx component,
// only offsets with |x| = 1 contribute. The three shells have 2, 8,
// and 8 such neighbors, respectively.
fn moment() -> f64 {
    let radial = |d: f64| 0.75 * (2. - d).powi(2) / (PI * d);
    2. * radial(1.) + 8. * radial(2_f64.sqrt()) + 8. * radial(3_f64.sqrt())
}

// A vanishes by inversion symmetry. Hence G = I/T and L = I/(T m/rho0).
// CUDA narrows BOTH tensor entries to float before evaluating derivatives.
fn gradient_factor() -> f64 {
    moment() * f64::from((1. / moment()) as f32)
}

fn laplacian_factor() -> f64 {
    let t = VOLUME * moment();
    t * f64::from((1. / t) as f32)
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 2e-12 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

fn lattice(mass: f64, field: impl Fn(Vec3) -> (Vec3, f64)) -> Fluid {
    let mut fluid = Fluid::new(1., mass, RHO, C, 0.5, -Vec3::Z).unwrap();
    for z in -1..=1 {
        for y in -1..=1 {
            for x in -1..=1 {
                let p = Vec3::new(x as f64, y as f64, z as f64);
                let (v, rho) = field(p);
                fluid.add_particle(p, v, rho).unwrap();
            }
        }
    }
    fluid
}

#[test]
fn interior_affine_divergence_and_quadratic_viscous_acceleration() {
    let mut fluid = lattice(MASS, |p| {
        let Vec3 { x, y, z } = p;
        (
            Vec3::new(1. + 2. * x + y, -y + x * y + 2. * x * x, 3. * z - z * z),
            RHO,
        )
    });
    assert!(fluid.set_consistency(Some(1.)));
    let d = fluid.diagnostics(1., 2.4).unwrap()[CENTER];
    assert_eq!(d.fluid_neighbors, 26);
    close(d.position_divergence, 3. * moment());
    // div v = 2 - 1 + 3. The velocity gradient uses m/rho_j, while
    // the matrix G used the nominal volume d0^3.
    close(d.density_rate, -RHO * VOLUME * gradient_factor() * 4.);
    // Lap v = (0,4,-2). The kinematic viscosity is mu/rho0.
    let nu = 0.5 / RHO;
    close(d.acceleration.x, 0.);
    close(d.acceleration.y, 4. * nu * laplacian_factor());
    close(d.acceleration.z, -1. - 2. * nu * laplacian_factor());
    close(d.force.y, MASS * d.acceleration.y);

    // The corrected branch replaces even the unilateral viscosity path.
    assert!(fluid.set_artificial_viscosity(Some(0.3)));
    assert_eq!(fluid.diagnostics(1., 2.4).unwrap()[CENTER], d);
}

#[test]
fn corrected_pressure_uses_pressure_sum_and_each_neighbors_density() {
    let mut fluid = lattice(MASS, |p| (Vec3::ZERO, 3. + 0.25 * p.x));
    assert!(fluid.set_consistency(Some(1.)));
    assert!(fluid.set_stabilization(0.2, 0.));
    let d = fluid.diagnostics(1., 2.4).unwrap()[CENTER];
    // GradientOperator receives -p_i and +p_j. Each side of the stencil
    // contributes half the scalar moment, with opposite gradient signs.
    let pressure = |rho: f64| C * C * (rho - RHO);
    let side = |rho: f64| (pressure(3.) + pressure(rho)) / rho;
    let gradient = MASS * gradient_factor() * (side(3.25) - side(2.75)) / 2.;
    close(d.acceleration.x, -gradient / 3.);
    close(d.acceleration.y, 0.);
    close(d.acceleration.z, -1.);
    // The corrected continuity equation replaces the delta-SPH rate.
    close(d.density_rate, 0.);
}

#[test]
fn periodic_shear_controls_adaptive_step_and_euler_decay() {
    let nu = 8.;
    let mut fluid = Fluid::new(1., MASS, RHO, C, nu * RHO, Vec3::ZERO).unwrap();
    assert!(fluid.set_consistency(Some(1.)));
    assert!(fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(6., 6., 6.), [true; 3]));
    for x in 0..6 {
        let v = if x % 2 == 0 { Vec3::Y } else { -Vec3::Y };
        for y in 0..6 {
            for z in 0..6 {
                fluid
                    .add_particle(Vec3::new(x as f64, y as f64, z as f64), v, RHO)
                    .unwrap();
            }
        }
    }
    // Only |dx| = 1 contributes to the Laplacian, with velocity jump
    // twice the local velocity. The largest radial speed is on XY diagonals.
    let decay = 4. * nu * laplacian_factor();
    let limits = fluid.time_step_limits().unwrap();
    close(limits.courant, 1. / (C + 2. / 2.01));
    close(limits.acceleration, 1. / decay.sqrt());
    close(limits.recommended, 0.3 / decay.sqrt());
    assert_eq!(fluid.time(), 0.);
    let dt = fluid.step_adaptive(1., false).unwrap();
    close(dt, limits.recommended);
    for (i, p) in fluid.particles().iter().enumerate() {
        let sign = if i / 36 % 2 == 0 { 1. } else { -1. };
        close(p.velocity.y, sign * (1. - dt * decay));
        close(p.density, RHO);
    }
}

#[test]
fn correction_is_opt_in_and_falls_back_per_particle() {
    let field = |p: Vec3| (p, RHO);
    let mut fluid = lattice(MASS, field);
    let baseline = fluid.diagnostics(1., 2.4).unwrap();
    close(baseline[CENTER].density_rate, -3. * MASS * moment());
    assert!(fluid.set_consistency(Some(1.)));
    let corrected = fluid.diagnostics(1., 2.4).unwrap();
    assert_ne!(
        corrected[CENTER].density_rate,
        baseline[CENTER].density_rate
    );
    // A corner has only seven neighbors and inadequate kernel support.
    assert_eq!(corrected[0], baseline[0]);
    for spacing in [0., -1., f64::NAN, f64::INFINITY, 1e-200, 1e200] {
        assert!(!fluid.set_consistency(Some(spacing)));
    }
    assert_eq!(fluid.diagnostics(1., 2.4).unwrap(), corrected);
    assert!(fluid.set_consistency(None));
    assert_eq!(fluid.diagnostics(1., 2.4).unwrap(), baseline);

    // At the center, increasing d0 fails the G determinant check alone.
    // Increasing m at fixed d0 fails the L determinant check alone.
    for (mass, spacing) in [(MASS, 1.25), (2.6, 1.)] {
        let mut f = lattice(mass, field);
        let ordinary = f.diagnostics(1., 2.4).unwrap()[CENTER];
        assert!(f.set_consistency(Some(spacing)));
        assert_eq!(f.diagnostics(1., 2.4).unwrap()[CENTER], ordinary);
    }
}

#[test]
fn singular_line_with_adequate_kernel_weight_uses_standard_rates() {
    let mut fluid = Fluid::new(1., MASS, RHO, C, 0.5, Vec3::ZERO).unwrap();
    for i in -2..=2 {
        let pos = Vec3::X * (i as f64 / 4.);
        fluid.add_particle(pos, -pos, RHO).unwrap();
    }
    // At the center sum W > 1, but only the XX moment is observable.
    let baseline = fluid.diagnostics(1., 2.4).unwrap();
    assert!(baseline[2].density_rate > 0.);
    assert!(fluid.set_consistency(Some(1.)));
    assert_eq!(fluid.diagnostics(1., 2.4).unwrap(), baseline);
}
