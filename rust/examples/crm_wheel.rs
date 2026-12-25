//! Compare crm-wheel.mjs with the native explicit SPH step: a wheel driven over the moving patch
//! of a CRM terrain (`terrain::crm::CrmTerrain` with `sph::run::System`). The rows agree to
//! 1e-9 max(1, |value|): the same steps run natively and in Wasm, apart from the libm functions
//! of the stress model and of the wheel orientation.
use chrono_rs::{
    math::{Quat, Vec3},
    sph::{
        boundary::Problem as Physics,
        crm::{Rheology, Viscosity},
        problem::{ParticleProperties, Shape},
        relocator::DefaultProperties,
        run::{BodyState, Config, Granular, Integrator, ProblemBody},
        Eos, Kernel,
    },
    terrain::crm::CrmTerrain,
};
use std::{env, fs};

const D0: f64 = 0.01;
const DT: f64 = 1e-4;
const STEPS: usize = 200;
const SPEED: f64 = 2.;
const RADIUS: f64 = 0.03;

fn wheel(step: usize) -> BodyState {
    let x = 0.25 + SPEED * step as f64 * DT;
    let angle = SPEED / RADIUS * step as f64 * DT;
    let (c, s) = ((angle / 2.).cos(), (angle / 2.).sin());
    let r = std::f64::consts::FRAC_1_SQRT_2;
    BodyState {
        position: Vec3::new(x, 0.05, 0.1),
        orientation: Quat::new(r * c, -r * c, r * s, r * s),
        velocity: Vec3::new(SPEED, 0., 0.),
        angular_velocity: Vec3::new(0., 0., SPEED / RADIUS),
        ..BodyState::default()
    }
}

fn main() {
    let path = env::args_os().nth(1).expect("expected crm-wheel.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let (e, nu, rho0) = (1e6, 0.3, 1700.);
    let config = Config {
        problem: Physics::Crm,
        kernel: Kernel::CubicSpline,
        d0: D0,
        h: 1.2 * D0,
        rho0,
        mu0: 0.001,
        sound_speed: (e / (3. * (1. - 2. * nu)) / rho0).sqrt(),
        eos: Eos::Tait,
        base_pressure: 0.,
        viscosity: Viscosity::ArtificialBilateral,
        artificial_viscosity: 0.5,
        use_delta_sph: false,
        density_delta: 0.,
        eps_min_dis: 0.01,
        gravity: Vec3::new(0., 0., -9.81),
        body_force: Vec3::ZERO,
        free_surface_threshold: 2.4,
        shifting: None,
        granular: Granular {
            rheology: Rheology::MuOfI,
            young_modulus: e,
            poisson_ratio: nu,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            mu_i0: 0.03,
            average_diameter: 0.005,
            cohesion: 0.,
            mcc_m: 1.,
            mcc_kappa: 0.01,
            mcc_lambda: 0.05,
            mcc_v_lambda: 1.8,
        },
        integrator: Integrator::Rk2,
        domain_min: Vec3::ZERO,
        domain_max: Vec3::ZERO,
        periodic: [false; 3],
        density_reinit_steps: i32::MAX as u32,
        proximity_search_steps: 1,
        variable_time_step: false,
        boundary_method: chrono_rs::sph::boundary::Method::Adami,
        consistent_gradient: false,
        consistent_laplacian: false,
    };
    let props = ParticleProperties {
        density: rho0,
        viscosity: config.mu0,
        sound_speed: config.sound_speed,
        gravity: config.gravity,
        zero_height: Some(0.08),
        velocity: Some(Vec3::ZERO),
        mcc_spacing: None,
        base_pressure: 0.,
    };
    let relocated = DefaultProperties {
        rho0,
        mu0: config.mu0,
    };
    let mut terrain =
        CrmTerrain::moving_patch(D0, 3, relocated, Vec3::new(0.3, 0.1, 0.08), 0.06, 0.02).unwrap();
    let body = ProblemBody {
        shapes: vec![Shape::Cylinder {
            center: Vec3::ZERO,
            rot: Quat::IDENTITY,
            radius: RADIUS,
            length: 0.04,
        }],
        state: wheel(0),
        check_embedded: true,
    };
    let (mut sys, _) = terrain.system(config, &props, &[body]).unwrap();
    let (mut moves, mut worst) = (0, 0_f64);
    for step in 0..STEPS {
        assert!(sys.set_body_state(0, wheel(step)));
        if terrain.synchronize_system(&mut sys, wheel(step).position.x) {
            moves += 1;
        }
        sys.step(DT).unwrap();
        if (step + 1) % 10 != 0 {
            continue;
        }
        let (f, t) = sys.body_load(0).unwrap();
        let native = [
            sys.time(),
            wheel(step).position.x,
            f64::from(moves),
            f.x,
            f.y,
            f.z,
            t.x,
            t.y,
            t.z,
        ];
        let mut fields = rows.next().expect("missing crm-wheel row").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs() / measured.abs().max(1.);
            assert!(
                error < 1e-9,
                "step {step}, column {j}, {value} vs {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    assert_eq!(moves, 2);
    println!(
        "{} crm-wheel rows, largest relative difference {worst:e}",
        STEPS / 10
    );
}
