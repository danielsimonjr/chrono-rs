//! Compare periodic.mjs with the native SPH step: a flow between two fixed walls, driven by a body
//! force along the periodic axis X.
use chrono_rs::{
    geometry::Aabb,
    math::Vec3,
    mbs_yaml::sph::SphDescription,
    sph::{
        crm::Viscosity,
        problem::{box_side, BcType, Grid, ParticleProperties, Problem},
        run::{Config, Integrator, System},
        Eos, Kernel,
    },
};
use std::{env, fs};

const SPACING: f64 = 0.04;
const HALF: f64 = 0.18;

fn channel() -> System {
    let props = ParticleProperties {
        density: 1000.,
        viscosity: 50.,
        sound_speed: 10.,
        gravity: Vec3::ZERO,
        zero_height: Some(0.),
        velocity: None,
        mcc_spacing: None,
        base_pressure: 0.,
    };
    let mut d = SphDescription::default();
    d.sph.initial_spacing = SPACING;
    let config = Config {
        kernel: Kernel::CubicSpline,
        d0: SPACING,
        h: SPACING,
        eos: Eos::Tait,
        base_pressure: 0.,
        viscosity: Viscosity::Laminar,
        use_delta_sph: false,
        eps_min_dis: 0.01,
        gravity: Vec3::ZERO,
        body_force: Vec3::new(2., 0., 0.),
        free_surface_threshold: 0.8,
        shifting: None,
        integrator: Integrator::Rk2,
        ..Config::from_description(&d, &props).unwrap()
    };
    let mut p = Problem::new(Grid::Cartesian, SPACING, 3).unwrap();
    p.construct_box(
        Vec3::new(0.32, 0.32, 0.2),
        Vec3::ZERO,
        box_side::Z_NEG | box_side::Z_POS,
    )
    .unwrap();
    let domain = Aabb {
        min: Vec3::new(-HALF, -HALF, -0.32),
        max: Vec3::new(HALF, HALF, 0.52),
    };
    assert!(p.set_computational_domain(domain, [BcType::Periodic, BcType::Periodic, BcType::None]));
    System::from_problem(&mut p, config, &props, &[]).unwrap().0
}

fn main() {
    let path = env::args_os().nth(1).expect("expected periodic.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut run = channel();
    let mut worst = 0_f64;
    for row in 0..=20 {
        let (state, n) = (run.state(), run.num_fluid());
        let mean = |keep: &dyn Fn(f64) -> bool| {
            let layer = (0..n).filter(|&i| keep(state.position[i].z));
            let (sum, count) = layer.fold((0., 0), |(s, c), i| (s + state.velocity[i].x, c + 1));
            sum / f64::from(count)
        };
        let layer = |at: f64| mean(&move |z| (z - at).abs() < SPACING / 2.);
        let probe = state.position[..n].iter().map(|p| p.x);
        let change = state.rho_pres_mu[..n].iter().map(|r| (r[0] - 1000.).abs());
        let native = [
            run.time(),
            mean(&|_| true),
            layer(0.08),
            layer(0.),
            probe.fold(f64::INFINITY, f64::min),
            change.fold(0., f64::max),
        ];
        let mut fields = rows.next().expect("missing periodic sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-8,
                "sample {row}, column {j}, {value} vs {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
        if row < 20 {
            for _ in 0..10 {
                run.step(1e-3).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
    println!("21 periodic SPH samples, maximum absolute difference {worst:e}");
}
