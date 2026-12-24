//! Replay of src/tests/rust/external-dynamics.sh: ExternalOde (ChExternalDynamicsODE) and ExternalDae
//! (ChExternalDynamicsDAE) of physics::System next to a free body, with the explicit and implicit steppers, and the
//! protected hooks of both classes.
use chrono_rs::math::Vec3;
use chrono_rs::physics::{
    Body, DaeModel, Error, ExternalDae, ExternalOde, LinearOde, OdeModel, PendulumDae, RotorDae,
    System, VanDerPolOde,
};
use chrono_rs::timestepper::Type;

// Closed-form updates and dense block solves of an 80-step history, relative to the larger of 1 and the value. The
// C++ solves with Eigen's SparseLU, the port with dense elimination, so the last bits differ. Model 5 uses TOL_FD.
const TOL: f64 = 1e-11;

fn vdp(mu: f64, stiff: bool, analytic: bool) -> VanDerPolOde {
    let initial = if mu > 2. { [1.5, -0.5] } else { [2., 0.] };
    VanDerPolOde::new(mu, [0.8, 1.3], initial, stiff, analytic).unwrap()
}

fn linear() -> LinearOde {
    let a = [-40., 2., 0., 1., -3., 1.5, 0., 0.5, -1.];
    LinearOde::new(
        &a,
        &[1., 0., -0.5],
        &[0., 2., 0.],
        2.,
        &[1., -1., 0.5],
        (true, true),
    )
    .unwrap()
}

fn rotor() -> RotorDae {
    RotorDae {
        stiffness: 25.,
        damping: 0.8,
        torque: 0.4,
        angle: 1.1,
        speed: -0.7,
    }
}

enum Model {
    Ode(Box<dyn OdeModel>),
    Dae(Box<dyn DaeModel>),
}

fn model(id: usize) -> Model {
    match id {
        0 => Model::Ode(Box::new(vdp(1.5, false, false))),
        1 => Model::Ode(Box::new(vdp(6., true, false))),
        2 => Model::Ode(Box::new(vdp(6., true, true))),
        3 => Model::Ode(Box::new(linear())),
        4 => Model::Dae(Box::new(PendulumDae::standard(true, false, false, false))),
        5 => Model::Dae(Box::new(PendulumDae::standard(false, true, true, false))),
        6 => Model::Dae(Box::new(PendulumDae::standard(false, true, true, true))),
        _ => Model::Dae(Box::new(rotor())),
    }
}

const TYPES: [Type; 5] = [
    Type::EulerImplicitLinearized,
    Type::EulerExplicitII,
    Type::RungeKutta,
    Type::Heun,
    Type::Leapfrog,
];

fn world(id: usize, stepper: usize) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.set_timestepper_type(TYPES[stepper]).unwrap();
    let mut body = Body::new(2., Vec3::ZERO).unwrap();
    body.velocity = Vec3::new(0., 0., 1.5);
    world.add_body(body);
    match model(id) {
        Model::Ode(m) => world.add_external_ode(ExternalOde::new(m).unwrap()),
        Model::Dae(m) => world.add_external_dae(ExternalDae::new(m).unwrap()),
    }
    .unwrap();
    world
}

/// The values of a step row: ODE states and right side, or DAE states, derivatives, force and (pendulum)
/// multipliers; then body z and vz.
fn sample(world: &System) -> Vec<f64> {
    let mut out = Vec::new();
    if let Some(o) = world.external_ode(0) {
        out.extend(o.states());
        out.extend(o.rhs());
    } else {
        let d = world.external_dae(0).unwrap();
        out.extend(d.states());
        out.extend(d.state_derivatives());
        out.extend(d.force());
        out.extend(d.multipliers());
    }
    let body = &world.bodies()[0];
    out.extend([body.position.z, body.velocity.z]);
    out
}

fn numbers(fields: &[&str]) -> Vec<f64> {
    fields.iter().map(|f| f.parse().unwrap()).collect()
}

fn close(label: &str, got: &[f64], want: &[f64], tol: f64) -> f64 {
    assert_eq!(got.len(), want.len(), "{label}: {got:?} vs {want:?}");
    let mut worst = 0f64;
    for (g, w) in got.iter().zip(want) {
        let e = (g - w).abs() / w.abs().max(1.);
        worst = worst.max(e);
        assert!(e <= tol, "{label}: {got:?} vs {want:?}");
    }
    worst
}

#[test]
fn steps_match_the_compiled_items() {
    let csv = include_str!("external-dynamics.csv");
    let mut runs: Vec<((usize, usize), System)> = Vec::new();
    let (mut count, mut worst, mut worst_fd) = (0, 0f64, 0f64);
    for line in csv.lines().filter(|l| l.starts_with("0,")) {
        let f: Vec<&str> = line.split(',').collect();
        let (id, stepper, k): (usize, usize, usize) = (
            f[1].parse().unwrap(),
            f[2].parse().unwrap(),
            f[3].parse().unwrap(),
        );
        let want = numbers(&f[4..]);
        if k == 0 {
            runs.push(((id, stepper), world(id, stepper)));
        } else {
            runs.last_mut().unwrap().1.step(0.0125).unwrap();
        }
        let (key, world) = runs.last().unwrap();
        assert_eq!(*key, (id, stepper));
        let mut got = vec![world.time()];
        got.extend(sample(world));
        if id == 5 && stepper == 0 {
            worst_fd = worst_fd.max(close(line, &got, &want, TOL_FD));
        } else {
            worst = worst.max(close(line, &got, &want, TOL));
        }
        count += 1;
    }
    assert_eq!(count, 8 * 5 * 81);
    eprintln!(
        "external dynamics: {count} rows, largest relative error {worst:e}, model 5 {worst_fd:e}"
    );
}

#[test]
fn info_rows_match() {
    for line in include_str!("external-dynamics.csv")
        .lines()
        .filter(|l| l.starts_with("1,"))
    {
        let f: Vec<&str> = line.split(',').collect();
        let id: usize = f[2].parse().unwrap();
        let flag = |s: &str| s == "1";
        match model(id) {
            Model::Ode(m) => {
                let item = ExternalOde::new(m).unwrap();
                assert_eq!(item.num_states(), f[3].parse::<usize>().unwrap());
                assert_eq!(item.num_coords_pos_level(), item.num_states());
                assert_eq!(item.is_stiff(), flag(f[4]));
                close(line, &item.initial_states(), &numbers(&f[5..]), 0.);
                assert_eq!(item.states(), item.initial_states().as_slice());
                assert!(item.rhs().iter().all(|&r| r == 0.));
            }
            Model::Dae(m) => {
                let item = ExternalDae::new(m).unwrap();
                let sizes = [
                    item.num_states(),
                    item.num_state_derivatives(),
                    item.num_constraints(),
                ];
                assert_eq!(sizes.map(|n| n.to_string()), [f[3], f[4], f[5]]);
                let flags = [
                    item.in_explicit_form(),
                    item.is_stiff(),
                    item.is_rheonomous(),
                ];
                assert_eq!(flags, [flag(f[6]), flag(f[7]), flag(f[8])]);
                let mut both = item.initial_states();
                both.extend(item.initial_state_derivatives());
                close(line, &both, &numbers(&f[9..]), 0.);
                assert_eq!(
                    item.state_accelerations(),
                    vec![0.; item.num_state_derivatives()]
                );
            }
        }
    }
}

fn hook(name: &str) -> Vec<f64> {
    let line = include_str!("external-dynamics.csv")
        .lines()
        .find(|l| l.starts_with(&format!("2,{name},")))
        .unwrap();
    numbers(&line.split(',').collect::<Vec<_>>()[3..])
}

#[test]
fn ode_hooks_match() {
    let mut item = ExternalOde::new(Box::new(vdp(6., true, false))).unwrap();
    let (mut x, mut v) = ([9.; 2], [0.; 2]);
    item.int_state_gather(&mut x, &mut v);
    let mut xv = x.to_vec();
    xv.extend(v);
    xv.push(item.num_coords_pos_level() as f64);
    close("X", &xv, &hook("1,4"), 0.);
    item.int_state_scatter(&v, 0.25).unwrap();
    let mut r = [0.5; 2];
    item.load_residual_f(&mut r, 2.);
    close("F", &r, &hook("1,0"), 1e-15);
    // Update and ComputeJac called again at the same time and state give the same terms.
    let (rhs, jac) = (item.rhs().to_vec(), item.jacobian().to_vec());
    item.update(0.25).unwrap();
    item.compute_jac(0.25).unwrap();
    assert_eq!(
        (item.rhs(), item.jacobian()),
        (rhs.as_slice(), jac.as_slice())
    );
    let mut r = [0.5; 2];
    item.load_residual_mv(&mut r, &[3., -2.], -1.5);
    close("Mv", &r, &hook("1,1"), 0.);
    let mut md = [0.25; 2];
    item.load_lumped_mass(&mut md, 3.);
    close("Md", &[md[0], md[1], 0.], &hook("1,2"), 0.);
    let mut a = [0.; 2];
    item.int_state_gather_acceleration(&mut a);
    close("A", &a, &hook("1,3"), 1e-15);
    // Forward-difference Jacobian of the stiff model against the analytic one at the same state.
    let fd = item.jacobian().to_vec();
    let mut exact = ExternalOde::new(Box::new(vdp(6., true, true))).unwrap();
    exact.int_state_scatter(&v, 0.25).unwrap();
    close("ComputeJac", &fd, exact.jacobian(), 1e-6);
    // The correction block c_a I + c_v J of LoadKRMMatrices and the unit mass.
    let h = exact.correction_matrix(1., -0.01);
    let j = exact.jacobian();
    close(
        "KRM",
        &h,
        &[
            1. - 0.01 * j[0],
            -0.01 * j[1],
            -0.01 * j[2],
            1. - 0.01 * j[3],
        ],
        1e-15,
    );
    let plain = ExternalOde::new(Box::new(vdp(1.5, false, false))).unwrap();
    assert_eq!(plain.correction_matrix(2., -0.01), vec![2., 0., 0., 2.]);
    assert!(plain.jacobian().is_empty());
}

#[test]
fn dae_hooks_match() {
    let mut item =
        ExternalDae::new(Box::new(PendulumDae::standard(false, true, true, true))).unwrap();
    let (y0, yd0) = (item.initial_states(), item.initial_state_derivatives());
    item.int_state_scatter(&y0, &yd0, 0.25).unwrap();
    let force = item.force().to_vec();
    item.update(0.25).unwrap();
    assert_eq!(item.force(), force.as_slice());
    let mut r = [0.5; 2];
    item.load_residual_f(&mut r, 2.);
    close("F", &r, &hook("6,0"), 1e-15);
    let mut r = [0.5; 2];
    item.load_residual_mv(&mut r, &[3., -2.], -1.5).unwrap();
    close("Mv", &r, &hook("6,1"), 1e-15);
    let mut md = [0.25; 2];
    item.load_lumped_mass(&mut md, 3.);
    close("Md", &[md[0], md[1], 0.], &hook("6,2"), 0.);
    let mut qc = [0.125];
    item.load_constraint_c(&mut qc, 4.);
    close("C", &qc, &hook("6,5"), 1e-15);
    let mut qc = [0.125];
    item.load_constraint_ct(&mut qc, 4.);
    close("Ct", &qc, &hook("6,6"), 1e-14);
    let mut r = [0.5; 2];
    item.load_residual_cql(&mut r, &[1.75], -2.);
    close("CqL", &r, &hook("6,7"), 1e-15);
    let n = [
        item.num_states(),
        item.num_state_derivatives(),
        item.num_constraints(),
        item.num_constraints(),
    ];
    close("N", &n.map(|n| n as f64), &hook("6,8"), 0.);
    // Cq w of ChSystem::LoadConstraint_Cqv, from the Jacobian of the last update.
    let mut g = [1.];
    item.load_constraint_cqv(&mut g, &[0.5, -1.], 2.);
    assert_eq!(g[0], 1. + 2. * (2. * y0[0] * 0.5 - 2. * y0[1]));
    // The finite-difference Ct and force Jacobians against the analytic ones.
    let mut fd =
        ExternalDae::new(Box::new(PendulumDae::standard(false, true, true, false))).unwrap();
    fd.int_state_scatter(&y0, &yd0, 0.25).unwrap();
    close(
        "ComputeConstraintDerivative",
        fd.constraints().1,
        item.constraints().1,
        1e-6,
    );
    let jac = fd.compute_force_jacobian(1e-4, 0.01).unwrap();
    close(
        "ComputeForceJacobian",
        &jac,
        &item.compute_force_jacobian(1e-4, 0.01).unwrap(),
        1e-8,
    );
    // The correction block c_a M - J.
    let j = item.compute_force_jacobian(1e-4, 0.01).unwrap();
    let h = item.correction_matrix(1., -0.01, -1e-4).unwrap();
    close("KRM", &h, &[2. - j[0], 0.3, 0.3, 2. - j[3]], 1e-15);
    assert_eq!(item.mass_matrix(), Some(&[2., 0.3, 0.3, 2.][..]));
    // Accelerations and multipliers go through the item unchanged.
    item.int_state_scatter_acceleration(&[1.5, -2.5]);
    item.int_state_scatter_reactions(&[4.25]);
    let (mut a, mut l) = ([0.; 2], [0.]);
    item.int_state_gather_acceleration(&mut a);
    item.int_state_gather_reactions(&mut l);
    assert_eq!((a, l), ([1.5, -2.5], [4.25]));
    let (mut x, mut v) = ([0.; 2], [0.; 2]);
    item.int_state_gather(&mut x, &mut v);
    assert_eq!((x.to_vec(), v.to_vec()), (y0.clone(), yd0.clone()));
}

#[test]
fn rotor_increments_match() {
    let item = ExternalDae::new(Box::new(rotor())).unwrap();
    let x = [1.1f64.cos(), 1.1f64.sin()];
    let mut next = [0.; 2];
    item.int_state_increment(&mut next, &x, &[0.35]).unwrap();
    let mut back = [0.];
    item.int_state_get_increment(&next, &x, &mut back).unwrap();
    close("Inc", &[next[0], next[1], back[0]], &hook("7,9"), 1e-15);
    // Equal counts add and subtract.
    let p = ExternalDae::new(Box::new(PendulumDae::standard(true, false, false, false))).unwrap();
    let mut sum = [0.; 2];
    p.int_state_increment(&mut sum, &[1., 2.], &[0.5, -0.25])
        .unwrap();
    let mut diff = [0.; 2];
    p.int_state_get_increment(&sum, &[1., 2.], &mut diff)
        .unwrap();
    assert_eq!((sum, diff), ([1.5, 1.75], [0.5, -0.25]));
}

#[derive(Debug, Clone)]
struct Refusing(f64);

impl OdeModel for Refusing {
    fn clone_model(&self) -> Box<dyn OdeModel> {
        Box::new(self.clone())
    }
    fn num_states(&self) -> usize {
        1
    }
    fn initial_conditions(&self, y0: &mut [f64]) {
        y0[0] = self.0;
    }
    // Refuses once the state exceeds 1.
    fn rhs(&mut self, _t: f64, y: &[f64], rhs: &mut [f64]) -> Option<()> {
        rhs[0] = 1.;
        (y[0] <= 1.).then_some(())
    }
}

#[derive(Debug, Clone)]
struct Sized(usize, usize, usize);

impl DaeModel for Sized {
    fn clone_model(&self) -> Box<dyn DaeModel> {
        Box::new(self.clone())
    }
    fn in_explicit_form(&self) -> bool {
        true
    }
    fn num_states(&self) -> usize {
        self.0
    }
    fn num_state_derivatives(&self) -> usize {
        self.1
    }
    fn num_constraints(&self) -> usize {
        self.2
    }
    fn initial_conditions(&self, _y0: &mut [f64], _yd0: &mut [f64]) {}
    fn force(&mut self, _t: f64, _y: &[f64], _yd: &[f64], _f: &mut [f64]) -> Option<()> {
        Some(())
    }
}

#[test]
fn rejections_leave_the_system_unchanged() {
    // Counts outside 1..=256 and more constraints than derivatives.
    assert!(ExternalDae::new(Box::new(Sized(256, 256, 256))).is_some());
    for bad in [
        Sized(0, 1, 0),
        Sized(257, 1, 0),
        Sized(1, 257, 0),
        Sized(2, 1, 2),
        Sized(1, 0, 0),
    ] {
        assert!(ExternalDae::new(Box::new(bad)).is_none());
    }
    let a = vec![0.; 256 * 256];
    let v = vec![0.; 256];
    assert!(LinearOde::new(&a, &v, &v, 1., &v, (false, false)).is_some());
    let (a, v) = (vec![0.; 257 * 257], vec![0.; 257]);
    assert!(LinearOde::new(&a, &v, &v, 1., &v, (false, false)).is_none());
    assert!(VanDerPolOde::new(f64::NAN, [0., 0.], [0., 0.], false, false).is_none());
    assert!(ExternalOde::new(Box::new(Refusing(f64::INFINITY))).is_none());
    // A pendulum in implicit form needs its mass matrix: Sized has none.
    #[derive(Debug, Clone)]
    struct NoMass;
    impl DaeModel for NoMass {
        fn clone_model(&self) -> Box<dyn DaeModel> {
            Box::new(NoMass)
        }
        fn num_states(&self) -> usize {
            1
        }
        fn initial_conditions(&self, _y0: &mut [f64], _yd0: &mut [f64]) {}
        fn force(&mut self, _t: f64, _y: &[f64], _yd: &[f64], _f: &mut [f64]) -> Option<()> {
            Some(())
        }
    }
    assert!(ExternalDae::new(Box::new(NoMass)).is_none());

    // At most 64 items.
    let mut world = System::new(Vec3::ZERO);
    for i in 0..64 {
        assert_eq!(
            world.add_external_ode(ExternalOde::new(Box::new(Refusing(0.))).unwrap()),
            Some(i)
        );
    }
    assert_eq!(
        world.add_external_ode(ExternalOde::new(Box::new(Refusing(0.))).unwrap()),
        None
    );
    assert_eq!(world.external_items().len(), 64);

    // A refused right side fails the step and keeps the bodies, the items and the clock.
    for stepper in [Type::EulerImplicitLinearized, Type::RungeKutta] {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_timestepper_type(stepper).unwrap();
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world
            .add_external_ode(ExternalOde::new(Box::new(Refusing(0.9))).unwrap())
            .unwrap();
        assert!(world.external_dae(0).is_none());
        world.step(0.05).unwrap();
        let y = world.external_ode(0).unwrap().states()[0];
        assert!((y - 0.95).abs() < 1e-15);
        let (body, time) = (world.bodies()[0].position, world.time());
        assert_eq!(world.step(0.1), Err(Error::InvalidExternal));
        assert_eq!(world.external_ode(0).unwrap().states()[0], y);
        assert_eq!((world.bodies()[0].position, world.time()), (body, time));
        world.step(0.04).unwrap();
        assert!((world.external_ode(0).unwrap().states()[0] - 0.99).abs() < 1e-15);
        assert_ne!(world.bodies()[0].position, body);
    }

    // Projected steps refuse DAE constraints; a penalty step refuses a DAE in implicit form.
    let mut world = System::new(Vec3::ZERO);
    world.add_external_dae(
        ExternalDae::new(Box::new(PendulumDae::standard(true, false, false, false))).unwrap(),
    );
    let stepper = chrono_rs::timestepper::ExplicitStepper::default();
    let before = world.external_dae(0).unwrap().states().to_vec();
    let projection = chrono_rs::timestepper::Projection::default();
    assert_eq!(
        world.step_projected(0.01, stepper, projection).err(),
        Some(Error::InvalidEnvironment)
    );
    assert_eq!(world.external_dae(0).unwrap().states(), before.as_slice());
    let mut penalty = stepper;
    penalty.set_constraints_as_penalty(Some((1e4, 0.))).unwrap();
    assert!(world.step_explicit(0.01, penalty).is_ok());
    let mut world = System::new(Vec3::ZERO);
    world.add_external_dae(
        ExternalDae::new(Box::new(PendulumDae::standard(false, false, false, false))).unwrap(),
    );
    assert_eq!(
        world.step_explicit(0.01, penalty).err(),
        Some(Error::InvalidEnvironment)
    );
    assert_eq!(world.time(), 0.);
}

// Forward differences with δ = 1e-8 (ChExternalDynamicsDAE::m_FD_delta) of terms of order one carry a rounding noise
// of ε/δ ≈ 2e-8, so a change of the states in the last bit, as SparseLU and dense elimination give, changes the
// finite-difference Jacobian and Ct of model 5 by that much. The native replay of model 5 with the implicit stepper
// (1.2e-8 from the C++) uses TOL_FD; ulp_spread measures the noise.
const TOL_FD: f64 = 1e-7;

// The largest relative difference of the replayed values of model `id` between two starts one ulp apart: the model
// as given and the model with the amplitude of its time function (forcing or rod length) moved by one ulp, which
// changes the time terms in their last bit as the sine of another libm does.
fn ulp_spread(id: usize, stepper: usize) -> f64 {
    let run = |nudge: bool| {
        let mut world = System::new(Vec3::ZERO);
        world.set_timestepper_type(TYPES[stepper]).unwrap();
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        if id == 1 {
            let mut m = vdp(6., true, false);
            if nudge {
                m.amplitude = m.amplitude.next_up();
            }
            world
                .add_external_ode(ExternalOde::new(Box::new(m)).unwrap())
                .unwrap();
        } else {
            let mut m = PendulumDae::standard(false, true, true, false);
            if nudge {
                m.amplitude = m.amplitude.next_up();
            }
            world
                .add_external_dae(ExternalDae::new(Box::new(m)).unwrap())
                .unwrap();
        }
        let mut values = Vec::new();
        for _ in 0..80 {
            world.step(0.0125).unwrap();
            values.extend(sample(&world));
        }
        values
    };
    let (a, b) = (run(false), run(true));
    a.iter()
        .zip(&b)
        .map(|(a, b)| (a - b).abs() / a.abs().max(1.))
        .fold(0., f64::max)
}

/// Bounds of the Wasm replay (external_dynamics.mjs) for the models with finite differences, where the sine of the
/// Wasm libm differs from the one of glibc in the last bit: model 1 (finite-difference Jacobian) with the implicit
/// stepper, model 5 (finite-difference Jacobian and Ct) with the implicit stepper and, where the acceleration bias
/// differences the finite-difference Ct again over dt/100, with the explicit steppers. Each bound is above the spread
/// that one ulp of the time function gives in the port alone.
const WASM_FD: [((usize, usize), f64); 7] = [
    ((1, 0), 3e-8),
    ((1, 2), TOL),
    ((5, 0), 3e-6),
    ((5, 1), 1e-4),
    ((5, 2), 1e-4),
    ((5, 3), 1e-4),
    ((5, 4), 1e-4),
];

#[test]
fn finite_difference_noise_bounds_models_1_and_5() {
    for ((id, stepper), bound) in WASM_FD {
        let spread = ulp_spread(id, stepper);
        eprintln!("one-ulp spread of model {id}, stepper {stepper}: {spread:e}");
        assert!(spread < bound / 5., "{id} {stepper}: {spread:e}");
    }
    // The noise is real: the spread of the finite-difference models exceeds the replay bound of the others.
    assert!(ulp_spread(5, 1) > 1e-6 && ulp_spread(1, 0) > 1e-10);
    // Model 5 matches the C++ to TOL_FD natively, inside its one-ulp spread with the implicit stepper.
    const { assert!(TOL_FD < 3e-6 / 5.) };
}

// OnUpdate runs before the force of every update: once at the start of a step and once per scatter.
#[derive(Debug, Clone)]
struct Counting(std::sync::Arc<std::sync::atomic::AtomicUsize>);

impl DaeModel for Counting {
    fn clone_model(&self) -> Box<dyn DaeModel> {
        Box::new(self.clone())
    }
    fn in_explicit_form(&self) -> bool {
        true
    }
    fn num_states(&self) -> usize {
        1
    }
    fn initial_conditions(&self, _y0: &mut [f64], yd0: &mut [f64]) {
        yd0[0] = 1.;
    }
    fn on_update(&mut self, _t: f64, _y: &[f64], _yd: &[f64]) {
        self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
    fn force(&mut self, _t: f64, _y: &[f64], _yd: &[f64], f: &mut [f64]) -> Option<()> {
        f[0] = -1.;
        Some(())
    }
}

#[test]
fn on_update_precedes_each_update() {
    use std::sync::atomic::Ordering;
    let calls = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
    for (stepper, per_step) in [
        (Type::EulerImplicitLinearized, 2),
        (Type::RungeKutta, 5),
        (Type::Heun, 3),
    ] {
        calls.store(0, Ordering::Relaxed);
        let mut world = System::new(Vec3::ZERO);
        world.set_timestepper_type(stepper).unwrap();
        world
            .add_external_dae(ExternalDae::new(Box::new(Counting(calls.clone()))).unwrap())
            .unwrap();
        world.step(0.5).unwrap();
        assert_eq!(calls.load(Ordering::Relaxed), per_step, "{stepper:?}");
        let d = world.external_dae(0).unwrap();
        // y' = 1 - t: one step of any of these methods.
        assert_eq!(d.force(), &[-1.]);
        assert!((d.state_derivatives()[0] - 0.5).abs() < 1e-15);
    }
}

#[test]
fn model_callbacks_match_closed_forms() {
    let mut p = PendulumDae::standard(false, true, true, true);
    let (y, yd, t) = ([0.7, -0.9], [0.4, -0.3], 0.2);
    let mut mv = [0.; 2];
    assert_eq!(p.mass_times_vector(&[3., -2.], &mut mv), Some(true));
    assert_eq!(mv, [2. * 3. + 0.3 * -2., 0.3 * 3. + 2. * -2.]);
    let mut j = [0.; 4];
    assert_eq!(
        p.force_jacobians(t, &y, &yd, &[0.; 2], 2., 3., &mut j),
        Some(true)
    );
    let expect = [
        2. * (-12. * 0.7 * 0.7) + 3. * (-0.3 - 0.1 * 0.4),
        0.,
        0.,
        3. * (-0.3 - 0.1 * 0.3),
    ];
    close("force_jacobians", &j, &expect, 1e-15);
    let (mut c, mut ct, mut jc) = ([0.], [0.], [0.; 2]);
    p.constraint_violation(t, &y, &mut c).unwrap();
    let l = 1.2 + 0.1 * (0.6f64).sin();
    close("constraint_violation", &c, &[0.49 + 0.81 - l * l], 1e-15);
    assert_eq!(p.constraint_derivative(t, &y, &c, &mut ct), Some(true));
    close(
        "constraint_derivative",
        &ct,
        &[-2. * l * 0.1 * 3. * (0.6f64).cos()],
        1e-15,
    );
    p.constraint_jacobian(t, &y, &c, &mut jc).unwrap();
    assert_eq!(jc, [1.4, -1.8]);
    // Without `analytic` the model defers to the finite differences and the stored mass.
    let mut plain = PendulumDae::standard(false, true, true, false);
    assert_eq!(plain.mass_times_vector(&[1., 1.], &mut mv), Some(false));
    assert_eq!(
        plain.force_jacobians(t, &y, &yd, &[0.; 2], 1., 1., &mut j),
        Some(false)
    );
    assert_eq!(plain.constraint_derivative(t, &y, &c, &mut ct), Some(false));
    // The rotor rotates its unit complex number and measures the angle back; the trait defaults refuse.
    let r = rotor();
    let mut next = [0.; 2];
    r.increment_state(&[1., 0.], &[0.5], &mut next).unwrap();
    close(
        "increment_state",
        &next,
        &[(0.5f64).cos(), (0.5f64).sin()],
        1e-15,
    );
    let mut back = [0.];
    r.state_increment(&[1., 0.], &next, &mut back).unwrap();
    close("state_increment", &back, &[0.5], 1e-15);
    let s = Sized(1, 1, 0);
    assert_eq!(s.increment_state(&[0.], &[0.], &mut [0.]), None);
    assert_eq!(s.state_increment(&[0.], &[0.], &mut [0.]), None);
    let mut s = Sized(1, 1, 1);
    assert_eq!(s.constraint_violation(0., &[0.], &mut [0.]), None);
    assert_eq!(s.constraint_jacobian(0., &[0.], &[0.], &mut [0.]), None);
    assert_eq!(s.mass_matrix(&mut [0.]), None);
    // A DAE with constraints but no constraint callbacks is refused at its first update, so its step fails.
    let mut world = System::new(Vec3::ZERO);
    world
        .add_external_dae(ExternalDae::new(Box::new(Sized(1, 1, 1))).unwrap())
        .unwrap();
    assert_eq!(world.step(0.01), Err(Error::InvalidExternal));
    assert_eq!(world.time(), 0.);
    // Unequal counts without a model Jacobian: the finite differences are refused (C++ throws).
    let mut odd = ExternalDae::new(Box::new(Sized(2, 1, 0))).unwrap();
    assert!(odd.compute_force_jacobian(1., 1.).is_none());
}

// IntLoadLumpedMass_Md of the DAE: c diag(M) in implicit form, c in explicit form.
#[test]
fn dae_lumped_mass_is_the_scaled_diagonal() {
    let implicit =
        ExternalDae::new(Box::new(PendulumDae::standard(false, false, false, false))).unwrap();
    let explicit =
        ExternalDae::new(Box::new(PendulumDae::standard(true, false, false, false))).unwrap();
    let mut md = [0.25, -1.];
    implicit.load_lumped_mass(&mut md, 0.5);
    assert_eq!(md, [0.25 + 0.5 * 2., -1. + 0.5 * 2.]);
    let mut md = [0.25, -1.];
    explicit.load_lumped_mass(&mut md, 0.5);
    assert_eq!(md, [0.75, -0.5]);
}

// Two constraints with the same Jacobian row and different violations have no solution: the block solve refuses the
// step with the system unchanged, in place of a solution that misses an equation.
#[derive(Debug, Clone)]
struct Contradicting;

impl DaeModel for Contradicting {
    fn clone_model(&self) -> Box<dyn DaeModel> {
        Box::new(self.clone())
    }
    fn in_explicit_form(&self) -> bool {
        true
    }
    fn num_states(&self) -> usize {
        2
    }
    fn num_constraints(&self) -> usize {
        2
    }
    fn initial_conditions(&self, _y0: &mut [f64], _yd0: &mut [f64]) {}
    fn force(&mut self, _t: f64, _y: &[f64], _yd: &[f64], f: &mut [f64]) -> Option<()> {
        f.fill(0.);
        Some(())
    }
    fn constraint_violation(&mut self, _t: f64, y: &[f64], c: &mut [f64]) -> Option<()> {
        c.copy_from_slice(&[y[0] - 1., y[0] - 2.]);
        Some(())
    }
    fn constraint_jacobian(
        &mut self,
        _t: f64,
        _y: &[f64],
        _c: &[f64],
        j: &mut [f64],
    ) -> Option<()> {
        j.copy_from_slice(&[1., 0., 1., 0.]);
        Some(())
    }
}

#[test]
fn contradicting_constraints_refuse_the_step() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world
        .add_external_dae(ExternalDae::new(Box::new(Contradicting)).unwrap())
        .unwrap();
    let before = world.external_dae(0).unwrap().states().to_vec();
    assert_eq!(world.step(0.01), Err(Error::InvalidExternal));
    assert_eq!(world.external_dae(0).unwrap().states(), before.as_slice());
    assert_eq!(world.time(), 0.);
}

// Two constrained items in one system take their own multiplier rows: each steps as it does alone.
#[test]
fn constrained_items_keep_their_own_rows() {
    let pendulum = |theta: f64| {
        let mut m = PendulumDae::standard(true, false, false, false);
        m.theta = theta;
        ExternalDae::new(Box::new(m)).unwrap()
    };
    let alone = |theta: f64| {
        let mut world = System::new(Vec3::ZERO);
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world.add_external_dae(pendulum(theta)).unwrap();
        for _ in 0..20 {
            world.step(0.01).unwrap();
        }
        let d = world.external_dae(0).unwrap();
        (d.states().to_vec(), d.multipliers().to_vec())
    };
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.add_external_dae(pendulum(0.3)).unwrap();
    world.add_external_dae(pendulum(-0.9)).unwrap();
    for _ in 0..20 {
        world.step(0.01).unwrap();
    }
    for (id, theta) in [(0, 0.3), (1, -0.9)] {
        let d = world.external_dae(id).unwrap();
        let (states, multipliers) = alone(theta);
        assert!(multipliers[0].abs() > 1e-3);
        assert_eq!(
            (d.states().to_vec(), d.multipliers().to_vec()),
            (states, multipliers)
        );
    }
}

// The items of one system hold at most MAX_EXTERNAL_TOTAL state derivatives: the item that reaches the bound is
// accepted, one state above it is refused.
#[test]
fn external_items_are_bounded_at_the_total_state_count() {
    use chrono_rs::physics::{MAX_EXTERNAL_STATES, MAX_EXTERNAL_TOTAL};
    let linear = |n: usize| {
        let a: Vec<f64> = (0..n * n)
            .map(|k| if k % (n + 1) == 0 { -1. } else { 0. })
            .collect();
        let v = vec![0.; n];
        ExternalOde::new(Box::new(
            LinearOde::new(&a, &v, &v, 1., &v, (false, false)).unwrap(),
        ))
        .unwrap()
    };
    let mut world = System::new(Vec3::ZERO);
    for _ in 0..MAX_EXTERNAL_TOTAL / MAX_EXTERNAL_STATES - 1 {
        world.add_external_ode(linear(MAX_EXTERNAL_STATES)).unwrap();
    }
    world
        .add_external_ode(linear(MAX_EXTERNAL_STATES - 1))
        .unwrap();
    assert!(world.add_external_ode(linear(2)).is_none());
    world.add_external_ode(linear(1)).unwrap();
    assert!(world.add_external_ode(linear(1)).is_none());
}

// The hydraulic steps advance the bodies and their circuits only: with an external item they would leave it behind
// while time moves on, so they refuse the system unchanged.
#[test]
fn hydraulic_steps_refuse_external_items() {
    use chrono_rs::hydraulic::{Actuator, State};
    let mut world = System::default();
    let mut support = Body::new(1., Vec3::ZERO).unwrap();
    support.fixed = true;
    world.add_body(support);
    let id = world.add_body(Body::new(500., Vec3::X).unwrap());
    let state = State {
        spool: 0.,
        pressure: [0.; 3],
    };
    world
        .add_hydraulic(0, id, Vec3::ZERO, Vec3::ZERO, Actuator::default(), state)
        .unwrap();
    let mut probe = world.clone();
    assert!(probe.step_implicit_hydraulics(1e-3, 50, 1e-8).is_ok());
    world
        .add_external_ode(ExternalOde::new(Box::new(vdp(1.5, false, false))).unwrap())
        .unwrap();
    let before = world.external_ode(0).unwrap().states().to_vec();
    assert_eq!(
        world.step_implicit_hydraulics(1e-3, 50, 1e-8),
        Err(Error::InvalidEnvironment)
    );
    assert_eq!(world.time(), 0.);
    assert_eq!(world.external_ode(0).unwrap().states(), before.as_slice());
}
