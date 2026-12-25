//! The load hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer, and the ChLoadable of
//! ChBody, as [LoadCustom], [LoadContainer], [BodyInertiaLoad] and [BodyLoadable]. Reference:
//! src/tests/rust/load-hooks.sh, which writes rust/tests/load-hooks.csv (rows: 0, load, hook, values).
use chrono_rs::{
    loads::{
        BodyInertiaLoad, BodyLoadable, CenterSpringLoad, LoadContainer, LoadCustom, LoadJacobians,
        LoadModel, PairSpringLoad, LOAD_FD_DELTA,
    },
    math::{Quat, Vec3},
};

const TABLE: &str = include_str!("load-hooks.csv");
/// Relative bound (to max(1, |value|)) of the analytic hooks.
const TOL: f64 = 1e-12;

fn row(load: usize, hook: usize) -> Vec<f64> {
    TABLE
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .find(|r| r[1] == load as f64 && r[2] == hook as f64)
        .unwrap()[3..]
        .to_vec()
}

fn close(actual: &[f64], expected: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (a, e) in actual.iter().zip(expected) {
        let error = (a - e).abs() / e.abs().max(1.);
        assert!(error <= tol, "{what}: {a} against {e}");
        worst = worst.max(error);
    }
    worst
}

/// The bodies of the generator: body i with the state of its load rows and the accelerations it sets.
fn body(i: usize) -> BodyLoadable {
    let load = [0, 2, 1][i];
    let x: [f64; 7] = row(load, 11)[..7].try_into().unwrap();
    let w: [f64; 6] = row(load, 12)[..6].try_into().unwrap();
    let k = i as f64;
    let acc = [0.3, 0.1, -0.4].map(|v| v * (1. + k));
    let ang = [0.2, -0.5, 0.9].map(|v| v * (1. - 0.5 * k));
    let info = row(10 + i, 0);
    BodyLoadable::new(x, w, acc, ang, info[4] as usize, info[6] == 1.).unwrap()
}

/// The load of the table, with the body-axes force rows of the compiled class.
fn inertia() -> BodyInertiaLoad {
    let mut load = BodyInertiaLoad::new(
        Vec3::new(0.05, -0.1, 0.2),
        0.7,
        Vec3::new(0.02, 0.03, 0.04),
        Vec3::new(0.002, -0.001, 0.003),
    )
    .unwrap();
    load.compiled_quirks = true;
    load
}

fn spring() -> CenterSpringLoad {
    CenterSpringLoad {
        rest: Vec3::new(0.3, -0.1, 0.05),
        stiffness: 40.,
        cubic: 900.,
        damping: 3.,
        rotational_stiffness: 5.,
        rotational_damping: 0.2,
    }
}

fn pair() -> PairSpringLoad {
    PairSpringLoad {
        rest: Vec3::new(0.2, 0., 0.),
        stiffness: 25.,
        damping: 1.5,
    }
}

fn loads() -> Vec<LoadCustom> {
    vec![
        LoadCustom::new(vec![body(0)], Box::new(inertia())).unwrap(),
        LoadCustom::new(vec![body(2)], Box::new(inertia())).unwrap(),
        LoadCustom::new(vec![body(1)], Box::new(spring())).unwrap(),
        LoadCustom::new(vec![body(0), body(1)], Box::new(pair())).unwrap(),
    ]
}

fn w12() -> Vec<f64> {
    (0..12).map(|i| 0.1 * i as f64 - 0.4).collect()
}

/// Every hook of one load, with `fd` the bound of the finite-difference Jacobians.
fn hooks(id: usize, load: &mut LoadCustom, fd: f64) -> f64 {
    let mut worst = 0f64;
    let counts = [
        load.num_coords_pos_level(),
        load.num_coords_vel_level(),
        load.num_field_coords(),
    ]
    .map(|n| n as f64);
    assert_eq!(
        [
            counts[0],
            counts[1],
            counts[2],
            f64::from(u8::from(load.is_stiff()))
        ],
        row(id, 0)[..],
        "load {id} counts"
    );
    let (x, w) = (load.state_block_x(), load.state_block_w());
    worst = worst.max(close(&x, &row(id, 11), 0., "x"));
    worst = worst.max(close(&w, &row(id, 12), 0., "w"));
    load.create_jacobian_matrices();
    load.compute_jacobian(&x, &w).unwrap();
    let j = load.jacobians().unwrap().clone();
    worst = worst.max(close(&j.k, &row(id, 2), fd, &format!("load {id} K")));
    worst = worst.max(close(&j.r, &row(id, 3), fd, &format!("load {id} R")));
    worst = worst.max(close(&j.m, &row(id, 4), TOL, &format!("load {id} M")));
    // Q is restored after the Jacobian; the C++ keeps its last perturbed value (hook 10).
    worst = worst.max(close(
        load.q(),
        &row(id, 1),
        TOL,
        &format!("load {id} Q after the Jacobian"),
    ));
    load.compute_q(&x, &w).unwrap();
    worst = worst.max(close(load.q(), &row(id, 1), TOL, &format!("load {id} Q")));
    let mut r = vec![0.; 12];
    load.load_residual_f(&mut r, 0.7).unwrap();
    worst = worst.max(close(&r, &row(id, 5), TOL, &format!("load {id} F")));
    let mut mv = vec![0.; 12];
    load.load_residual_mv(&mut mv, &w12(), 0.3).unwrap();
    worst = worst.max(close(&mv, &row(id, 6), TOL, &format!("load {id} Mv")));
    let mut md = vec![0.; 12];
    let err = load.load_lumped_mass(&mut md, 0.5).unwrap();
    md.push(err);
    worst = worst.max(close(&md, &row(id, 7), TOL, &format!("load {id} Md")));
    let krm = load.load_krm(0.9, -0.4, 1.3).unwrap();
    worst = worst.max(close(&krm, &row(id, 8), fd, &format!("load {id} KRM")));
    let dw: Vec<f64> = (0..w.len())
        .map(|i| 0.01 * (i + 1) as f64 * if i % 2 == 1 { -1. } else { 1. })
        .collect();
    let moved = load.state_increment(&x, &dw).unwrap();
    worst = worst.max(close(
        &moved,
        &row(id, 9),
        TOL,
        &format!("load {id} increment"),
    ));
    worst
}

#[test]
fn load_hooks_match_the_compiled_loads() {
    let mut all = loads();
    // The finite-difference Jacobians of loads 2 and 3 take the steps and the order of ChLoadCustom::ComputeJacobian
    // and match it bit for bit natively.
    let bounds = [TOL; 4];
    let worst: Vec<f64> = all
        .iter_mut()
        .enumerate()
        .map(|(id, l)| hooks(id, l, bounds[id]))
        .collect();
    println!("largest relative deviation per load: {worst:?}");
}

#[test]
fn loadable_of_a_body_matches_chbody() {
    for i in 0..3 {
        let b = body(i);
        let actual = [
            b.loadable_num_coords_pos_level(),
            b.loadable_num_coords_vel_level(),
            b.num_field_coords(),
            b.num_sub_blocks(),
            b.sub_block_offset(0),
            b.sub_block_size(0),
        ]
        .map(|n| n as f64);
        let expected = row(10 + i, 0);
        assert_eq!(actual[..], expected[..6]);
        assert_eq!(f64::from(u8::from(b.is_sub_block_active(0))), expected[6]);
        assert_eq!(b.density(), expected[7]);
        assert_eq!(b.loadable_state_block_x()[..], row([0, 2, 1][i], 11)[..]);
        assert_eq!(b.loadable_state_block_w()[..], row([0, 2, 1][i], 12)[..]);
        let moved = b.loadable_state_increment(
            &b.loadable_state_block_x(),
            &[0.01, -0.02, 0.03, -0.04, 0.05, -0.06],
        );
        if i != 1 {
            close(&moved, &row([0, 2, 1][i], 9)[..7], TOL, "increment");
        }
    }
}

#[test]
fn load_container_sums_its_loads() {
    let mut container = LoadContainer::default();
    for mut l in loads() {
        let (x, w) = (l.state_block_x(), l.state_block_w());
        l.compute_jacobian(&x, &w).unwrap();
        container.add(l).unwrap();
    }
    assert_eq!(container.num_loads() as f64, row(9, 0)[0]);
    assert_eq!(container.loads().len(), 4);
    let mut r = vec![0.; 12];
    container.load_residual_f(&mut r, 0.7).unwrap();
    close(&r, &row(9, 5), 1e-12, "container F");
    let mut mv = vec![0.; 12];
    container.load_residual_mv(&mut mv, &w12(), 0.3).unwrap();
    close(&mv, &row(9, 6), TOL, "container Mv");
    let mut md = vec![0.; 12];
    let err = container.load_lumped_mass(&mut md, 0.5).unwrap();
    close(&md, &row(9, 7)[..12], TOL, "container Md");
    // The C++ container reports the error of its last load (0); the sum of the errors of its loads is reported here.
    let sum: f64 = (0..4).map(|id| row(id, 7)[12]).sum();
    assert!((err - sum).abs() < 1e-15 && row(9, 7)[12] == 0. && sum > 0.);
    // An update recomputes Q and the Jacobians of the stiff loads; Q stays Q(x, w), where the C++ keeps Q(x, w + δ e_n).
    container.update().unwrap();
    let spring = &container.loads()[2];
    close(spring.q(), &row(2, 1), TOL, "updated Q");
    let stale = row(2, 10);
    assert!((stale[5] - spring.q()[5] - (-0.2 * LOAD_FD_DELTA)).abs() < 1e-15);
    assert!(container.load_mut(2).is_some() && container.load_mut(4).is_none());
}

#[test]
fn load_hooks_refuse_bad_inputs_without_change() {
    let nan = f64::NAN;
    assert!(BodyLoadable::new(
        [0., 0., 0., 0., 0., 0., 0.],
        [0.; 6],
        [0.; 3],
        [0.; 3],
        0,
        true
    )
    .is_none());
    assert!(BodyLoadable::new(
        [nan, 0., 0., 1., 0., 0., 0.],
        [0.; 6],
        [0.; 3],
        [0.; 3],
        0,
        true
    )
    .is_none());
    assert!(LoadCustom::new(vec![], Box::new(spring())).is_none());
    assert!(LoadCustom::new(vec![body(0); 17], Box::new(spring())).is_none());
    assert!(BodyInertiaLoad::new(Vec3::new(nan, 0., 0.), 1., Vec3::ZERO, Vec3::ZERO).is_none());
    let mut load = LoadCustom::new(vec![body(1)], Box::new(spring())).unwrap();
    let (x, w) = (load.state_block_x(), load.state_block_w());
    load.compute_q(&x, &w).unwrap();
    let before = format!("{load:?}");
    assert!(load.compute_q(&x[..6], &w).is_none());
    assert!(load.compute_q(&x, &[nan; 6]).is_none());
    assert!(load.compute_jacobian(&x, &w[..5]).is_none());
    assert!(load.state_increment(&x, &w[..5]).is_none());
    assert!(load.load_residual_f(&mut [0.; 8], 1.).is_none());
    assert!(load.load_lumped_mass(&mut [0.; 8], 1.).is_none());
    assert!(load.set_loadables(vec![body(0), body(1)]).is_none());
    assert_eq!(before, format!("{load:?}"));
    assert!(load.load_krm(1., 1., 1.).is_none());
    // Without Jacobians, Mv and Md load nothing.
    let mut r = vec![0.; 12];
    load.load_residual_mv(&mut r, &w12(), 1.).unwrap();
    assert_eq!(load.load_lumped_mass(&mut r, 1.), Some(0.));
    assert!(r.iter().all(|&v| v == 0.));
    let mut container = LoadContainer::default();
    container.add(load.clone()).unwrap();
    assert!(container.load_residual_f(&mut [0.; 8], 1.).is_none());
    // The inertia setters and getters, and the switches of the C++ static flags.
    let mut i = inertia();
    assert_eq!(
        (i.inertia_xx(), i.inertia_xy()),
        (Vec3::new(0.02, 0.03, 0.04), Vec3::new(0.002, -0.001, 0.003))
    );
    assert!(
        i.set_inertia([[nan; 3]; 3]).is_none()
            && i.set_inertia_xx(Vec3::new(nan, 0., 0.)).is_none()
    );
    assert!(i.set_inertia_xy(Vec3::new(0., nan, 0.)).is_none());
    i.set_inertia_xy(Vec3::new(0.1, 0.2, 0.3)).unwrap();
    assert_eq!(i.inertia_xy(), Vec3::new(0.1, 0.2, 0.3));
    i.set_inertia([[1., 0.1, 0.2], [0.1, 2., 0.3], [0.2, 0.3, 3.]])
        .unwrap();
    assert_eq!(i.inertia()[1][2], 0.3);
    i.gyroscopic_torque = false;
    i.damping_matrix = false;
    i.stiffness_matrix = false;
    let mut l = LoadCustom::new(vec![body(0)], Box::new(i)).unwrap();
    let (x, w) = (l.state_block_x(), l.state_block_w());
    l.compute_jacobian(&x, &w).unwrap();
    let j: &LoadJacobians = l.jacobians().unwrap();
    assert!(j.k.iter().chain(&j.r).all(|&v| v == 0.));
    assert!(l.q()[3..].iter().all(|&v| v == 0.));
    assert!(l.model().is_stiff() && l.loadables().len() == 1);
    let model: Box<dyn LoadModel> = Box::new(pair());
    assert!(model.clone().is_stiff());
}

// The Jacobians of a container hold at most LoadContainer::MAX_JACOBIAN_ENTRIES entries per matrix (the sum of the
// squared velocity sizes of its loads), so one container stays below 3 × 8 × 2²⁰ bytes = 24 MiB of Jacobians.
#[test]
fn load_container_bounds_its_jacobian_entries() {
    let wide = || LoadCustom::new(vec![body(1); 16], Box::new(spring())).unwrap();
    let n = wide().num_coords_vel_level();
    assert_eq!(n, 96);
    let fit = LoadContainer::MAX_JACOBIAN_ENTRIES / (n * n);
    let mut container = LoadContainer::default();
    for i in 0..fit {
        assert_eq!(container.add(wide()), Some(i));
    }
    let before = format!("{container:?}");
    assert!(container.add(wide()).is_none());
    assert_eq!(before, format!("{container:?}"));
    assert_eq!(container.num_loads(), fit);
    // Small loads still fill the container up to MAX_LOADS.
    let mut small = LoadContainer::default();
    for _ in 0..LoadContainer::MAX_LOADS {
        small.add(loads().remove(2)).unwrap();
    }
    assert!(small.add(loads().remove(2)).is_none());
}

// C++ defect, ChLoad.cpp:238-277: ChLoadCustom::ComputeJacobian leaves load_Q at the last perturbed state. The
// default keeps Q(x, w); compiled_quirks keeps the compiled value, hook 10 of the table.
#[test]
fn compiled_quirks_keep_the_perturbed_q_of_the_finite_differences() {
    for quirks in [false, true] {
        let mut load = loads().remove(2);
        load.set_compiled_quirks(quirks);
        assert_eq!(load.compiled_quirks(), quirks);
        let (x, w) = (load.state_block_x(), load.state_block_w());
        load.compute_jacobian(&x, &w).unwrap();
        let want = row(2, if quirks { 10 } else { 1 });
        close(load.q(), &want, TOL, "Q after the Jacobian");
        // Analytically: only the last component moves, by the damping slope times δ.
        let fresh = row(2, 1);
        let shift = if quirks { -0.2 * LOAD_FD_DELTA } else { 0. };
        assert!((load.q()[5] - fresh[5] - shift).abs() < 1e-15);
    }
}

// C++ defect, ChLoad.cpp:338: ChLoadCustom::LoadIntLoadLumpedMass_Md assigns err, so ChLoadContainer reports the error
// of its last load with Jacobians. The default sums the errors; compiled_quirks gives the compiled value.
#[test]
fn compiled_quirks_report_the_lumping_error_of_the_last_load() {
    let mut container = LoadContainer::default();
    for mut l in loads().into_iter().rev() {
        let (x, w) = (l.state_block_x(), l.state_block_w());
        l.compute_jacobian(&x, &w).unwrap();
        container.add(l).unwrap();
    }
    let errors: Vec<f64> = (0..4).map(|id| row(id, 7)[12]).collect();
    let mut md = vec![0.; 12];
    let sum = container.load_lumped_mass(&mut md, 0.5).unwrap();
    assert!((sum - errors.iter().sum::<f64>()).abs() < 1e-15);
    container.set_compiled_quirks(true);
    assert!(container.compiled_quirks());
    let last = container.load_lumped_mass(&mut md, 0.5).unwrap();
    // The last load added is load 0, the inertia load with off-diagonal mass terms.
    assert!(errors[0] != 0. && (last - errors[0]).abs() < 1e-15);
}

/// The inertial force of an offset mass on a turned body, `f = m (a + A (α × c + ω × (ω × c)))` in world axes and
/// `t = m c × Aᵀ a + I α + ω × I ω` in body axes, for the state `x`, `w` and the accelerations `a` (world, then body).
fn inertial(load: &BodyInertiaLoad, x: &[f64], w: &[f64], a: &[f64]) -> [f64; 6] {
    let v = |d: &[f64]| Vec3::new(d[0], d[1], d[2]);
    let turn = Quat::new(x[3], x[4], x[5], x[6]);
    let tensor = |u: Vec3| {
        let row = |i: usize| v(&load.inertia[i]).dot(u);
        Vec3::new(row(0), row(1), row(2))
    };
    let (c, om, acc, al) = (load.offset, v(&w[3..]), v(a), v(&a[3..]));
    let f = (acc + turn.rotate(al.cross(c) + om.cross(om.cross(c)))) * load.mass;
    let t = c.cross(turn.conjugate().rotate(acc)) * load.mass + tensor(al) + om.cross(tensor(om));
    [f.x, f.y, f.z, t.x, t.y, t.z]
}

/// By default the inertia load is the inertial force of the offset mass: `Q` is its part without accelerations, `M`,
/// `R` and `K` its derivatives and `load_residual_mv` its product with `M`. The compiled class agrees with it only on a
/// body without a rotation (ChLoadsBody.cpp:221-227, :257-259, :265, :274-276).
#[test]
fn the_inertia_load_is_the_inertial_force_of_the_offset_mass() {
    let mut model = inertia();
    model.compiled_quirks = false;
    let b = body(0);
    let (acc, ang) = ([0.3, 0.1, -0.4], [0.2, -0.5, 0.9]);
    let a = [acc, ang].concat();
    let mut load = LoadCustom::new(vec![b], Box::new(model)).unwrap();
    let (x, w) = (load.state_block_x(), load.state_block_w());
    load.compute_jacobian(&x, &w).unwrap();
    let rest = inertial(&model, &x, &w, &[0.; 6]).map(|v| -v);
    close(load.q(), &rest, 1e-15, "Q");
    let j = load.jacobians().unwrap();
    // Central differences of a quadratic (w), linear (a) and trigonometric (x) law.
    let h = 1e-5;
    let step =
        |k: usize, s: f64| -> [f64; 6] { std::array::from_fn(|i| if i == k { s } else { 0. }) };
    let add =
        |u: &[f64], d: [f64; 6]| -> Vec<f64> { u.iter().zip(d).map(|(u, d)| u + d).collect() };
    for k in 0..6 {
        let column = |side: &dyn Fn(f64) -> [f64; 6], scale: f64| -> [f64; 6] {
            let (p, m) = (side(scale), side(-scale));
            std::array::from_fn(|i| (p[i] - m[i]) / (2. * scale))
        };
        let of = |m: &[f64]| -> [f64; 6] { std::array::from_fn(|i| m[6 * i + k]) };
        let m = column(&|s| inertial(&model, &x, &w, &add(&a, step(k, s))), 1.);
        close(&of(&j.m), &m, 1e-14, &format!("M column {k}"));
        let r = column(&|s| inertial(&model, &x, &add(&w, step(k, s)), &a), 1.);
        close(&of(&j.r), &r, 1e-14, &format!("R column {k}"));
        let moved = |s| b.loadable_state_increment(&b.loadable_state_block_x(), &step(k, s));
        let stiff = column(&|s| inertial(&model, &moved(s), &w, &a), h);
        close(&of(&j.k), &stiff, 1e-9, &format!("K column {k}"));
    }
    let u = w12();
    let mut mv = vec![0.; 12];
    load.load_residual_mv(&mut mv, &u, 1.).unwrap();
    let product: Vec<f64> = (0..6)
        .map(|i| (0..6).map(|k| j.m[6 * i + k] * u[k]).sum())
        .collect();
    close(&mv[..6], &product, 1e-15, "Mv");
}
