//! Replays sph-run.csv: steps of the explicit SPH solver of Chrono::FSI composed of the REAL
//! kernels on the host (src/tests/rust/sph-run.sh, 64-bit Real), against `sph::run::System`.
//! Cases 0 to 2 are the sphere of data/yaml/fsi/sphere_drop (radius 0.12 m, the fluid and
//! solver settings of its sph_model.yaml and sph_solver.yaml: Tait, cubic spline, h = d0, four
//! layers, delta-SPH 0.1, artificial viscosity 0.03, XSPH 0.5, RK2, dt 1e-4 s), held at
//! z = 0.25 m in a 0.4 x 0.4 x 0.5 m tank at d0 = 0.04, 0.02 and 0.01 m. Cases 3 and 4 are a
//! granular block (mu(I) with RK2, Cam-Clay with Euler); case 5 rolls and slides a wheel (a
//! cylinder, its axis along Y) through the block with prescribed accelerations, so the body
//! marker kinematics (UpdateBodyMarkerState_D, CalcRigidBceAcceleration_D) enter the comparison.
//! Case 6 builds the block as the moving patch of CRMTerrain with Cam-Clay, the wheel as its
//! sentinel: the real Synchronize moves the patch before the first two steps (as compiled, the
//! rear index advances by the shift only, so the second slab overlaps the particles of the first
//! move: `CrmTerrain::set_compiled_quirks`), through `CrmTerrain::synchronize_system`.
//! Case 12 rolls the wheel of case 5 with a proximity search at every fifth step only
//! (num_proximity_search_steps): the stale lists move the loads by 4e-6 relative from case 5. Cases 9 to 11 take the implicit step (IMPLICIT_SPH) on that
//! tank. Cases 7 and 8 take the SYMPLECTIC scheme (the RK2 half step, then MidpointStep_D with the rates
//! of the half step): a smaller tank (0.24 x 0.24 x 0.3 m, sphere of radius 0.08 m at z = 0.15 m)
//! and the mu(I) block of case 3. Case 13 takes the implicit step with the moving and rotating
//! wheel in the fluid, so the body motion of BCE_Vel_Acc is not zero. Case 14 is a fluid block
//! without walls in a domain periodic along x, y and z (SYMPLECTIC; its lowest layer crosses the
//! lower z side and, as compiled, stays outside after the midpoint stage) that re-initializes
//! the density after 5 force evaluations (a no-op as compiled); case 15 a tank with a floor only,
//! periodic along x and y, that re-initializes the density at the first evaluation; case 16 that
//! tank with the lateral flow (12, -11, 0) m/s, whose outer particles leave through the maximum x
//! and the minimum y side and re-enter at the opposite one (ApplyPeriodicBoundaryX_D and Y_D,
//! with the limits cMin and cMax of SetComputationalDomain). Case 17 holds a sphere of 0.06 m,
//! turned by 0.6 rad about (1, 2, 2), in the tank of case 1 with the active box of
//! SetActiveDomain(0.2, 0.2, 0.2) and a free-flow duration of 2e-4 s: from the third step the
//! particles outside the box sleep and those outside the extended box take no part in the step.
//! Case 18 is a tank read from the fluid files of sphere_drop with use_variable_time_step: each
//! step takes the size that computeTimeStep gives after the step before. Case 19 is that tank with
//! the implicit step, use_density_based_projection and shifting_beta_implicit 0.5. Cases 20 to 23
//! take the Holmes boundary: a held sphere and a moving wheel in the fluid, a granular block and a
//! moving wheel in it.
//!
//! Tolerance, declared before the comparison: |value - reference| at most 1e-11 max(1,
//! |reference|) for every state, rate and load. The driver evaluates the same kernels in the same
//! order over the same sorted neighbor lists, so a step agrees to rounding: the still granular
//! block and the wheel agree bit for bit natively and the held sphere to 8.7e-18; the libm
//! functions of Wasm leave up to 7e-13 in the other cases, and case 16 reaches 7.3e-13 natively too.
//! Counts are exact. Every row is checked: the case rows, the body shapes and the prescribed
//! wheel motion (rows 1, 16, 15) against the settings and closed forms of sph-run.sh.
use chrono_rs::{
    geometry::Aabb,
    math::{Quat, Vec3},
    sph::{
        boundary::{Method as Boundary, Problem as Physics},
        crm::{Rheology, Viscosity},
        dynamics,
        problem::{box_side, BcType, Grid, ParticleProperties, Problem, Shape, ALL_SIDES},
        run::{BodyState, Config, Error, Granular, Implicit, Integrator, ProblemBody, System},
        shifting::Method,
        Eos, Kernel,
    },
    terrain::crm::CrmTerrain,
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-11;

thread_local! {
    // One comparison per test: the tests run on their own threads, so each test reports the
    // largest error of its own case.
    static REPLAY: Replay = const { Replay::new(TOLERANCE) };
}

fn close(a: f64, e: f64, what: &str) {
    REPLAY.with(|r| r.close(a, e, what));
}

fn close3(a: Vec3, e: &[f64], what: &str) {
    close(a.x, e[0], what);
    close(a.y, e[1], what);
    close(a.z, e[2], what);
}

fn largest() -> f64 {
    REPLAY.with(Replay::largest)
}

/// The prescribed motion of the wheel of sph-run.sh at step `step` (rows 15): constant linear
/// and angular accelerations from the initial position `p0` (m), the orientation
/// `QuatFromAngleX(-pi/2) * QuatFromAngleZ(w0.z t + alpha.z t^2 / 2)`.
fn wheel_motion(p0: Vec3, step: f64, dt: f64) -> [f64; 19] {
    let t = step * dt;
    let (v0, a) = (Vec3::new(0.3, 0., -0.05), Vec3::new(2., 0.5, -1.));
    let (w0, alpha) = (Vec3::new(0.5, -0.2, 5.), Vec3::new(1., 2., 30.));
    let p = p0 + v0 * t + a * (0.5 * t * t);
    let v = v0 + a * t;
    let w = w0 + alpha * t;
    let q = Quat::from_axis_angle(Vec3::new(1., 0., 0.), -std::f64::consts::FRAC_PI_2)
        * Quat::from_axis_angle(Vec3::new(0., 0., 1.), w0.z * t + 0.5 * alpha.z * t * t);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z, w.x, w.y, w.z, alpha.x,
        alpha.y, alpha.z,
    ]
}

fn rows() -> Vec<Vec<f64>> {
    replay::rows(include_str!("sph-run.csv"))
}

/// The settings of sph-run.sh for case row `r` (tag 1).
fn config(r: &[f64]) -> Config {
    let crm = r[2] == 1.;
    let granular = Granular {
        rheology: if r[3] == 1. {
            Rheology::Mcc
        } else {
            Rheology::MuOfI
        },
        young_modulus: 1e6,
        poisson_ratio: 0.3,
        mu_fric_s: 0.7,
        mu_fric_2: 0.7,
        mu_i0: 0.03,
        average_diameter: 0.005,
        cohesion: 0.,
        mcc_m: 1.,
        mcc_kappa: 0.01,
        mcc_lambda: 0.05,
        mcc_v_lambda: 1.8,
    };
    Config {
        problem: if crm { Physics::Crm } else { Physics::Cfd },
        kernel: Kernel::CubicSpline,
        d0: r[5],
        h: r[6],
        rho0: r[16],
        mu0: r[17],
        sound_speed: r[15],
        eos: Eos::Tait,
        base_pressure: 0.,
        viscosity: if crm {
            Viscosity::ArtificialBilateral
        } else {
            Viscosity::ArtificialUnilateral
        },
        artificial_viscosity: if crm { 0.5 } else { 0.03 },
        use_delta_sph: !crm,
        density_delta: 0.1,
        eps_min_dis: 0.01,
        gravity: Vec3::new(0., 0., if crm { -9.81 } else { -9.8 }),
        body_force: Vec3::ZERO,
        free_surface_threshold: 2.4,
        shifting: (!crm).then_some((Method::Xsph, [0.5, 3., 1., 1., 3., 2.])),
        granular,
        // The implicit cases of sph-run.sh: case 10 stops the pressure iteration at 1e-5 Pa s,
        // case 11 after 2 iterations, case 19 projects on the density with half the shifting; the
        // others keep the defaults of ChFsiFluidSystemSPH.
        integrator: if r[4] == 3. {
            Integrator::Implicit(Implicit {
                abs_tol: if r[1] == 10. { 1e-5 } else { 0. },
                max_iter: if r[1] == 11. { 2 } else { 1000 },
                density_projection: r[1] == 19.,
                shifting_beta: if r[1] == 19. { 0.5 } else { 1. },
                ..Implicit::default()
            })
        } else if r[4] == 2. {
            Integrator::Symplectic
        } else if r[4] == 1. {
            Integrator::Rk2
        } else {
            Integrator::Euler
        },
        domain_min: Vec3::ZERO,
        domain_max: Vec3::ZERO,
        periodic: [false; 3],
        // Case 14 re-initializes the density after 5 force evaluations, cases 15 and 16 at once.
        density_reinit_steps: match r[1] as u32 {
            14 => 5,
            15 | 16 => 0,
            _ => i32::MAX as u32,
        },
        // Case 12 searches at every fifth step.
        proximity_search_steps: if r[1] == 12. { 5 } else { 1 },
        // Cases 0, 3 and 4 record the variable time step after each step; case 18 takes it.
        variable_time_step: [0., 3., 4., 18.].contains(&r[1]),
        // Cases 20 to 23 take the Holmes boundary.
        boundary_method: if r[1] >= 20. {
            Boundary::Holmes
        } else {
            Boundary::Adami
        },
    }
}

/// The body state of row 15 (after the leading fields).
fn body_state(b: &[f64]) -> BodyState {
    BodyState {
        position: vec3(&b[0..3]),
        orientation: Quat::new(b[3], b[4], b[5], b[6]),
        velocity: vec3(&b[7..10]),
        acceleration: vec3(&b[10..13]),
        angular_velocity: vec3(&b[13..16]),
        angular_acceleration: vec3(&b[16..19]),
    }
}

/// The system of case row `r` (tag 1) with the body shape of row 16 and the first body state of
/// rows 15 (a held body at the position of row 1 without them).
/// The moving patch of case 6: `ConstructMovingPatch` with a buffer of 0.07 m and a shift of
/// 0.02 m, with the index update of the compiled class.
fn patch(r: &[f64], c: &Config) -> CrmTerrain {
    let props = chrono_rs::sph::relocator::DefaultProperties {
        rho0: c.rho0,
        mu0: c.mu0,
    };
    let mut t =
        CrmTerrain::moving_patch(r[5], r[7] as usize, props, vec3(&r[19..22]), 0.07, 0.02).unwrap();
    t.set_compiled_quirks(true);
    t
}

/// The tank of case 18 read from the fluid files of sphere_drop, with the spacing and size of the
/// case row and `use_variable_time_step: true`.
fn yaml_tank(r: &[f64]) -> System {
    use chrono_rs::mbs_yaml::sph::SphDescription;
    let swap = |text: &str, from: &str, to: &str| {
        assert_eq!(text.matches(from).count(), 1, "{from}");
        text.replace(from, to)
    };
    let solver = include_str!("../../data/yaml/fsi/sphere_drop/sph_solver.yaml");
    let solver = swap(
        solver,
        "initial_spacing: 0.025",
        &format!("initial_spacing: {}", r[5]),
    );
    let solver = swap(
        &solver,
        "use_variable_time_step: false",
        "use_variable_time_step: true",
    );
    let model = include_str!("../../data/yaml/fsi/sphere_drop/sph_model.yaml");
    let size = format!("\n    dimensions: [{}, {}, {}]", r[19], r[20], r[21]);
    let model = swap(model, "\n    dimensions: [0.8, 0.8, 1.2]", &size);
    let model = swap(
        &model,
        "zero_height: 1.2",
        &format!("zero_height: {}", r[18]),
    );
    let read = |name: &str| match name {
        "sph_model.yaml" => Some(model.clone()),
        "sph_solver.yaml" => Some(solver.clone()),
        _ => None,
    };
    let file = include_str!("../../data/yaml/fsi/sphere_drop/sph.yaml");
    let d = SphDescription::load("sph.yaml", file, &read, Default::default()).unwrap();
    assert_eq!(d.time_step, r[9]);
    let (mut p, props) = Problem::from_description(&d).unwrap();
    let c = Config::from_description(&d, &props).unwrap();
    System::from_problem(&mut p, c, &props, &[]).unwrap().0
}

fn build(
    r: &[f64],
    shape: Option<&Vec<f64>>,
    first: Option<&Vec<f64>>,
    terrain: Option<&CrmTerrain>,
) -> (System, usize) {
    if r[1] == 18. {
        return (yaml_tank(r), r[10] as usize);
    }
    build_with(r, shape, first, terrain, config(r))
}

fn build_with(
    r: &[f64],
    shape: Option<&Vec<f64>>,
    first: Option<&Vec<f64>>,
    terrain: Option<&CrmTerrain>,
    c: Config,
) -> (System, usize) {
    let (d0, layers) = (r[5], r[7] as usize);
    let mut p = Problem::new(Grid::Cartesian, d0, layers).unwrap();
    // Case 14 is a block without walls, cases 15 and 16 a tank with a floor only; they take the
    // domain of the case row with periodic axes (x, y, z for case 14, x and y for 15 and 16).
    let sides = match r[1] as u32 {
        14 => 0,
        15 | 16 => box_side::Z_NEG,
        _ => ALL_SIDES & !box_side::Z_POS,
    };
    p.construct_box(vec3(&r[19..22]), Vec3::ZERO, sides)
        .unwrap();
    if (14. ..=16.).contains(&r[1]) {
        let periodic = |on: bool| if on { BcType::Periodic } else { BcType::None };
        let domain = Aabb {
            min: vec3(&r[26..29]),
            max: vec3(&r[29..32]),
        };
        assert!(p.set_computational_domain(
            domain,
            [periodic(true), periodic(true), periodic(r[1] == 14.)]
        ));
    }
    let props = ParticleProperties {
        density: c.rho0,
        viscosity: c.mu0,
        sound_speed: c.sound_speed,
        gravity: c.gravity,
        zero_height: Some(r[18]),
        // Case 16 starts with a lateral flow across the periodic x and y sides.
        velocity: (r[1] == 16.).then_some(Vec3::new(12., -11., 0.)),
        mcc_spacing: (c.problem == Physics::Crm && c.granular.rheology == Rheology::Mcc)
            .then_some(d0),
        base_pressure: c.base_pressure,
    };
    let bodies: Vec<ProblemBody> = match shape {
        Some(s) => {
            let center = vec3(&s[3..6]);
            vec![ProblemBody {
                shapes: vec![if s[2] == 1. {
                    Shape::Cylinder {
                        center,
                        rot: Quat::IDENTITY,
                        radius: s[6],
                        length: s[7],
                    }
                } else {
                    Shape::Sphere {
                        center,
                        radius: s[6],
                    }
                }],
                state: first.map_or(
                    BodyState {
                        position: vec3(&r[22..25]),
                        ..BodyState::default()
                    },
                    |b| body_state(&b[3..]),
                ),
                check_embedded: true,
            }]
        }
        None => Vec::new(),
    };
    let (mut s, _) = match terrain {
        Some(t) => t.system(c, &props, &bodies).unwrap(),
        None => System::from_problem(&mut p, c, &props, &bodies).unwrap(),
    };
    // The table is the compiled step: the Cam-Clay RK2 stages read the strain rate as compiled.
    s.set_compiled_quirks(true);
    if r[1] == 17. {
        assert!(s.set_active_domain(Vec3::splat(0.2)));
        assert!(s.set_free_flow_duration(2e-4));
    }
    (s, r[10] as usize)
}

/// Fluid-state columns of rows 2, 12 and 13 (after the leading fields): pos, vel, rho, p and,
/// for CRM, the stresses.
fn state(sys: &System, a: &chrono_rs::sph::run::Arrays, i: usize, v: &[f64], what: &str) {
    close3(a.position[i], &v[0..3], what);
    close3(a.velocity[i], &v[3..6], what);
    close(a.rho_pres_mu[i][0], v[6], what);
    close(a.rho_pres_mu[i][1], v[7], what);
    if sys.config().problem == Physics::Crm {
        close3(a.tau_diag[i], &v[8..11], what);
        close3(a.tau_off[i], &v[11..14], what);
        close3(a.pc_ev_sv[i], &v[14..17], what);
    }
}

fn replay_case(all: &[Vec<f64>], case: f64, max_steps: usize) -> usize {
    let mine: Vec<&Vec<f64>> = all.iter().filter(|r| r[1] == case).collect();
    let head = mine.iter().find(|r| r[0] == 1.).unwrap();
    let shape = mine.iter().find(|r| r[0] == 16.).copied();
    let motion: Vec<&Vec<f64>> = mine.iter().filter(|r| r[0] == 15.).copied().collect();
    // The case with patch moves (rows 17) runs on the moving patch.
    let moves: Vec<&Vec<f64>> = mine.iter().filter(|r| r[0] == 17.).copied().collect();
    let mut terrain = (!moves.is_empty()).then(|| patch(head, &config(head)));
    let (mut sys, steps) = build(head, shape, motion.first().copied(), terrain.as_ref());
    let crm = sys.config().problem == Physics::Crm;
    // Row 18 of an implicit case: its solver settings, the compiled self term of the shifting and
    // num_neighbors of Initialize.
    let mut checked = 1;
    if let Some(r) = mine.iter().find(|r| r[0] == 18.) {
        let Integrator::Implicit(s) = sys.config().integrator else {
            panic!("case {case}: settings of an implicit step");
        };
        assert_eq!(
            &r[2..6],
            &[
                s.abs_tol,
                f64::from(s.max_iter),
                s.shifting_beta,
                s.xsph_eps
            ]
        );
        let c = sys.config();
        assert_eq!(
            r[7],
            f64::from(chrono_rs::sph::problem::num_neighbors(c.kernel, c.d0, c.h))
        );
        sys.set_compiled_quirks(r[6] == 1.);
        checked += 1;
    }
    let (nf, nw) = (sys.num_fluid(), sys.num_wall());
    assert_eq!(nf, head[11] as usize, "fluid count");
    assert_eq!(nw, head[12] as usize, "wall count");
    assert_eq!(sys.state().position.len() - nf - nw, head[13] as usize);
    close(sys.marker_mass(), head[14], "marker mass");
    let c = sys.config();
    close3(c.domain_min, &head[26..29], "domain");
    close3(c.domain_max, &head[29..32], "domain");
    // The settings of the case row: h = d0 for the fluid and 1.2 d0 for CRM, the cubic spline
    // (KernelType 1), the sound speed and density of the fluid of sphere_drop or the granular
    // material, a whole number of steps.
    close(head[6], if crm { 1.2 } else { 1. } * head[5], "h");
    assert_eq!(head[8], 1., "kernel");
    let (cs, rho0) = if crm {
        (22.140372138502382, 1700.)
    } else {
        (45.38, 1000.)
    };
    close(head[15], cs, "sound speed");
    assert_eq!((head[16], head[17]), (rho0, if crm { 1e-3 } else { 1. }));
    assert_eq!(head[10].fract(), 0.);
    // The body shape: the sphere of sphere_drop off the body position, or the wheel of the
    // radius of the case row, 0.04 m long.
    if let Some(s) = shape {
        let wheel = s[2] == 1.;
        // Case 17 records the states of its held, turned sphere.
        assert_eq!(
            wheel,
            !motion.is_empty() && case != 17.,
            "case {case} shape kind"
        );
        close(s[6], head[25], "shape radius");
        close(s[7], if wheel { 0.04 } else { 0. }, "shape length");
        let center = if wheel {
            [0.004, -0.003, 0.002]
        } else {
            [-0.03, 0.02, -0.01]
        };
        close3(vec3(&s[3..6]), &center, "shape center");
        checked += 1;
    }
    // The prescribed motion of the wheel against its closed form; the sphere of case 17 is held
    // at the body position of the case row.
    let wheel = shape.is_some_and(|s| s[2] == 1.);
    for b in motion.iter().filter(|_| !wheel) {
        close3(vec3(&b[3..6]), &head[22..25], "held body position");
        assert!(b[10..22].iter().all(|&v| v == 0.), "case {case} held body");
        checked += 1;
    }
    for b in motion.iter().filter(|_| wheel) {
        let what = format!("case {case} step {} motion", b[2]);
        let m = wheel_motion(vec3(&head[22..25]), b[2], head[9]);
        for (k, &x) in m.iter().enumerate() {
            close(b[3 + k], x, &what);
        }
        checked += 1;
    }
    for r in mine.iter().filter(|r| r[0] == 2.) {
        let i = r[2] as usize;
        let what = format!("case {case} initial marker {i}");
        assert_eq!(sys.state().rho_pres_mu[i][3], r[3], "{what}");
        let s = sys.state();
        close3(s.position[i], &r[4..7], &what);
        close3(s.velocity[i], &r[7..10], &what);
        close(s.rho_pres_mu[i][0], r[10], &what);
        close(s.rho_pres_mu[i][1], r[11], &what);
        close(s.rho_pres_mu[i][2], r[12], &what);
        if crm {
            close3(s.tau_diag[i], &r[13..16], &what);
            close3(s.tau_off[i], &r[16..19], &what);
            close3(s.pc_ev_sv[i], &r[19..22], &what);
        }
        checked += 1;
    }
    for step in 0..steps.min(max_steps) {
        let b = motion.iter().find(|b| b[2] == step as f64);
        if step > 0 {
            if let Some(b) = b {
                assert!(sys.set_body_state(0, body_state(&b[3..])));
            }
        }
        if let Some(t) = terrain.as_mut() {
            let moved = t.synchronize_system(&mut sys, b.unwrap()[3]);
            let expected = moves.iter().find(|m| m[2] == step as f64);
            assert_eq!(
                moved,
                expected.is_some(),
                "case {case} step {step} patch move"
            );
            if let Some(m) = expected {
                let what = format!("case {case} step {step} patch domain");
                close3(sys.config().domain_min, &m[18..21], &what);
                close3(sys.config().domain_max, &m[21..24], &what);
                checked += 1;
            }
        }
        // GetCurrentStepSize of case 18: the fixed step first, then computeTimeStep.
        let dt = match sys.current_step_size() {
            Some(h) if case == 18. => h.max(1e-6),
            _ => head[9],
        };
        let rec = sys.step_recorded(dt).unwrap();
        let at = |tag: f64| {
            mine.iter()
                .filter(move |r| r[0] == tag && r[2] == step as f64)
        };
        // Rows 20: computeTimeStep after the step, the step size of the next one with the
        // variable time step.
        for r in at(20.) {
            let what = format!("case {case} step {step} time step");
            let (courant, acceleration) = sys.time_step_limits();
            close(courant, r[3], &what);
            close(acceleration, r[4], &what);
            close(sys.current_step_size().unwrap(), r[5], &what);
            checked += 1;
        }
        for r in at(10.) {
            let i = r[3] as usize;
            let what = format!("case {case} step {step} boundary {i}");
            let b = &rec.boundary[0];
            close(b.rho_pres_mu[i][0], r[4], &what);
            close(b.rho_pres_mu[i][1], r[5], &what);
            close3(b.velocity[i], &r[6..9], &what);
            if crm {
                close3(b.tau_diag[i], &r[9..12], &what);
                close3(b.tau_off[i], &r[12..15], &what);
            }
            // CopySortedToOriginal publishes the boundary state of y after the step: a wall marker
            // with its extrapolated velocity (NON_SOLID), a body marker with its density, pressure
            // and stress (SOLID) at the velocity of the next body state.
            let a = sys.state();
            let what = format!("{what} published");
            close(a.rho_pres_mu[i][0], r[4], &what);
            close(a.rho_pres_mu[i][1], r[5], &what);
            if i < nf + nw {
                close3(a.velocity[i], &r[6..9], &what);
            }
            if crm {
                close3(a.tau_diag[i], &r[9..12], &what);
                close3(a.tau_off[i], &r[12..15], &what);
            }
            checked += 1;
        }
        for r in at(11.) {
            let i = r[3] as usize;
            let what = format!("case {case} step {step} rates {i}");
            let x = &rec.rates[0];
            for k in 0..4 {
                close(x.deriv_vel_rho[i][k], r[4 + k], &what);
            }
            close3(x.shift[i], &r[8..11], &what);
            if crm {
                close3(x.d_tau_diag[i], &r[11..14], &what);
                close3(x.d_tau_off[i], &r[14..17], &what);
            }
            checked += 1;
        }
        for r in at(12.) {
            let i = r[3] as usize;
            let half = rec.half_step.as_ref().unwrap();
            state(
                &sys,
                half,
                i,
                &r[4..],
                &format!("case {case} step {step} half {i}"),
            );
            checked += 1;
        }
        for r in at(13.) {
            let i = r[3] as usize;
            state(
                &sys,
                sys.state(),
                i,
                &r[4..],
                &format!("case {case} step {step} state {i}"),
            );
            checked += 1;
        }
        // The Jacobi solves of an implicit step: the iteration counts exactly; the largest change
        // of the last iteration, a difference of nearly equal iterates, to 1e-6 of itself.
        for r in at(19.) {
            let (v, p) = rec.solves.unwrap();
            let what = format!("case {case} step {step} solves");
            assert_eq!(
                (f64::from(v.iterations), f64::from(p.iterations)),
                (r[3], r[5]),
                "{what}"
            );
            for (x, e) in [(v.residual, r[4]), (p.residual, r[6])] {
                assert!((x - e).abs() <= 1e-6 * e.abs(), "{what}: {x} against {e}");
            }
            checked += 1;
        }
        for r in mine.iter().filter(|r| r[0] == 14. && r[2] == step as f64) {
            let (f, t) = rec.loads[r[3] as usize][0];
            let what = format!("case {case} step {step} load stage {}", r[3]);
            close3(f, &r[4..7], &what);
            close3(t, &r[7..10], &what);
            checked += 1;
        }
    }
    if steps <= max_steps {
        assert_eq!(checked, mine.len(), "case {case}: rows left unchecked");
    }
    checked
}

#[test]
fn sphere_tank_coarse() {
    let n = replay_case(&rows(), 0., usize::MAX);
    println!("case 0: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_fine() {
    let n = replay_case(&rows(), 1., usize::MAX);
    println!("case 1: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_finest() {
    let n = replay_case(&rows(), 2., usize::MAX);
    println!("case 2: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn granular_block_mu_of_i_rk2() {
    let n = replay_case(&rows(), 3., usize::MAX);
    println!("case 3: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn granular_block_rolling_wheel() {
    let n = replay_case(&rows(), 5., usize::MAX);
    println!("case 5: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn granular_moving_patch_under_a_wheel() {
    let n = replay_case(&rows(), 6., usize::MAX);
    println!("case 6: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_symplectic() {
    let n = replay_case(&rows(), 7., usize::MAX);
    println!("case 7: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn granular_block_symplectic() {
    let n = replay_case(&rows(), 8., usize::MAX);
    println!("case 8: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_implicit() {
    let n = replay_case(&rows(), 9., usize::MAX);
    println!("case 9: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_implicit_tolerance() {
    let n = replay_case(&rows(), 10., usize::MAX);
    println!("case 10: {n} rows, largest relative error {:e}", largest());
}

/// The solver choice of SphForceISPH (`LinearSolver` of ChFsiParamsSPH). The compiled step has a Jacobi iteration only
/// and dereferences a missing solver for the others, so the reference is the converged pressure of the
/// Jacobi iteration of case 9, which the replay compares with the C++. BiCGStab and GMRES reach the
/// same pressure in fewer iterations; a solver type without an implementation, and a Krylov solve
/// that does not converge, take the Jacobi iteration. The residual of a converged solve bounds the
/// error by the condition number of the pressure matrix, a few hundred for this tank.
#[test]
fn every_linear_solver_reaches_the_converged_pressure() {
    use chrono_rs::sph::types::SolverType;
    let all = rows();
    let of = |tag: f64| all.iter().find(|r| r[0] == tag && r[1] == 9.);
    let head = of(1.).unwrap();
    let run = |solver, rel_tol, max_iter| {
        let mut c = config(head);
        c.integrator = Integrator::Implicit(Implicit {
            solver,
            rel_tol,
            max_iter,
            ..Implicit::default()
        });
        let (mut sys, _) = build_with(head, of(16.), of(15.), None, c);
        let record = sys.step_recorded(head[9]).unwrap();
        let error = record.density_error.unwrap();
        (sys.state().clone(), record.solves.unwrap().1, error)
    };
    let (jacobi, solve, error) = run(SolverType::Jacobi, 0., 5000);
    assert!(solve.residual < 1e-9, "{solve:?}");
    // The kernel sums of the fluid leave the reference density near the surface.
    let fluid: Vec<&[f64; 4]> = jacobi.rho_pres_mu.iter().filter(|r| r[3] == -1.).collect();
    let mean = fluid.iter().map(|r| (r[0] - 1000.).abs()).sum::<f64>() / 1000. / fluid.len() as f64;
    assert!(error > 0. && (error - mean).abs() < 1e-12);
    let top = jacobi
        .rho_pres_mu
        .iter()
        .map(|r| r[1].abs())
        .fold(0., f64::max);
    for solver in [SolverType::Bicgstab, SolverType::Gmres] {
        let (state, krylov, _) = run(solver, 1e-13, 5000);
        assert!(
            krylov.iterations < solve.iterations,
            "{solver:?} {krylov:?}"
        );
        for (a, e) in state.rho_pres_mu.iter().zip(&jacobi.rho_pres_mu) {
            assert!(
                (a[1] - e[1]).abs() < 1e-9 * top,
                "{solver:?}: {} {}",
                a[1],
                e[1]
            );
        }
        for (a, e) in state.velocity.iter().zip(&jacobi.velocity) {
            assert!((*a - *e).dot(*a - *e).sqrt() < 1e-9, "{solver:?}");
        }
        // No tolerance to reach, or two iterations only: the Jacobi iteration takes over.
        assert_eq!(run(solver, 0., 5000).0, jacobi);
        assert_eq!(run(solver, 1e-13, 2), run(SolverType::Jacobi, 0., 2));
    }
    for solver in [SolverType::Cr, SolverType::Cg, SolverType::Sap] {
        assert_eq!(run(solver, 1e-13, 5000).0, jacobi);
    }
}

#[test]
fn sphere_tank_implicit_iteration_limit() {
    let n = replay_case(&rows(), 11., usize::MAX);
    println!("case 11: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn rolling_wheel_search_every_fifth_step() {
    let n = replay_case(&rows(), 12., usize::MAX);
    println!("case 12: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn sphere_tank_implicit_moving_wheel() {
    let n = replay_case(&rows(), 13., usize::MAX);
    println!("case 13: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn periodic_block_symplectic_density_reinitialization() {
    let n = replay_case(&rows(), 14., usize::MAX);
    println!("case 14: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn periodic_tank_density_reinitialization_at_once() {
    let n = replay_case(&rows(), 15., usize::MAX);
    println!("case 15: {n} rows, largest relative error {:e}", largest());
}

/// Case 16: the fluid of the periodic tank of case 15 starts with the lateral flow (12, -11, 0)
/// m/s, so that the particles of the outer layers leave through the maximum x and the minimum y
/// side and re-enter at the opposite side (ApplyPeriodicBoundaryX_D and Y_D) before the last
/// recorded step. The test also counts those particles: without the wrap the replay fails.
#[test]
fn periodic_tank_lateral_flow_crosses_the_periodic_sides() {
    let all = rows();
    let n = replay_case(&all, 16., usize::MAX);
    println!("case 16: {n} rows, largest relative error {:e}", largest());
    // The final states of the last step (rows 13): particles that crossed a side sit near the
    // minimum x or the maximum y after the wrap, inside the domain.
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 16.).unwrap();
    let last = head[10] - 1.;
    let (lo, hi) = (vec3(&head[26..29]), vec3(&head[29..32]));
    let finals: Vec<&Vec<f64>> = all
        .iter()
        .filter(|r| r[0] == 13. && r[1] == 16. && r[2] == last)
        .collect();
    let d0 = head[5];
    let wrapped_x = finals.iter().filter(|r| r[4] < lo.x + 0.25 * d0).count();
    let wrapped_y = finals.iter().filter(|r| r[5] > hi.y - 0.25 * d0).count();
    assert!(wrapped_x > 0 && wrapped_y > 0, "{wrapped_x} {wrapped_y}");
    assert!(finals
        .iter()
        .all(|r| (0..2).all(|k| r[4 + k] >= [lo.x, lo.y][k] && r[4 + k] <= [hi.x, hi.y][k])));
}

/// Case 17: the active domain of the sphere. The final states hold particles that sleep (zero
/// velocity) and particles that move; with every particle active the replay fails.
#[test]
fn active_domains_put_particles_to_sleep_and_leave_them_out() {
    let all = rows();
    let n = replay_case(&all, 17., usize::MAX);
    println!("case 17: {n} rows, largest relative error {:e}", largest());
    let asleep = all
        .iter()
        .filter(|r| r[0] == 13. && r[1] == 17. && r[7..10].iter().all(|&v| v == 0.))
        .count();
    let moving = all.iter().filter(|r| r[0] == 13. && r[1] == 17.).count() - asleep;
    assert!(asleep > 1000 && moving > 1000, "{asleep} {moving}");
    // The particles between 2 h and 4 h beyond the active box sleep outside the support of every
    // active particle, so the replay does not see the extended box: check it directly. The box
    // of the turned body spans sum_j |R_ij| times the half sizes along axis i.
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 17.).unwrap();
    let shape = all.iter().find(|r| r[0] == 16. && r[1] == 17.);
    let first = all.iter().find(|r| r[0] == 15. && r[1] == 17.);
    let (sys, _) = build(head, shape, first, None);
    let d = sys.active_domains().unwrap();
    let b = body_state(&first.unwrap()[3..]);
    let (h, env) = (head[6], 4. * head[6]);
    for i in 0..3 {
        let row: f64 = (0..3)
            .map(|j| {
                let e = [Vec3::X, Vec3::Y, Vec3::Z][j];
                let r = b.orientation.rotate(e);
                [r.x, r.y, r.z][i].abs()
            })
            .sum();
        let at = |v: Vec3| [v.x, v.y, v.z][i];
        let p = at(b.position);
        assert!((at(d[0].active_max) - p - 0.1 * row).abs() < 1e-12);
        assert!((p - at(d[0].active_min) - 0.1 * row).abs() < 1e-12);
        assert!(
            (at(d[0].extended_max) - p - (0.1 + env) * row).abs() < 1e-12,
            "extended box, h {h}"
        );
        assert!((p - at(d[0].extended_min) - (0.1 + env) * row).abs() < 1e-12);
    }
}

/// Refused active domains and steps leave the system unchanged: a negative or non-finite box, an
/// unknown body, an inverted box, a negative free-flow duration; with an active box, the implicit
/// step, a proximity search that skips steps and a body marker outside the extended box.
#[test]
fn active_domain_rejections_leave_the_system_unchanged() {
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 17.).unwrap();
    let shape = all.iter().find(|r| r[0] == 16. && r[1] == 17.);
    let first = all.iter().find(|r| r[0] == 15. && r[1] == 17.);
    let (mut sys, _) = build(head, shape, first, None);
    let before = sys.clone();
    assert!(!sys.set_active_domain(Vec3::new(-0.1, 0.2, 0.2)));
    assert!(!sys.set_active_domain(Vec3::new(f64::NAN, 0.2, 0.2)));
    assert!(!sys.set_active_domain_body(1, Vec3::splat(-0.1), Vec3::splat(0.1)));
    assert!(!sys.set_active_domain_body(0, Vec3::splat(0.1), Vec3::splat(-0.1)));
    assert!(!sys.set_free_flow_duration(-1.));
    assert!(!sys.set_free_flow_duration(f64::INFINITY));
    assert_eq!(sys.active_domains(), before.active_domains());
    // The box of a body in its frame: -0.1 to 0.1 m on each axis is SetActiveDomain(0.2, 0.2, 0.2).
    let (mut own, mut default) = (before.clone(), before.clone());
    assert!(own.set_active_domain_body(0, Vec3::splat(-0.1), Vec3::splat(0.1)));
    assert!(default.set_active_domain(Vec3::splat(0.2)));
    assert!(own.active_domains().is_some());
    assert_eq!(own.active_domains(), default.active_domains());
    // A body box replaces the default one; a box 1 m away leaves the body markers outside the
    // extended box and refuses the step.
    assert!(sys.set_active_domain_body(0, Vec3::splat(1.), Vec3::splat(1.)));
    sys.set_free_flow_duration(0.);
    let held = sys.clone();
    assert_eq!(sys.step(1e-4), Err(Error::InvalidInput));
    assert_eq!(sys.state(), held.state());
    for (integrator, search) in [
        (Integrator::Implicit(Implicit::default()), 1),
        (Integrator::Rk2, 5),
    ] {
        let mut c = config(head);
        c.integrator = integrator;
        c.proximity_search_steps = search;
        let mut p = Problem::new(Grid::Cartesian, head[5], 4).unwrap();
        p.construct_box(
            Vec3::new(0.2, 0.2, 0.2),
            Vec3::ZERO,
            ALL_SIDES & !box_side::Z_POS,
        )
        .unwrap();
        let props = ParticleProperties {
            density: c.rho0,
            viscosity: c.mu0,
            sound_speed: c.sound_speed,
            gravity: c.gravity,
            zero_height: Some(0.2),
            velocity: None,
            mcc_spacing: None,
            base_pressure: 0.,
        };
        let body = ProblemBody {
            shapes: vec![Shape::Sphere {
                center: Vec3::ZERO,
                radius: 0.04,
            }],
            state: BodyState {
                position: Vec3::new(0., 0., 0.1),
                ..BodyState::default()
            },
            check_embedded: true,
        };
        let (mut s, _) = System::from_problem(&mut p, c, &props, &[body]).unwrap();
        assert!(s.set_active_domain(Vec3::splat(0.12)));
        let held = s.clone();
        assert_eq!(s.step(1e-4), Err(Error::InvalidInput));
        assert_eq!(s.state(), held.state());
    }
}

/// `CRMTerrain` with a vehicle (RegisterVehicle: a closure that drives the wheel along +X), a
/// moving active domain (SetActiveDomain) and the patch of case 6: Synchronize, then Advance.
/// The particles outside the extended box at the start of a step keep their place, those in the
/// active box gain speed, the active box follows the wheel, and the patch moves. The ChTerrain queries return the constants of
/// CRMTerrain.h:83-90.
#[test]
fn crm_terrain_advances_a_vehicle_with_a_moving_active_domain() {
    use chrono_rs::fsi::{FsiSystem, MbdAdvance};
    use chrono_rs::physics::{Body, System as Mbs};
    use std::rc::Rc;
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 6.).unwrap();
    let shape = all.iter().find(|r| r[0] == 16. && r[1] == 6.);
    let first = all.iter().find(|r| r[0] == 15. && r[1] == 6.).unwrap();
    let mut t = patch(head, &config(head));
    let (mut fluid, _) = build(head, shape, Some(first), Some(&t));
    let loc = Vec3::new(0.3, -0.2, 0.7);
    assert_eq!(
        (t.height(loc), t.point(loc), t.normal(loc)),
        (0., Vec3::new(0.3, -0.2, 0.), Vec3::Z)
    );
    assert_eq!(t.coefficient_friction(loc), 0.);
    let before = fluid.clone();
    assert!(!t.set_active_domain(&mut fluid, Vec3::new(-0.1, 0.1, 0.1), 0.));
    assert!(!t.set_active_domain(&mut fluid, Vec3::splat(0.1), f64::NAN));
    assert_eq!(fluid.active_domains(), before.active_domains());
    assert!(t.set_active_domain(&mut fluid, Vec3::new(0.08, 0.06, 0.06), 0.));
    // SetFreeFlowDuration: every particle stays active before it, so a step equals the one without a
    // domain; without the duration the particles outside the box sleep.
    let advance = |mut s: System| {
        for _ in 0..3 {
            s.step(head[9]).unwrap();
        }
        s.state().velocity.clone()
    };
    let mut free = before.clone();
    assert!(t.set_active_domain(&mut free, Vec3::new(0.08, 0.06, 0.06), 1.));
    let plain = advance(before);
    assert_eq!(advance(free), plain);
    assert_ne!(advance(fluid.clone()), plain);
    let wheel = body_state(&first[3..]);
    let mut mbs = Mbs::new(Vec3::new(0., 0., -9.81));
    let mut b = Body::new(1., wheel.position).unwrap();
    b.orientation = wheel.orientation;
    mbs.add_body(b);
    let dt = head[9];
    let mut fsi = FsiSystem::new(fluid, &mut mbs, &[0], dt).unwrap();
    let vehicle: Rc<MbdAdvance> = Rc::new(|s: &mut Mbs, step: f64, _threshold: f64| {
        if let Some(b) = s.body_mut(0) {
            b.velocity = Vec3::new(0.5, 0., 0.);
            b.position += b.velocity * step;
        }
        Ok(())
    });
    t.register_vehicle(&mut fsi, vehicle);
    let mut moves = 0;
    for step in 0..6 {
        let x = mbs.body(0).unwrap().position.x;
        moves += usize::from(t.synchronize_system(fsi.fluid_mut(), x));
        let domain = fsi.fluid().active_domains().unwrap()[0];
        let start = fsi.fluid().state().clone();
        t.advance(&mut fsi, &mut mbs, dt).unwrap();
        let now = fsi.fluid().state();
        let inside = |p: Vec3| dynamics::in_aabb(p, domain.extended_min, domain.extended_max);
        let n = fsi.fluid().num_fluid();
        let kept = (0..n).filter(|&i| !inside(start.position[i])).count();
        assert!(kept > 0, "step {step}");
        for i in (0..n).filter(|&i| !inside(start.position[i])) {
            assert_eq!(
                (now.position[i], now.velocity[i]),
                (start.position[i], start.velocity[i]),
                "step {step} particle {i}"
            );
        }
        // The particles of the active box gain speed (a granular block at rest moves only later).
        assert!(
            (0..n).any(|i| now.velocity[i] != start.velocity[i]),
            "step {step}"
        );
        // The active box is centered on the wheel state of the last exchange (the box is symmetric).
        let center = (domain.active_min + domain.active_max) * 0.5;
        assert!(
            (center.x - x).abs() < 1e-12 || step == 0,
            "step {step}: {center:?} {x}"
        );
    }
    assert!(moves > 0);
    assert!(mbs.body(0).unwrap().position.x > wheel.position.x);
}

#[test]
fn fluid_tank_of_a_yaml_file_with_the_variable_time_step() {
    let n = replay_case(&rows(), 18., usize::MAX);
    println!("case 18: {n} rows, largest relative error {:e}", largest());
}

#[test]
fn holmes_boundary_of_the_fluid_and_the_granular_step() {
    let all = rows();
    for case in [20., 21., 22., 23.] {
        let n = replay_case(&all, case, usize::MAX);
        println!(
            "case {case}: {n} rows, largest relative error {:e}",
            largest()
        );
    }
    // SetBoundaryType holds before the first step only.
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 22.).unwrap();
    let (mut s, _) = build(head, None, None, None);
    assert!(s.set_boundary_method(Boundary::Adami));
    assert!(s.set_boundary_method(Boundary::Holmes));
    s.step(head[9]).unwrap();
    assert!(!s.set_boundary_method(Boundary::Adami));
    assert_eq!(s.config().boundary_method, Boundary::Holmes);
}

#[test]
fn fluid_tank_implicit_density_projection() {
    let n = replay_case(&rows(), 19., usize::MAX);
    println!("case 19: {n} rows, largest relative error {:e}", largest());
}

/// AdvanceCFD with the variable time step: the first fluid step takes the fixed step, the next
/// ones `GetCurrentStepSize` (computeTimeStep of the previous step), the last one cut at the end of
/// the coupling step. The fluid particles of the coupled system follow those sub-steps.
#[test]
fn the_coupled_fluid_follows_its_variable_time_step() {
    use chrono_rs::fsi::FsiSystem;
    use chrono_rs::physics::{Body, System as Mbs};
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 0.).unwrap();
    let shape = all.iter().find(|r| r[0] == 16. && r[1] == 0.);
    let (mut fluid, _) = build(head, shape, None, None);
    fluid.set_variable_time_step(true);
    assert_eq!(fluid.current_step_size(), None);
    let mut probe = fluid.clone();
    let (h, fixed) = (1e-3, head[9]);
    let mut steps = Vec::new();
    let mut t = 0.;
    while t < h {
        let dt = probe
            .current_step_size()
            .unwrap_or(fixed)
            .max(1e-6)
            .min(h - t);
        if dt <= 1e-6 * fixed {
            break;
        }
        probe.step(dt).unwrap();
        steps.push(dt);
        t += dt;
    }
    assert_eq!(steps[0], fixed);
    assert!(steps.len() < 7 && steps[1] > 2.5 * fixed, "{steps:?}");
    let mut mbs = Mbs::new(Vec3::new(0., 0., -9.8));
    mbs.add_body(Body::new(1., vec3(&head[22..25])).unwrap());
    let mut fsi = FsiSystem::new(fluid, &mut mbs, &[0], fixed).unwrap();
    fsi.step(&mut mbs, h).unwrap();
    assert_eq!(fsi.fluid().time(), probe.time());
    let n = probe.num_fluid();
    assert_eq!(
        fsi.fluid().state().position[..n],
        probe.state().position[..n]
    );
}

#[test]
fn granular_block_cam_clay_euler() {
    let n = replay_case(&rows(), 4., usize::MAX);
    println!("case 4: {n} rows, largest relative error {:e}", largest());
}

/// Five moves of the Cam-Clay patch of case 6 under the defaults of `CrmTerrain` (indices advanced
/// by `shift + 1`, relocated particles reset), one step after each. Closed forms: the particle
/// count stays the number of grid points of the block and the mass `n m` stays constant; no two particles come closer than half
/// a spacing (each move fills empty grid points ahead of the front); every particle that lands on
/// the destination grid has the reset state of togrid_op, its MCC state (pcEvSv) included, as the
/// comment "Reset all other marker properties" of SphParticleRelocator.cu:64 and :146 says of the
/// six zipped marker arrays. With the compiled quirks the moved particles keep their pcEvSv.
#[test]
fn five_patch_moves_keep_the_mass_and_reset_the_moved_particles() {
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 6.).unwrap();
    for quirks in [false, true] {
        let mut t = patch(head, &config(head));
        t.set_compiled_quirks(quirks);
        let (mut sys, _) = build(head, None, None, Some(&t));
        let (nf, mass, s) = (sys.num_fluid(), sys.marker_mass(), head[5]);
        // The grid points of the 0.2 x 0.1 x 0.08 m block at 0.01 m, without the wheel of the case.
        let points = [19, 20, 21].map(|k| (head[k] / s).round() as usize + 1);
        assert_eq!((nf, mass), (points.iter().product(), head[14]));
        for mv in 0..5 {
            let before = sys.state().pc_ev_sv.clone();
            let dest = t.patch().front_grid;
            let body_x = s * f64::from(t.patch().front) - 0.5 * t.patch().buffer;
            assert!(t.synchronize_system(&mut sys, body_x), "move {mv}");
            let a = sys.state();
            let on_dest = |p: Vec3| {
                [p.x, p.y, p.z].iter().enumerate().all(|(k, &x)| {
                    let i = (x / s).round();
                    (x - i * s).abs() < 1e-12
                        && i >= f64::from(dest.min[k])
                        && i <= f64::from(dest.max[k])
                })
            };
            let moved: Vec<usize> = (0..nf).filter(|&i| on_dest(a.position[i])).collect();
            assert!(!moved.is_empty(), "move {mv}");
            for &i in &moved {
                if quirks {
                    // As compiled the destination overlaps the particles of the previous move
                    // (CRMTerrain.cpp:159-160), which kept their grid points over one step.
                    assert!(before.contains(&a.pc_ev_sv[i]));
                    continue;
                }
                assert_eq!(a.velocity[i], Vec3::ZERO, "move {mv} particle {i}");
                assert_eq!(a.rho_pres_mu[i][..3], [head[16], 0., head[17]]);
                assert_eq!(a.pc_ev_sv[i], Vec3::ZERO, "move {mv} particle {i}");
            }
            if quirks && mv == 0 {
                // The first move takes particles that never moved: their pcEvSv is the depth state.
                assert!(moved.iter().all(|&i| a.pc_ev_sv[i].x > 0.));
            }
            if !quirks {
                let mut closest = f64::INFINITY;
                for i in 0..nf {
                    for j in i + 1..nf {
                        closest = closest.min((a.position[i] - a.position[j]).norm());
                    }
                }
                assert!(closest > 0.5 * s, "move {mv}: particles {closest} m apart");
            }
            sys.step(head[9]).unwrap();
            assert_eq!(sys.num_fluid() as f64 * sys.marker_mass(), nf as f64 * mass);
        }
    }
}
