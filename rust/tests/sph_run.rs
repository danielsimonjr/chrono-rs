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
//! Cases 24 to 27 (sph-fea-run.csv) hold two cables and two shells whose nodes move with constant
//! accelerations: the RK2 step with averaged node directions, a held sphere and a plate of
//! `AddBCEBoundary`; the implicit step with given directions, the STAR pattern without its center
//! and the OUTWARD shells; the active boxes of one cable and one shell; and a Cam-Clay block with
//! the default box. The problem places the surfaces (`Problem::add_fea_surface`), so its embedded
//! check removes the particles.
//!
//! Tolerance, declared before the comparison: |value - reference| at most 1e-11 max(1,
//! |reference|) for every state, rate and load. The driver evaluates the same kernels in the same
//! order over the same sorted neighbor lists, so a step agrees to rounding: the still granular
//! block and the wheel agree bit for bit natively and the held sphere to 8.7e-18; the libm
//! functions of Wasm leave up to 2.0e-12 in the other cases (case 28), and case 16 reaches 7.3e-13
//! natively too. The pressures of the fluid with FEA meshes have a wider bound in sph_run.mjs.
//! Counts are exact. Every row is checked: the case rows, the body shapes and the prescribed
//! wheel motion (rows 1, 16, 15) against the settings and closed forms of sph-run.sh.
use chrono_rs::{
    bce::{CablePattern, CableSegment, ShellPattern, ShellTriangle},
    cxx_text::stream,
    fsi::FsiMeshState,
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
    mbs_yaml::fsi::NodeDirections,
    sph::{
        boundary::{Method as Boundary, Problem as Physics},
        crm::{Rheology, Viscosity},
        dynamics,
        logging::TIME_STEPS,
        problem::{
            box_side, BcType, FeaSurface, Grid, ParticleProperties, Problem, Shape, ALL_SIDES,
        },
        run::{BodyState, Config, Error, Granular, Implicit, Integrator, ProblemBody, System},
        shifting::Method,
        types::MarkerGroup,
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
                abs_tol: if matches!(r[1] as u32, 10 | 30) {
                    1e-5
                } else {
                    0.
                },
                max_iter: if r[1] == 11. { 2 } else { 1000 },
                density_projection: r[1] == 19.,
                shifting_beta: match r[1] as u32 {
                    19 => 0.5,
                    25 => 0.,
                    _ => 1.,
                },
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
        proximity_search_steps: if matches!(r[1] as u32, 12 | 29..=31) {
            5
        } else {
            1
        },
        // Cases 0, 3 and 4 record the variable time step after each step; case 18 takes it.
        variable_time_step: [0., 3., 4., 18.].contains(&r[1]),
        // Cases 20 to 23 take the Holmes boundary.
        boundary_method: if (20. ..24.).contains(&r[1]) {
            Boundary::Holmes
        } else {
            Boundary::Adami
        },
        // Case 28 takes the consistent gradient and Laplacian.
        consistent_gradient: r[1] == 28.,
        consistent_laplacian: r[1] == 28.,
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
    surfaces: &[FeaSurface],
) -> (System, usize) {
    if r[1] == 18. {
        return (yaml_tank(r), r[10] as usize);
    }
    build_with(r, shape, first, terrain, surfaces, config(r))
}

fn build_with(
    r: &[f64],
    shape: Option<&Vec<f64>>,
    first: Option<&Vec<f64>>,
    terrain: Option<&CrmTerrain>,
    surfaces: &[FeaSurface],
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
    for s in surfaces {
        p.add_fea_surface(s.clone(), true);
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
    if matches!(r[1] as u32, 17 | 29) {
        assert!(s.set_active_domain(Vec3::splat(if r[1] == 17. { 0.2 } else { 0.12 })));
        assert!(s.set_free_flow_duration(2e-4));
    }
    if r[1] == 30. {
        assert!(s.set_active_domain(Vec3::splat(0.38)));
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

/// The FEA meshes of a case: rows 21 to 28 of sph-run.sh.
struct Meshes<'a> {
    /// Rows 21 of the 1-D and of the 2-D meshes.
    heads: [Vec<&'a Vec<f64>>; 2],
    surfaces: Vec<FeaSurface>,
    /// Rows 24 of the first step.
    first: [Vec<&'a Vec<f64>>; 2],
    dt: f64,
}

impl<'a> Meshes<'a> {
    fn new(mine: &[&'a Vec<f64>], dt: f64) -> Self {
        let of = |tag: f64, k: usize, d: usize| {
            let row = move |r: &&&'a Vec<f64>| r[0] == tag && r[k] == (d + 1) as f64;
            mine.iter().filter(row).copied().collect::<Vec<_>>()
        };
        let heads = [0, 1].map(|d| of(21., 2, d));
        let first = [0, 1].map(|d| {
            let mut v = of(24., 3, d);
            v.retain(|r| r[2] == 0.);
            v
        });
        let mut surfaces = Vec::new();
        for d in 0..2 {
            let mut at = 0;
            for h in &heads[d] {
                let n = h[4] as usize;
                let nodes = first[d][at..at + n].iter().map(|r| vec3(&r[5..8]));
                let nodes = nodes.collect();
                at += n;
                let mut elements = of(22., 2, d);
                elements.retain(|e| e[3] == h[3]);
                assert_eq!(elements.len(), h[5] as usize);
                surfaces.push(if d == 0 {
                    FeaSurface::Cable {
                        nodes,
                        segments: (elements.iter())
                            .map(|e| CableSegment {
                                nodes: [e[5] as usize, e[6] as usize],
                                owns: [e[7] != 0., e[8] != 0.],
                            })
                            .collect(),
                        pattern: [CablePattern::Full, CablePattern::Star][h[7] as usize],
                        average: h[9] == 1.,
                        remove_center: h[8] != 0.,
                    }
                } else {
                    FeaSurface::Shell {
                        nodes,
                        triangles: (elements.iter())
                            .map(|e| ShellTriangle {
                                nodes: [5, 6, 7].map(|i| e[i] as usize),
                                owns_node: [8, 9, 10].map(|i| e[i] != 0.),
                                owns_edge: [11, 12, 13].map(|i| e[i] != 0.),
                            })
                            .collect(),
                        pattern: [ShellPattern::Centered, ShellPattern::Outward][h[7] as usize],
                        remove_center: h[8] != 0.,
                    }
                });
            }
        }
        Self {
            heads,
            surfaces,
            first,
            dt,
        }
    }

    /// The node states at step `step`: constant accelerations from rows 24 of the first step.
    fn states(&self, step: usize) -> [Vec<FsiMeshState>; 2] {
        let t = step as f64 * self.dt;
        [0, 1].map(|d| {
            let mut nodes = self.first[d].iter();
            let state = |h: &&Vec<f64>| {
                let mut s = FsiMeshState {
                    has_node_directions: h[9] == 2.,
                    ..Default::default()
                };
                for r in nodes.by_ref().take(h[4] as usize) {
                    let (p, v, a) = (vec3(&r[5..8]), vec3(&r[8..11]), vec3(&r[11..14]));
                    s.pos.push(p + v * t + a * (0.5 * t * t));
                    s.vel.push(v + a * t);
                    s.acc.push(a);
                    s.dir.push(vec3(&r[14..17]));
                }
                s
            };
            self.heads[d].iter().map(state).collect()
        })
    }

    fn load(&self, sys: &mut System, step: usize) {
        let [one, two] = self.states(step);
        assert!(sys.set_mesh_states(&one, &two));
    }

    /// The boundary plate, the node directions and the active boxes, then rows 21 to 23, 27 and 28
    /// and the closed form of rows 24. Returns the number of rows.
    fn start(&self, sys: &mut System, mine: &[&Vec<f64>], case: f64) -> usize {
        let at = |tag: f64| mine.iter().filter(move |r| r[0] == tag);
        let mut checked = at(21.).count() + at(22.).count();
        if let Some(f) = at(28.).next() {
            let frame = Frame {
                position: vec3(&f[2..5]),
                rotation: Quat::new(f[5], f[6], f[7], f[8]),
            };
            let points: Vec<Vec3> = at(27.).map(|r| vec3(&r[2..5])).collect();
            let walls = sys.num_wall();
            assert!(sys.add_boundary(&points, frame));
            assert_eq!(sys.num_wall(), walls + points.len());
            for (i, r) in at(27.).enumerate() {
                let p = sys.state().position[sys.num_fluid() + walls + i];
                close3(p, &r[5..8], &format!("case {case} boundary point {i}"));
            }
            checked += 1 + points.len();
        }
        assert_eq!(
            [sys.num_meshes_1d(), sys.num_meshes_2d()],
            [0, 1].map(|d| self.heads[d].len())
        );
        self.load(sys, 0);
        let mode = self.heads[0].first().map_or(0., |h| h[9]);
        let mode = [
            NodeDirections::None,
            NodeDirections::Average,
            NodeDirections::Exact,
        ][mode as usize];
        assert!(sys.use_node_directions(mode));
        assert_eq!(sys.node_directions(), mode);
        for (i, h) in self.heads[0].iter().enumerate() {
            assert!(
                h[10] == 0. || sys.set_active_domain_mesh_1d(i, vec3(&h[11..]), vec3(&h[14..]))
            );
        }
        for (i, h) in self.heads[1].iter().enumerate() {
            assert!(
                h[10] == 0. || sys.set_active_domain_mesh_2d(i, vec3(&h[11..]), vec3(&h[14..]))
            );
        }
        if case == 27. {
            assert!(sys.set_active_domain(Vec3::splat(0.1)));
        }
        // Rows 23: the markers of the port, their elements counted over the meshes of a dimension.
        let c = sys.config();
        let mut element = [0, 0];
        let mut markers = [Vec::new(), Vec::new()];
        for s in &self.surfaces {
            let (d, n) = match s {
                FeaSurface::Cable { segments, .. } => (0, segments.len()),
                FeaSurface::Shell { triangles, .. } => (1, triangles.len()),
            };
            let made = s.markers(c.d0, 3).unwrap();
            markers[d].extend(made.iter().map(|m| (m.element + element[d], m.coords)));
            element[d] += n;
        }
        let first = sys.state().position.len() - markers[0].len() - markers[1].len();
        let starts = [first, first + markers[0].len()];
        for r in at(23.) {
            let (d, i) = (r[2] as usize - 1, r[3] as usize);
            let what = format!("case {case} mesh marker {i} of dimension {}", d + 1);
            let (e, coords) = markers[d][i];
            assert_eq!(e, r[4] as usize, "{what}");
            close3(coords, &r[5..8], &what);
            let k = starts[d] + i;
            close3(sys.state().position[k], &r[8..11], &what);
            assert_eq!(sys.state().rho_pres_mu[k][3], (d + 2) as f64, "{what}");
            checked += 1;
        }
        assert_eq!(at(23.).count(), markers[0].len() + markers[1].len());
        for r in at(24.) {
            let what = format!("case {case} step {} node {}", r[2], r[4]);
            let states = &self.states(r[2] as usize)[r[3] as usize - 1];
            let node = |v: fn(&FsiMeshState) -> &Vec<Vec3>| {
                states
                    .iter()
                    .flat_map(v)
                    .nth(r[4] as usize)
                    .copied()
                    .unwrap()
            };
            close3(node(|s| &s.pos), &r[5..8], &what);
            close3(node(|s| &s.vel), &r[8..11], &what);
            close3(node(|s| &s.acc), &r[11..14], &what);
            checked += 1;
        }
        checked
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
    let meshes = Meshes::new(&mine, head[9]);
    let first = motion.first().copied();
    let (mut sys, steps) = build(head, shape, first, terrain.as_ref(), &meshes.surfaces);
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
    let with_meshes = !meshes.surfaces.is_empty();
    if with_meshes {
        checked += meshes.start(&mut sys, &mine, case);
    }
    let (nf, nw) = (sys.num_fluid(), sys.num_wall());
    assert_eq!(nf, head[11] as usize, "fluid count");
    assert_eq!(nw, head[12] as usize, "wall count");
    let on_meshes = mine.iter().filter(|r| r[0] == 23.).count();
    let solids = sys.state().position.len() - nf - nw;
    assert_eq!(solids - on_meshes, head[13] as usize);
    assert_eq!(sys.counts().meshes, on_meshes);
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
        if with_meshes && step > 0 {
            meshes.load(&mut sys, step);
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
        let dt = match sys.next_step_size() {
            Some(h) if case == 18. => h.max(1e-6),
            _ => head[9],
        };
        // Rows 29: GetAccelerations of the markers on solids, the last ones of every group.
        for r in (mine.iter()).filter(|r| r[0] == 29. && r[2] == step as f64) {
            let what = format!("case {case} step {step} acceleration {}", r[3]);
            let i = r[3] as usize;
            let all = sys.accelerations(MarkerGroup::All);
            close3(all[i], &r[4..7], &what);
            assert_eq!(sys.accelerations(MarkerGroup::Solid)[i - nf - nw], all[i]);
            assert_eq!(sys.solid_accelerations()[i - nf - nw], all[i]);
            checked += 1;
        }
        let rec = sys.step_recorded(dt).unwrap();
        let at = |tag: f64| {
            mine.iter()
                .filter(move |r| r[0] == tag && r[2] == step as f64)
        };
        for r in at(32.) {
            assert_eq!(sys.active_counts(), (r[3] as usize, r[4] as usize));
            checked += 1;
        }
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
        // of the last iteration, a difference of nearly equal iterates, to 1e-6 of itself
        // plus the rounding of the iterates (half an ulp of the largest speed of the step).
        let speed = |v: &Vec3| v.x.abs().max(v.y.abs()).max(v.z.abs());
        let speed = sys.state().velocity.iter().map(speed).fold(1., f64::max);
        for r in at(19.) {
            let (v, p) = rec.solves.unwrap();
            let what = format!("case {case} step {step} solves");
            assert_eq!(
                (f64::from(v.iterations), f64::from(p.iterations)),
                (r[3], r[5]),
                "{what}"
            );
            for (x, e) in [(v.residual, r[4]), (p.residual, r[6])] {
                let bound = 1e-6 * e.abs() + 0.5 * f64::EPSILON * speed;
                assert!((x - e).abs() <= bound, "{what}: {x} against {e}");
            }
            checked += 1;
        }
        // Rows 30: the means of the pressure system, the last of them zero but for rounding; the
        // iterates of the pressure carry the bound of the pressures.
        for r in at(30.) {
            let (m, krylov) = rec.means.unwrap();
            let what = format!("case {case} step {step} means");
            assert!(!krylov);
            close(m.max_velocity, r[3], &what);
            close(m.rhs, r[4], &what);
            assert!(m.rhs_after.abs().max(r[5].abs()) <= 1e-12 * r[4].abs().max(1.));
            close(m.pressure, r[6], &what);
            let text = sys.step_text(&rec, 1., [0.; 3]).unwrap();
            assert_eq!(text.lines().count(), 5);
            checked += 1;
        }
        // Rows 31: the compiled strain state, whose strain rate the port computes by default.
        for r in at(31.) {
            let all = sys.strain_state().unwrap();
            let quirks = mine.iter().any(|q| q[0] == 18. && q[6] == 1.);
            let from = usize::from(!quirks);
            for k in from..4 {
                let of = all.iter().map(|s| s[k]);
                let (lo, hi) = (
                    of.clone().fold(f64::MAX, f64::min),
                    of.fold(f64::MIN, f64::max),
                );
                assert_eq!((lo, hi), (r[3 + k], r[7 + k]));
            }
            checked += 1;
        }
        // Rows 25: the forces on the nodes of the 1-D and of the 2-D meshes.
        let (one, two) = sys.mesh_forces();
        for r in at(25.) {
            let forces = if r[3] == 1. { &one } else { &two };
            let mut nodes = forces.iter().flat_map(|m| &m.force);
            let what = format!("case {case} step {step} force on node {}", r[4]);
            close3(*nodes.nth(r[4] as usize).unwrap(), &r[5..8], &what);
            checked += 1;
        }
        for r in mine.iter().filter(|r| r[0] == 14. && r[2] == step as f64) {
            let (f, t) = rec.loads[r[3] as usize][0];
            let what = format!("case {case} step {step} load stage {}", r[3]);
            close3(f, &r[4..7], &what);
            close3(t, &r[7..10], &what);
            if r[3] as usize + 1 == rec.loads.len() {
                assert_eq!(sys.body_load(0), Some((f, t)));
            }
            checked += 1;
        }
    }
    // Rows 26: the mesh markers after the exchange that follows the last step.
    if with_meshes && steps <= max_steps {
        meshes.load(&mut sys, steps);
        for r in mine.iter().filter(|r| r[0] == 26.) {
            let i = r[2] as usize;
            let what = format!("case {case} last mesh marker {i}");
            close3(sys.state().position[i], &r[3..6], &what);
            close3(sys.state().velocity[i], &r[6..9], &what);
            checked += 1;
        }
    }
    if steps <= max_steps {
        assert_eq!(checked, mine.len(), "case {case}: rows left unchecked");
    }
    if case == 18. {
        // PrintTimeSteps: the computed step sizes of every step after the first, from the rows 20.
        let mut lines = vec!["index,".to_string() + &TIME_STEPS.join(",")];
        for (i, r) in (mine.iter().filter(|r| r[0] == 20.))
            .take(steps - 1)
            .enumerate()
        {
            let [c, a, h] = [r[3], r[4], r[5]].map(stream);
            lines.push(format!("{i},{h},{c},{a}"));
        }
        assert_eq!(
            sys.step_log().time_steps_text().unwrap().trim_end(),
            lines.join("\n")
        );
        assert_eq!(sys.step_log().stats("time_step").call_count, steps - 1);
    }
    checked
}

fn fea_case(case: f64) {
    let all = replay::rows(include_str!("sph-fea-run.csv"));
    let n = replay_case(&all, case, usize::MAX);
    println!(
        "case {case}: {n} rows, largest relative error {:e}",
        largest()
    );
}

#[test]
fn fea_meshes_rk2_average_directions() {
    fea_case(24.);
}

#[test]
fn fea_meshes_implicit_exact_directions() {
    fea_case(25.);
}

#[test]
fn fea_meshes_own_active_boxes() {
    fea_case(26.);
}

#[test]
fn fea_meshes_default_active_box_cam_clay() {
    fea_case(27.);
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
        let (mut sys, _) = build_with(head, of(16.), of(15.), None, &[], c);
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
    let (sys, _) = build(head, shape, first, None, &[]);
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
    // numActiveParticles and numExtendedParticles: the markers inside the two boxes.
    let inside = |min: Vec3, max: Vec3| {
        let within = |p: &&Vec3| {
            let (a, b) = (**p - min, max - **p);
            [a.x, a.y, a.z, b.x, b.y, b.z].iter().all(|&x| x >= 0.)
        };
        sys.state().position.iter().filter(within).count()
    };
    let active = inside(d[0].active_min, d[0].active_max);
    let extended = inside(d[0].extended_min, d[0].extended_max);
    assert_eq!(sys.active_counts(), (0, 0));
    let mut stepped = sys.clone();
    assert!(stepped.set_free_flow_duration(0.));
    stepped.step(1e-5).unwrap();
    assert!(0 < active && active < extended && extended < sys.state().position.len());
    assert_eq!(stepped.active_counts(), (active, extended));
}

/// The strain rate of the implicit step in a simple shear `v = (g z, 0, 0)`: `g / 2` by the formula
/// of `Strain_Rate`, inside the block to the error of the kernel sum, and proportional to `g`.
#[test]
fn implicit_step_gives_the_strain_rate_of_a_simple_shear() {
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 9.).unwrap();
    let c = Config {
        domain_min: Vec3::splat(-10. * head[5]),
        domain_max: Vec3::splat(10. * head[5]),
        ..config(head)
    };
    let block = |g: f64| {
        let grid = (0..729).map(|k| [k % 9, k / 9 % 9, k / 81].map(|i| (i as f64 - 4.) * c.d0));
        let particles: Vec<_> = grid
            .map(|[x, y, z]| chrono_rs::sph::run::Particle {
                position: Vec3::new(x, y, z),
                velocity: Vec3::new(g * z, 0., 0.),
                density: 1000.,
                pressure: 0.,
                viscosity: 1.,
                tau_diag: Vec3::ZERO,
                tau_off: Vec3::ZERO,
                consolidation_pressure: 0.,
            })
            .collect();
        let mut sys = System::new(c, &particles, &[]).unwrap();
        assert_eq!(sys.strain_state().unwrap(), vec![[0.; 4]; 729]);
        let compiled = {
            let mut sys = sys.clone();
            sys.set_compiled_quirks(true);
            sys.step(1e-6).unwrap();
            sys.strain_state().unwrap()
        };
        assert_eq!(compiled, vec![[0.; 4]; 729]);
        let explicit = Config {
            integrator: Integrator::Euler,
            ..c
        };
        let explicit = System::new(explicit, &particles, &[]).unwrap();
        assert_eq!(explicit.strain_state(), None);
        let record = sys.step_recorded(1e-6).unwrap();
        for bad in [-1., f64::NAN, f64::INFINITY] {
            assert_eq!(sys.step_text(&record, bad, [0.; 3]), None);
            assert_eq!(sys.step_text(&record, 1., [0., bad, 0.]), None);
        }
        sys.strain_state().unwrap()
    };
    let (one, two) = (block(2.), block(4.));
    // The middle particle, 4 spacings from each side, with a support of 2 h.
    assert!((one[364][0] - 1.).abs() < 0.05, "{}", one[364][0]);
    for (a, b) in one.iter().zip(&two) {
        assert!(a[0] > 0. && (b[0] - 2. * a[0]).abs() < 1e-12);
    }
}

/// Refused active domains and steps leave the system unchanged: a negative or non-finite box, an
/// unknown body, an inverted box, a negative free-flow duration, an excluded body marker
/// and a pressure graph missing at least one marker.
#[test]
fn active_domain_rejections_leave_the_system_unchanged() {
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 17.).unwrap();
    let shape = all.iter().find(|r| r[0] == 16. && r[1] == 17.);
    let first = all.iter().find(|r| r[0] == 15. && r[1] == 17.);
    let (mut sys, _) = build(head, shape, first, None, &[]);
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
    for search in [1, 5] {
        let mut c = config(head);
        c.integrator = Integrator::Implicit(Implicit::default());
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

/// The host search is scheduled every five steps. Case 29 activates a wheel box
/// on step 2, case 30 has a full pressure graph with sleeping halo markers,
/// and case 31 has moving cable and shell boxes.
#[test]
fn active_domains_with_implicit_and_cached_search() {
    let all = rows();
    replay_case(&all, 29., usize::MAX);
    replay_case(&all, 30., usize::MAX);
    fea_case(31.);
    let of = |tag: f64| all.iter().find(|r| r[0] == tag && r[1] == 30.);
    let head = of(1.).unwrap();
    for center in [Vec3::ZERO, Vec3::splat(10.)] {
        let (mut s, _) = build(head, of(16.), None, None, &[]);
        s.set_compiled_quirks(false);
        assert!(s.set_active_domain_body(0, center, center));
        assert!(s.set_free_flow_duration(head[9]));
        s.step(head[9]).unwrap();
        let held = s.clone();
        assert_eq!(s.step(head[9]), Err(Error::InvalidInput));
        assert_eq!(s.state(), held.state());
        assert_eq!(s.active_counts(), held.active_counts());
        assert_eq!(s.time(), held.time());
        assert_eq!(s.body_load(0), held.body_load(0));
        assert!(s.set_active_domain_body(0, Vec3::splat(-1.), Vec3::splat(1.)));
        s.step(head[9]).unwrap();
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
    let (mut fluid, _) = build(head, shape, Some(first), Some(&t), &[]);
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
    let (mut s, _) = build(head, None, None, None, &[]);
    assert!(s.set_boundary_method(Boundary::Adami));
    assert!(s.set_boundary_method(Boundary::Holmes));
    s.step(head[9]).unwrap();
    assert!(!s.set_boundary_method(Boundary::Adami));
    assert_eq!(s.config().boundary_method, Boundary::Holmes);
}

#[test]
fn consistent_operators_of_the_fluid_step() {
    let all = rows();
    let n = replay_case(&all, 28., usize::MAX);
    println!("case 28: {n} rows, largest relative error {:e}", largest());
    // The operators change the rates of particles, and act with both flags set only.
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 28.).unwrap();
    let body = |t: f64| all.iter().find(|r| r[0] == t && r[1] == 28.);
    let after = |gradient: bool, laplacian: bool| {
        let (mut s, _) = build(head, body(16.), body(15.), None, &[]);
        assert!(s.set_consistent_discretization(gradient, laplacian));
        s.step(head[9]).unwrap();
        assert!(!s.set_consistent_discretization(false, false));
        assert_eq!(s.config().consistent_gradient, gradient);
        s.state().clone()
    };
    let plain = after(false, false);
    assert!(plain == after(true, false) && plain == after(false, true));
    assert!(plain != after(true, true));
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
    let (mut fluid, _) = build(head, shape, None, None, &[]);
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
    // The first sub-step is the fixed one; every later one asks computeTimeStep.
    let log = fsi.fluid().step_log().stats("time_step");
    assert!(log.call_count >= steps.len() - 1 && log.last_value > 0.);
    let n = probe.num_fluid();
    assert_eq!(
        fsi.fluid().state().position[..n],
        probe.state().position[..n]
    );
}

/// The base of the mesh tests: the tank and the sphere of case 24 without meshes, and the meshes.
fn mesh_scene(rows: &[Vec<f64>]) -> (System, Meshes<'_>, Vec3, f64) {
    let mine: Vec<_> = rows.iter().filter(|r| r[1] == 24.).collect();
    let head = mine.iter().find(|r| r[0] == 1.).unwrap();
    let shape = mine.iter().find(|r| r[0] == 16.).copied();
    let meshes = Meshes::new(&mine, head[9]);
    let sys = build(head, shape, None, None, &[]).0;
    (sys, meshes, vec3(&head[22..25]), head[9])
}

/// `FsiSystem::add_fea_mesh_1d` and `add_fea_mesh_2d` over the SPH fluid: the coupled step gives the
/// markers and node forces of the fluid driven alone, also after the fluid was attached last.
#[test]
fn the_coupling_moves_the_fea_meshes_of_the_fluid() {
    use chrono_rs::fea::contact::{surface::*, ContactNode, NodeKind};
    use chrono_rs::fsi::{FsiSystem, NodeState};
    use chrono_rs::physics::{Body, System as Mbs};
    let rows = replay::rows(include_str!("sph-fea-run.csv"));
    let (fluid, meshes, position, dt) = mesh_scene(&rows);
    let (cable, shell) = (&meshes.surfaces[0], &meshes.surfaces[2]);
    let (
        FeaSurface::Cable {
            nodes: a, segments, ..
        },
        FeaSurface::Shell {
            nodes: b,
            triangles,
            ..
        },
    ) = (cable, shell)
    else {
        panic!("a cable and a shell");
    };
    let table: Vec<ContactNode> = (a.iter().chain(b))
        .map(|&p| ContactNode::new(NodeKind::Xyz, p))
        .collect();
    let surface = |kind| {
        let mut s = ContactSurface::new(kind, None, None);
        for n in &table {
            s.add_node(*n).unwrap();
        }
        s
    };
    let mut one = surface(SurfaceKind::SegmentSet);
    for s in segments {
        one.add_segment(s.nodes, s.owns, 0.).unwrap();
    }
    let mut two = surface(SurfaceKind::Mesh);
    for t in triangles {
        let nodes = t.nodes.map(|n| n + a.len());
        two.add_face(nodes, [None; 3], t.owns_node, t.owns_edge, 0.)
            .unwrap();
    }
    let [cables, shells] = meshes.states(0);
    let (sa, sb) = (&cables[0], &shells[0]);
    let nodes = |s: &FsiMeshState| {
        let n = s.pos.iter().zip(&s.vel).zip(&s.acc);
        let node = |((&pos, &vel), &acc)| NodeState { pos, vel, acc };
        n.map(node).collect::<Vec<_>>()
    };
    let states = [nodes(sa), nodes(sb)].concat();
    let mut mbs = Mbs::new(Vec3::new(0., 0., -9.8));
    mbs.add_body(Body::new(1., position).unwrap());
    let mut fsi = FsiSystem::new(fluid.clone(), &mut mbs, &[0], dt).unwrap();
    fsi.use_node_directions(&mbs, NodeDirections::Average)
        .unwrap();
    // ChFsiSystem rejects EXACT before registration without changing either side.
    assert_eq!(
        fsi.use_node_directions(&mbs, NodeDirections::Exact),
        Err(chrono_rs::fsi::Error::InvalidInput)
    );
    assert_eq!(fsi.interface().node_directions(), NodeDirections::Average);
    assert_eq!(fsi.fluid().node_directions(), NodeDirections::Average);
    assert_eq!(fsi.add_fea_mesh_1d(&mbs, &one), Ok(Some(0)));
    assert_eq!(fsi.add_fea_mesh_2d(&mbs, &two), Ok(Some(0)));
    assert!(fsi.set_nodes(&states));
    fsi.initialize(&mbs).unwrap();
    // The fluid alone.
    let mut alone = fluid.clone();
    alone.add_fea_surface(cable).unwrap();
    alone.add_fea_surface(shell).unwrap();
    assert!(alone.use_node_directions(NodeDirections::Average));
    // A fluid attached after the meshes.
    let mut late = fsi.clone();
    assert!(late.attach_fluid_system(fluid, &mbs));
    assert_eq!(late.fluid().counts(), alone.counts());
    let mut mbs2 = mbs.clone();
    fsi.step(&mut mbs, dt).unwrap();
    late.step(&mut mbs2, dt).unwrap();
    assert!(alone.set_mesh_states(&cables[..1], &shells[..1]));
    alone.step(dt).unwrap();
    let (f1, f2) = alone.mesh_forces();
    assert!(f1[0]
        .force
        .iter()
        .chain(&f2[0].force)
        .all(|f| f.norm() > 1e-3));
    for coupled in [&fsi, &late] {
        assert_eq!(coupled.fluid().mesh_forces(), (f1.clone(), f2.clone()));
        let n = alone.num_fluid();
        assert_eq!(
            coupled.fluid().state().velocity[..n],
            alone.state().velocity[..n]
        );
    }
    // A fluid that has stepped takes no more meshes and keeps its directions.
    assert_eq!(
        fsi.add_fea_mesh_1d(&mbs, &one),
        Err(chrono_rs::fsi::Error::InvalidInput)
    );
    let mode = fsi.use_node_directions(&mbs, NodeDirections::None);
    assert_eq!(mode, Err(chrono_rs::fsi::Error::InvalidInput));
}

/// Refused mesh input leaves the system unchanged, and the patterns of `SetBcePattern1D` and
/// `SetBcePattern2D` are those of the marker generators.
#[test]
fn refused_mesh_input_leaves_the_system_unchanged() {
    let rows = replay::rows(include_str!("sph-fea-run.csv"));
    let (mut sys, meshes, _, dt) = mesh_scene(&rows);
    for s in &meshes.surfaces {
        sys.add_fea_surface(s).unwrap();
    }
    let before = sys.clone();
    let [one, two] = meshes.states(0);
    let mut zero = one.clone();
    zero[0].pos = vec![Vec3::ZERO; 3];
    let mut nan = two.clone();
    nan[1].vel[0].x = f64::NAN;
    let mut short = one.clone();
    short[1].acc.pop();
    assert!(!sys.set_mesh_states(&one[1..], &two));
    assert!(!sys.set_mesh_states(&zero, &two));
    assert!(!sys.set_mesh_states(&one, &nan));
    assert!(!sys.set_mesh_states(&short, &two));
    assert!(!sys.use_node_directions(NodeDirections::Exact));
    assert!(!sys.set_active_domain_mesh_1d(2, Vec3::ZERO, Vec3::ZERO));
    assert!(!sys.set_active_domain_mesh_2d(0, Vec3::ZERO, Vec3::splat(-1.)));
    assert!(!sys.add_boundary(&[Vec3::splat(f64::NAN)], Frame::IDENTITY));
    let mut bad = meshes.surfaces[0].clone();
    if let FeaSurface::Cable { nodes, .. } = &mut bad {
        nodes.pop();
    }
    assert_eq!(sys.add_fea_surface(&bad), None);
    assert_eq!(sys, before);
    // A box 1 m away from the nodes leaves the markers of the mesh out of the step.
    assert!(sys.set_active_domain_mesh_1d(0, Vec3::splat(1.), Vec3::splat(1.)));
    let state = sys.state().clone();
    assert_eq!(sys.step(dt), Err(Error::InvalidInput));
    assert_eq!(sys.state(), &state);
    sys = before;
    sys.step(dt).unwrap();
    let stepped = sys.clone();
    assert!(!sys.add_boundary(&[Vec3::ZERO], Frame::IDENTITY));
    assert_eq!(sys.add_fea_surface(&meshes.surfaces[0]), None);
    assert!(!sys.use_node_directions(NodeDirections::None));
    assert_eq!(sys, stepped);
}

/// `ChFsiSystemSPH::AddRigidBody` with explicit markers in a frame: the body with the same markers in
/// its own axes, whose steps are those of the compiled cases.
#[test]
fn a_body_with_explicit_markers_takes_their_frame() {
    let rows = replay::rows(include_str!("sph-fea-run.csv"));
    let (scene, _, position, dt) = mesh_scene(&rows);
    let turned = |x: f64, y: f64, z: f64| Quat::new(1., x, y, z).normalized();
    let state = BodyState {
        position,
        orientation: turned(0.2, -0.1, 0.4),
        velocity: Vec3::new(0.1, 0.2, -0.3),
        acceleration: Vec3::ZERO,
        angular_velocity: Vec3::new(1., -2., 0.5),
        angular_acceleration: Vec3::ZERO,
    };
    let frame = Frame::new(Vec3::new(0.02, -0.03, 0.01), turned(-0.3, 0.5, 0.1));
    let points: Vec<Vec3> = (0..8)
        .map(|i| Vec3::new(f64::from(i % 2), f64::from(i / 2 % 2), f64::from(i / 4)) * 0.02)
        .collect();
    let local: Vec<Vec3> = points.iter().map(|&p| frame.transform_point(p)).collect();
    let (mut a, mut b) = (scene.clone(), scene.clone());
    let id = a.add_body(&local, state).unwrap();
    assert_eq!(b.add_rigid_body(&points, frame, state), Some(id));
    assert_eq!(b.num_body_markers(id), Some(8));
    let first = b.state().position.len() - 8;
    for (i, &p) in points.iter().enumerate() {
        let q = state
            .orientation
            .rotate(frame.rotation.rotate(p) + frame.position);
        assert!((b.state().position[first + i] - (position + q)).norm() < 1e-15);
    }
    a.step(dt).unwrap();
    b.step(dt).unwrap();
    assert_eq!(a, b);
    assert!(b.body_load(id).unwrap().0.norm() > 1e-3);
    // Refused, unchanged: after a step, without markers, and a frame that is not finite.
    assert_eq!(b.add_rigid_body(&points, frame, state), None);
    assert_eq!(a, b);
    let mut c = scene.clone();
    let nan = Frame::new(Vec3::splat(f64::NAN), Quat::IDENTITY);
    assert_eq!(c.add_rigid_body(&[], frame, state), None);
    assert_eq!(c.add_rigid_body(&points, nan, state), None);
    assert_eq!(c, scene);
}

/// `SetBcePattern1D` and `SetBcePattern2D` for the meshes of a coupling.
#[test]
fn a_coupled_mesh_takes_the_patterns_of_the_fluid() {
    use chrono_rs::fea::contact::{surface::*, ContactNode, NodeKind};
    use chrono_rs::fsi::{FsiMesh1D, FsiMesh2D};
    let rows = replay::rows(include_str!("sph-fea-run.csv"));
    let (fluid, _, _, _) = mesh_scene(&rows);
    let surface = |kind| {
        let mut s = ContactSurface::new(kind, None, None);
        for p in [Vec3::ZERO, Vec3::X * 0.04, Vec3::Y * 0.04] {
            s.add_node(ContactNode::new(NodeKind::Xyz, p)).unwrap();
        }
        s
    };
    let mut one = surface(SurfaceKind::SegmentSet);
    one.add_segment([0, 1], [true; 2], 0.).unwrap();
    let mut two = surface(SurfaceKind::Mesh);
    two.add_face([0, 1, 2], [None; 3], [true; 3], [true; 3], 0.)
        .unwrap();
    let (one, two) = (FsiMesh1D::segments(&one), FsiMesh2D::triangles(&two));
    let count = |cable, shell| {
        let mut s = fluid.clone();
        let (c, r) = cable;
        s.set_bce_pattern_1d(c, r);
        let (p, r) = shell;
        s.set_bce_pattern_2d(p, r);
        s.add_segments(&one).unwrap();
        let first = s.counts().meshes;
        s.add_triangles(&two).unwrap();
        (first, s.counts().meshes - first)
    };
    // Two cross sections of 3 x 3 or 5 markers; three nodes in three layers, or two without the mid-surface.
    let full = (CablePattern::Full, ShellPattern::Centered);
    assert_eq!(count((full.0, false), (full.1, false)), (18, 9));
    assert_eq!(count((CablePattern::Star, false), (full.1, true)), (10, 6));
    assert_eq!(
        count((CablePattern::Star, true), (ShellPattern::Outward, false)),
        (8, 9)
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
/// six zipped marker arrays. The compiled quirks give the same reset; they advance the indices less, so
/// the particles that did not move can stand on destination grid points.
#[test]
fn five_patch_moves_keep_the_mass_and_reset_the_moved_particles() {
    let all = rows();
    let head = all.iter().find(|r| r[0] == 1. && r[1] == 6.).unwrap();
    let c = config(head);
    let expected_state = |pos: Vec3| {
        let weight = c.rho0 * c.gravity.z.abs();
        let pressure = (weight * (head[18] - pos.z) + c.base_pressure).max(weight * c.d0 / 4.);
        let pc = 1.01 * pressure;
        let g = c.granular;
        let sv =
            g.mcc_v_lambda - g.mcc_lambda * (pc / 1000.).ln() + g.mcc_kappa * (pc / pressure).ln();
        [pc, 0., sv]
    };
    for quirks in [false, true] {
        let mut t = patch(head, &c);
        t.set_compiled_quirks(quirks);
        let (mut sys, _) = build(head, None, None, Some(&t), &[]);
        let (nf, mass, s) = (sys.num_fluid(), sys.marker_mass(), head[5]);
        let mut shifted = sys.clone();
        assert!(shifted.shift_particles(-s * Vec3::Z));
        for i in 0..nf {
            let a = shifted.state();
            close3(
                a.pc_ev_sv[i],
                &expected_state(a.position[i]),
                "shifted Cam-Clay state",
            );
        }
        // The grid points of the 0.2 x 0.1 x 0.08 m block at 0.01 m, without the wheel of the case.
        let points = [19, 20, 21].map(|k| (head[k] / s).round() as usize + 1);
        assert_eq!((nf, mass), (points.iter().product(), head[14]));
        for mv in 0..5 {
            let rear = t.patch().rear_box;
            let source: Vec<Vec3> = (0..nf)
                .filter(|&i| {
                    let p = sys.state().position[i];
                    [
                        (p.x, rear.min.x, rear.max.x),
                        (p.y, rear.min.y, rear.max.y),
                        (p.z, rear.min.z, rear.max.z),
                    ]
                    .iter()
                    .all(|&(x, lo, hi)| x >= lo && x <= hi)
                })
                .map(|i| sys.state().pc_ev_sv[i])
                .collect();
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
            // The relocator puts the moved particles first.
            assert!(!source.is_empty(), "move {mv}");
            for i in 0..source.len() {
                assert!(on_dest(a.position[i]), "move {mv} particle {i}");
                assert_eq!(a.velocity[i], Vec3::ZERO, "move {mv} particle {i}");
                assert_eq!(a.rho_pres_mu[i][..3], [head[16], 0., head[17]]);
                close3(
                    a.pc_ev_sv[i],
                    &expected_state(a.position[i]),
                    "moved Cam-Clay state",
                );
            }
            if mv == 0 {
                // The first move takes particles that never moved: their pcEvSv is the depth state.
                assert!(source.iter().all(|s| s.x > 0.));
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

/// GetFreeSurfaceFlags and FindParticlesInBox of case 17: the flags are the test of the kernel in the last
/// force evaluation for the active particles, and zero for boundary markers and for the halo of the
/// active box, whose neighborhood is cut. Both follow a particle that the relocator moves.
#[test]
fn free_surface_flags_skip_the_halo_and_follow_a_moved_particle() {
    let all = rows();
    let of = |tag: f64| all.iter().find(|r| r[0] == tag && r[1] == 17.);
    let start = || build(of(1.).unwrap(), of(16.), of(15.), None, &[]).0;
    let mut sys = start();
    let none = |s: &System| s.free_surface_flags(MarkerGroup::All).iter().all(|f| !f);
    assert!(none(&sys));
    let dt = 1e-4;
    sys.step(dt).unwrap();
    let n = sys.num_fluid();
    let flags = sys.free_surface_flags(MarkerGroup::All);
    assert_eq!(flags.len(), sys.state().position.len());
    assert!(!flags[n..].contains(&true));
    assert_eq!(flags[..n], sys.free_surface_flags(MarkerGroup::Fluid));
    // The top layer is flagged where no marker of the sphere completes the kernel support.
    let top = (sys.state().position[..n].iter()).fold(f64::MIN, |t, p| t.max(p.z));
    let d0 = sys.config().d0;
    let place = |i: usize| sys.state().position[i];
    assert!((0..n).any(|i| flags[i] && place(i).z > top - 0.5 * d0));
    // So are particles in the gap between the grid and the markers of the sphere, and no others.
    let center = Vec3::new(0., 0., 0.25);
    let near = |p: Vec3| (p - center).norm() < 0.12 + 1.5 * d0;
    assert!((0..n).any(|i| flags[i] && near(place(i))));
    assert!((0..n).all(|i| !flags[i] || near(place(i)) || place(i).z > top - 0.5 * d0));
    // The particles that sleep in the extended box have a cut neighborhood, but no flag.
    for _ in 0..3 {
        sys.step(dt).unwrap();
    }
    let domain = &sys.active_domains().unwrap()[0];
    let inside = |p: Vec3| {
        let (lo, hi) = (domain.active_min, domain.active_max);
        p.x >= lo.x && p.y >= lo.y && p.z >= lo.z && p.x <= hi.x && p.y <= hi.y && p.z <= hi.z
    };
    let flags = sys.free_surface_flags(MarkerGroup::Fluid);
    let asleep: Vec<usize> = (0..n)
        .filter(|&i| !inside(sys.state().position[i]))
        .collect();
    assert!(!asleep.is_empty() && asleep.len() < n);
    assert!(asleep.iter().all(|&i| !flags[i]));
    // A particle of the group in a box; moving it brings it to the front with its flag.
    let mut moved = start();
    moved.step(dt).unwrap();
    let flags = moved.free_surface_flags(MarkerGroup::Fluid);
    let accelerations = moved.accelerations(MarkerGroup::Fluid);
    let i = flags.iter().rposition(|f| *f).unwrap();
    let at = moved.state().position[i];
    let small = Frame::new(at, Quat::IDENTITY);
    let find =
        |s: &System, f| s.find_particles_in_box(MarkerGroup::Fluid, f, Vec3::splat(0.1 * d0));
    assert_eq!(find(&moved, small), Some(vec![i]));
    let half = Vec3::splat(0.05 * d0);
    let goal = chrono_rs::geometry::IntAabb {
        min: [40, 0, 0],
        max: [40, 0, 0],
    };
    let mut compiled = moved.clone();
    for (s, quirks) in [(&mut moved, false), (&mut compiled, true)] {
        assert_eq!(
            s.move_particles(at - half, at + half, goal, d0, quirks),
            Some(1)
        );
        let there = Frame::new(Vec3::new(40. * d0, 0., 0.), Quat::IDENTITY);
        assert_eq!(find(s, there), Some(vec![0]));
    }
    assert!(moved.free_surface_flags(MarkerGroup::Fluid)[0]);
    assert_eq!(moved.accelerations(MarkerGroup::Fluid)[0], accelerations[i]);
    // The C++ keeps the results of the last evaluation in the old order.
    assert_eq!(compiled.free_surface_flags(MarkerGroup::Fluid), flags);
    assert_eq!(compiled.accelerations(MarkerGroup::Fluid), accelerations);
}
