//! Bodies on stiff bushings that land on a floor with NSC contact, replayed against ChSolverADMM, the contact solver of Chrono
//! that keeps the stiffness and damping blocks of the bushings in the system matrix. Scenes and row layout: see
//! src/tests/rust/bushing-contact.sh.
use chrono_rs::{
    coupled::Couplings,
    geometry::Cuboid,
    joints::{Joint, Mode, Solver},
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, Nsc, StepFailure, System},
    shaft::checkpoint::Train,
    solver::{Apgd, ChronoPsor, PJacobi, SolveError},
    wheeled::SuspensionSpec,
};

const DT: f64 = 1e-3;
/// A resting ball has a gap of rounding size. The envelope keeps its contact row active on both sides of zero.
const ENVELOPE: f64 = 0.005;

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    bodies: Vec<usize>,
    balls: Vec<usize>,
}

fn world(friction: f64, solver: Solver) -> System {
    let mut world = System::new(Vec3::Z * -9.81);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution: 0.,
        bounce_threshold: 0.,
        recovery: 1.,
        max_recovery_speed: 0.6,
    })));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        record_violation: false,
    }));
    // One sweep moves a contact by the mean of its three effective masses. A wheel on a suspension has unequal ones, so the
    // sweeps need a relaxation below one. The stopping test sees closing normals only: use a fixed budget.
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 1500,
        omega: 0.5,
        ..ChronoPsor::default()
    }));
    assert!(world.set_jacobi_settings(PJacobi {
        max_iterations: 4096,
        tolerance: 1e-11,
        ..PJacobi::default()
    }));
    assert!(world.set_apgd_settings(Apgd {
        max_iterations: 4096,
        tolerance: 1e-11,
        ..Apgd::default()
    }));
    world.joint_solver = solver;
    world
}

fn floor(world: &mut System, top: f64) -> usize {
    let mut body = Body::new(1., Vec3::Z * (top - 0.5)).unwrap();
    body.fixed = true;
    body.collision_envelope = ENVELOPE;
    body.cuboid = Some(Cuboid::new(Vec3::new(40., 40., 1.)).unwrap());
    world.add_body(body)
}

/// The table of three feet of cases 0 and 1.
fn table(friction: f64, solver: Solver) -> Scene {
    let mut world = world(friction, solver);
    floor(&mut world, 0.);
    let mut top = Body::new(40., Vec3::new(0.1, -0.05, 0.402)).unwrap();
    top.inertia = Vec3::new(1.2, 1.7, 2.6);
    top.orientation = Quat::from_axis_angle(Vec3::Z, 0.3);
    top.velocity = Vec3::new(0.6, -0.2, -0.3);
    top.angular_velocity = Vec3::new(0.1, -0.2, 0.8);
    let shape = top.clone();
    let mut bodies = vec![world.add_body(top)];
    let offsets = [
        Vec3::new(0.4, 0.05, -0.3),
        Vec3::new(-0.3, 0.3, -0.3),
        Vec3::new(-0.25, -0.35, -0.3),
    ];
    for (k, offset) in offsets.into_iter().enumerate() {
        let arm = shape.orientation.rotate(offset);
        let mut foot = Body::new(2., shape.position + arm).unwrap();
        foot.inertia = Vec3::new(0.008, 0.009, 0.01);
        foot.orientation = shape.orientation;
        foot.velocity = shape.velocity + shape.angular_velocity.cross(arm);
        foot.angular_velocity = shape.angular_velocity;
        foot.radius = 0.1;
        foot.collision_envelope = ENVELOPE;
        let id = world.add_body(foot);
        bodies.push(id);
        let mount = Frame::new(
            shape.point_to_world(offset + Vec3::new(0.02, -0.01, 0.12)),
            shape.orientation
                * Quat::from_axis_angle(Vec3::X, 0.2 * k as f64)
                * Quat::from_axis_angle(Vec3::Y, 0.1),
        );
        let (mut stiffness, mut damping) = ([[0.; 6]; 6], [[0.; 6]; 6]);
        for i in 0..3 {
            stiffness[i][i] = (3 + i + k) as f64 * 1e7;
            damping[i][i] = 2e4;
            stiffness[i + 3][i + 3] = (2 + i) as f64 * 1e4;
            damping[i + 3][i + 3] = 60.;
        }
        if k == 1 {
            (stiffness[0][4], stiffness[4][0], damping[1][3]) = (2e5, -1e5, 40.);
        }
        let bushing =
            Bushing::new(bodies[0], id, mount, stiffness, damping, world.bodies()).unwrap();
        world.add_bushing(bushing).unwrap();
    }
    let balls = bodies[1..].to_vec();
    Scene {
        world,
        train: Train::default(),
        links: Couplings::default(),
        bodies,
        balls,
    }
}

/// The bushed front axle of case 2.
fn axle(top: f64, solver: Solver) -> Scene {
    let file = format!(
        "{}/../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let spec = SuspensionSpec::from_json(&std::fs::read_to_string(file).unwrap()).unwrap();
    let mut world = world(0.8, solver);
    let ground = floor(&mut world, top);
    let mut chassis = Body::new(1200., Vec3::Z).unwrap();
    chassis.inertia = Vec3::new(400., 900., 1000.);
    let chassis = world.add_body(chassis);
    let guide = Joint::prismatic(chassis, ground, Vec3::Z, Vec3::Z, world.bodies()).unwrap();
    world.joints.push(guide);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            chassis,
            Vec3::new(1.3, 0., 0.05),
            [4., -6.],
            None,
        )
        .unwrap();
    let balls = axle.spindles().to_vec();
    for &id in &balls {
        let wheel = world.body_mut(id).unwrap();
        (wheel.radius, wheel.collision_envelope) = (0.47, ENVELOPE);
    }
    Scene {
        world,
        train,
        links,
        bodies: vec![chassis, balls[0], balls[1]],
        balls,
    }
}

/// Two bodies on the plastic bushing of case 3.
fn plastic(solver: Solver) -> Scene {
    let mut world = world(0.5, solver);
    let bodies: Vec<usize> = (0..2)
        .map(|k| {
            let mut body = Body::new([2., 3.][k], Vec3::X * (0.2 * k as f64)).unwrap();
            body.inertia = [Vec3::new(0.01, 0.012, 0.014), Vec3::new(0.02, 0.03, 0.04)][k];
            body.velocity = [Vec3::new(0.4, -0.3, 0.05), Vec3::ZERO][k];
            world.add_body(body)
        })
        .collect();
    let mount = Frame::new(
        Vec3::new(0.1, 0.02, 0.),
        Quat::from_axis_angle(Vec3::Z, 0.4),
    );
    let (mut stiffness, mut damping) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..3 {
        (stiffness[i][i], damping[i][i]) = ([3e7, 2e7, 4e7][i], [100., 200., 150.][i]);
    }
    let mut bushing = Bushing::new(0, 1, mount, stiffness, damping, world.bodies()).unwrap();
    bushing.yield_force = Some(Vec3::new(120., 90., 200.));
    world.add_bushing(bushing).unwrap();
    Scene {
        world,
        train: Train::default(),
        links: Couplings::default(),
        bodies,
        balls: Vec::new(),
    }
}

fn scene(case: usize, top: f64, solver: Solver) -> Scene {
    match case {
        3 => plastic(solver),
        0 => table(0.5, solver),
        1 => table(0., solver),
        _ => axle(top, solver),
    }
}

impl Scene {
    fn step(&mut self) {
        self.links
            .step(&mut self.world, &mut self.train, DT)
            .unwrap();
    }
}

fn rows(case: usize) -> Vec<Vec<f64>> {
    include_str!("bushing-contact.csv")
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|row| row[0] == case as f64)
        .collect()
}

/// Largest position, rotation, velocity, angular velocity and contact force error over the rows of a case.
fn errors(case: usize, solver: Solver) -> [f64; 5] {
    let rows = rows(case);
    let mut scene = scene(case, rows[0][3], solver);
    let mut worst = [0_f64; 5];
    let mut step = 0;
    for row in &rows {
        while step < row[1] as usize {
            scene.step();
            step += 1;
        }
        let v = |at: usize| Vec3::new(row[at], row[at + 1], row[at + 2]);
        for (k, &id) in scene.bodies.iter().enumerate() {
            let at = 4 + 13 * k;
            let body = scene.world.body(id).unwrap();
            let q = Quat::new(row[at + 3], row[at + 4], row[at + 5], row[at + 6]);
            let turn = 2. * (body.orientation * q.conjugate()).vector().norm();
            for (w, e) in worst.iter_mut().zip([
                (body.position - v(at)).norm(),
                turn,
                (body.velocity - v(at + 7)).norm(),
                (body.angular_velocity - v(at + 10)).norm(),
            ]) {
                *w = w.max(e);
            }
        }
        for (k, &id) in scene.balls.iter().enumerate() {
            let force = scene.world.contact_load(id).unwrap().force;
            let error = (force - v(4 + 13 * scene.bodies.len() + 3 * k)).norm();
            worst[4] = worst[4].max(error);
        }
    }
    eprintln!("case {case} {solver:?}: {worst:?}");
    worst
}

// Declared before the comparison: position, rotation, velocity, angular velocity and contact force. ADMM stops at 5e-9 N s,
// which is 5e-6 N per step and 1e-8 m/s for the lightest arm. The errors of 400 steps stay below ten times the limit of the
// velocity projection.
const LIMITS: [f64; 5] = [1e-7, 1e-6, 1e-5, 1e-4, 0.5];

fn follows(case: usize, solver: Solver) {
    for (error, limit) in errors(case, solver).into_iter().zip(LIMITS) {
        assert!(
            error <= limit,
            "case {case} {solver:?}: {error:e} above {limit:e}"
        );
    }
}

#[test]
fn plastic_bushing_follows_chrono() {
    follows(3, Solver::Psor);
    let mut scene = plastic(Solver::Psor);
    for _ in 0..200 {
        scene.step();
    }
    let bushing = scene.world.bushing(0).unwrap();
    assert!(bushing.plastic.norm() > 1e-3, "{:?}", bushing.plastic);
    let force = bushing.response(scene.world.bodies()).unwrap().wrench;
    assert!(force[0].abs() < 120. && force[1].abs() < 90., "{force:?}");
}

#[test]
fn table_with_friction_follows_chrono() {
    follows(0, Solver::BarzilaiBorweinContact);
    follows(0, Solver::ChronoPsor);
}

#[test]
fn table_without_friction_follows_chrono() {
    follows(1, Solver::BarzilaiBorweinContact);
    follows(1, Solver::PJacobi);
    // The default disk solver leaves an overlap of one micrometre at rest.
    let error = errors(1, Solver::Psor);
    assert!(error[0] < 2e-6 && error[1] < 1e-5, "{error:?}");
}

#[test]
fn bushed_axle_on_the_ground_follows_chrono() {
    follows(2, Solver::BarzilaiBorweinContact);
    follows(2, Solver::ChronoPsor);
}

/// The accelerated descent needs a symmetric matrix. Chrono refuses every solver but ADMM and the direct ones for stiff loads.
#[test]
fn accelerated_descent_refuses_contacts_on_stiff_bushings() {
    let mut scene = table(0.5, Solver::Apgd);
    let mut airborne = 0;
    while scene.world.step(DT).is_ok() {
        airborne += 1;
    }
    assert_eq!(airborne, 0, "{airborne}");
    assert_eq!(
        scene.world.step_failure(),
        Some(StepFailure::UnsupportedSolver)
    );
}

/// The default solver uses a friction disk instead of the cone of Chrono, so only the size of the motion compares.
#[test]
fn bushed_axle_completes_with_the_default_solver() {
    let error = errors(2, Solver::Psor);
    assert!(error[0] < 5e-3, "{error:?}");
}

fn bushing(a: usize, b: usize, stiffness: f64, damping: f64, world: &System) -> Bushing {
    let (mut k, mut c) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..3 {
        (k[i][i], c[i][i]) = (stiffness, damping);
    }
    let frame = Frame::new(world.bodies()[b].position, Quat::IDENTITY);
    Bushing::new(a, b, frame, k, c, world.bodies()).unwrap()
}

/// 50 bodies in line on a fixed one: 300 coupled degrees of freedom and no constraint row. The axial motion is a tridiagonal
/// system: (m + dt C + dt² K) v = m v0 + dt f(x0, v0).
#[test]
fn a_long_chain_of_bushings_stays_implicit() {
    const N: usize = 50;
    let (mass, k, c) = (2., 4e7, 3e4);
    let mut world = System::new(Vec3::Z * -9.81);
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    for i in 0..=N {
        let mut body = Body::new(mass, Vec3::Z * -(i as f64)).unwrap();
        body.fixed = i == 0;
        world.add_body(body);
        if i > 0 {
            let link = bushing(i - 1, i, k, c, &world);
            world.add_bushing(link).unwrap();
        }
    }
    let (mut x, mut v) = ([0.; N + 1], [0.; N + 1]);
    for _ in 0..100 {
        // Tension of the link between the bodies i and i + 1.
        let tension = |i: usize| k * (x[i] - x[i + 1]) + c * (v[i] - v[i + 1]);
        let coupling = DT * c + DT * DT * k;
        let (mut diagonal, mut load) = ([0.; N + 1], [0.; N + 1]);
        for i in 1..=N {
            let below = if i < N { tension(i) } else { 0. };
            load[i] = mass * v[i] + DT * (tension(i - 1) - below - mass * 9.81);
            diagonal[i] = mass + coupling * if i < N { 2. } else { 1. };
            if i > 1 {
                let factor = coupling / diagonal[i - 1];
                diagonal[i] -= factor * coupling;
                load[i] += factor * load[i - 1];
            }
        }
        for i in (1..=N).rev() {
            let next = if i < N { coupling * v[i + 1] } else { 0. };
            v[i] = (load[i] + next) / diagonal[i];
            x[i] += DT * v[i];
        }
        world.step(DT).unwrap();
        for i in 1..=N {
            let body = world.body(i).unwrap();
            assert!(
                (body.velocity.z - v[i]).abs() < 1e-6,
                "{} {}",
                body.velocity.z,
                v[i]
            );
            assert!((body.position.z + i as f64 - x[i]).abs() < 1e-7);
        }
    }
    assert!(x[N] < -1e-4, "{}", x[N]);
}

/// 516 joint rows exceed the size of the direct solution. The rows then stay in the iterative solution of the same system.
#[test]
fn many_joints_beside_a_bushing_change_nothing() {
    let run = |pinned: usize| {
        let mut world = System::new(Vec3::Z * -9.81);
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        world.add_body(ground);
        world.add_body(Body::new(3., Vec3::X).unwrap());
        let link = bushing(0, 1, 5e7, 1e4, &world);
        world.add_bushing(link).unwrap();
        for i in 0..pinned {
            let at = Vec3::Y * (1. + i as f64);
            let id = world.add_body(Body::new(1., at).unwrap());
            let joint = Joint::spherical(0, id, at, world.bodies()).unwrap();
            world.joints.push(joint);
        }
        for _ in 0..5 {
            world.step(DT).unwrap();
        }
        let hanging = world.bodies()[2..].iter().map(|b| b.velocity.norm());
        assert!(hanging.fold(0., f64::max) < 1e-9);
        world.body(1).unwrap().position
    };
    assert!((run(172) - run(0)).norm() < 1e-15);
}

const SOLVERS: [Solver; 5] = [
    Solver::Psor,
    Solver::BarzilaiBorwein,
    Solver::BarzilaiBorweinContact,
    Solver::PJacobi,
    Solver::ChronoPsor,
];

/// A post welded to the ground, with a load on a bushing. `gap` is the space between the ball of the post and the floor.
fn post(gap: f64, solver: Solver) -> System {
    let mut world = world(0.5, solver);
    floor(&mut world, 0.);
    let mut body = Body::new(5., Vec3::Z * (0.5 + gap)).unwrap();
    (body.radius, body.collision_envelope) = (0.5, ENVELOPE);
    body.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.7);
    let post = world.add_body(body);
    let load = world.add_body(Body::new(3., Vec3::new(0.3, 0.2, 0.9)).unwrap());
    let weld = Joint::weld(0, post, world.bodies()).unwrap();
    world.joints.push(weld);
    let link = bushing(post, load, 1e6, 1e3, &world);
    world.add_bushing(link).unwrap();
    world
}

/// The weld holds the direction of the contact, so the contact row has no effect on the motion. After the solution of the
/// joints its effective mass is rounding noise of either sign.
#[test]
fn a_contact_on_a_welded_body_stays_without_load() {
    for solver in SOLVERS {
        for gap in [0., 1e-3] {
            let mut world = post(gap, solver);
            for _ in 0..50 {
                world.step(DT).unwrap();
                assert_eq!(world.contact_reports().len(), 1);
                assert!(world.contact_load(1).unwrap().force.norm() < 1e-6);
            }
            let moved = world.body(1).unwrap().position - Vec3::Z * (0.5 + gap);
            assert!(moved.norm() < 1e-9, "{solver:?} {moved:?}");
            // The load hangs on the bushing. The weld carries it.
            assert!(world.body(2).unwrap().velocity.norm() < 0.1);
        }
    }
    // An overlap that the weld does not let go has no solution.
    let mut world = post(-1e-4, Solver::Psor);
    assert!(world.step(DT).is_err());
    assert_eq!(world.step_failure(), Some(StepFailure::ContactNotConverged));
}

/// A stop between two bodies that a weld holds together, beside a bushing.
#[test]
fn a_limit_on_a_welded_body_stays_without_load() {
    for solver in SOLVERS {
        // The two sweeps of Chrono accept their last iterate. The other solvers refuse a stop that the weld keeps violated.
        let sweeps = matches!(solver, Solver::PJacobi | Solver::ChronoPsor);
        for (length, holds) in [(0.5, true), (1., true), (1. + 1e-9, sweeps)] {
            let mut world = System::new(Vec3::Z * -9.81);
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            world.joint_solver = solver;
            let mut base = Body::new(1., Vec3::ZERO).unwrap();
            base.fixed = true;
            world.add_body(base);
            world.add_body(Body::new(2., Vec3::Z).unwrap());
            world.add_body(Body::new(3., Vec3::new(1., 0., 1.)).unwrap());
            let weld = Joint::weld(0, 1, world.bodies()).unwrap();
            world.joints.push(weld);
            world.joints.push(Joint::Distance {
                a: 0,
                b: 1,
                length,
                mode: Mode::MinDistance,
            });
            let link = bushing(1, 2, 1e6, 1e3, &world);
            world.add_bushing(link).unwrap();
            for _ in 0..20 {
                let done = world.step(DT);
                assert_eq!(done.is_ok(), holds, "{solver:?} {length}");
                if !holds {
                    assert_eq!(world.step_failure(), Some(StepFailure::NoSolution));
                    break;
                }
                if length <= 1. {
                    assert_eq!(world.distance_reaction(1), Some(0.));
                }
            }
        }
    }
}

/// A mount with a negative stiffness can make the effective mass of a limit negative. No sweep solves such a row.
#[test]
fn a_limit_on_an_unstable_mount_is_an_error() {
    for solver in SOLVERS {
        let mut world = System::default();
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        world.joint_solver = solver;
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        world.add_body(base);
        world.add_body(Body::new(1., Vec3::X).unwrap());
        let link = bushing(0, 1, -5e6, 0., &world);
        world.add_bushing(link).unwrap();
        world.joints.push(Joint::Distance {
            a: 0,
            b: 1,
            length: 1.1,
            mode: Mode::MaxDistance,
        });
        assert!(world.step(DT).is_err());
        let cause = StepFailure::Solver(SolveError::SingularConstraint(0));
        assert_eq!(world.step_failure(), Some(cause), "{solver:?}");
    }
}

/// Numbers in [-1, 1).
fn noise(state: &mut u64) -> f64 {
    *state ^= *state << 13;
    *state ^= *state >> 7;
    *state ^= *state << 17;
    (*state >> 11) as f64 / (1_u64 << 52) as f64 - 1.
}

/// A frame on four bushed balls above the floor, with a hinged arm. A load on a bushing of the arm has a rope and a stop to the
/// ground (joints 1 and 2).
fn random_scene(seed: u64, solver: Solver) -> System {
    let state = &mut (0x9E37_79B9_7F4A_7C15 ^ (seed * 7919));
    let mut n = || noise(state);
    let mut world = world(0.6, solver);
    floor(&mut world, 0.);
    let mut top = Body::new(20., Vec3::Z * 0.6).unwrap();
    top.inertia = Vec3::new(1.2, 1.7, 2.6);
    top.velocity = Vec3::new(n(), n(), n() - 1.);
    top.angular_velocity = Vec3::new(n(), n(), n());
    let speed = top.velocity;
    let top = world.add_body(top);
    for k in 0..4 {
        let at = Vec3::new([0.4, -0.4][k % 2], [0.3, -0.3][k / 2], 0.12 + 0.02 * n());
        let mut foot = Body::new(2. + n(), at).unwrap();
        foot.inertia = Vec3::new(0.01, 0.012, 0.014);
        (foot.radius, foot.collision_envelope, foot.velocity) = (0.1, ENVELOPE, speed);
        let foot = world.add_body(foot);
        let link = bushing(top, foot, 10_f64.powf(5.5 + n()), 1e3, &world);
        world.add_bushing(link).unwrap();
    }
    let arm = world.add_body(Body::new(3., Vec3::Z).unwrap());
    let hinge = Joint::revolute(top, arm, Vec3::Z * 0.8, Vec3::X, world.bodies()).unwrap();
    world.joints.push(hinge);
    let load = world.add_body(Body::new(4., Vec3::new(0., 0.3, 1.2)).unwrap());
    let link = bushing(arm, load, 1e6, 500., &world);
    world.add_bushing(link).unwrap();
    let start = Vec3::new(0., 0.3, 1.7).norm();
    for (mode, length) in [
        (Mode::MaxDistance, 1.1 + 0.02 * n()),
        (Mode::MinDistance, 0.98),
    ] {
        world.joints.push(Joint::Distance {
            a: 0,
            b: load,
            length: length * start,
            mode,
        });
    }
    world
}

/// Bushings, a joint, limits and contacts together: a rope only pulls, a stop and a contact only push, friction stays in its
/// cone, and the solvers with the cone of Chrono agree.
#[test]
fn random_worlds_keep_the_signs_of_limits_and_contacts() {
    let (mut stops, mut touches) = (0, 0);
    for seed in 0..6 {
        let mut reference: Option<Vec3> = None;
        for solver in [
            Solver::Psor,
            Solver::BarzilaiBorweinContact,
            Solver::ChronoPsor,
        ] {
            let mut world = random_scene(seed, solver);
            for step in 0..150 {
                world
                    .step(DT)
                    .unwrap_or_else(|_| panic!("{seed} {step} {:?}", world.step_failure()));
                for r in world.contact_reports() {
                    let normal = r.force.dot(r.hit.contact.normal);
                    let slide = (r.force - r.hit.contact.normal * normal).norm();
                    assert!(normal >= 0. && slide <= 0.6 * normal + 1e-9);
                    touches += usize::from(normal > 0.);
                }
                let [rope, stop] = [1, 2].map(|id| world.distance_reaction(id).unwrap());
                assert!(rope >= 0. && stop <= 0., "{rope} {stop}");
                stops += usize::from(stop < 0.);
            }
            let position = world.body(1).unwrap().position;
            if solver == Solver::BarzilaiBorweinContact {
                reference = Some(position);
            } else if let Some(reference) = reference {
                assert!((position - reference).norm() < 1e-6, "{seed}");
            }
        }
    }
    assert!(stops > 20 && touches > 1000, "{stops} {touches}");
}

/// A step that fails changes no byte of the saved world. A saved world continues with the same bits.
#[test]
fn failed_steps_and_restarts_keep_every_byte() {
    let mut world = random_scene(1, Solver::Psor);
    let mut mount = world.bushing(0).unwrap().clone();
    mount.consistent_damping = true;
    for i in 0..3 {
        for j in 3..6 {
            (mount.stiffness[i][j], mount.stiffness[j][i]) = (0., 0.);
        }
    }
    mount.yield_force = Some(Vec3::new(300., 300., 300.));
    world.add_bushing(mount).unwrap();
    for _ in 0..60 {
        world.step(DT).unwrap();
    }
    let saved = world.checkpoint().unwrap();
    let mut copy = System::from_checkpoint(&saved).unwrap();
    let mut refused = world.clone();
    refused.joint_solver = Solver::Apgd;
    let before = refused.checkpoint();
    assert!(refused.step(DT).is_err());
    assert_eq!(refused.step_failure(), Some(StepFailure::UnsupportedSolver));
    assert_eq!(refused.checkpoint(), before);
    let mut torn = world.clone();
    // The recovery speed has a limit, so the two rods must ask for opposite signs.
    for length in [0.1, 2.] {
        torn.joints.push(Joint::Distance {
            a: 6,
            b: 7,
            length,
            mode: Mode::Rod,
        });
    }
    let before = torn.checkpoint();
    assert!(torn.step(DT).is_err());
    assert_eq!(torn.checkpoint(), before);
    for _ in 0..60 {
        world.step(DT).unwrap();
        copy.step(DT).unwrap();
    }
    assert_eq!(copy.checkpoint(), world.checkpoint());
    assert!(world.bushing(5).unwrap().plastic.norm() > 0.);
}
