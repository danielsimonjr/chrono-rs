//! `ChSystem::AddMesh`: a mesh in the step of a `physics::System`. The scene of src/tests/rust/fea-mixed-step.sh (a
//! corotational tetrahedron, an ANCF 3423 shell, an ANCF 3833 shell and a Reissner shell in one ChMesh, held to a rigid
//! body by ChLinkNodeFrame, ChLinkNodeSlopeFrame and ChLinkMateFix; ChTimestepperEulerImplicitLinearized with
//! ChSolverSparseLU, 40 steps of 1 ms) with the rigid body as a body of the system.
//!
//! Tolerances, declared before the comparison, those of fea_mixed_step.rs, where the same tables are replayed by the mesh
//! alone: 1e-9 on positions (m), velocities (m/s, rad/s) and reactions (N, N m).
use chrono_rs::{
    ancf_core::{Link, MAX_ACCUMULATORS},
    fea::contact::mesh_surface::{MeshFace, MAX_FACES},
    fea::step::{CorotTetra, Element, Mesh},
    joints::{Joint, Solver},
    loads::HydrodynamicLoad,
    math::{Frame, Quat, Vec3},
    physics::{Body, Error, Item, Nsc, Smc, StepFailure, System, MAX_MESHES},
    shaft::Shaft,
    tdpf::added_mass::{AddedMass, AddedMassFrame},
    tetra::Rayleigh,
    timestepper::{ExplicitMethod, ExplicitStepper, Projection, Type},
};

#[path = "common/csv.rs"]
mod csv;
#[path = "common/fea_mixed.rs"]
mod fea_mixed;
use fea_mixed::{elements, sizes, INERTIA};

const TOLERANCE: f64 = 1e-9;

/// The scene of a table: the system, the mesh and the links in the order of the generator.
fn scene(rows: &[Vec<f64>]) -> (System, usize, Vec<usize>) {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let r = rows.iter().find(|r| r[0] == 1. && r[1] == 0.).unwrap();
    let (x, v) = (&r[4..11], &r[11..17]);
    let q = Quat::new(x[3], x[4], x[5], x[6]);
    let mut body = Body::from_local_inertia(
        1.,
        Frame::new(Vec3::new(x[0], x[1], x[2]), q),
        Vec3::new(INERTIA[0][0], INERTIA[1][1], INERTIA[2][2]),
        Vec3::new(INERTIA[0][1], INERTIA[0][2], INERTIA[1][2]),
    )
    .unwrap();
    body.velocity = Vec3::new(v[0], v[1], v[2]);
    body.angular_velocity = q.rotate(Vec3::new(v[3], v[4], v[5]));
    let body = world.add_body(body);
    let mesh = world.add_mesh(elements(rows, true, false)).unwrap();
    let links = [
        world.node_frame_link(mesh, 4, body, None),
        world.node_frame_link(mesh, 5, body, None),
        world.node_slope_frame_link(mesh, 5, body, None),
        world.node_frame_link(mesh, 8, body, None),
        world.node_slope_frame_link(mesh, 8, body, None),
        world.node_frame_link(mesh, 14, body, None),
    ];
    let ids = links
        .into_iter()
        .map(|l| world.add_mesh_link(mesh, l.unwrap()).unwrap())
        .collect();
    if rows.iter().any(|r| r[0] == 1. && r[1] == 17. && r[3] == 0.) {
        for node in [17, 18] {
            let link = world.mate_fix_link(mesh, node, body).unwrap();
            world.add_mesh_link(mesh, link).unwrap();
        }
    }
    (world, mesh, ids)
}

/// Largest errors of the states and of the link forces over a table, and the number of values.
fn replay(rows: &[Vec<f64>]) -> (f64, f64, usize) {
    let (mut world, mesh, ids) = scene(rows);
    let kinds: Vec<f64> = rows.iter().filter(|r| r[0] == 1.).map(|r| r[2]).collect();
    let (mut state, mut force, mut samples) = (0f64, 0f64, 0);
    for r in rows.iter().filter(|r| r[0] == 2.) {
        world.step(1e-3).unwrap();
        assert!((world.time() - r[2]).abs() < 1e-15);
        let mut k = 3;
        for (id, &kind) in kinds.iter().enumerate() {
            let (np, nv) = sizes(kind);
            let (x, v) = if id == 0 {
                let f = world.reference_moving_frame(0).unwrap();
                let (p, q) = (f.frame.position, f.frame.rotation);
                let b = &world.bodies()[0];
                let w = q.conjugate().rotate(b.angular_velocity);
                (
                    vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z],
                    vec![b.velocity.x, b.velocity.y, b.velocity.z, w.x, w.y, w.z],
                )
            } else {
                let (x, v) = world.mesh(mesh).unwrap().node(id).unwrap();
                (x.to_vec(), v.to_vec())
            };
            for (a, e) in x.iter().chain(&v).zip(&r[k..k + np + nv]) {
                state = state.max((a - e).abs());
                samples += 1;
            }
            k += np + nv;
        }
        // The table holds the reactions on the node; a slope link gives a torque, which the mesh replay covers.
        for (n, &id) in ids.iter().enumerate() {
            let got = world.mesh_link_reaction(id).unwrap();
            if ![2, 4].contains(&n) {
                for (a, e) in got.iter().zip(&r[k..k + 3]) {
                    force = force.max((a - e).abs());
                    samples += 1;
                }
            }
            k += 3;
        }
        assert_eq!(k, r.len());
    }
    (state, force, samples)
}

#[test]
fn a_mesh_on_a_body_of_the_system_matches_chrono() {
    for (name, table) in [
        ("links", include_str!("fea-mixed-step.csv")),
        ("mates", include_str!("fea-mixed-mate.csv")),
    ] {
        let (state, force, samples) = replay(&csv::rows(table));
        println!("{name}: {samples} samples, largest state error {state:e}, force error {force:e}");
        assert!(state < TOLERANCE, "{name}: state error {state:e}");
        assert!(force < TOLERANCE, "{name}: force error {force:e}");
    }
}

/// One free tetrahedron (side 0.5 m) at the height `z` and its mass.
fn tetra(z: f64) -> (Mesh, f64) {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let nodes = [
        Vec3::new(0., 0., z),
        Vec3::new(0.5, 0., z),
        Vec3::new(0., 0.5, z),
        Vec3::new(0., 0., z + 0.5),
    ];
    for p in nodes {
        mesh.add_node(&[p.x, p.y, p.z], &[0.; 3], false).unwrap();
    }
    let damping = Rayleigh {
        alpha: 0.,
        beta: 0.001,
    };
    let element = CorotTetra::new(nodes, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[0, 1, 2, 3], Element::Tetra(Box::new(element)))
        .unwrap();
    (mesh, 1000. * 0.125 / 6.)
}

/// The gravity of the system moves a free mesh by g t; without automatic gravity it stays. A mesh that no link holds leaves
/// the bodies as they are without it.
#[test]
fn gravity_of_the_system_acts_on_a_mesh_unless_it_is_off() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    let ball = world.add_body(Body::new(2., Vec3::new(5., 0., 0.)).unwrap());
    let falls = world.add_mesh(tetra(0.).0).unwrap();
    let rests = world.add_mesh(tetra(3.).0).unwrap();
    assert_eq!(world.mesh_automatic_gravity(rests), Some(true));
    assert!(world.set_mesh_automatic_gravity(rests, false));
    for _ in 0..10 {
        world.step(1e-3).unwrap();
    }
    for node in 0..4 {
        let speed = |mesh| world.mesh(mesh).unwrap().node(node).unwrap().1.to_vec();
        for (mesh, v) in [(falls, -0.1), (rests, 0.)] {
            for (got, expected) in speed(mesh).iter().zip([0., 0., v]) {
                // Measured: 1.4e-16 at most.
                assert!((got - expected).abs() < 1e-14, "{mesh} {got} {expected}");
            }
        }
    }
    assert!((world.bodies()[ball].velocity.z + 0.1).abs() < 1e-14);
    assert_eq!(world.mesh(falls).unwrap().time(), world.time());
}

/// Without gravity a body and a mesh on it exchange momentum only: the sum stays.
#[test]
fn a_link_exchanges_momentum_between_the_mesh_and_the_body() {
    let mut world = System::new(Vec3::ZERO);
    let mut b = Body::new(3., Vec3::new(0., 0., -0.5)).unwrap();
    b.inertia = Vec3::new(0.2, 0.3, 0.4);
    b.velocity = Vec3::new(1., -0.5, 0.25);
    let body = world.add_body(b);
    let (mesh, mass) = tetra(0.);
    let mesh = world.add_mesh(mesh).unwrap();
    for node in 0..3 {
        let link = world.node_frame_link(mesh, node, body, None).unwrap();
        world.add_mesh_link(mesh, link).unwrap();
    }
    for _ in 0..100 {
        world.step(1e-3).unwrap();
    }
    let mut p = world.bodies()[body].velocity * 3.;
    for node in 0..4 {
        let v = world.mesh(mesh).unwrap().node(node).unwrap().1;
        p += Vec3::new(v[0], v[1], v[2]) * (mass / 4.);
    }
    let error = (p - Vec3::new(3., -1.5, 0.75)).norm();
    println!("momentum error {error:e}");
    assert!(error < 1e-12, "{error:e}");
    assert!(world.bodies()[body].velocity.norm() < 1.);
}

/// Joints that repeat each other give the motion of one of them, and a free shaft keeps its speed in the same step.
#[test]
fn a_mesh_steps_beside_redundant_joints_and_shafts() {
    let build = |fixed_twice: bool| {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        let ground = world.add_body(ground);
        let arm = world.add_body(Body::new(2., Vec3::new(0., 0., -1.)).unwrap());
        for _ in 0..if fixed_twice { 2 } else { 1 } {
            let joint = Joint::weld(ground, arm, world.bodies()).unwrap();
            world.joints.push(joint);
        }
        let mesh = world.add_mesh(tetra(0.).0).unwrap();
        for node in 0..3 {
            let link = world.node_frame_link(mesh, node, arm, None).unwrap();
            world.add_mesh_link(mesh, link).unwrap();
        }
        (world, mesh)
    };
    let (mut once, mesh) = build(false);
    let (mut twice, _) = build(true);
    let shaft = Shaft {
        speed: 2.,
        ..Shaft::default()
    };
    once.add_shaft(shaft).unwrap();
    for _ in 0..50 {
        once.step(1e-3).unwrap();
        twice.step(1e-3).unwrap();
    }
    assert!((once.shaft(0).unwrap().angle - 0.1).abs() < 1e-12);
    let mut largest = 0f64;
    for node in 0..4 {
        let x = |w: &System| w.mesh(mesh).unwrap().node(node).unwrap().0.to_vec();
        for (a, b) in x(&once).iter().zip(x(&twice)) {
            largest = largest.max((a - b).abs());
        }
    }
    println!("redundant joints: {largest:e}");
    assert!(largest < 1e-9, "{largest:e}");
}

#[test]
fn rejected_calls_leave_the_system_with_meshes_unchanged() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    assert_eq!((world.mesh_count(), world.remove_all_meshes()), (0, 0));
    assert!(!world.remove_mesh(0) && world.mesh(0).is_none());
    let body = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let first = world.add_mesh(tetra(0.).0).unwrap();
    let second = world.add_mesh(tetra(2.).0).unwrap();
    assert!(world.set_mesh_name(second, "net"));
    assert_eq!(world.search_mesh("net"), Some(second));
    assert_eq!(world.search_mesh("nets"), None);
    let link = world.node_frame_link(first, 1, body, None).unwrap();
    assert_eq!(world.add_mesh_link(first, link), Some(0));
    // The same link again, missing ends, and a slope link on a node without a slope.
    assert_eq!(world.add_mesh_link(first, link), None);
    assert_eq!(world.add_mesh_link(7, link), None);
    let frame = |node, body, w| Link::NodeFrame {
        node,
        body,
        position: [0.; 3],
        rotation: [w, 0., 0., 0.],
    };
    for bad in [frame(9, body, 1.), frame(2, 9, 1.), frame(2, body, 0.5)] {
        assert_eq!(world.add_mesh_link(first, bad), None);
    }
    let mut turning = Mesh::new_mixed([0.; 3]).unwrap();
    let q = [1., 0., 0., 0.];
    turning
        .add_rotation_node([0.; 3], q, [0.; 3], [0.; 3], false)
        .unwrap();
    let turning = world.add_mesh(turning).unwrap();
    let mate = world.mate_fix_link(turning, 0, body).unwrap();
    for end in 0..2 {
        let mut bad = mate;
        if let Link::MateFix {
            rotation1,
            rotation2,
            ..
        } = &mut bad
        {
            [rotation1, rotation2][end][0] = 0.5;
        }
        assert_eq!(world.add_mesh_link(turning, bad), None);
    }
    assert!(world.remove_mesh(turning));
    assert!(world.node_slope_frame_link(first, 1, body, None).is_none());
    assert!(world.mate_fix_link(first, 1, body).is_none());
    assert!(world
        .node_frame_link(first, 1, body, Some(Vec3::new(f64::NAN, 0., 0.)))
        .is_none());
    assert_eq!(world.mesh_link_count(), 1);
    // A linked mesh and a linked body stay.
    assert!(!world.remove_mesh(first) && !world.remove_body(body));
    assert!(world.checkpoint().is_none());

    let state = |w: &System| {
        let mesh = w.mesh(first).unwrap();
        let nodes: Vec<_> = (0..4)
            .map(|i| mesh.node(i).map(|(x, v)| (x.to_vec(), v.to_vec())))
            .collect();
        (nodes, w.bodies()[body].position, w.time(), mesh.time())
    };
    world.step(1e-3).unwrap();
    let before = state(&world);
    for dt in [0., -1., f64::NAN] {
        assert_eq!(world.step(dt), Err(Error::InvalidStep));
    }
    for kind in [Type::Hht, Type::Newmark, Type::RungeKutta] {
        world.set_timestepper_type(kind).unwrap();
        assert_eq!(world.step(1e-3), Err(Error::InvalidEnvironment), "{kind:?}");
    }
    world
        .set_timestepper_type(Type::EulerImplicitLinearized)
        .unwrap();
    // A node without mass that nothing holds makes the step singular.
    let loose = world.mesh_mut(second).unwrap();
    loose.add_node(&[9., 0., 0.], &[0.; 3], false).unwrap();
    assert_eq!(world.step(1e-3), Err(Error::ConstraintFailure));
    assert_eq!(world.step_failure(), Some(StepFailure::SingularSystem));
    assert_eq!(state(&world), before);
    assert!(world.remove_mesh(second));
    assert_eq!((world.mesh_count(), world.mesh_ids()), (1, vec![first]));
    assert_eq!(world.search_mesh("net"), None);
    world.step(1e-3).unwrap();
    assert_eq!(world.remove_all_meshes(), 1);
    while world.mesh_count() < MAX_MESHES {
        world.add_mesh(Mesh::new_mixed([0.; 3]).unwrap()).unwrap();
    }
    assert_eq!(world.add_mesh(Mesh::new_mixed([0.; 3]).unwrap()), None);
}

/// A link closes a gap with the recovery speed of the system, 0.6 m/s as in ChSystem unless it is set, and a mesh that joins
/// late takes the time of the system.
#[test]
fn a_link_closes_a_gap_with_the_recovery_speed() {
    for speed in [None, Some(0.25)] {
        let mut world = System::new(Vec3::ZERO);
        assert!(world.set_max_penetration_recovery_speed(speed));
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        let ground = world.add_body(ground);
        world.step(1e-3).unwrap();
        let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
        let node = mesh.add_node(&[0.; 3], &[0.; 3], false).unwrap();
        mesh.set_node_mass(node, 1., [[0.; 3]; 3]).unwrap();
        let mesh = world.add_mesh(mesh).unwrap();
        let link = world.node_frame_link(mesh, node, ground, Some(Vec3::X * 0.1));
        world.add_mesh_link(mesh, link.unwrap()).unwrap();
        world.step(1e-3).unwrap();
        let mesh = world.mesh(mesh).unwrap();
        let v = mesh.node(node).unwrap().1[0];
        let expected = speed.unwrap_or(0.6);
        assert!((v - expected).abs() < 1e-14, "{v} {expected}");
        assert_eq!(mesh.time(), world.time());
        assert!(world.update(2.));
        world.step(1e-3).unwrap();
        assert_eq!(world.mesh(0).unwrap().time(), 2.001);
    }
}

/// The momentum of an added mass enters the joined system: a mesh that no link holds leaves the body as it moves without it.
#[test]
fn an_added_mass_acts_beside_a_mesh() {
    let run = |mesh: bool| {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        body.velocity = Vec3::new(1., 0., 0.);
        let body = world.add_body(body);
        let own = (0..36).map(|i| f64::from(i % 7 == 0) * 3.).collect();
        let mass = AddedMass::new(&[own], AddedMassFrame::Inertial).unwrap();
        let load = HydrodynamicLoad::new(mass);
        world.add_hydrodynamic_load(&[body], load).unwrap();
        if mesh {
            world.add_mesh(tetra(9.).0).unwrap();
        }
        for _ in 0..5 {
            world.step(1e-2).unwrap();
        }
        world.bodies()[body].velocity
    };
    let (alone, joined) = (run(false), run(true));
    assert!((alone.x - 1.).abs() < 1e-14 && alone.z < -0.1, "{alone:?}");
    assert!((alone - joined).norm() < 1e-13, "{alone:?} {joined:?}");
}

/// A weld holds the direction of a joint limit, so the limit has no response of its own beside the mesh.
#[test]
fn a_limit_that_a_weld_holds_steps_beside_a_mesh() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    let ground = world.add_body(ground);
    let arm = world.add_body(Body::new(2., Vec3::new(0., 0., -1.)).unwrap());
    let weld = Joint::weld(ground, arm, world.bodies()).unwrap();
    let slide = Joint::prismatic(ground, arm, Vec3::ZERO, Vec3::Z, world.bodies());
    let Some(Joint::Prismatic {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        relative,
    }) = slide
    else {
        panic!()
    };
    let limited = Joint::LimitedPrismatic {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        relative,
        min: Some(-1e-6),
        max: Some(1e-6),
    };
    world.joints.extend([weld, limited]);
    world.add_mesh(tetra(9.).0).unwrap();
    for _ in 0..5 {
        let r = world.step(1e-3);
        assert!(r.is_ok(), "{r:?} {:?}", world.step_failure());
    }
    assert!((world.bodies()[arm].position + Vec3::Z).norm() < 1e-9);
}

/// A box on the ground carries a mesh: at rest the contact force is the weight of the box and the mesh. The two solvers are
/// those of Chrono. `Solver::Psor` and `Solver::BarzilaiBorwein` stop such a scene with [StepFailure::ContactNotConverged]
/// after some hundred steps, as they do for a box that carries a body on a stiff bushing.
#[test]
fn a_contact_carries_the_weight_of_a_mesh() {
    for solver in [Solver::ChronoPsor, Solver::PJacobi] {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        assert!(world.set_nsc(Some(Nsc::default())));
        world.joint_solver = solver;
        let half = Vec3::new(5., 5., 0.5);
        let mut ground = Body::cuboid(1., Vec3::new(0., 0., -1.), half).unwrap();
        ground.fixed = true;
        world.add_body(ground);
        let half = Vec3::new(0.5, 0.5, 0.25);
        let carrier = world.add_body(Body::cuboid(4., Vec3::new(0., 0., -0.25), half).unwrap());
        let (mesh, mass) = tetra(0.);
        let mesh = world.add_mesh(mesh).unwrap();
        for node in 0..3 {
            let link = world.node_frame_link(mesh, node, carrier, None).unwrap();
            world.add_mesh_link(mesh, link).unwrap();
        }
        for i in 0..1500 {
            let r = world.step(1e-3);
            assert!(
                r.is_ok(),
                "{solver:?} step {i}: {r:?} {:?}",
                world.step_failure()
            );
        }
        let force = world.contact_load(carrier).unwrap().force.z;
        let weight = 10. * (4. + mass);
        println!("{solver:?}: contact {force}, weight {weight}");
        // Measured: 1.2e-5 of the weight.
        assert!((force - weight).abs() < 1e-4 * weight, "{solver:?} {force}");
    }
}

/// A step refuses a link whose node was cleared, and leaves the system as it was; without its links an empty mesh steps.
#[test]
fn a_cleared_mesh_of_a_system_is_refused_or_steps() {
    let rows = csv::rows(include_str!("fea-mixed-step.csv"));
    let (mut world, mesh, _) = scene(&rows);
    world.step(1e-3).unwrap();
    world.mesh_mut(mesh).unwrap().clear_elements();
    world.mesh_mut(mesh).unwrap().clear_nodes();
    let before = (world.time(), world.bodies()[0].position);
    assert!(world.step(1e-3).is_err());
    assert_eq!(world.step_failure(), Some(StepFailure::Mesh(mesh)));
    assert_eq!((world.time(), world.bodies()[0].position), before);

    let mut world = System::new(Vec3::new(0., 0., -10.));
    let (tetrahedron, _) = tetra(1.);
    let mesh = world.add_mesh(tetrahedron).unwrap();
    let body = Body::new(1., Vec3::ZERO).unwrap();
    let body = world.add_body(body);
    world.mesh_mut(mesh).unwrap().clear_nodes();
    world.step(1e-3).unwrap();
    assert!((world.bodies()[body].velocity.z + 1e-2).abs() < 1e-14);
}

/// Chrono refuses the accelerated descent with a stiffness matrix, and a mesh always has one.
#[test]
fn the_accelerated_descent_refuses_the_contacts_of_a_system_with_a_mesh() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::Apgd;
    for (z, fixed) in [(-1., true), (-0.01, false)] {
        let mut ball = Body::new(1., Vec3::new(0., 0., z)).unwrap();
        (ball.radius, ball.fixed) = (0.5, fixed);
        world.add_body(ball);
    }
    world.step(1e-3).unwrap();
    world.add_mesh(tetra(9.).0).unwrap();
    assert_eq!(world.step(1e-3), Err(Error::ConstraintFailure));
    assert_eq!(world.step_failure(), Some(StepFailure::UnsupportedSolver));
}

/// The Jacobians of stiff penalty contacts join the matrix of the step with a mesh: a mesh that touches nothing leaves the
/// bodies as they move without it.
#[test]
fn stiff_contacts_act_beside_a_mesh() {
    let run = |mesh: bool, stiff: bool| {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        assert!(world.set_smc(Some(Smc::default())));
        world.set_contact_stiff(stiff);
        for (x, z, fixed) in [(0., -1., true), (0.1, -0.02, false)] {
            let mut ball = Body::new(1., Vec3::new(x, 0., z)).unwrap();
            (ball.radius, ball.fixed) = (0.5, fixed);
            ball.velocity.y = 0.5;
            world.add_body(ball);
        }
        if mesh {
            world.add_mesh(tetra(9.).0).unwrap();
        }
        for _ in 0..20 {
            world.step(1e-3).unwrap();
        }
        let ball = &world.bodies()[1];
        [ball.position, ball.velocity, ball.angular_velocity]
    };
    let error = |a: [Vec3; 3], b: [Vec3; 3]| {
        let d = a.iter().zip(b).map(|(a, b)| (*a - b).norm());
        d.fold(0., f64::max)
    };
    let alone = run(false, true);
    let largest = error(run(true, true), alone);
    assert_eq!(largest, 0.);
    assert!(error(run(false, false), alone) > 1e-6);
}

/// A system whose meshes were all removed steps as one that never had a mesh, bit for bit: with every timestepper, and
/// with the accelerated descent on a contact.
#[test]
fn a_system_without_its_mesh_steps_as_before() {
    let step = |mesh: bool, kind: Type, solver: Solver| {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        assert!(world.set_nsc(Some(Nsc::default())));
        world.joint_solver = solver;
        let balls: &[(f64, bool)] = if solver == Solver::Apgd {
            &[(-1., true), (-0.01, false)]
        } else {
            &[(0., false)]
        };
        for &(z, fixed) in balls {
            let mut ball = Body::new(1., Vec3::new(0., 0., z)).unwrap();
            (ball.radius, ball.fixed) = (0.5, fixed);
            ball.velocity.x = 0.3;
            world.add_body(ball);
        }
        if mesh {
            let id = world.add_mesh(tetra(9.).0).unwrap();
            assert!(world.remove_mesh(id));
        }
        world.set_timestepper_type(kind).unwrap();
        for _ in 0..5 {
            world.step(1e-3).unwrap();
        }
        let body = world.bodies().last().unwrap();
        (body.position, body.velocity)
    };
    for (kind, solver) in [
        (Type::EulerImplicitLinearized, Solver::Apgd),
        (Type::EulerImplicitLinearized, Solver::Psor),
        (Type::Hht, Solver::Psor),
        (Type::Newmark, Solver::Psor),
        (Type::RungeKutta, Solver::Psor),
    ] {
        let with = step(true, kind, solver);
        assert_eq!(with, step(false, kind, solver), "{kind:?} {solver:?}");
    }
}

/// The steps and solves of the rigid bodies alone refuse a system with a mesh or a shaft, which they would leave behind,
/// and change nothing.
#[test]
fn the_steps_of_rigid_bodies_refuse_a_mesh_and_a_shaft() {
    let mut plain = System::new(Vec3::new(0., 0., -10.));
    plain.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let stepper = ExplicitStepper {
        method: ExplicitMethod::EulerII,
        penalty: None,
    };
    let mut with_mesh = plain.clone();
    with_mesh.add_mesh(tetra(3.).0).unwrap();
    let mut with_shaft = plain.clone();
    with_shaft.add_shaft(Shaft::default()).unwrap();
    assert!(plain.state_solve_correction(&[0.; 6], 1.).is_ok());
    assert!(plain.constraint_jacobian_matrix().is_ok());
    plain.step_explicit(1e-3, stepper).unwrap();
    for (name, world) in [("mesh", &mut with_mesh), ("shaft", &mut with_shaft)] {
        let before = world.bodies()[0].velocity;
        assert!(
            world.state_solve_correction(&[0.; 6], 1.).is_err(),
            "{name}"
        );
        assert!(world.constraint_jacobian_matrix().is_err(), "{name}");
        assert!(world.step_explicit(1e-3, stepper).is_err(), "{name}");
        let projected = world.step_projected(1e-3, stepper, Projection::default());
        assert!(projected.is_err(), "{name}");
        assert_eq!(
            (world.time(), world.bodies()[0].velocity),
            (0., before),
            "{name}"
        );
    }
}

/// `ChAssembly::ForceToRest` stops the nodes of the meshes with the bodies: speeds and accelerations zero, positions kept.
#[test]
fn force_to_rest_stops_the_meshes() {
    let rows = csv::rows(include_str!("fea-mixed-step.csv"));
    let (mut world, mesh, _) = scene(&rows);
    world.step(1e-3).unwrap();
    let nodes = |w: &System| -> Vec<_> {
        let m = w.mesh(mesh).unwrap();
        let node = |i| {
            let (x, v) = m.node(i).unwrap();
            (x.to_vec(), v.to_vec(), m.node_acceleration(i).unwrap())
        };
        (0..m.node_count()).map(node).collect()
    };
    let before = nodes(&world);
    world.force_to_rest_all();
    for ((x, v, a), (old, speed, acceleration)) in nodes(&world).iter().zip(&before) {
        assert_eq!(x, old);
        assert!(v.iter().chain(a).all(|&c| c == 0.));
        assert_eq!((v.len(), a.len()), (speed.len(), acceleration.len()));
    }
    let moved = |(_, v, a): &(Vec<f64>, Vec<f64>, Vec<f64>)| v.iter().chain(a).any(|&c| c != 0.);
    assert!(before.iter().any(moved));
}

/// The links between mesh nodes and bodies are links of the system: they are in its list, its counts, its search and its
/// removal functions (ChAssembly keeps them in `linklist`). A mesh without its link leaves the body alone.
#[test]
fn mesh_links_are_links_of_the_system() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    let body = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let held = |world: &System| (world.link_count(), world.mesh_link_count(), world.links());
    let mesh = world.add_mesh(tetra(0.).0).unwrap();
    assert!(world.set_mesh_automatic_gravity(mesh, false));
    let link = |world: &mut System, node| {
        let link = world.node_frame_link(mesh, node, body, None).unwrap();
        world.add_mesh_link(mesh, link).unwrap()
    };
    let first = link(&mut world, 0);
    let other = world.add_body(Body::new(1., Vec3::new(5., 0., 0.)).unwrap());
    let weld = Joint::weld(body, other, world.bodies()).unwrap();
    world.joints.push(weld);
    let second = link(&mut world, 1);
    let order = vec![
        Item::MeshLink(first),
        Item::Joint(0),
        Item::MeshLink(second),
    ];
    assert_eq!(held(&world), (3, 2, order));
    assert!(world.remove(Item::Joint(0)));
    assert!(world.set_item_name(Item::MeshLink(second), "hook"));
    assert_eq!(world.search_link("hook"), Some(Item::MeshLink(second)));
    assert!(world.show_hierarchy(0).contains("hook [MeshLink]"));
    world.step(1e-3).unwrap();
    // The mesh slows the body down.
    assert!(world.bodies()[body].velocity.z > -0.99e-2);
    assert!(world.is_updated() && !world.remove_mesh(mesh));
    assert!(world.remove_mesh_link(first) && !world.is_updated());
    assert!(!world.remove(Item::MeshLink(first)) && !world.contains(Item::MeshLink(first)));
    assert!(world.mesh_link(first).is_none() && world.mesh_link_reaction(first).is_none());
    assert_eq!(held(&world), (1, 1, vec![Item::MeshLink(second)]));
    world.step(1e-3).unwrap();
    assert!(world.remove_all_links());
    assert_eq!(held(&world), (0, 0, vec![]));
    let before = world.bodies()[body].velocity.z;
    world.step(1e-3).unwrap();
    assert!((world.bodies()[body].velocity.z - before + 1e-2).abs() < 1e-14);
    // The indices of removed links stay reserved until all meshes go, and then a new link has no old name.
    assert_eq!(link(&mut world, 2), 2);
    assert_eq!(world.remove_all_meshes(), 1);
    assert_eq!(held(&world), (0, 0, vec![]));
    let mesh = world.add_mesh(tetra(0.).0).unwrap();
    for node in 0..2 {
        let link = world.node_frame_link(mesh, node, body, None).unwrap();
        assert_eq!(world.add_mesh_link(mesh, link), Some(node));
    }
    assert_eq!(held(&world).2, [Item::MeshLink(0), Item::MeshLink(1)]);
    assert_eq!(world.search_link("hook"), None);
}

/// A system without a free unknown steps: with an empty mesh, and with a fixed mesh on a fixed body.
#[test]
fn a_system_with_a_mesh_and_nothing_free_steps() {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    world.add_mesh(Mesh::new_mixed([0.; 3]).unwrap()).unwrap();
    world.step(1e-3).unwrap();
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.fixed = true;
    let body = world.add_body(body);
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    for x in [0., 1.] {
        mesh.add_node(&[x, 0., 0.], &[0.; 3], true).unwrap();
    }
    let mesh = world.add_mesh(mesh).unwrap();
    let link = world.node_frame_link(mesh, 1, body, None).unwrap();
    world.add_mesh_link(mesh, link).unwrap();
    world.step(1e-3).unwrap();
    assert_eq!(world.time(), 2e-3);
    assert_eq!(world.mesh(mesh).unwrap().node(1).unwrap().0, [1., 0., 0.]);
    assert_eq!(world.mesh_link_reaction(0), Some(&[0.; 3][..]));
}

/// The meshes of one system share the budgets of force accumulators and of surface faces.
#[test]
fn a_full_system_refuses_a_mesh_with_accumulators_or_faces() {
    let mut world = System::new(Vec3::ZERO);
    let half = |z| {
        let mut mesh = tetra(z).0;
        for _ in 0..MAX_ACCUMULATORS / 8 {
            mesh.add_accumulators().unwrap();
        }
        let face = MeshFace::Tetrahedron {
            element: 0,
            face: 0,
        };
        mesh.add_mesh_surface(&vec![face; MAX_FACES / 2], None)
            .unwrap();
        mesh
    };
    assert!(world.add_mesh(half(0.)).is_some());
    assert!(world.add_mesh(half(1.)).is_some());
    let mut mesh = tetra(2.).0;
    mesh.add_accumulator(0).unwrap();
    assert_eq!(world.add_mesh(mesh), None);
    let mut mesh = tetra(2.).0;
    let face = MeshFace::Tetrahedron {
        element: 0,
        face: 0,
    };
    mesh.add_mesh_surface(&[face], None).unwrap();
    assert_eq!(world.add_mesh(mesh), None);
    assert!(world.add_mesh(tetra(2.).0).is_some());
    assert_eq!(world.mesh_count(), 3);
}

#[test]
fn mesh_link_limit_counts_removed_slots_until_the_mesh_list_is_cleared() {
    use chrono_rs::physics::MAX_MESH_LINKS;
    let mut world = System::new(Vec3::ZERO);
    let body = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mesh = world.add_mesh(tetra(0.).0).unwrap();
    let link = world.node_frame_link(mesh, 0, body, None).unwrap();
    assert_eq!(MAX_MESH_LINKS, 4220);
    for id in 0..MAX_MESH_LINKS {
        assert_eq!(world.add_mesh_link(mesh, link), Some(id));
        assert!(world.remove_mesh_link(id));
    }
    assert_eq!(world.add_mesh_link(mesh, link), None);
    assert_eq!(world.add_mesh_node_link((mesh, 0), (mesh, 1)), None);
    assert_eq!(world.mesh_link_count(), 0);
    assert_eq!(world.remove_all_meshes(), 1);
    let mesh = world.add_mesh(tetra(0.).0).unwrap();
    assert_eq!(world.add_mesh_node_link((mesh, 0), (mesh, 1)), Some(0));
}
