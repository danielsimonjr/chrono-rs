//! ChSystem::EnableSolverMatrixWrite: the files of each step against those of system-solver-matrices.txt. The names
//! agree exactly and the numbers to 1e-11 absolute, the tolerance of the iterative solve.
use chrono_rs::{
    joints::{Joint, Mode, Solver},
    math::{Quat, Vec3},
    physics::{Body, Error, MatrixFiles, System},
    solver::ChronoPsor,
    timestepper::Type,
};
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-11; // 1.00e-12 measured
/// Largest entry of a matrix that only one of the two files has: a product that is zero but for rounding.
const ROUNDING: f64 = 1e-15;

fn scene(id: usize) -> System {
    let mut world = System::new(Vec3::new(0.5, 0., -9.81));
    let body = |mass, x, y, z| {
        let mut body = Body::new(mass, Vec3::ZERO).unwrap();
        body.inertia = Vec3::new(x, y, z);
        body
    };
    let mut ground = body(1., 1., 1., 1.);
    ground.fixed = true;
    let ground = world.add_body(ground);
    let mut a = body(2., 0.2, 0.3, 0.4);
    // The joint holds the point (0, 0.1, 0) of this body at the origin, 0.1 m away.
    a.position = Vec3::X;
    a.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.3);
    a.velocity = Vec3::new(0.1, -0.2, 0.3);
    a.angular_velocity = a.orientation.rotate(Vec3::new(0.4, 0.5, -0.6));
    let a = world.add_body(a);
    let mut b = body(3., 0.5, 0.6, 0.7);
    b.position = Vec3::new(2., 0., 0.2);
    let b = world.add_body(b);
    if id != 2 {
        let ball = Joint::lock_spherical(a, ground, Vec3::ZERO, world.bodies()).unwrap();
        world.joints.push(ball);
        world.joints.push(Joint::Distance {
            a,
            b,
            length: 1.05,
            mode: Mode::Rod,
        });
    }
    world.body_mut(a).unwrap().position = Vec3::new(1., 0.1, 0.);
    world.add_spring(ground, b, 1.5, 100., 5.).unwrap();
    // The iterative solver of the reference.
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 100_000,
        tolerance: 1e-14,
        ..Default::default()
    }));
    world
}

/// The files of the compiled system for a scene and step.
fn reference(id: usize, step: usize) -> Vec<(String, String)> {
    let text = include_str!("system-solver-matrices.txt");
    let head = format!("{id} step {step} file ");
    let mut files = Vec::new();
    for part in text.split("scene ").skip(1) {
        if let Some(file) = part.strip_prefix(&head) {
            let (name, content) = file.split_once('\n').unwrap();
            files.push((name.to_owned(), content.to_owned()));
        }
    }
    files
}

/// The numbers of a file by their position: the row and column in a matrix, the line in a vector.
fn entries(text: &str) -> BTreeMap<String, f64> {
    let entry = |(line, text): (usize, &str)| {
        let (index, value) = match text.rsplit_once(' ') {
            Some((index, value)) => (index.to_owned(), value),
            None => (line.to_string(), text),
        };
        // Twelve digits after the point and an exponent of two.
        assert_eq!(value.trim_start_matches('-').len(), 18, "{text}");
        (index, value.parse().unwrap())
    };
    let entries: BTreeMap<_, _> = text.lines().enumerate().map(entry).collect();
    assert_eq!(entries.len(), text.lines().count());
    entries
}

fn compare(own: &[(String, String)], cpp: &[(String, String)]) -> f64 {
    let names = |files: &[(String, String)]| -> Vec<String> {
        files.iter().map(|(name, _)| name.clone()).collect()
    };
    assert_eq!(names(own), names(cpp));
    let mut largest = 0_f64;
    for ((name, own), (_, cpp)) in own.iter().zip(cpp) {
        // The files of vectors have a line for each entry, the zeros too.
        if own.lines().all(|line| !line.contains(' ')) {
            assert_eq!(own.lines().count(), cpp.lines().count(), "{name}");
        }
        let (own, cpp) = (entries(own), entries(cpp));
        for key in own.keys().chain(cpp.keys()) {
            let [x, y] = [&own, &cpp].map(|m| m.get(key).copied());
            let gap = (x.unwrap_or(0.) - y.unwrap_or(0.)).abs();
            let bound = if x.is_some() && y.is_some() {
                TOLERANCE
            } else {
                ROUNDING
            };
            assert!(gap <= bound, "{name} {key:?}: {x:?} {y:?}");
            largest = largest.max(gap);
        }
    }
    largest
}

#[test]
fn files_of_each_step_match_chrono() {
    let mut largest = 0_f64;
    for id in 0..3 {
        let mut world = scene(id);
        let mut plain = scene(id);
        assert_eq!(world.solver_matrix_write(), None);
        let files = if id == 1 {
            MatrixFiles::Direct
        } else {
            MatrixFiles::Iterative
        };
        world.enable_solver_matrix_write(Some(files));
        assert_eq!(world.solver_matrix_write(), Some(files));
        assert!(world.solver_matrix_files().unwrap().is_empty());
        for step in 1..=2 {
            world.step(0.01).unwrap();
            plain.step(0.01).unwrap();
            let cpp = reference(id, step);
            assert_eq!(cpp.len(), if id == 1 { 16 } else { 7 });
            largest = largest.max(compare(world.solver_matrix_files().unwrap(), &cpp));
            // The write changes nothing in the step.
            let bits = |w: &System| format!("{:?}", w.state_gather().unwrap());
            assert_eq!(bits(&world), bits(&plain));
        }
        // A refused step keeps the files.
        assert!(world.step(-1.).is_err());
        assert!(!world.solver_matrix_files().unwrap().is_empty());
        world.enable_solver_matrix_write(None);
        assert_eq!(world.solver_matrix_write(), None);
        world.step(0.01).unwrap();
        assert!(reference(id, 3).is_empty());
        assert!(world.solver_matrix_files().unwrap().is_empty());
    }
    println!("solver matrices: largest error {largest:e}");
}

#[test]
fn problems_that_the_descriptor_leaves_out_are_refused() {
    // Two balls in contact.
    let mut world = System::new(Vec3::ZERO);
    for x in [0., 0.9] {
        let mut ball = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
        ball.radius = 0.5;
        world.add_body(ball);
    }
    world.enable_solver_matrix_write(Some(MatrixFiles::Direct));
    world.step(0.01).unwrap();
    let refused = |w: &System| w.solver_matrix_files().err() == Some(Error::ConstraintFailure);
    assert!(refused(&world));
    // The other timesteppers.
    let mut world = scene(2);
    world.enable_solver_matrix_write(Some(MatrixFiles::Iterative));
    world.set_timestepper_type(Type::RungeKutta).unwrap();
    world.step(0.01).unwrap();
    assert!(refused(&world));
    // The next step of the default type is the second one of the system.
    world
        .set_timestepper_type(Type::EulerImplicitLinearized)
        .unwrap();
    world.step(0.01).unwrap();
    let files = world.solver_matrix_files().unwrap();
    assert_eq!(files[0].0, "solve_2_0_Dl.dat");
}

// Each file has a row for each unknown, and the products of an iterative solver take a time of the square of their count.
#[test]
fn the_files_stop_at_their_largest_problem() {
    let world = |bodies: usize| {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        for i in 0..bodies {
            world.add_body(Body::new(1., Vec3::new(i as f64, 0., 0.)).unwrap());
        }
        world.enable_solver_matrix_write(Some(MatrixFiles::Direct));
        world.step(1e-3).unwrap();
        world
    };
    let largest = System::MAX_MATRIX_UNKNOWNS / 6;
    let held = world(largest);
    let files = held.solver_matrix_files().unwrap();
    let (_, rhs) = files.iter().find(|f| f.0 == "solve_1_0_rhs.dat").unwrap();
    assert_eq!(rhs.lines().count(), 6 * largest);
    // One body more: the step is the same, without files.
    let above = world(largest + 1);
    assert_eq!(above.solver_matrix_files(), Err(Error::ConstraintFailure));
    assert_eq!(above.bodies()[0].position, held.bodies()[0].position);
}

/// ChSystem::Clear keeps the write and the count of the steps, and so does the copy constructor.
#[test]
fn a_cleared_system_and_a_copy_go_on_writing() {
    let mut world = System::new(Vec3::Z);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.enable_solver_matrix_write(Some(MatrixFiles::Iterative));
    world.step(1e-3).unwrap();
    let mut copy = world.empty_copy().unwrap();
    assert_eq!(copy.solver_matrix_files(), Ok(&[][..]));
    world.clear();
    for system in [&mut world, &mut copy] {
        assert_eq!(system.solver_matrix_write(), Some(MatrixFiles::Iterative));
        system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        system.step(1e-3).unwrap();
        let files = system.solver_matrix_files().unwrap();
        assert!(
            !files.is_empty()
                && files
                    .iter()
                    .all(|(name, _)| name.contains("solve_2_0_") || name.contains("LS_2_0_"))
        );
    }
}
