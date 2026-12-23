//! A failed step names its cause, keeps its state and keeps the unit variant of the error.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::{Joint, Mode},
    math::{Quat, Vec3},
    physics::{Body, Error, HydraulicMarkers, Nsc, StepFailure, System},
    shaft::{checkpoint::Train, Shaft},
    timestepper::{ExplicitStepper, Projection},
};

const DT: f64 = 0.01;

fn pair() -> System {
    let mut world = System::default();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    for x in [0., 1.] {
        world.add_body(Body::new(1., Vec3::X * x).unwrap());
    }
    world
}

/// Two rods of different length between the same points: no velocity satisfies both rows.
fn contradiction(world: &mut System) {
    for length in [0.5, 2.] {
        world.joints.push(Joint::Distance {
            a: 0,
            b: 1,
            length,
            mode: Mode::Rod,
        });
    }
}

fn guide_without_axis() -> Joint {
    Joint::Guide {
        body: 0,
        origin: Vec3::ZERO,
        axis: Vec3::ZERO,
    }
}

/// Time and motion. A checkpoint refuses a world with an invalid joint.
fn motion(world: &System) -> (f64, Vec<(Vec3, Quat, Vec3, Vec3)>) {
    let bodies = world.bodies().iter();
    (
        world.time(),
        bodies
            .map(|b| (b.position, b.orientation, b.velocity, b.angular_velocity))
            .collect(),
    )
}

fn fails(world: &mut System, cause: StepFailure) {
    world.body_mut(0).unwrap().velocity = Vec3::new(0.1, 0.2, 0.3);
    let before = motion(world);
    assert_eq!(world.step(DT), Err(Error::ConstraintFailure));
    assert_eq!(world.step_failure(), Some(cause));
    assert_eq!(motion(world), before);
}

#[test]
fn an_invalid_joint_is_named_by_its_index() {
    let mut world = pair();
    world.joints.push(Joint::Distance {
        a: 0,
        b: 1,
        length: 1.,
        mode: Mode::Rod,
    });
    world.joints.push(guide_without_axis());
    fails(&mut world, StepFailure::Joint(1));
    // Another kind of error and a successful step have no cause.
    assert_eq!(world.step(-DT), Err(Error::InvalidStep));
    assert_eq!(world.step_failure(), None);
    fails(&mut world, StepFailure::Joint(1));
    world.joints.pop();
    world.step(DT).unwrap();
    assert_eq!(world.step_failure(), None);
}

#[test]
fn contradictory_joints_have_no_solution() {
    let mut world = pair();
    contradiction(&mut world);
    fails(&mut world, StepFailure::NoSolution);
}

#[test]
fn a_contact_solver_above_its_tolerance_is_named() {
    let mut world = System::default();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    for x in [0., 0.9] {
        let mut ball = Body::new(1., Vec3::X * x).unwrap();
        ball.radius = 0.5;
        world.add_body(ball);
    }
    assert!(world.set_nsc(Some(Nsc::default())));
    contradiction(&mut world);
    fails(&mut world, StepFailure::ContactNotConverged);
}

#[test]
fn the_cause_survives_the_dropped_copy_of_a_coupled_step() {
    let mut world = pair();
    let mut train = Train::default();
    train.shafts.push(Shaft {
        inertia: 1.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    });
    let mut links = Couplings::default();
    let link = Coupling::Rotation {
        shaft: 0,
        body: 0,
        axis: Vec3::Z,
    };
    links.add(link, &world, &train).unwrap();
    world.joints.push(guide_without_axis());
    let before = motion(&world);
    assert!(links.step(&mut world, &mut train, DT).is_err());
    assert_eq!(world.step_failure(), Some(StepFailure::Joint(0)));
    assert_eq!(motion(&world), before);
    world.joints.clear();
    // The coupling itself loses its axis.
    links.links[0] = Coupling::Rotation {
        shaft: 0,
        body: 0,
        axis: Vec3::ZERO,
    };
    assert!(links.step(&mut world, &mut train, DT).is_err());
    assert_eq!(world.step_failure(), Some(StepFailure::Coupling(0)));
    links.links[0] = link;
    links.step(&mut world, &mut train, DT).unwrap();
    assert_eq!(world.step_failure(), None);
}

fn foreign_markers() -> HydraulicMarkers {
    HydraulicMarkers {
        joints: Vec::new(),
        lengths: vec![1.],
    }
}

/// These steps have no named cause, so they must not show the one of an earlier step. A step that returns an error of another
/// kind clears it too.
#[test]
fn other_steps_clear_the_cause() {
    type Step = fn(&mut System, f64) -> bool;
    let steps: [(&str, Step); 10] = [
        ("explicit", |w, dt| {
            w.step_explicit(dt, ExplicitStepper::default()).is_ok()
        }),
        ("projected", |w, dt| {
            let projection = Projection::default();
            w.step_projected(dt, ExplicitStepper::default(), projection)
                .is_ok()
        }),
        ("implicit hydraulics", |w, dt| {
            w.step_implicit_hydraulics(dt, 20, 1e-9).is_ok()
        }),
        ("linearized hydraulics", |w, dt| {
            w.step_linearized_hydraulics(dt).is_ok()
        }),
        ("ordinary", |w, dt| w.step(dt).is_ok()),
        ("mesh group", |w, dt| w.step_mesh_group(dt, DT, 8).is_ok()),
        ("loaded mesh group", |w, dt| {
            w.step_loaded_mesh_group(dt, DT, 8).is_ok()
        }),
        // Three bodies are not a pair.
        ("mesh pair", |w, dt| {
            w.add_body(Body::new(1., Vec3::Y).unwrap());
            w.step_mesh_pair(dt, DT, 8).is_ok()
        }),
        // Markers and commands of another assembly.
        ("marker hydraulics", |w, dt| {
            w.step_marker_hydraulics(dt, &foreign_markers()).is_ok()
        }),
        ("commanded hydraulics", |w, dt| {
            w.step_commanded_hydraulics(dt, &foreign_markers(), &[1.])
                .is_ok()
        }),
    ];
    for (name, step) in steps {
        for dt in [DT, f64::NAN] {
            let mut world = pair();
            contradiction(&mut world);
            fails(&mut world, StepFailure::NoSolution);
            world.joints.clear();
            let passed = step(&mut world, dt);
            assert!(!passed || dt == DT, "{name}: a step of NaN passed");
            assert_eq!(
                world.step_failure(),
                None,
                "{name}, dt {dt}, passed {passed}"
            );
        }
    }
}

#[test]
fn every_cause_has_its_own_text() {
    use chrono_rs::solver::SolveError::*;
    let causes = [
        StepFailure::Joint(3),
        StepFailure::Coupling(3),
        StepFailure::Contact([3, 4]),
        StepFailure::SingularSystem,
        StepFailure::UnsupportedSolver,
        StepFailure::ContactNotConverged,
        StepFailure::NoSolution,
        StepFailure::NotFinite,
        StepFailure::Solver(InvalidSettings),
        StepFailure::Solver(InvalidState),
        StepFailure::Solver(InvalidConstraint(3)),
        StepFailure::Solver(SingularConstraint(3)),
        StepFailure::Solver(NumericalOverflow),
    ];
    let texts: std::collections::BTreeSet<String> = causes.iter().map(|c| c.to_string()).collect();
    assert_eq!(texts.len(), causes.len());
}
