//! `Parser::populate` against the compiled ChParserURDF: src/tests/rust/parser-urdf-step.sh.
use chrono_rs::{
    joints::Solver,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::System,
    solver::ChronoPsor,
    urdf::{ActuationType, Parser},
};

const MODEL: &str = include_str!("parser-urdf-step.urdf");
const CSV: &str = include_str!("parser-urdf-step.csv");
const TYPES: [&str; 6] = [
    "revolute",
    "continuous",
    "prismatic",
    "planar",
    "floating",
    "fixed",
];
const ACTUATIONS: [ActuationType; 3] = [
    ActuationType::Position,
    ActuationType::Speed,
    ActuationType::Force,
];
const ROOT_INERTIA: &str = r#"<inertial><origin xyz="0.02 0.01 -0.1" rpy="0 0 0.3"/><mass value="6"/>
    <inertia ixx="0.1" ixy="0.01" ixz="0" iyy="0.12" iyz="0" izz="0.15"/></inertial>"#;

/// Declared before the comparison: the frames and masses are closed form (measured 3.3e-16 and 1.3e-15), the steps solve
/// the constraints (2.5e-12 for the states, 1.3e-14 for the motor coordinate).
const LOADED: f64 = 3e-15;
const FRAMES: f64 = 1e-14;
const STEPS: f64 = 2e-11;
const MOTOR: f64 = 1e-13;

fn model(kind: &str, free: bool) -> String {
    let root = if free { ROOT_INERTIA } else { "" };
    MODEL
        .replace(
            "<link name=\"base\">ROOT",
            &format!("<link name=\"base\">{root}"),
        )
        .replace("type=\"TYPE\"", &format!("type=\"{kind}\""))
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn world() -> System {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    system.joint_solver = Solver::ChronoPsor;
    assert!(system.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 20_000,
        tolerance: 0.,
        ..ChronoPsor::default()
    }));
    assert!(system.set_max_penetration_recovery_speed(Some(0.6)));
    system
}

fn root_pose() -> Frame {
    Frame::new(
        Vec3::new(0.1, -0.2, 0.5),
        Quat::from_axis_angle(Vec3::X, 0.2) * Quat::from_axis_angle(Vec3::Z, 0.4),
    )
}

/// The rotation of the inertial element of a link, which C++ keeps as the axes of the body.
fn inertial(parser: &Parser, name: &str) -> Quat {
    let model = parser.model();
    let link = &model.links[model.link(name).unwrap()];
    link.inertial
        .map_or(Quat::IDENTITY, |part| part.origin.rotation)
}

struct Case {
    parser: Parser,
    system: System,
    kind: usize,
    actuation: i32,
    done: usize,
    /// Frames of the joint under test in the link frames of its two bodies.
    frames: [Frame; 2],
}

fn reference(system: &System, body: usize) -> Frame {
    system.bodies()[body].reference_moving_frame().frame
}

impl Case {
    fn new(f: &[f64]) -> Self {
        let [_, kind, actuation, free, _, fixes] = f else {
            panic!("bad case row");
        };
        let mut parser =
            Parser::new("case.urdf", &model(TYPES[*kind as usize], *free != 0.)).unwrap();
        parser.set_root_init_pose(root_pose()).unwrap();
        parser.set_compiled_quirks(*fixes == 0.).unwrap();
        if *actuation >= 0. {
            let kind = ACTUATIONS[*actuation as usize];
            parser.set_all_joints_actuation_type(kind).unwrap();
        }
        let mut system = world();
        parser.populate(&mut system).unwrap();
        let made = parser.link("hinge").unwrap();
        let frames = made
            .bodies
            .map(|b| reference(&system, b).inverse() * made.frame);
        Self {
            frames,
            parser,
            system,
            kind: *kind as usize,
            actuation: *actuation as i32,
            done: 0,
        }
    }

    /// GetMotorPos or GetMotorAngle.
    fn coordinate(&self) -> f64 {
        let bodies = self.parser.motor("hinge").unwrap().bodies;
        let [first, second] = [0, 1].map(|i| reference(&self.system, bodies[i]) * self.frames[i]);
        let relative = second.inverse() * first;
        if self.kind == 2 {
            relative.position.z
        } else {
            2. * relative.rotation.z.atan2(relative.rotation.w)
        }
    }

    fn start(&mut self) {
        let law = match self.actuation {
            0 => Modulation::Sine {
                amplitude: 0.05,
                frequency_hz: 3.,
                phase: 0.2,
                shift: -0.01,
            },
            1 => Modulation::Ramp {
                intercept: 0.5,
                slope: 20.,
            },
            2 => Modulation::Sine {
                amplitude: 3.,
                frequency_hz: 5.,
                phase: 0.7,
                shift: 0.4,
            },
            _ => return,
        };
        self.parser
            .set_motor_function("hinge", law, &mut self.system)
            .unwrap();
    }
}

/// Largest difference of the entries, relative to 1.
fn worst(actual: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let differences = actual.iter().zip(expected).map(|(a, b)| (a - b).abs());
    differences.fold(0., |m, d| if d.is_nan() { f64::NAN } else { d.max(m) })
}

fn flat(p: Vec3, q: Quat, like: &[f64]) -> Vec<f64> {
    let s = if q.w * like[0] + q.x * like[1] + q.y * like[2] + q.z * like[3] < 0. {
        -1.
    } else {
        1.
    };
    vec![p.x, p.y, p.z, s * q.w, s * q.x, s * q.y, s * q.z]
}

/// Replay the cases whose number is `part` modulo 4, so that the parts run at the same time.
fn replay(part: usize) {
    let mut case: Option<Case> = None;
    let mut errors = vec![[0_f64; 4]; 24];
    let mut current = 0;
    let mut rows = 0;
    for line in CSV.lines() {
        let f: Vec<&str> = line.split(',').collect();
        let number = |i: usize| f[i].parse::<f64>().unwrap();
        let from = |i: usize| (i..f.len()).map(number).collect::<Vec<_>>();
        rows += 1;
        if number(1) as usize % 4 != part {
            continue;
        }
        match f[0] {
            "case" => {
                current = number(1) as usize;
                case = Some(Case::new(&from(1)));
            }
            "body" => {
                let case = case.as_ref().unwrap();
                let id = case.parser.body(f[2], &case.system).unwrap();
                let body = &case.system.bodies()[id];
                assert_eq!(body.tag(), number(3) as i32);
                assert_eq!(body.fixed, number(4) != 0.);
                let v = from(5);
                let reference = body.reference_moving_frame().frame;
                let axes = reference.rotation * inertial(&case.parser, f[2]);
                let turn = axes.conjugate() * body.orientation;
                let columns = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| turn.rotate(e));
                let moments = [body.inertia.x, body.inertia.y, body.inertia.z];
                let entry = |a: fn(Vec3) -> f64, b: fn(Vec3) -> f64| {
                    (0..3)
                        .map(|k| moments[k] * a(columns[k]) * b(columns[k]))
                        .sum::<f64>()
                };
                let (x, y, z) = (|v: Vec3| v.x, |v: Vec3| v.y, |v: Vec3| v.z);
                let mut actual = vec![
                    body.mass(),
                    entry(x, x),
                    entry(y, y),
                    entry(z, z),
                    entry(x, y),
                    entry(x, z),
                    entry(y, z),
                ];
                actual.extend(flat(body.position, axes, &v[10..14]));
                actual.extend(flat(reference.position, reference.rotation, &v[17..21]));
                errors[current][0] = errors[current][0].max(worst(&actual, &v));
            }
            "link" => {
                let case = case.as_ref().unwrap();
                let made = case.parser.link(f[2]).unwrap();
                let population = case.parser.population().unwrap();
                let place = population.joints.iter().position(|j| j.joint == made.joint);
                assert_eq!(place, Some(number(3) as usize));
                for (side, name) in [f[4], f[5]].into_iter().enumerate() {
                    assert_eq!(
                        Some(made.bodies[side]),
                        case.parser.body(name, &case.system)
                    );
                    let v: Vec<f64> = (6 + 7 * side..13 + 7 * side).map(number).collect();
                    let body = &case.system.bodies()[made.bodies[side]];
                    let reference = body.reference_moving_frame().frame;
                    let local = reference.inverse() * made.frame;
                    let actual = flat(local.position, local.rotation, &v[3..]);
                    errors[current][1] = errors[current][1].max(worst(&actual, &v));
                }
            }
            "step" => {
                let case = case.as_mut().unwrap();
                let step = number(2) as usize;
                let id = case.parser.body(f[3], &case.system).unwrap();
                let axes = inertial(&case.parser, f[3]);
                let v = from(4);
                if step == 0 {
                    let body = case.system.body_mut(id).unwrap();
                    let world = body.reference_moving_frame().frame.rotation * axes;
                    body.velocity = vec3(&v[7..]);
                    body.angular_velocity = world.rotate(vec3(&v[10..]));
                    if f[3] == "hand" {
                        case.start();
                    }
                }
                while case.done < step {
                    let done = case.system.step(2e-3);
                    assert!(done.is_ok(), "case {current} step {}", case.done + 1);
                    case.done += 1;
                }
                let body = &case.system.bodies()[id];
                let world = body.reference_moving_frame().frame.rotation * axes;
                let mut actual = flat(body.position, world, &v[3..]);
                let w = world.conjugate().rotate(body.angular_velocity);
                let u = body.velocity;
                actual.extend([u.x, u.y, u.z, w.x, w.y, w.z]);
                errors[current][2] = errors[current][2].max(worst(&actual, &v));
            }
            "motor" => {
                let case = case.as_ref().unwrap();
                let value = case.coordinate();
                errors[current][3] = errors[current][3].max(worst(&[value], &[number(3)]));
            }
            other => panic!("unknown row {other}"),
        }
    }
    assert_eq!(rows, 636);
    for (i, e) in errors.iter().enumerate().skip(part).step_by(4) {
        println!(
            "case {i}: bodies {:.1e}, frames {:.1e}, steps {:.1e}, motor {:.1e}",
            e[0], e[1], e[2], e[3]
        );
        assert!(e[0] <= LOADED && e[1] <= FRAMES && e[2] <= STEPS && e[3] <= MOTOR);
    }
}

#[test]
fn first_quarter_of_the_cases_steps_as_compiled() {
    replay(0);
}

#[test]
fn second_quarter_of_the_cases_steps_as_compiled() {
    replay(1);
}

#[test]
fn third_quarter_of_the_cases_steps_as_compiled() {
    replay(2);
}

#[test]
fn last_quarter_of_the_cases_steps_as_compiled() {
    replay(3);
}
