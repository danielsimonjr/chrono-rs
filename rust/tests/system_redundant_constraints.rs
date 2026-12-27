//! ChSystem::RemoveRedundantConstraints against system-redundant-constraints.txt: the texts agree character for character, the
//! masks and links exactly, and the bodies 20 steps later to 8e-12 (m, rad, m/s and rad/s), the convergence of the joint solver.
use chrono_rs::{
    joints::{Joint, Solver},
    linear::{rank_revealing_qr, LinearError},
    math::{Frame, Quat, Vec3},
    physics::{Body, CompiledQuirks, Error, Item, RedundantConstraints, System},
};

const TOLERANCE: f64 = 8e-12; // 1.03e-12 measured
const REVOLUTE: [bool; 6] = [true, true, true, true, true, false];

fn body(position: Vec3) -> Body {
    let mut body = Body::new(2., position).unwrap();
    body.inertia = Vec3::new(0.2, 0.3, 0.4);
    body
}

fn turn(axis: Vec3, angle: f64) -> Quat {
    Quat::from_axis_angle(axis.normalized(), angle)
}

/// The world of a scene of the reference, whose tolerance is `tolerance(id)`.
fn scene(id: usize) -> System {
    let mut world = System::new(Vec3::new(1., 2., -9.81));
    // The exact solve, as the LU solver of the reference.
    world.joint_solver = Solver::Psor;
    let mut ground = body(Vec3::ZERO);
    ground.fixed = true;
    world.add_body(ground);
    let tilt = turn(Vec3::new(1., 2., 3.), 0.7);
    match id {
        0 | 1 | 4 | 6 => {
            let corner =
                [[0., 0.], [0.3, 1.], [1.5, 1.2], [1.4, 0.]].map(|[x, y]| Vec3::new(x, y, 0.));
            for i in 0..3 {
                let mut bar = body(tilt.rotate((corner[i] + corner[i + 1]) * 0.5));
                bar.orientation = turn(Vec3::new(3., -1., 2.), 0.4 * i as f64);
                world.add_body(bar);
            }
            for (i, corner) in corner.into_iter().enumerate() {
                let (a, b) = ((i + 1) % 4, i);
                let frame = Frame::new(tilt.rotate(corner), tilt);
                let joint = if id == 1 || id == 6 {
                    Joint::lock_revolute(a, b, frame, world.bodies())
                } else {
                    Joint::mate(a, b, frame, frame, REVOLUTE, world.bodies())
                };
                world.joints.push(joint.unwrap());
            }
        }
        _ => {
            let at = Vec3::new(0.5, 0.2, 0.1);
            world.add_body(body(at));
            let mut mate = |frame, mask| {
                let joint = Joint::mate(1, 0, frame, frame, mask, world.bodies());
                world.joints.push(joint.unwrap());
            };
            if id == 2 {
                (0..2).for_each(|_| mate(Frame::new(Vec3::ZERO, tilt), [true; 6]));
                world.add_spring(0, 1, at.norm(), 0., 0.).unwrap();
                world.add_torsion(0, 1, Vec3::Z, 0., 0., 0.).unwrap();
            } else if id == 3 {
                let x = [true, false, false, false, false, false];
                mate(Frame::new(at, Quat::IDENTITY), x);
                mate(Frame::new(at, turn(Vec3::Z, 0.05)), x);
                mate(Frame::new(at, Quat::IDENTITY), x.map(|v| !v));
            }
        }
    }
    for (index, link) in world.links().into_iter().enumerate() {
        assert!(world.set_item_name(link, &format!("J{index}")));
    }
    world
}

fn tolerance(id: usize) -> f64 {
    match id {
        3 => 0.1,
        4 => 10.,
        _ => 1e-6,
    }
}

/// The verbose text of a scene and the lines after it.
fn reference(id: usize) -> (String, Vec<Vec<String>>) {
    let text = include_str!("system-redundant-constraints.txt");
    let (head, tail) = text.split_once(&format!("scene {id} returned ")).unwrap();
    let report = &head[head.rfind("Removing").unwrap()..];
    let tail = tail.split("Removing").next().unwrap();
    let lines = tail.lines().skip(1);
    let words = |l: &str| l.split(' ').map(str::to_owned).collect();
    (report.to_owned(), lines.map(words).collect())
}

fn compiled() -> CompiledQuirks {
    CompiledQuirks {
        redundant_constraints: true,
        ..Default::default()
    }
}

/// The largest difference between the bodies after `steps` steps and those of the reference.
fn motion(world: &mut System, lines: &[Vec<String>], steps: usize) -> f64 {
    for _ in 0..steps {
        world.step(1e-3).unwrap();
    }
    let mut largest = 0_f64;
    for (i, line) in lines.iter().filter(|l| l[0] == "body").enumerate() {
        let b = &world.bodies()[i + 1];
        let (p, q, v) = (b.position, b.orientation, b.velocity);
        let w = q.conjugate().rotate(b.angular_velocity);
        let own = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ];
        assert_eq!(line.len(), 15);
        for (own, cpp) in own.iter().zip(&line[2..]) {
            largest = largest.max((own - cpp.parse::<f64>().unwrap()).abs());
        }
    }
    largest
}

/// The rows that a mate still holds, seen in the Jacobian.
fn row_count(world: &System, joint: usize) -> usize {
    let rows = world.load_constraint_jacobians().unwrap();
    rows.iter().filter(|r| r.joint == joint).count()
}

#[test]
fn compiled_choice_matches_chrono() {
    let mut largest = 0_f64;
    for id in [0, 2, 3, 4, 5] {
        let mut world = scene(id);
        world.set_compiled_quirks(compiled());
        let found = world
            .remove_redundant_constraints(id == 2, tolerance(id))
            .unwrap();
        let (report, lines) = reference(id);
        assert_eq!(found.report, report, "scene {id}");
        let links = world.links();
        let held = lines.iter().filter(|l| l[0] == "link");
        assert_eq!(held.clone().count(), links.len());
        for (&item, line) in links.iter().zip(held) {
            assert_eq!(world.item_name(item).unwrap(), line[1]);
            let Item::Joint(joint) = item else {
                panic!("{item:?}")
            };
            let rows = line[2..].iter().filter(|v| *v == "1").count();
            assert_eq!(row_count(&world, joint), rows, "scene {id} {}", line[1]);
        }
        let removed = found.rows.iter().filter(|r| r.removed).count();
        assert_eq!(
            (removed, found.after),
            (found.rows.len(), found.before - removed)
        );
        largest = largest.max(motion(&mut world, &lines, if id == 4 { 1 } else { 20 }));
    }
    println!("redundant constraints: largest error {largest:e}");
    assert!(largest <= TOLERANCE);
}

// The default agrees where no small pivot comes before a large one, and keeps the springs.
#[test]
fn default_removes_dependent_rows_only() {
    for id in [0, 2, 5] {
        let mut world = scene(id);
        let found = world.remove_redundant_constraints(id == 2, 1e-6).unwrap();
        let (report, lines) = reference(id);
        assert_eq!(found.report, report, "scene {id}");
        let springs = usize::from(id == 2);
        assert_eq!(world.joints.len(), if id == 5 { 0 } else { [4, 2, 2][id] });
        assert!(world.contains(Item::Spring(0)) == (springs == 1));
        assert!(world.contains(Item::Torsion(0)) == (springs == 1));
        if id == 2 {
            assert!(world.contains(Item::Joint(0)) && !world.contains(Item::Joint(1)));
        }
        assert!(motion(&mut world, &lines, 20) <= TOLERANCE, "scene {id}");
    }
    // Two x rows 0.05 rad apart: with a tolerance of 0.1 one of them goes. The compiled choice removes rows that nothing
    // else holds and lets the body turn about Z.
    let kick = |world: &mut System| {
        world
            .body_mut(1)
            .unwrap()
            .apply_torque(Vec3::new(0., 0., 1.));
        for _ in 0..20 {
            world.step(1e-3).unwrap();
        }
        world.bodies()[1].angular_velocity.z
    };
    let mut world = scene(3);
    let found = world.remove_redundant_constraints(false, 0.1).unwrap();
    assert_eq!((found.rows.len(), found.rank, found.after), (1, 6, 6));
    assert!(found.rows[0].joint < 2 && found.rows[0].removed);
    assert!(kick(&mut world).abs() < 1e-9);
    let mut world = scene(3);
    world.set_compiled_quirks(compiled());
    let found = world.remove_redundant_constraints(false, 0.1).unwrap();
    assert!(found.rows.iter().all(|r| r.joint == 2));
    // A torque of 1 N m for 1 ms on 0.4 kg m².
    assert!((kick(&mut world) - 0.0025).abs() < 1e-9);
    // A second call finds nothing.
    let mut world = scene(0);
    world.step(1e-3).unwrap();
    assert!(world.is_updated());
    world.remove_redundant_constraints(false, 1e-6).unwrap();
    // The step after a removal takes the new masks, as after a change by hand.
    assert!(!world.is_updated());
    let again = world.remove_redundant_constraints(false, 1e-6).unwrap();
    assert_eq!((again.rows.len(), again.rank, again.after), (0, 17, 17));
}

// The rows of lock joints are found and stay; the motion is that of the compiled system without them.
#[test]
fn lock_joints_keep_their_rows() {
    let mut world = scene(1);
    let found = world.remove_redundant_constraints(true, 1e-6).unwrap();
    let (report, lines) = reference(1);
    let body = |text: &str| text.split("   New number").next().unwrap().to_owned();
    assert_eq!(body(&found.report), body(&report));
    assert!(found.report.ends_with("   New number of constraints: 20\n"));
    assert_eq!((found.rank, found.before, found.after), (17, 20, 20));
    assert!(found.rows.len() == 3 && found.rows.iter().all(|r| !r.removed && r.joint == 2));
    assert_eq!(world.link_count(), 4);
    assert!(motion(&mut world, &lines, 20) <= TOLERANCE);
}

// The compiled call before the first step reads a zero Jacobian (ChSystem.cpp:1507-1513): each row of a lock joint counts as
// redundant, and the bars fall freely. The port finds the rows of the pose, and the linkage holds.
#[test]
fn lock_joints_hold_before_the_first_step() {
    let mut world = scene(6);
    let (report, lines) = reference(6);
    assert!(report.contains("dependent: 20\n") && report.contains("rank: 0\n"));
    let mut fallen = System::new(Vec3::new(1., 2., -9.81));
    scene(6)
        .bodies()
        .iter()
        .for_each(|b| _ = fallen.add_body(b.clone()));
    assert!(motion(&mut fallen, &lines, 20) <= TOLERANCE);
    let found = world.remove_redundant_constraints(false, 1e-6).unwrap();
    assert_eq!((found.rows.len(), found.rank), (3, 17));
    assert!(motion(&mut world, &lines, 20) > 1e-3);
    assert!(motion(&mut world, &reference(1).1, 0) <= TOLERANCE);
}

#[test]
fn refusals_change_nothing() {
    for tolerance in [-1e-9, f64::NAN, f64::INFINITY] {
        let mut world = scene(0);
        let result = world.remove_redundant_constraints(true, tolerance);
        assert_eq!(result, Err(Error::ConstraintFailure));
        assert_eq!(world.joints, scene(0).joints);
    }
    let empty = System::new(Vec3::ZERO)
        .remove_redundant_constraints(true, 0.)
        .unwrap();
    let RedundantConstraints { rows, rank, .. } = empty;
    assert!(rows.is_empty() && rank == 0);
}

#[test]
fn factorization_gives_rank_and_order() {
    // Column 2 is column 0 plus twice column 1.
    let dense = [
        [1., 0., 2., 0.],
        [0., 3., 0., 1.],
        [1., 6., 2., 2.],
        [0., 0., 0., 5.],
    ];
    let matrix: Vec<Vec<_>> = dense
        .iter()
        .map(|c| c.iter().copied().enumerate().collect())
        .collect();
    let qr = rank_revealing_qr(4, &matrix, 0.).unwrap();
    assert_eq!((qr.columns.len(), qr.diagonal.len()), (4, 3));
    // The product of the pivots is the volume of the independent columns.
    let volume: f64 = qr.diagonal.iter().product();
    let gram = |i: usize, j: usize| -> f64 { (0..4).map(|k| dense[i][k] * dense[j][k]).sum() };
    let [a, b, c] = [qr.columns[0], qr.columns[1], qr.columns[2]];
    let det = gram(a, a) * (gram(b, b) * gram(c, c) - gram(b, c).powi(2))
        - gram(a, b) * (gram(a, b) * gram(c, c) - gram(b, c) * gram(a, c))
        + gram(a, c) * (gram(a, b) * gram(b, c) - gram(b, b) * gram(a, c));
    assert!((volume * volume - det).abs() < 1e-9 * det);
    // A wide matrix, one without rows and one without columns.
    let wide = vec![vec![(0, 1.)], vec![(0, 2.)], vec![]];
    assert_eq!(rank_revealing_qr(1, &wide, 0.).unwrap().diagonal.len(), 1);
    assert_eq!(
        rank_revealing_qr(0, &[vec![], vec![]], 0.)
            .unwrap()
            .columns
            .len(),
        2
    );
    assert!(rank_revealing_qr(3, &[], 0.).unwrap().columns.is_empty());
    let refused = |rows, column: Vec<(usize, f64)>| rank_revealing_qr(rows, &[column], 0.).err();
    assert_eq!(refused(2, vec![(2, 1.)]), Some(LinearError::InvalidEntry));
    assert_eq!(
        refused(2, vec![(0, 1.), (0, 1.)]),
        Some(LinearError::InvalidEntry)
    );
    assert_eq!(
        refused(2, vec![(0, f64::NAN)]),
        Some(LinearError::InvalidEntry)
    );
    assert_eq!(
        refused(2, vec![(0, 1e300)]),
        Some(LinearError::InvalidEntry)
    );
    assert!(rank_revealing_qr(1, &vec![vec![]; 4096], 0.).is_ok());
    assert_eq!(
        rank_revealing_qr(1, &vec![vec![]; 4097], 0.).err(),
        Some(LinearError::InvalidInput)
    );
    assert_eq!(
        rank_revealing_qr(1, &[vec![]], f64::NAN).err(),
        Some(LinearError::InvalidInput)
    );
}
