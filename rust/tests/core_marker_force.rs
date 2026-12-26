//! Replay core-marker-force.csv: ChMarker (motion laws, ImposeRelativeTransform, ImposeAbsoluteTransform,
//! UpdatedExternalTime, GetAbsFrame, GetMotionType) and ChForce (FORCE and TORQUE, BODY and WORLD frames, BODY_DIR and
//! WORLD_DIR, SetDirRel, SetDirAbs, SetApplicationPointRel, SetApplicationPointAbs, SetForceMagnitude, SetAlignment,
//! SetFrame, GetQf, GetBodyForceTorque) on a free body of a compiled ChSystemNSC, with ChBody AddMarker, AddForce,
//! RemoveMarker, RemoveForce, SearchMarker, SearchForce, GetMarkers and GetForces. The C++ solves with SPARSE_QR and
//! the port with Chrono PSOR on the same rows; the tolerance is 1e-12 times the larger of 1 and the magnitude of the
//! reference value, declared before the comparison (the finite differences of UpdatedExternalTime reach 1.3e3 m/s²).
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::Solver,
    kinematics::MovingFrame,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::{
        AlignmentFrame, Body, CompiledQuirks, Force, ForceType, Marker, MotionType, ReferenceFrame,
        System, MAX_FORCES, MAX_LONG_NAME_BYTES, MAX_MARKERS, SHORT_NAME,
    },
    shaft::{checkpoint::Train, Shaft},
    timestepper::Type,
};

const TOLERANCE: f64 = 1e-12;
const DT: f64 = 1. / 128.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-marker-force.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn ramp(intercept: f64, slope: f64) -> Modulation {
    Modulation::Ramp { intercept, slope }
}

fn sine(amplitude: f64, frequency_hz: f64, phase: f64) -> Modulation {
    Modulation::Sine {
        amplitude,
        frequency_hz,
        phase,
        shift: 0.,
    }
}

/// Markers m1, m2 and forces f1, f2, f3 of the generator.
struct Scene {
    world: System,
    markers: [usize; 2],
    forces: [usize; 3],
}

fn scene() -> Scene {
    let mut world = System::new(-Vec3::Z);
    world.joint_solver = Solver::ChronoPsor;
    // ChBody sums its forces in the update at the end of a step: the setters between steps act one step late.
    world.set_compiled_quirks(CompiledQuirks {
        cached_weight: true,
        marker_updates: true,
        ..CompiledQuirks::default()
    });
    let mut body = Body::new(3., Vec3::new(1., -0.5, 2.)).unwrap();
    body.inertia = Vec3::new(2., 3., 4.);
    body.orientation = Quat::from_axis_angle(Vec3::X, 0.3);
    body.velocity = Vec3::new(0.5, 0.25, -0.5);
    body.angular_velocity = Vec3::new(0.25, -0.125, 0.5);
    world.add_body(body);

    let mut m1 = Marker::new();
    assert!(m1.set_name("m1"));
    assert!(m1.set_motion_axis(Vec3::new(0., 0.6, 0.8)));
    for (k, law) in [
        ramp(0.1, 0.5),
        sine(0.2, 1.5, 0.3),
        Modulation::Constant(0.05),
        ramp(0.2, 0.75),
    ]
    .into_iter()
    .enumerate()
    {
        assert!(m1.set_motion_law(k, law));
    }
    let m1 = world.add_marker(0, m1).unwrap();
    let pose = Frame::new(
        Vec3::new(0.3, -0.2, 0.1),
        Quat::from_axis_angle(Vec3::Y, 0.4),
    );
    assert!(world.impose_marker_transform(m1, pose, false));

    let mut m2 = Marker::new();
    assert!(m2.set_name("m2"));
    let m2 = world.add_marker(0, m2).unwrap();
    let pose = Frame::new(
        Vec3::new(1.5, -0.25, 2.5),
        Quat::from_axis_angle(Vec3::Z, 0.2),
    );
    assert!(world.impose_marker_transform(m2, pose, true));
    assert!(world.marker_updated_external_time(m2, 0., 0.));

    let mut f1 = Force::new();
    assert!(f1.set_name("f1"));
    let f1 = world.add_force(0, f1).unwrap();
    assert!(world.set_force_direction(f1, Vec3::new(1., 1., 0.), false));
    assert!(world.set_force_point(f1, Vec3::new(0.1, 0., 0.2), false));
    assert!(world.set_force_magnitude(f1, 3.));
    assert!(world.edit_force(f1, |f| {
        assert!(f.set_law(6, ramp(1., -0.5)));
        assert!(f.set_law(3, Modulation::Constant(0.25)));
    }));

    let mut f2 = Force::new();
    assert!(f2.set_name("f2"));
    f2.set_mode(ForceType::Torque);
    f2.set_alignment(AlignmentFrame::WorldDir);
    let f2 = world.add_force(0, f2).unwrap();
    assert!(world.set_force_direction(f2, Vec3::Z, true));
    assert!(world.set_force_magnitude(f2, 0.5));
    assert!(world.edit_force(f2, |f| assert!(f.set_law(6, sine(1., 2., 0.1)))));

    let mut f3 = Force::new();
    assert!(f3.set_name("f3"));
    f3.set_alignment(AlignmentFrame::WorldDir);
    let f3 = world.add_force(0, f3).unwrap();
    assert!(world.set_force_frame(f3, ReferenceFrame::World));
    assert!(world.set_force_point(f3, Vec3::new(1.2, -0.4, 2.1), true));
    assert!(world.set_force_direction(f3, Vec3::new(0., 1., 1.), true));
    assert!(world.set_force_magnitude(f3, 1.));
    assert!(world.edit_force(f3, |f| {
        assert!(f.set_law(0, sine(0.1, 1., 0.)));
        assert!(f.set_law(5, Modulation::Constant(-0.5)));
    }));
    Scene {
        world,
        markers: [m1, m2],
        forces: [f1, f2, f3],
    }
}

/// The second system of the generator: marker m3 with an axis of length 1.53.
fn long_axis() -> System {
    let mut world = System::new(-Vec3::Z);
    world.joint_solver = Solver::ChronoPsor;
    world.set_compiled_quirks(CompiledQuirks {
        marker_updates: true,
        ..CompiledQuirks::default()
    });
    let mut body = Body::new(2., Vec3::new(0.5, 0., 1.)).unwrap();
    body.inertia = Vec3::new(1., 2., 4.);
    body.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
    body.angular_velocity = Vec3::new(1., -2., 0.5);
    world.add_body(body);
    let mut m = Marker::new();
    assert!(m.set_motion_axis(Vec3::new(0.3, -1.2, 0.9)));
    assert!(m.set_motion_law(0, ramp(0.1, 0.2)) && m.set_motion_law(3, ramp(0.4, 1.5)));
    let id = world.add_marker(0, m).unwrap();
    let pose = Frame::new(
        Vec3::new(0.2, 0.3, -0.1),
        Quat::from_axis_angle(Vec3::X, 0.5),
    );
    assert!(world.impose_marker_transform(id, pose, false));
    world
}

fn push_marker(out: &mut Vec<f64>, m: &Marker) {
    out.push(match m.motion_type() {
        MotionType::Functions => 0.,
        MotionType::Keyframed => 1.,
        MotionType::External => 2.,
    });
    let (l, a) = (m.local_frame(), m.abs_frame());
    push(out, l.frame.position);
    push_q(out, l.frame.rotation);
    push(out, a.frame.position);
    push_q(out, a.frame.rotation);
    push(out, a.velocity);
    push(out, a.angular_velocity);
    push(out, a.acceleration);
    push(out, a.angular_acceleration);
}

fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn push_q(out: &mut Vec<f64>, q: Quat) {
    out.extend([q.w, q.x, q.y, q.z]);
}

/// The values of one row after step and time, in the order of the CSV.
fn observe(s: &Scene, live: bool) -> Vec<f64> {
    let w = &s.world;
    let flag = |b: bool| f64::from(u8::from(b));
    let mut out = vec![
        w.body_markers(0).len() as f64,
        w.body_forces(0).len() as f64,
        flag(w.search_marker("m2", Some(0)).is_some()),
        flag(w.search_force(0, "f3").is_some()),
    ];
    let b = w.body(0).unwrap();
    push(&mut out, b.position);
    push_q(&mut out, b.orientation);
    push(&mut out, b.velocity);
    push(&mut out, b.direction_to_local(b.angular_velocity));
    for (k, &id) in s.markers.iter().enumerate() {
        let Some(m) = w.marker(id).filter(|_| live || k == 1) else {
            out.extend([0.; 27]);
            continue;
        };
        push_marker(&mut out, m);
    }
    for (k, &id) in s.forces.iter().enumerate() {
        let Some(f) = w.force(id).filter(|_| live || k != 1) else {
            out.extend([0.; 28]);
            continue;
        };
        let st = f.state();
        for v in [
            st.point_abs,
            st.point_rel,
            st.dir_abs,
            st.dir_rel,
            st.total_abs,
            st.body_force,
            st.body_torque,
        ] {
            push(&mut out, v);
        }
        out.extend(st.qf);
    }
    out
}

/// core-body-update.csv: `ChBody::Update` at four times without a step, within the same tolerance.
#[test]
fn body_update_matches_the_compiled_class() {
    let mut s = scene();
    let other = s.world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let apart = s.world.add_marker(other, Marker::new()).unwrap();
    assert!(s
        .world
        .edit_marker(apart, |m| assert!(m.set_motion_law(0, ramp(0., 1.)))));
    let still = format!("{:?}", (s.world.marker(apart), s.world.body(other)));
    let mut worst = 0_f64;
    let rows: Vec<Vec<f64>> = include_str!("core-body-update.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 4);
    for r in &rows {
        if r[0] == 2. {
            let b = s.world.body_mut(0).unwrap();
            b.limit_speed = true;
            (b.max_linear_speed, b.max_angular_speed) = (2.5, 1.5);
            b.velocity = Vec3::new(3., -4., 1.);
            b.angular_velocity = b.orientation.rotate(Vec3::new(2., 1., -2.));
        }
        assert!(s.world.update_body(0, r[1]));
        assert_eq!(s.world.time(), 0.);
        let actual = observe(&s, true);
        assert_eq!(actual.len() + 2, r.len());
        for (k, (a, e)) in actual.iter().zip(&r[2..]).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "call {} value {}: {a} vs {e}",
                r[0],
                k + 2
            );
        }
    }
    println!("largest error of an update {worst:e}");
    assert_eq!(
        format!("{:?}", (s.world.marker(apart), s.world.body(other))),
        still
    );
    // A law of another body that overflows at the time refuses the update of that body alone.
    assert!(s
        .world
        .edit_marker(apart, |m| assert!(m.set_motion_law(0, ramp(0., f64::MAX)))));
    assert!(!s.world.update_body(other, 2.) && s.world.update_body(0, 0.2));
    // Refused updates change nothing.
    let before = observe(&s, true);
    s.world.body_mut(0).unwrap().velocity = Vec3::new(f64::NAN, 0., 0.);
    assert!(!s.world.update_body(0, 1.));
    s.world.body_mut(0).unwrap().velocity = Vec3::new(before[11], before[12], before[13]);
    for (body, time) in [(2, 1.), (0, f64::NAN), (0, f64::MAX)] {
        assert!(!s.world.update_body(body, time));
    }
    assert_eq!(observe(&s, true), before);
}

#[test]
fn markers_and_forces_match_the_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), 40);
    let mut s = scene();
    let mut second = long_axis();
    let mut worst: f64 = 0.;
    for r in &rows {
        let n = r[0] as usize;
        if n == 11 {
            assert!(s.world.set_force_magnitude(s.forces[0], -2.));
            assert!(s
                .world
                .edit_force(s.forces[0], |f| f.set_alignment(AlignmentFrame::WorldDir)));
        }
        if n == 21 {
            assert!(s.world.set_force_frame(s.forces[2], ReferenceFrame::Body));
            let pose = Frame::new(
                Vec3::new(0.4, 0.1, -0.3),
                Quat::from_axis_angle(Vec3::X, 0.25),
            );
            assert!(s.world.impose_marker_transform(s.markers[1], pose, false));
            let t = s.world.time();
            assert!(s
                .world
                .marker_updated_external_time(s.markers[1], t - DT, t));
        }
        if n == 31 {
            assert!(s.world.remove_force(s.forces[1]));
            assert!(s.world.remove_marker(s.markers[0]));
        }
        s.world.step(DT).unwrap();
        assert!((s.world.time() - r[1]).abs() < 1e-15);
        let mut actual = observe(&s, n < 31);
        second.step(DT).unwrap();
        let m3 = second.marker(0).unwrap();
        push_marker(&mut actual, m3);
        push_q(&mut actual, m3.rest_coordsys().rotation);
        assert_eq!(actual.len() + 2, r.len());
        for (k, (a, e)) in actual.iter().zip(&r[2..]).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "step {n} value {}: {a} vs {e}", k + 2);
        }
    }
    println!("largest scaled error {worst:e}");
}

/// The forces, markers and bodies of a scene as text, for the checks that a refused call changes nothing.
fn state(s: &Scene) -> String {
    let w = &s.world;
    let forces: Vec<_> = s
        .forces
        .iter()
        .map(|&i| w.force(i).map(|f| (f.setup(), f.state(), f.laws())))
        .collect();
    let markers: Vec<_> = s
        .markers
        .iter()
        .map(|&i| {
            w.marker(i).map(|m| {
                (
                    m.motion_type(),
                    m.local_frame(),
                    m.abs_frame(),
                    m.rest_coordsys(),
                )
            })
        })
        .collect();
    format!("{forces:?} {markers:?} {:?} {}", w.body(0), w.time())
}

#[test]
fn refused_marker_and_force_calls_leave_the_system_unchanged() {
    let mut s = scene();
    let before = state(&s);
    let [m1, _] = s.markers;
    let [f1, f2, _] = s.forces;
    // A missing body, a direction without length, points and values that are not finite, a law index out of range.
    assert!(s.world.add_marker(7, Marker::new()).is_none());
    assert!(s.world.add_force(7, Force::new()).is_none());
    assert!(!s.world.set_force_direction(f1, Vec3::ZERO, true));
    assert!(!s
        .world
        .set_force_direction(f1, Vec3::new(f64::NAN, 0., 0.), false));
    assert!(!s
        .world
        .set_force_point(f1, Vec3::new(0., f64::INFINITY, 0.), false));
    assert!(!s.world.set_force_magnitude(f2, f64::NAN));
    assert!(!s.world.set_force_body(f2, 7));
    assert!(!Force::new().set_law(6, Modulation::Constant(f64::NAN)));
    assert!(!Marker::new().set_motion_law(3, ramp(0., f64::INFINITY)));
    assert!(!s.world.edit_force(99, |_| {}));
    assert!(!Force::new().set_law(7, Modulation::Constant(1.)));
    assert!(!Marker::new().set_motion_axis(Vec3::ZERO));
    assert!(!Marker::new().set_motion_law(4, Modulation::Constant(1.)));
    assert!(!s.world.impose_marker_transform(99, Frame::IDENTITY, false));
    assert!(!s.world.set_marker_body(m1, 7));
    assert!(!s.world.marker_updated_external_time(99, 0., 0.01));
    // A system with forces refuses another timestepper.
    s.world
        .set_timestepper_type(chrono_rs::timestepper::Type::Hht)
        .unwrap();
    assert!(s.world.step(DT).is_err());
    s.world
        .set_timestepper_type(chrono_rs::timestepper::Type::EulerImplicitLinearized)
        .unwrap();
    assert_eq!(before, state(&s));
    // A removed force or marker cannot be removed again; removing the body removes the rest.
    assert!(s.world.remove_force(f2));
    assert!(!s.world.remove_force(f2));
    assert!(s.world.remove_marker(m1));
    assert!(!s.world.remove_marker(m1));
    assert_eq!(s.world.body_forces(0).len(), 2);
    assert!(s.world.remove_body(0));
    assert!(s.world.body_forces(0).is_empty() && s.world.body_markers(0).is_empty());
    assert!(s.world.search_force(0, "f1").is_none() && s.world.search_marker("m2", None).is_none());
}

#[test]
fn without_the_compiled_cache_a_force_setter_acts_in_the_next_step() {
    // The default sums the forces at the start of each step: a magnitude set between two steps acts at once.
    let mut cached = scene();
    let mut current = scene();
    current.world.set_compiled_quirks(CompiledQuirks::default());
    for s in [&mut cached, &mut current] {
        s.world.step(DT).unwrap();
        assert!(s.world.set_force_magnitude(s.forces[0], -20.));
        s.world.step(DT).unwrap();
    }
    let (a, b) = (
        cached.world.body(0).unwrap(),
        current.world.body(0).unwrap(),
    );
    assert!((a.velocity - b.velocity).norm() > 1e-3);
    // Both hold the new magnitude.
    let f = |s: &Scene| s.world.force(s.forces[0]).unwrap().magnitude();
    assert_eq!((f(&cached), f(&current)), (-20., -20.));
}

#[test]
fn a_marker_with_frame_follows_its_body_and_takes_an_absolute_frame() {
    let mut s = scene();
    let local = MovingFrame {
        frame: Frame::new(
            Vec3::new(0.1, 0.2, 0.3),
            Quat::from_axis_angle(Vec3::Z, 0.5),
        ),
        velocity: Vec3::new(0.5, 0., 0.),
        angular_velocity: Vec3::new(0., 0., 0.25),
        ..MovingFrame::default()
    };
    assert!(Marker::with_frame(
        "bad",
        MovingFrame {
            velocity: Vec3::new(f64::NAN, 0., 0.),
            ..local
        }
    )
    .is_none());
    let m = s
        .world
        .add_marker(0, Marker::with_frame("w", local).unwrap())
        .unwrap();
    let body = s.world.body(0).unwrap().clone();
    let expected = body.moving_frame().to_world(local);
    let marker = s.world.marker(m).unwrap();
    assert_eq!(
        (marker.local_frame(), marker.abs_frame()),
        (local, expected)
    );
    assert_eq!(
        s.world
            .search_marker_id(marker.info().identifier(), Some(0)),
        Some(m)
    );
    // ChMarker::SetAbsCoordsys and the derivatives keep the absolute frame until the next update.
    let abs = MovingFrame {
        velocity: Vec3::new(1., 2., 3.),
        ..expected
    };
    assert!(s.world.set_marker_abs_frame(m, abs));
    assert_eq!(s.world.marker(m).unwrap().abs_frame(), abs);
    assert!(!s.world.set_marker_abs_frame(
        m,
        MovingFrame {
            velocity: Vec3::new(f64::NAN, 0., 0.),
            ..abs
        }
    ));
    // ChMarker::SetBody moves the marker to another body with the same relative frame.
    let other = s
        .world
        .add_body(Body::new(1., Vec3::new(5., 0., 0.)).unwrap());
    assert!(s.world.set_marker_body(m, other));
    let marker = s.world.marker(m).unwrap();
    assert_eq!(marker.body(), other);
    assert_eq!(marker.abs_frame().frame.position, Vec3::new(5.1, 0.2, 0.3));
    assert_eq!(s.world.body_markers(other), vec![m]);
}

#[test]
fn only_the_functions_motion_type_applies_the_laws() {
    let mut s = scene();
    let m1 = s.markers[0];
    let laws = s.world.marker(m1).unwrap().motion_laws();
    assert_eq!(laws[0], ramp(0.1, 0.5));
    assert_eq!(
        s.world.marker(m1).unwrap().motion_axis(),
        Vec3::new(0., 0.6, 0.8)
    );
    // ChMarker::UpdateTime at t = 1 s moves the frame by the laws; System::update_markers updates every marker.
    let mut copy = s.world.marker(m1).unwrap().clone();
    assert!(copy.update_time(1.));
    let rest = copy.rest_coordsys();
    assert!(
        (copy.local_frame().frame.position
            - (rest.position
                + Vec3::new(0.6, 0.2 * (3. * std::f64::consts::PI + 0.3).sin(), 0.05)))
        .norm()
            < 1e-15
    );
    assert!(s.world.update_markers(1.));
    assert_eq!(
        s.world.marker(m1).unwrap().local_frame(),
        copy.local_frame()
    );
    // EXTERNAL keeps the frame.
    assert!(s
        .world
        .edit_marker(m1, |m| m.set_motion_type(MotionType::External)));
    let before = s.world.marker(m1).unwrap().local_frame();
    assert!(s.world.update_markers(2.));
    assert_eq!(s.world.marker(m1).unwrap().local_frame(), before);
}

#[test]
fn a_force_reads_back_its_setup_and_its_state() {
    let s = scene();
    let f3 = s.world.force(s.forces[2]).unwrap();
    assert_eq!(
        (f3.mode(), f3.frame(), f3.alignment()),
        (
            ForceType::Force,
            ReferenceFrame::World,
            AlignmentFrame::WorldDir
        )
    );
    let st = f3.state();
    let body = s.world.body(f3.body()).unwrap();
    // The relative total force is the absolute one in body axes.
    assert!((body.direction_to_local(st.total_abs) - st.total_rel).norm() < 1e-15);
    // ForceSetup::evaluate with the law values at the time gives the stored state; Force::update recomputes it.
    let laws = f3.laws().map(|l| l.value(s.world.time()).unwrap());
    assert_eq!(
        f3.setup().evaluate(body.position, body.orientation, laws),
        Some(st)
    );
    let mut copy = f3.clone();
    assert!(copy.update(body, s.world.time()));
    assert_eq!(copy.state(), st);
    assert!(!copy.update(body, f64::NAN));
    assert_eq!(copy.state(), st);
}

#[test]
fn removing_all_markers_and_forces_of_a_body_counts_them() {
    let mut s = scene();
    assert!(s.world.update_forces(s.world.time()));
    assert!(!s.world.update_forces(f64::NAN));
    assert_eq!(s.world.remove_all_markers(0), 2);
    assert_eq!(s.world.remove_all_forces(0), 3);
    assert_eq!(s.world.remove_all_forces(0), 0);
    assert!(s.world.body_markers(0).is_empty() && s.world.body_forces(0).is_empty());
    // Without forces and markers the body moves as a plain body.
    s.world.step(DT).unwrap();
}

/// A free body with principal inertias that turn its axis, and its state after `steps` steps.
fn spinning(steps: usize, marker_updates: bool) -> (System, usize) {
    let mut world = System::new(-Vec3::Z);
    world.set_compiled_quirks(CompiledQuirks {
        marker_updates,
        ..CompiledQuirks::default()
    });
    let mut body = Body::new(2., Vec3::new(0.5, 0., 1.)).unwrap();
    body.inertia = Vec3::new(1., 2., 4.);
    body.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
    body.angular_velocity = Vec3::new(1., -2., 0.5);
    world.add_body(body);
    let arm = MovingFrame {
        frame: Frame::new(Vec3::new(0.3, -0.4, 0.5), Quat::IDENTITY),
        ..MovingFrame::default()
    };
    let id = world
        .add_marker(0, Marker::with_frame("arm", arm).unwrap())
        .unwrap();
    assert!(world.impose_marker_transform(id, arm.frame, false));
    for _ in 0..steps {
        world.step(DT).unwrap();
    }
    (world, id)
}

/// The acceleration `a + dw x r + w x (w x r)` of a point fixed in a body.
fn rigid_acceleration(body: &Body, arm: Vec3) -> Vec3 {
    let r = body.orientation.rotate(arm);
    let w = body.angular_velocity;
    body.acceleration + body.angular_acceleration.cross(r) + w.cross(w.cross(r))
}

#[test]
fn a_marker_has_the_acceleration_of_its_point() {
    for steps in [1, 2, 5] {
        let (world, id) = spinning(steps, false);
        let (body, m) = (world.body(0).unwrap(), world.marker(id).unwrap());
        let expected = rigid_acceleration(body, Vec3::new(0.3, -0.4, 0.5));
        let a = m.abs_frame();
        assert!((a.acceleration - expected).norm() < 1e-13);
        assert!((a.angular_acceleration - body.angular_acceleration).norm() < 1e-13);
        // The compiled update reads the body acceleration of the step before (zero before the first step).
        let (compiled, id) = spinning(steps, true);
        let lag = compiled.marker(id).unwrap().abs_frame().acceleration - expected;
        assert!(lag.norm() > 1e-3, "after {steps} steps: {lag:?}");
    }
    // Free fall without rotation: the first compiled acceleration is 0 in place of g, then both are g.
    for (quirk, first) in [(false, -1.), (true, 0.)] {
        let mut world = System::new(-Vec3::Z);
        world.set_compiled_quirks(CompiledQuirks {
            marker_updates: quirk,
            ..CompiledQuirks::default()
        });
        world.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let id = world.add_marker(0, Marker::new()).unwrap();
        for expected in [first, -1.] {
            world.step(DT).unwrap();
            let a = world.marker(id).unwrap().abs_frame().acceleration;
            assert!((a - Vec3::Z * expected).norm() < 1e-14);
        }
    }
}

/// An imposed marker with an angle of 0.5 rad at the current time, after the update to that time.
fn imposed(marker_updates: bool, axis: Vec3) -> (Frame, Frame) {
    let mut world = System::new(Vec3::ZERO);
    world.set_compiled_quirks(CompiledQuirks {
        marker_updates,
        ..CompiledQuirks::default()
    });
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut marker = Marker::new();
    assert!(marker.set_motion_axis(axis));
    assert!(marker.set_motion_law(0, Modulation::Constant(0.25)));
    assert!(marker.set_motion_law(3, ramp(0.5, 2.)));
    let id = world.add_marker(0, marker).unwrap();
    let pose = Frame::new(
        Vec3::new(1., 2., 3.),
        Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
    );
    assert!(world.impose_marker_transform(id, pose, false));
    assert_eq!(world.marker(id).unwrap().local_frame().frame, pose);
    assert!(world.update_markers(0.));
    (pose, world.marker(id).unwrap().local_frame().frame)
}

#[test]
fn an_imposed_marker_stays_at_the_pose() {
    let gap = |a: Quat, b: Quat| {
        let d = a - b;
        (d.w * d.w + d.vector().dot(d.vector())).sqrt()
    };
    for axis in [Vec3::Z, Vec3::X, Vec3::new(0., 0., 2.)] {
        let (pose, now) = imposed(false, axis);
        assert!((now.position - pose.position).norm() < 1e-15);
        assert!(gap(now.rotation, pose.rotation) < 1e-15);
    }
    // The compiled rest frame q_pose q(-a) gives q(a) q_pose q(-a): 0.5 rad about z and then -0.5 rad about -y,
    // unless the axis is the one of the pose.
    let (pose, now) = imposed(true, Vec3::Z);
    let expected =
        Quat::from_axis_angle(Vec3::Z, 0.5) * pose.rotation * Quat::from_axis_angle(Vec3::Z, -0.5);
    assert!(gap(now.rotation, expected) < 1e-15);
    assert!(gap(now.rotation, pose.rotation) > 0.3);
    let (pose, now) = imposed(true, Vec3::X);
    assert!(gap(now.rotation, pose.rotation) < 1e-15);
    // An axis of length 2 gives the compiled rest rotation the length sqrt(cos^2 + 4 sin^2) of its half angle.
    let (_, now) = imposed(true, Vec3::new(0., 0., 2.));
    let (sin, cos) = 0.25f64.sin_cos();
    assert!((now.rotation.norm() - (cos * cos + 4. * sin * sin).sqrt()).abs() < 1e-15);
}

/// The world angular acceleration of a marker turned by 0.2 rad about x in 1/128 s on a body that turns about z.
fn turned(marker_updates: bool) -> (MovingFrame, f64) {
    let mut world = System::new(Vec3::ZERO);
    world.set_compiled_quirks(CompiledQuirks {
        marker_updates,
        ..CompiledQuirks::default()
    });
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.angular_velocity = Vec3::new(0., 0., 3.);
    world.add_body(body);
    let id = world.add_marker(0, Marker::new()).unwrap();
    assert!(world.marker_updated_external_time(id, 0., 0.));
    let pose = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::X, 0.2));
    assert!(world.impose_marker_transform(id, pose, false));
    assert!(world.marker_updated_external_time(id, 0., DT));
    // dot(q, q - q_last) / dt
    let along = (1. - 0.1f64.cos()) / DT;
    (world.marker(id).unwrap().abs_frame(), along)
}

#[test]
fn a_keyframed_marker_adds_no_spin_acceleration() {
    let (a, along) = turned(false);
    // Both rates about x: the world acceleration is the relative one and the Coriolis term w_body x w_rel.
    let w = 2. * 0.1f64.sin() / DT;
    assert!((a.angular_velocity - Vec3::new(w, 0., 3.)).norm() < 1e-12);
    let expected = Vec3::new(w / DT, 3. * w, 0.);
    assert!((a.angular_acceleration - expected).norm() < 1e-9);
    let (b, _) = turned(true);
    let extra = b.angular_acceleration - a.angular_acceleration;
    assert!((extra - Vec3::Z * (2. * along * 3.)).norm() < 1e-9);
    assert!(extra.norm() > 3.);
}

/// The values of [observe] as bits, without the identifiers that differ between two scenes.
fn motion(s: &Scene) -> Vec<u64> {
    observe(s, true).into_iter().map(f64::to_bits).collect()
}

/// Every step path of the default type applies the forces and moves the markers.
#[test]
fn filtered_and_coupled_steps_carry_the_markers_and_forces() {
    let (mut plain, mut filtered) = (scene(), scene());
    for _ in 0..3 {
        plain.world.step(DT).unwrap();
        filtered
            .world
            .step_filtered(DT, |_, _| true, |_| true)
            .unwrap();
    }
    assert_eq!(motion(&plain), motion(&filtered));

    // A free shaft shares no row with the body, so it changes neither the body nor its markers and forces.
    let mut shafts = scene();
    let turning = Shaft {
        speed: 2.,
        ..Shaft::default()
    };
    let shaft = shafts.world.add_shaft(turning).unwrap();
    for _ in 0..3 {
        shafts.world.step(DT).unwrap();
    }
    assert_eq!(motion(&plain), motion(&shafts));
    assert!((shafts.world.shaft(shaft).unwrap().angle - 6. * DT).abs() < 1e-15);

    // One solve with a shaft on the body spin: a train of the caller and the train of the system give the same.
    let link = Coupling::Rotation {
        shaft: 0,
        body: 0,
        axis: Vec3::Z,
    };
    let (mut own, mut joined) = (scene(), scene());
    own.world.add_shaft(turning).unwrap();
    own.world.add_shaft_coupling(link).unwrap();
    let mut train = Train::default();
    train.shafts.push(turning);
    let mut couplings = Couplings::default();
    couplings.add(link, &joined.world, &train).unwrap();
    for _ in 0..3 {
        own.world.step(DT).unwrap();
        couplings.step(&mut joined.world, &mut train, DT).unwrap();
    }
    assert_eq!(motion(&own), motion(&joined));
    assert_eq!(own.world.shaft(0), Some(&train.shafts[0]));
    // The torque of f1 and f2 reaches the body in the coupled solve.
    let unloaded = {
        let mut s = scene();
        for f in s.forces {
            assert!(s.world.remove_force(f));
        }
        s.world.add_shaft(turning).unwrap();
        s.world.add_shaft_coupling(link).unwrap();
        for _ in 0..3 {
            s.world.step(DT).unwrap();
        }
        s.world.body(0).unwrap().angular_velocity
    };
    assert!((own.world.body(0).unwrap().angular_velocity - unloaded).norm() > 1e-3);

    // The filtered step and the coupled step of another train cannot turn the train of the system.
    let (before, angle) = (state(&own), own.world.shaft(0).copied());
    assert!(own.world.step_filtered(DT, |_, _| true, |_| true).is_err());
    assert!(couplings.step(&mut own.world, &mut train, DT).is_err());
    assert_eq!((before, angle), (state(&own), own.world.shaft(0).copied()));
}

#[test]
fn a_law_that_overflows_fails_the_step_and_keeps_the_system() {
    // The law is finite at t = 0 and infinite at the end of the step.
    let overflow = ramp(f64::MAX, f64::MAX);
    for kind in [Type::EulerImplicitLinearized, Type::RungeKutta] {
        let mut s = scene();
        for f in s.forces {
            assert!(s.world.remove_force(f));
        }
        s.world.set_timestepper_type(kind).unwrap();
        assert!(s
            .world
            .edit_marker(s.markers[1], |m| assert!(m.set_motion_law(0, overflow))));
        let before = state(&s);
        assert!(s.world.step(DT).is_err());
        assert_eq!(before, state(&s));
    }
    let mut s = scene();
    assert!(s
        .world
        .edit_force(s.forces[1], |f| assert!(f.set_law(0, overflow))));
    let before = state(&s);
    assert!(s.world.step(DT).is_err());
    assert_eq!(before, state(&s));
}

#[test]
fn accelerated_laws_give_the_relative_accelerations() {
    // Laws a sin(2 pi f t + p) on y, z and the angle about (0.6, 0, 0.8), on a body at rest.
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut m = Marker::new();
    assert!(m.set_motion_axis(Vec3::new(0.6, 0., 0.8)));
    let laws = [(1, 0.2, 1.5, 0.3), (2, 0.4, 0.5, 0.7), (3, 0.3, 0.75, 0.2)];
    for (k, a, f, p) in laws {
        assert!(m.set_motion_law(k, sine(a, f, p)));
    }
    let id = world.add_marker(0, m).unwrap();
    assert!(world.update_markers(0.25));
    let second = |(_, a, f, p): (usize, f64, f64, f64)| {
        let w = 2. * std::f64::consts::PI * f;
        -a * w * w * (w * 0.25 + p).sin()
    };
    let [y, z, angle] = laws.map(second);
    let world_frame = world.marker(id).unwrap().abs_frame();
    assert!((world_frame.acceleration - Vec3::new(0., y, z)).norm() < 1e-13);
    let spin = Vec3::new(0.6, 0., 0.8) * angle;
    assert!((world_frame.angular_acceleration - spin).norm() < 1e-13);
}

#[test]
fn external_times_use_the_last_rate_and_a_step_below_a_tenth() {
    // Turned about x by 0.1 and then 0.3 rad in steps of 0.01 s: q_dt = dq / h and q_dtdt = (q_dt - q_dt_last) / h.
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let id = world.add_marker(0, Marker::new()).unwrap();
    let h = 0.01;
    let q = |angle| Quat::from_axis_angle(Vec3::X, angle);
    let place = |w: &mut System, angle| {
        w.impose_marker_transform(id, Frame::new(Vec3::ZERO, q(angle)), false)
    };
    assert!(place(&mut world, 0.) && world.marker_updated_external_time(id, 0., 0.));
    assert!(place(&mut world, 0.1) && world.marker_updated_external_time(id, 0., h));
    assert!(place(&mut world, 0.3) && world.marker_updated_external_time(id, h, 2. * h));
    let rates = [(q(0.1) - q(0.)) * (1. / h), (q(0.3) - q(0.1)) * (1. / h)];
    let second = (rates[1] - rates[0]) * (1. / h);
    let expected = (second * q(0.3).conjugate()).vector() * 2.;
    let frame = world.marker(id).unwrap().local_frame();
    assert!((frame.angular_acceleration - expected).norm() < 1e-9);
    assert_eq!(
        world.marker(id).unwrap().motion_type(),
        MotionType::Keyframed
    );
    // ChMarker::UpdatedExternalTime takes no rate from a step of 0.1 s or more.
    assert!(place(&mut world, 0.5) && world.marker_updated_external_time(id, 0., 0.5));
    let marker = world.marker(id).unwrap();
    assert_eq!(marker.motion_type(), MotionType::Functions);
    assert_eq!(marker.local_frame().velocity, frame.velocity);
}

#[test]
fn searches_and_lists_stay_with_their_body() {
    let mut world = System::new(Vec3::ZERO);
    for x in [0., 5.] {
        world.add_body(Body::new(1., Vec3::new(x, 0., 0.)).unwrap());
    }
    let (mut m, mut f) = (Marker::new(), Force::new());
    assert!(m.set_name("one") && f.set_name("one"));
    let number = m.info().identifier();
    let (m, f) = (
        world.add_marker(1, m).unwrap(),
        world.add_force(1, f).unwrap(),
    );
    assert_eq!(world.search_marker("one", Some(0)), None);
    assert_eq!(world.search_marker("one", Some(1)), Some(m));
    assert_eq!(world.search_marker_id(number, Some(0)), None);
    assert_eq!(world.search_marker_id(number, Some(1)), Some(m));
    assert_eq!(
        (world.search_force(0, "one"), world.search_force(1, "one")),
        (None, Some(f))
    );
    assert_eq!(
        (world.body_forces(0), world.body_forces(1)),
        (vec![], vec![f])
    );
    // ChForce::SetBody moves the force with its point to the other body.
    assert!(world.set_force_body(f, 0));
    assert_eq!(world.force(f).unwrap().body(), 0);
    assert_eq!(world.force(f).unwrap().state().point_abs, Vec3::ZERO);
    assert_eq!(
        (world.body_forces(0), world.body_forces(1)),
        (vec![f], vec![])
    );
}

#[test]
fn a_world_point_takes_the_displacement_of_the_laws_off() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::new(1., 2., 3.)).unwrap());
    let id = world.add_force(0, Force::new()).unwrap();
    assert!(world.set_force_frame(id, ReferenceFrame::World));
    assert!(world.edit_force(id, |f| assert!(f.set_law(1, ramp(0.25, 1.)))));
    let point = Vec3::new(4., 5., 6.);
    assert!(world.set_force_point(id, point, true));
    let force = world.force(id).unwrap();
    assert_eq!(force.state().point_abs, point);
    assert_eq!(force.setup().rest, point - Vec3::new(0., 0.25, 0.));
}

#[test]
fn a_marker_on_a_fixed_body_keeps_the_stored_speed_of_the_body() {
    // ChBody::SetFixed leaves the speeds, and the frame of the marker reads them.
    let mut world = System::new(-Vec3::Z);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.velocity = Vec3::new(1., 2., 3.);
    body.fixed = true;
    world.add_body(body);
    let id = world.add_marker(0, Marker::new()).unwrap();
    world.step(DT).unwrap();
    let speed = world.body(0).unwrap().velocity;
    assert_eq!(world.marker(id).unwrap().abs_frame().velocity, speed);
}

#[test]
fn a_marker_frame_that_overflows_fails_the_step() {
    // Each law is finite, the point on the body is not.
    let mut s = scene();
    assert!(s.world.edit_marker(s.markers[0], |m| {
        for k in 0..3 {
            assert!(m.set_motion_law(k, Modulation::Constant(f64::MAX)));
        }
    }));
    let before = state(&s);
    assert!(s.world.step(DT).is_err());
    assert!(!s.world.update_markers(0.));
    assert_eq!(before, state(&s));
}

#[test]
fn a_system_holds_a_bounded_number_of_markers_and_forces() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    for k in 0..MAX_MARKERS {
        assert_eq!(world.add_marker(0, Marker::new()), Some(k));
    }
    assert!(world.add_marker(0, Marker::new()).is_none());
    for k in 0..MAX_FORCES {
        assert_eq!(world.add_force(0, Force::new()), Some(k));
    }
    assert!(world.add_force(0, Force::new()).is_none());
}

#[test]
fn the_long_names_of_markers_and_forces_are_bounded() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let long = "x".repeat(4096);
    let marker = |name: &str| {
        let mut m = Marker::new();
        assert!(m.set_name(name));
        m
    };
    let mut force = Force::new();
    assert!(force.set_name(&long));
    for _ in 0..MAX_LONG_NAME_BYTES / long.len() - 1 {
        assert!(world.add_marker(0, marker(&long)).is_some());
    }
    let f = world.add_force(0, force.clone()).unwrap();
    // One more long name is refused in each way; a short one is not, and a renamed item gives its bytes back.
    let count = world.body_markers(0).len();
    assert!(world.add_marker(0, marker(&long)).is_none());
    assert!(world.add_force(0, force).is_none());
    let short = "y".repeat(SHORT_NAME);
    let m = world.add_marker(0, marker(&short)).unwrap();
    assert!(!world.edit_marker(m, |m| assert!(m.set_name(&long))));
    assert_eq!(world.marker(m).unwrap().info().name(), short);
    assert!(world.edit_force(f, |f| assert!(f.set_name(&long))));
    assert!(world.edit_force(f, |f| assert!(f.set_name("short"))));
    assert!(world.edit_marker(m, |m| assert!(m.set_name(&long))));
    assert!(!world.edit_force(f, |f| assert!(f.set_name(&long))));
    assert_eq!(world.body_markers(0).len(), count + 1);
    assert_eq!(world.force(f).unwrap().info().name(), "short");
}
