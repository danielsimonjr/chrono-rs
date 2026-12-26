//! ChCheckpoint::Save and Load of a whole system against the SYSTEM files of src/tests/rust/io-checkpoint-ascii.sh.
//! Tolerance, declared before the comparison: files are equal byte for byte and continued runs to the bit.
use chrono_rs::{
    chrono_checkpoint::BodyState,
    chrono_io::{
        checkpoint::{Checkpoint, Error, SystemState, Type as FileType},
        checkpoint_block::{CheckpointEntry, CheckpointWriter},
    },
    drive::Drive,
    joints::{Joint, Mode, Rotation},
    loads::{Bushing, Modulation},
    math::{Frame, Quat, Vec3},
    physics::{Body, CompiledQuirks, Force, Marker, System},
    timestepper::{ImplicitControls, TimestepperKind, Type},
};

const TABLE: &str = include_str!("io-checkpoint-ascii.txt");

fn case(name: &str) -> &'static str {
    let head = format!("@ {name}\n");
    let start = TABLE.find(&head).unwrap() + head.len();
    let end = TABLE[start..].find("@ ").map_or(TABLE.len(), |n| start + n);
    &TABLE[start..end]
}

fn turn(angle: f64, x: f64, y: f64, z: f64) -> Quat {
    let axis = Vec3::new(x, y, z);
    Quat::from_axis_angle(axis * (1. / axis.norm()), angle)
}

/// ChQuaternion::Cross with its order of the sums, which decides the last digit of a file.
fn cross(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

/// `rate` is twice the derivative of the quaternion.
fn add(sys: &mut System, mass: f64, position: Vec3, rotation: Quat, velocity: Vec3, rate: Quat) {
    let mut body = Body::new(mass, position).unwrap();
    body.inertia = Vec3::new(0.2, 0.3, 0.45) * mass;
    // As in ChBody, the second derivative stays zero until the first step.
    body.set_rot_dt(rate).unwrap();
    let state = BodyState {
        position,
        orientation: rotation,
        velocity,
        orientation_rate: Quat::new(0.5 * rate.w, 0.5 * rate.x, 0.5 * rate.y, 0.5 * rate.z),
    };
    state.apply(&mut body).unwrap();
    sys.add_body(body);
}

/// A body with the angular velocity `spin` in its own axes, in rad/s.
fn local(sys: &mut System, mass: f64, p: Vec3, q: Quat, v: Vec3, spin: Vec3) {
    let rate = cross(q, Quat::from_scalar_vector(0., spin));
    add(sys, mass, p, q, v, rate);
}

fn rods() -> System {
    let v = Vec3::new;
    let none = Quat::IDENTITY;
    let mut sys = System::new(v(0.3, -9.81, 0.7));
    local(&mut sys, 1., Vec3::ZERO, none, Vec3::ZERO, Vec3::ZERO);
    sys.body_mut(0).unwrap().fixed = true;
    let (p, q) = (v(0.8, -0.1, 0.2), turn(0.7, 1., 2., -1.));
    local(&mut sys, 1.5, p, q, v(0., 0.4, 0.8), v(1.5, -0.5, 2.5));
    let (p, q) = (v(-2., 1., 0.5), turn(-1.1, 0., 1., 3.));
    local(&mut sys, 2., p, q, v(0.1, 3., -0.2), v(3., 0.2, -0.4));
    let p = v(1.9, -0.4, 0.1);
    local(&mut sys, 0.7, p, none, Vec3::ZERO, v(-1., 2., 0.5));
    for (a, b, pa, pb) in [
        (0, 1, Vec3::ZERO, v(0.8, -0.1, 0.2)),
        (1, 3, v(0.9, -0.1, 0.2), v(1.8, -0.4, 0.1)),
    ] {
        let length = (pa - pb).norm();
        let rod = Joint::distance_at(a, b, pa, pb, length, Mode::Rod, sys.bodies()).unwrap();
        sys.joints.push(rod);
    }
    sys
}

fn rigid() -> System {
    let v = Vec3::new;
    let mut sys = rods();
    let q = turn(0.4, 2., -1., 1.);
    local(
        &mut sys,
        1.2,
        v(0., 0.5, 2.),
        q,
        Vec3::ZERO,
        v(0.5, 1., -0.25),
    );
    let w = sys.bodies()[4].angular_velocity;
    sys.body_mut(4).unwrap().velocity = w.cross(v(0., 0.5, 0.));
    let q = turn(-0.9, 1., 1., 5.);
    let rate = cross(Quat::from_scalar_vector(0., w), q);
    add(
        &mut sys,
        0.4,
        v(0.1, 1., 2.3),
        q,
        w.cross(v(0.1, 1., 0.3)),
        rate,
    );
    let frame = Frame::new(v(0., 0., 2.), turn(0.3, 1., 0., 0.));
    let ball = Joint::lock_spherical_frame(4, 0, frame, sys.bodies()).unwrap();
    let mut lock = Joint::weld_at(4, 5, v(0.1, 0.9, 2.2), sys.bodies()).unwrap();
    if let Joint::Anchored { rotation, .. } = &mut lock {
        let axes = turn(-0.6, 0., 1., 0.);
        let local = |i: usize| sys.bodies()[i].orientation.conjugate() * axes;
        *rotation = Rotation::LockFixed {
            marker_a: local(4),
            marker_b: local(5),
        };
    }
    sys.joints.extend([ball, lock]);
    sys
}

/// A spring, a torsion link and a revolute joint, added in this order.
fn springs() -> System {
    let v = Vec3::new;
    let none = Quat::IDENTITY;
    let mut sys = System::new(v(0., -9.8, 0.));
    local(&mut sys, 1., Vec3::ZERO, none, Vec3::ZERO, Vec3::ZERO);
    sys.body_mut(0).unwrap().fixed = true;
    local(&mut sys, 1., Vec3::ZERO, none, Vec3::ZERO, v(0., 0., 130.));
    let p = v(1.2, -0.5, 0.3);
    local(&mut sys, 1., p, none, Vec3::ZERO, v(0.5, 0.25, -1.));
    sys.add_link(chrono_rs::physics::Spring {
        a: 2,
        b: 0,
        local_a: Vec3::ZERO,
        local_b: v(1., 1., 0.),
        rest_length: 1.,
        stiffness: 50.,
        damping: 0.,
    })
    .unwrap();
    let z = v(0., 0., 1.);
    sys.add_torsion(1, 0, z, 1., 0., 0.).unwrap();
    let hinge = Joint::lock_revolute(1, 0, Frame::IDENTITY, sys.bodies()).unwrap();
    sys.joints.push(hinge);
    sys
}

fn with(mut sys: System, kind: Type) -> System {
    sys.set_timestepper_type(kind).unwrap();
    if kind == Type::Hht {
        let controls = ImplicitControls {
            max_iterations: 50,
            state_tolerance: 1e-7,
            multiplier_tolerance: 1e-7,
            ..Default::default()
        };
        let kind = TimestepperKind::Hht { alpha: -0.2 };
        sys.set_implicit_stepper(kind, controls).unwrap();
    }
    sys
}

struct Scene {
    name: &'static str,
    make: fn() -> System,
    steps: usize,
    h: f64,
}

const SCENES: [Scene; 5] = [
    Scene {
        name: "start",
        make: rigid,
        steps: 0,
        h: 1e-2,
    },
    Scene {
        name: "rigid",
        make: rigid,
        steps: 40,
        h: 1e-2,
    },
    Scene {
        name: "newmark",
        make: || with(rods(), Type::Newmark),
        steps: 12,
        h: 1e-2,
    },
    Scene {
        name: "hht",
        make: || with(rods(), Type::Hht),
        steps: 25,
        h: 1e-2,
    },
    Scene {
        name: "springs",
        make: springs,
        steps: 60,
        h: 1e-3,
    },
];

fn state_bits(sys: &System) -> Vec<u64> {
    let body = |b: &Body| {
        let (p, q, v) = (b.position, b.orientation, b.velocity);
        let (w, a, e) = (b.angular_velocity, b.acceleration, b.angular_acceleration);
        [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, e.x,
            e.y, e.z,
        ]
    };
    let mut out: Vec<f64> = sys.bodies().iter().flat_map(body).collect();
    out.push(sys.time());
    out.into_iter().map(f64::to_bits).collect()
}

fn run(sys: &mut System, steps: usize, h: f64) {
    for _ in 0..steps {
        sys.step(h).unwrap();
    }
}

#[test]
fn a_loaded_file_of_cpp_is_written_again_byte_for_byte() {
    for scene in SCENES {
        let text = case(&format!("system-{}", scene.name));
        let mut sys = (scene.make)();
        sys.load_checkpoint(text).unwrap();
        assert_eq!(sys.save_checkpoint().unwrap(), text, "{}", scene.name);
    }
}

#[test]
fn a_new_system_writes_the_file_of_cpp() {
    assert_eq!(rigid().save_checkpoint().unwrap(), case("system-start"));
}

#[test]
fn a_restored_system_continues_to_the_bit() {
    for Scene {
        name,
        make,
        steps,
        h,
    } in SCENES
    {
        for before in [1, steps] {
            let mut sys = make();
            run(&mut sys, before, h);
            let text = sys.save_checkpoint().unwrap();
            let mut copy = make();
            copy.load_checkpoint(&text).unwrap();
            assert_eq!(state_bits(&copy), state_bits(&sys), "{name} {before}");
            assert_eq!(copy.save_checkpoint().unwrap(), text, "{name} {before}");
            for step in 0..20 {
                run(&mut sys, 1, h);
                run(&mut copy, 1, h);
                assert_eq!(
                    state_bits(&copy),
                    state_bits(&sys),
                    "{name} {before} {step}"
                );
            }
            assert_eq!(
                copy.save_checkpoint().unwrap(),
                sys.save_checkpoint().unwrap()
            );
        }
    }
}

/// The largest relative difference, or the absolute one below 1.
fn far(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    let far = |(a, b): (&f64, &f64)| (a - b).abs() / b.abs().max(1.);
    a.iter().zip(b).map(far).fold(0., f64::max)
}

#[test]
fn a_loaded_file_of_cpp_continues_as_cpp() {
    // Measured: 6.1e-14, a speed of the rods with Newmark; the positions and rotations are within 8.1e-15. The step
    // divides the position error of a constraint by beta h^2 (ChTimestepperImplicit.cpp:1026), so the rounding of a
    // position goes into the speeds: one unit in the last place of one coordinate of the file moves them by 2.5e-13.
    const TOLERANCE: f64 = 6e-13;
    const POSE: f64 = 8e-14;
    for Scene { name, make, h, .. } in SCENES {
        let mut sys = make();
        sys.load_checkpoint(case(&format!("system-{name}")))
            .unwrap();
        run(&mut sys, 20, h);
        for (body, row) in sys
            .bodies()
            .iter()
            .zip(case(&format!("end-{name}")).lines())
        {
            let c: Vec<f64> = row.split(' ').map(|w| w.parse().unwrap()).collect();
            let (p, q, v) = (body.position, body.orientation, body.velocity);
            let w = q.conjugate().rotate(body.angular_velocity);
            let own = [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ];
            let error = far(&own, &c);
            assert!(error <= TOLERANCE, "{name} {error:e}");
            let pose = far(&own[..7], &c[..7]);
            assert!(pose <= POSE, "{name} pose {pose:e}");
        }
    }
}

fn read(text: &str) -> SystemState {
    let mut file = Checkpoint::new(FileType::System, false);
    file.read_file(text).unwrap();
    let [np, nv] = file.counts();
    file.load_state(np, nv).unwrap()
}

#[test]
fn a_run_reaches_the_values_of_the_file_of_cpp() {
    for Scene {
        name,
        make,
        steps,
        h,
    } in SCENES
    {
        let mut sys = make();
        run(&mut sys, steps, h);
        let own = read(&sys.save_checkpoint().unwrap());
        let cpp = read(case(&format!("system-{name}")));
        let (a, b) = (own.internal.unwrap(), cpp.internal.unwrap());
        let (ha, hb) = (a.history.unwrap(), b.history.unwrap());
        // The revolute joint of the scene "springs" carries the weight of the wheel.
        if name == "springs" {
            assert_eq!(hb.multipliers, [0., 9.8, 0., 0., 0.]);
        }
        // Measured: 1.5e-14, 2.0e-13, 3.1e-12 and 5.3e-12.
        for (what, error, tolerance) in [
            ("x", far(&own.x, &cpp.x), 1.5e-13),
            ("v", far(&own.v, &cpp.v), 2e-12),
            ("a", far(&a.acceleration, &b.acceleration), 3e-11),
            ("L", far(&ha.multipliers, &hb.multipliers), 5e-11),
        ] {
            assert!(error <= tolerance, "{name} {what} {error:e}");
        }
        // The turns of the torsion link and the history of HHT.
        assert_eq!(
            (ha.timestepper, ha.stepper),
            (hb.timestepper, hb.stepper),
            "{name}"
        );
        let [own, cpp] = [&a.items, &b.items].map(|items| {
            let number = |e: &CheckpointEntry| match e {
                CheckpointEntry::Number(v) => *v,
                other => panic!("{other:?}"),
            };
            items.entries().iter().map(number).collect::<Vec<_>>()
        });
        // Measured: 3.8e-12, a second derivative of a quaternion.
        let error = far(&own, &cpp);
        assert!(error <= 3e-11, "{name} items {error:e}");
    }
}

/// An elastic bushing between body `a` and the ground.
fn elastic(sys: &System, a: usize) -> Bushing {
    let diagonal =
        |v: f64| std::array::from_fn(|i| std::array::from_fn(|j| if i == j { v } else { 0. }));
    let frame = Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY);
    Bushing::new(a, 0, frame, diagonal(1e2), diagonal(1.), sys.bodies()).unwrap()
}

/// Every supported kind of content, some of it removed again.
fn every() -> System {
    let v = Vec3::new;
    let mut sys = springs();
    let (x, y, z) = (v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.));
    // Bodies 3 to 9, one of them fixed and turning, and one removed.
    for i in 0..7 {
        let p = v(3. + f64::from(i), 0., 0.2);
        let spin = v(0.3, -0.2, 0.1 * f64::from(i));
        local(
            &mut sys,
            1.5,
            p,
            turn(0.3, 1., 2., f64::from(i)),
            v(0., 0.1, 0.),
            spin,
        );
    }
    sys.body_mut(6).unwrap().fixed = true;
    let at = |i: usize| v(i as f64, 0.1, 0.2);
    let b = sys.bodies().to_vec();
    let max = Joint::distance_at(9, 0, at(9), at(8), 1., Mode::MaxDistance, &b);
    sys.add_torsion(3, 0, y, 2., 0.1, 0.).unwrap();
    for joint in [
        Joint::spherical(3, 0, at(3), &b),
        Joint::revolute(3, 4, at(4), z, &b),
        Joint::universal(4, 5, at(5), y, z, &b),
        Joint::weld(8, 6, &b),
        Joint::prismatic(5, 6, at(6), x, &b),
        max,
    ] {
        sys.joints.push(joint.unwrap());
    }
    sys.add_torsion(5, 0, x, 1., 0.2, 0.3).unwrap();
    sys.add_spring(9, 0, 5., 20., 0.5).unwrap();
    assert!(sys.remove_torsion(1) && sys.remove_joint(4) && sys.remove_body(8));

    let mount = elastic(&sys, 7);
    sys.add_bushing(mount).unwrap();
    let mut marker = Marker::new();
    let ramp = Modulation::Ramp {
        intercept: 0.1,
        slope: 0.5,
    };
    assert!(marker.set_motion_law(0, ramp));
    sys.add_marker(9, marker).unwrap();
    let mut force = Force::new();
    assert!(force.set_law(6, ramp));
    let force = sys.add_force(9, force).unwrap();
    assert!(sys.set_force_magnitude(force, 3.));
    sys
}

#[test]
fn every_supported_content_continues_to_the_bit() {
    let (h, steps) = (1e-3, 30);
    let mut sys = every();
    run(&mut sys, steps, h);
    let text = sys.save_checkpoint().unwrap();
    // Bodies 1, 2, 3, 4, 5, 7 and 9 of 10; 5 + 3 + 5 + 4 + 5 + 1 constraints.
    let state = read(&text);
    assert_eq!((state.x.len(), state.v.len()), (49, 42));
    let internal = state.internal.unwrap();
    assert_eq!(internal.history.unwrap().multipliers.len(), 23);
    // 9 bodies, and the first and the third torsion link at the places 1 and 8 of the list.
    let entries = internal.items.entries();
    let number = |i: usize| match entries[i] {
        CheckpointEntry::Number(v) => v,
        ref other => panic!("{other:?}"),
    };
    assert_eq!(number(0), 11.);
    assert_eq!([number(1 + 90), number(1 + 94)], [10., 17.]);

    let mut copy = every();
    copy.load_checkpoint(&text).unwrap();
    let marker = |s: &System| s.marker(0).unwrap().abs_frame();
    let force = |s: &System| s.force(0).unwrap().state();
    for step in 0..30 {
        assert_eq!(state_bits(&copy), state_bits(&sys), "{step}");
        assert_eq!(marker(&copy), marker(&sys), "{step}");
        assert_eq!(force(&copy), force(&sys), "{step}");
        run(&mut sys, 1, h);
        run(&mut copy, 1, h);
    }
}

/// The universal joint with the frame of ChMultiLink is a ChLinkUniversal in the file: 4 constraints.
#[test]
fn the_compiled_universal_joint_continues_to_the_bit() {
    let v = Vec3::new;
    let build = || {
        let mut sys = springs();
        local(
            &mut sys,
            1.5,
            v(3., 0., 0.2),
            turn(0.3, 1., 2., 0.),
            v(0., 0.1, 0.),
            v(0.3, -0.2, 0.1),
        );
        let b = sys.bodies().to_vec();
        // Axes that are neither unit vectors nor perpendicular, as ChMultiLink makes them.
        let (a, c) = (v(0., 1.001, 0.002), v(0.001, 0., 0.999));
        let joint = Joint::universal_compiled(3, 0, v(3., 0.1, 0.2), a, c, &b).unwrap();
        assert!(matches!(
            joint,
            Joint::Anchored {
                rotation: Rotation::UniversalMarkers { .. },
                ..
            }
        ));
        sys.joints.push(joint);
        sys
    };
    let (h, mut sys) = (1e-3, build());
    let count = |text: &str| {
        let internal = read(text).internal.unwrap();
        internal.history.unwrap().multipliers.len()
    };
    let mut plain = springs();
    run(&mut plain, 30, h);
    run(&mut sys, 30, h);
    let text = sys.save_checkpoint().unwrap();
    assert_eq!(count(&text), count(&plain.save_checkpoint().unwrap()) + 4);
    let mut copy = build();
    copy.load_checkpoint(&text).unwrap();
    for step in 0..30 {
        assert_eq!(state_bits(&copy), state_bits(&sys), "{step}");
        run(&mut sys, 1, h);
        run(&mut copy, 1, h);
    }
}

/// Two spheres that fall on a fixed one. The file has no contacts, as in C++, and no step starts from the last ones.
#[test]
fn a_system_with_contacts() {
    let make = || {
        let mut sys = System::new(Vec3::new(0., -9.81, 0.));
        for (i, y) in [0., 0.99, 1.985].into_iter().enumerate() {
            let mut body = Body::new(1., Vec3::new(0.1 * i as f64, y, 0.)).unwrap();
            body.radius = 0.5;
            body.fixed = i == 0;
            body.angular_velocity = Vec3::new(0., 0.3 * i as f64, 1.);
            sys.add_body(body);
        }
        sys
    };
    let mut sys = make();
    run(&mut sys, 15, 1e-3);
    assert!(sys.contacts().unwrap().len() >= 2);
    let mut copy = make();
    copy.load_checkpoint(&sys.save_checkpoint().unwrap())
        .unwrap();
    for step in 0..20 {
        assert_eq!(state_bits(&copy), state_bits(&sys), "{step}");
        run(&mut sys, 1, 1e-3);
        run(&mut copy, 1, 1e-3);
    }
}

/// A body may hold a rotation of another length than 1, and a load of a mesh on a body stays with the system.
#[test]
fn a_rotation_without_unit_length_and_a_mesh() {
    let make = || {
        let mut sys = rods();
        let body = sys.body_mut(2).unwrap();
        let Quat { w, x, y, z } = body.orientation;
        body.orientation = Quat::new(2. * w, 2. * x, 2. * y, 2. * z);
        let corners = vec![Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)];
        sys.add_body_mesh(1, corners, vec![[0, 1, 2]]).unwrap();
        sys
    };
    let sys = make();
    let text = sys.save_checkpoint().unwrap();
    let mut copy = make();
    copy.load_checkpoint(&text).unwrap();
    assert_eq!(state_bits(&copy), state_bits(&sys));
    assert!(copy.mesh_state(0).is_some() && copy.mesh_state(0) == sys.mesh_state(0));
    assert!(copy.load_checkpoint("SYSTEM").is_err());
    assert_eq!(copy.mesh_state(0), sys.mesh_state(0));
}

#[test]
fn every_timestepper_continues_to_the_bit() {
    for kind in [
        Type::EulerExplicitII,
        Type::RungeKutta,
        Type::Heun,
        Type::Leapfrog,
        Type::EulerImplicit,
        Type::EulerImplicitLinearized,
        Type::EulerImplicitProjected,
        Type::Trapezoidal,
        Type::TrapezoidalLinearized,
        Type::Newmark,
        Type::Hht,
    ] {
        let mut sys = with(rods(), kind);
        run(&mut sys, 12, 1e-3);
        let text = sys.save_checkpoint().unwrap();
        let mut copy = with(rods(), kind);
        copy.load_checkpoint(&text).unwrap();
        run(&mut sys, 12, 1e-3);
        run(&mut copy, 12, 1e-3);
        assert_eq!(state_bits(&copy), state_bits(&sys), "{kind:?}");
        // Another type takes the states and starts its own history.
        let mut other = rods();
        other.load_checkpoint(&text).unwrap();
        run(&mut other, 1, 1e-3);
    }
}

#[test]
fn older_files_and_further_lines() {
    let new = read(case("system-rigid"));
    for name in ["old-states", "old-internal"] {
        let mut sys = rigid();
        sys.load_checkpoint(case(name)).unwrap();
        let own = read(&sys.save_checkpoint().unwrap());
        assert_eq!(own.x, new.x, "{name}");
        // Measured: 4.4e-16 without the derivatives of the quaternions.
        assert!(far(&own.v, &new.v) <= 4e-15, "{name}");
        let a = |s: &SystemState| s.internal.as_ref().unwrap().acceleration.clone();
        assert_eq!(a(&own) == a(&new), name == "old-internal");
    }
    // The port adds a line that C++ does not read. Without it the state is as close as rounding allows.
    assert!(case("errors").contains("\nfurther-line none\n"));
    let mut sys = rigid();
    run(&mut sys, 40, 1e-2);
    let text = sys.save_checkpoint().unwrap();
    let end = text.trim_end().rfind('\n').unwrap() + 1;
    assert_eq!(
        text.lines().count(),
        case("system-rigid").lines().count() + 1
    );
    let mut copy = rigid();
    copy.load_checkpoint(&text[..end]).unwrap();
    assert_ne!(state_bits(&copy), state_bits(&sys));
    let [a, b] = [&copy, &sys].map(|s| {
        let bits = state_bits(s);
        bits.into_iter().map(f64::from_bits).collect::<Vec<_>>()
    });
    assert!(far(&a, &b) <= 1e-14);
}

#[test]
fn refused_files_leave_the_system() {
    let good = case("system-rigid");
    let mut sys = rigid();
    run(&mut sys, 3, 1e-2);
    let before = (state_bits(&sys), sys.save_checkpoint().unwrap());
    let mut refuse = |text: &str, message: Option<&str>| {
        let error = sys.load_checkpoint(text).unwrap_err();
        if let Some(name) = message {
            let line = case("errors")
                .lines()
                .find(|l| l.split(' ').next() == Some(name));
            assert_eq!(error.to_string(), line.unwrap()[name.len() + 1..]);
        }
        assert_eq!((state_bits(&sys), sys.save_checkpoint().unwrap()), before);
    };
    refuse(case("system-hht"), Some("states"));
    refuse(case("component-every"), Some("file-type"));
    refuse("", None);
    refuse(
        &(good[..good.trim_end().rfind(' ').unwrap()].to_owned() + "\n"),
        Some("truncated"),
    );
    // A quaternion that has no unit length, a negative time and a value that is not finite.
    refuse(&good.replacen("0.93", "0.13", 1), None);
    let time = good.lines().nth(1).unwrap();
    refuse(&good.replacen(time, "-1", 1), None);
    let speed = good.lines().nth(38).unwrap();
    refuse(&good.replacen(speed, "nan", 1), None);
    // A derivative of the quaternion of body 1 that is not tangent to it.
    for rate in [1e300, 1.] {
        let mut state = read(good);
        let items = &mut state.internal.as_mut().unwrap().items;
        let mut entries = items.entries().to_vec();
        entries[13] = CheckpointEntry::Number(rate);
        *items = CheckpointWriter::from_entries(entries).unwrap();
        let mut file = Checkpoint::new(FileType::System, false);
        file.save_state(&state).unwrap();
        refuse(&file.write_file(), None);
    }
    // The further line: malformed, another count of bodies, a flag that is none, a spin of another state.
    let own = &before.1;
    let end = own.trim_end().rfind('\n').unwrap() + 1;
    let line = &own[end..];
    for bad in [
        "x\n".to_owned(),
        "1 5\n".to_owned(),
        line.replacen("12 ", "11 ", 1),
    ] {
        refuse(&format!("{}{bad}", &own[..end]), None);
    }
    refuse(&format!("{good}{line}"), None);

    // One constraint less.
    let mut sys = rigid();
    assert!(sys.remove_joint(3));
    let error = sys.load_checkpoint(good).unwrap_err();
    assert_eq!(error, Error::Constraints);
    // The winding of a torsion link.
    let turned = case("system-springs");
    let mut sys = springs();
    let angle = "-1.5064217351435454";
    assert!(turned.contains(&format!("4 2 -1 {angle} ")));
    let before = state_bits(&sys);
    assert!(sys
        .load_checkpoint(&turned.replacen(angle, "-3.2", 1))
        .is_err());
    for turns in ["2147483648", "-1e300"] {
        let bad = turned.replacen("4 2 -1 ", &format!("4 2 {turns} "), 1);
        assert!(sys.load_checkpoint(&bad).is_err(), "{turns}");
    }
    assert_eq!(state_bits(&sys), before);
    // The history of an implicit timestepper.
    let mut sys = with(rods(), Type::Hht);
    let hht = case("system-hht");
    let at = hht.rfind(" 12 2 ").unwrap() + 6;
    for bad in ["0 8", "-1 8", "0.01 -1", "0.01 1e300", "0.01"] {
        let bad = format!("{}{bad}\n", &hht[..at]);
        assert!(sys.load_checkpoint(&bad).is_err(), "{bad}");
    }
}

/// `text` with the token `at` of its last line, counted from the end, replaced by `token`.
fn with_token(text: &str, at: usize, token: &str) -> String {
    let start = text.trim_end().rfind('\n').unwrap() + 1;
    let mut tokens: Vec<&str> = text[start..].split_ascii_whitespace().collect();
    let i = tokens.len() - 1 - at;
    tokens[i] = token;
    format!("{}{}\n", &text[..start], tokens.join(" "))
}

/// Numbers of the last line that [std::stod] takes and that are no state, each in a file that is otherwise good.
#[test]
fn a_number_that_is_no_state_is_refused() {
    let good = case("system-springs");
    // From the end: the successes, the step size, the size 2, the type, five multipliers, 5 and 1, the angle and the turns.
    for (at, bad) in [
        (0, &["nan", "-1", "1.5", "1e400"][..]),
        (1, &["nan", "inf", "0x10", "1e400"]),
        (3, &["nan", "7.5", "1e300"]),
        (4, &["nan", "inf", "-inf", "1e400", "1e-400"]),
        (7, &["nan", "infinity"]),
        (11, &["nan", "4"]),
        (12, &["nan", "-0.5", "1.5", "inf", "2147483648"]),
    ] {
        for token in bad {
            let mut sys = with(springs(), Type::EulerImplicitLinearized);
            run(&mut sys, 3, 1e-3);
            let before = (state_bits(&sys), sys.save_checkpoint().unwrap());
            let result = sys.load_checkpoint(&with_token(good, at, token));
            assert!(result.is_err(), "token {at} {token}");
            assert_eq!((state_bits(&sys), sys.save_checkpoint().unwrap()), before);
        }
    }
    assert_eq!(with_token(good, 0, "0"), good.trim_end().to_owned() + "\n");
}

/// A file cut at any byte gives an error or, at the end of the states, a file of the older layout: never other numbers.
#[test]
fn a_cut_file_is_refused() {
    let mut sys = springs();
    run(&mut sys, 3, 1e-3);
    let good = sys.save_checkpoint().unwrap();
    let lines: Vec<usize> = good.match_indices('\n').map(|(i, _)| i + 1).collect();
    let mut target = springs();
    let before = state_bits(&target);
    for end in 0..good.len() {
        // Behind the coordinates, the accelerations and internal state, and the further line.
        if lines[3 + 14 + 12 - 1..].contains(&end) {
            continue;
        }
        assert!(target.load_checkpoint(&good[..end]).is_err(), "{end}");
        assert_eq!(state_bits(&target), before, "{end}");
    }
    // Lines behind the last one.
    for more in ["1\n", "\n1\n", "\n\nx"] {
        assert!(target.load_checkpoint(&(good.clone() + more)).is_err());
    }
    target.load_checkpoint(&(good.clone() + "\n \n")).unwrap();
    assert_eq!(state_bits(&target), state_bits(&sys));
}

#[test]
fn content_without_a_place_in_the_file_is_refused() {
    let refuse = |name: &str, change: &dyn Fn(&mut System)| {
        let mut sys = rods();
        let text = sys.save_checkpoint().unwrap();
        change(&mut sys);
        let error = Error::Unsupported(name.to_owned());
        assert_eq!(sys.save_checkpoint(), Err(error.clone()));
        assert_eq!(sys.load_checkpoint(&text), Err(error));
    };
    refuse("Sleeping body", &|s| s.set_sleeping_allowed(true));
    refuse("Feeder", &|s| assert!(s.add_feeder(1).is_some()));
    refuse("Finite element mesh", &|s| {
        let mesh = chrono_rs::ancf_core::Mesh::new_mixed([0.; 3]).unwrap();
        assert!(s.add_mesh(mesh).is_some());
    });
    refuse("Compiled quirk", &|s| {
        s.set_compiled_quirks(CompiledQuirks {
            cached_weight: true,
            ..Default::default()
        });
    });
    refuse("Joint", &|s| {
        let (z, b) = (Vec3::new(0., 0., 1.), s.bodies().to_vec());
        let drive = Drive::rotation(2, 0, z, 1., None, &b).unwrap();
        s.joints.push(Joint::Drive(drive));
    });
    refuse("Plastic bushing", &|s| {
        let mut mount = elastic(s, 2);
        for i in 3..6 {
            (mount.stiffness[i][i], mount.damping[i][i]) = (0., 0.);
        }
        mount.yield_force = Some(Vec3::new(1., 1., 1.));
        assert!(s.add_bushing(mount).is_some());
    });
}

/// The line of the internal states of another system: the states fit, the accelerations do not.
#[test]
fn another_number_of_accelerations_is_refused() {
    let saved = |mut sys: System| {
        run(&mut sys, 3, 1e-2);
        sys.save_checkpoint().unwrap()
    };
    let (text, other) = (saved(rigid()), saved(rods()));
    let load = |internal: &str| {
        let mut file = Checkpoint::new(FileType::System, false);
        file.read_file(internal).unwrap();
        let [np, nv] = file.counts();
        file.load_state(np, nv).map(|_| ())
    };
    let split = |text: &str| {
        let sum: usize = text
            .lines()
            .nth(2)
            .unwrap()
            .split(' ')
            .map(|n| n.parse::<usize>().unwrap())
            .sum();
        let lines: Vec<_> = text.lines().map(str::to_owned).collect();
        (lines[..3 + sum].join("\n"), lines[3 + sum].clone())
    };
    let ((states, own), (_, line)) = (split(&text), split(&other));
    assert_eq!(load(&format!("{states}\n{own}\n")), Ok(()));
    assert_eq!(
        load(&format!("{states}\n{line}\n")),
        Err(Error::Accelerations)
    );
}

/// The loads of the joints are those of the last step, which a file does not have.
#[test]
fn a_restored_system_has_no_loads_of_the_last_step() {
    let mut sys = every();
    run(&mut sys, 3, 1e-3);
    let text = sys.save_checkpoint().unwrap();
    let kept = |s: &System| {
        let ids = 0..s.joints.len();
        let slides = ids.clone().filter(|&i| s.prismatic_reactions(i).is_some());
        [
            slides.count(),
            ids.filter(|&i| s.universal_reactions(i).is_some()).count(),
        ]
    };
    assert_eq!(kept(&sys), [1, 1]);
    sys.load_checkpoint(&text).unwrap();
    assert_eq!(kept(&sys), [0, 0]);
}

#[test]
fn a_loaded_file_drops_the_multipliers_of_the_earlier_step() {
    let mut saved = springs();
    saved.step(1e-3).unwrap();
    let text = saved.save_checkpoint().unwrap();
    let mut fresh = springs();
    fresh.load_checkpoint(&text).unwrap();
    let mut stepped = springs();
    for _ in 0..60 {
        stepped.step(1e-3).unwrap();
    }
    stepped.load_checkpoint(&text).unwrap();
    assert_eq!(
        stepped.state_gather_reactions().unwrap(),
        fresh.state_gather_reactions().unwrap()
    );
}

fn multipliers(sys: &System) -> Vec<f64> {
    let internal = read(&sys.save_checkpoint().unwrap()).internal.unwrap();
    internal.history.unwrap().multipliers
}

/// The system keeps the multipliers of a file joint by joint until the next step, also after the removal of a joint.
#[test]
fn each_joint_keeps_the_multipliers_of_the_file() {
    let mut sys = every();
    run(&mut sys, 3, 1e-3);
    let mut state = read(&sys.save_checkpoint().unwrap());
    let history = state.internal.as_mut().unwrap().history.as_mut().unwrap();
    let count = history.multipliers.len();
    history.multipliers = (1..=count).map(|i| i as f64).collect();
    let given = history.multipliers.clone();
    let mut file = Checkpoint::new(FileType::System, false);
    file.set_time(sys.time()).unwrap();
    file.save_state(&state).unwrap();
    let text = file.write_file();
    sys.load_checkpoint(&text).unwrap();
    assert_eq!(multipliers(&sys), given);

    // Without the first joint the other joints keep their own values.
    let mut fewer = sys.clone();
    let first = fewer.joints[0];
    let rows = fewer.load_constraint_jacobians().unwrap();
    let rows = rows.iter().filter(|r| r.joint == 0).count();
    assert!(rows > 0, "{first:?}");
    assert!(fewer.remove_joint(0));
    assert_eq!(multipliers(&fewer), given[rows..]);

    // Scattered multipliers and those of a step replace all values of the file.
    let mut scattered = sys.clone();
    let zeros = vec![0.; scattered.load_constraint_jacobians().unwrap().len()];
    scattered.state_scatter_reactions(&zeros).unwrap();
    assert!(multipliers(&scattered).iter().all(|&l| l == 0.));
    run(&mut sys, 1, 1e-3);
    let stepped = multipliers(&sys);
    assert!(given.iter().zip(&stepped).all(|(a, b)| a != b));
}

/// ChCheckpoint::Load scatters the multipliers of the file, so the reaction of a lock joint is there without a step.
#[test]
fn a_loaded_file_gives_the_reaction_of_a_lock_joint() {
    let expected = [0., 9.8, 0., 0., 0.];
    let mut sys = springs();
    sys.load_checkpoint(case("system-springs")).unwrap();
    assert_eq!(multipliers(&sys), expected);
    assert_eq!(sys.state_gather_reactions().unwrap(), expected);
    let reaction = sys.link_reaction(0).unwrap();
    assert_eq!(reaction.multipliers, expected);
    let mut stepped = springs();
    run(&mut stepped, 60, 1e-3);
    let own = stepped.link_reaction(0).unwrap();
    for (a, b) in reaction.loads.iter().zip(&own.loads) {
        // Measured: 0 N and 0 N m. The bound is one unit in the last place of 9.8.
        assert!((a.force - b.force).norm() <= 2e-15, "{a:?} {b:?}");
        assert!((a.center_torque - b.center_torque).norm() <= 2e-15);
    }
}
