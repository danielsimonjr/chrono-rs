//! The added mass of ChPreciceAdapterMbs against the compiled adapter
//! (src/tests/rust/precice-mbs-am.sh, which lists the cases): SetAddedMassBlocks
//! with a matrix and with a BEMIO file, SetAddedMassFrame,
//! SetAddedMassReferencePoints and OnReadDataAM. Rows as in precice_mbs.rs.
use chrono_rs::joints::Joint;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::{Body, System};
use chrono_rs::precice::{Adapter, AddedMassFrame, Error, Mbs, Script, ScriptedPartner, Trace};
use std::cell::RefCell;
use std::rc::Rc;

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

/// |a - b| <= TOL (1 + |b|), as in precice_mbs.rs.
const TOL: f64 = 1e-12;

/// Bound of the case with a joint: the joint solver stops at a velocity
/// residual of 1e-10 per step, where the C++ factorizes the matrix.
const JOINT_TOL: f64 = 1e-9;

const POINTS: [Vec3; 2] = [Vec3::new(0.3, -0.1, 0.2), Vec3::new(-0.15, 0.25, 0.4)];

fn text(name: &str) -> String {
    std::fs::read_to_string(format!("{ROOT}/tests/precice/{name}")).unwrap()
}

/// `block` of the generator.
fn blocks(count: usize) -> Vec<Vec<f64>> {
    let value = |r: usize, c: usize| {
        if r == c {
            300. + 25. * r as f64
        } else {
            8. * ((3 * r + 5 * c) % 7) as f64 - 20.
        }
    };
    (0..count)
        .map(|b| {
            (0..72)
                .map(|k| value(6 * b + k / 12, k % 12))
                .collect::<Vec<_>>()
        })
        .collect()
}

/// `make_bodies` of the generator.
fn system() -> System {
    let mut s = System::new(Vec3::new(0., -9.81, 0.));
    let axis = Vec3::new(1., 1., 0.).normalized();
    for (mass, inertia, com, reference, v, w) in [
        (
            400.,
            Vec3::new(200., 250., 300.),
            Frame::new(
                Vec3::new(0.1, -0.2, 0.3),
                Quat::from_axis_angle(Vec3::Z, 0.4),
            ),
            Frame::new(
                Vec3::new(0.5, 1., -0.25),
                Quat::from_axis_angle(Vec3::X, 0.3),
            ),
            Vec3::new(0.2, -0.1, 0.05),
            Vec3::new(0.1, 0.3, -0.2),
        ),
        (
            250.,
            Vec3::new(150., 180., 120.),
            Frame::new(Vec3::new(-0.2, 0.1, 0.), Quat::IDENTITY),
            Frame::new(Vec3::new(1.5, 0.5, -0.3), Quat::from_axis_angle(axis, 0.6)),
            Vec3::new(-0.3, 0., 0.1),
            Vec3::new(0., -0.2, 0.4),
        ),
    ] {
        let mut b = Body::new(mass, Vec3::ZERO).unwrap();
        b.inertia = inertia;
        b.set_com_to_reference(com).unwrap();
        b.set_reference_to_world(reference).unwrap();
        b.velocity = v;
        b.angular_velocity = w;
        s.add_body(b);
    }
    s
}

#[derive(Clone)]
struct Case {
    xml: &'static str,
    blocks: usize,
    frame: AddedMassFrame,
    points: Vec<Vec3>,
    joint: bool,
    file: bool,
    iterations: usize,
}

fn case(id: usize) -> Case {
    let mut c = Case {
        xml: "mbs-am-static.xml",
        blocks: 2,
        frame: AddedMassFrame::Inertial,
        points: vec![],
        joint: false,
        file: false,
        iterations: 1,
    };
    match id {
        1 => (c.frame, c.points) = (AddedMassFrame::Body, POINTS.to_vec()),
        2 => (c.xml, c.blocks) = ("mbs-am.xml", 0),
        3 => (c.xml, c.points, c.iterations) = ("mbs-am.xml", POINTS.to_vec(), 3),
        5 => c.joint = true,
        6 => (c.file, c.points) = (true, vec![POINTS[0]]),
        7 => (c.file, c.frame) = (true, AddedMassFrame::Body),
        8 => c.points = vec![POINTS[0]],
        9 => c.blocks = 1,
        10 => c.xml = "mbs-am-none.xml",
        _ => {}
    }
    c
}

fn push(v: &mut Vec<f64>, a: Vec3) {
    v.extend([a.x, a.y, a.z]);
}

fn build(c: &Case) -> Mbs {
    let mut s = system();
    if c.joint {
        let frame = Frame::new(
            Vec3::new(1., 0.75, -0.25),
            Quat::from_axis_angle(Vec3::X, 0.5),
        );
        let j = Joint::lock_revolute(0, 1, frame, s.bodies()).unwrap();
        s.joints.push(j);
    }
    let mut mbs = Mbs::new(s, 0.05).unwrap();
    mbs.add_coupling_body(0, &[]).unwrap();
    if c.file {
        let h5 = format!("{ROOT}/../data/fsi-tdpf/sphere_5.0/sphere.h5");
        mbs.set_added_mass_file(&std::fs::read(h5).unwrap())
            .unwrap();
    } else {
        mbs.add_coupling_body(1, &[]).unwrap();
        if c.blocks > 0 {
            mbs.set_added_mass_blocks(&blocks(c.blocks)).unwrap();
        }
    }
    mbs.set_added_mass_frame(c.frame).unwrap();
    mbs.set_added_mass_reference_points(&c.points).unwrap();
    mbs
}

fn run(c: &Case) -> (Vec<Vec<f64>>, Option<Error>) {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let end = if c.iterations > 1 { 0.15 } else { 0.2 };
    let script = Script::reference(0.05, end, c.iterations, false);
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let mut mbs = build(c);
    let coupled = mbs.num_bodies();
    let t = trace.clone();
    mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
        let mut v = vec![2., time];
        for b in &s.bodies()[..coupled] {
            let a = b.accumulator(0).unwrap();
            push(&mut v, a.force);
            push(&mut v, a.torque);
        }
        t.borrow_mut().push(v);
    })));
    let t = trace.clone();
    mbs.set_after_step(Some(Box::new(move |s: &mut System, time, step| {
        let mut v = vec![5., time, step];
        for b in s.bodies() {
            let r = b.reference_moving_frame().frame;
            push(&mut v, r.position);
            v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
            push(&mut v, b.velocity);
            push(&mut v, b.angular_velocity);
        }
        t.borrow_mut().push(v);
    })));
    let result = (|| {
        let mut adapter = Adapter::new(&text(c.xml), "model_MBS")?;
        adapter.read_configuration_yaml(&text("mbs-am.yaml"))?;
        adapter.initialize(partner, &mut mbs)?;
        assert_eq!(mbs.added_mass().is_some(), c.xml != "mbs-am-none.xml");
        adapter.run(&mut mbs, 1000)?;
        adapter.finalize(&mut mbs)
    })();
    let rows = trace.borrow().clone();
    (rows, result.err())
}

#[test]
fn replay_matches_the_compiled_added_mass() {
    let csv = std::fs::read_to_string(format!("{ROOT}/tests/precice-mbs-am.csv")).unwrap();
    let mut cases = vec![Vec::new(); 11];
    for line in csv.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        cases[v[0] as usize].push(v[1..].to_vec());
    }
    assert_eq!(cases.iter().map(Vec::len).sum::<usize>(), 356);
    let mut worst = [0f64; 11];
    for (id, expected) in cases.iter().enumerate() {
        let (rows, error) = run(&case(id));
        if expected.last() == Some(&vec![99.]) {
            // The C++ throws after it registered the meshes.
            assert!(
                rows.is_empty() && error == Some(Error::AddedMass),
                "case {id}: {error:?}"
            );
            continue;
        }
        assert_eq!(error, None, "case {id}");
        assert_eq!(rows.len(), expected.len(), "case {id}");
        for (a, b) in rows.iter().zip(expected) {
            assert_eq!(a.len(), b.len(), "case {id}: {a:?} vs {b:?}");
            for (x, y) in a.iter().zip(b) {
                worst[id] = worst[id].max((x - y).abs() / (1. + y.abs()));
            }
        }
    }
    eprintln!("largest relative errors {worst:?}");
    for (id, e) in worst.iter().enumerate() {
        let bound = if case(id).joint { JOINT_TOL } else { TOL };
        assert!(*e <= bound, "case {id}: {worst:?}");
    }
}

/// The step with the added mass conserves the momentum of bodies and fluid:
/// without external loads and with the reference at the COM, (M + A) u of a
/// translating body stays constant, and a constant force F gives
/// a = (M + A)^-1 F. A contact is refused with the system unchanged.
#[test]
fn a_free_body_accelerates_with_its_total_mass() {
    let g = Vec3::new(1., -2., 3.);
    let mut a = vec![0.; 36];
    for (k, v) in [(0, 6.), (7, 8.), (14, 2.), (1, 1.), (6, 1.)] {
        a[k] = v;
    }
    for contact in [false, true] {
        let mut s = System::new(g);
        let mut b = Body::new(2., Vec3::ZERO).unwrap();
        b.radius = 0.5;
        b.velocity = Vec3::X;
        s.add_body(b);
        if contact {
            let mut floor = Body::new(1., Vec3::new(0., -0.99, 0.)).unwrap();
            floor.radius = 0.5;
            floor.fixed = true;
            s.add_body(floor);
        }
        s.set_nsc(Some(Default::default()));
        let mut mbs = Mbs::new(s, 0.05).unwrap();
        mbs.add_coupling_body(0, &[]).unwrap();
        mbs.set_added_mass_blocks(std::slice::from_ref(&a)).unwrap();
        let mut adapter = Adapter::new(&text("mbs-am-static.xml"), "").unwrap();
        adapter
            .read_configuration_yaml(&text("mbs-am.yaml"))
            .unwrap();
        let partner = ScriptedPartner::new(
            Script::reference(0.05, 0.1, 1, false),
            Rc::new(RefCell::new(Vec::new())),
        )
        .unwrap();
        adapter.initialize(partner, &mut mbs).unwrap();
        // Advance without the partner: no coupling loads.
        use chrono_rs::precice::Solver;
        let before = format!("{:?}", mbs.system().bodies());
        let r = Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.05);
        if contact {
            assert_eq!(r, Err(Error::Solver));
            assert_eq!(format!("{:?}", mbs.system().bodies()), before);
            assert_eq!(mbs.system().time(), 0.);
            continue;
        }
        r.unwrap();
        // (2 I + A) dv = 2 g h with A = [[6, 1, 0], [1, 8, 0], [0, 0, 2]].
        let (fx, fy, fz) = (2. * g.x * 0.05, 2. * g.y * 0.05, 2. * g.z * 0.05);
        let det = 8. * 10. - 1.;
        let dv = Vec3::new((10. * fx - fy) / det, (8. * fy - fx) / det, fz / 4.);
        let got = mbs.system().bodies()[0].velocity - Vec3::X;
        assert!((got - dv).norm() < 1e-15, "{got:?} vs {dv:?}");
    }
}

#[test]
fn invalid_added_mass_input_is_refused() {
    let mut mbs = build(&case(0));
    assert_eq!(
        mbs.set_added_mass_blocks(&[vec![f64::NAN; 72]]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        mbs.set_added_mass_reference_points(&[Vec3::new(f64::INFINITY, 0., 0.)]),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        mbs.set_added_mass_file(b"not HDF5"),
        Err(Error::InvalidInput)
    );
    // sphere.h5 has one body, the participant two.
    let h5 = std::fs::read(format!("{ROOT}/../data/fsi-tdpf/sphere_5.0/sphere.h5")).unwrap();
    assert_eq!(mbs.set_added_mass_file(&h5), Err(Error::InvalidInput));
    let mut adapter = Adapter::new(&text("mbs-am.xml"), "").unwrap();
    adapter
        .read_configuration_yaml(&text("mbs-am.yaml"))
        .unwrap();
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(Script::reference(0.05, 0.1, 1, false), trace).unwrap();
    // The refused inputs left the blocks of case 0 in place.
    adapter.initialize(partner, &mut mbs).unwrap();
    // After initialization every setter is refused.
    assert!(mbs.set_added_mass_blocks(&blocks(2)).is_err());
    assert!(mbs.set_added_mass_frame(AddedMassFrame::Body).is_err());
    assert!(mbs.set_added_mass_reference_points(&[]).is_err());
    // Increments that are not finite fail the next step, not silently.
    use chrono_rs::precice::Solver;
    let load = mbs.added_mass().unwrap().clone();
    Solver::<ScriptedPartner>::on_read_added_mass(&mut mbs, &[[[f64::NAN; 6]; 6]; 2]);
    assert_eq!(mbs.added_mass(), Some(&load));
    assert_eq!(
        Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.05),
        Err(Error::Solver)
    );
    Solver::<ScriptedPartner>::on_read_added_mass(&mut mbs, &[[[0.; 6]; 6]; 2]);
    assert_eq!(mbs.added_mass(), Some(&load));
    Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.05).unwrap();
}

/// Coefficients about a point P give the kinetic energy ½ u_Pᵀ A u_P of the
/// fluid. shift_transformation S takes the velocity of the reference origin
/// to that of P, so the block Sᵀ A S, set with update_self_blocks, must give
/// the same energy from the reference velocity, in either set of axes.
#[test]
fn a_shifted_self_block_keeps_the_kinetic_energy() {
    use chrono_rs::tdpf::added_mass::{shift_self_block, shift_transformation, AddedMass, Pose};
    let rotation = Quat::from_axis_angle(Vec3::new(1., 2., -1.).normalized(), 0.9);
    let reference = Frame::new(Vec3::new(3., -1., 2.), rotation);
    let block: [[f64; 6]; 6] =
        std::array::from_fn(|r| std::array::from_fn(|c| blocks(1)[0][12 * r + c]));
    let (v, w) = (Vec3::new(0.4, -1.2, 0.7), Vec3::new(-0.6, 0.2, 1.1));
    let energy = |m: &dyn Fn(usize, usize) -> f64, v: Vec3, w: Vec3| {
        let u = [v.x, v.y, v.z, w.x, w.y, w.z];
        (0..36).fold(0., |s, k| s + 0.5 * u[k / 6] * m(k / 6, k % 6) * u[k % 6])
    };
    for frame in [AddedMassFrame::Inertial, AddedMassFrame::Body] {
        let shift = shift_transformation(rotation, POINTS[0], frame);
        let mut load = AddedMass::new(&[vec![0.; 36]], frame).unwrap();
        load.update_self_blocks(&[shift_self_block(&block, &shift)])
            .unwrap();
        // COM and COM axes at the reference frame: w enters in body axes.
        let pose = Pose {
            com: reference,
            reference,
            angular_velocity: w,
        };
        let m = load.matrix(&[pose]).unwrap();
        let got = energy(&|r, c| m[6 * r + c], v, rotation.conjugate().rotate(w));
        let at = v + w.cross(rotation.rotate(POINTS[0]));
        let axes = match frame {
            AddedMassFrame::Inertial => Quat::IDENTITY,
            AddedMassFrame::Body => rotation.conjugate(),
        };
        let want = energy(&|r, c| block[r][c], axes.rotate(at), axes.rotate(w));
        assert!(
            (got - want).abs() < 1e-12 * want.abs(),
            "{frame:?}: {got} {want}"
        );
    }
}

/// A speed limit clamps the velocities before the step, so the reaction of
/// the added mass would belong to other velocities: such a body is refused,
/// even below its limit.
#[test]
fn a_speed_limited_body_takes_no_added_mass() {
    use chrono_rs::precice::Solver;
    let mut mbs = build(&case(0));
    let mut adapter = Adapter::new(&text("mbs-am-static.xml"), "").unwrap();
    adapter
        .read_configuration_yaml(&text("mbs-am.yaml"))
        .unwrap();
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(Script::reference(0.05, 0.1, 1, false), trace).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    let body = mbs.system_mut().body_mut(1).unwrap();
    body.limit_speed = true;
    body.max_linear_speed = 1e3;
    body.max_angular_speed = 1e3;
    let step = |mbs: &mut Mbs| Solver::<ScriptedPartner>::advance(mbs, 0., 0.05);
    assert_eq!(step(&mut mbs), Err(Error::Solver));
    mbs.system_mut().body_mut(1).unwrap().limit_speed = false;
    assert_eq!(step(&mut mbs), Ok(()));
}
