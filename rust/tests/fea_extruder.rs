//! Replay ChExtruderBeamEuler and ChExtruderBeamIGA against src/tests/rust/fea-extruder.sh: each Update gets the
//! position that the newest node has in the compiled system.
use chrono_rs::{
    ancf_core::Link,
    beam::{
        cosserat::{Inertia, Section},
        euler::{self, MemberSection, Shape},
    },
    fea::{
        builder::{BeamExtruder, ExtrudedSection, MeshExtruder, MAX_NODES, MAX_ORDER},
        step::Mesh,
    },
    math::{Quat, Vec3},
};

// m; measured 3.2e-17.
const POSITION: f64 = 1e-16;
// Position (m), quaternion, velocity (m/s) and angular velocity (rad/s) of the stepped nodes for order 0 (Euler), 1, 2
// and 3. The compiled matrices of an IGA element are differences over 1e-10 (ChElementBeamIGA.cpp:25), so rounding
// enters every step: with the X position of each node one unit in the last place off, the same step differs by 1.1e-12,
// 1.2e-11, 1.1e-10, 2.4e-9 for Euler and by 1.9e-7, 1.2e-5, 1.9e-5, 2.6e-3 for order 3. Measured: 9.9e-12, 1.6e-10,
// 9.9e-10, 4.4e-8; 2.0e-10, 2.3e-10, 3.3e-8, 7.7e-8; 3.8e-9, 2.3e-8, 2.8e-7, 5.9e-6; 2.0e-7, 1.1e-5, 2.0e-5, 2.4e-3.
const MOTION: [[f64; 4]; 4] = [
    [4e-11, 6e-10, 4e-9, 2e-7],
    [8e-10, 9e-10, 1.3e-7, 3e-7],
    [1.5e-8, 9e-8, 1.1e-6, 2.4e-5],
    [8e-7, 4e-5, 8e-5, 1e-2],
];
// Rounding of the stiff beam over 100 steps, in m, rad, m/s and rad/s: measured 3.3e-11, an angular velocity.
const STRAIGHT: f64 = 1e-10;
const OUTLET: (Vec3, Quat) = (Vec3::new(1., 2., 3.), Quat::IDENTITY);

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn near(got: Vec3, want: &[f64], worst: &mut f64) {
    let e = got - v(want);
    *worst = worst.max(e.x.abs()).max(e.y.abs()).max(e.z.abs());
}

fn quat(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}

fn indices(nodes: &[usize]) -> Vec<f64> {
    nodes.iter().map(|&n| n as f64).collect()
}

#[test]
fn updates_match_the_compiled_extruders() {
    let rows: Vec<Vec<f64>> = include_str!("fea-extruder.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let (mut worst, mut added, mut knots) = (0f64, 0, 0);
    for start in rows.iter().filter(|r| r[0] == 0.) {
        let order = start[2] as usize;
        let outlet = (v(&start[5..]), quat(&start[8..]));
        let make = |quirks| match order {
            0 => BeamExtruder::euler(start[3], outlet, start[4], quirks).unwrap(),
            _ => BeamExtruder::iga(order, start[3], outlet, start[4], quirks).unwrap(),
        };
        let (mut ex, mut documented) = (make(true), make(false));
        for r in rows.iter().filter(|r| r[0] == 1. && r[1] == start[1]) {
            if r[2] == start[13] {
                ex.set_contact(start[12]).unwrap();
                documented.set_contact(start[12]).unwrap();
            }
            let had = ex.elements().len();
            let step = ex.update(v(&r[3..])).unwrap();
            let other = documented.update(v(&r[3..])).unwrap();
            assert_eq!(step, other);
            assert_eq!(step.is_some(), r[6] == 1.);
            assert_eq!(ex.nodes().len() as f64, r[7]);
            assert_eq!(ex.elements().len() as f64, r[8]);
            let m = ex.motor();
            assert_eq!((m.node + 1) as f64, r[7]);
            assert_eq!(m.speed, start[4]);
            worst = worst.max((m.offset - r[9]).abs());
            near(m.position, &r[10..], &mut worst);
            assert_eq!(m.rotation, quat(&r[13..]));
            let (count, last) = match ex.contact() {
                Some((radius, nodes)) => {
                    assert_eq!(radius, start[12]);
                    (nodes.len() as f64, *nodes.last().unwrap() as f64)
                }
                None => (0., -1.),
            };
            assert_eq!([count, last], r[17..]);
            let of = |kind: f64| {
                rows.iter()
                    .filter(move |o| o[0] == kind && o[1..3] == r[1..3])
            };
            let Some(step) = step else { continue };
            added += 1;
            let n = of(2.).next().unwrap();
            assert_eq!(step.node as f64, n[3]);
            let node = ex.nodes()[step.node];
            near(node.position, &n[4..], &mut worst);
            assert_eq!(node.rotation, quat(&n[7..]));
            near(node.velocity, &n[11..], &mut worst);
            near(node.reference, &n[14..], &mut worst);
            assert_eq!(n[17..], [1., 0., 0., 0.]);
            // Without the defect the node is on the axis, nearer to the outlet by its position.
            let plain = documented.nodes()[step.node].position + outlet.0;
            near(plain, &n[4..], &mut worst);
            let row: Vec<_> = of(3.).collect();
            assert_eq!(step.moved.len(), row.len());
            for (&i, r) in step.moved.iter().zip(row) {
                assert_eq!(i as f64, r[3]);
                near(ex.nodes()[i].position, &r[4..], &mut worst);
            }
            assert_eq!(step.element, (ex.elements().len() > had).then_some(had));
            let changed = if order == 0 { 0 } else { had.min(order + 1) };
            if step.element.is_some() {
                assert_eq!(step.changed, Vec::from_iter((had - changed..had).rev()));
            }
            for r in of(4.) {
                let e = &ex.elements()[r[3] as usize];
                let size = if order == 0 { 2 } else { order + 1 };
                assert_eq!(indices(&e.nodes), r[4..4 + size]);
                assert_eq!(e.knots, r[4 + size..]);
                knots += e.knots.len();
            }
        }
    }
    assert_eq!((added, knots), (49, 452));
    println!("{added} nodes, {knots} equal knots, largest error {worst:e} m");
    assert!(worst <= POSITION, "{worst:e}");
}

#[test]
fn a_node_follows_on_the_axis_of_the_outlet() {
    let mut ex = BeamExtruder::iga(2, 0.5, OUTLET, 2., false).unwrap();
    ex.set_contact(0.1).unwrap();
    assert_eq!(ex.update(Vec3::new(1., 2., 2.9)), Ok(None));
    let place = |ex: &mut BeamExtruder, z| {
        let step = ex.update(Vec3::new(9., 9., z)).unwrap().unwrap();
        (ex.nodes()[step.node].position, step.element)
    };
    assert_eq!(place(&mut ex, 3.25), (Vec3::new(1., 2., 2.75), None));
    assert_eq!(place(&mut ex, 3.), (Vec3::new(1., 2., 2.5), Some(0)));
    let z: Vec<f64> = ex.nodes().iter().map(|n| n.position.z).collect();
    assert_eq!(z, [3.5, 3., 2.5]);
    assert_eq!(ex.contact(), Some((0.1, &[0, 1, 2][..])));
    let mut ex = BeamExtruder::iga(2, 0.5, OUTLET, 2., true).unwrap();
    ex.set_contact(0.1).unwrap();
    assert_eq!(place(&mut ex, 3.25), (Vec3::new(2., 4., 5.75), None));
    place(&mut ex, 3.);
    // The compiled loop leaves out the node without an element.
    assert_eq!(ex.contact(), Some((0.1, &[0, 2][..])));
}

#[test]
fn refused_input_changes_nothing() {
    let nan = f64::NAN;
    let make = |h, outlet, speed| BeamExtruder::euler(h, outlet, speed, false);
    assert!(make(0.1, OUTLET, -1.).is_some());
    for h in [0., -1., nan, f64::INFINITY] {
        assert!(make(h, OUTLET, 1.).is_none());
    }
    assert!(make(0.1, OUTLET, nan).is_none());
    assert!(make(0.1, (Vec3::new(nan, 0., 0.), OUTLET.1), 1.).is_none());
    for w in [0., 1.00001, nan] {
        assert!(make(0.1, (OUTLET.0, Quat::new(w, 0., 0., 0.)), 1.).is_none());
    }
    for (order, good) in [
        (0, false),
        (1, true),
        (MAX_ORDER, true),
        (MAX_ORDER + 1, false),
    ] {
        assert_eq!(
            BeamExtruder::iga(order, 0.1, OUTLET, 1., false).is_some(),
            good
        );
    }
    let mut ex = BeamExtruder::iga(1, 0.1, OUTLET, 1., false).unwrap();
    ex.set_contact(0.2).unwrap();
    ex.update(OUTLET.0).unwrap().unwrap();
    let before = ex.clone();
    for radius in [0., -1., nan, f64::INFINITY] {
        assert!(ex.set_contact(radius).is_none());
    }
    for z in [nan, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(ex.update(Vec3::new(0., 0., z)).is_err());
    }
    assert_eq!(ex, before);
    while ex.nodes().len() < MAX_NODES {
        ex.update(OUTLET.0).unwrap().unwrap();
    }
    let (elements, motor) = (ex.elements().len(), *ex.motor());
    assert!(ex.update(OUTLET.0).is_err());
    assert_eq!((ex.elements().len(), *ex.motor()), (elements, motor));
    // A second cloud starts with the newest node.
    ex.set_contact(0.3).unwrap();
    assert_eq!(ex.contact(), Some((0.3, &[MAX_NODES - 1][..])));
}

const ROUND: Shape = Shape::Circular { diameter: 0.01 };

fn euler_section() -> ExtrudedSection {
    let section = euler::Section {
        shape: ROUND,
        density: 2700.,
        young: 5e8,
        shear: 3.5e8,
        alpha: 0.,
        beta: 1e-3,
    };
    ExtrudedSection::Euler(MemberSection::Homogeneous(section, Default::default()))
}

fn iga_section() -> ExtrudedSection {
    let damping = Default::default();
    let section = Section::solid(ROUND, 5e8, 3.5e8, Default::default(), damping).unwrap();
    let inertia = Inertia::solid(ROUND, 2700.).unwrap();
    ExtrudedSection::Iga(Box::new((section, inertia, Default::default())))
}

/// The extruder of a scene of the generator on a mesh with its gravity and section.
fn scene(start: &[f64]) -> (Mesh, MeshExtruder) {
    let order = start[2] as usize;
    let outlet = (v(&start[5..]), quat(&start[8..]));
    let (layout, section) = match order {
        0 => (
            BeamExtruder::euler(start[3], outlet, start[4], true).unwrap(),
            euler_section(),
        ),
        _ => (
            BeamExtruder::iga(order, start[3], outlet, start[4], true).unwrap(),
            iga_section(),
        ),
    };
    let mut mesh = Mesh::new_mixed([0., -2., 0.5]).unwrap();
    mesh.set_compiled_quirks(true);
    let ex = MeshExtruder::new(&mut mesh, layout, section).unwrap();
    (mesh, ex)
}

#[test]
fn stepped_extruders_match_the_compiled_system() {
    let parse = |l: &str| Vec::from_iter(l.split(',').map(|v| v.parse::<f64>().unwrap()));
    let layout = include_str!("fea-extruder.csv").lines().map(parse);
    let mut steps = 0;
    let rows: Vec<Vec<f64>> = include_str!("fea-extruder-motion.csv")
        .lines()
        .map(parse)
        .collect();
    for start in layout.filter(|r| r[0] == 0.) {
        let (mut mesh, mut ex) = scene(&start);
        let mut worst = [0f64; 4];
        for r in rows.iter().filter(|r| r[0] == start[1]) {
            ex.update(&mut mesh).unwrap();
            mesh.step_chrono_implicit(0.01).unwrap();
            steps += 1;
            assert!((mesh.time() - r[2]).abs() < 1e-12);
            let n = ex.nodes().len();
            assert_eq!(n as f64, r[3], "scene {} update {}", r[0], r[1]);
            let restart = matches!(start[2], 0. | 3.);
            let shown = (0..n).filter(|&i| restart || i == 0 || i + 3 >= n);
            for (i, want) in shown.zip(r[4..].chunks(13)) {
                let (x, v) = mesh.node(ex.nodes()[i]).unwrap();
                let got: Vec<f64> = x.iter().chain(v).copied().collect();
                for (k, (g, w)) in got.iter().zip(want).enumerate() {
                    let part = [0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3][k];
                    worst[part] = worst[part].max((g - w).abs());
                }
                if restart {
                    let a = mesh.node_acceleration(ex.nodes()[i]).unwrap();
                    mesh.set_node_state(ex.nodes()[i], &want[..7], &want[7..], &a)
                        .unwrap();
                }
            }
        }
        println!(
            "scene {} order {}: {:?}",
            start[1],
            start[2],
            worst.map(|w| format!("{w:.1e}"))
        );
        for (e, bound) in worst.iter().zip(MOTION[start[2] as usize]) {
            assert!(*e <= bound, "scene {}: {e:e}", start[1]);
        }
    }
    assert_eq!(steps, rows.len());
}

#[test]
fn an_extruded_beam_leaves_the_outlet_straight() {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let layout = BeamExtruder::euler(0.02, OUTLET, 0.15, false).unwrap();
    let mut ex = MeshExtruder::new(&mut mesh, layout, euler_section()).unwrap();
    ex.set_contact(0.005).unwrap();
    let mut made = 0;
    for _ in 0..100 {
        made += ex.update(&mut mesh).unwrap().is_some() as usize;
        mesh.step_chrono_implicit(0.01).unwrap();
    }
    assert_eq!((made, ex.nodes().len(), ex.elements().len()), (8, 9, 8));
    assert_eq!(ex.extruder().contact().unwrap().1.len(), 9);
    // Each node is one element behind the last and moves at the speed of the motor: 1 s at 0.15 m/s.
    let mut worst = 0f64;
    for (i, &n) in ex.nodes().iter().enumerate() {
        let (x, v) = mesh.node(n).unwrap();
        let z = 3. + 0.15 - 0.02 * i as f64;
        let want = [1., 2., z, 1., 0., 0., 0., 0., 0., 0.15, 0., 0., 0.];
        for (got, want) in x.iter().chain(v).zip(want) {
            worst = worst.max((got - want).abs());
        }
    }
    println!("largest difference from a straight beam {worst:e}");
    assert!(worst < STRAIGHT);
    let (_, motor) = ex.support();
    assert!(mesh.reaction_on_node(motor).is_none());
    assert_eq!(mesh.reactions(motor).unwrap().len(), 6);
}

#[test]
fn the_mesh_refuses_an_extruder_or_a_motor_that_does_not_fit() {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let euler = || BeamExtruder::euler(0.1, OUTLET, 1., false).unwrap();
    assert!(MeshExtruder::new(&mut mesh, euler(), iga_section()).is_err());
    let iga = BeamExtruder::iga(2, 0.1, OUTLET, 1., false).unwrap();
    assert!(MeshExtruder::new(&mut mesh, iga, euler_section()).is_err());
    let flat = MemberSection::Homogeneous(
        euler::Section {
            shape: Shape::Circular { diameter: -1. },
            density: 2700.,
            young: 5e8,
            shear: 3.5e8,
            alpha: 0.,
            beta: 0.,
        },
        Default::default(),
    );
    assert!(MeshExtruder::new(&mut mesh, euler(), ExtrudedSection::Euler(flat)).is_err());
    let mut used = euler();
    used.update(OUTLET.0).unwrap().unwrap();
    assert!(MeshExtruder::new(&mut mesh, used, euler_section()).is_err());
    assert_eq!(mesh.node_count(), 0);
    let mut ex = MeshExtruder::new(&mut mesh, euler(), euler_section()).unwrap();
    let (ground, id) = ex.support();
    let good = *mesh.link(id).unwrap();
    // A second link would repeat the rows of the motor.
    assert!(mesh.add_link(good).is_err());
    let with = |change: fn(&mut f64, &mut f64, &mut [f64; 4])| {
        let mut link = good;
        if let Link::SpeedMotor {
            speed,
            travel,
            rotation,
            ..
        } = &mut link
        {
            change(speed, travel, rotation);
        }
        link
    };
    for bad in [
        with(|s, _, _| *s = f64::NAN),
        with(|_, t, _| *t = f64::INFINITY),
        with(|_, _, q| q[0] = 2.),
        Link::NodeFrame {
            node: ex.nodes()[0],
            body: ground,
            position: [0.; 3],
            rotation: [1., 0., 0., 0.],
        },
    ] {
        assert!(mesh.set_link(id, bad).is_err());
    }
    assert!(mesh.set_link(id + 1, good).is_err());
    assert_eq!(mesh.link(id), Some(&good));
    // An extruder does not work on a mesh without its nodes.
    let mut other = Mesh::new_mixed([0.; 3]).unwrap();
    assert!(ex.update(&mut other).is_err());
    assert_eq!((other.node_count(), ex.nodes().len()), (0, 1));
    ex.update(&mut mesh).unwrap().unwrap();
    // The nodes of an IGA beam wait for the first element.
    let layout = BeamExtruder::iga(2, 0.1, OUTLET, 1., false).unwrap();
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let mut ex = MeshExtruder::new(&mut mesh, layout, iga_section()).unwrap();
    ex.update(&mut mesh).unwrap().unwrap();
    let free = |mesh: &Mesh, ex: &MeshExtruder| {
        Vec::from_iter(ex.nodes().iter().map(|&n| !mesh.node_fixed(n).unwrap()))
    };
    assert_eq!(free(&mesh, &ex), [false, true]);
    while ex.elements().is_empty() {
        mesh.step_chrono_implicit(0.01).unwrap();
        ex.update(&mut mesh).unwrap();
    }
    assert_eq!(free(&mesh, &ex), [true; 3]);
    assert!(!mesh.set_node_fixed(99, true));
}
