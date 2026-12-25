//! The load objects of ChLoadsNodeXYZ.h against compiled C++ (src/tests/rust/core-node-loads.sh, which documents the rows
//! of core-node-loads.csv).
use chrono_rs::{
    fea::elements::FeaNode,
    functions::Interpolator,
    loads::{
        BodyLoadable, ElementLoadable, ForceOnSurface, Load, LoadFunction, Loadable, Loader,
        LoaderRule, Modulation, NodeBushing, NodeLaw, NodeLoad, NodeLoadable, NodeSpring,
    },
    math::{Frame, Quat, Vec3},
};
use std::sync::Arc;

/// Largest accepted error of a force, frame or residual relative to values above one. Measured: 5.3e-15.
const CLOSED: f64 = 1e-14;
/// Largest accepted error of a derivative by differences of 1e-8, in N/m or N s/m. Measured: 7.2e-6.
const DIFFERENCE: f64 = 2e-5;

fn table() -> Vec<Vec<f64>> {
    let rows: Vec<Vec<f64>> = include_str!("core-node-loads.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 80);
    rows
}

fn rows() -> Vec<[Vec<f64>; 3]> {
    table()[..78]
        .as_chunks::<3>()
        .0
        .iter()
        .enumerate()
        .map(|(id, rows)| {
            std::array::from_fn(|i| {
                assert_eq!(rows[i][..2], [i as f64, id as f64]);
                rows[i][2..].to_vec()
            })
        })
        .collect()
}

fn vec3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn node(d: &[f64]) -> FeaNode {
    let mut node = FeaNode::xyz(vec3(d)).unwrap();
    node.set_rate(0, vec3(&d[3..])).unwrap();
    node.set_offsets(d[9] as u32, d[9] as u32);
    node.set_fixed(d[10] == 0.);
    node
}

fn body(d: &[f64]) -> BodyLoadable {
    let (x, w) = (d[..7].try_into().unwrap(), d[7..13].try_into().unwrap());
    BodyLoadable::new(x, w, [0.; 3], [0.; 3], d[19] as usize, d[20] == 1.).unwrap()
}

fn law(code: f64, p: &[f64]) -> NodeLaw {
    let modulation =
        |i: usize| Modulation::unpack(p[i], p[i + 1..i + 5].try_into().unwrap()).unwrap();
    match code {
        0. => NodeLaw::Absolute {
            base: vec3(p),
            modulation: modulation(3),
        },
        1. => NodeLaw::Spring(NodeSpring {
            stiffness: p[0],
            damping: p[1],
            rest_length: p[2],
        }),
        2. => NodeLaw::Bushing(NodeBushing {
            force: [modulation(0), modulation(5), modulation(10)],
            damping: vec3(&p[15..]),
        }),
        _ => {
            let (k, k3, c) = (p[0], p[1], p[2]);
            NodeLaw::Custom(Arc::new(move |x: Vec3, v: Vec3| {
                x * -k - x * (k3 * x.norm_squared()) - v * c
            }))
        }
    }
}

/// The node with a slope of a record of kind 3.
fn slope_node(d: &[f64]) -> FeaNode {
    let mut node = FeaNode::xyz_d(vec3(d), vec3(&d[3..])).unwrap();
    for k in 0..2 {
        node.set_rate(k, vec3(&d[6 + 3 * k..])).unwrap();
    }
    node.set_offsets(d[15] as u32, d[15] as u32);
    node.set_fixed(d[16] == 0.);
    node
}

/// The load of a record and its time.
fn load(d: &[f64], quirks: bool) -> (NodeLoad, f64) {
    let law = law(d[1], &d[13..31]);
    let mut load = match d[0] {
        0. => NodeLoad::on_node(node(&d[31..]), law),
        3. => NodeLoad::on_node(slope_node(&d[31..]), law),
        1. => NodeLoad::between_nodes(node(&d[31..]), node(&d[42..]), law),
        _ => {
            // The load is made with the node at its reference position, then the node moves.
            let start = FeaNode::xyz(vec3(&d[37..])).unwrap();
            let on = [
                NodeLoadable::node(node(&d[31..])).unwrap(),
                NodeLoadable::Body(body(&d[42..])),
            ];
            NodeLoad::on_body(start, body(&d[42..]), law).map(|mut load| {
                load.set_loadables(on.to_vec()).unwrap();
                load
            })
        }
    }
    .unwrap();
    if d[5] == 1. {
        let frame = Frame {
            position: vec3(&d[6..]),
            rotation: Quat::new(d[9], d[10], d[11], d[12]),
        };
        load.set_application_frame_b(frame).unwrap();
        assert_eq!(load.application_frame_b(), Some(frame));
    }
    assert!(!load.is_stiff() && load.supports_checkpoint());
    load.set_stiff(d[2] == 1.);
    load.set_compiled_quirks(quirks);
    (load, d[4])
}

fn close(id: usize, what: &str, own: &[f64], reference: &[f64], tolerance: f64) -> f64 {
    assert_eq!(own.len(), reference.len(), "case {id} {what}");
    own.iter().zip(reference).fold(0., |worst: f64, (a, b)| {
        let error = (a - b).abs() / b.abs().max(1.);
        assert!(error <= tolerance, "case {id} {what}: {a} {b}");
        worst.max(error)
    })
}

fn flat(f: Frame) -> Vec<f64> {
    let (p, q) = (f.position, f.rotation);
    vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn list(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn node_load_objects_match_cpp() {
    let (mut closed, mut differences) = (0.0_f64, 0.0_f64);
    let mut kinds = [0; 4];
    let mut fixed_nodes = 0;
    for (id, [record, update, state]) in rows().iter().enumerate() {
        kinds[record[0] as usize] += 1;
        let on_body = record[0] == 2.;
        for quirks in [true, false] {
            let (mut load, time) = load(record, quirks);
            load.update(time).unwrap();
            // The compiled update of a stiff load ends at the last difference; the default at the state.
            let reference = if quirks { update } else { state };
            let n = load.load().num_coords_vel_level();
            let mut near = |what: &str, own: &[f64], reference: &[f64]| {
                closed = closed.max(close(id, what, own, reference, CLOSED));
            };
            near("Q", load.load().q(), &reference[..n]);
            let force = if quirks || !on_body {
                load.force()
            } else {
                // The header says world axes; the class returns those of the application frame.
                near("world force", &list(load.force()), &state[..3]);
                load.local_force()
            };
            near("force", &list(force), &reference[n..n + 3]);
            let mut at = n + 3;
            if on_body {
                near(
                    "application frame",
                    &flat(load.application_frame_b().unwrap()),
                    &update[at..at + 7],
                );
                at += 7;
                let frame = load.absolute_frame_b().unwrap();
                let mut own = flat(frame.frame);
                own.extend(list(frame.velocity));
                own.extend(list(frame.angular_velocity));
                near("absolute frame", &own, &state[n + 3..n + 16]);
                at += 13;
            }
            match load.load().jacobians() {
                Some(j) => {
                    let krm = load.load().load_krm(0.9, -0.4, 1.3).unwrap();
                    for (what, own) in [("K", &j.k), ("R", &j.r), ("KRM", &krm)] {
                        let error = close(id, what, own, &update[at..at + n * n], DIFFERENCE);
                        differences = differences.max(error);
                        at += n * n;
                    }
                    assert!(j.m.iter().all(|&m| m == 0.));
                }
                None => assert!(!load.is_stiff()),
            }
            assert_eq!(at, update.len());
            if !quirks {
                let mut residual = vec![0.; 14];
                load.load().load_residual_f(&mut residual, 0.7).unwrap();
                // The compiled load of a fixed node takes the rows at its offset; by default there are none.
                let mut expected = state[state.len() - 14..].to_vec();
                for l in load.load().loadables() {
                    if l.is_sub_block_active(0) && l.is_sub_block_fixed(0) {
                        let at = l.sub_block_offset(0);
                        assert!(expected[at..at + 3].iter().any(|v| *v != 0.));
                        expected[at..at + 3].fill(0.);
                        fixed_nodes += 1;
                    }
                }
                near("residual", &residual, &expected);
            } else if !load.is_stiff() {
                let mut residual = vec![0.; 14];
                load.load().load_residual_f(&mut residual, 0.7).unwrap();
                near("compiled residual", &residual, &state[state.len() - 14..]);
            }
        }
    }
    assert_eq!((kinds, fixed_nodes), ([6, 8, 10, 2], 5));
    println!("largest error: closed form {closed:e}, differences {differences:e}");
}

/// ChLoadNodeXYZ: the ready ChLoad of a ChLoaderNodeXYZ, which is an atomic loader with a constant force.
#[test]
fn a_ready_node_load_matches_cpp() {
    for (free, row) in table()[78..].iter().enumerate() {
        assert_eq!(row[..2], [3., free as f64]);
        let d = &row[2..];
        let mut node = FeaNode::xyz(vec3(d)).unwrap();
        node.set_rate(0, vec3(&d[3..])).unwrap();
        node.set_offsets(d[6] as u32, d[6] as u32);
        node.set_fixed(free == 0);
        let force = vec3(&d[7..]);
        let loader = |force| {
            let mut law = ForceOnSurface::new(Vec3::ZERO).unwrap();
            law.set_force(force).unwrap();
            assert_eq!(law.force(), force);
            Loader::new(LoaderRule::AtomicUVW([0.; 3]), Box::new(law)).unwrap()
        };
        let on = ElementLoadable::node(node).unwrap();
        let mut load = Load::from_loader(on, loader(force)).unwrap();
        load.update().unwrap();
        assert_eq!(load.q(), &d[10..13]);
        assert_eq!(list(force), d[13..16]);
        let mut copy = load.clone();
        load.set_loader(loader(force * 2.)).unwrap();
        load.update().unwrap();
        // The compiled clone shares its loader: its GetForce doubles with that of the first load.
        assert_eq!(list(force * 2.), d[19..22]);
        assert_eq!(load.q(), list(force * 2.));
        assert_eq!(copy.q(), &d[16..19]);
        copy.update().unwrap();
        assert_eq!(copy.q(), &d[16..19]);
        for quirks in [false, true] {
            copy.set_compiled_quirks(quirks);
            let mut residual = vec![0.; 14];
            copy.load_residual_f(&mut residual, 0.7).unwrap();
            if quirks || free == 1 {
                close(free, "residual", &residual, &d[22..], CLOSED);
            } else {
                // The rows at the offset of a fixed node are those of the next free node.
                assert_eq!(residual, [0.; 14]);
            }
        }
    }
}

#[test]
fn a_load_changes_and_clones() {
    let all = rows();
    // Case 7: a stiff spring between two nodes.
    let (mut load, _) = load(&all[7][0], false);
    load.update(0.).unwrap();
    let NodeLaw::Spring(spring) = *load.law() else {
        panic!("spring");
    };
    assert_eq!(
        (spring.stiffness, spring.damping, spring.rest_length),
        (120., 5., 0.25)
    );
    assert_eq!(
        load.node().unwrap().value(0),
        Some(Vec3::new(0.3, 0.7, -0.2))
    );
    assert_eq!(
        load.node_b().unwrap().value(0),
        Some(Vec3::new(-0.4, 0.1, 0.5))
    );
    assert!(load.body().is_none() && load.absolute_frame_b().is_none());
    let copy = load.clone();
    let softer = NodeSpring {
        stiffness: 60.,
        damping: 0.,
        rest_length: 0.,
    };
    load.set_law(NodeLaw::Spring(softer)).unwrap();
    load.set_stiff(false);
    load.update(0.).unwrap();
    let relative = Vec3::new(0.7, 0.6, -0.7);
    assert!((load.force() + relative * 60.).norm() < 1e-13);
    // The load object has the force of the new law too.
    let q = load.load().q();
    assert_eq!(Vec3::new(q[0], q[1], q[2]), load.force());
    assert!(copy.is_stiff() && !load.is_stiff());
    // SetStiff gives the load object the law again, so change the law alone.
    load.set_law(NodeLaw::Spring(NodeSpring {
        stiffness: 30.,
        ..softer
    }))
    .unwrap();
    load.update(0.).unwrap();
    assert!((load.force() + relative * 30.).norm() < 1e-13);
    assert!(matches!(copy.law(), NodeLaw::Spring(s) if *s == spring));
    assert_eq!(copy.load().q()[..3], all[7][2][..3]);

    // Case 16: the application frame stays on the body when the participants move.
    let (mut load, _) = self::load(&all[16][0], false);
    load.update(0.).unwrap();
    let frame = load.application_frame_b();
    assert_eq!(
        load.body().unwrap().loadable_state_block_x()[..3],
        [-0.4, 0.2, 0.3]
    );
    let moved = BodyLoadable::new(
        [0., 0., 0., 1., 0., 0., 0.],
        [0.; 6],
        [0.; 3],
        [0.; 3],
        0,
        true,
    )
    .unwrap();
    let at = FeaNode::xyz(Vec3::Z).unwrap();
    load.set_loadables(vec![
        NodeLoadable::node(at.clone()).unwrap(),
        NodeLoadable::Body(moved),
    ])
    .unwrap();
    assert_eq!(load.application_frame_b(), frame);
    assert_eq!(load.absolute_frame_b().unwrap().frame, frame.unwrap());
    let two = [at.clone(), at].map(|n| NodeLoadable::node(n).unwrap());
    assert!(load.set_loadables(two.to_vec()).is_none());
    // Swapped participants have the same number of coordinates.
    let mut swapped = load.load().loadables().to_vec();
    swapped.reverse();
    assert!(load.set_loadables(swapped).is_none());
    assert_eq!(load.node().unwrap().value(0), Some(Vec3::Z));
}

#[test]
fn refused_node_loads() {
    let at = |v: Vec3| FeaNode::xyz(v).unwrap();
    let absolute = |x: f64| NodeLaw::Absolute {
        base: Vec3::X * x,
        modulation: Modulation::Constant(1.),
    };
    let spring = |stiffness: f64| {
        NodeLaw::Spring(NodeSpring {
            stiffness,
            damping: 0.,
            rest_length: 0.,
        })
    };
    // A node with a gradient takes a load of its own only, and one without a position none.
    let slope = FeaNode::xyz_d(Vec3::X, Vec3::X).unwrap();
    assert!(NodeLoadable::node(slope.clone()).is_none());
    assert!(NodeLoad::between_nodes(slope.clone(), at(Vec3::X), spring(1.)).is_none());
    assert!(NodeLoad::on_node(
        FeaNode::curv(Vec3::X, Vec3::X, Vec3::X).unwrap(),
        absolute(1.)
    )
    .is_none());
    let mut load = NodeLoad::on_node(at(Vec3::X), absolute(1.)).unwrap();
    let slope = NodeLoadable::Node(ElementLoadable::node(slope).unwrap());
    assert!(load.set_loadables(vec![slope]).is_none());
    assert_eq!(load.node().unwrap().value(1), None);
    // Nor does an element with as many coordinates as the node.
    let node = FeaNode::xyz_dd(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap();
    let mut load = NodeLoad::on_node(node, absolute(1.)).unwrap();
    let face = [Vec3::ZERO, Vec3::X, Vec3::Y].map(at).to_vec();
    let face = NodeLoadable::Node(ElementLoadable::tetrahedron_face(face).unwrap());
    assert_eq!(face.loadable_num_coords_vel_level(), 9);
    assert!(load.set_loadables(vec![face]).is_none());
    assert_eq!(load.node().unwrap().value(1), Some(Vec3::X));
    assert!(NodeLoad::on_node(at(Vec3::X), absolute(f64::NAN)).is_none());
    assert!(NodeLoad::on_node(at(Vec3::X), spring(1.)).is_none());
    assert!(NodeLoad::between_nodes(at(Vec3::X), at(Vec3::Y), absolute(1.)).is_none());
    assert!(NodeLoad::between_nodes(at(Vec3::X), at(Vec3::Y), spring(-1.)).is_none());

    let mut load = NodeLoad::on_node(at(Vec3::X), absolute(2.)).unwrap();
    // The scale is one until the first update.
    assert_eq!(load.force(), Vec3::X * 2.);
    load.update(0.).unwrap();
    assert!(load.set_law(spring(1.)).is_none());
    assert!(load.set_application_frame_b(Frame::IDENTITY).is_none());
    assert!(load.update(f64::NAN).is_none());
    assert!(load.load().load_residual_f(&mut [0.; 2], 1.).is_none());
    assert_eq!(load.force(), Vec3::X * 2.);
    assert_eq!(load.load().q(), [2., 0., 0.]);

    // A law that fails keeps the load of the update before.
    let limit: NodeLaw = NodeLaw::Custom(Arc::new(|x: Vec3, _: Vec3| {
        if x.x > 1.5 {
            Vec3::X * f64::INFINITY
        } else {
            x
        }
    }));
    let mut load = NodeLoad::on_node(at(Vec3::X), limit).unwrap();
    load.set_stiff(true);
    load.update(0.).unwrap();
    load.set_loadables(vec![NodeLoadable::node(at(Vec3::X * 2.)).unwrap()])
        .unwrap();
    assert!(load.update(0.).is_none());
    assert_eq!(load.force(), Vec3::X);
    load.set_loadables(vec![NodeLoadable::node(at(Vec3::Y)).unwrap()])
        .unwrap();
    assert!(load.update(f64::NAN).is_none() && load.update(f64::INFINITY).is_none());
    assert_eq!(load.force(), Vec3::X);

    let body = BodyLoadable::new(
        [0., 0., 0., 1., 0., 0., 0.],
        [0.; 6],
        [0.; 3],
        [0.; 3],
        0,
        true,
    );
    let mut load = NodeLoad::on_body(at(Vec3::X), body.unwrap(), spring(3.)).unwrap();
    let frame = load.application_frame_b();
    for bad in [
        Frame::new(Vec3::X * f64::NAN, Quat::IDENTITY),
        Frame {
            position: Vec3::X,
            rotation: Quat::new(2., 0., 0., 0.),
        },
    ] {
        assert!(load.set_application_frame_b(bad).is_none());
        assert_eq!(load.application_frame_b(), frame);
    }
}

/// `SetFunctionForceX`, `Y` and `Z` take each ChFunction. [NodeBushing] has the laws of [Modulation]; a law of another
/// type goes in [NodeLaw::Custom] with the sum of ChLoadsNodeXYZ.cpp:169-171 and :269-271.
#[test]
fn a_bushing_takes_any_function_of_the_displacement() {
    let table = |points: &[(f64, f64)]| {
        let table = Interpolator::new(points.to_vec(), false).unwrap();
        LoadFunction::new(move |x: f64| table.sample(x)[0])
    };
    let force = [
        table(&[(0., 0.), (0.1, 30.), (0.3, 40.)]),
        table(&[(-1., 5.), (1., 5.)]),
        table(&[(-0.2, -8.), (0., 0.), (0.2, 2.)]),
    ];
    let damping = Vec3::new(1., 2., 3.);
    let bushing = NodeLaw::Custom(Arc::new(move |x: Vec3, v: Vec3| {
        let at = |i: usize, x: f64| force[i].value(x).unwrap_or(f64::NAN);
        Vec3::new(at(0, x.x), at(1, x.y), at(2, x.z))
            - Vec3::new(damping.x * v.x, damping.y * v.y, damping.z * v.z)
    }));
    let node = |x: Vec3, v: Vec3| {
        let mut node = FeaNode::xyz(x).unwrap();
        node.set_rate(0, v).unwrap();
        node
    };
    let a = node(Vec3::new(1.2, 0.5, -0.1), Vec3::new(0.5, 0., 1.));
    let b = node(Vec3::new(1., 0.5, 0.), Vec3::new(0., -1., 0.));
    let mut load = NodeLoad::between_nodes(a, b, bushing).unwrap();
    load.update(0.).unwrap();
    // Halfway in the second interval of X, a constant in Y, halfway in the first interval of Z.
    assert!((load.force() - Vec3::new(35. - 0.5, 5. - 2., -4. - 3.)).norm() < 1e-13);
}
