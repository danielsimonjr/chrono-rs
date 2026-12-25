//! Replay ChExtruderBeamEuler and ChExtruderBeamIGA against src/tests/rust/fea-extruder.sh: each Update gets the
//! position that the newest node has in the compiled system.
use chrono_rs::{
    fea::builder::{BeamExtruder, MAX_NODES, MAX_ORDER},
    math::{Quat, Vec3},
};

// m; measured 3.2e-17.
const POSITION: f64 = 1e-16;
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
