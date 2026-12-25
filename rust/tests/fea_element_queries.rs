//! Replays src/tests/rust/fea-element-queries.sh: the queries of ChElementShellReissner4, ChElementTetraCorot_10 and
//! ChElementTetraCorot_4_P that the element replays leave out. The generator lists the columns.
use chrono_rs::fea::elements::{ElementClass, ElementNodes, FeaNode, NodeRef};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::shell_reissner::{Elasticity, Element, Error, Layer, Material, Node, EAS_DOFS};
use chrono_rs::tetra10;

// Absolute bounds. Measured: positions (up to 2 m) and rotation matrices 9.7e-16, forces of the shell 1.2e-10 N (up to
// 7.0e+04 N), strain matrix 0 (the compiled expressions), at the exact Gauss points in place of the typed ones 1.9e-8.
const POSE: f64 = 9e-15;
const FORCE: f64 = 1e-9;
const MATRIX_B: f64 = 1e-14;
const TYPED_POINTS: f64 = 1.8e-7;

fn rows(code: u32, case: usize) -> Vec<Vec<f64>> {
    let mut count = 0;
    let mut out = Vec::new();
    for line in include_str!("fea-element-queries.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        count += 1;
        if v[0] == f64::from(code) && v[1] == case as f64 {
            out.push(v[2..].to_vec());
        }
    }
    assert_eq!(count, 36);
    assert!(!out.is_empty());
    out
}

struct Worst(&'static str, f64, f64);
impl Worst {
    fn check(&mut self, got: &[f64], want: &[f64]) {
        assert_eq!(got.len(), want.len(), "{}", self.0);
        for (i, (g, w)) in got.iter().zip(want).enumerate() {
            let e = (g - w).abs();
            assert!(e <= self.2, "{} [{i}]: {g} against {w}", self.0);
            self.1 = self.1.max(e);
        }
    }
}
impl Drop for Worst {
    fn drop(&mut self) {
        println!("{}: {:.2e} (bound {:.1e})", self.0, self.1, self.2);
    }
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn matrix(q: Quat) -> Vec<f64> {
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|a| q.rotate(a));
    vec![x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z]
}
// x[12] q[16], then v[12] w[12] if they are there.
fn nodes(v: &[f64]) -> [Node; 4] {
    std::array::from_fn(|i| {
        let q = &v[12 + 4 * i..];
        let mut n = Node::new(v3(&v[3 * i..]), Quat::new(q[0], q[1], q[2], q[3]));
        if v.len() >= 52 {
            n.velocity = v3(&v[28 + 3 * i..]);
            n.angular_velocity = v3(&v[40 + 3 * i..]);
        }
        n
    })
}

fn shell(case: usize) -> Element {
    shell_from(case, None)
}
fn shell_from(case: usize, bottom: Option<f64>) -> Element {
    let layers = (0..=case)
        .map(|l| {
            let (young, nu, thickness) = [(2.1e7, 0.3, 0.04), (2e6, 0.35, 0.02)][l];
            let e = Elasticity::isotropic(young, nu, 1., 0.1).unwrap();
            Layer {
                thickness,
                angle: 0.,
                material: Material::new(1200., e, None).unwrap(),
            }
        })
        .collect();
    Element::new(&nodes(&rows(1, case)[0]), layers, bottom).unwrap()
}

#[test]
fn reissner_frames() {
    let mut pose = Worst("Reissner points and frames", 0., POSE);
    let mut force = Worst("Reissner forces", 0., FORCE);
    let g = 1. / 3f64.sqrt();
    // The Gauss points and the edge points of the assumed strain, where the class stores its frames.
    let gauss = [[-g, -g], [g, -g], [g, g], [-g, g]];
    let edges = [[0., 1.], [-1., 0.], [0., -1.], [1., 0.]];
    for case in 0..2 {
        let mut element = shell(case);
        for row in rows(2, case) {
            let state = nodes(&row[1..53]);
            let r = &row[53..];
            let q = element.average_rotation(&state).unwrap();
            pose.check(&matrix(q), &matrix(Quat::new(r[0], r[1], r[2], r[3])));
            let points = |p: [Vec3; 4]| p.map(xyz).concat();
            pose.check(&points(element.gauss_points(&state).unwrap()), &r[4..16]);
            pose.check(&points(element.node_points(&state).unwrap()), &r[16..28]);
            for (at, start) in [(gauss, 28), (edges, 100)] {
                for (i, [u, v]) in at.into_iter().enumerate() {
                    let s = element.section(&state, u, v, None).unwrap();
                    let now = &r[start + 9 * i..start + 9 * i + 9];
                    let first = &r[start + 36 + 9 * i..start + 45 + 9 * i];
                    pose.check(&matrix(s.rotation), now);
                    // The rotation vector takes the reference frame to the present one.
                    let turn = Quat::from_rotation_vector(s.rotation_vector).unwrap();
                    assert!(s.rotation_vector.norm() <= std::f64::consts::PI);
                    let moved: Vec<f64> = (0..3)
                        .map(|c| turn.rotate(Vec3::new(first[c], first[3 + c], first[6 + c])))
                        .collect::<Vec<_>>()
                        .iter()
                        .flat_map(|a| xyz(*a))
                        .collect();
                    let columns: Vec<f64> = (0..9).map(|k| now[3 * (k % 3) + k / 3]).collect();
                    pose.check(&moved, &columns);
                    let from = element.section(element.reference(), u, v, None).unwrap();
                    pose.check(&xyz(s.displacement), &xyz(s.point - from.point));
                    assert_eq!(from.displacement, Vec3::ZERO);
                }
            }
            force.check(&element.internal_forces(&state).unwrap(), &r[172..196]);
        }
    }
}

#[test]
fn reissner_sections() {
    let mut pose = Worst("Reissner sections", 0., POSE);
    for case in 0..2 {
        let element = shell(case);
        let states = rows(2, case);
        for row in rows(3, case) {
            let state = nodes(&states[row[0] as usize][1..53]);
            let r = &row[3..];
            let incoming = Vec3::new(1., 2., 3.);
            let s = element.section(&state, row[1], row[2], Some(incoming));
            let s = s.unwrap();
            pose.check(&xyz(s.point), &r[..3]);
            pose.check(&xyz(s.displacement), &r[3..6]);
            pose.check(&xyz(s.rotation_vector), &r[6..9]);
            pose.check(&xyz(s.point), &r[9..12]);
            let q = s.rotation;
            pose.check(&[q.w, q.x, q.y, q.z], &r[12..16]);
            pose.check(&xyz(s.velocity), &r[16..19]);
            let d = element.section(&state, row[1], row[2], None).unwrap();
            pose.check(&xyz(d.velocity + incoming), &r[16..19]);
            assert_eq!(d.point, s.point);
        }
    }
}

#[test]
fn reissner_neutral_state() {
    let mut force = Worst("Reissner forces after SetAsNeutral", 0., FORCE);
    for case in 0..2 {
        let row = &rows(4, case)[0];
        assert_eq!(row[0], EAS_DOFS as f64);
        let states = rows(2, case);
        let [one, two] = [1, 2].map(|s| nodes(&states[s][1..53]));
        let mut element = shell(case);
        element.set_as_neutral(&one, true).unwrap();
        force.check(&element.internal_forces(&one).unwrap(), &row[1..25]);
        element.set_as_neutral(&one, false).unwrap();
        let reference = nodes(&row[25..53]);
        for (a, b) in element.reference().iter().zip(&reference) {
            assert_eq!(xyz(a.position), xyz(b.position));
            assert_eq!(a.rotation, b.rotation);
        }
        let rest = element
            .internal_forces(&one.map(|n| Node::new(n.position, n.rotation)))
            .unwrap();
        assert!(rest.iter().all(|f| f.abs() < 1e-9), "{rest:?}");
        force.check(&element.internal_forces(&two).unwrap(), &row[53..77]);
        // A refused state keeps the reference.
        let mut bad = one;
        bad[1].position = bad[0].position;
        bad[2].position = bad[0].position;
        assert!(element.set_as_neutral(&bad, false).is_err());
        bad = one;
        bad[3].position.x = f64::NAN;
        for quirks in [false, true] {
            assert!(element.set_as_neutral(&bad, quirks).is_err());
        }
        assert_eq!(element.reference()[1].position, one[1].position);
        force.check(&element.internal_forces(&two).unwrap(), &row[53..77]);
        for (u, v) in [(1.01, 0.), (0., -2.), (f64::NAN, 0.)] {
            assert_eq!(element.section(&one, u, v, None), Err(Error::InvalidInput));
        }
        let nan = Some(Vec3::new(f64::NAN, 0., 0.));
        assert!(element.section(&one, 0., 0., nan).is_err());
        assert!(element.section(&bad, 0., 0., None).is_err());
        assert!(element.gauss_points(&bad).is_err() && element.node_points(&bad).is_err());
        assert!(element.average_rotation(&bad).is_err());
    }
}

#[test]
fn reissner_large_turn_and_offset_layers() {
    // The shell turned as a rigid body by 1 to 6 rad: the rotation vector is the shortest one.
    // The shell is flat: the mean of unequal nodal frames has a logarithm that a rigid turn changes by about 1e-12.
    let corners = [(0.5, 0.4), (-0.5, 0.4), (-0.5, -0.4), (0.5, -0.4)];
    let flat = corners.map(|(x, y)| Node::new(Vec3::new(x, y, 0.), Quat::IDENTITY));
    let element = Element::new(&flat, shell(0).layers().to_vec(), None).unwrap();
    let axis = Vec3::new(2., -1., 2.) * (1. / 3.);
    for angle in [1., 3., 3.5, 6.] {
        let turn = Quat::from_rotation_vector(axis * angle).unwrap();
        let state = element
            .reference()
            .map(|n| Node::new(turn.rotate(n.position), turn * n.rotation));
        let s = element.section(&state, 0.3, -0.7, None).unwrap();
        let tau = 2. * std::f64::consts::PI;
        let shortest = if angle > 0.5 * tau {
            angle - tau
        } else {
            angle
        };
        let error = (s.rotation_vector - axis * shortest).norm();
        // Measured: 5.4e-16.
        assert!(error < 5e-15, "{angle}: {error:e}");
    }
    // The new state of zero strain keeps the height of the layers.
    let states = rows(2, 1);
    let [one, two] = [1, 2].map(|s| nodes(&states[s][1..53]));
    let mut moved = shell_from(1, Some(0.01));
    moved.set_as_neutral(&one, false).unwrap();
    let got = moved.internal_forces(&two).unwrap();
    let forces = |bottom| {
        let layers = moved.layers().to_vec();
        let mut fresh = Element::new(&one, layers, bottom).unwrap();
        fresh.internal_forces(&two).unwrap()
    };
    assert_eq!(got, forces(Some(0.01)));
    assert_ne!(got, forces(None));
}

#[test]
fn quadratic_tetrahedron() {
    let mut b = Worst("strain matrix", 0., MATRIX_B);
    let mut straight = Worst(
        "strain matrix of straight edges, documented points",
        0.,
        TYPED_POINTS,
    );
    for case in 0..2 {
        let row = &rows(5, case)[0];
        let x = std::array::from_fn(|i| v3(&row[3 * i..]));
        let material = tetra10::Material {
            young: 2.1e7,
            poisson: 0.3,
            density: 1234.,
            rayleigh_alpha: 0.5,
            rayleigh_beta: 0.25,
        };
        let element = tetra10::Corotational::new(x, material, true).unwrap();
        let m = element.material();
        assert_eq!([m.young, m.poisson, m.density], row[30..33]);
        assert_eq!([m.rayleigh_alpha, m.rayleigh_beta], [0.5, 0.25]);
        let exact = tetra10::Corotational::new(x, material, false).unwrap();
        for k in 0..4 {
            let want = &row[33 + 180 * k..213 + 180 * k];
            b.check(element.strain_matrix(k).unwrap().as_flattened(), want);
            let documented = exact.strain_matrix(k).unwrap();
            if case == 0 {
                // The points differ in the eighth digit.
                straight.check(documented.as_flattened(), want);
            } else {
                // Row xx, node 0: the edges bend, and the compiled matrix is another one.
                assert!((documented[0][0] - want[0]).abs() > 1e-3);
            }
            // A linear displacement field has its constant strain at every point of either shape.
            let u: Vec<f64> = x
                .iter()
                .flat_map(|p| [0.1 * p.x + 0.3 * p.y, 0.2 * p.y, -0.4 * p.z + 0.5 * p.x])
                .collect();
            for (r, e) in [0.1, 0.2, -0.4, 0.3, 0., 0.5].into_iter().enumerate() {
                let got: f64 = documented[r].iter().zip(&u).map(|(b, u)| b * u).sum();
                assert!((got - e).abs() < 1e-14, "{got} {e}");
            }
        }
        assert!(element.strain_matrix(4).is_none() && exact.strain_matrix(4).is_none());
    }
    for row in rows(6, 0) {
        assert_eq!(tetra10::shape_functions(row[0], row[1], row[2]), row[3..]);
    }
}

#[test]
fn tetrahedra_as_loadables() {
    let xyz = FeaNode::xyz(Vec3::ZERO).unwrap();
    let p = FeaNode::xyz_p(Vec3::ZERO).unwrap();
    let classes = [
        (ElementClass::TetraCorot4, &xyz, 4),
        (ElementClass::TetraCorot10, &xyz, 10),
        (ElementClass::TetraCorot4P, &p, 4),
    ];
    for (k, (class, node, n)) in classes.into_iter().enumerate() {
        let e = ElementNodes::new(class, vec![NodeRef::Point(node); n]).unwrap();
        let flag = f64::from(u8::from(e.is_tetrahedron_integration_needed()));
        assert_eq!([e.loadable_density(1234.), flag], rows(7, k)[0][..]);
    }
    let e = ElementNodes::new(ElementClass::HexaCorot8, vec![NodeRef::Point(&xyz); 8]).unwrap();
    assert!(!e.is_tetrahedron_integration_needed());
}
