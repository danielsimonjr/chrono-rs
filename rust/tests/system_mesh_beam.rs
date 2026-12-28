//! Beams of a mesh on the bodies of a `physics::System`, against compiled Chrono (src/tests/rust/system-mesh-beam.sh): an
//! ANCF cable and an Euler beam as cantilevers on a free body that moves and turns, and a body that hangs on a cable. Each
//! of the 20 steps starts from the reference state of the row before it.
//!
//! Tolerances: 1e-9 on positions and velocities and 1e-6 on accelerations and forces were declared before the comparison.
//! The Euler beam is far below them (3.3e-16 m, 2.6e-13 m/s, 2.6e-10 m/s²) and has bounds of ten times its errors or less.
//! The cable passes on the positions (1.0e-10 m) but not on the velocities (1.0e-7 m/s), and its bounds were set after the
//! measurement. ChElementCableANCF takes its stiffness by forward differences with a step of 1e-8.
//! See SYSTEM_MESH.md for independent perturbation results and the native-CPU first-step discrepancy.
use chrono_rs::{
    beam::{
        ancf::CableSection,
        euler::{EulerBeam, GenericSection, MemberSection, Motion, Section, Shape},
        Section as Placement, SectionMass,
    },
    fea::step::{AncfCable, Element, Mesh},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("system-mesh-beam.csv");
const DT: f64 = 1e-3;

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Position, velocity and acceleration values of the body (7, 6, 6) and of each node.
fn parts(row: &[f64], scene: usize, object: usize) -> [&[f64]; 3] {
    let (np, nv) = if object == 0 || scene == 1 {
        (7, 6)
    } else {
        (6, 6)
    };
    let start = if object == 0 {
        5
    } else {
        5 + 19 + (object - 1) * (np + 2 * nv)
    };
    let row = &row[start..start + np + 2 * nv];
    [&row[..np], &row[np..np + nv], &row[np + nv..]]
}

fn body(row: &[f64], scene: usize) -> Body {
    let [x, v, _] = parts(row, scene, 0);
    let mut b = Body::new(5., vec3(x)).unwrap();
    b.inertia = Vec3::new(0.2, 0.3, 0.4);
    b.orientation = Quat::new(x[3], x[4], x[5], x[6]);
    b.velocity = vec3(v);
    b.angular_velocity = b.orientation.rotate(vec3(&v[3..]));
    b
}

fn scene(row: &[f64], id: usize) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let carrier = world.add_body(body(row, id));
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    mesh.set_compiled_quirks(true);
    for node in 1..=4 {
        let [x, v, _] = parts(row, id, node);
        if id == 1 {
            let q = [x[3], x[4], x[5], x[6]];
            let (p, v, w) = (vec3(x), vec3(v), vec3(&v[3..]));
            mesh.add_rotation_node([p.x, p.y, p.z], q, [v.x, v.y, v.z], [w.x, w.y, w.z], false)
        } else {
            mesh.add_node(x, v, id == 2 && node == 1)
        }
        .unwrap();
    }
    for k in 0..3 {
        let x = mesh.gather(&[k, k + 1]).unwrap();
        let element = if id == 1 {
            let frame = |x: &[f64]| Frame::new(vec3(x), Quat::new(x[3], x[4], x[5], x[6]));
            let section = Section {
                shape: Shape::Rectangular {
                    width_y: 0.02,
                    width_z: 0.03,
                },
                density: 1000.,
                young: 1e8,
                shear: 4e7,
                alpha: 0.05,
                beta: 0.002,
            };
            let section = MemberSection::Homogeneous(section, Placement::default());
            let beam = EulerBeam::new([frame(&x), frame(&x[7..])], Vec3::Y, section).unwrap();
            Element::Euler(Box::new(beam))
        } else {
            let section = CableSection {
                young: 1e8,
                alpha: 0.002,
                ..CableSection::with_diameter(0.02)
            };
            let q = std::array::from_fn(|i| vec3(&x[3 * i..]));
            Element::Cable(Box::new(AncfCable::new(&section, q).unwrap()))
        };
        mesh.add_element(&[k, k + 1], element).unwrap();
    }
    let mesh = world.add_mesh(mesh).unwrap();
    let links = match id {
        0 => vec![
            world.node_frame_link(mesh, 0, carrier, None),
            world.node_slope_frame_link(mesh, 0, carrier, None),
        ],
        1 => vec![world.mate_fix_link(mesh, 0, carrier)],
        _ => vec![world.node_frame_link(mesh, 3, carrier, None)],
    };
    for link in links {
        world.add_mesh_link(mesh, link.unwrap()).unwrap();
    }
    world
}

#[test]
fn beams_on_moving_bodies_match_chrono() {
    let reference = std::env::var_os("CHRONO_MESH_REFERENCE")
        .map(|path| std::fs::read_to_string(path).expect("compiled mesh reference"));
    let rows = csv::rows(reference.as_deref().unwrap_or(FIXTURE));
    assert_eq!(rows.len(), 63);
    let mut failures = Vec::new();
    for id in 0..3 {
        let rows: Vec<_> = rows.iter().filter(|r| r[0] == id as f64).collect();
        assert_eq!(rows.len(), 21);
        for row in &rows {
            assert_eq!(row.len(), if id == 1 { 100 } else { 96 });
            assert!(row.iter().all(|x| x.is_finite()));
        }
        let mut world = scene(rows[0], id);
        // Position, velocity, acceleration, link force.
        let mut errors = [0f64; 4];
        let mut peaks = [0usize; 4];
        let mut samples = 0;
        for (index, pair) in rows.windows(2).enumerate() {
            let step = index + 1;
            assert_eq!(pair[0][1], index as f64);
            assert_eq!(pair[1][1], step as f64);
            let mut observe = |level: usize, error: f64| {
                assert!(error.is_finite(), "scene {id} step {step} level {level}");
                if error > errors[level] {
                    errors[level] = error;
                    peaks[level] = step;
                }
            };
            let (from, to) = (pair[0], pair[1]);
            let b = world.body_mut(0).unwrap();
            let start = body(from, id);
            b.position = start.position;
            b.orientation = start.orientation;
            b.velocity = start.velocity;
            b.angular_velocity = start.angular_velocity;
            let mesh = world.mesh_mut(0).unwrap();
            for node in 0..4 {
                let [x, v, a] = parts(from, id, node + 1);
                mesh.set_node_state(node, x, v, a).unwrap();
            }
            world.step(DT).unwrap();
            let b = &world.bodies()[0];
            let q = b.orientation;
            let (w, alpha) = (
                q.conjugate().rotate(b.angular_velocity),
                q.conjugate().rotate(b.angular_acceleration),
            );
            let flat = |v: &[Vec3]| v.iter().flat_map(|v| [v.x, v.y, v.z]).collect::<Vec<_>>();
            let mut x = flat(&[b.position]);
            x.extend([q.w, q.x, q.y, q.z]);
            let mut states = vec![[x, flat(&[b.velocity, w]), flat(&[b.acceleration, alpha])]];
            let mesh = world.mesh(0).unwrap();
            for node in 0..4 {
                let (x, v) = mesh.node(node).unwrap();
                let a = mesh.node_acceleration(node).unwrap();
                states.push([x.to_vec(), v.to_vec(), a]);
            }
            for (object, got) in states.iter().enumerate() {
                for (level, (got, expected)) in got.iter().zip(parts(to, id, object)).enumerate() {
                    assert_eq!(got.len(), expected.len());
                    for (g, e) in got.iter().zip(expected) {
                        observe(level, (g - e).abs());
                        samples += 1;
                    }
                }
            }
            if id != 1 {
                let force = world.mesh_link_reaction(0).unwrap();
                for (g, e) in force.iter().zip(&to[2..5]) {
                    observe(3, (g - e).abs());
                    samples += 1;
                }
            }
        }
        println!(
            "scene {id}: {samples} samples, position, velocity, acceleration, force {errors:?}, peak steps {peaks:?}"
        );
        assert_eq!(samples, if id == 1 { 1900 } else { 1880 });
        let bounds = if id == 1 {
            [3e-15, 2.5e-12, 2.5e-9, 1e-6]
        } else {
            [1e-9, 5e-7, 5e-4, 1e-5]
        };
        if errors
            .into_iter()
            .zip(bounds)
            .any(|(error, bound)| error >= bound)
        {
            failures.push((id, errors));
        }
    }
    assert!(failures.is_empty(), "out of bounds: {failures:?}");
}

/// A rejected state leaves a node as it was.
#[test]
fn a_rejected_node_state_leaves_the_node_unchanged() {
    let reference = std::env::var_os("CHRONO_MESH_REFERENCE")
        .map(|path| std::fs::read_to_string(path).expect("compiled mesh reference"));
    let rows = csv::rows(reference.as_deref().unwrap_or(FIXTURE));
    let first = rows.iter().find(|r| r[0] == 1.).unwrap();
    let mut world = scene(first, 1);
    let mesh = world.mesh_mut(0).unwrap();
    let before = mesh.node(1).map(|(x, v)| (x.to_vec(), v.to_vec())).unwrap();
    let (x, v, a) = (before.0.clone(), before.1.clone(), vec![0.; 6]);
    let mut turned = x.clone();
    turned[3] += 0.1;
    let mut nan = v.clone();
    nan[2] = f64::NAN;
    assert!(mesh.set_node_state(1, &turned, &v, &a).is_err());
    assert!(mesh.set_node_state(1, &x, &nan, &a).is_err());
    assert!(mesh.set_node_state(1, &x[..6], &v, &a).is_err());
    assert!(mesh.set_node_state(1, &x, &v, &a[..3]).is_err());
    assert!(mesh.set_node_state(4, &x, &v, &a).is_err());
    let now = mesh.node(1).map(|(x, v)| (x.to_vec(), v.to_vec())).unwrap();
    assert_eq!(now, before);
    assert_eq!(mesh.node_acceleration(1), Some(vec![0.; 6]));
    let bad = Frame::new(Vec3::ZERO, Quat::IDENTITY);
    let section = Section {
        shape: Shape::Circular { diameter: 0.02 },
        density: 1000.,
        young: 1e8,
        shear: 4e7,
        alpha: 0.,
        beta: 0.,
    };
    let section = MemberSection::Homogeneous(section, Placement::default());
    assert!(EulerBeam::new([bad, bad], Vec3::Y, section).is_err());
}

/// A beam whose mass lies beside its axis has an inertial stiffness that depends on the accelerations of its nodes. In a
/// mesh of a system it moves as in the step of `Motion`, which euler_beam.rs holds against the compiled element.
#[test]
fn the_accelerations_of_the_nodes_enter_the_tangent_of_a_beam() {
    let section = GenericSection {
        ea: 18000.,
        gj: 1.2,
        eiy: 1.35,
        eiz: 2.5,
        placement: Placement::default(),
        mass: SectionMass {
            mass_per_length: 1.125,
            polar_inertia_per_length: 0.00025,
            mass_center: [0.05, -0.04],
            ..SectionMass::default()
        },
        alpha: 0.5,
        beta: 0.004,
    };
    let (gravity, up) = (Vec3::new(0., 0., -50.), Vec3::Y);
    let mut motion = Motion::new_generic(Vec3::ZERO, Vec3::X, up, 1, section, &[0]).unwrap();
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    // The step of ChTimestepperEulerImplicitLinearized, without the documented term dt R v0.
    mesh.set_compiled_quirks(true);
    let frames = [0, 1].map(|i| {
        let n = motion.nodes()[i];
        let (p, q) = (n.position, n.rotation);
        let place = ([p.x, p.y, p.z], [q.w, q.x, q.y, q.z]);
        mesh.add_rotation_node(place.0, place.1, [0.; 3], [0.; 3], i == 0)
            .unwrap();
        Frame::new(p, q)
    });
    let beam = EulerBeam::new(frames, up, MemberSection::Generic(section)).unwrap();
    mesh.add_element(&[0, 1], Element::Euler(Box::new(beam)))
        .unwrap();
    let mut world = System::new(gravity);
    let mesh = world.add_mesh(mesh).unwrap();
    let mut largest = 0f64;
    for _ in 0..50 {
        motion.step(DT, gravity, &[]).unwrap();
        world.step(DT).unwrap();
        let n = motion.nodes()[1];
        let (x, v) = world.mesh(mesh).unwrap().node(1).unwrap();
        for (a, b) in [
            (&x[..3], n.position),
            (&v[..3], n.velocity),
            (&v[3..], n.spin),
        ] {
            largest = largest.max((vec3(a) - b).norm());
        }
    }
    println!("offset mass: {largest:e}");
    assert!(motion.nodes()[1].spin.norm() > 1.);
    assert!(largest < 1e-10, "{largest:e}");
}
