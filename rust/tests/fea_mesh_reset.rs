//! ChMesh::ResetInitialization, SyncCollisionModels, IsCollisionEnabled and the timers of ChMesh against the compiled
//! library (src/tests/rust/fea-mesh-reset.sh) on one element of each kind.
//! Tolerances: forces 1e-11 of the largest force on the element (measured 9.6e-13); positions and velocities as
//! [`STATE`]; frames 1e-15 (measured 1.4e-16).
use chrono_rs::ancf_core::{
    solid::{Method, Solid},
    ContactMaterial, ContactSettings, Error,
};
use chrono_rs::beam::{
    self,
    ancf::CableSection,
    euler::{EulerBeam, MemberSection, Section, Shape},
};
use chrono_rs::beam_ancf::MaterialBeamAncf;
use chrono_rs::fea::step::{AncfCable, AxialBar, CorotTetra, Element, Mesh, ReissnerShell};
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::Smc;
use chrono_rs::tetra::Rayleigh;
use chrono_rs::{beam_ancf_3243, shell_ancf, shell_ancf_3833, shell_reissner};

#[path = "common/csv.rs"]
mod csv;

const FORCE: f64 = 1e-11;
const FRAME: f64 = 1e-15;
/// Bounds of the positions and velocities (m, rad, m/s, rad/s) after a step, by element; measured at most 1.5e-14 and
/// 1.3e-11. C++ and the port take the Jacobian of the cable from forward differences of 1e-8 (ChElementCableANCF.cpp,
/// ComputeInternalJacobians), which magnify the rounding of its forces by 1e8: measured 1.1e-10 and 1.9e-7. The 3833 shell
/// is 0.02 m thick, so its slopes have little mass: measured 2.4e-13 and 3.4e-10.
const STATE: [[f64; 2]; 8] = {
    let mut bounds = [[1e-13, 1e-10]; 8];
    bounds[2] = [1e-9, 1e-6];
    bounds[5] = [2e-12, 3e-9];
    bounds
};
/// The nodes of each element, and their velocity coordinates by kind.
const ELEMENTS: [std::ops::Range<usize>; 8] =
    [0..4, 4..6, 6..8, 8..10, 10..14, 14..22, 22..26, 26..28];
const WIDTHS: [(usize, usize); 5] = [(3, 3), (6, 6), (9, 9), (7, 6), (12, 12)];

fn rows() -> Vec<Vec<f64>> {
    csv::rows(include_str!("fea-mesh-reset.csv"))
}

fn record(id: f64) -> Vec<f64> {
    rows()
        .into_iter()
        .find(|r| r[0] == id)
        .unwrap()
        .split_off(1)
}

fn vectors<const N: usize>(x: &[f64]) -> [Vec3; N] {
    assert_eq!(x.len(), 3 * N);
    std::array::from_fn(|i| Vec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]))
}

fn frames<const N: usize>(x: &[f64]) -> [Frame; N] {
    assert_eq!(x.len(), 7 * N);
    std::array::from_fn(|i| {
        let x = &x[7 * i..];
        let q = Quat::new(x[3], x[4], x[5], x[6]);
        Frame::new(Vec3::new(x[0], x[1], x[2]), q)
    })
}

fn solid(e: Solid) -> Result<Element, Error> {
    Ok(Element::Solid(Box::new(e)))
}

/// The scene with its nodes in the state of the records `state` (1 or 2), which is the reference of its elements.
fn scene(state: f64) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows().iter().filter(|r| r[0] == state) {
        let (np, nv) = WIDTHS[r[2] as usize];
        let (x, v) = (&r[4..4 + np], &r[4 + np..4 + np + nv]);
        let added = if np == 7 {
            let q = [x[3], x[4], x[5], x[6]];
            let w = [v[3], v[4], v[5]];
            mesh.add_rotation_node([x[0], x[1], x[2]], q, [v[0], v[1], v[2]], w, r[3] == 1.)
        } else {
            mesh.add_node(x, v, r[3] == 1.)
        };
        assert_eq!(added, Ok(r[1] as usize));
    }
    type Build = Box<dyn Fn(&[f64]) -> Result<Element, Error> + Send + Sync>;
    let mut add = |i: usize, build: Build| {
        let ids: Vec<usize> = ELEMENTS[i].clone().collect();
        assert_eq!(mesh.add_built_element(&ids, build), Ok(i));
    };
    let rayleigh = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    add(
        0,
        Box::new(move |x| {
            let e = CorotTetra::new(vectors(x), 1000., 2e6, 0.3, rayleigh)?;
            Ok(Element::Tetra(Box::new(e)))
        }),
    );
    add(
        1,
        Box::new(|x| {
            let e = AxialBar::new(vectors(x), 1e-4, 2000., 1e7, 0.002)?;
            Ok(Element::Bar(Box::new(e)))
        }),
    );
    let rope = CableSection {
        density: 1500.,
        young: 1e7,
        alpha: 0.003,
        ..CableSection::with_diameter(0.02)
    };
    add(
        2,
        Box::new(move |x| Ok(Element::Cable(Box::new(AncfCable::new(&rope, vectors(x))?)))),
    );
    add(
        3,
        Box::new(|x| {
            let section = Section {
                shape: Shape::Rectangular {
                    width_y: 0.02,
                    width_z: 0.03,
                },
                density: 1200.,
                young: 1e8,
                shear: 4e7,
                alpha: 0.2,
                beta: 0.001,
            };
            let section = MemberSection::Homogeneous(section, beam::Section::default());
            let e = EulerBeam::new(frames(x), Vec3::Z, section)?;
            Ok(Element::Euler(Box::new(e)))
        }),
    );
    let layer = |thickness, angle, density, young, poisson| shell_ancf::Layer {
        thickness,
        angle,
        material: shell_ancf::Material::isotropic(density, young, poisson).unwrap(),
    };
    let layers = [
        layer(0.01, 0., 500., 1e6, 0.3),
        layer(0.02, 0.4, 700., 2e6, 0.2),
    ];
    add(
        4,
        Box::new(move |x| {
            let e = shell_ancf::Element::new(x.try_into().unwrap(), 0.3, 0.3, &layers, 0.01)?;
            Ok(Element::ShellAncf(Box::new(e)))
        }),
    );
    let layer = layer(0.02, 0., 500., 5e6, 0.3);
    add(
        5,
        Box::new(move |x| {
            solid(shell_ancf_3833::new(
                x,
                &[layer],
                0.01,
                0.,
                Method::ContInt,
            )?)
        }),
    );
    add(
        6,
        Box::new(|x| {
            let nodes = frames::<4>(x).map(|f| shell_reissner::Node::new(f.position, f.rotation));
            let elasticity = shell_reissner::Elasticity::isotropic(1e6, 0.3, 1., 0.1).unwrap();
            let layer = shell_reissner::Layer {
                thickness: 0.01,
                angle: 0.,
                material: shell_reissner::Material::new(500., elasticity, Some(0.01)).unwrap(),
            };
            let e = shell_reissner::Element::new(&nodes, vec![layer], None).unwrap();
            let e = ReissnerShell::new(e).with_compiled_quirks(true);
            Ok(Element::Reissner(Box::new(e)))
        }),
    );
    add(
        7,
        Box::new(|x| {
            let material = MaterialBeamAncf::isotropic(800., 1e6, 0.3, 0.85, 0.85)?;
            let size = [0.4, 0.05, 0.04];
            solid(beam_ancf_3243::new(
                x,
                size,
                &material,
                0.01,
                Method::ContInt,
            )?)
        }),
    );
    mesh
}

fn move_nodes(mesh: &mut Mesh) {
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let (np, nv) = WIDTHS[r[2] as usize];
        let (x, v) = r[4..].split_at(np);
        mesh.set_node_state(r[1] as usize, x, &v[..nv], &vec![0.; nv])
            .unwrap();
    }
}

/// Compare the forces of the free nodes element by element; the largest relative error.
fn forces(mesh: &Mesh, id: f64) -> f64 {
    let (got, expected) = (mesh.residual_forces().unwrap(), record(id));
    assert_eq!(got.len(), expected.len());
    let mut at = 0;
    let mut largest = 0f64;
    for (e, nodes) in ELEMENTS.iter().enumerate() {
        // The first node of each element is fixed.
        let n: usize = nodes
            .clone()
            .skip(1)
            .map(|i| mesh.node(i).unwrap().1.len())
            .sum();
        let (g, r) = (&got[at..at + n], &expected[at..at + n]);
        let scale = r.iter().fold(0f64, |m, a| m.max(a.abs()));
        let error = g.iter().zip(r).fold(0f64, |m, (a, b)| m.max((a - b).abs())) / scale;
        println!("record {id}, element {e}: {error:e}");
        assert!(error <= FORCE, "record {id}, element {e}: {error:e}");
        largest = largest.max(error);
        at += n;
    }
    assert_eq!(at, got.len());
    largest
}

/// Compare the coordinates of the free nodes after five steps, element by element; the largest errors.
fn steps(mesh: &mut Mesh, id: f64) -> [[f64; 2]; 8] {
    let mut largest = [[0f64; 2]; 8];
    for k in 1..=5 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let (x, v) = mesh.state();
        let expected = record(id + f64::from(k));
        assert_eq!(x.len() + v.len(), expected.len());
        let mut at = [0; 2];
        let parts = [(&x[..], &expected[..x.len()]), (&v, &expected[x.len()..])];
        for (e, nodes) in ELEMENTS.iter().enumerate() {
            for i in nodes.clone().skip(1) {
                let (q, w) = mesh.node(i).unwrap();
                for (part, n) in [q.len(), w.len()].into_iter().enumerate() {
                    let range = at[part]..at[part] + n;
                    at[part] = range.end;
                    for (a, b) in parts[part].0[range.clone()]
                        .iter()
                        .zip(&parts[part].1[range])
                    {
                        let error = (a - b).abs();
                        let bound = STATE[e][part];
                        assert!(error <= bound, "record {id} + {k}, element {e}: {error:e}");
                        largest[e][part] = largest[e][part].max(error);
                    }
                }
            }
        }
        assert_eq!(at, [x.len(), v.len()]);
    }
    largest
}

#[test]
fn compiled_reset_matches_chrono() {
    let mut mesh = scene(1.);
    move_nodes(&mut mesh);
    let mut force = forces(&mesh, 3.);
    mesh.reset_initialization().unwrap();
    force = force.max(forces(&mesh, 4.));
    let state = steps(&mut mesh, 10.);
    mesh.reset_initialization().unwrap();
    force = force.max(forces(&mesh, 5.));
    println!("largest force error {force:e}, state errors {state:?}");

    let material = ContactMaterial::default();
    mesh.set_contact(ContactSettings {
        smc: Smc::default(),
        envelope: 0.,
        margin: 0.01,
    })
    .unwrap();
    mesh.add_node_cloud(&[0, 1, 2, 3], 0.01, material).unwrap();
    mesh.add_node_cloud(&[8, 9], 0.02, material).unwrap();
    let mut largest = 0f64;
    let mut models = 0;
    for r in rows().iter().filter(|r| r[0] == 8.) {
        let surface = mesh.synced_contact_surface(r[1] as usize).unwrap();
        let first = [0, 8][r[1] as usize];
        let frame = surface.contactable(r[2] as usize - first).unwrap();
        let frame = frame.collision_model_frame();
        let (p, q) = (frame.position, frame.rotation);
        for (a, b) in [p.x, p.y, p.z, q.w, q.x, q.y, q.z].iter().zip(&r[3..]) {
            largest = largest.max((a - b).abs());
        }
        models += 1;
    }
    assert_eq!(models, 6);
    assert!(mesh.synced_contact_surface(2).is_none());
    println!("largest frame error {largest:e}");
    assert!(largest <= FRAME, "{largest:e}");
}

/// Without the compiled quirks every element takes the current state as its reference, as a mesh that is built there.
#[test]
fn reset_takes_the_current_state_as_the_reference() {
    let mut mesh = scene(1.);
    move_nodes(&mut mesh);
    mesh.set_compiled_quirks(false);
    mesh.reset_initialization().unwrap();
    // The step of the reference has the compiled quirk of ChTimestepperEulerImplicitLinearized.
    mesh.set_compiled_quirks(true);
    let force = forces(&mesh, 6.);
    let state = steps(&mut mesh, 20.);
    println!("largest force error {force:e}, state errors {state:?}");
}

#[test]
fn a_refused_reset_changes_nothing() {
    let mut mesh = scene(1.);
    // Four nodes in one plane give no tetrahedron.
    mesh.set_node_state(3, &[0.2, 0.1, 0.], &[0.; 3], &[0.; 3])
        .unwrap();
    for quirks in [true, false] {
        mesh.set_compiled_quirks(quirks);
        assert!(mesh.reset_initialization().is_err());
    }
    // The elements have their old reference.
    move_nodes(&mut mesh);
    mesh.set_compiled_quirks(true);
    forces(&mesh, 3.);
    // An element that was added ready-made has no way to be built again.
    let mut mesh = scene(1.);
    let ids = [0, 1, 2, 3];
    let x = mesh.gather(&ids).unwrap();
    let tetra = CorotTetra::new(
        vectors(&x),
        1000.,
        2e6,
        0.3,
        Rayleigh {
            alpha: 0.,
            beta: 0.,
        },
    )
    .unwrap();
    mesh.add_element(&ids, Element::Tetra(Box::new(tetra)))
        .unwrap();
    let before = mesh.residual_forces().unwrap();
    mesh.set_compiled_quirks(false);
    assert_eq!(mesh.reset_initialization(), Err(Error::InvalidInput));
    assert_eq!(mesh.residual_forces().unwrap(), before);
}

#[test]
fn timers_take_the_readings_of_the_clock() {
    use std::sync::atomic::{AtomicU64, Ordering};
    // Every reading is one second later than the last.
    static SECONDS: AtomicU64 = AtomicU64::new(0);
    fn clock() -> u64 {
        SECONDS.fetch_add(1, Ordering::Relaxed) * 1_000_000_000
    }
    let compiled = record(7.);
    let mut mesh = scene(2.);
    assert_eq!(
        f64::from(u8::from(mesh.is_collision_enabled())),
        compiled[0]
    );
    let mut plain = mesh.clone();
    let times = |m: &Mesh| [m.time_internal_forces(), m.time_jacobian_load()];
    plain.step_chrono_implicit(1e-3).unwrap();
    assert_eq!(times(&plain), [0., 0.]);
    mesh.set_clock(Some(clock));
    for _ in 0..2 {
        mesh.step_chrono_implicit(1e-3).unwrap();
    }
    // One interval of each kind per step.
    assert_eq!(times(&mesh), [2., 2.]);
    assert_eq!(
        times(&mesh).map(|t| f64::from(u8::from(t > 0.))),
        compiled[1..3]
    );
    mesh.reset_timers();
    assert_eq!(times(&mesh), compiled[3..5]);

    // The same step that stops at each reading, and its end before that.
    let start = scene(2.);
    let mut step = start.clone().timed_step(1e-3);
    let mut readings = 0;
    let (stepped, result) = loop {
        readings += 1;
        if let Some(end) = step.resume(readings * readings * 1_000_000_000) {
            break end;
        }
    };
    assert_eq!((readings, result), (4, Some(Ok(()))));
    assert_eq!(stepped.state(), plain.state());
    assert_eq!(times(&stepped), [3., 7.]);
    // Three of them are three plain steps, with the internal state that the elements keep between steps.
    let (mut mesh, mut plain) = (start.clone(), start.clone());
    for _ in 0..3 {
        plain.step_chrono_implicit(1e-3).unwrap();
        let mut step = mesh.timed_step(1e-3);
        mesh = loop {
            if let Some((mesh, result)) = step.resume(0) {
                assert_eq!(result, Some(Ok(())));
                break mesh;
            }
        };
    }
    assert_eq!(mesh.state(), plain.state());
    let mut step = start.clone().timed_step(1e-3);
    assert!(step.resume(0).is_none() && step.resume(1).is_none());
    let cancelled = step.cancel().unwrap();
    assert_eq!(cancelled.state(), start.state());
    // The timers and the counts are part of the mesh.
    assert_eq!(times(&cancelled), times(&start));
    assert_eq!(cancelled.call_counts(), start.call_counts());
    let forces = |m: &Mesh| m.residual_forces().unwrap();
    assert_eq!(forces(&cancelled), forces(&start));
    let (_, refused) = start.timed_step(0.).resume(0).unwrap();
    assert_eq!(refused, Some(Err(Error::InvalidInput)));
}
