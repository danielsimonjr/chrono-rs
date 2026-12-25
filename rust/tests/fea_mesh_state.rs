//! The state functions of ChMesh on the mixed mesh of src/tests/rust/fea-mixed-step.sh (option --state), against the
//! compiled library, and their rejections.
//! Tolerance, declared before the comparison: 1e-10 relative to the largest value of the record.
use chrono_rs::ancf_core::{ContactMaterial, ContactSettings};
use chrono_rs::fea::contact::mesh_surface::MeshFace;
use chrono_rs::fea::step::{CorotHexa, Element, Mesh};
use chrono_rs::hexa;
use chrono_rs::math::Vec3;
use chrono_rs::physics::Smc;

#[path = "common/csv.rs"]
mod csv;
#[path = "common/fea_mixed.rs"]
mod fea_mixed;

const TOLERANCE: f64 = 1e-10;

fn mesh() -> Mesh {
    fea_mixed::elements(&csv::rows(include_str!("fea-mixed-step.csv")), true, false)
}

fn settings() -> ContactSettings {
    ContactSettings {
        smc: Smc::default(),
        envelope: 0.03,
        margin: 0.01,
    }
}

fn record(id: f64) -> Vec<f64> {
    let rows = csv::rows(include_str!("fea-mixed-state.csv"));
    rows.into_iter().find(|r| r[0] == id).unwrap().split_off(1)
}

#[test]
fn state_functions_match_chrono() {
    let mut mesh = mesh();
    let mut samples = 0;
    let mut largest = 0f64;
    let mut check = |id: f64, got: &[f64]| {
        let expected = record(id);
        assert_eq!(got.len(), expected.len(), "record {id}");
        let scale = expected
            .iter()
            .fold(0f64, |m, x| m.max(x.abs()))
            .max(1e-300);
        let error = got
            .iter()
            .zip(&expected)
            .fold(0f64, |m, (g, e)| m.max((g - e).abs()));
        println!(
            "record {id}: {} values, error {error:e}, largest {scale:e}",
            got.len()
        );
        assert!(
            error <= TOLERANCE * scale,
            "record {id}: {error:e} of {scale:e}"
        );
        largest = largest.max(error / scale);
        samples += got.len();
    };
    let (nx, nv) = mesh.coordinate_counts();
    // The body is node 0 of the port and no node of the ChMesh; it is fixed here.
    let counts = [nx, nv, mesh.node_count() - 1, mesh.element_count()];
    check(10., &counts.map(|n| n as f64));
    let (x, v) = mesh.state();
    check(11., &x);
    check(12., &v);
    let w: Vec<f64> = (0..nv).map(|i| (1. + i as f64).sin()).collect();
    let a: Vec<f64> = (0..nv).map(|i| 3. * (i as f64).cos()).collect();
    let mut accelerated = mesh.clone();
    assert_eq!(mesh.accelerations(), vec![0.; nv]);
    accelerated.set_accelerations(&a).unwrap();
    check(13., &accelerated.accelerations());
    let d: Vec<f64> = w.iter().map(|w| 1e-2 * w).collect();
    let moved = mesh.increment_state(&x, &d).unwrap();
    check(14., &moved);
    check(15., &mesh.state_increment(&moved, &x).unwrap());
    check(16., &mesh.residual_forces().unwrap());
    let mut weightless = mesh.clone();
    weightless.set_gravity([0.; 3]).unwrap();
    check(17., &weightless.residual_forces().unwrap());
    check(18., &mesh.applied_forces(2.));
    check(19., &mesh.mass_product(&w, 0.7).unwrap());
    let (mut lumped, error) = mesh.lumped_mass(1.).unwrap();
    lumped.push(error);
    check(20., &lumped);
    let p = mesh.mass_properties().unwrap();
    let inertia = p.inertia.into_iter().flatten();
    let flat: Vec<f64> = [p.mass]
        .into_iter()
        .chain(p.center)
        .chain(inertia)
        .collect();
    check(21., &flat);
    let speeds: Vec<f64> = v.iter().zip(&w).map(|(v, w)| v + w).collect();
    mesh.set_state(&moved, &speeds).unwrap();
    check(22., &mesh.residual_forces().unwrap());
    // The body, node 0 of the port, gets an accumulator too.
    mesh.set_state(&x, &d).unwrap();
    assert_eq!(mesh.add_accumulator(1), Ok(0));
    let slots = mesh.add_accumulators().unwrap();
    let indices: Vec<f64> = slots.iter().map(|i| i.unwrap() as f64).collect();
    check(25., &indices[1..]);
    for (node, slot) in slots.iter().enumerate().skip(1) {
        let i = (node - 1) as f64;
        let turns = mesh.node(node).unwrap().0.len() == 7;
        let torque = if turns {
            [0.02, -0.01 * i, 0.03]
        } else {
            [0.; 3]
        };
        let force = [i.sin(), i.cos(), 0.1 * i];
        mesh.accumulate(node, slot.unwrap(), force, torque).unwrap();
    }
    check(26., &mesh.residual_forces().unwrap());
    mesh.empty_accumulators(&slots).unwrap();
    check(27., &mesh.residual_forces().unwrap());
    let faces = mesh.add_mesh_surface(&[], Some(&[1, 2, 3])).unwrap();
    mesh.add_mesh_surface(&[], None).unwrap();
    mesh.set_contact(settings()).unwrap();
    let cloud = mesh.add_node_cloud(&[1, 2], 0.005, ContactMaterial::default());
    let cloud = cloud.unwrap();
    let count = |mesh: &Mesh| (mesh.mesh_surfaces().len(), mesh.contact_surface_count());
    let (surfaces, contact_surfaces) = count(&mesh);
    assert_eq!(mesh.contact_surfaces().count(), contact_surfaces);
    let sizes = [
        surfaces,
        mesh.mesh_surface(faces).unwrap().len(),
        mesh.mesh_surfaces()[1].len(),
        contact_surfaces,
        mesh.contact_surface(cloud).unwrap().0.len(),
    ];
    mesh.clear_mesh_surfaces();
    mesh.clear_contact_surfaces();
    let (a, b) = count(&mesh);
    let sizes: Vec<f64> = sizes.into_iter().chain([a, b]).map(|n| n as f64).collect();
    check(28., &sizes);
    println!("{samples} samples, largest relative error {largest:e}");
}

/// The documented results where the compiled code differs: every element has mass, and the errors of lumping add up.
#[test]
fn mass_functions_count_every_element() {
    let mut mesh = mesh();
    let compiled = mesh.mass_properties().unwrap().mass;
    let compiled_error = mesh.lumped_mass(1.).unwrap().1;
    mesh.set_compiled_quirks(false);
    // The Reissner shell: 0.3 x 0.3 x 0.01 m of 500 kg/m³.
    let mass = mesh.mass_properties().unwrap().mass;
    assert!((mass - compiled - 0.45).abs() < 1e-12, "{mass} {compiled}");
    // The error is the sum of all entries of the mass matrix beside its diagonal.
    let error = mesh.lumped_mass(1.).unwrap().1;
    assert!(
        (error - compiled_error).abs() > 1.,
        "{error} {compiled_error}"
    );
    // A rigid translation has the momentum of the free nodes.
    let nv = mesh.coordinate_counts().1;
    assert_eq!(mesh.mass_product(&vec![0.; nv], 1.).unwrap(), vec![0.; nv]);
}

#[test]
fn rejected_states_leave_the_mesh_unchanged() {
    let mut mesh = mesh();
    let (x, v) = mesh.state();
    let mut nan = v.clone();
    nan[3] = f64::NAN;
    let mut turned = x.clone();
    // The scalar part of the last quaternion.
    let last = turned.len() - 4;
    turned[last] += 0.1;
    assert!(mesh.set_state(&turned, &v).is_err());
    assert!(mesh.set_state(&x, &nan).is_err());
    assert!(mesh.set_state(&x[1..], &v).is_err());
    assert!(mesh.set_state(&x, &v[1..]).is_err());
    assert!(mesh.set_accelerations(&nan).is_err());
    assert!(mesh.increment_state(&x, &nan).is_err());
    assert!(mesh.state_increment(&turned, &x).is_err());
    assert!(mesh.mass_product(&v, f64::INFINITY).is_err());
    assert!(mesh.lumped_mass(f64::NAN).is_err());
    assert_eq!(mesh.state(), (x, v));
    assert_eq!(mesh.accelerations(), vec![0.; mesh.coordinate_counts().1]);
}

/// Record 24: one evaluation of the forces and one of the matrices for each step.
#[test]
fn steps_count_their_evaluations_as_chrono() {
    let rows = csv::rows(include_str!("fea-mixed-step.csv"));
    let mut mesh = fea_mixed::elements(&rows, true, true);
    assert_eq!(mesh.call_counts(), (0, 0));
    mesh.step_chrono_implicit(1e-3).unwrap();
    mesh.reset_call_counts();
    for _ in 0..2 {
        mesh.step_chrono_implicit(1e-3).unwrap();
    }
    let expected = record(24.);
    let (forces, matrices) = mesh.call_counts();
    assert_eq!([forces as f64, matrices as f64], expected[..]);
    // Record 23: three force queries. The two matrix loads of the record are calls without a step, which the port lacks.
    mesh.reset_call_counts();
    for _ in 0..3 {
        mesh.residual_forces().unwrap();
    }
    assert_eq!(mesh.call_counts(), (record(23.)[0] as usize, 0));
    mesh.mass_properties().unwrap();
    assert_eq!(mesh.call_counts(), (3, 0));
    // A refused step does not count.
    assert!(mesh.step_chrono_implicit(f64::NAN).is_err());
    assert_eq!(mesh.call_counts(), (3, 0));
}

/// ClearElements keeps the nodes; ClearNodes leaves an empty mesh, which can be built again.
#[test]
fn cleared_meshes_can_be_built_again() {
    let mut mesh = mesh();
    let nodes = mesh.node_count();
    mesh.set_compiled_quirks(false);
    mesh.clear_elements();
    assert_eq!((mesh.node_count(), mesh.element_count()), (nodes, 0));
    assert_eq!(mesh.mass_properties().unwrap().mass, 0.);
    assert_eq!(mesh.contact_surface_count(), 0);
    mesh.clear_contact_surfaces();
    mesh.clear_nodes();
    assert_eq!(mesh.node_count(), 0);
    assert_eq!(mesh.coordinate_counts(), (0, 0));
    assert_eq!(mesh.state(), (vec![], vec![]));
    assert!(mesh.step_chrono_implicit(1e-3).is_err());
    assert_eq!(mesh.add_node(&[0.; 3], &[0.; 3], false), Ok(0));
}

#[test]
fn rejected_accumulators_leave_the_forces_unchanged() {
    let mut mesh = mesh();
    let slots = mesh.add_accumulators().unwrap();
    mesh.accumulate(2, 0, [1., 2., 3.], [0.; 3]).unwrap();
    let forces = mesh.applied_forces(1.);
    assert!(mesh.accumulate(2, 1, [1.; 3], [0.; 3]).is_err());
    assert!(mesh.accumulate(99, 0, [1.; 3], [0.; 3]).is_err());
    assert!(mesh.accumulate(2, 0, [f64::NAN; 3], [0.; 3]).is_err());
    // A node without rotation takes no torque.
    assert!(mesh.accumulate(2, 0, [1.; 3], [1.; 3]).is_err());
    assert!(mesh.empty_accumulators(&slots[1..]).is_err());
    let mut absent = slots.clone();
    *absent.last_mut().unwrap() = Some(1);
    assert!(mesh.empty_accumulators(&absent).is_err());
    assert!(mesh.add_accumulator(99).is_err());
    assert_eq!(mesh.applied_forces(1.), forces);
}

#[test]
fn surfaces_keep_their_faces_and_refuse_others() {
    let mut mesh = mesh();
    let tetrahedron = MeshFace::Tetrahedron {
        element: 0,
        face: 3,
    };
    let shell = MeshFace::Shell { element: 1 };
    let id = mesh.add_mesh_surface(&[shell, tetrahedron], None).unwrap();
    assert_eq!(mesh.mesh_surface(id), Some(&[shell, tetrahedron][..]));
    // Face 3 of the tetrahedron holds its first three nodes; every shell belongs to the set.
    let id = mesh.add_mesh_surface(&[], Some(&[1, 2, 3])).unwrap();
    let shells = (1..4).map(|element| MeshFace::Shell { element });
    let expected: Vec<MeshFace> = [tetrahedron].into_iter().chain(shells).collect();
    assert_eq!(mesh.mesh_surface(id), Some(&expected[..]));
    let absent = MeshFace::Shell { element: 9 };
    let wrong = MeshFace::Hexahedron {
        element: 0,
        face: 0,
    };
    let far = MeshFace::Tetrahedron {
        element: 0,
        face: 4,
    };
    for face in [absent, wrong, far] {
        assert!(mesh.add_mesh_surface(&[shell, face], None).is_err());
    }
    assert!(mesh.add_mesh_surface(&[], Some(&[99])).is_err());
    assert_eq!(mesh.mesh_surfaces().len(), 2);
    assert_eq!(mesh.mesh_surface(2), None);
    assert!(mesh.contact_surface(0).is_none());
    mesh.clear_elements();
    assert!(mesh.mesh_surfaces().is_empty());
}

/// The contact boxes belong to nodes, so they go with the nodes; a mesh that is built again steps.
#[test]
fn cleared_nodes_take_their_contact_boxes_along() {
    let mut mesh = mesh();
    mesh.set_contact(settings()).unwrap();
    let material = ContactMaterial::default();
    mesh.add_contact_box(0, [0.1; 3], material).unwrap();
    mesh.add_node_cloud(&[1, 2], 0.005, material).unwrap();
    mesh.clear_nodes();
    let node = mesh.add_node(&[0., 0., 1.], &[0.; 3], false).unwrap();
    mesh.set_node_mass(node, 1., [[0.; 3]; 3]).unwrap();
    mesh.set_gravity([0., 0., -10.]).unwrap();
    mesh.step_chrono_implicit(1e-3).unwrap();
    assert!((mesh.node(node).unwrap().1[2] + 1e-2).abs() < 1e-15);
}

/// The nodes of the compiled mesh have no mass of their own and start without rotation. A turned node with mass and products
/// of inertia against the formulas of `ChVariablesBodyOwnMass`: `c m w`, `c J w` and the sum of the products of inertia.
#[test]
fn a_node_with_mass_follows_its_formulas() {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let q = [0.8, 0., 0.6, 0.];
    let node = mesh.add_rotation_node([1., 2., 3.], q, [0.; 3], [0.; 3], false);
    let inertia = [[2., 0.5, 0.25], [0.5, 3., -0.125], [0.25, -0.125, 4.]];
    mesh.set_node_mass(node.unwrap(), 1.5, inertia).unwrap();
    let w = [1., -2., 3., 0.5, 1., -1.];
    let expected = [3., -6., 9., 2.5, 6.75, -8.];
    assert_eq!(mesh.mass_product(&w, 2.).unwrap(), expected);
    let (diagonal, error) = mesh.lumped_mass(2.).unwrap();
    assert_eq!(diagonal, [3., 3., 3., 4., 6., 8.]);
    assert_eq!(error, 0.625);
    // The increment of a rotation is in the axes of the node: a turn of 0.1 about its z axis.
    let (x, _) = mesh.state();
    let d = [0.1, 0., 0., 0., 0., 0.1];
    let moved = mesh.increment_state(&x, &d).unwrap();
    for (got, expected) in mesh.state_increment(&moved, &x).unwrap().iter().zip(d) {
        assert!((got - expected).abs() < 1e-15, "{got} {expected}");
    }
}

/// `ChMeshSurface::AddFacesFromNodeSet` misses the face of a hexahedron that holds its last node; the documented surface
/// has it. A second node cloud has its own nodes.
#[test]
fn surfaces_of_a_brick_follow_the_compiled_mesh_on_request() {
    let corners = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
    let points = [0., 1.].map(|z| corners.map(|[x, y]| Vec3::new(x, y, z)));
    let points = points.concat();
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    for p in &points {
        mesh.add_node(&[p.x, p.y, p.z], &[0.; 3], false).unwrap();
    }
    let material = hexa::Material::new(1e6, 0.3, 1000.).unwrap();
    let brick = hexa::Element::new(hexa::Kind::Hexa8, &points, material, None).unwrap();
    let nodes: Vec<usize> = (0..8).collect();
    let brick = Element::Hexa(Box::new(CorotHexa::new(brick)));
    mesh.add_element(&nodes, brick).unwrap();
    let count = |mesh: &mut Mesh| {
        let id = mesh.add_mesh_surface(&[], Some(&nodes)).unwrap();
        mesh.mesh_surface(id).unwrap().len()
    };
    assert_eq!(count(&mut mesh), 6);
    mesh.set_compiled_quirks(true);
    assert_eq!(count(&mut mesh), 3);
    mesh.set_contact(settings()).unwrap();
    for (nodes, radius) in [(&[0, 1][..], 0.005), (&[5, 6, 7], 0.25)] {
        let material = ContactMaterial::default();
        let id = mesh.add_node_cloud(nodes, radius, material).unwrap();
        let cloud = mesh.contact_surface(id).unwrap();
        assert_eq!((cloud.0, cloud.1), (nodes, radius));
    }
}
