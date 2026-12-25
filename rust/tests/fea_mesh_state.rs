//! The state functions of ChMesh on the mixed mesh of src/tests/rust/fea-mixed-step.sh (option --state), against the
//! compiled library, and their rejections.
//! Tolerance, declared before the comparison: 1e-10 relative to the largest value of the record.
use chrono_rs::fea::step::Mesh;

#[path = "common/csv.rs"]
mod csv;
#[path = "common/fea_mixed.rs"]
mod fea_mixed;

const TOLERANCE: f64 = 1e-10;

fn mesh() -> Mesh {
    fea_mixed::elements(&csv::rows(include_str!("fea-mixed-step.csv")), true, false)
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
    // A refused step does not count.
    assert!(mesh.step_chrono_implicit(f64::NAN).is_err());
    assert_eq!(mesh.call_counts(), (forces, matrices));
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
