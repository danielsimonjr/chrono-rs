//! ChLoadNodeXYZBodyBushing in the mixed mesh (`Mesh::add_node_xyz_body_bushing`): the free body and tetrahedron of
//! fea-linearized-damping with two bushings whose forces are ChFunctionInterp tables (clamped and extrapolated) and
//! the default zero function, one in the frame of the constructor and one in a turned application frame, stepped
//! by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU over 50 steps of 2 ms with the first bushing stiff
//! and plain (src/tests/rust/fea-xyz-body-bushing.sh).
//!
//! `GetForce` after a compiled step is the force at the end of the step, which the mesh reports after the next
//! one (`body_load_output` gives the force at the start of the last step), so the forces compare one step later.
//!
//! Tolerances, declared before the comparison, on the states (m, m/s, rad/s, quaternion) and the bushing forces
//! (N): 1e-11 for the plain run, whose forces of up to 20 N and states differ only in summation order, and 3e-7
//! for the stiff one, as fea-linearized-damping: its Jacobians are backward differences of Q with increments of
//! 1e-8, which magnify the last bit of forces of tens of newtons to about 1e-8 per step.
use chrono_rs::{
    fea::step::{CorotTetra, Element, Mesh},
    functions::Interpolator,
    math::{Frame, Quat, Vec3},
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-xyz-body-bushing.csv");
const PLAIN_TOL: f64 = 1e-11;
const STIFF_TOL: f64 = 3e-7;

fn table(points: &[(f64, f64)], extrapolate: bool) -> Option<Interpolator> {
    Some(Interpolator::new(points.to_vec(), extrapolate).unwrap())
}

fn mesh(initial: &[f64], stiff: bool) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    let (x, w) = (&initial[3..10], &initial[10..16]);
    mesh.add_rotation_node(
        [x[0], x[1], x[2]],
        [x[3], x[4], x[5], x[6]],
        [w[0], w[1], w[2]],
        [w[3], w[4], w[5]],
        false,
    )
    .unwrap();
    mesh.set_node_mass(0, 2., [[0.02, 0., 0.], [0., 0.03, 0.], [0., 0., 0.04]])
        .unwrap();
    let mut tet = [Vec3::ZERO; 4];
    for (n, p) in tet.iter_mut().enumerate() {
        let r = &initial[16 + 6 * n..22 + 6 * n];
        mesh.add_node(&r[..3], &r[3..], false).unwrap();
        *p = Vec3::new(r[0], r[1], r[2]);
    }
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let tetra = CorotTetra::new(tet, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
        .unwrap();
    let forces = [
        table(&[(-0.005, 2.), (0., 0.), (0.005, -3.)], false),
        table(&[(-0.01, 2.), (0.005, -1.), (0.02, -5.)], true),
        None,
    ];
    assert_eq!(
        mesh.add_node_xyz_body_bushing(1, 0, None, forces, [1., 2., 3.], stiff)
            .unwrap(),
        0
    );
    let frame = Frame {
        position: Vec3::new(0.1, -0.1, -0.2),
        rotation: Quat::from_axis_angle(Vec3::Z, 0.4),
    };
    let forces = [
        table(&[(-1., 100.), (1., -100.)], true),
        table(&[(-0.02, 3.), (0.02, -3.)], false),
        table(&[(-0.5, 30.), (-0.3, 10.), (-0.2, 0.)], true),
    ];
    mesh.add_node_xyz_body_bushing(2, 0, Some(frame), forces, [0.5; 3], false)
        .unwrap();
    mesh
}

fn record(mesh: &Mesh) -> Vec<f64> {
    let mut out: Vec<f64> = (0..5)
        .flat_map(|n| {
            let (x, v) = mesh.node(n).unwrap();
            x.iter().chain(v).copied().collect::<Vec<_>>()
        })
        .collect();
    for id in 0..2 {
        out.extend(mesh.body_load_output(id).unwrap().0);
    }
    out
}

fn replay(run: f64, rows: &[Vec<f64>]) -> f64 {
    let rows: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == run).collect();
    assert_eq!(rows.len(), 51);
    let mut mesh = mesh(rows[0], run == 0.);
    let mut worst = 0f64;
    for (step, r) in rows.iter().enumerate().skip(1) {
        mesh.step_chrono_implicit(2e-3).unwrap();
        assert!((mesh.time() - r[2]).abs() < 1e-15);
        let now = record(&mesh);
        for (a, b) in now[..37].iter().zip(&r[3..40]) {
            worst = worst.max((a - b).abs());
        }
        // GetForce after a compiled step is the force at its end, which the next step evaluates first.
        if step > 1 {
            for (a, b) in now[37..].iter().zip(&rows[step - 1][40..]) {
                worst = worst.max((a - b).abs());
            }
        }
    }
    worst
}

#[test]
fn bushings_replay_the_compiled_steps() {
    let rows = csv::rows(FIXTURE);
    assert_eq!(rows.len(), 102);
    assert!(rows.iter().all(|r| r.len() == 46));
    let stiff = replay(0., &rows);
    let plain = replay(1., &rows);
    println!("largest errors: stiff {stiff:e}, plain {plain:e}");
    assert!(stiff <= STIFF_TOL, "{stiff}");
    assert!(plain <= PLAIN_TOL, "{plain}");
}

#[test]
fn rejected_bushings_leave_the_mesh_unchanged() {
    let rows = csv::rows(FIXTURE);
    let mut m = mesh(&rows[0], false);
    let turned = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    let none = || [None, None, None];
    // A rotation node as the node, an additive node as the body, the same node, a bad frame, a non-finite damping.
    assert!(m
        .add_node_xyz_body_bushing(0, 0, None, none(), [0.; 3], false)
        .is_err());
    assert!(m
        .add_node_xyz_body_bushing(1, 2, None, none(), [0.; 3], false)
        .is_err());
    assert!(m
        .add_node_xyz_body_bushing(1, 0, Some(turned), none(), [0.; 3], false)
        .is_err());
    assert!(m
        .add_node_xyz_body_bushing(1, 0, None, none(), [f64::NAN, 0., 0.], false)
        .is_err());
    assert!(m
        .add_node_xyz_body_bushing(9, 0, None, none(), [0.; 3], false)
        .is_err());
    let mut reference = mesh(&rows[0], false);
    m.step_chrono_implicit(2e-3).unwrap();
    reference.step_chrono_implicit(2e-3).unwrap();
    assert_eq!(record(&m), record(&reference));
    // A bushing without forces or damping changes nothing.
    let mut idle = mesh(&rows[0], false);
    assert_eq!(
        idle.add_node_xyz_body_bushing(3, 0, None, none(), [0.; 3], true)
            .unwrap(),
        2
    );
    idle.step_chrono_implicit(2e-3).unwrap();
    assert_eq!(record(&idle)[..37], record(&reference)[..37]);
}

#[test]
fn damping_rest_length_and_copies_of_the_loads() {
    let rows = csv::rows(FIXTURE);
    // mesh() adds the two bushings as loads 0 and 1: ChLoadNodeXYZBodyBushing::GetDamping.
    let mut m = mesh(&rows[0], true);
    assert_eq!(m.xyz_bushing_damping(0), Some([1., 2., 3.]));
    assert_eq!(m.xyz_bushing_damping(1), Some([0.5; 3]));
    assert_eq!(m.xyz_bushing_damping(2), None);
    let spring = m
        .add_node_body_spring(4, 0, None, [100., 0.5, 0.125], false, false)
        .unwrap();
    assert_eq!(m.body_spring_law(spring), Some([100., 0.5, 0.125]));
    assert_eq!(m.body_spring_law(0), None);
    assert_eq!(m.xyz_bushing_damping(spring), None);
    // Clone: a copy of bushing 1 steps as bushing 1 added a second time, bit for bit.
    assert_eq!(m.copy_body_load(1), Ok(3));
    assert_eq!(m.xyz_bushing_damping(3), Some([0.5; 3]));
    assert_eq!(
        m.copy_body_load(9),
        Err(chrono_rs::ancf_core::Error::InvalidInput)
    );
    let mut copied = mesh(&rows[0], true);
    let mut added = mesh(&rows[0], true);
    assert_eq!(copied.copy_body_load(1), Ok(2));
    let frame = Frame {
        position: Vec3::new(0.1, -0.1, -0.2),
        rotation: Quat::from_axis_angle(Vec3::Z, 0.4),
    };
    let forces = [
        table(&[(-1., 100.), (1., -100.)], true),
        table(&[(-0.02, 3.), (0.02, -3.)], false),
        table(&[(-0.5, 30.), (-0.3, 10.), (-0.2, 0.)], true),
    ];
    added
        .add_node_xyz_body_bushing(2, 0, Some(frame), forces, [0.5; 3], false)
        .unwrap();
    let mut single = mesh(&rows[0], true);
    for _ in 0..5 {
        copied.step_chrono_implicit(2e-3).unwrap();
        added.step_chrono_implicit(2e-3).unwrap();
        single.step_chrono_implicit(2e-3).unwrap();
    }
    assert_eq!(record(&copied), record(&added));
    assert_eq!(copied.body_load_output(2), added.body_load_output(2));
    assert_ne!(record(&copied), record(&single));
}
