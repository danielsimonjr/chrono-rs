//! ChSystem::GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix, GetConstraintJacobianMatrix and WriteSystemMatrices,
//! replayed against `core-system-matrices.csv` (src/tests/rust/core-system-matrices.sh): two bodies joined to the ground
//! and to each other by rods, a spring and a sleeping body, at the start and with both bodies moved.
use chrono_rs::{
    joints::{Joint, Mode},
    math::{Quat, Vec3},
    physics::{Body, Error, MatrixKind, System, SystemMatrix},
    tsda::{ForceLaw, Response},
};

/// Absolute tolerance of the getters, declared before the comparison. The masses are copies; the Jacobian entries
/// are a few products and quotients of the same poses.
const TOLERANCE: f64 = 1e-14;

fn scene(moved: bool) -> System {
    let mut sys = System::new(Vec3::new(0., -9.81, 0.));
    sys.joint_solver = chrono_rs::joints::Solver::Psor;
    sys.set_sleeping_allowed(true);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    sys.add_body(ground);
    let mut a = Body::new(2., Vec3::new(1., 0.5, 0.)).unwrap();
    a.inertia = Vec3::new(0.4, 0.7, 1.1);
    a.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.3);
    let anchor_a = a.position + a.orientation.rotate(Vec3::new(-0.2, 0.1, 0.));
    let anchor_ab = a.position + a.orientation.rotate(Vec3::new(0.1, 0., 0.05));
    sys.add_body(a);
    let mut b = Body::new(1.5, Vec3::new(2., 0., 0.5)).unwrap();
    b.inertia = Vec3::new(0.2, 0.3, 0.4);
    b.velocity = Vec3::new(0., 0., 0.5);
    sys.add_body(b);
    sys.add_body(Body::new(1., Vec3::new(5., 0., 0.)).unwrap());
    sys.joints.push(Joint::DistanceAt {
        a: 0,
        b: 1,
        local_a: Vec3::new(0., 1., 0.),
        local_b: Vec3::new(-0.2, 0.1, 0.),
        length: (anchor_a - Vec3::new(0., 1., 0.)).norm(),
        mode: Mode::Rod,
    });
    sys.joints.push(Joint::DistanceAt {
        a: 1,
        b: 2,
        local_a: Vec3::new(0.1, 0., 0.05),
        local_b: Vec3::ZERO,
        length: (Vec3::new(2., 0., 0.5) - anchor_ab).norm(),
        mode: Mode::Rod,
    });
    let law = ForceLaw {
        rest_length: 0.,
        spring: Response::Linear(50.),
        damper: Response::Linear(0.5),
        stops: None,
        preload: 0.,
        stop_curves: None,
    };
    sys.add_tsda(0, 2, Vec3::new(2., 1., 0.), Vec3::ZERO, law)
        .unwrap();
    sys.body_mut(3).unwrap().sleep.asleep = true;
    if moved {
        let a = sys.body_mut(1).unwrap();
        a.position = Vec3::new(1.1, 0.4, 0.1);
        a.orientation = Quat::from_axis_angle(Vec3::new(0., 1., 1.), 0.5);
        sys.body_mut(2).unwrap().position = Vec3::new(2.2, -0.1, 0.6);
    }
    sys
}

fn nonzeros(m: &SystemMatrix) -> Vec<(usize, usize, f64)> {
    m.entries.iter().copied().filter(|e| e.2 != 0.).collect()
}

#[test]
fn matrices_replay_compiled_system() {
    let rows: Vec<Vec<f64>> = include_str!("core-system-matrices.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut peak = 0f64;
    for (id, moved) in [(0usize, false), (1, true)] {
        let sys = scene(moved);
        let mine: Vec<_> = rows.iter().filter(|r| r[0] as usize == id).collect();
        let size = mine.iter().find(|r| r[1] == -1.).unwrap();
        let matrices = MatrixKind::ALL.map(|kind| sys.system_matrix(kind).unwrap());
        assert_eq!(
            (matrices[0].rows, matrices[0].cols),
            (size[2] as usize, size[2] as usize)
        );
        assert_eq!(
            (matrices[3].rows, matrices[3].cols),
            (size[3] as usize, size[2] as usize)
        );
        let files = sys.write_system_matrices([true; 4], true).unwrap();
        for (k, matrix) in matrices.iter().enumerate() {
            let expected: Vec<_> = mine.iter().filter(|r| r[1] == k as f64).collect();
            let got = nonzeros(matrix);
            assert_eq!(got.len(), expected.len(), "scene {id} matrix {k}");
            for (g, e) in got.iter().zip(&expected) {
                assert_eq!(
                    (g.0, g.1),
                    (e[2] as usize, e[3] as usize),
                    "scene {id} matrix {k}"
                );
                let error = (g.2 - e[4]).abs();
                peak = peak.max(error);
                assert!(
                    error <= TOLERANCE,
                    "scene {id} matrix {k} entry {g:?} vs {}",
                    e[4]
                );
            }
            // The file lists the same entries one-indexed with 12 digits, and the C++ extent record if any.
            let text = files[k].as_ref().unwrap();
            let lines: Vec<Vec<f64>> = text
                .lines()
                .map(|l| l.split(' ').map(|v| v.parse().unwrap()).collect())
                .collect();
            let written: Vec<_> = mine.iter().filter(|r| r[1] == (k + 4) as f64).collect();
            assert_eq!(lines.len(), written.len(), "scene {id} file {k}: {text}");
            for (l, e) in lines.iter().zip(&written) {
                assert_eq!(l[..2], e[2..4], "scene {id} file {k}");
                // Both sides print 12 digits after the point: the printed values agree within half a unit of the
                // twelfth digit or show the same digits.
                assert!(
                    (l[2] - e[4]).abs() <= 1e-12 * e[4].abs().max(1.),
                    "scene {id} file {k}: {l:?} vs {e:?}"
                );
            }
        }
    }
    println!("largest error {peak:e}");
}

#[test]
fn stream_out_writes_the_cpp_text() {
    let m = SystemMatrix {
        rows: 3,
        cols: 4,
        entries: vec![(0, 0, 2.), (0, 1, 0.), (1, 2, -1.5e-7)],
    };
    // Zero values are skipped; neither the last row nor the last column has an entry: the extent record follows.
    assert_eq!(
        m.stream_out(true),
        "1 1 2.000000000000e+00\n2 3 -1.500000000000e-07\n3 4 0.000000000000e+00\n"
    );
    assert_eq!(
        m.stream_out(false).lines().next(),
        Some("0 0 2.000000000000e+00")
    );
    // A structural zero in the last row and column is enough to omit the record.
    let full = SystemMatrix {
        rows: 2,
        cols: 2,
        entries: vec![(0, 0, 1.), (1, 1, 0.)],
    };
    assert_eq!(full.stream_out(true), "1 1 1.000000000000e+00\n");
    let empty = SystemMatrix {
        rows: 0,
        cols: 0,
        entries: vec![],
    };
    assert_eq!(empty.stream_out(true), "");
    for kind in MatrixKind::ALL {
        assert!(kind.suffix().ends_with(".dat"));
    }
}

#[test]
fn refused_content_writes_nothing() {
    // A revolute joint has no row in the Jacobian of the rigid world.
    let mut sys = scene(false);
    let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, sys.bodies()).unwrap();
    sys.joints.push(hinge);
    assert_eq!(
        sys.constraint_jacobian_matrix(),
        Err(Error::ConstraintFailure)
    );
    assert_eq!(
        sys.write_system_matrices([false, false, false, true], true),
        Err(Error::ConstraintFailure)
    );
    // The mass matrix does not depend on the joints.
    assert_eq!(
        sys.write_system_matrices([true, false, false, false], true)
            .unwrap()[0]
            .as_ref()
            .map(|t| t.lines().count()),
        Some(12)
    );
}

#[test]
fn named_getters_match_the_kinds() {
    let sys = scene(true);
    assert_eq!(sys.mass_matrix(), sys.system_matrix(MatrixKind::Mass));
    assert_eq!(
        sys.stiffness_matrix(),
        sys.system_matrix(MatrixKind::Stiffness)
    );
    assert_eq!(sys.damping_matrix(), sys.system_matrix(MatrixKind::Damping));
    assert_eq!(
        sys.constraint_jacobian_matrix(),
        sys.system_matrix(MatrixKind::ConstraintJacobian)
    );
    // Twelve velocity coordinates of the two active bodies, positive masses and moments on the diagonal.
    let mass = sys.mass_matrix().unwrap();
    assert_eq!(mass.entries.len(), 12);
    assert!(mass.entries.iter().all(|e| e.0 == e.1 && e.2 > 0.));
}

#[test]
fn stream_out_closes_a_matrix_whose_last_column_is_empty() {
    // StreamOut of a sparse matrix (ChMatrix.h:255-273) writes the last entry with a zero when the last row or the
    // last column holds no structural entry: here the last row has one and the last column none.
    let m = SystemMatrix {
        rows: 2,
        cols: 2,
        entries: vec![(1, 0, 2.)],
    };
    assert_eq!(
        m.stream_out(true),
        "2 1 2.000000000000e+00\n2 2 0.000000000000e+00\n"
    );
    // Both visited: no closing entry.
    let full = SystemMatrix {
        rows: 2,
        cols: 2,
        entries: vec![(1, 1, 0.), (0, 0, 3.)],
    };
    assert_eq!(full.stream_out(false), "0 0 3.000000000000e+00\n");
}
