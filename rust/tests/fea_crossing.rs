//! Edge witnesses selected from two triangular surfaces, with the upper
//! reaction and all six free nodes compared to ChSolverLumpedPSOR.
use chrono_rs::{
    fea::{ExplicitMethod, Mesh, Projection, SweptEdgeContact},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADII: [f64; 2] = [1. / 16.; 2];
const UPPER: [[usize; 3]; 1] = [[0, 1, 2]];
const LOWER: [[usize; 3]; 1] = [[3, 4, 5]];
const POINTS: [Vec3; 6] = [
    Vec3::new(-0.375, 0., 0.125),
    Vec3::new(0.625, 0., 0.125),
    Vec3::new(0., -0.5, 0.625),
    Vec3::new(0., -0.625, 0.),
    Vec3::new(0., 0.375, 0.),
    Vec3::new(-0.5, 0., -0.5),
];

fn truss() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for p in POINTS {
        mesh.add_node(p, false).unwrap();
    }
    for (i, p) in POINTS.into_iter().enumerate() {
        let anchor = p + if i < 3 { Vec3::Z } else { -Vec3::Z };
        let fixed = mesh.add_node(anchor, true).unwrap();
        mesh.add_bar(i, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh
}

fn replay(reverse: bool) {
    let mut rows = include_str!("fea-surface-pair.csv").lines();
    let (first, second) = if reverse {
        (LOWER, UPPER)
    } else {
        (UPPER, LOWER)
    };
    let settings = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    for friction in [0., 0.5] {
        let mut mesh = truss();
        let edge = SweptEdgeContact {
            first: [first[0][0], first[0][1]],
            second: [second[0][0], second[0][1]],
            radii: RADII,
            friction,
            restitution: 0.,
            bounce_threshold: 0.1,
        };
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 43);
            assert_eq!(row[..3], [friction, step as f64, step as f64 * DT]);
            mesh.set_load(
                0,
                if step <= 32 {
                    Vec3::new(1., 0., -8.)
                } else {
                    Vec3::Z * 8.
                },
            )
            .unwrap();
            let selected = mesh
                .surface_pair_contacts(&first, &second, RADII, friction)
                .unwrap();
            let active = step <= 33;
            assert_eq!(row[39], f64::from(active));
            assert!(selected.faces.is_empty());
            assert_eq!(
                selected.edges.as_slice(),
                active.then_some(edge).as_slice(),
                "step {step}"
            );
            let reactions = mesh
                .step_projected_swept_mixed(
                    DT,
                    ExplicitMethod::SemiImplicit,
                    &[],
                    &[],
                    &selected.edges,
                    settings,
                )
                .unwrap();
            assert_eq!(reactions.len() as f64, row[39]);
            assert_eq!(mesh.time(), row[2]);

            // The solver reports force on its first edge. The fixture
            // always records the force on the upper surface.
            let force = reactions.first().copied().unwrap_or(Vec3::ZERO);
            assert_eq!(force != Vec3::ZERO, step <= 32);
            let compare = |column: usize, v: Vec3, tol: f64| {
                for (j, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    let expected = row[column + j];
                    assert!(
                        (x - expected).abs() < tol,
                        "friction {friction}, step {step}, field {}: {x} vs {expected}",
                        column + j
                    );
                }
            };
            compare(40, if reverse { -force } else { force }, 2e-12);
            for i in 0..POINTS.len() {
                let node = mesh.node(i).unwrap();
                compare(3 + 6 * i, node.position, 1e-13);
                compare(6 + 6 * i, node.velocity, 1e-13);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn crossing_surfaces_match_chrono() {
    replay(false);
}

#[test]
fn exchanging_surfaces_reverses_force_and_preserves_motion() {
    replay(true);
}
