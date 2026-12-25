//! Replay core-cluster-spheres.csv: the mass, inertia and collision sphere positions of compiled
//! ChBodyEasyClusterOfSpheres bodies against ClusterOfSpheres. Tolerance 1e-13 times the larger of 1 and the
//! magnitude of the reference value, declared before the comparison.
use chrono_rs::{
    math::{Frame, Vec3},
    physics::{ClusterOfSpheres, System, MAX_CLUSTER_SPHERES},
};

const TOLERANCE: f64 = 1e-13;

/// The sphere centers and radii of the generator, case by case.
fn spheres(case: usize) -> (Vec<Vec3>, Vec<f64>) {
    let positions = [
        [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        [
            [0.1, -0.2, 0.3],
            [0.4, 0.5, -0.6],
            [-0.7, 0.8, 0.9],
            [1.1, -1.2, 1.3],
        ],
        [
            [2., 2., 2.],
            [2.5, 2., 2.],
            [2., 2.5, 2.],
            [2.25, 2.25, 2.75],
        ],
        [
            [0., 0., 0.],
            [0., 0., 0.],
            [0.3, 0.1, -0.2],
            [-0.3, -0.1, 0.2],
        ],
        [
            [-5., 1., 0.5],
            [-4.2, 1.3, 0.1],
            [-4.9, 0.4, 0.8],
            [-5.6, 1.9, -0.3],
        ],
    ];
    let radii = [
        [0.5, 0.25, 0.25, 0.25],
        [0.1, 0.2, 0.3, 0.4],
        [0.3, 0.3, 0.3, 0.3],
        [0.2, 0.2, 0.1, 0.1],
        [0.45, 0.15, 0.35, 0.05],
    ];
    (
        positions[case]
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect(),
        radii[case].to_vec(),
    )
}

#[test]
fn clusters_match_the_compiled_bodies() {
    let rows: Vec<Vec<f64>> = include_str!("core-cluster-spheres.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 5);
    let mut worst: f64 = 0.;
    for r in &rows {
        let (positions, radii) = spheres(r[0] as usize);
        let c = ClusterOfSpheres::new(&positions, &radii, r[1]).unwrap();
        let mut actual = vec![c.mass];
        actual.extend(c.inertia.iter().flatten());
        for (p, radius) in c.offsets.iter().zip(&c.radii) {
            actual.extend([p.x, p.y, p.z, *radius]);
        }
        assert_eq!(actual.len() + 2, r.len());
        for (k, (a, e)) in actual.iter().zip(&r[2..]).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "case {} value {}: {a} vs {e}",
                r[0],
                k + 2
            );
        }
    }
    println!("largest scaled error {worst:e}");
}

#[test]
fn a_cluster_body_carries_the_mass_and_inertia() {
    let (positions, radii) = spheres(1);
    let c = ClusterOfSpheres::new(&positions, &radii, 7800.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let reference = Frame::new(Vec3::new(1., 2., 3.), chrono_rs::math::Quat::IDENTITY);
    let id = world.add_body(c.body(reference).unwrap());
    let body = world.body(id).unwrap();
    assert_eq!(body.mass(), c.mass);
    assert_eq!(body.position, reference.position);
    // The principal moments keep the trace of the tensor.
    let trace = c.inertia[0][0] + c.inertia[1][1] + c.inertia[2][2];
    assert!((body.inertia.x + body.inertia.y + body.inertia.z - trace).abs() < 1e-9 * trace);
    // R diag(I) R' gives the tensor back, products of inertia included; those of this cluster are not zero.
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let principal = |v: Vec3| {
        let l = body.orientation.conjugate().rotate(v);
        body.orientation.rotate(Vec3::new(
            l.x * body.inertia.x,
            l.y * body.inertia.y,
            l.z * body.inertia.z,
        ))
    };
    assert!(c.inertia[0][1].abs() > 1e-3 * trace);
    for (r, row) in c.inertia.iter().enumerate() {
        for (k, value) in row.iter().enumerate() {
            assert!((axes[r].dot(principal(axes[k])) - value).abs() < 1e-12 * trace);
        }
    }
}

#[test]
fn a_cluster_has_a_bounded_number_of_spheres() {
    let at = |n: usize| ClusterOfSpheres::new(&vec![Vec3::ZERO; n], &vec![0.1; n], 1000.);
    assert!(at(MAX_CLUSTER_SPHERES).is_some());
    assert!(at(MAX_CLUSTER_SPHERES + 1).is_none());
}

#[test]
fn invalid_clusters_are_refused() {
    let (positions, radii) = spheres(0);
    assert!(ClusterOfSpheres::new(&positions, &radii[..3], 1.).is_none());
    assert!(ClusterOfSpheres::new(&[], &[], 1.).is_none());
    assert!(ClusterOfSpheres::new(&positions, &radii, 0.).is_none());
    assert!(ClusterOfSpheres::new(&positions, &radii, f64::NAN).is_none());
    assert!(ClusterOfSpheres::new(&positions, &[0.5, 0., 0.25, 0.25], 1.).is_none());
    let mut bad = positions.clone();
    bad[2].y = f64::INFINITY;
    assert!(ClusterOfSpheres::new(&bad, &radii, 1.).is_none());
}
