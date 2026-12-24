//! ChElementTetraCorot_4 with three prescribed nodes and one loaded tip.
use chrono_rs::{fea::Mesh, math::Vec3, tetra::Rayleigh};

#[test]
fn linearized_implicit_tetra_matches_chrono_through_relaxation() {
    replay(include_str!("fea-tetra-implicit.csv"), Rayleigh::default());
}

#[test]
fn damped_implicit_tetra_matches_chrono_through_relaxation() {
    replay(
        include_str!("fea-tetra-damped.csv"),
        Rayleigh {
            alpha: 0.5,
            beta: 0.02,
        },
    );
}

fn replay(csv: &str, damping: Rayleigh) {
    const DT: f64 = 1. / 512.;
    let mut mesh = Mesh::new(Vec3::ZERO);
    let ids = [0, 1, 2, 3];
    let setup = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    for i in ids {
        mesh.add_node(setup[i], i != 3).unwrap();
    }
    let element = mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
    mesh.set_corotated(true);
    if damping != Rayleigh::default() {
        mesh.set_tetra_damping(element, damping).unwrap();
    }
    let base = [
        Vec3::ZERO,
        Vec3::new(0.8, 0.6, 0.),
        Vec3::new(-0.6, 0.8, 0.),
    ];
    mesh.set_positions(&[(1, base[1]), (2, base[2])]).unwrap();
    mesh.set_load(3, Vec3::new(1., 2., -0.5)).unwrap();

    let mut rows = csv.lines();
    for step in 1..=64 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 38);
        assert_eq!(row[0], step as f64);
        let check = |i: usize, actual: Vec3, tol: f64| {
            let expected = Vec3::new(row[i], row[i + 1], row[i + 2]);
            assert!(
                (actual - expected).norm() < tol,
                "step {step}, column {i}: {actual:?} vs {expected:?}"
            );
        };
        if step == 33 {
            mesh.relax().unwrap();
        }
        let previous = mesh.node(3).unwrap().position;
        let elastic = mesh.tetra_corotated(element).unwrap().forces;
        let viscous = mesh.tetra_damping_forces(element).unwrap();
        if matches!(step, 1 | 33) || damping == Rayleigh::default() {
            assert_eq!(viscous, [Vec3::ZERO; 4]);
        }
        mesh.step_chrono_implicit(DT).unwrap();
        assert_eq!(mesh.time(), row[1]);
        for i in ids {
            let node = mesh.node(i).unwrap();
            check(2 + 3 * i, elastic[i] + viscous[i], 1e-9);
            check(14 + 6 * i, node.position, 1e-11);
            check(17 + 6 * i, node.velocity, 1e-11);
            if i < 3 {
                assert_eq!(node.position, base[i]);
                assert_eq!(node.velocity, Vec3::ZERO);
            }
        }
        let tip = mesh.node(3).unwrap();
        assert!((tip.position - previous - tip.velocity * DT).norm() < 1e-14);
        if step == 1 {
            // Initially K_tip = diag(mu, mu, lambda + 2 mu) / 6.
            // The rotation around Z leaves this diagonal block unchanged.
            let mass = 2. / 3.;
            let speed = |k| {
                let c = damping.alpha * mass + damping.beta * k;
                DT / (mass + DT * c + DT * DT * k)
            };
            let expected = Vec3::new(speed(160. / 6.), 2. * speed(160. / 6.), -0.5 * speed(80.));
            assert!((tip.velocity - expected).norm() < 1e-14);
        }
    }
    assert!(rows.next().is_none());
}
