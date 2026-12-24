//! Independent virtual work and objectivity checks for ChMatterPeriLinearElastic.
use chrono_rs::{
    math::{Quat, Vec3},
    peridynamics::{LinearElastic, Node, System},
};

const HORIZON: f64 = 1.32;
const VOLUMES: [f64; 5] = [0.2, 0.4, 0.7, 0.5, 0.3];
type Points = [Vec3; 5];

fn reference() -> Points {
    [
        Vec3::ZERO,
        Vec3::X,
        Vec3::Y * 0.9,
        Vec3::Z * 1.1,
        Vec3::new(1.2, 0.75, 0.3),
    ]
}

fn deformed() -> Points {
    let mut x = reference();
    x[0] += Vec3::new(0.025, -0.043, 0.012);
    x[1] += Vec3::new(-0.05, 0.018, 0.033);
    x[3] += Vec3::new(0.07, -0.02, 0.09);
    x[4] += Vec3::new(-0.04, 0.06, 0.01);
    x
}

fn evaluate(target: Points) -> System {
    // Every experiment starts from the same stress-free neighborhood.
    // With zero initial force, a single drift places each node at its target.
    let nodes = reference()
        .into_iter()
        .enumerate()
        .map(|(i, position)| Node {
            position,
            velocity: target[i] - position,
            volume: VOLUMES[i],
            boundary: false,
            fixed: false,
        })
        .collect();
    let material = LinearElastic {
        young: 200.,
        density: 3.,
        poisson: 0.32,
    };
    let mut model = System::new_linear(nodes, material, HORIZON, Vec3::ZERO).unwrap();
    assert_eq!(model.step(1., &[]).unwrap(), 0);
    model
}

#[test]
fn asymmetric_neighborhood_forces_match_energy_gradient() {
    let x = deformed();
    let model = evaluate(x);
    let response = model.response();
    let fields = &response.fields;
    assert_eq!(fields.len(), x.len());
    // Origin sees points 1, 2, 3. Point 3 sees only the origin.
    let expected = HORIZON * (VOLUMES[1] + 0.9 * VOLUMES[2] + 1.1 * VOLUMES[3]);
    assert!((fields[0].weighted_volume - expected).abs() < 1e-13);
    assert!((fields[3].weighted_volume - HORIZON * 1.1 * VOLUMES[0]).abs() < 1e-13);
    let theta = 3. * ((x[3] - x[0]).norm() / 1.1 - 1.);
    assert!((fields[3].dilatation - theta).abs() < 1e-13);
    // The single bond has no deviatoric extension at node 3. Chrono
    // averages the two force states, halving the usual bulk energy.
    let bulk = 200. / (3. * (1. - 2. * 0.32));
    let expected_energy = 0.25 * bulk * theta * theta * VOLUMES[3];
    assert!((fields[3].elastic_energy - expected_energy).abs() < 1e-12);
    let energy: f64 = fields.iter().map(|f| f.elastic_energy).sum();
    assert!(energy > 0. && (energy - response.elastic_energy).abs() < 1e-12);

    let h = 1e-6;
    let mut force = Vec3::ZERO;
    let mut torque = Vec3::ZERO;
    assert_eq!(response.forces.len(), x.len());
    for (i, &f) in response.forces.iter().enumerate() {
        force += f;
        torque += x[i].cross(f);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let sample = |offset: f64| {
                let mut y = x;
                y[i] += axis * offset;
                evaluate(y).response().elastic_energy
            };
            let derivative = (sample(h) - sample(-h)) / (2. * h);
            assert!(
                (derivative + f.dot(axis)).abs() < 1e-7,
                "node {i}, axis {axis:?}"
            );
        }
    }
    assert!(force.norm() < 1e-12);
    assert!(torque.norm() < 1e-12);
}

#[test]
fn superposed_rigid_motion_rotates_forces_and_preserves_energy() {
    let rotation = Quat::from_axis_angle(Vec3::new(1., -3., 2.), 1.7);
    let transform = |x| rotation.rotate(x) + Vec3::new(3., -1., 2.);
    let rigid = evaluate(reference().map(transform));
    assert!(rigid.response().elastic_energy.abs() < 1e-24);
    assert!(rigid.response().forces.iter().all(|f| f.norm() < 1e-11));

    let original = evaluate(deformed());
    let moved = evaluate(deformed().map(transform));
    let a = original.response();
    let b = moved.response();
    assert!((a.elastic_energy - b.elastic_energy).abs() < 1e-12);
    for (i, &force) in a.forces.iter().enumerate() {
        assert!((rotation.rotate(force) - b.forces[i]).norm() < 1e-11);
        assert!((a.fields[i].dilatation - b.fields[i].dilatation).abs() < 1e-13);
        assert!((a.fields[i].elastic_energy - b.fields[i].elastic_energy).abs() < 1e-12);
    }
}
