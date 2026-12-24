//! Public API regressions for ChMatterPeriLinearElastic.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, LinearElastic, Node, System},
};

const DT: f64 = 0.125;
// Bulk modulus 10, shear modulus 7.5.
const LAW: LinearElastic = LinearElastic {
    young: 18.,
    density: 2.,
    poisson: 0.2,
};

fn node(position: Vec3, velocity: Vec3, volume: f64) -> Node {
    Node {
        position,
        velocity,
        volume,
        fixed: false,
        boundary: false,
    }
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-11, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
}

#[test]
fn uniform_expansion_has_only_bulk_energy_and_respects_neighbor_volumes() {
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let mut nodes = vec![node(Vec3::ZERO, Vec3::ZERO, 2.)];
    nodes[0].fixed = true;
    for (i, axis) in axes.iter().enumerate() {
        nodes.push(node(*axis, *axis, (i + 1) as f64));
    }
    let mut model = System::new_linear(nodes, LAW, 1.125, Vec3::ZERO).unwrap();
    assert_eq!(model.bonds().len(), 3);
    assert_eq!(model.response().forces, [Vec3::ZERO; 4]);
    // The first stress-free step uniformly stretches the three spokes.
    assert_eq!(model.step(DT, &[]), Ok(0));
    let response = model.response();
    assert_eq!(response.fields.len(), 4);
    let theta = 3. * DT;
    let bulk_density = 0.25 * 10. * theta * theta;
    for (i, field) in response.fields.iter().enumerate() {
        close(field.weighted_volume, 1.125 * if i == 0 { 6. } else { 2. });
        close(field.dilatation, theta);
        close(field.elastic_energy, model.nodes()[i].volume * bulk_density);
    }
    close(response.elastic_energy, 8. * bulk_density);
    close(model.energy().unwrap().elastic, 8. * bulk_density);

    let mut reaction = Vec3::ZERO;
    let mut expected_velocity = [Vec3::ZERO; 3];
    for (i, axis) in axes.iter().enumerate() {
        let volume = (i + 1) as f64;
        // Each leaf sees only the hub, whose own family has volume 6.
        let force = -0.5 * 3. * 10. * theta * (volume + volume / 3.) * *axis;
        near(response.forces[i + 1], force);
        reaction -= force;
        expected_velocity[i] = *axis + DT * force / (LAW.density * volume);
    }
    near(response.forces[0], reaction);
    model.step(DT, &[]).unwrap();
    near(model.nodes()[0].position, Vec3::ZERO);
    for (i, v) in expected_velocity.iter().enumerate() {
        near(model.nodes()[i + 1].velocity, *v);
        near(model.nodes()[i + 1].position, (1. + DT) * axes[i] + DT * *v);
    }
}

#[test]
fn unequal_bond_lengths_separate_deviatoric_and_volumetric_work() {
    // Opposite extensions of equal magnitude cancel at the center because
    // omega * rest = horizon. Each end has a single, purely isotropic bond.
    let nodes = vec![
        node(-Vec3::X, -Vec3::X, 1.),
        node(Vec3::ZERO, Vec3::ZERO, 1.),
        node(2. * Vec3::X, -Vec3::X, 1.),
    ];
    let mut model = System::new_linear(nodes, LAW, 2., Vec3::ZERO).unwrap();
    assert_eq!(model.bonds().len(), 2);
    model.step(DT, &[]).unwrap();
    let response = model.response();
    let expected_energy = [
        2.5 * 0.375_f64.powi(2),
        15. * 7.5 / (4. * 6.) * 3. * DT * DT,
        2.5 * 0.1875_f64.powi(2),
    ];
    for (i, state) in response.fields.iter().enumerate() {
        close(state.weighted_volume, [2., 6., 4.][i]);
        close(state.dilatation, [0.375, 0., -0.1875][i]);
        close(state.elastic_energy, expected_energy[i]);
    }
    close(response.elastic_energy, expected_energy.iter().sum());
    // The center contributes shear tractions of +4.6875 and -2.34375.
    // The ends contribute +11.25 and -2.8125. Chrono averages each pair.
    let left = 0.5 * (11.25 + 4.6875) * Vec3::X;
    let right = 0.5 * (2.8125 + 2.34375) * Vec3::X;
    near(response.forces[0], left);
    near(response.forces[1], -left - right);
    near(response.forces[2], right);
}

#[test]
fn isolated_particle_has_zero_fields_and_responds_to_gravity_and_loads() {
    let particle = node(Vec3::Y, Vec3::X, 3.);
    let mut model = System::new_linear(vec![particle], LAW, 1., -Vec3::Z).unwrap();
    assert!(model.bonds().is_empty());
    model.step(DT, &[12. * Vec3::Y]).unwrap();
    let velocity = Vec3::X + DT * (2. * Vec3::Y - Vec3::Z);
    near(model.nodes()[0].velocity, velocity);
    near(model.nodes()[0].position, Vec3::Y + DT * velocity);
    let response = model.response();
    assert_eq!(response.forces, [Vec3::ZERO]);
    assert_eq!(response.fields.len(), 1);
    let field = &response.fields[0];
    assert_eq!(field.weighted_volume, 0.);
    assert_eq!(field.dilatation, 0.);
    assert_eq!(field.elastic_energy, 0.);
    assert_eq!(response.elastic_energy, 0.);
}

#[test]
fn collapsing_a_bond_rolls_back_positions_and_fields_before_retry() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1.),
        node(Vec3::X, -Vec3::X, 1.),
    ];
    let mut model = System::new_linear(nodes, LAW, 1., Vec3::ZERO).unwrap();
    let before = model.clone();
    assert_eq!(model.step(1., &[]), Err(Error::NumericalFailure));
    assert_eq!(model, before);
    assert_eq!(model.step(DT, &[]), Ok(0));
    close(model.response().fields[0].dilatation, -3. * DT);
    assert!(model.response().elastic_energy > 0.);
}

#[test]
fn material_must_have_finite_positive_moduli_and_density() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1.),
        node(Vec3::X, Vec3::ZERO, 1.),
    ];
    for law in [
        LinearElastic { young: 0., ..LAW },
        LinearElastic {
            young: f64::NAN,
            ..LAW
        },
        LinearElastic {
            density: -1.,
            ..LAW
        },
        LinearElastic {
            density: f64::INFINITY,
            ..LAW
        },
        LinearElastic {
            poisson: -1.,
            ..LAW
        },
        LinearElastic {
            poisson: 0.5,
            ..LAW
        },
        LinearElastic {
            poisson: f64::NAN,
            ..LAW
        },
    ] {
        assert_eq!(
            System::new_linear(nodes.clone(), law, 1., Vec3::ZERO),
            Err(Error::InvalidInput)
        );
    }
    assert!(System::new_linear(
        nodes,
        LinearElastic {
            poisson: -0.25,
            ..LAW
        },
        1.,
        Vec3::ZERO
    )
    .is_ok());
}

#[test]
fn rigid_quarter_turn_changes_no_bond_lengths_or_stresses() {
    // During free flight the triangle translates by Z and turns 90 degrees
    // around Z. Using exact coordinates avoids finite-rotation roundoff.
    let nodes = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| {
        let end = Vec3::new(-p.y, p.x, 1.);
        node(p, (end - p) / DT, 1.)
    });
    let mut model = System::new_linear(nodes.to_vec(), LAW, 2., Vec3::ZERO).unwrap();
    assert_eq!(model.bonds().len(), 3);
    model.step(DT, &[]).unwrap();
    near(model.nodes()[1].position, Vec3::Y + Vec3::Z);
    near(model.nodes()[2].position, -Vec3::X + Vec3::Z);
    for (state, force) in model.response().fields.iter().zip(&model.response().forces) {
        close(state.dilatation, 0.);
        close(state.elastic_energy, 0.);
        near(*force, Vec3::ZERO);
    }
    close(model.energy().unwrap().elastic, 0.);
}
