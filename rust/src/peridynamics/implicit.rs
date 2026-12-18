//! Compliant velocity constraints from ChMatterPeriBBimplicit.cpp.
use super::*;
use crate::solver::{Constraint, Psor};

pub(super) fn advance(
    model: &System,
    options: Implicit,
    dt: f64,
    loads: &[Vec3],
) -> Result<Vec<Node>, Error> {
    // Internal forces enter through the constraints, never through the free
    // motion. Each node has three translational coordinates.
    let mut inverse_mass = Vec::with_capacity(3 * model.nodes.len());
    let mut free = Vec::with_capacity(3 * model.nodes.len());
    for (i, node) in model.nodes.iter().enumerate() {
        if node.fixed {
            inverse_mass.extend([0.; 3]);
            free.extend([0.; 3]);
            continue;
        }
        let mass = model.material.density * node.volume;
        let external = loads.get(i).copied().unwrap_or(Vec3::ZERO);
        let v = node.velocity + (model.gravity + external / mass) * dt;
        inverse_mass.extend([mass.recip(); 3]);
        free.extend([v.x, v.y, v.z]);
    }

    let family = forces::family(model)?;
    let interval = dt + model.material.damping;
    let mut constraints = Vec::new();
    for bond in &model.bonds {
        if bond.broken {
            continue;
        }
        let a = &model.nodes[bond.a];
        let b = &model.nodes[bond.b];
        if a.fixed && b.fixed {
            continue;
        }
        let delta = b.position - a.position;
        let length = delta.norm();
        let extension = length - bond.rest;
        let stretch = extension / bond.rest;
        if length == 0. || !stretch.is_finite() {
            return Err(Error::NumericalFailure);
        }
        if stretch > options.break_stretch {
            continue;
        }
        let direction = delta / length;
        let i = 3 * bond.a;
        let j = 3 * bond.b;
        let jacobian = vec![
            (i, -direction.x),
            (i + 1, -direction.y),
            (i + 2, -direction.z),
            (j, direction.x),
            (j + 1, direction.y),
            (j + 2, direction.z),
        ];

        // Jv measures separation speed. A positive impulse resists closure,
        // so a fractured bond can push but cannot pull its endpoints.
        let bias = extension / interval;
        let mut row = if bond.fractured || stretch > model.material.max_stretch {
            Constraint::unilateral(jacobian, bias)
        } else {
            Constraint::bilateral(jacobian, bias)
        };
        // Intact impulse = −dt K (extension + (dt + damping) Jv_next).
        let stiffness = forces::stiffness(model, bond, &family);
        row.compliance = (dt * interval).recip() / stiffness;
        if !row.compliance.is_finite() || row.compliance <= 0. {
            return Err(Error::NumericalFailure);
        }
        constraints.push(row);
    }

    let result = Psor {
        tolerance: options.tolerance,
        max_iterations: options.max_iterations,
        ..Psor::default()
    }
    .solve(&inverse_mass, &free, &mut constraints)
    .map_err(|_| Error::NumericalFailure)?;
    if !result.converged {
        return Err(Error::NonConvergence);
    }
    let mut next = model.nodes.clone();
    for (node, v) in next.iter_mut().zip(result.velocity.chunks_exact(3)) {
        node.velocity = Vec3::new(v[0], v[1], v[2]);
        node.position += node.velocity * dt;
        if !node.position.is_finite() {
            return Err(Error::NumericalFailure);
        }
    }
    Ok(next)
}

#[cfg(test)]
mod tests {
    use super::*;

    const OPTIONS: Implicit = Implicit {
        break_stretch: 0.5,
        tolerance: 1e-12,
        max_iterations: 100,
    };

    fn chain(count: usize) -> System {
        let nodes = (0..count)
            .map(|i| Node {
                position: Vec3::X * i as f64,
                velocity: Vec3::ZERO,
                volume: 1.,
                fixed: i == 0,
                boundary: false,
            })
            .collect();
        let material = Material {
            young: 10.,
            density: 2.,
            damping: 0.125,
            max_stretch: 0.25,
        };
        System::new_implicit(nodes, material, 1., Vec3::ZERO, OPTIONS).unwrap()
    }

    #[test]
    fn one_bond_matches_backward_euler_with_damping_and_external_load() {
        let mut model = chain(2);
        model.nodes[1].position.x = 1.125;
        model.nodes[1].velocity.x = 0.2;
        model.gravity = -Vec3::Z;
        let dt = 0.125;
        let loads = [Vec3::X, Vec3::new(4., 6., 0.)];
        let next = advance(&model, OPTIONS, dt, &loads).unwrap();
        let vx = (2. * 0.2 + dt * (4. - 60. * 0.125)) / (2. + dt * 60. * (dt + 0.125));
        let expected = Vec3::new(vx, 3. * dt, -dt);
        assert_eq!(next[0], model.nodes[0]);
        assert!((next[1].velocity - expected).norm() < 1e-13);
        assert!((next[1].position - model.nodes[1].position - expected * dt).norm() < 1e-13);
    }

    #[test]
    fn fractured_transmits_compression_until_break() {
        let mut model = chain(2);
        let dt = 0.125;
        model.nodes[1].position.x = 1.3;
        assert_eq!(
            advance(&model, OPTIONS, dt, &[]).unwrap()[1].velocity,
            Vec3::ZERO
        );
        model.bonds[0].fractured = true;
        model.nodes[1].position.x = 0.9;
        assert!(advance(&model, OPTIONS, dt, &[]).unwrap()[1].velocity.x > 0.);
        model.bonds[0].broken = true;
        assert_eq!(
            advance(&model, OPTIONS, dt, &[]).unwrap()[1].velocity,
            Vec3::ZERO
        );
    }

    #[test]
    fn break_threshold_omits_even_a_compressive_impulse() {
        let mut model = chain(2);
        model.nodes[1].position.x = 1.5;
        model.nodes[1].velocity.x = -4.;
        // At the threshold the unilateral constraint still resists closure.
        assert!(advance(&model, OPTIONS, 0.125, &[]).unwrap()[1].velocity.x > -4.);
        model.nodes[1].position.x = 1.51;
        assert_eq!(
            advance(&model, OPTIONS, 0.125, &[]).unwrap()[1].velocity.x,
            -4.
        );
    }

    #[test]
    fn coupled_rows_must_converge_before_returning_motion() {
        let mut model = chain(3);
        model.nodes[2].velocity.x = 1.;
        let one = Implicit {
            max_iterations: 1,
            ..OPTIONS
        };
        assert_eq!(advance(&model, one, 0.1, &[]), Err(Error::NonConvergence));
        assert!(advance(&model, OPTIONS, 0.1, &[]).is_ok());
    }
}
