//! Compliant velocity constraints from ChMatterPeriBBimplicit.cpp and
//! simultaneous Coulomb contact for either bond integration method.
use super::*;
use crate::solver::{coulomb, Constraint, Psor};

pub(super) fn advance(
    model: &System,
    options: Option<Implicit>,
    dt: f64,
    loads: &[Vec3],
) -> Result<(Vec<Node>, Vec<Impact>), Error> {
    // Explicit bond forces enter the free motion. Implicit bonds contribute
    // only through their constraints, so neither force is counted twice.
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
        let force = if options.is_none() {
            model.response.forces[i] + external
        } else {
            external
        };
        let v = node.velocity + (model.gravity + force / mass) * dt;
        inverse_mass.extend([mass.recip(); 3]);
        free.extend([v.x, v.y, v.z]);
    }

    let mut constraints = Vec::new();
    let (tolerance, max_iterations) = if let Some(settings) = options {
        append_bonds(model, settings, dt, &mut constraints)?;
        (settings.tolerance, settings.max_iterations)
    } else {
        (1e-10, 200)
    };
    let joint_rows = constraints.len();
    let pairs = contact::append(model, dt, &mut constraints)?;
    let result = if pairs.is_empty() {
        Psor {
            tolerance,
            max_iterations,
            ..Psor::default()
        }
        .solve(&inverse_mass, &free, &mut constraints)
    } else {
        let contact = model.contact.as_ref().ok_or(Error::NumericalFailure)?;
        coulomb::solve(
            &inverse_mass,
            &free,
            &mut constraints,
            joint_rows,
            contact.material.friction,
            tolerance,
            max_iterations,
        )
    }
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
    let impacts = contact::impacts(&pairs, &constraints[joint_rows..]);
    Ok((next, impacts))
}

fn append_bonds(
    model: &System,
    options: Implicit,
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), Error> {
    let family = forces::family(model)?;
    let interval = dt + model.material.damping;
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

    Ok(())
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
        let (next, impacts) = advance(&model, Some(OPTIONS), dt, &loads).unwrap();
        assert!(impacts.is_empty());
        let vx = (2. * 0.2 + dt * (4. - 60. * 0.125)) / (2. + dt * 60. * (dt + 0.125));
        let expected = Vec3::new(vx, 3. * dt, -dt);
        assert_eq!(next[0], model.nodes[0]);
        assert!((next[1].velocity - expected).norm() < 1e-13);
        assert!((next[1].position - model.nodes[1].position - expected * dt).norm() < 1e-13);
    }

    #[test]
    fn explicit_bonds_contribute_once_to_free_motion() {
        let mut model = chain(2);
        model.implicit = None;
        model.nodes[1].position.x = 1.125;
        model.response = forces::evaluate(&model).unwrap();
        let external = Vec3::Y * 3.;
        let (next, impacts) = advance(&model, None, 0.125, &[Vec3::ZERO, external]).unwrap();
        assert!(impacts.is_empty());
        assert_eq!(next[0], model.nodes[0]);
        assert_eq!(
            next[1].velocity,
            (model.response.forces[1] + external) * (0.125 / 2.)
        );
    }

    #[test]
    fn fractured_transmits_compression_until_break() {
        let mut model = chain(2);
        let dt = 0.125;
        model.nodes[1].position.x = 1.3;
        assert_eq!(
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().0[1].velocity,
            Vec3::ZERO
        );
        model.bonds[0].fractured = true;
        model.nodes[1].position.x = 0.9;
        assert!(
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().0[1]
                .velocity
                .x
                > 0.
        );
        model.bonds[0].broken = true;
        assert_eq!(
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().0[1].velocity,
            Vec3::ZERO
        );
    }

    #[test]
    fn break_threshold_omits_even_a_compressive_impulse() {
        let mut model = chain(2);
        model.nodes[1].position.x = 1.5;
        model.nodes[1].velocity.x = -4.;
        // At the threshold the unilateral constraint still resists closure.
        assert!(
            advance(&model, Some(OPTIONS), 0.125, &[]).unwrap().0[1]
                .velocity
                .x
                > -4.
        );
        model.nodes[1].position.x = 1.51;
        assert_eq!(
            advance(&model, Some(OPTIONS), 0.125, &[]).unwrap().0[1]
                .velocity
                .x,
            -4.
        );
    }

    #[test]
    fn contact_and_bond_solve_share_the_endpoint_velocity() {
        // Node 1 is tethered to a support and struck by the detached node 2.
        let mut model = chain(3);
        model.bonds[1].fractured = true;
        model.bonds[1].broken = true;
        model.nodes[2].velocity = Vec3::new(-1., 0.1, 0.);
        model
            .set_contact(
                Contact {
                    radius: 0.5,
                    material: crate::physics::Nsc::default(),
                },
                &[false, true, true],
            )
            .unwrap();
        let dt = 0.125;
        let (next, impacts) = advance(&model, Some(OPTIONS), dt, &[]).unwrap();
        // Inelastic normal contact and sticking equalize both velocities.
        // Combined mass is 4, and only the anchored spring adds impedance.
        let vx = -2. / (4. + 60. * dt * (dt + 0.125));
        let expected = Vec3::new(vx, 0.05, 0.);
        assert!((next[1].velocity - expected).norm() < 1e-11);
        assert!((next[2].velocity - expected).norm() < 1e-11);
        assert_eq!(impacts.len(), 1);
        let hit = impacts[0];
        assert_eq!((hit.a, hit.b), (1, 2));
        assert!((hit.impulse - (expected - model.nodes[2].velocity) * 2.).norm() < 1e-11);
    }

    #[test]
    fn coupled_rows_must_converge_before_returning_motion() {
        let mut model = chain(3);
        model.nodes[2].velocity.x = 1.;
        let one = Implicit {
            max_iterations: 1,
            ..OPTIONS
        };
        assert_eq!(
            advance(&model, Some(one), 0.1, &[]),
            Err(Error::NonConvergence)
        );
        assert!(advance(&model, Some(OPTIONS), 0.1, &[]).is_ok());
    }
}
