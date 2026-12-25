//! Compliant velocity constraints from ChMatterPeriBBimplicit.cpp and
//! simultaneous Coulomb contact for either bond integration method.
use super::*;
use crate::solver::{ChronoPsor, Constraint, Psor};

pub(super) fn advance(
    model: &System,
    options: Option<Implicit>,
    dt: f64,
    loads: &[Vec3],
) -> Result<Motion, Error> {
    // Explicit bond forces enter the free motion. Implicit bonds contribute
    // only through their constraints, so neither force is counted twice.
    let node_dofs = 3 * model.nodes.len();
    let dofs = node_dofs + 6 * model.obstacles.len();
    let mut inverse_mass = Vec::with_capacity(dofs);
    let mut free = Vec::with_capacity(dofs);
    for (i, node) in model.nodes.iter().enumerate() {
        if node.fixed {
            inverse_mass.extend([0.; 3]);
            free.extend([0.; 3]);
            continue;
        }
        let mass = model.node_mass(i);
        let external = loads.get(i).copied().unwrap_or(Vec3::ZERO);
        // Explicit parts of a composite add their forces too.
        let force = if options.is_none() || matches!(model.law, Law::Composite(..)) {
            model.response.forces[i] + external
        } else {
            external
        };
        let v = node.velocity + (model.gravity + force / mass) * dt;
        inverse_mass.extend([mass.recip(); 3]);
        free.extend([v.x, v.y, v.z]);
    }

    // Contact Jacobians reserve translation and world spin for each obstacle.
    for obstacle in &model.obstacles {
        match *obstacle {
            Obstacle::Box { .. } => {
                inverse_mass.extend([0.; 6]);
                free.extend([0.; 6]);
            }
            Obstacle::Sphere {
                velocity,
                spin,
                mass,
                radius,
                ..
            } => {
                let v = velocity + model.gravity * dt;
                let inv_inertia = (0.4 * mass * radius * radius).recip();
                if !inv_inertia.is_finite() || inv_inertia <= 0. {
                    return Err(Error::NumericalFailure);
                }
                inverse_mass.extend([mass.recip(); 3]);
                inverse_mass.extend([inv_inertia; 3]);
                free.extend([v.x, v.y, v.z, spin.x, spin.y, spin.z]);
            }
        }
    }

    let mut constraints = Vec::new();
    let (tolerance, max_iterations) = if let Some(settings) = options {
        append_bonds(model, settings, dt, &mut constraints)?;
        (settings.tolerance, settings.max_iterations)
    } else {
        (1e-12, 1000)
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
        .map_err(|_| Error::NumericalFailure)
        .map(|r| (r.velocity, r.converged))
    } else {
        // ChSolverPSOR with the cone projection of
        // ChConstraintContactNormal::Project and the friction of each pair.
        let friction: Vec<f64> = pairs.iter().map(|p| p.friction).collect();
        ChronoPsor {
            tolerance,
            max_iterations,
            ..ChronoPsor::default()
        }
        .solve_contacts(
            &inverse_mass,
            &free,
            &mut constraints,
            joint_rows,
            &friction,
        )
        .map_err(|_| Error::NumericalFailure)
        .map(|r| (r.velocity, r.converged))
    }?;
    let (velocity, converged) = result;
    if !converged {
        return Err(Error::NonConvergence);
    }
    let (translations, rigid) = velocity.split_at(node_dofs);
    let mut next = model.nodes.clone();
    for (node, v) in next.iter_mut().zip(translations.as_chunks::<3>().0) {
        node.velocity = Vec3::new(v[0], v[1], v[2]);
        node.position += node.velocity * dt;
        // Do not accept a pose that the next scalar broadphase cannot read.
        let p = node.position;
        if !p.is_finite()
            || (model.fragment_envelopes.is_some()
                && [p.x, p.y, p.z].iter().any(|&v| !(v as f32).is_finite()))
        {
            return Err(Error::NumericalFailure);
        }
    }
    let mut obstacles = model.obstacles.clone();
    for (obstacle, v) in obstacles.iter_mut().zip(rigid.as_chunks::<6>().0) {
        if let Obstacle::Sphere {
            position,
            velocity,
            spin,
            ..
        } = obstacle
        {
            *velocity = Vec3::new(v[0], v[1], v[2]);
            *spin = Vec3::new(v[3], v[4], v[5]);
            *position += *velocity * dt;
            if !position.is_finite() || !spin.is_finite() {
                return Err(Error::NumericalFailure);
            }
        }
    }
    let impacts = contact::impacts(&pairs, &constraints[joint_rows..]);
    Ok(Motion {
        nodes: next,
        impacts,
        obstacles,
    })
}

fn append_bonds(
    model: &System,
    options: Implicit,
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), Error> {
    match &model.law {
        Law::Brittle(material) => {
            let family = forces::family(model)?;
            bond_rows(
                model,
                &model.bonds,
                &family,
                material,
                options.break_stretch,
                dt,
                constraints,
            )
        }
        Law::Composite(parts, _) => {
            for (k, part) in parts.iter().enumerate() {
                if let Matter::Implicit {
                    material,
                    break_stretch,
                } = &part.matter
                {
                    let start = model.bonds.partition_point(|b| b.material < k);
                    let end = model.bonds.partition_point(|b| b.material <= k);
                    let group = &model.bonds[start..end];
                    let family = forces::intact_volumes_of(model, k, group)?;
                    bond_rows(
                        model,
                        group,
                        &family,
                        material,
                        *break_stretch,
                        dt,
                        constraints,
                    )?;
                }
            }
            Ok(())
        }
        _ => Err(Error::InvalidInput),
    }
}

/// The compliant rows of the bonds of one ChMatterPeriBBimplicit matter
/// (ChMatterPeriBBimplicit::IntLoadConstraint_C). A bond beyond
/// `break_stretch` has no row from the step in which it breaks; with
/// [System::set_compiled_quirks] it keeps a row that only pushes for that
/// step, as the C++ does until the next Setup erases it.
fn bond_rows(
    model: &System,
    bonds: &[Bond],
    family: &[f64],
    material: &Material,
    break_stretch: f64,
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), Error> {
    let interval = dt + material.damping;
    for bond in bonds {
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
        if stretch > break_stretch && !model.compiled_quirks {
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
        let mut row = if bond.fractured || stretch > material.max_stretch {
            Constraint::unilateral(jacobian, bias)
        } else {
            Constraint::bilateral(jacobian, bias)
        };
        // Intact impulse = −dt K (extension + (dt + damping) Jv_next).
        let stiffness = forces::stiffness(model, bond, family, material.young);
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

    fn chain_nodes(count: usize) -> Vec<Node> {
        (0..count)
            .map(|i| Node {
                position: Vec3::X * i as f64,
                velocity: Vec3::ZERO,
                volume: 1.,
                fixed: i == 0,
                boundary: false,
            })
            .collect()
    }

    fn chain(count: usize) -> System {
        let nodes = chain_nodes(count);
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
        let Motion {
            nodes: next,
            impacts,
            ..
        } = advance(&model, Some(OPTIONS), dt, &loads).unwrap();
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
        let Motion {
            nodes: next,
            impacts,
            ..
        } = advance(&model, None, 0.125, &[Vec3::ZERO, external]).unwrap();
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
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().nodes[1].velocity,
            Vec3::ZERO
        );
        model.bonds[0].fractured = true;
        model.nodes[1].position.x = 0.9;
        assert!(
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().nodes[1]
                .velocity
                .x
                > 0.
        );
        model.bonds[0].broken = true;
        assert_eq!(
            advance(&model, Some(OPTIONS), dt, &[]).unwrap().nodes[1].velocity,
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
            advance(&model, Some(OPTIONS), 0.125, &[]).unwrap().nodes[1]
                .velocity
                .x
                > -4.
        );
        model.nodes[1].position.x = 1.51;
        assert_eq!(
            advance(&model, Some(OPTIONS), 0.125, &[]).unwrap().nodes[1]
                .velocity
                .x,
            -4.
        );
    }

    #[test]
    fn an_implicit_part_omits_a_bond_beyond_its_break_stretch() {
        let part = Part {
            matter: Matter::Implicit {
                material: Material {
                    young: 10.,
                    density: 1.,
                    damping: 0.125,
                    max_stretch: 0.25,
                },
                break_stretch: 0.5,
            },
            nodes: vec![0, 1],
            horizon: None,
        };
        let mut model =
            System::new_composite(chain_nodes(2), vec![2.; 2], vec![part], 1., Vec3::ZERO).unwrap();
        model.nodes[1].position.x = 1.5;
        model.nodes[1].velocity.x = -4.;
        let options = model.implicit;
        let speed = |model: &System| {
            advance(model, options, 0.125, &[]).unwrap().nodes[1]
                .velocity
                .x
        };
        assert!(speed(&model) > -4.);
        model.nodes[1].position.x = 1.51;
        assert_eq!(speed(&model), -4.);
    }

    #[test]
    fn explicit_spring_impulse_precedes_inelastic_contact() {
        let mut nodes = chain_nodes(3);
        nodes[1].velocity = Vec3::X;
        nodes[2].position.x = 2.25;
        nodes[2].velocity = -Vec3::X;
        let springs = Springs {
            density: 2.,
            stiffness: 16.,
            damping: 0.,
            max_stretch: None,
        };
        let mut model = System::new_springs(nodes, springs, 1., Vec3::ZERO).unwrap();
        model
            .set_contact(
                Contact {
                    radius: 0.5,
                    material: crate::physics::Nsc {
                        friction: 0.5,
                        restitution: 0.,
                        ..crate::physics::Nsc::default()
                    },
                },
                &[false, true, true],
            )
            .unwrap();

        // Initial free flight stretches the anchored spring and closes the gap.
        model.step(0.125, &[]).unwrap();
        assert!(model.impacts.is_empty());
        assert_eq!(model.response.forces[1], -2. * Vec3::X);

        // The spring contributes -0.25 N s to the pair's zero initial momentum.
        // Contact shares this across both 2 kg nodes.
        model.step(0.125, &[]).unwrap();
        assert_eq!(model.impacts.len(), 1);
        let expected = -0.0625 * Vec3::X;
        assert!((model.nodes[1].velocity - expected).norm() < 1e-11);
        assert!((model.nodes[2].velocity - expected).norm() < 1e-11);
        assert!((model.impacts[0].impulse - 1.875 * Vec3::X).norm() < 1e-11);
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
                    material: crate::physics::Nsc {
                        friction: 0.5,
                        restitution: 0.,
                        ..crate::physics::Nsc::default()
                    },
                },
                &[false, true, true],
            )
            .unwrap();
        let dt = 0.125;
        let Motion {
            nodes: next,
            impacts,
            ..
        } = advance(&model, Some(OPTIONS), dt, &[]).unwrap();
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
    fn fixed_box_preserves_sphere_slot_and_free_spin() {
        let mut model = chain(2);
        model.gravity = -Vec3::Z;
        model.obstacles.push(Obstacle::Box {
            position: -Vec3::Z * 10.,
            lengths: Vec3::new(1., 1., 1.),
            rotation: crate::math::Quat::IDENTITY,
        });
        model.obstacles.push(Obstacle::Sphere {
            position: Vec3::X * 3.,
            velocity: Vec3::Y,
            spin: -Vec3::X,
            mass: 2.,
            radius: 0.5,
        });
        let motion = advance(&model, Some(OPTIONS), 0.25, &[]).unwrap();
        assert_eq!(motion.obstacles[0], model.obstacles[0]);
        assert_eq!(
            motion.obstacles[1],
            Obstacle::Sphere {
                position: Vec3::new(3., 0.25, -0.0625),
                velocity: Vec3::new(0., 1., -0.25),
                spin: -Vec3::X,
                mass: 2.,
                radius: 0.5,
            }
        );
    }

    #[test]
    fn sticking_impulse_transfers_linear_and_angular_momentum() {
        let mut model = chain(2);
        model
            .set_contact(
                Contact {
                    radius: 0.5,
                    material: crate::physics::Nsc {
                        friction: 0.5,
                        restitution: 0.,
                        ..crate::physics::Nsc::default()
                    },
                },
                &[true, false],
            )
            .unwrap();
        let initial = Vec3::new(1., 0.1, 0.);
        model.obstacles.push(Obstacle::Sphere {
            position: -Vec3::X,
            velocity: initial,
            spin: Vec3::ZERO,
            mass: 2.,
            radius: 0.5,
        });
        let motion = advance(&model, Some(OPTIONS), 0.125, &[]).unwrap();
        let Obstacle::Sphere { velocity, spin, .. } = motion.obstacles[0] else {
            panic!()
        };
        assert_eq!(motion.impacts.len(), 1);
        let impulse = motion.impacts[0].impulse;
        let arm = Vec3::X * 0.5;
        assert!((velocity + spin.cross(arm)).norm() < 1e-11);
        assert!(((velocity - initial) * 2. - impulse).norm() < 1e-11);
        assert!((spin * 0.2 - arm.cross(impulse)).norm() < 1e-11);
    }

    #[test]
    fn coupled_rows_must_converge_before_returning_motion() {
        let mut model = chain(3);
        model.nodes[2].velocity.x = 1.;
        let one = Implicit {
            max_iterations: 1,
            ..OPTIONS
        };
        assert!(matches!(
            advance(&model, Some(one), 0.1, &[]),
            Err(Error::NonConvergence)
        ));
        assert!(advance(&model, Some(OPTIONS), 0.1, &[]).is_ok());
    }
}
