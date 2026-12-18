//! Non-smooth contact between exposed particles of a peridynamic solid.
use super::*;
use crate::solver::Constraint;

pub(super) struct Pair {
    a: usize,
    b: usize,
    normal: Vec3,
    tangents: [Vec3; 2],
    penetration: f64,
}

pub(super) fn append(
    model: &System,
    dt: f64,
    rows: &mut Vec<Constraint>,
) -> Result<Vec<Pair>, Error> {
    let Some(contact) = model.contact else {
        return Ok(Vec::new());
    };
    let mut ids = Vec::new();
    let mut positions = Vec::new();
    for (id, node) in model.nodes.iter().enumerate() {
        if node.boundary {
            ids.push(id);
            positions.push(node.position);
        }
    }
    let diameter = 2. * contact.radius;
    let limit = if cfg!(target_arch = "wasm32") {
        250_000
    } else {
        usize::MAX
    };
    let mut grid = NeighborGrid::default();
    let candidates = grid
        .search(&positions, diameter, true, limit)
        .ok_or(Error::NumericalFailure)?;
    let mut pairs = Vec::new();
    let material = contact.material;
    for &(i, j) in candidates {
        let (a, b) = (ids[i], ids[j]);
        let (left, right) = (&model.nodes[a], &model.nodes[b]);
        if left.fixed && right.fixed {
            continue;
        }
        // A fractured but unbroken bond already carries compression.
        if let Ok(k) = model
            .bonds
            .binary_search_by_key(&(a, b), |bond| (bond.a, bond.b))
        {
            if !model.bonds[k].broken {
                continue;
            }
        }
        let delta = right.position - left.position;
        let distance = delta.norm();
        let penetration = diameter - distance;
        let normal = if distance == 0. {
            Vec3::X
        } else {
            delta / distance
        };
        let speed = normal.dot(right.velocity - left.velocity);
        if (normal.norm_squared() - 1.).abs() > 1e-9 {
            return Err(Error::NumericalFailure);
        }
        let target = material
            .separation_speed(speed, penetration, dt)
            .ok_or(Error::NumericalFailure)?;
        let u = normal
            .cross(if normal.x.abs() < 0.8 {
                Vec3::X
            } else {
                Vec3::Y
            })
            .normalized();
        let tangents = [u, normal.cross(u)];
        let jacobian = |n: Vec3| {
            vec![
                (3 * a, -n.x),
                (3 * a + 1, -n.y),
                (3 * a + 2, -n.z),
                (3 * b, n.x),
                (3 * b + 1, n.y),
                (3 * b + 2, n.z),
            ]
        };
        rows.push(Constraint::unilateral(jacobian(normal), -target));
        for tangent in tangents {
            rows.push(Constraint::bilateral(jacobian(tangent), 0.));
        }
        pairs.push(Pair {
            a,
            b,
            normal,
            tangents,
            penetration,
        });
    }
    Ok(pairs)
}

pub(super) fn impacts(pairs: &[Pair], rows: &[Constraint]) -> Vec<Impact> {
    let mut impacts = Vec::new();
    for (pair, block) in pairs.iter().zip(rows.chunks_exact(3)) {
        let normal_impulse = block[0].lambda;
        if normal_impulse > 0. {
            let impulse = pair.normal * normal_impulse
                + pair.tangents[0] * block[1].lambda
                + pair.tangents[1] * block[2].lambda;
            impacts.push(Impact {
                a: pair.a,
                b: pair.b,
                normal: pair.normal,
                penetration: pair.penetration,
                impulse,
            });
        }
    }
    impacts
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{physics::Nsc, solver::coulomb};

    fn cloud(horizon: f64) -> System {
        let nodes = [0., 0.5, 1.]
            .into_iter()
            .map(|x| Node {
                position: x * Vec3::X,
                velocity: Vec3::ZERO,
                volume: 1.,
                fixed: false,
                boundary: x != 0.5,
            })
            .collect();
        let material = Material {
            density: 1.,
            young: 10.,
            damping: 0.,
            max_stretch: 0.1,
        };
        let options = Implicit {
            break_stretch: 0.2,
            tolerance: 1e-10,
            max_iterations: 50,
        };
        let mut model =
            System::new_implicit(nodes, material, horizon, Vec3::ZERO, options).unwrap();
        model.contact = Some(Contact {
            radius: 0.5,
            material: Nsc {
                friction: 0.4,
                restitution: 0.5,
                ..Nsc::default()
            },
        });
        model
    }

    #[test]
    fn touching_boundary_nodes_use_original_ids_and_full_friction_impulse() {
        let mut model = cloud(0.25);
        model.nodes[2].velocity = Vec3::new(-2., 3., 4.);
        // A pre-existing constraint on the interior node precedes contact.
        let mut rows = vec![Constraint::bilateral(vec![(3, 1.)], 0.)];
        let pairs = append(&model, 0.01, &mut rows).unwrap();
        assert_eq!(rows.len(), 4);
        assert_eq!(rows[1].bias, -1.);
        assert!(impacts(&pairs, &rows[1..]).is_empty());
        let mut free = [0.; 9];
        free[6..].copy_from_slice(&[-2., 3., 4.]);
        let solution = coulomb::solve(&[1.; 9], &free, &mut rows, 1, 0.4, 1e-10, 50).unwrap();
        assert!(solution.converged);
        let hits = impacts(&pairs, &rows[1..]);
        assert_eq!(hits.len(), 1);
        let hit = &hits[0];
        assert_eq!((hit.a, hit.b), (0, 2));
        assert_eq!(hit.normal, Vec3::X);
        assert_eq!(hit.penetration, 0.);
        // Reduced mass 1/2 and restitution 1/2 give 1.5 N s normal.
        // Friction is saturated along the 3:4 slip at 0.6 N s.
        assert!((hit.impulse - Vec3::new(1.5, -0.36, -0.48)).norm() < 1e-12);
    }

    #[test]
    fn only_broken_neighbors_can_collide_and_fixed_pairs_are_excluded() {
        let mut model = cloud(1.);
        let mut rows = Vec::new();
        assert!(append(&model, 0.01, &mut rows).unwrap().is_empty());
        let index = model
            .bonds
            .iter()
            .position(|b| (b.a, b.b) == (0, 2))
            .unwrap();
        model.bonds[index].fractured = true;
        assert!(append(&model, 0.01, &mut rows).unwrap().is_empty());
        model.bonds[index].broken = true;
        model.nodes[2].position = Vec3::ZERO;
        model.nodes[0].fixed = true;
        model.nodes[2].fixed = true;
        assert!(append(&model, 0.01, &mut rows).unwrap().is_empty());
        model.nodes[2].fixed = false;
        let pairs = append(&model, 0.01, &mut rows).unwrap();
        assert_eq!(pairs.len(), 1);
        assert_eq!(pairs[0].normal, Vec3::X);
        assert_eq!(pairs[0].penetration, 1.);
        assert_eq!(rows[0].bias, -Nsc::default().max_recovery_speed);
        model.contact = None;
        assert!(append(&model, 0.01, &mut rows).unwrap().is_empty());
        assert_eq!(rows.len(), 3);
    }
}
