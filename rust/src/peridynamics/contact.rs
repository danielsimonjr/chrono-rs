//! Non-smooth contact of exposed particles and rigid obstacles.
use super::*;
use crate::{
    geometry::{Primitive, Sphere},
    math::{Frame, Quat},
    solver::Constraint,
};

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
    // Round centers before the grid test as Bullet does, so a translation
    // large enough to change their scalar separation cannot hide a candidate.
    let diameter = if let Some([node, ..]) = model.fragment_envelopes {
        for p in &mut positions {
            *p = Vec3::new(
                f64::from(p.x as f32),
                f64::from(p.y as f32),
                f64::from(p.z as f32),
            );
        }
        let radius = (contact.radius + f64::from(node as f32)) as f32;
        // Include the scalar manifold breaking threshold (30% of the
        // smaller margin). The sphere algorithm decides actual contact.
        f64::from(radius * 2.3)
    } else {
        2. * contact.radius
    };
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
        if let Some([envelope, ..]) = model.fragment_envelopes {
            let sphere =
                Primitive::Sphere(Sphere::new(contact.radius).ok_or(Error::NumericalFailure)?);
            let hits = sphere
                .scalar_direct(
                    sphere,
                    [positions[i], positions[j]].map(|p| Frame::new(p, Quat::IDENTITY)),
                    [envelope; 2],
                    [0.; 2],
                    &mut Default::default(),
                )
                .ok_or(Error::NumericalFailure)?;
            if let Some(contact) = hits.first() {
                let hit = obstacle::Hit {
                    a,
                    b,
                    normal: contact.normal,
                    penetration: -contact.depth,
                    point: contact.point_a,
                };
                pairs.push(append_hit(model, hit, material, dt, rows)?);
            }
            continue;
        }
        let delta = right.position - left.position;
        let distance = delta.norm();
        let penetration = diameter - distance;
        let normal = if distance == 0. {
            Vec3::X
        } else {
            delta / distance
        };
        let hit = obstacle::Hit {
            a,
            b,
            normal,
            penetration,
            point: left.position * 0.5 + right.position * 0.5,
        };
        pairs.push(append_hit(model, hit, material, dt, rows)?);
    }
    for hit in obstacle::hits(model, contact.radius)? {
        pairs.push(append_hit(model, hit, material, dt, rows)?);
    }
    Ok(pairs)
}

// Node translations precede the six world coordinates of each obstacle.
// The fixed box retains its slot but contributes no contact velocity.
struct Endpoint {
    start: usize,
    velocity: Vec3,
    arm: Option<Vec3>,
}

impl Endpoint {
    fn new(model: &System, id: usize, point: Vec3) -> Self {
        if let Some(node) = model.nodes.get(id) {
            return Self {
                start: 3 * id,
                velocity: node.velocity,
                arm: None,
            };
        }
        let index = id - model.nodes.len();
        let start = 3 * model.nodes.len() + 6 * index;
        match &model.obstacles[index] {
            Obstacle::Sphere {
                position,
                velocity,
                spin,
                ..
            } => {
                let arm = point - *position;
                Self {
                    start,
                    velocity: *velocity + spin.cross(arm),
                    arm: Some(arm),
                }
            }
            Obstacle::Box { .. } => Self {
                start,
                velocity: Vec3::ZERO,
                arm: None,
            },
        }
    }

    fn extend(&self, row: &mut Vec<(usize, f64)>, direction: Vec3) {
        let i = self.start;
        row.extend([(i, direction.x), (i + 1, direction.y), (i + 2, direction.z)]);
        if let Some(arm) = self.arm {
            // direction · (spin × arm) = spin · (arm × direction).
            let torque = arm.cross(direction);
            row.extend([(i + 3, torque.x), (i + 4, torque.y), (i + 5, torque.z)]);
        }
    }
}

fn append_hit(
    model: &System,
    hit: obstacle::Hit,
    material: crate::physics::Nsc,
    dt: f64,
    rows: &mut Vec<Constraint>,
) -> Result<Pair, Error> {
    let obstacle::Hit {
        a,
        b,
        point,
        penetration,
        normal,
    } = hit;
    if !normal.is_finite() || !point.is_finite() || (normal.norm_squared() - 1.).abs() > 1e-9 {
        return Err(Error::NumericalFailure);
    }
    let left = Endpoint::new(model, a, point);
    let right = Endpoint::new(model, b, point);
    let speed = normal.dot(right.velocity - left.velocity);
    if !speed.is_finite() || !penetration.is_finite() {
        return Err(Error::NumericalFailure);
    }
    let n = model.nodes.len();
    let fragment = model.fragment_envelopes.is_some()
        && a < n
        && (b < n || matches!(model.obstacles[b - n], Obstacle::Box { .. }));
    let target = if penetration < 0. || fragment {
        // ChContactNSC tests the predicted rebound against both the
        // threshold and the positive gap, otherwise allowing closure.
        let rebound = -speed * material.restitution;
        if rebound > material.bounce_threshold && rebound * dt > -penetration {
            rebound
        } else if penetration > 0. {
            (material.recovery * penetration / dt).min(material.max_recovery_speed)
        } else {
            penetration / dt
        }
    } else {
        material
            .separation_speed(speed, penetration, dt)
            .ok_or(Error::NumericalFailure)?
    };
    let u = normal
        .cross(if normal.x.abs() < 0.8 {
            Vec3::X
        } else {
            Vec3::Y
        })
        .normalized();
    let tangents = [u, normal.cross(u)];
    let width = 6 + 3 * usize::from(left.arm.is_some()) + 3 * usize::from(right.arm.is_some());
    let jacobian = |direction: Vec3| {
        let mut row = Vec::with_capacity(width);
        left.extend(&mut row, -direction);
        right.extend(&mut row, direction);
        row
    };
    rows.push(Constraint::unilateral(jacobian(normal), -target));
    for tangent in tangents {
        rows.push(Constraint::bilateral(jacobian(tangent), 0.));
    }
    Ok(Pair {
        a,
        b,
        normal,
        tangents,
        penetration,
    })
}

pub(super) fn impacts(pairs: &[Pair], rows: &[Constraint]) -> Vec<Impact> {
    let mut impacts = Vec::new();
    for (pair, block) in pairs.iter().zip(rows.as_chunks::<3>().0) {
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
    fn friction_on_a_spinning_sphere_uses_the_world_contact_arm() {
        let mut model = cloud(0.25);
        model.obstacles.push(Obstacle::Box {
            position: 6. * Vec3::X,
            lengths: Vec3::new(1., 1., 1.),
            rotation: crate::math::Quat::IDENTITY,
        });
        model.obstacles.push(Obstacle::Sphere {
            position: 5.01 * Vec3::X,
            velocity: 2. * Vec3::X,
            spin: 10. * Vec3::Z,
            radius: 0.5,
            mass: 1.,
        });
        // Nine node coordinates and six box coordinates precede the sphere.
        let mut inv_mass = [0.; 21];
        inv_mass[15..].copy_from_slice(&[1., 1., 1., 10., 10., 10.]);
        let mut free = [0.; 21];
        free[15] = 2.;
        free[20] = 10.;
        let mut rows = Vec::new();
        let hit = obstacle::Hit {
            a: 3,
            b: 4,
            normal: -Vec3::X,
            point: 5.505 * Vec3::X,
            penetration: 0.01,
        };
        let material = model.contact.unwrap().material;
        let pair = append_hit(&model, hit, material, 0.01, &mut rows).unwrap();
        let result =
            coulomb::solve(&inv_mass, &free, &mut rows, 0, material.friction, 1e-10, 50).unwrap();
        assert!(result.converged);
        let hits = impacts(&[pair], &rows);
        // Rebound gives 3 N s along -X. Surface speed from spin alone
        // saturates friction at 1.2 N s, acting 0.495 m from the center.
        assert!((hits[0].impulse - Vec3::new(-3., -1.2, 0.)).norm() < 1e-10);
        assert!((result.velocity[20] - (10. - 1.2 * 0.495 / 0.1)).abs() < 1e-10);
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
