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
    /// Composite friction coefficient of the pair.
    pub(super) friction: f64,
}

pub(super) fn append(
    model: &System,
    dt: f64,
    rows: &mut Vec<Constraint>,
) -> Result<Vec<Pair>, Error> {
    if model.contact.is_none() {
        return Ok(Vec::new());
    }
    let node_envelope = model.fragment_envelopes.map(|[node, ..]| node);
    let mut ids = Vec::new();
    let mut positions = Vec::new();
    let mut spheres = Vec::new();
    let exposed = model.exposed();
    for (id, node) in model.nodes.iter().enumerate() {
        if !exposed[id] {
            continue;
        }
        if let Some(sphere) = model.sphere(id, node_envelope.unwrap_or(0.)) {
            ids.push(id);
            positions.push(node.position);
            spheres.push(sphere);
        }
    }
    // Round centers before the grid test as Bullet does, so a translation
    // large enough to change their scalar separation cannot hide a candidate.
    let diameter = if node_envelope.is_some() {
        for p in &mut positions {
            *p = Vec3::new(
                f64::from(p.x as f32),
                f64::from(p.y as f32),
                f64::from(p.z as f32),
            );
        }
        // Include the scalar manifold breaking threshold (30% of the
        // smaller margin) of the largest sphere. The sphere algorithm
        // decides actual contact.
        let largest = spheres
            .iter()
            .map(|&(r, e)| (r + f64::from(e as f32)) as f32)
            .fold(0f32, f32::max);
        f64::from(largest * 2.3)
    } else {
        2. * spheres.iter().map(|s| s.0).fold(0., f64::max)
    };
    let limit = if cfg!(target_arch = "wasm32") {
        250_000
    } else {
        usize::MAX
    };
    let mut grid = NeighborGrid::default();
    let candidates = if positions.is_empty() {
        &[]
    } else {
        grid.search(&positions, diameter, true, limit)
            .ok_or(Error::NumericalFailure)?
    };
    let mut pairs = Vec::new();
    for &(i, j) in candidates {
        let (a, b) = (ids[i], ids[j]);
        let (left, right) = (&model.nodes[a], &model.nodes[b]);
        if left.fixed && right.fixed {
            continue;
        }
        // A fractured but unbroken bond already carries compression.
        if !model.contact_quirks && model.joined(a, b) {
            continue;
        }
        let ((ra, ea), (rb, eb)) = (spheres[i], spheres[j]);
        let surface = model.pair_surface(a, Some(b))?;
        if node_envelope.is_some() {
            let sphere = |r: f64| -> Result<Primitive, Error> {
                Ok(Primitive::Sphere(
                    Sphere::new(r).ok_or(Error::NumericalFailure)?,
                ))
            };
            let hits = sphere(ra)?
                .scalar_direct(
                    sphere(rb)?,
                    [positions[i], positions[j]].map(|p| Frame::new(p, Quat::IDENTITY)),
                    [ea, eb],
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
                pairs.push(append_hit(model, hit, surface, dt, rows)?);
            }
            continue;
        }
        let delta = right.position - left.position;
        let distance = delta.norm();
        let penetration = ra + rb - distance;
        if penetration < 0. {
            // The grid reaches the largest diameter, beyond this pair's.
            continue;
        }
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
        pairs.push(append_hit(model, hit, surface, dt, rows)?);
    }
    for hit in obstacle::hits(model)? {
        let surface = model.pair_surface(hit.a, None)?;
        pairs.push(append_hit(model, hit, surface, dt, rows)?);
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

/// The separation speed that the normal row enforces, after
/// ChContactNSC::ContIntLoadConstraint_C: a bounce when the rebound beats the
/// threshold and closes the gap within the step; else for a compliant pair
/// the clamped penetration over the step plus the damping; else the clamped
/// recovery of a penetration, or the approach allowed by a gap, which a
/// cohesive pair does not allow.
fn target_speed(
    speed: f64,
    penetration: f64,
    dt: f64,
    surface: &PairSurface,
    settings: &crate::physics::Nsc,
) -> f64 {
    let rebound = -speed * surface.restitution;
    if rebound > settings.bounce_threshold && rebound * dt > -penetration {
        rebound
    } else if surface.compliance != 0. {
        (penetration / (dt + surface.damping)).min(settings.max_recovery_speed)
    } else if penetration > 0. {
        (settings.recovery * penetration / dt).min(settings.max_recovery_speed)
    } else if surface.cohesion != 0. {
        0.
    } else {
        penetration / dt
    }
}

fn append_hit(
    model: &System,
    hit: obstacle::Hit,
    surface: PairSurface,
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
    let settings = model.contact.ok_or(Error::NumericalFailure)?.material;
    let left = Endpoint::new(model, a, point);
    let right = Endpoint::new(model, b, point);
    let speed = normal.dot(right.velocity - left.velocity);
    if !speed.is_finite() || !penetration.is_finite() {
        return Err(Error::NumericalFailure);
    }
    let target = target_speed(speed, penetration, dt, &surface, &settings);
    if !target.is_finite() {
        return Err(Error::NumericalFailure);
    }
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
    // The compiled projection compares the cohesion with the impulse.
    let cohesion = if model.contact_quirks {
        surface.cohesion
    } else {
        surface.cohesion * dt
    };
    let mut normal_row = if cohesion == 0. {
        Constraint::unilateral(jacobian(normal), -target)
    } else {
        Constraint::bounded(jacobian(normal), -target, -cohesion, f64::INFINITY)
    };
    let mut tangent_rows = tangents.map(|t| Constraint::bilateral(jacobian(t), 0.));
    if surface.compliance != 0. {
        let scale = (dt * (dt + surface.damping)).recip();
        normal_row.compliance = scale * surface.compliance;
        for row in &mut tangent_rows {
            row.compliance = scale * surface.compliance_t;
        }
    }
    if !normal_row.compliance.is_finite() || !tangent_rows[0].compliance.is_finite() {
        return Err(Error::NumericalFailure);
    }
    rows.push(normal_row);
    rows.extend(tangent_rows);
    Ok(Pair {
        a,
        b,
        normal,
        tangents,
        penetration,
        friction: surface.friction,
    })
}

pub(super) fn impacts(pairs: &[Pair], rows: &[Constraint]) -> Vec<Impact> {
    let mut impacts = Vec::new();
    for (pair, block) in pairs.iter().zip(rows.as_chunks::<3>().0) {
        let normal_impulse = block[0].lambda;
        if normal_impulse != 0. {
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
    use crate::{physics::Nsc, solver::ChronoPsor};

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
        assert_eq!(pairs[0].friction, 0.4);
        let solver = ChronoPsor {
            tolerance: 1e-12,
            ..ChronoPsor::default()
        };
        let solution = solver
            .solve_contacts(&[1.; 9], &free, &mut rows, 1, &[pairs[0].friction])
            .unwrap();
        assert!(solution.converged);
        let hits = impacts(&pairs, &rows[1..]);
        assert_eq!(hits.len(), 1);
        let hit = &hits[0];
        assert_eq!((hit.a, hit.b), (0, 2));
        assert_eq!(hit.normal, Vec3::X);
        assert_eq!(hit.penetration, 0.);
        // Reduced mass 1/2 and restitution 1/2 ask for n = 1.5 N s normal,
        // stopping the 3:4 slip for t = 2.5 N s. The cone projection gives
        // (0.4 t + n) / (1 + 0.4^2) normal and 0.4 times that along -(3,4).
        let normal = (0.4 * 2.5 + 1.5) / 1.16;
        let expected = Vec3::new(normal, -0.24 * normal, -0.32 * normal);
        assert!((hit.impulse - expected).norm() < 1e-12, "{:?}", hit.impulse);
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
        let surface = model.pair_surface(3, None).unwrap();
        let pair = append_hit(&model, hit, surface, 0.01, &mut rows).unwrap();
        let solver = ChronoPsor {
            tolerance: 1e-12,
            max_iterations: 1000,
            ..ChronoPsor::default()
        };
        let result = solver
            .solve_contacts(&inv_mass, &free, &mut rows, 0, &[pair.friction])
            .unwrap();
        assert!(result.converged);
        let hits = impacts(&[pair], &rows);
        // Rebound asks for 3 N s along -X. Surface speed from spin alone
        // slides, so the cone projection saturates the friction impulse at
        // 0.4 times a normal impulse that it raises above 3 N s. Both act
        // 0.495 m from the center.
        let j = hits[0].impulse;
        assert!(j.x <= -3. && j.z == 0., "{j:?}");
        assert!((j.y - 0.4 * j.x).abs() < 1e-12, "{j:?}");
        assert!((result.velocity[15] - (2. + j.x)).abs() < 1e-12);
        assert!((result.velocity[20] - (10. + 0.495 * j.y / 0.1)).abs() < 1e-10);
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
