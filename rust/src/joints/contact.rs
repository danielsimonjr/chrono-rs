//! Non-smooth contact rows following ChContactNSC. The friction solver
//! couples the two tangent impulses to the leading unilateral normal row.

use super::{components, pair, perpendiculars};
use crate::{
    math::Vec3,
    physics::{Body, ContactLoad, Hit, Nsc},
    solver::Constraint,
};

fn point_velocity(body: &Body, arm: Vec3) -> Vec3 {
    if body.fixed {
        Vec3::ZERO
    } else {
        body.velocity + body.angular_velocity.cross(arm)
    }
}

// Apply both impulses at one point. Using separate surface witnesses would
// introduce a net couple for tangential impulses during overlap.
fn midpoint(hit: &Hit) -> Vec3 {
    hit.contact.point_a * 0.5 + hit.contact.point_b * 0.5
}

pub(super) fn append(
    hit: &Hit,
    material: Nsc,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let (a, b) = pair(hit.a, hit.b, previous).ok_or(())?;
    let contact = hit.contact;
    let normal = contact.normal;
    if !dt.is_finite()
        || dt <= 0.0
        || !contact.depth.is_finite()
        || !normal.is_finite()
        || (normal.norm_squared() - 1.0).abs() > 1e-9
    {
        return Err(());
    }

    let point = midpoint(hit);
    let ra = point - a.position;
    let rb = point - b.position;
    let speed = normal.dot(point_velocity(b, rb) - point_velocity(a, ra));
    if !speed.is_finite() || !ra.is_finite() || !rb.is_finite() {
        return Err(());
    }
    let target = material
        .separation_speed(speed, -contact.depth, dt)
        .ok_or(())?;

    // A positive impulse pushes B along the normal. Angular coefficients
    // must be expressed in the principal axes of the previous pose.
    let to_a = a.frame().rotation.conjugate();
    let to_b = b.frame().rotation.conjugate();
    let jacobian = |n: Vec3| {
        let mut jac = Vec::with_capacity(12);
        jac.extend(components(6 * hit.a, -n));
        jac.extend(components(6 * hit.a + 3, to_a.rotate(ra.cross(-n))));
        jac.extend(components(6 * hit.b, n));
        jac.extend(components(6 * hit.b + 3, to_b.rotate(rb.cross(n))));
        jac
    };
    constraints.push(Constraint::unilateral(jacobian(normal), -target));
    for tangent in perpendiculars(normal) {
        constraints.push(Constraint::bilateral(jacobian(tangent), 0.0));
    }
    Ok(())
}

// Transform each solved impulse triple back to world coordinates. Use the
// arms from the pose that defined the rows, including on fixed supports.
pub(super) fn accumulate(
    hits: &[Hit],
    constraints: &[Constraint],
    previous: &[Body],
    dt: f64,
    loads: &mut [ContactLoad],
) -> Result<(), ()> {
    let (triples, rest) = constraints.as_chunks::<3>();
    if !rest.is_empty() || hits.len() != triples.len() || previous.len() != loads.len() {
        return Err(());
    }
    for (hit, [normal, first, second]) in hits.iter().zip(triples) {
        let n = hit.contact.normal;
        let [u, v] = perpendiculars(n);
        let force = (n * normal.lambda + u * first.lambda + v * second.lambda) / dt;
        let point = midpoint(hit);
        loads[hit.a].add(-force, point - previous[hit.a].position);
        loads[hit.b].add(force, point - previous[hit.b].position);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::Contact, math::Quat, solver::Psor};

    fn material() -> Nsc {
        Nsc {
            friction: 0.6,
            restitution: 0.5,
            bounce_threshold: 0.4,
            recovery: 0.2,
            max_recovery_speed: 0.5,
        }
    }

    fn hit() -> Hit {
        Hit {
            a: 0,
            b: 1,
            contact: Contact {
                point_a: Vec3::X * 0.05,
                point_b: -Vec3::X * 0.05,
                normal: Vec3::X,
                depth: -0.1,
                effective_radius: 0.5,
            },
        }
    }

    #[test]
    fn uses_larger_of_restitution_and_capped_penetration_correction() {
        let mut base = Body::new(1., -Vec3::X).unwrap();
        base.fixed = true;
        base.velocity = Vec3::X * 20.;
        base.angular_velocity = Vec3::Y;
        let mut bodies = [base, Body::new(1., Vec3::X).unwrap()];
        for (speed, step, target) in [
            (-3., 0.01, 1.5),
            (-0.4, 0.2, 0.099999),
            (-0.2, 0.01, 0.5),
            (2., 0.1, 0.199998),
        ] {
            bodies[1].velocity = Vec3::X * speed;
            let mut rows = Vec::new();
            append(&hit(), material(), &bodies, step, &mut rows).unwrap();
            assert_eq!(rows.len(), 3);
            assert!((rows[0].bias + target).abs() < 1e-12);
            assert_eq!(rows[1].bias, 0.);
            assert_eq!(rows[2].bias, 0.);
            let mut inv = [1.; 12];
            inv[..6].fill(0.);
            let mut free = [0.; 12];
            free[6] = speed;
            let result = Psor::default().solve(&inv, &free, &mut rows).unwrap();
            assert!((result.velocity[6] - speed.max(target)).abs() < 1e-12);
        }
    }

    #[test]
    fn rotating_contact_drives_restitution_and_respects_principal_inertia() {
        let mut bodies = [
            Body::new(1., -Vec3::X).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        bodies[0].fixed = true;
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        bodies[1].angular_velocity = Vec3::Z * 2.;
        let mut event = hit();
        event.contact.point_a += Vec3::Y;
        event.contact.point_b += Vec3::Y;
        let mut rows = Vec::new();
        append(&event, material(), &bodies, 0.1, &mut rows).unwrap();
        assert!((rows[0].bias + 1.).abs() < 1e-12);
        let mut inv = [0.; 12];
        inv[6..].copy_from_slice(&[1., 1., 1., 0.5, 0.25, 0.125]);
        let mut free = [0.; 12];
        free[9] = -2.; // world Z corresponds to local -X
        let result = Psor::default().solve(&inv, &free, &mut rows[..1]).unwrap();
        // Effective inverse mass 1 + 1/2. A 3 m/s velocity change needs 2 N s.
        assert!((result.velocity[6] - 2.).abs() < 1e-12);
        assert!((result.velocity[9] + 1.).abs() < 1e-12);
    }

    #[test]
    fn solved_loads_match_both_momenta_and_accumulate_on_a_fixed_support() {
        use crate::joints::{project, Joint, Solver};

        let mut support = Body::new(1., -Vec3::X).unwrap();
        support.fixed = true;
        let mut first = Body::new(2., Vec3::X).unwrap();
        first.inertia = Vec3::new(2., 3., 4.);
        first.orientation = Quat::from_axis_angle(Vec3::Y, 0.6);
        first.velocity = Vec3::new(-1., 3., 4.);
        let mut second = Body::new(3., Vec3::X + Vec3::Y).unwrap();
        second.velocity = Vec3::new(-2., -4., -1.);
        let mut guided = Body::new(1., Vec3::ZERO).unwrap();
        guided.velocity = Vec3::X;
        let previous = [support, first, second, guided];
        let mut trial = previous.clone();
        let mut hits = [hit(), hit()];
        hits[1].b = 2;
        hits[1].contact.point_a += Vec3::Y;
        hits[1].contact.point_b += Vec3::Y;
        // These two preceding rows must not contribute to contact loads.
        let guide = Joint::Guide {
            body: 3,
            origin: Vec3::ZERO,
            axis: Vec3::Y,
        };
        let mut loads = [ContactLoad::default(); 4];
        let dt = 0.05;
        project(
            Solver::Psor,
            (&[guide], &[]),
            None,
            Some((material(), &hits, &mut loads)),
            &previous,
            &mut trial,
            dt,
        )
        .unwrap();

        let near = |a: Vec3, b: Vec3| assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
        for i in [1, 2] {
            let old = &previous[i];
            let impulse = (trial[i].velocity - old.velocity) * old.mass();
            near(loads[i].force * dt, impulse);
            let q = old.orientation;
            let w = q.conjugate().rotate(trial[i].angular_velocity);
            let moment = old.inertia;
            let angular = q.rotate(Vec3::new(w.x * moment.x, w.y * moment.y, w.z * moment.z));
            near(loads[i].torque * dt, angular);
        }
        assert!(loads[1].force.y < 0. && loads[1].force.z < 0.);
        near(loads[0].force, -loads[1].force - loads[2].force);
        near(
            loads[0].torque,
            Vec3::X.cross(-loads[1].force) + (Vec3::X + Vec3::Y).cross(-loads[2].force),
        );
        assert_eq!(loads[3].force, Vec3::ZERO);
        assert_eq!(loads[3].torque, Vec3::ZERO);
    }

    #[test]
    fn tangent_impulses_conserve_angular_momentum_about_the_origin() {
        let bodies = [
            Body::new(1., -Vec3::X).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        let mut rows = Vec::new();
        append(&hit(), material(), &bodies, 0.1, &mut rows).unwrap();
        let mut free = [0.; 12];
        free[7] = 1.;
        let solved = Psor::default().solve(&[1.; 12], &free, &mut rows).unwrap();
        let v = solved.velocity;
        assert!((v[1] + v[7] - 1.).abs() < 1e-12);
        assert!((-v[1] + v[7] + v[5] + v[11] - 1.).abs() < 1e-12);
        assert!((v[1] + v[5] - v[7] + v[11]).abs() < 1e-12);
        assert!(v[1] > 0.);
    }
}
