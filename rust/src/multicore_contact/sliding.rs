// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! A cold ChSystemMulticoreNSC step for homogeneous solid spheres and
//! oriented, translating and rotating boxes. Uses the projected residual,
//! restart and backtracking of `ChSolverMulticoreAPGD`. All vectors are in
//! world coordinates. Spheres have isotropic inertia, so no orientation state is
//! needed to evolve angular momentum. No adhesion, compliance,
//! restitution or continuous collision detection.

use super::spheres::{FixedBox, Hit, Partner, Settings, Sphere};
use super::{project_one, Contact, ContactBatch, Mode};
use crate::math::{Quat, Vec3};
mod dynamic;
mod manifold;
use dynamic::Mobility;
pub use dynamic::{Assembly, BoxHit, DynamicBox};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    pub sphere: Sphere,
    pub angular_velocity: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wall {
    /// Center in world coordinates, half lengths along the local axes.
    pub shape: FixedBox,
    pub orientation: Quat,
    /// Prescribed constant translation. The wall has zero inverse mass.
    pub velocity: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlidingHit {
    /// The normal impulse and incoming contact geometry.
    pub contact: Hit,
    /// World impulse on the sphere, including both normal and friction.
    pub impulse: Vec3,
    /// Direct torque impulse on the sphere, excluding lever-arm moment.
    pub angular_impulse: Vec3,
}

#[derive(Debug, PartialEq)]
pub struct Solution {
    pub hits: Vec<SlidingHit>,
    /// Actual APGD trials accepted during the normal and sliding stages.
    pub iterations: [usize; 2],
    /// Accepted iterations of the optional third, rolling/spinning pass.
    pub spinning_iterations: usize,
    /// Best projected residual in the final stage. Zero for free flight.
    pub residual: f64,
}

/// Optional six-row contact layout, as in Chrono `SolverMode::SPINNING`.
/// Coefficients have units of length. The upstream projection clears roll
/// for zero rolling friction, but zero spinning leaves twist unconstrained
/// by the cone and can produce a twist impulse. Omit the entire pass to
/// disable both direct torque impulses.
#[derive(Clone, Copy, Debug)]
pub struct Resistance {
    pub rolling: f64,
    pub spinning: f64,
    pub iterations: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct Sliding {
    /// The iterations field controls the sliding pass.
    pub settings: Settings,
    /// Set to zero to skip the initial normal-only stage.
    pub normal_iterations: usize,
    /// Uniform coefficient, narrowed through ChContactMaterial's float.
    pub friction: f64,
    /// The early exit compares the residual strictly against dt * tolerance.
    pub tolerance: f64,
}

impl Default for Sliding {
    fn default() -> Self {
        Self {
            settings: Settings {
                iterations: 100,
                ..Settings::default()
            },
            normal_iterations: 100,
            friction: 0.4,
            tolerance: 0.001,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Motion {
    linear: Vec3,
    angular: Vec3,
}

struct Row {
    // Signed axis and moment columns on the positive and negative bodies.
    positive: usize,
    negative: usize,
    axis: Vec3,
    spin: Vec3,
    other_spin: Vec3,
    rhs: f64,
}

impl Row {
    fn velocity(&self, v: &[Motion]) -> f64 {
        let a = v[self.positive];
        let b = v[self.negative];
        let rate = self.axis.dot(a.linear) + self.spin.dot(a.angular);
        rate + (self.other_spin.dot(b.angular) - self.axis.dot(b.linear))
    }
}

struct Boundaries<'a> {
    walls: &'a mut [Wall],
    spin: &'a [Vec3],
    // Empty for prescribed motion, otherwise one inverse per box.
    mobile: Vec<Mobility>,
}

struct System {
    mobile: Vec<Mobility>,
    count: usize,
    inverse: Vec<(f64, f64)>,
    rows: Vec<Row>,
    delta: Vec<Motion>,
}

impl System {
    fn new(
        balls: &[Ball],
        support: &Boundaries<'_>,
        mode: Mode,
        hits: &[Hit],
        boxes: &[BoxHit],
        free: &[Motion],
        bias: &[f64],
    ) -> Option<Self> {
        let mut inverse = Vec::with_capacity(balls.len());
        for b in balls {
            let s = b.sphere;
            let inertia = 0.4 * s.mass * s.radius * s.radius;
            if !inertia.is_finite() || !inertia.recip().is_finite() {
                return None;
            }
            inverse.push((s.mass.recip(), inertia.recip()));
        }

        // Motions pack spheres first, followed by boxes. A force acts
        // on both bodies at their own incoming surface witnesses.
        let sphere_rows = hits.iter().map(|h| {
            let i = h.sphere;
            let s = balls[i].sphere;
            let arm = -s.radius * h.normal;
            let (j, other) = match h.partner {
                Partner::Box(k) => (
                    balls.len() + k,
                    s.position - (s.radius + h.gap) * h.normal - support.walls[k].shape.center,
                ),
                Partner::Sphere(k) => (k, balls[k].sphere.radius * h.normal),
            };
            (i, j, h.normal, arm, other)
        });
        let box_rows = boxes.iter().map(|h| {
            let [i, j] = h.boxes;
            (
                balls.len() + j,
                balls.len() + i,
                h.normal,
                h.points[1] - support.walls[j].shape.center,
                h.points[0] - support.walls[i].shape.center,
            )
        });
        let count = hits.len() + boxes.len();
        let mut rows = Vec::with_capacity(count * mode.width());
        let mut moments = Vec::new();
        let mut tangent = Vec::with_capacity(count * 2);
        for ((positive, negative, normal, arm, other), &offset) in
            sphere_rows.chain(box_rows).zip(bias)
        {
            // ChConstraintUtils::Orthogonalize, including its near-Y fallback.
            let mut w = normal.cross(Vec3::Y);
            if w.norm_squared().sqrt() < 0.0001 {
                w = normal.cross(Vec3::X);
            }
            let w = w / w.norm_squared().sqrt();
            let v = w.cross(normal);
            let row = |axis: Vec3, bias: f64| {
                let mut row = Row {
                    positive,
                    negative,
                    axis,
                    spin: arm.cross(axis),
                    other_spin: axis.cross(other),
                    rhs: -bias,
                };
                row.rhs -= row.velocity(free);
                row
            };
            rows.push(row(normal, offset));
            tangent.push(row(v, 0.));
            tangent.push(row(w, 0.));
            if mode == Mode::Spinning {
                for axis in [normal, v, w] {
                    let mut moment = Row {
                        positive,
                        negative,
                        axis: Vec3::ZERO,
                        spin: axis,
                        other_spin: -axis,
                        rhs: 0.,
                    };
                    moment.rhs -= moment.velocity(free);
                    moments.push(moment);
                }
            }
        }
        rows.append(&mut tangent);
        rows.append(&mut moments);
        if !rows.iter().all(|r| r.rhs.is_finite()) {
            return None;
        }
        Some(Self {
            mobile: support.mobile.clone(),
            count,
            inverse,
            rows,
            delta: vec![Motion::default(); free.len()],
        })
    }

    // M^-1 Dγ in the same packed row order for any worker partition.
    fn correct(&mut self, gamma: &[f64]) {
        self.delta.fill(Motion::default());
        for (row, &amount) in self.rows.iter().zip(gamma) {
            for (i, axis, spin) in [
                (row.positive, row.axis, row.spin),
                (row.negative, -row.axis, row.other_spin),
            ] {
                if let Some(&(m, j)) = self.inverse.get(i) {
                    self.delta[i].linear += axis * (m * amount);
                    self.delta[i].angular += spin * (j * amount);
                } else if !self.mobile.is_empty() {
                    self.delta[i].linear += axis * amount;
                    self.delta[i].angular += spin * amount;
                }
            }
        }
        for (dv, mobility) in self.delta[self.inverse.len()..]
            .iter_mut()
            .zip(&self.mobile)
        {
            *dv = mobility.apply(*dv);
        }
    }

    fn schur(&mut self, gamma: &[f64], out: &mut [f64]) {
        self.correct(gamma);
        for (row, c) in self.rows.iter().zip(out) {
            *c = row.velocity(&self.delta);
        }
    }

    fn objective(&self, x: &[f64], product: &[f64]) -> f64 {
        0.5 * dot(x, product)
            - self
                .rows
                .iter()
                .zip(x)
                .map(|(r, &v)| r.rhs * v)
                .sum::<f64>()
    }

    fn solve(
        &mut self,
        gamma: &mut [f64],
        stage: Mode,
        mu: [f64; 3],
        max: usize,
        tolerance: f64,
    ) -> Option<(usize, f64)> {
        // Normal pass uses only the first n rows, but the upstream projected
        // residual uses the full constraint count for every stage.
        let count = self.count;
        let d = 1. / (self.rows.len() as f64).powi(2);
        let gamma = &mut gamma[..stage.width() * count];
        let mut y = gamma.to_vec();
        let mut best = gamma.to_vec();
        let mut next = gamma.to_vec();
        let mut gradient = gamma.to_vec();
        let mut product = gamma.to_vec();
        let mut delta = gamma.to_vec();
        let mut residual = f64::INFINITY;
        // The default C++ initial estimate calls SchurProduct(temp,temp).
        // ChSchurProduct clears output (aliasing input), giving L=0 and
        // triggering APGD's unit fallback. No cached or power estimate.
        let mut l = 1.;
        let mut theta = 1_f64;
        let mut steps = 0;
        for _ in 0..max {
            self.schur(&y, &mut product);
            let objective = self.objective(&y, &product);
            for ((g, &v), r) in gradient.iter_mut().zip(&product).zip(&self.rows) {
                *g = v - r.rhs;
            }
            // Strict comparison as in APGD (the demo's APGDREF differs).
            // Reject non-finite trials and bound backtracking on hostile input.
            let mut retries = 0;
            loop {
                let step = 1. / l;
                for ((x, &p), &g) in next.iter_mut().zip(&y).zip(&gradient) {
                    *x = p - step * g;
                }
                project(&mut next, stage, count, mu)?;
                self.schur(&next, &mut product);
                for ((a, &x), &p) in delta.iter_mut().zip(&next).zip(&y) {
                    *a = x - p;
                }
                let actual = self.objective(&next, &product);
                let bound = objective + dot(&delta, &gradient) + 0.5 * l * dot(&delta, &delta);
                if !actual.is_finite() || !bound.is_finite() {
                    return None;
                }
                if actual <= bound {
                    break;
                }
                l *= 2.;
                retries += 1;
                if retries > 128 {
                    return None;
                }
            }
            let sq = theta * theta;
            let theta_new = (-sq + theta * (sq + 4_f64).sqrt()) / 2.;
            let beta = theta * (1. - theta) / (sq + theta_new);
            for ((a, &x), &p) in delta.iter_mut().zip(&next).zip(gamma.iter()) {
                *a = x - p;
            }
            let restart = dot(&gradient, &delta) > 0.;
            for ((p, &x), &change) in y.iter_mut().zip(&next).zip(&delta) {
                *p = if restart { x } else { x + beta * change };
            }
            for (((a, &x), &v), r) in delta.iter_mut().zip(&next).zip(&product).zip(&self.rows) {
                *a = x - d * (v - r.rhs);
            }
            project(&mut delta, stage, count, mu)?;
            for (a, &x) in delta.iter_mut().zip(&next) {
                *a = (x - *a) * (1. / d);
            }
            let res = dot(&delta, &delta).sqrt();
            if !res.is_finite() {
                return None;
            }
            if res < residual {
                best.copy_from_slice(&next);
                residual = res;
            }
            steps += 1;
            if residual < tolerance {
                break;
            }
            l *= 0.9;
            theta = if restart { 1. } else { theta_new };
            gamma.copy_from_slice(&next);
        }
        gamma.copy_from_slice(&best);
        Some((steps, residual))
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn project(x: &mut [f64], mode: Mode, count: usize, mu: [f64; 3]) -> Option<()> {
    if !x.iter().all(|v| v.is_finite()) {
        return None;
    }
    let contact = Contact {
        friction: mu,
        ..Contact::default()
    };
    let (norm, tan) = x.split_at_mut(count);
    if mode == Mode::Normal {
        for n in norm {
            *n = n.max(0.);
        }
    } else {
        let (tan, moments) = tan.split_at_mut(count * 2);
        let spin = moments.as_chunks_mut::<3>().0;
        for (i, (n, t)) in norm.iter_mut().zip(tan.as_chunks_mut::<2>().0).enumerate() {
            let mut row = [*n, t[0], t[1], 0., 0., 0.];
            if let Some(torque) = spin.get(i) {
                row[3..].copy_from_slice(torque);
            }
            project_one(contact, mode, &mut row);
            *n = row[0];
            t.copy_from_slice(&row[1..3]);
            if let Some(torque) = spin.get_mut(i) {
                torque.copy_from_slice(&row[3..]);
            }
        }
    }
    x.iter().all(|v| v.is_finite()).then_some(())
}

impl Sliding {
    /// Step spheres and prescribed translating boxes transactionally. Uses
    /// the same limits as [Settings::step], with 0–1024 normal iterations
    /// in addition to 1–1024 sliding iterations. Native threads split PRIMS
    /// detection. Wasm iterates identical partitions without spawning threads.
    /// The matrix-free solve always reduces in canonical contact order.
    pub fn step(
        self,
        balls: &mut [Ball],
        walls: &mut [Wall],
        dt: f64,
        workers: usize,
    ) -> Option<Solution> {
        self.step_rotating(
            balls,
            walls,
            [Vec3::ZERO; 64].get(..walls.len())?,
            None,
            dt,
            workers,
        )
    }

    /// Like [Sliding::step] with constant world angular velocities about
    /// the translating wall centers. Pass one vector per wall. Each
    /// orientation advances by left multiplication after the contact solve.
    /// A resistance pass adds three rows per contact and 1–1024 APGD
    /// iterations after sliding, keeping the same initial normal stage.
    pub fn step_rotating(
        self,
        balls: &mut [Ball],
        walls: &mut [Wall],
        wall_spin: &[Vec3],
        resistance: Option<Resistance>,
        dt: f64,
        workers: usize,
    ) -> Option<Solution> {
        self.advance(
            balls,
            Boundaries {
                walls,
                spin: wall_spin,
                mobile: Vec::new(),
            },
            resistance,
            dt,
            workers,
        )
        .map(|(result, _)| result.solution)
    }

    fn advance(
        self,
        balls: &mut [Ball],
        support: Boundaries<'_>,
        resistance: Option<Resistance>,
        dt: f64,
        workers: usize,
    ) -> Option<(Assembly, Vec<Motion>)> {
        let walls = &*support.walls;
        let wall_spin = support.spin;
        let (mode, coefficients) = if let Some(r) = resistance {
            if !(1..=1024).contains(&r.iterations) {
                return None;
            }
            (Mode::Spinning, [self.friction, r.rolling, r.spinning])
        } else {
            (Mode::Sliding, [self.friction, 0., 0.])
        };
        let mu = coefficients.map(|x| f64::from(x as f32));
        let tolerance = self.tolerance * dt;
        if coefficients.iter().any(|&x| x < 0.)
            || !mu.iter().all(|x| x.is_finite())
            || wall_spin.len() != walls.len()
            || wall_spin
                .iter()
                .any(|v| !v.is_finite() || !(v.norm() * dt).is_finite())
            || !tolerance.is_finite()
            || self.tolerance < 0.
            || self.normal_iterations > 1024
            || balls.len() > 4096
            || (balls.is_empty() && support.mobile.is_empty())
            || walls.len() > 64
            || balls.iter().any(|s| !s.angular_velocity.is_finite())
            || walls.iter().any(|w| {
                !w.velocity.is_finite()
                    || !(w.shape.center + dt * w.velocity).is_finite()
                    || !w.orientation.is_finite()
                    || w.orientation.norm() < f64::MIN_POSITIVE
            })
        {
            return None;
        }
        let spheres: Vec<_> = balls.iter().map(|s| s.sphere).collect();
        let boxes: Vec<_> = walls.iter().map(|w| w.shape).collect();
        let orientations: Vec<_> = walls.iter().map(|w| w.orientation.normalized()).collect();
        let hits = self
            .settings
            .contacts(&spheres, &boxes, &orientations, dt, workers)?;
        let mut box_hits = if support.mobile.len() > 1 {
            manifold::detect(&boxes, &orientations, 2. * self.settings.envelope, workers)?
        } else {
            Vec::new()
        };
        let n = hits.len() + box_hits.len();
        if n > 65_536 {
            return None;
        }
        let batch = ContactBatch::new(
            mode,
            hits.iter()
                .map(|h| h.gap)
                .chain(box_hits.iter().map(|h| h.gap))
                .map(|depth| Contact {
                    depth,
                    ..Contact::default()
                })
                .collect(),
            dt,
            0.,
            self.settings.recovery_speed,
        )?;
        let free: Vec<_> = balls
            .iter()
            .map(|b| Motion {
                linear: b.sphere.velocity + self.settings.gravity * dt,
                angular: b.angular_velocity,
            })
            .chain(walls.iter().zip(wall_spin).map(|(w, &angular)| Motion {
                linear: w.velocity,
                angular,
            }))
            .collect();
        let mut sys = System::new(balls, &support, mode, &hits, &box_hits, &free, batch.bias())?;
        let mut gamma = vec![0.; mode.width() * n];
        let mut result = Solution {
            hits: Vec::with_capacity(n),
            iterations: [0, 0],
            spinning_iterations: 0,
            residual: 0.,
        };
        if n > 0 {
            if self.normal_iterations > 0 {
                result.iterations[0] = sys
                    .solve(
                        &mut gamma,
                        Mode::Normal,
                        mu,
                        self.normal_iterations,
                        tolerance,
                    )?
                    .0;
            }
            (result.iterations[1], result.residual) = sys.solve(
                &mut gamma,
                Mode::Sliding,
                mu,
                self.settings.iterations,
                tolerance,
            )?;
            if let Some(r) = resistance {
                (result.spinning_iterations, result.residual) =
                    sys.solve(&mut gamma, Mode::Spinning, mu, r.iterations, tolerance)?;
            }
            sys.correct(&gamma);
            for i in 0..n {
                let normal = sys.rows[i].axis;
                let u = n + 2 * i;
                let impulse = normal * gamma[i]
                    + sys.rows[u].axis * gamma[u]
                    + sys.rows[u + 1].axis * gamma[u + 1];
                let angular_impulse = if resistance.is_some() {
                    let at = 3 * (n + i);
                    gamma[at] * normal
                        + gamma[at + 1] * sys.rows[u].axis
                        + gamma[at + 2] * sys.rows[u + 1].axis
                } else {
                    Vec3::ZERO
                };
                if !impulse.is_finite() || !angular_impulse.is_finite() {
                    return None;
                }
                if let Some(&contact) = hits.get(i) {
                    result.hits.push(SlidingHit {
                        contact: Hit {
                            impulse: gamma[i],
                            ..contact
                        },
                        impulse,
                        angular_impulse,
                    });
                } else {
                    let hit = &mut box_hits[i - hits.len()];
                    hit.normal_impulse = gamma[i];
                    hit.impulse = impulse;
                    hit.angular_impulse = angular_impulse;
                }
            }
        }
        let mut next = balls.to_vec();
        for ((b, v), dv) in next.iter_mut().zip(&free).zip(&sys.delta) {
            b.angular_velocity = v.angular + dv.angular;
            b.sphere.velocity = v.linear + dv.linear;
            b.sphere.position += b.sphere.velocity * dt;
            if !b.angular_velocity.is_finite()
                || !b.sphere.velocity.is_finite()
                || !b.sphere.position.is_finite()
            {
                return None;
            }
        }
        let mut motions = Vec::with_capacity(walls.len());
        for (k, wall) in walls.iter().enumerate() {
            let dv = sys.delta[balls.len() + k];
            let motion = Motion {
                linear: wall.velocity + dv.linear,
                angular: wall_spin[k] + dv.angular,
            };
            if !motion.linear.is_finite()
                || !(wall.shape.center + dt * motion.linear).is_finite()
                || !motion.angular.is_finite()
                || !(motion.angular.norm() * dt).is_finite()
            {
                return None;
            }
            motions.push(motion);
        }
        balls.copy_from_slice(&next);
        for (wall, motion) in support.walls.iter_mut().zip(&motions) {
            wall.velocity = motion.linear;
            let omega = motion.angular;
            wall.shape.center += wall.velocity * dt;
            if omega != Vec3::ZERO {
                let increment = Quat::from_axis_angle(omega, omega.norm() * dt);
                wall.orientation = (increment * wall.orientation.normalized()).normalized();
            }
        }
        Some((
            Assembly {
                solution: result,
                box_hits,
            },
            motions,
        ))
    }
}
