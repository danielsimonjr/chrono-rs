// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! A cold ChSystemMulticoreNSC step for homogeneous solid spheres and
//! oriented, translating boxes. Uses ChSolverMulticoreAPGD's projected
//! residual, restart and backtracking. All vector quantities are world
//! coordinates. Spheres have isotropic inertia, so no orientation state is
//! needed to evolve angular momentum. No adhesion, compliance, rolling
//! resistance, restitution or continuous collision detection.

use super::spheres::{FixedBox, Hit, Partner, Settings, Sphere};
use super::{project_one, Contact, ContactBatch, Mode};
use crate::math::{Quat, Vec3};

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
}

#[derive(Debug, PartialEq)]
pub struct Solution {
    pub hits: Vec<SlidingHit>,
    /// Actual APGD trials accepted during the normal and sliding stages.
    pub iterations: [usize; 2],
    /// Best projected residual in the sliding stage. Zero for free flight.
    pub residual: f64,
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
    sphere: usize,
    partner: Partner,
    axis: Vec3,
    // The impulse on the partner and its local surface offset both
    // reverse sign, so the two angular columns have the same sign.
    spin: Vec3,
    other_spin: Vec3,
    rhs: f64,
}

impl Row {
    fn velocity(&self, v: &[Motion]) -> f64 {
        let a = v[self.sphere];
        let mut rate = self.axis.dot(a.linear) + self.spin.dot(a.angular);
        if let Partner::Sphere(k) = self.partner {
            let b = v[k];
            rate += self.other_spin.dot(b.angular) - self.axis.dot(b.linear);
        }
        rate
    }
}

struct System {
    inverse: Vec<(f64, f64)>,
    rows: Vec<Row>,
    delta: Vec<Motion>,
}

impl System {
    fn new(
        balls: &[Ball],
        walls: &[Wall],
        hits: &[Hit],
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
        let mut rows = Vec::with_capacity(hits.len() * 3);
        let mut tangent = Vec::with_capacity(hits.len() * 2);
        for (hit, &offset) in hits.iter().zip(bias) {
            let Hit {
                sphere,
                partner,
                normal,
                ..
            } = *hit;
            // ChConstraintUtils::Orthogonalize, including its near-Y fallback.
            let mut w = normal.cross(Vec3::Y);
            if w.norm_squared().sqrt() < 0.0001 {
                w = normal.cross(Vec3::X);
            }
            let w = w / w.norm_squared().sqrt();
            let row = |axis: Vec3, bias: f64| {
                let torque = axis.cross(normal);
                let mut row = Row {
                    sphere,
                    partner,
                    axis,
                    spin: torque * balls[sphere].sphere.radius,
                    other_spin: Vec3::ZERO,
                    rhs: -bias,
                };
                match partner {
                    Partner::Box(j) => row.rhs += axis.dot(walls[j].velocity),
                    Partner::Sphere(j) => row.other_spin = torque * balls[j].sphere.radius,
                }
                row.rhs -= row.velocity(free);
                row
            };
            rows.push(row(normal, offset));
            tangent.push(row(w.cross(normal), 0.));
            tangent.push(row(w, 0.));
        }
        rows.append(&mut tangent);
        if !rows.iter().all(|r| r.rhs.is_finite()) {
            return None;
        }
        Some(Self {
            inverse,
            rows,
            delta: vec![Motion::default(); balls.len()],
        })
    }

    // M^-1 Dγ in the same packed row order for any worker partition.
    fn correct(&mut self, gamma: &[f64]) {
        self.delta.fill(Motion::default());
        for (row, &amount) in self.rows.iter().zip(gamma) {
            let i = row.sphere;
            let (m, j) = self.inverse[i];
            self.delta[i].linear += row.axis * (m * amount);
            self.delta[i].angular += row.spin * (j * amount);
            if let Partner::Sphere(k) = row.partner {
                let (m, j) = self.inverse[k];
                self.delta[k].linear -= row.axis * (m * amount);
                self.delta[k].angular += row.other_spin * (j * amount);
            }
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
        mu: f64,
        max: usize,
        tolerance: f64,
    ) -> Option<(usize, f64)> {
        // Normal pass uses only the first n rows, but the upstream projected
        // residual uses the full constraint count for *both* stages.
        let count = self.rows.len() / 3;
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

fn project(x: &mut [f64], mode: Mode, count: usize, mu: f64) -> Option<()> {
    if !x.iter().all(|v| v.is_finite()) {
        return None;
    }
    let contact = Contact {
        friction: [mu, 0., 0.],
        ..Contact::default()
    };
    let (norm, tan) = x.split_at_mut(count);
    if mode == Mode::Normal {
        for n in norm {
            *n = n.max(0.);
        }
    } else {
        for (n, t) in norm.iter_mut().zip(tan.as_chunks_mut::<2>().0) {
            let mut row = [*n, t[0], t[1], 0., 0., 0.];
            project_one(contact, mode, &mut row);
            *n = row[0];
            t.copy_from_slice(&row[1..3]);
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
        let mu = f64::from(self.friction as f32);
        let tolerance = self.tolerance * dt;
        if self.friction < 0.
            || !mu.is_finite()
            || !tolerance.is_finite()
            || self.tolerance < 0.
            || self.normal_iterations > 1024
            || !(1..=4096).contains(&balls.len())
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
        let batch = ContactBatch::new(
            Mode::Sliding,
            hits.iter()
                .map(|h| Contact {
                    depth: h.gap,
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
            .collect();
        let mut sys = System::new(balls, walls, &hits, &free, batch.bias())?;
        let n = hits.len();
        let mut gamma = vec![0.; 3 * n];
        let mut result = Solution {
            hits: Vec::with_capacity(n),
            iterations: [0, 0],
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
            sys.correct(&gamma);
            for (i, mut contact) in hits.into_iter().enumerate() {
                contact.impulse = gamma[i];
                let u = n + 2 * i;
                let impulse = contact.normal * gamma[i]
                    + sys.rows[u].axis * gamma[u]
                    + sys.rows[u + 1].axis * gamma[u + 1];
                if !impulse.is_finite() {
                    return None;
                }
                result.hits.push(SlidingHit { contact, impulse });
            }
        }
        let mut next = balls.to_vec();
        for ((b, v), dv) in next.iter_mut().zip(free).zip(sys.delta) {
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
        balls.copy_from_slice(&next);
        for wall in walls {
            wall.shape.center += wall.velocity * dt;
        }
        Some(result)
    }
}
