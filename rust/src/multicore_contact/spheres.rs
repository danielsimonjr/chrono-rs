// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Frictionless spheres and static axis-aligned boxes. Discrete PRIMS tests
//! and a cold, fixed-budget ChSolverMulticoreJacobi normal solve through
//! [`super::solver::SchurProblem`], which forms the rows of N = D^T M^-1 D
//! one at a time instead of storing N. The work of the solve is bounded by
//! [`super::solver::MAX_ROW_WORK`]: n contacts on one sphere cost about
//! 4 n² operations per iteration (three products and one scan per entry of
//! the dense row), so 1,500 contacts take up to about 470 iterations; a
//! step above that returns `None`. No spin,
//! damping, restitution, adhesion, compliance, or continuous collision.
use super::settings::{SolverSettings, SolverType};
use super::solver::SchurProblem;
use super::{Contact, ContactBatch, Mode};
use crate::math::{Quat, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    pub position: Vec3,
    pub velocity: Vec3,
    pub radius: f64,
    pub mass: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedBox {
    pub center: Vec3,
    pub half: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Partner {
    Box(usize),
    Sphere(usize),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub sphere: usize,
    pub partner: Partner,
    /// Pre-step unit direction from the partner toward the sphere.
    pub normal: Vec3,
    /// Signed pre-step separation, excluding collision envelopes.
    pub gap: f64,
    /// Normal impulse applied to the sphere along the normal.
    pub impulse: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Settings {
    pub gravity: Vec3,
    /// Narrow phase adds two envelopes to the distance cutoff.
    pub envelope: f64,
    pub recovery_speed: f64,
    pub iterations: usize,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0., 0., -9.81),
            envelope: 0.01,
            recovery_speed: 10000.,
            iterations: 64,
        }
    }
}

type Pair = (usize, Partner);

fn candidates(
    balls: &[Sphere],
    walls: &[FixedBox],
    rotations: &[Quat],
    padding: f64,
) -> Option<Vec<Pair>> {
    let mut events = Vec::with_capacity(balls.len());
    let mut pairs = Vec::new();
    for b in walls {
        if !b.center.is_finite()
            || !b.half.is_finite()
            || b.half.x <= 0.
            || b.half.y <= 0.
            || b.half.z <= 0.
        {
            return None;
        }
    }
    for (i, s) in balls.iter().enumerate() {
        if !s.position.is_finite()
            || !s.velocity.is_finite()
            || s.mass <= 0.
            || !s.mass.is_finite()
            || !s.mass.recip().is_finite()
            || s.radius <= 0.
            || !s.radius.is_finite()
        {
            return None;
        }
        let r = s.radius + padding;
        if !(4. * r * r).is_finite() {
            return None;
        }
        events.push((s.position.x - s.radius, i));
        for (k, b) in walls.iter().enumerate() {
            let delta = s.position - b.center;
            let delta = rotations
                .get(k)
                .map_or(delta, |q| q.conjugate().rotate(delta));
            if delta.x.abs() <= r + b.half.x
                && delta.y.abs() <= r + b.half.y
                && delta.z.abs() <= r + b.half.z
            {
                pairs.push((i, Partner::Box(k)));
            }
        }
    }
    // Sweep in X and cull in Y,Z. Keep reductions independent of spatial
    // order, batch size and worker scheduling.
    events.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    for (k, &(_, i)) in events.iter().enumerate() {
        let a = balls[i];
        for &(left, j) in &events[k + 1..] {
            if left > a.position.x + a.radius + padding {
                break;
            }
            let b = balls[j];
            let delta = a.position - b.position;
            let r = a.radius + b.radius + padding;
            if delta.y.abs() <= r && delta.z.abs() <= r {
                if pairs.len() >= 262_144 {
                    return None;
                }
                pairs.push((i.max(j), Partner::Sphere(i.min(j))));
            }
        }
    }
    pairs.sort_unstable();
    Some(pairs)
}

fn detect(
    pair: Pair,
    balls: &[Sphere],
    walls: &[FixedBox],
    rotations: &[Quat],
    padding: f64,
) -> Option<Hit> {
    use crate::collision::prims::{box_sphere, sphere_sphere, DEFAULT_EDGE_RADIUS};
    let (sphere, partner) = pair;
    let s = balls[sphere];
    // ChNarrowphasePRIMS with the partner first: centers inside boxes and
    // coincident centers have no contact.
    let c = match partner {
        Partner::Box(i) => {
            let b = walls[i];
            let q = rotations.get(i).copied().unwrap_or(Quat::IDENTITY);
            box_sphere(
                b.center,
                q,
                b.half,
                s.position,
                s.radius,
                padding,
                DEFAULT_EDGE_RADIUS,
            )?
        }
        Partner::Sphere(i) => sphere_sphere(
            balls[i].position,
            balls[i].radius,
            s.position,
            s.radius,
            padding,
        )?,
    };
    Some(Hit {
        sphere,
        partner,
        normal: c.normal,
        gap: c.depth,
        impulse: 0.,
    })
}

fn assemble(
    pairs: &[Pair],
    balls: &[Sphere],
    walls: &[FixedBox],
    rotations: &[Quat],
    padding: f64,
    workers: usize,
) -> Option<Vec<Hit>> {
    let mut rows = vec![None; pairs.len()];
    partition(&mut rows, workers, |i| {
        detect(pairs[i], balls, walls, rotations, padding)
    })?;
    let hits: Vec<_> = rows.into_iter().flatten().collect();
    (hits.len() <= 65_536).then_some(hits)
}

// Stable output order across worker counts, with the same partition
// boundaries in the single-threaded Wasm build.
pub(super) fn partition<T: Send>(
    rows: &mut [T],
    workers: usize,
    compute: impl Fn(usize) -> T + Sync,
) -> Option<()> {
    let len = rows.len();
    if len == 0 {
        return Some(());
    }
    let workers = len.min(workers);
    let run = |start: usize, out: &mut [T]| {
        for (i, cell) in out.iter_mut().enumerate() {
            *cell = compute(start + i);
        }
    };
    let boundary = |k: usize| len * k / workers;
    #[cfg(not(target_family = "wasm"))]
    std::thread::scope(|scope| {
        let mut tail = rows;
        for k in 1..workers {
            let start = boundary(k - 1);
            let (out, rest) = tail.split_at_mut(boundary(k) - start);
            std::thread::Builder::new()
                .spawn_scoped(scope, move || run(start, out))
                .ok()?;
            tail = rest;
        }
        run(boundary(workers - 1), tail);
        Some(())
    })?;
    #[cfg(target_family = "wasm")]
    for k in 0..workers {
        run(boundary(k), &mut rows[boundary(k)..boundary(k + 1)]);
    }
    Some(())
}

impl Settings {
    // Sliding APGD shares the same sweep, PRIMS tests and canonical
    // partition order. An empty rotation slice means axis-aligned walls.
    pub(super) fn contacts(
        self,
        balls: &[Sphere],
        walls: &[FixedBox],
        rotations: &[Quat],
        dt: f64,
        workers: usize,
    ) -> Option<Vec<Hit>> {
        if !dt.is_finite()
            || dt <= 0.
            || !self.recovery_speed.is_finite()
            || balls.len() > 4096
            || walls.len() > 64
            || !(1..=8).contains(&workers)
            || !(1..=1024).contains(&self.iterations)
            || self.envelope < 0.
            || !(2. * self.envelope).is_finite()
            || (!rotations.is_empty() && rotations.len() != walls.len())
            || !self.gravity.is_finite()
        {
            return None;
        }
        let padding = 2. * self.envelope;
        let pairs = candidates(balls, walls, rotations, padding)?;
        assemble(&pairs, balls, walls, rotations, padding, workers)
    }

    /// Advance up to 4096 spheres in place, returning contacts in sphere,
    /// then box / lower sphere index order. Up to 64 boxes, 262144 candidates,
    /// 65536 contacts, 1024 iterations and 1–8 contact assembly workers.
    /// Wasm runs the same partitions serially. Any error leaves input intact.
    /// Contacts are sampled at the beginning of the step. Choose a small
    /// enough dt to avoid tunneling and check convergence for dense packs.
    pub fn step(
        self,
        balls: &mut [Sphere],
        walls: &[FixedBox],
        dt: f64,
        workers: usize,
    ) -> Option<Vec<Hit>> {
        if balls.is_empty() {
            return None;
        }
        let mut hits = self.contacts(balls, walls, &[], dt, workers)?;
        let contacts = hits
            .iter()
            .map(|h| Contact {
                depth: h.gap,
                ..Default::default()
            })
            .collect();
        let batch = ContactBatch::new(Mode::Normal, contacts, dt, 0., self.recovery_speed)?;
        let free: Vec<_> = balls
            .iter()
            .map(|s| s.velocity + self.gravity * dt)
            .collect();
        // One row per contact: +n on the sphere, -n on a partner sphere
        // (boxes are fixed), three linear unknowns per sphere.
        let mut d_t = Vec::with_capacity(6 * hits.len());
        let mut columns: Vec<Vec<(usize, f64)>> = vec![Vec::new(); 3 * balls.len()];
        for (k, c) in hits.iter().enumerate() {
            let mut row = vec![(c.sphere, 1.)];
            if let Partner::Sphere(j) = c.partner {
                row.push((j, -1.));
            }
            row.sort_by_key(|e| e.0);
            for (b, sign) in row {
                for (a, n) in [c.normal.x, c.normal.y, c.normal.z].into_iter().enumerate() {
                    d_t.push((k, 3 * b + a, sign * n));
                    columns[3 * b + a].push((k, sign * n * balls[b].mass.recip()));
                }
            }
        }
        let m_inv_d: Vec<_> = columns
            .iter()
            .enumerate()
            .flat_map(|(d, col)| col.iter().map(move |&(k, v)| (d, k, v)))
            .collect();
        let none = vec![[0.; 4]; hits.len()];
        let problem = SchurProblem::new(
            Mode::Normal,
            &none,
            3 * balls.len(),
            &d_t,
            &m_inv_d,
            &vec![0.; hits.len()],
        )?;
        let v_free: Vec<f64> = free.iter().flat_map(|v| [v.x, v.y, v.z]).collect();
        let r = problem.rhs(batch.bias(), &v_free)?;
        let mut gamma = vec![0.; hits.len()];
        // A fixed budget: the residual never falls below a zero tolerance.
        let settings = SolverSettings {
            tol_speed: 0.,
            ..SolverSettings::default()
        };
        problem.solve(
            SolverType::Jacobi,
            Mode::Normal,
            self.iterations,
            &r,
            &mut gamma,
            &settings,
        )?;
        let velocity = problem.velocity(&v_free, &gamma)?;
        for (c, &g) in hits.iter_mut().zip(&gamma) {
            c.impulse = g;
        }
        let mut next = balls.to_vec();
        for (s, v) in next.iter_mut().zip(velocity.as_chunks::<3>().0) {
            s.velocity = Vec3::new(v[0], v[1], v[2]);
            s.position += s.velocity * dt;
            if !s.velocity.is_finite() || !s.position.is_finite() {
                return None;
            }
        }
        balls.copy_from_slice(&next);
        Some(hits)
    }
}
