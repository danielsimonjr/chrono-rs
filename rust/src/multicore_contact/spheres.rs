// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Frictionless spheres and static axis-aligned boxes. Discrete PRIMS tests
//! and a cold, fixed-budget ChSolverMulticoreJacobi normal solve. No spin,
//! damping, restitution, adhesion, compliance, or continuous collision.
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
    let (sphere, partner) = pair;
    let s = balls[sphere];
    let (delta, r) = match partner {
        Partner::Box(i) => {
            let b = walls[i];
            let d = s.position - b.center;
            let d = rotations.get(i).map_or(d, |q| q.conjugate().rotate(d));
            let h = b.half;
            let snapped = Vec3::new(
                d.x.clamp(-h.x, h.x),
                d.y.clamp(-h.y, h.y),
                d.z.clamp(-h.z, h.z),
            );
            (d - snapped, s.radius)
        }
        Partner::Sphere(i) => (s.position - balls[i].position, s.radius + balls[i].radius),
    };
    // ChNarrowphasePRIMS leaves centers inside boxes and coincident
    // centers unresolved. The box test uses a float literal upstream.
    let d2 = delta.norm_squared();
    if d2 >= (r + padding) * (r + padding)
        || match partner {
            Partner::Box(_) => d2 <= f64::from(1e-12_f32),
            Partner::Sphere(_) => d2 < 1e-12,
        }
    {
        return None;
    }
    let distance = d2.sqrt();
    Some(Hit {
        sphere,
        partner,
        normal: match partner {
            Partner::Box(i) if !rotations.is_empty() => rotations[i].rotate(delta / distance),
            _ => delta / distance,
        },
        gap: distance - r,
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
        let mut correction = vec![Vec3::ZERO; balls.len()];
        let mut solve = Vec::with_capacity(hits.len());
        for (c, &bias) in hits.iter().zip(batch.bias()) {
            let mut inv = balls[c.sphere].mass.recip();
            let mut v = free[c.sphere];
            if let Partner::Sphere(j) = c.partner {
                inv += balls[j].mass.recip();
                v -= free[j];
            }
            let diagonal = inv * c.normal.norm_squared();
            if !diagonal.is_finite() || !diagonal.recip().is_finite() {
                return None;
            }
            solve.push((diagonal.recip(), c.normal.dot(v) + bias));
        }
        // Matrix-free Nγ = Dᵀ(M⁻¹Dγ). Each iteration uses only the
        // preceding correction until every projected impulse is ready.
        if !hits.is_empty() {
            for _ in 0..self.iterations {
                for (c, &(inverse, rhs)) in hits.iter_mut().zip(&solve) {
                    let mut dv = correction[c.sphere];
                    if let Partner::Sphere(j) = c.partner {
                        dv -= correction[j];
                    }
                    let trial = c.impulse - 0.2 * (inverse * (c.normal.dot(dv) + rhs));
                    if !trial.is_finite() {
                        return None;
                    }
                    c.impulse = trial.max(0.);
                }
                correction.fill(Vec3::ZERO);
                for c in &hits {
                    let p = c.normal * c.impulse;
                    correction[c.sphere] += p / balls[c.sphere].mass;
                    if let Partner::Sphere(j) = c.partner {
                        correction[j] -= p / balls[j].mass;
                    }
                }
            }
        }
        let mut next = balls.to_vec();
        for ((s, v), dv) in next.iter_mut().zip(free).zip(correction) {
            s.velocity = v + dv;
            s.position += s.velocity * dt;
            if !s.velocity.is_finite() || !s.position.is_finite() {
                return None;
            }
        }
        balls.copy_from_slice(&next);
        Some(hits)
    }
}
