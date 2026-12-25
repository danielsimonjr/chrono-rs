// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! Rigid NSC projections and constraint terms from Chrono::Multicore
//! ChConstraintRigidRigid.cpp and ChConstraintUtils.cpp (Hammad Mazhar).
//! The impulse vector starts with all N normals, then N pairs (U,V) where
//! present, then N torque triples (spin, roll-U, roll-V) where present.

pub mod constraint_utils;
pub mod constraints;
pub mod contacts;
pub mod export;
pub mod fluid_kernels;
pub mod force_network;
pub mod links;
pub mod loads;
pub mod particles;
pub mod settings;
pub mod shafts;
pub mod smc;
pub mod solver;
pub mod spheres;
pub mod step_timers;
pub mod system;
pub mod timers;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Normal,
    Sliding,
    Spinning,
}

impl Mode {
    pub fn width(self) -> usize {
        match self {
            Self::Normal => 1,
            Self::Sliding => 3,
            Self::Spinning => 6,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Contact {
    /// Signed separation, negative on penetration.
    pub depth: f64,
    pub cohesion: f64,
    /// Sliding, rolling, spinning.
    pub friction: [f64; 3],
    /// Normal, sliding, rolling, spinning.
    pub compliance: [f64; 4],
}

/// One rigid-contact block. Inputs are mixed contact properties, not body
/// properties. The batch retains its configuration across solver stages.
#[derive(Clone, Debug)]
pub struct ContactBatch {
    mode: Mode,
    contacts: Vec<Contact>,
    bias: Vec<f64>,
    diagonal: Vec<f64>,
}

impl ContactBatch {
    /// Compute Chrono's b and E. Positive alpha replaces dt by dt + alpha
    /// for the bias and bypasses the recovery clamp. A negative recovery
    /// speed disables the clamp even with zero alpha.
    pub fn new(
        mode: Mode,
        contacts: Vec<Contact>,
        dt: f64,
        alpha: f64,
        recovery_speed: f64,
    ) -> Option<Self> {
        if !dt.is_finite()
            || dt <= 0.
            || alpha < 0.
            || !(dt + alpha).is_finite()
            || !recovery_speed.is_finite()
        {
            return None;
        }
        let inv = 1. / dt;
        let adjusted = 1. / (dt + alpha);
        let scale = inv * adjusted;
        if !scale.is_finite() {
            return None;
        }
        let n = contacts.len();
        let len = mode.width().checked_mul(n)?;
        let mut bias = vec![0.; len];
        let mut diagonal = vec![0.; len];
        for (i, c) in contacts.iter().enumerate() {
            if !c.depth.is_finite()
                || !c.cohesion.is_finite()
                || c.cohesion < 0.
                || c.friction
                    .iter()
                    .any(|&mu| mu < 0. || !(mu * mu).is_finite())
                || c.compliance.iter().any(|&k| k < 0. || !k.is_finite())
            {
                return None;
            }
            bias[i] = if alpha > 0. {
                adjusted * c.depth
            } else if recovery_speed < 0. {
                inv * c.depth
            } else {
                (inv * c.depth).max(-recovery_speed)
            };
            let [normal, slide, roll, spin] = c.compliance;
            diagonal[i] = scale * normal;
            // Build_E uses mutually exclusive branches. The spinning
            // layout leaves the two sliding entries at their initial zero.
            match mode {
                Mode::Normal => (),
                Mode::Sliding => diagonal[n + 2 * i..][..2].fill(scale * slide),
                Mode::Spinning => diagonal[3 * n + 3 * i..][..3].copy_from_slice(&[
                    scale * spin,
                    scale * roll,
                    scale * roll,
                ]),
            }
        }
        if !bias.iter().chain(&diagonal).all(|v| v.is_finite()) {
            return None;
        }
        Some(Self {
            mode,
            contacts,
            bias,
            diagonal,
        })
    }

    pub fn bias(&self) -> &[f64] {
        &self.bias
    }
    pub fn diagonal(&self) -> &[f64] {
        &self.diagonal
    }

    /// Project a full packed impulse vector at a stage no wider than the
    /// configured layout. Normal projection clears all other components,
    /// whereas sliding preserves torque guesses. Use 1 to 8 native workers
    /// (including this thread), or 1 on Wasm. No cross-contact reductions.
    pub fn project(&self, stage: Mode, gamma: &[f64], workers: usize) -> Option<Vec<f64>> {
        if !(1..=8).contains(&workers)
            || (cfg!(target_family = "wasm") && workers != 1)
            || stage.width() > self.mode.width()
            || gamma.len() != self.bias.len()
            || !gamma.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let n = self.contacts.len();
        let mut projected = vec![[0.; 6]; n];
        let run = |start: usize, block: &mut [[f64; 6]]| {
            for (offset, row) in block.iter_mut().enumerate() {
                let i = start + offset;
                row[0] = gamma[i];
                if stage != Mode::Normal {
                    row[1..3].copy_from_slice(&gamma[n + 2 * i..][..2]);
                    if self.mode == Mode::Spinning {
                        row[3..].copy_from_slice(&gamma[3 * n + 3 * i..][..3]);
                    }
                }
                project_one(self.contacts[i], stage, row);
            }
        };
        #[cfg(not(target_family = "wasm"))]
        if workers > 1 && n > 1 {
            // Divide evenly, including the remainder. On resource failure
            // finish all already-started threads before returning None.
            std::thread::scope(|scope| {
                let workers = workers.min(n);
                let mut tail = projected.as_mut_slice();
                let mut start = 0;
                for k in 1..workers {
                    let width = (n - start) / (workers + 1 - k);
                    let (block, rest) = tail.split_at_mut(width);
                    std::thread::Builder::new()
                        .spawn_scoped(scope, move || run(start, block))
                        .ok()?;
                    start += width;
                    tail = rest;
                }
                run(start, tail);
                Some(())
            })?;
        } else {
            run(0, &mut projected);
        }
        #[cfg(target_family = "wasm")]
        run(0, &mut projected);

        let mut out = vec![0.; gamma.len()];
        for (i, row) in projected.iter().enumerate() {
            out[i] = row[0];
            if self.mode != Mode::Normal {
                out[n + 2 * i..][..2].copy_from_slice(&row[1..3]);
            }
            if self.mode == Mode::Spinning {
                out[3 * n + 3 * i..][..3].copy_from_slice(&row[3..]);
            }
        }
        out.iter().all(|v| v.is_finite()).then_some(out)
    }
}

fn project_one(c: Contact, stage: Mode, row: &mut [f64; 6]) {
    let (normal, rest) = row.split_first_mut().unwrap();
    let [slide, roll, spin] = c.friction;
    if stage == Mode::Normal || slide == 0. {
        // Keep the incoming sign on equality, including +0 at zero
        // cohesion. f64::max can choose either zero across toolchains.
        if *normal < -c.cohesion {
            *normal = -c.cohesion;
        }
        rest[..2].fill(0.);
    } else {
        *normal += c.cohesion;
        if !normal.is_finite() {
            return;
        }
        cone(*normal, normal, &mut rest[..2], slide);
        *normal -= c.cohesion;
    }
    if stage != Mode::Spinning || !normal.is_finite() {
        return;
    }
    // Both torque projections read the same post-sliding normal. Rolling
    // may overwrite the normal produced by spinning, but not its torque.
    let original = *normal;
    if spin != 0. {
        cone(original, normal, &mut rest[2..3], spin);
    }
    if roll == 0. {
        rest[3..].fill(0.);
        if original < 0. {
            *normal = 0.;
        }
    } else {
        cone(original, normal, &mut rest[3..], roll);
    }
}

// Generalized rigid cone. Inside the cone preserve any earlier projection
// of the shared normal. The apex cutoff applies only after this inside test.
fn cone(original: f64, normal: &mut f64, tangent: &mut [f64], mu: f64) {
    let magnitude = if tangent.len() == 1 {
        tangent[0].abs()
    } else {
        (tangent[0] * tangent[0] + tangent[1] * tangent[1]).sqrt()
    };
    if magnitude < mu * original {
        return;
    }
    if magnitude < -(1. / mu) * original || original.abs() < 1e-14 {
        *normal = 0.;
        tangent.fill(0.);
        return;
    }
    *normal = (magnitude * mu + original) / (mu * mu + 1.);
    let scale = *normal * mu / magnitude;
    for x in tangent {
        *x *= scale;
    }
}
