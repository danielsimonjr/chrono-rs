//! Planar full-order counterpart to the Chrono slewing beam benchmark.
//!
//! Each node carries two translations and one continuous rotation. Element
//! forces use the current chord frame, as in ChElementBeamEuler. The hub is
//! prescribed and the remaining equations use HHT with alpha = 0 (Newmark
//! average acceleration). This is a free-tip, uniform cantilever in zero
//! gravity, with no centrifugal load approximation or modal truncation.
use std::f64::consts::TAU;

/// Uniform planar Euler beam attached to a rotating hub. SI units.
#[derive(Clone, Copy, Debug)]
pub struct SlewingBeam {
    pub length: f64,
    pub elements: usize,
    pub axial_rigidity: f64,
    pub bending_rigidity: f64,
    pub mass_per_length: f64,
    /// Distributed polar inertia about the out-of-plane axis.
    pub inertia_per_length: f64,
    /// Stiffness-proportional Rayleigh coefficient, in seconds.
    pub damping: f64,
    pub hub_inertia: f64,
    pub spinup: f64,
    /// Signed angular velocity after spin-up, in rad/s.
    pub speed: f64,
}

/// Defaults from utest_MOD_slewing_beam, including its artificial Jzz.
impl Default for SlewingBeam {
    fn default() -> Self {
        Self {
            length: 8.,
            elements: 40,
            axial_rigidity: 5.03e6,
            bending_rigidity: 566.6,
            mass_per_length: 0.2019,
            inertia_per_length: 0.2019 / 500.,
            damping: 0.005,
            hub_inertia: 40. * 5. / 12.,
            spinup: 15.,
            speed: 1.,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub time: f64,
    pub hub_angle: f64,
    /// Tip displacement and rotation relative to the moving hub.
    pub axial: f64,
    pub transverse: f64,
    pub rotation: f64,
    /// Motor torque required to drive the hub and beam, in N·m.
    pub torque: f64,
}

// The Newton tangent couples neighboring triples only. Store the eleven
// diagonals explicitly. Reject singular or non-finite steps.
type Band = [f64; 11];
fn solve(k: &mut [Band], rhs: &mut [f64]) -> Option<f64> {
    let n = k.len();
    for i in 0..n {
        let pivot = k[i][5];
        if !pivot.is_finite() || pivot <= 0. {
            return None;
        }
        for j in i + 1..(i + 6).min(n) {
            let factor = k[j][5 + i - j] / pivot;
            for col in i + 1..(i + 6).min(n) {
                k[j][5 + col - j] -= factor * k[i][5 + col - i];
            }
            rhs[j] -= factor * rhs[i];
        }
    }
    let mut peak = 0_f64;
    for i in (0..n).rev() {
        let mut v = rhs[i];
        for (j, x) in rhs[i + 1..(i + 6).min(n)].iter().enumerate() {
            v -= k[i][6 + j] * x;
        }
        rhs[i] = v / k[i][5];
        if !rhs[i].is_finite() {
            return None;
        }
        peak = peak.max(rhs[i].abs());
    }
    Some(peak)
}

struct Element {
    length: f64,
    axial: f64,
    bending: f64,
    damping: f64,
}

// A force and its derivative w.r.t. the six end velocities, including
// rotation of the chord frame. Holding the Newmark history fixed gives
// delta(position) = h/2 * delta(velocity).
impl Element {
    fn forces(&self, q: &[f64], v: &[f64], half: f64) -> Option<([f64; 6], [[f64; 6]; 6])> {
        let dx = q[3] - q[0];
        let dy = q[4] - q[1];
        let length = crate::math::hypot(dx, dy);
        if !length.is_finite() || length <= self.length * 1e-10 {
            return None;
        }
        let (c, s) = (dx / length, dy / length);
        let angle = dy.atan2(dx);
        let (vx, vy) = (v[3] - v[0], v[4] - v[1]);
        let (u, w) = (vx * c + vy * s, vy * c - vx * s);
        let beta = self.damping;
        let wrap = |x: f64| x - TAU * (x / TAU).round();
        let a = wrap(q[2] - angle) + beta * (v[2] - w / self.length);
        let b = wrap(q[5] - angle) + beta * (v[5] - w / self.length);
        let moments = |a: f64, b: f64| {
            (
                (4. * a + 2. * b) * self.bending,
                (2. * a + 4. * b) * self.bending,
            )
        };
        let (ma, mb) = moments(a, b);
        let tension = self.axial * (length - self.length + beta * u);
        let shear = (ma + mb) / self.length;
        let pair = |x: f64, y: f64, ma: f64, mb: f64| {
            let fx = c * x - s * y;
            let fy = s * x + c * y;
            [fx, fy, -ma, -fx, -fy, -mb]
        };
        let f = pair(tension, -shear, ma, mb);
        let mut tangent = [[0.; 6]; 6];
        for (j, column) in tangent.iter_mut().enumerate() {
            let sign = if j < 3 { -1. } else { 1. };
            let (du, dw) = match j % 3 {
                0 => (sign * c, -sign * s),
                1 => (sign * s, sign * c),
                _ => (0., 0.),
            };
            let da = half * dw / length;
            let dn = self.axial * (half * du + beta * (du + w * da));
            let rotation = da + beta * (dw - u * da) / self.length;
            let bend = |i| f64::from(j == i) * (half + beta) - rotation;
            let (dma, dmb) = moments(bend(2), bend(5));
            *column = pair(
                dn + shear * da,
                tension * da - (dma + dmb) / self.length,
                dma,
                dmb,
            );
        }
        Some((f, tangent))
    }
}

impl SlewingBeam {
    /// Prescribed angle in radians. Smooth angular acceleration with zero value at both ends of spin-up.
    pub fn angle(&self, time: f64) -> f64 {
        let tau = time / self.spinup;
        let x = if tau < 1. {
            tau * tau / 2. + ((TAU * tau).cos() - 1.) / (TAU * TAU)
        } else {
            tau - 0.5
        };
        self.speed * self.spinup * x
    }

    // Evaluate the mean commanded speed over a step without differencing
    // large angles. Differencing twice amplifies round-off in the motor
    // reaction, particularly under steady rotation.
    fn mean_speed(&self, step: usize, dt: f64) -> f64 {
        let time = step as f64 * dt;
        let start = (step - 1) as f64 * dt;
        if start >= self.spinup {
            return self.speed;
        }
        let end = time.min(self.spinup);
        let width = if time <= self.spinup { dt } else { end - start };
        let mid = (start + 0.5 * width) / self.spinup;
        let x = std::f64::consts::PI * (width / self.spinup);
        let sinc = if x == 0. { 1. } else { x.sin() / x };
        let ramp = mid - (TAU * mid).sin() * sinc / TAU;
        self.speed * (ramp * (width / dt) + (time - end) / dt)
    }

    /// Start from rest on the positive X axis. Returns the initial sample
    /// and every step. Limits are 256 elements, 65536 steps and 1 million
    /// element-steps. Invalid inputs or failed Newton solves return None.
    pub fn simulate(&self, dt: f64, steps: usize) -> Option<Vec<Sample>> {
        if !(1..=256).contains(&self.elements)
            || steps > 65536
            || self.elements * steps > 1_000_000
            || ![
                self.length,
                self.axial_rigidity,
                self.bending_rigidity,
                self.mass_per_length,
                self.inertia_per_length,
                self.spinup,
                dt,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
            || ![self.damping, self.hub_inertia]
                .iter()
                .all(|x| x.is_finite() && *x >= 0.)
            || !self.speed.is_finite()
            || self.speed.abs() * dt >= std::f64::consts::PI
        {
            return None;
        }
        let length = self.length / self.elements as f64;
        let el = Element {
            length,
            axial: self.axial_rigidity / length,
            bending: self.bending_rigidity / length,
            damping: self.damping,
        };
        let d = self.elements * 3;
        let mut q = vec![0.; d + 3];
        let mut mass = vec![0.; d + 3];
        for i in 0..=self.elements {
            let weight = if i == 0 || i == self.elements {
                0.5
            } else {
                1.
            };
            q[3 * i] = length * i as f64;
            mass[3 * i] = self.mass_per_length * length * weight;
            mass[3 * i + 1] = mass[3 * i];
            mass[3 * i + 2] = self.inertia_per_length * length * weight;
        }
        mass[2] += self.hub_inertia;
        let mut v = vec![0.; d + 3];
        let mut acc = v.clone();
        let mut next = v.clone();
        let mut trial = q.clone();
        let mut rhs = vec![0.; d];
        let mut tangent = vec![[0.; 11]; d];
        let mut samples = Vec::with_capacity(steps + 1);
        samples.push(Sample::default());
        // Solve for end velocity v' only. With alpha = 0, position and
        // acceleration satisfy q' = q + h/2 (v + v'), a' = 2/h (v' - v) - a.
        // Prescribe the root DOFs directly and recover the drive moment from
        // the eliminated root balance, including half an element of inertia.
        let half = dt * 0.5;
        for step in 1..=steps {
            let time = step as f64 * dt;
            let angle = self.angle(time);
            next[2] = 2. * self.mean_speed(step, dt) - v[2];
            let mut torque = 0.;
            for iter in 0..20 {
                trial[2] = angle;
                tangent.fill([0.; 11]);
                for i in 0..d {
                    let j = i + 3;
                    trial[j] = q[j] + half * (v[j] + next[j]);
                    rhs[i] = -mass[j] * ((next[j] - v[j]) / half - acc[j]);
                    tangent[i][5] = mass[j] / half;
                }
                for base in (0..d).step_by(3) {
                    let (force, jac) = el.forces(&trial[base..], &next[base..], half)?;
                    if base == 0 {
                        torque = mass[2] * ((next[2] - v[2]) / half - acc[2]) - force[2];
                    }
                    let start = if base == 0 { 3 } else { 0 };
                    for (i, f) in force.iter().enumerate().skip(start) {
                        let row = base + i - 3;
                        rhs[row] += f;
                        for (j, column) in jac.iter().enumerate().skip(start) {
                            tangent[row][5 + j - i] -= column[i];
                        }
                    }
                }
                let delta = solve(&mut tangent, &mut rhs)?;
                if delta < 1e-10 {
                    break;
                }
                if iter == 19 {
                    return None;
                }
                for (x, change) in next[3..].iter_mut().zip(&rhs) {
                    *x += change;
                }
            }
            for i in 2..v.len() {
                acc[i] = (next[i] - v[i]) / half - acc[i];
            }
            v.copy_from_slice(&next);
            q.copy_from_slice(&trial);
            let (s, c) = angle.sin_cos();
            let axial = q[d] * c + q[d + 1] * s - self.length;
            let transverse = q[d + 1] * c - q[d] * s;
            let rotation = q[d + 2] - angle;
            if ![time, angle, axial, transverse, rotation, torque]
                .iter()
                .all(|x| x.is_finite())
            {
                return None;
            }
            samples.push(Sample {
                time,
                hub_angle: angle,
                axial,
                transverse,
                rotation,
                torque,
            });
        }
        Some(samples)
    }
}
