//! Corrected WCSPH operators from SphForceWCSPH.cu. Chrono applies them
//! only when both the gradient and Laplacian corrections are enabled.
use super::{Error, Fluid, Model, Particle, Rate, Vec3};

impl Fluid {
    /// Enable consistent gradient and Laplacian discretization with the
    /// nominal initial particle spacing in metres. Use None for the default
    /// symmetric pair forces. Invalid spacings leave the setting unchanged.
    ///
    /// On sufficiently well sampled particles the corrected equation replaces
    /// the pair rates, including any artificial viscosity or delta-SPH term.
    /// It uses dynamic viscosity divided by rest density. Boundary reactions
    /// retain the original pair forces. Local corrections need not conserve
    /// total momentum, especially near the transition to uncorrected rates.
    pub fn set_consistency(&mut self, spacing: Option<f64>) -> bool {
        let volume = spacing.map(|x| x.powi(3));
        if volume.is_some_and(|v| !v.is_finite() || v <= 0.) {
            return false;
        }
        self.model.consistency_volume = volume;
        true
    }
}

type Matrix = [Vec3; 3];
const IDENTITY: Matrix = [Vec3::X, Vec3::Y, Vec3::Z];

fn product([x, y, z]: Matrix, v: Vec3) -> Vec3 {
    Vec3::new(x.dot(v), y.dot(v), z.dot(v))
}

// calc_G_Matrix inverts the first moment. Its rows are -Σ V₀ rᵢ ∇W.
fn inverse([x, y, z]: Matrix) -> Option<Matrix> {
    let a = y.cross(z);
    let det = x.dot(a);
    if !det.is_finite() {
        return None;
    }
    if det.abs() <= 0.01 {
        return Some(IDENTITY);
    }
    let b = z.cross(x);
    let c = x.cross(y);
    Some(
        [
            Vec3::new(a.x, b.x, c.x),
            Vec3::new(a.y, b.y, c.y),
            Vec3::new(a.z, b.z, c.z),
        ]
        .map(|row| row / det),
    )
}

// The upstream operators and their determinant tests use float matrices
// even when the moment integrals are evaluated in double precision.
fn accepted(matrix: Matrix) -> Option<Matrix> {
    let [[a, b, c], [d, e, f], [g, h, i]] = matrix.map(|v| [v.x as f32, v.y as f32, v.z as f32]);
    let det = (a * e * i - a * f * h - b * d * i + b * f * g + c * d * h - c * e * g) as f64;
    (det > 0.9 && det < 1.1)
        .then(|| matrix.map(|v| Vec3::new(v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64)))
}

// Solve B L = -I for the six independent components of a symmetric L.
// B itself is generally nonsymmetric. Use partial pivoting instead of
// expanding its determinant. A singular stencil retains the pair rates.
fn solve(mut b: [[f64; 6]; 6]) -> Option<Matrix> {
    let mut rhs = [-1., 0., 0., -1., 0., -1.];
    let scale = b.iter().flatten().fold(0_f64, |s, x| s.max(x.abs()));
    for k in 0..6 {
        let pivot = (k..6).max_by(|&i, &j| b[i][k].abs().total_cmp(&b[j][k].abs()))?;
        b.swap(k, pivot);
        rhs.swap(k, pivot);
        if !b[k][k].is_finite() || b[k][k].abs() <= 6. * f64::EPSILON * scale {
            return None;
        }
        let row = b[k];
        for i in k + 1..6 {
            let factor = b[i][k] / row[k];
            for (v, coeff) in b[i][k + 1..].iter_mut().zip(&row[k + 1..]) {
                *v -= factor * coeff;
            }
            rhs[i] -= factor * rhs[k];
        }
    }
    for i in (0..6).rev() {
        for j in i + 1..6 {
            rhs[i] -= b[i][j] * rhs[j];
        }
        rhs[i] /= b[i][i];
        if !rhs[i].is_finite() {
            return None;
        }
    }
    if rhs.iter().map(|x| x.abs()).sum::<f64>() > 100. {
        return Some(IDENTITY);
    }
    let [xx, xy, xz, yy, yz, zz] = rhs;
    Some([
        Vec3::new(xx, xy, xz),
        Vec3::new(xy, yy, yz),
        Vec3::new(xz, yz, zz),
    ])
}

#[derive(Clone, Debug)]
struct Neighbor {
    r: Vec3,
    d: f64,
    grad: Vec3,
    particle: Particle,
}

fn components(a: Vec3, b: Vec3) -> [f64; 6] {
    [
        a.x * b.x,
        a.x * b.y,
        a.x * b.z,
        a.y * b.y,
        a.y * b.z,
        a.z * b.z,
    ]
}

// calc_A_Matrix and calc_L_Matrix use mass / rest density, which may
// differ from both the nominal and current particle volumes.
fn laplacian_matrix(samples: &[Neighbor], g: Matrix, volume: f64) -> Option<Matrix> {
    let mut a = [Vec3::ZERO; 6];
    for s in samples {
        let v = product(g, s.grad) * volume;
        for (entry, rr) in a.iter_mut().zip(components(s.r, s.r)) {
            *entry += v * rr;
        }
    }
    let mut b = [[0.; 6]; 6];
    for s in samples {
        let e = s.r / s.d;
        let w = s.grad;
        let columns = [
            e.x * w.x,
            e.x * w.y + e.y * w.x,
            e.x * w.z + e.z * w.x,
            e.y * w.y,
            e.y * w.z + e.z * w.y,
            e.z * w.z,
        ];
        for ((row, tensor), re) in b.iter_mut().zip(a).zip(components(s.r, e)) {
            let multiplier = (tensor.dot(e) + re) * volume;
            for (entry, col) in row.iter_mut().zip(columns) {
                *entry += multiplier * col;
            }
        }
    }
    solve(b)
}

// Apply both operators in one pass. The vector multiplying the velocity
// gradient in the Laplacian depends on geometry and density only.
fn corrected_rates(
    model: Model,
    p: Particle,
    samples: &[Neighbor],
    g: Matrix,
    l: Matrix,
) -> (Vec3, f64) {
    let mut pressure = Vec3::ZERO;
    let mut gradient = [Vec3::ZERO; 3];
    let mut laplacian = Vec3::ZERO;
    let mut direction = Vec3::ZERO;
    for s in samples {
        let volume = model.mass / s.particle.density;
        let w = product(g, s.grad) * volume;
        // CfdCalcRHS_D passes -p_i as the first argument of the
        // pressure difference. Velocity uses an ordinary difference.
        pressure += w * (s.particle.pressure + p.pressure);
        let dv = s.particle.velocity - p.velocity;
        gradient[0] += w * dv.x;
        gradient[1] += w * dv.y;
        gradient[2] += w * dv.z;
        let e = s.r / s.d;
        let scale = 2. * e.dot(product(l, s.grad)) * volume;
        laplacian -= (dv / s.d) * scale;
        direction -= e * scale;
    }
    laplacian += product(gradient, direction);
    let divergence = gradient[0].x + gradient[1].y + gradient[2].z;
    let acceleration =
        model.gravity - pressure / p.density + laplacian * (model.viscosity / model.rest_density);
    (acceleration, -model.rest_density * divergence)
}

// Visit a compact neighbor list per fluid particle. Only one particle's
// temporary samples and moments are needed, even for large periodic grids.
#[derive(Clone, Default, Debug)]
pub(super) struct Stencil {
    offsets: Vec<usize>,
    indices: Vec<usize>,
    samples: Vec<Neighbor>,
}

impl Stencil {
    fn neighbors(&mut self, n: usize, pairs: &[(usize, usize)]) {
        self.offsets.clear();
        self.offsets.resize(n + 1, 0);
        for &(i, j) in pairs {
            if i < n {
                self.offsets[i] += 1;
            }
            if j < n {
                self.offsets[j] += 1;
            }
        }
        for i in 1..=n {
            self.offsets[i] += self.offsets[i - 1];
        }
        self.indices.resize(self.offsets[n], 0);
        // The end cursors become start offsets as the rows fill backwards.
        for &(i, j) in pairs.iter().rev() {
            if i < n {
                self.offsets[i] -= 1;
                self.indices[self.offsets[i]] = j;
            }
            if j < n {
                self.offsets[j] -= 1;
                self.indices[self.offsets[j]] = i;
            }
        }
    }

    pub(super) fn apply(
        &mut self,
        model: Model,
        volume: f64,
        particles: &[Particle],
        ghosts: &[Particle],
        pairs: &[(usize, usize)],
        rates: &mut [Rate],
    ) -> Result<(), Error> {
        let n = particles.len();
        self.neighbors(n, pairs);
        let self_weight = model.kernel.value(0., model.h) * volume;
        for (i, &p) in particles.iter().enumerate() {
            let mut moment = [Vec3::ZERO; 3];
            let mut sum = self_weight;
            self.samples.clear();
            for &j in &self.indices[self.offsets[i]..self.offsets[i + 1]] {
                let particle = if j < n { particles[j] } else { ghosts[j - n] };
                let mut r = model.displacement(p.position, particle.position);
                let mut d = r.norm();
                if d < 0.01 * model.h {
                    d = 0.01 * model.h;
                    r = d * Vec3::X;
                }
                let grad = model.kernel.gradient(r, model.h);
                sum += model.kernel.value(d, model.h) * volume;
                let weighted = grad * volume;
                moment[0] -= weighted * r.x;
                moment[1] -= weighted * r.y;
                moment[2] -= weighted * r.z;
                self.samples.push(Neighbor {
                    r,
                    d,
                    grad,
                    particle,
                });
            }
            if !sum.is_finite() || sum <= 0.9 {
                continue;
            }
            let Some(g) = inverse(moment) else { continue };
            let Some(gradient) = accepted(g) else {
                continue;
            };
            let Some(laplacian) =
                laplacian_matrix(&self.samples, g, model.mass / model.rest_density)
                    .and_then(accepted)
            else {
                continue;
            };
            let (acceleration, density_rate) =
                corrected_rates(model, p, &self.samples, gradient, laplacian);
            if !acceleration.is_finite() || !density_rate.is_finite() {
                return Err(Error::InvalidState);
            }
            rates[i].acceleration = acceleration;
            rates[i].density_rate = density_rate;
        }
        Ok(())
    }
}
