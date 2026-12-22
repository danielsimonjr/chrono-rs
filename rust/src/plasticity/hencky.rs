//! Principal-space return mappings of the Hencky (logarithmic) strain formulation of the brick
//! `ChElementHexaANCF_3813_9`: J2 plasticity with linear isotropic hardening, Drucker-Prager plasticity with linear
//! hardening of the cohesion, and Drucker-Prager with a hardening cap whose position follows a piecewise linear table
//! (`ComputeHardening`).
//!
//! The input is the three elastic logarithmic principal strains `(L0, L1, L2)` of a Gauss point, the Lamé constants of
//! the element and the hardening variable `alpha` of the point. The output is the principal Kirchhoff stresses in
//! pascals, the updated elastic logarithmic strains and `alpha`. The friction and dilatancy angles are in degrees, the
//! yield stress and the hardening slope in pascals. The operations follow the compiled C++ in order and grouping.
//!
//! Chrono behaviour kept as compiled:
//! - the plain Drucker-Prager Newton loop stops on `Yfunc1 < tol` (no absolute value) while the cap law uses `|Yfunc1|`;
//!   both subtract the cumulative `DGamma` from `sqrt(J2)` at every iteration;
//! - the cone (apex) return and the smooth-face return of the cap law leave `alpha` unchanged, while the plain
//!   Drucker-Prager law adds `alpha1 DGamma` or `gsi DGamma`;
//! - a friction or dilatancy angle whose tangent is zero is replaced by `1e-6` in `eta` and `etab`.
//!
//! Where Chrono throws (iteration limit) or calls `exit(1)` (singular cap or transition Newton matrix) the functions
//! return [`Error::NumericalFailure`].
use crate::tetra::Error;

/// The largest iteration limit (`SetDPIterationNo`) accepted. Chrono takes any `int`; a Newton loop whose tolerance
/// is below rounding runs to the limit, so a larger limit would let one force evaluation run for minutes.
pub const MAX_ITERATIONS: usize = 100_000;

/// Drucker-Prager hardening type of `SetDPType`: the matching of the cone to the Mohr-Coulomb surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConeMatch {
    /// Type 1, tension.
    Tension,
    /// Type 2, compression.
    Compression,
    /// Type 3, shear.
    Shear,
}

/// Piecewise linear table `(x, y)` of `SetDPVector1` / `SetDPVector2`: the cap hardening parameter as a function of
/// `alpha`, extrapolated linearly from the first and the last segment.
#[derive(Clone, Debug, PartialEq)]
pub struct HardeningTable {
    x: Vec<f64>,
    y: Vec<f64>,
}

impl HardeningTable {
    /// At least two points with finite values and strictly increasing `x`.
    pub fn new(x: Vec<f64>, y: Vec<f64>) -> Result<Self, Error> {
        if x.len() < 2
            || x.len() != y.len()
            || !x.iter().chain(&y).all(|v| v.is_finite())
            || x.windows(2).any(|w| w[1] <= w[0])
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self { x, y })
    }

    pub fn x(&self) -> &[f64] {
        &self.x
    }

    pub fn y(&self) -> &[f64] {
        &self.y
    }

    /// Value and slope at `alpha` (`ComputeHardening`).
    pub fn evaluate(&self, alpha: f64) -> (f64, f64) {
        let (x, y) = (&self.x, &self.y);
        let n = x.len();
        let segment = |i0: usize, i1: usize| (y[i1] - y[i0]) / (x[i1] - x[i0]);
        if alpha < x[0] {
            let s = segment(0, 1);
            return (s * (alpha - x[0]) + y[0], s);
        }
        for i1 in 1..n {
            let i0 = i1 - 1;
            if alpha <= x[i1] {
                let wx = (alpha - x[i0]) / (x[i1] - x[i0]);
                return ((1.0 - wx) * y[i0] + wx * y[i1], segment(i0, i1));
            }
        }
        let s = segment(n - 2, n - 1);
        (s * (alpha - x[n - 2]) + y[n - 2], s)
    }
}

/// The yield law of `SetPlasticityFormulation`.
#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    /// `PlasticityFormulation::J2`.
    J2,
    /// `PlasticityFormulation::DruckerPrager`; angles in degrees.
    DruckerPrager {
        friction: f64,
        dilatancy: f64,
        cone: ConeMatch,
    },
    /// `PlasticityFormulation::DruckerPrager_Cap`; angles in degrees, `cap_beta` is `SetDPCapBeta` (the ratio of the
    /// cap ellipse axes) and `table` the cap hardening table.
    DruckerPragerCap {
        friction: f64,
        dilatancy: f64,
        cone: ConeMatch,
        cap_beta: f64,
        table: HardeningTable,
    },
}

/// Plasticity settings of the brick: the law, `SetYieldStress`, `SetHardeningSlope`, `SetDPIterationNo` and
/// `SetDPYieldTol`. The iteration limit and the tolerance are used by the Drucker-Prager laws only.
#[derive(Clone, Debug, PartialEq)]
pub struct HenckyPlasticity {
    law: Law,
    yield_stress: f64,
    hardening_slope: f64,
    iterations: usize,
    tolerance: f64,
}

/// Which return was taken.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Branch {
    /// Inside the yield surface: nothing changes.
    Elastic,
    /// Radial return of the J2 law.
    Radial,
    /// Return to the smooth Drucker-Prager cone (`FlagYieldType` 1 of the cap law).
    Face,
    /// Return to the apex of the cone (`FlagYieldType` 2).
    Apex,
    /// Return to the cap (`FlagYieldType` 3).
    Cap,
    /// Return to the corner between the cone and the cap (`FlagYieldType` 4).
    Transition,
}

/// Result of a return mapping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Returned {
    /// Principal Kirchhoff stresses in pascals, in the order of the strains.
    pub stress: [f64; 3],
    /// Updated elastic logarithmic principal strains.
    pub log_strain: [f64; 3],
    /// Updated hardening variable.
    pub alpha: f64,
    pub branch: Branch,
}

/// The constants `eta`, `gsi`, `etab`, `alpha1` and `beta1` of the Drucker-Prager laws.
struct Cone {
    eta: f64,
    gsi: f64,
    etab: f64,
    alpha1: f64,
    beta1: f64,
}

fn cone(friction: f64, dilatancy: f64, kind: ConeMatch) -> Cone {
    let phi = friction * (std::f64::consts::PI / 180.0);
    let phi2 = dilatancy * (std::f64::consts::PI / 180.0);
    let third = 1.0 / 3.0;
    let s3 = 3f64.sqrt();
    let mut eta = phi.tan() / s3;
    let gsi = match kind {
        ConeMatch::Tension => (1.0 + phi.tan() * third) / s3,
        ConeMatch::Compression => (1.0 - phi.tan() * third) / s3,
        ConeMatch::Shear => 1.0 / s3,
    };
    let mut etab = phi2.tan() / s3;
    if etab == 0. {
        etab = 0.000001;
    }
    let alpha1 = gsi / etab;
    if eta == 0. {
        eta = 0.000001;
    }
    let beta1 = gsi / eta;
    Cone {
        eta,
        gsi,
        etab,
        alpha1,
        beta1,
    }
}

impl HenckyPlasticity {
    /// `iterations` must be from one to [`MAX_ITERATIONS`] and `tolerance` positive; angles finite in `[0, 90)` degrees and `cap_beta`
    /// finite and non-zero.
    pub fn new(
        law: Law,
        yield_stress: f64,
        hardening_slope: f64,
        iterations: usize,
        tolerance: f64,
    ) -> Result<Self, Error> {
        let angle = |a: f64| a.is_finite() && (0. ..90.).contains(&a);
        let law_ok = match &law {
            Law::J2 => true,
            Law::DruckerPrager {
                friction,
                dilatancy,
                ..
            } => angle(*friction) && angle(*dilatancy),
            Law::DruckerPragerCap {
                friction,
                dilatancy,
                cap_beta,
                ..
            } => angle(*friction) && angle(*dilatancy) && cap_beta.is_finite() && *cap_beta != 0.,
        };
        if !law_ok
            || !(yield_stress.is_finite() && yield_stress >= 0.)
            || !(hardening_slope.is_finite() && hardening_slope >= 0.)
            || !(1..=MAX_ITERATIONS).contains(&iterations)
            || !(tolerance.is_finite() && tolerance > 0.)
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self {
            law,
            yield_stress,
            hardening_slope,
            iterations,
            tolerance,
        })
    }

    pub fn law(&self) -> &Law {
        &self.law
    }

    pub fn yield_stress(&self) -> f64 {
        self.yield_stress
    }

    pub fn hardening_slope(&self) -> f64 {
        self.hardening_slope
    }

    pub fn iterations(&self) -> usize {
        self.iterations
    }

    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// Return mapping of the trial elastic logarithmic strains `log_strain` with the trial principal stresses
    /// `stress` (computed by the element from its matrix of elastic coefficients), Young's modulus and Poisson's
    /// ratio, and the hardening variable `alpha` of the point.
    pub fn return_map(
        &self,
        young: f64,
        poisson: f64,
        log_strain: [f64; 3],
        stress: [f64; 3],
        alpha: f64,
    ) -> Result<Returned, Error> {
        let g = young / (2.0 * (1. + poisson));
        let k = young / (3.0 * (1. - 2.0 * poisson));
        let third = 1.0 / 3.0;
        let eevd3 = (log_strain[0] + log_strain[1] + log_strain[2]) * third;
        let elastic = Returned {
            stress,
            log_strain,
            alpha,
            branch: Branch::Elastic,
        };
        match &self.law {
            Law::J2 => Ok(self.j2(g, eevd3, stress, alpha).unwrap_or(elastic)),
            Law::DruckerPrager {
                friction,
                dilatancy,
                cone: kind,
            } => {
                let c = cone(*friction, *dilatancy, *kind);
                let trial = Trial::new(g, k, log_strain, eevd3);
                Ok(self.drucker(&c, &trial, alpha)?.unwrap_or(elastic))
            }
            Law::DruckerPragerCap {
                friction,
                dilatancy,
                cone: kind,
                cap_beta,
                table,
            } => {
                let c = cone(*friction, *dilatancy, *kind);
                let trial = Trial::new(g, k, log_strain, eevd3);
                Ok(self
                    .cap(&c, *cap_beta, table, &trial, alpha)?
                    .unwrap_or(elastic))
            }
        }
    }

    fn j2(&self, g: f64, eevd3: f64, stress: [f64; 3], alpha: f64) -> Option<Returned> {
        let third = 1.0 / 3.0;
        let hydro = (stress[0] + stress[1] + stress[2]) * third;
        let dev = stress.map(|s| s - hydro);
        let norm = (dev[0] * dev[0] + dev[1] * dev[1] + dev[2] * dev[2]).sqrt();
        let j2rt = norm / 2f64.sqrt();
        let qtrial = 3f64.sqrt() * j2rt;
        let h = self.hardening_slope;
        let yield_func = qtrial - (self.yield_stress + h * alpha);
        if yield_func <= 0. {
            return None;
        }
        let dgamma = yield_func / (3.0 * g + h);
        let up = if qtrial != 0. {
            let f = 1.0 - g * dgamma * 3.0 / qtrial;
            dev.map(|d| f * d)
        } else {
            dev
        };
        Some(Returned {
            stress: up.map(|d| d + hydro),
            log_strain: up.map(|d| d / (2.0 * g) + eevd3),
            alpha: alpha + dgamma,
            branch: Branch::Radial,
        })
    }

    fn drucker(&self, c: &Cone, t: &Trial, alpha: f64) -> Result<Option<Returned>, Error> {
        let (g, k, h) = (t.g, t.k, self.hardening_slope);
        let yield_func = t.j2rt + c.eta * t.hydro - c.gsi * (self.yield_stress + h * alpha);
        if yield_func <= 0. {
            return Ok(None);
        }
        let (dgamma, _) = self.face_newton(c, t, alpha, yield_func, false)?;
        if t.j2rt - g * dgamma < 0. {
            let rtrial = t.hydro - c.beta1 * (self.yield_stress + h * alpha);
            let dg = rtrial / (k + c.alpha1 * c.beta1 * h);
            let s = t.hydro - k * dg;
            let stress = [s; 3];
            Ok(Some(Returned {
                stress,
                log_strain: stress.map(|v| (1. / (3.0 * k)) * v),
                alpha: alpha + c.alpha1 * dg,
                branch: Branch::Apex,
            }))
        } else {
            let (stress, log_strain) = t.face(c, dgamma);
            Ok(Some(Returned {
                stress,
                log_strain,
                alpha: alpha + c.gsi * dgamma,
                branch: Branch::Face,
            }))
        }
    }

    /// Newton iterations of the smooth cone; `absolute` selects the stopping test of the cap law. Returns `DGamma` and
    /// the value that the loop leaves in `SQRJ2T`, which the cap return of Chrono starts from.
    fn face_newton(
        &self,
        c: &Cone,
        t: &Trial,
        alpha: f64,
        yield_func: f64,
        absolute: bool,
    ) -> Result<(f64, f64), Error> {
        let (g, k, h) = (t.g, t.k, self.hardening_slope);
        let mut dgamma = 0.0;
        let mut y1 = yield_func;
        let mut sqrj2t = t.j2rt;
        for ii in 0..self.iterations {
            let ddgamma = y1 / (g + k * c.eta * c.etab + c.gsi * c.gsi * h);
            dgamma += ddgamma;
            let ep_bar = alpha + c.gsi * dgamma;
            sqrj2t -= g * dgamma;
            let p = t.hydro - k * c.etab * dgamma;
            y1 = sqrj2t + c.eta * p - c.gsi * (self.yield_stress + h * ep_bar);
            let done = if absolute {
                y1.abs() < self.tolerance
            } else {
                y1 < self.tolerance
            };
            if done {
                break;
            }
            if ii == self.iterations - 1 {
                return Err(Error::NumericalFailure);
            }
        }
        Ok((dgamma, sqrj2t))
    }

    fn cap(
        &self,
        c: &Cone,
        beta: f64,
        table: &HardeningTable,
        t: &Trial,
        alpha: f64,
    ) -> Result<Option<Returned>, Error> {
        let (g, k, h) = (t.g, t.k, self.hardening_slope);
        let s3 = 3f64.sqrt();
        let yield_func = t.j2rt + c.eta * t.hydro - c.gsi * (self.yield_stress + h * alpha);
        let hydro_pt = c.beta1 * self.yield_stress;
        let cap_m = s3 * c.eta;
        let mut mean = table.evaluate(alpha).0;
        let beta2 = beta * beta;
        let residual1 = |p: f64, sqrj2: f64, mean: f64| {
            (1.0 / beta2) * (p - hydro_pt + mean) * (p - hydro_pt + mean)
                + (s3 * sqrj2 / cap_m) * (s3 * sqrj2 / cap_m)
                - mean * mean
        };
        let yield_cap = residual1(t.hydro, t.j2rt, mean);
        if !(yield_func > 0. || (yield_cap > 0. && t.hydro < hydro_pt - mean)) {
            return Ok(None);
        }
        let epbarn = alpha;
        let mut out = None;
        let mut sqrj2t = t.j2rt;
        if yield_func > 0. {
            let (dgamma, left) = self.face_newton(c, t, alpha, yield_func, true)?;
            sqrj2t = left;
            if t.j2rt - g * dgamma < 0. {
                let rtrial = t.hydro - c.beta1 * (self.yield_stress + h * alpha);
                let dg = rtrial / (k + c.alpha1 * c.beta1 * h);
                let s = t.hydro - k * dg;
                let stress = [s; 3];
                out = Some(Returned {
                    stress,
                    log_strain: stress.map(|v| (1. / (3.0 * k)) * v),
                    alpha,
                    branch: Branch::Apex,
                });
            } else if yield_cap <= 0. || (t.hydro - k * c.etab * dgamma) >= hydro_pt - mean {
                let (stress, log_strain) = t.face(c, dgamma);
                out = Some(Returned {
                    stress,
                    log_strain,
                    alpha,
                    branch: Branch::Face,
                });
            }
        }
        if let Some(done) = out {
            return Ok(Some(done));
        }
        if yield_cap <= 0. {
            // Unreachable in Chrono: a plastic step that is neither on the cone nor on the cap keeps the trial values.
            return Ok(None);
        }
        // Cap return: Newton iterations on (DGamma, alpha).
        let mut dgamma = 0.0;
        let mut epbar = epbarn;
        let mut sqrj2 = sqrj2t;
        let mut p = t.hydro;
        let mut dev = t.dev;
        let mut hi;
        (mean, hi) = table.evaluate(epbar);
        let mut res1 = residual1(p, sqrj2, mean);
        let mut res2 = epbar - epbarn + dgamma * 2.0 / beta2 * (p - hydro_pt + mean);
        for ii in 0..self.iterations {
            let acof = p - hydro_pt + mean;
            let a11 = -12.0 * g / (cap_m * cap_m + 6.0 * g * dgamma)
                * (s3 * sqrj2 / cap_m)
                * (s3 * sqrj2 / cap_m);
            let a12 = 2.0 * acof / beta2 * (k + hi) - 2.0 * mean * hi;
            let a21 = 2.0 * acof / beta2;
            let a22 = 1.0 + 2.0 * dgamma / beta2 * (k + hi);
            let det = a11 * a22 - a12 * a21;
            if det == 0. {
                return Err(Error::NumericalFailure);
            }
            let (b11, b12, b21, b22) = (a22 / det, -a12 / det, -a21 / det, a11 / det);
            let ddgamma = -b11 * res1 - b12 * res2;
            let dalpha = -b21 * res1 - b22 * res2;
            dgamma += ddgamma;
            epbar += dalpha;
            p = t.hydro + k * (epbar - epbarn);
            let shrink = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma);
            sqrj2 = shrink * sqrj2t;
            dev = t
                .dev
                .map(|d| cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma) * d);
            (mean, hi) = table.evaluate(epbar);
            res1 = residual1(p, sqrj2, mean);
            res2 = epbar - epbarn + dgamma * 2.0 / beta2 * (p - hydro_pt + mean);
            let tol = self.tolerance;
            let converged = if hi.abs() < tol {
                (res1 * res1).sqrt() < tol && (res2 * res2).sqrt() < tol
            } else {
                (res1 * res1).sqrt() / hi.abs() < tol && (res2 * res2).sqrt() / hi.abs() < tol
            };
            if converged {
                break;
            }
            if ii == self.iterations - 1 {
                return Err(Error::NumericalFailure);
            }
        }
        let mut branch = Branch::Cap;
        if p > hydro_pt - mean {
            // Transition: secant-free Newton on DGamma_B with a forward difference of 1e-10.
            branch = Branch::Transition;
            let mut dgamma_b = 0.0;
            let aa0 = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b);
            let dgamma_a0 = (aa0 * sqrj2t + c.eta * t.hydro - c.eta * hydro_pt)
                / (aa0 * g + k * c.eta * c.etab);
            epbar = epbarn - c.etab * dgamma_a0;
            sqrj2 = sqrj2t;
            p = t.hydro;
            dev = t.dev;
            mean = table.evaluate(epbar).0;
            res1 = residual1(p, sqrj2, mean);
            for ii in 0..self.iterations {
                let dgamma_b1 = dgamma_b + 1e-10;
                let aa = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b1);
                let dgamma_a = (aa * sqrj2t + c.eta * t.hydro - c.eta * hydro_pt)
                    / (aa * g + k * c.eta * c.etab);
                epbar = epbarn - c.etab * dgamma_a;
                mean = table.evaluate(epbar).0;
                p = t.hydro - k * c.etab * dgamma_a;
                sqrj2 = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b1)
                    * (1.0 - g * dgamma_a / sqrj2t)
                    * sqrj2t;
                let res11 = residual1(p, sqrj2, mean);
                let dres01 = (res11 - res1) / 1e-10;
                if dres01 == 0. {
                    return Err(Error::NumericalFailure);
                }
                dgamma_b -= 1.0 / dres01 * res1;
                let aa = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b);
                let dgamma_a = (aa * sqrj2t + c.eta * t.hydro - c.eta * hydro_pt)
                    / (aa * g + k * c.eta * c.etab);
                epbar = epbarn - c.etab * dgamma_a;
                (mean, hi) = table.evaluate(epbar);
                p = t.hydro - k * c.etab * dgamma_a;
                let scale = cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b);
                sqrj2 = scale * (1.0 - g * dgamma_a / sqrj2t) * sqrj2t;
                dev = t.dev.map(|d| {
                    cap_m * cap_m / (cap_m * cap_m + 6.0 * g * dgamma_b)
                        * (1.0 - g * dgamma_a / sqrj2t)
                        * d
                });
                res1 = residual1(p, sqrj2, mean);
                let converged = if hi.abs() < self.tolerance {
                    res1.abs() < self.tolerance
                } else {
                    res1.abs() / hi.abs() < self.tolerance
                };
                if converged {
                    break;
                }
                if ii == self.iterations - 1 {
                    return Err(Error::NumericalFailure);
                }
            }
        }
        Ok(Some(Returned {
            stress: dev.map(|d| d + p),
            log_strain: dev.map(|d| d / (2.0 * g) + p / (3.0 * k)),
            alpha: epbar,
            branch,
        }))
    }
}

/// Trial quantities of the Drucker-Prager laws.
struct Trial {
    g: f64,
    k: f64,
    hydro: f64,
    dev: [f64; 3],
    j2rt: f64,
}

impl Trial {
    fn new(g: f64, k: f64, log_strain: [f64; 3], eevd3: f64) -> Self {
        let eetv = log_strain[0] + log_strain[1] + log_strain[2];
        let dev = log_strain.map(|l| 2.0 * g * (l - eevd3));
        let norm = (dev[0] * dev[0] + dev[1] * dev[1] + dev[2] * dev[2]).sqrt();
        Self {
            g,
            k,
            hydro: k * eetv,
            dev,
            j2rt: norm / 2f64.sqrt(),
        }
    }

    /// Stress and elastic strain after a return of `dgamma` to the smooth cone.
    fn face(&self, c: &Cone, dgamma: f64) -> ([f64; 3], [f64; 3]) {
        let f = 1.0 - self.g * dgamma / self.j2rt;
        let up = self.dev.map(|d| f * d);
        let hydro = self.hydro - self.k * c.etab * dgamma;
        (
            up.map(|d| d + hydro),
            up.map(|d| d / (2.0 * self.g) + hydro / (3.0 * self.k)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const E: f64 = 2.0e8;
    const NU: f64 = 0.3;

    fn trial(l: [f64; 3]) -> [f64; 3] {
        let c1 = E * NU / ((1.0 + NU) * (1.0 - 2.0 * NU));
        let c2 = E / (2. * (1. + NU));
        let d = c1 + 2.0 * c2;
        [
            d * l[0] + c1 * l[1] + c1 * l[2],
            c1 * l[0] + d * l[1] + c1 * l[2],
            c1 * l[0] + c1 * l[1] + d * l[2],
        ]
    }

    #[test]
    fn j2_return_lands_on_the_hardened_surface() {
        let p = HenckyPlasticity::new(Law::J2, 1.0e5, 2.0e6, 10, 1e-8).unwrap();
        let l = [0.004, -0.001, -0.002];
        let r = p.return_map(E, NU, l, trial(l), 0.).unwrap();
        assert_eq!(r.branch, Branch::Radial);
        let mean = (r.stress[0] + r.stress[1] + r.stress[2]) / 3.;
        let q = (1.5 * r.stress.iter().map(|s| (s - mean).powi(2)).sum::<f64>()).sqrt();
        assert!((q - (1.0e5 + 2.0e6 * r.alpha)).abs() < 1e-6 * q);
        // The volumetric part is elastic.
        let tr: f64 = r.log_strain.iter().sum();
        assert!((tr - l.iter().sum::<f64>()).abs() < 1e-15);
        // Inside the surface nothing changes.
        let small = [1e-7, 0., 0.];
        let e = p.return_map(E, NU, small, trial(small), 0.).unwrap();
        assert_eq!(e.branch, Branch::Elastic);
        assert_eq!(e.log_strain, small);
    }

    #[test]
    fn drucker_prager_face_and_apex() {
        let law = Law::DruckerPrager {
            friction: 30.,
            dilatancy: 10.,
            cone: ConeMatch::Shear,
        };
        let p = HenckyPlasticity::new(law, 1.0e4, 1.0e5, 20, 1e-6).unwrap();
        let shear = [0.002, -0.002, 0.];
        let r = p.return_map(E, NU, shear, trial(shear), 0.).unwrap();
        assert_eq!(r.branch, Branch::Face);
        let c = cone(30., 10., ConeMatch::Shear);
        let mean = (r.stress[0] + r.stress[1] + r.stress[2]) / 3.;
        let j2 = (0.5 * r.stress.iter().map(|s| (s - mean).powi(2)).sum::<f64>()).sqrt();
        let f = j2 + c.eta * mean - c.gsi * (1.0e4 + 1.0e5 * r.alpha);
        assert!(f.abs() < 1e-6 * 1.0e4, "{f}");
        let tension = [0.01, 0.01, 0.0101];
        let a = p.return_map(E, NU, tension, trial(tension), 0.).unwrap();
        assert_eq!(a.branch, Branch::Apex);
        assert_eq!(a.stress[0], a.stress[2]);
    }

    #[test]
    fn hardening_table_interpolates_and_extrapolates() {
        let t = HardeningTable::new(vec![0., 1., 3.], vec![10., 20., 24.]).unwrap();
        assert_eq!(t.evaluate(-1.), (0., 10.));
        assert_eq!(t.evaluate(0.5), (15., 10.));
        assert_eq!(t.evaluate(2.), (22., 2.));
        assert_eq!(t.evaluate(5.), (28., 2.));
        assert!(HardeningTable::new(vec![0.], vec![1.]).is_err());
        assert!(HardeningTable::new(vec![0., 0.], vec![1., 2.]).is_err());
        assert!(HardeningTable::new(vec![0., 1.], vec![1.]).is_err());
    }

    #[test]
    fn invalid_settings_are_rejected() {
        assert!(HenckyPlasticity::new(Law::J2, 1., 0., 0, 1e-6).is_err());
        // An iteration limit that a tolerance below rounding would run to without end is refused.
        assert!(HenckyPlasticity::new(Law::J2, 1., 0., MAX_ITERATIONS, 1e-6).is_ok());
        assert!(HenckyPlasticity::new(Law::J2, 1., 0., MAX_ITERATIONS + 1, 1e-6).is_err());
        assert!(HenckyPlasticity::new(Law::J2, -1., 0., 5, 1e-6).is_err());
        assert!(HenckyPlasticity::new(Law::J2, 1., 0., 5, 0.).is_err());
        let bad = Law::DruckerPrager {
            friction: 95.,
            dilatancy: 0.,
            cone: ConeMatch::Tension,
        };
        assert!(HenckyPlasticity::new(bad, 1., 0., 5, 1e-6).is_err());
    }
}
