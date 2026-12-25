//! Uneven road lane of `RandomSurfaceTerrain` from
//! `src/chrono_vehicle/terrain/RandomSurfaceTerrain.cpp` (Project Chrono,
//! BSD-3-Clause). The ISO frame is used: X along the lane, Z up. Lengths and
//! heights are in metres, unevenness `Φ(ω0)` in m³ and the IRI in mm/m.
//!
//! Two parallel tracks follow ISO 8608 power spectra synthesised as cosine
//! sums. The phases come from libstdc++'s `std::default_random_engine`
//! (`minstd_rand0`, seed 1) through `std::uniform_real_distribution`, so
//! the surface matches Chrono built with GCC.

use crate::functions::sine_step;
use crate::math::Vec3;
use crate::noise::Minstd0;
use std::f64::consts::TAU;

/// Road presets of `RandomSurfaceTerrain::SurfaceType`, in its order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RandomSurfacePreset {
    Flat,
    IsoANoCorr,
    IsoBNoCorr,
    IsoCNoCorr,
    IsoDNoCorr,
    IsoENoCorr,
    IsoFNoCorr,
    IsoGNoCorr,
    IsoHNoCorr,
    IsoACorr,
    IsoBCorr,
    IsoCCorr,
    IsoDCorr,
    IsoECorr,
    MajorRoadAsphalticConcrete,
    MajorRoadConcrete,
    MainRoadAsphalticConcreteOnPavement,
    MainRoadAsphalticConcrete,
    TrackTiledConcretePavement,
}

impl RandomSurfacePreset {
    /// Preset with the given `SurfaceType` index, 0 to 18.
    pub fn from_index(index: u32) -> Option<Self> {
        use RandomSurfacePreset::*;
        const ALL: [RandomSurfacePreset; 19] = [
            Flat,
            IsoANoCorr,
            IsoBNoCorr,
            IsoCNoCorr,
            IsoDNoCorr,
            IsoENoCorr,
            IsoFNoCorr,
            IsoGNoCorr,
            IsoHNoCorr,
            IsoACorr,
            IsoBCorr,
            IsoCCorr,
            IsoDCorr,
            IsoECorr,
            MajorRoadAsphalticConcrete,
            MajorRoadConcrete,
            MainRoadAsphalticConcreteOnPavement,
            MainRoadAsphalticConcrete,
            TrackTiledConcretePavement,
        ];
        ALL.get(index as usize).copied()
    }

    /// Unevenness, waviness and, for correlated tracks, the coherence
    /// parameters `(ω_p, p, a)` of `GenerateSurfaceFromPreset`.
    fn spectrum(self) -> Option<(f64, f64, Option<[f64; 3]>)> {
        use RandomSurfacePreset::*;
        let nocorr = |u: f64| Some((u, 2.0, None));
        let corr = |u: f64, w: f64, c: [f64; 3]| Some((u, w, Some(c)));
        match self {
            Flat => None,
            IsoANoCorr => nocorr(1.0e-6),
            IsoBNoCorr => nocorr(4.0e-6),
            IsoCNoCorr => nocorr(16.0e-6),
            IsoDNoCorr => nocorr(64.0e-6),
            IsoENoCorr => nocorr(256.0e-6),
            IsoFNoCorr => nocorr(1024.0e-6),
            IsoGNoCorr => nocorr(4096.0e-6),
            IsoHNoCorr => nocorr(16384.0e-6),
            IsoACorr => corr(1.0e-6, 2.0, [8.5, 3.5, 1.0]),
            IsoBCorr => corr(4.0e-6, 2.0, [5.3, 2.2, 1.0]),
            IsoCCorr => corr(16.0e-6, 2.0, [3.0, 1.3, 1.0]),
            IsoDCorr => corr(64.0e-6, 2.0, [1.6, 0.8, 1.0]),
            IsoECorr => corr(256.0e-6, 2.0, [0.8, 0.5, 1.0]),
            MajorRoadConcrete => corr(3.7e-6, 2.0, [0.96, 0.47, 0.96]),
            MajorRoadAsphalticConcrete => corr(2.6e-6, 2.1, [0.73, 0.45, 0.6]),
            MainRoadAsphalticConcreteOnPavement => corr(2.6e-6, 2.3, [1.53, 0.45, 0.56]),
            MainRoadAsphalticConcrete => corr(5e-6, 2.2, [3.3, 0.88, 0.97]),
            TrackTiledConcretePavement => corr(10e-6, 2.0, [0.99, 0.5, 0.94]),
        }
    }
}

/// ISO 8608 class limits of `m_classLimits` (m³), classes A to H.
const CLASS_LIMITS: [f64; 9] = [
    0.0, 2e-6, 8e-6, 32e-6, 128e-6, 512e-6, 2048e-6, 8192e-6, 16384e-6,
];
/// Coherence `(ω_p, p)` of the correlated overload for classes A to E.
const CLASS_COHERENCE: [[f64; 2]; 5] = [[8.5, 3.5], [5.3, 2.2], [3.0, 1.3], [1.6, 0.8], [0.8, 0.5]];
const DX: f64 = 0.1;
const LAMBDA_MAX: f64 = 20.0;
const F_FFT_MAX: f64 = 10.0;
/// Most spectral lines, and most lines times X nodes, of one surface. A
/// fresh 1000 m lane has 9951 lines and 10001 nodes; compiled quirks append
/// lines on every generation until a limit is reached.
const MAX_LINES: usize = 1 << 15;
const MAX_TERMS: usize = 100_000_000;
/// Longest lane and widest lane in metres; the C++ class has no limit.
pub const MAX_LENGTH: f64 = 1000.0;

/// libstdc++ `minstd_rand0` with `uniform_real_distribution<double>(0, 2π)`:
/// `generate_canonical<double, 53>` draws two words of range `2^31 − 2`.
struct Phases(Minstd0);

impl Phases {
    fn next(&mut self) -> f64 {
        TAU * self.0.canonical()
    }
}

/// Triangle mesh of `GenerateMesh`: vertices and per-vertex normals in
/// node order (Y fastest), faces as vertex indices.
#[derive(Clone, Debug, PartialEq)]
pub struct RandomSurfaceMesh {
    pub vertices: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub faces: Vec<[usize; 3]>,
}

/// `RandomSurfaceTerrain`: an infinite plane at `height` with an uneven
/// lane from X = 0 to `floor(length)` and |Y| ≤ `ceil(width / 2)`.
///
/// Each 0.1 m cell between the seven lateral knots
/// `[-w, -w+0.2, -0.2, 0, 0.2, w-0.2, w]` is a bilinear patch. The right
/// track (negative Y) occupies knots 1 and 2, the left track knots 4 and 5.
/// Heights fade in over the first 10 m and out over the last 10 m.
///
/// Queries return `None` before a surface is generated. By default, each
/// generation starts a new spectrum and the correlated overload uses its own
/// arguments; [RandomSurface::set_compiled_quirks] reproduces the compiled
/// class, which appends spectral lines on every generation and lets the
/// correlated overload read the previously stored unevenness and waviness.
/// The FLAT preset then keeps the earlier RMS and IRI, and [RandomSurface::mesh]
/// and [RandomSurface::curves] return the compiled geometry.
#[derive(Clone, Debug)]
pub struct RandomSurface {
    height: f64,
    /// The width argument; the lane is `y[6] − y[0]` wide.
    width: f64,
    friction: f32,
    xmax: f64,
    y: [f64; 7],
    nx: usize,
    f_min: f64,
    nfft: usize,
    quirks: bool,
    unevenness: Option<f64>,
    waviness: Option<f64>,
    rms: f64,
    iri: Option<f64>,
    ck: Vec<f64>,
    omega: Vec<f64>,
    left: Vec<f64>,
    right: Vec<f64>,
    /// Node heights, `nx` rows of seven lateral knots.
    q: Vec<[f64; 7]>,
    /// Bilinear coefficients `a0 + a1 x + a2 y + a3 x y` per cell.
    coef: Vec<[[f64; 4]; 6]>,
}

impl RandomSurface {
    /// `RandomSurfaceTerrain(system, length, width, height, friction)`.
    /// The lane needs `length ≥ 1` m (at least one 0.1 m cell after the
    /// floor) and a positive width, both at most [MAX_LENGTH]: the synthesis
    /// costs about 100 L² cosine terms and 2 kB per 0.1 m node, so a 1000 m
    /// lane takes 2·10⁸ terms and 20 MB. Friction is stored as `float`.
    pub fn new(length: f64, width: f64, height: f64, friction: f32) -> Option<Self> {
        if !(length.is_finite() && width.is_finite() && height.is_finite() && friction.is_finite())
            || length < 1.0
            || width <= 0.0
            || friction < 0.0
            || length > MAX_LENGTH
            || width > MAX_LENGTH
        {
            return None;
        }
        let xmax = length.floor();
        let ymax = (width / 2.0).ceil();
        let ymin = -ymax;
        let nx = (xmax / DX + 1.0) as usize;
        let f_min = 1.0 / length;
        let p = (-(f_min * DX).ln() / 2f64.ln()).ceil() as u32;
        Some(Self {
            height,
            width,
            friction,
            xmax,
            y: [ymin, ymin + 0.2, -0.2, 0.0, 0.2, ymax - 0.2, ymax],
            nx,
            f_min,
            nfft: 2usize << p,
            quirks: false,
            unevenness: None,
            waviness: None,
            rms: 0.0,
            iri: None,
            ck: Vec::new(),
            omega: Vec::new(),
            left: Vec::new(),
            right: Vec::new(),
            q: Vec::new(),
            coef: Vec::new(),
        })
    }

    /// Reproduce the compiled class on later generations: spectral lines
    /// accumulate across calls, and the correlated unevenness overload uses
    /// the stored unevenness and waviness, rejecting the call while none is
    /// stored (the compiled class reads uninitialised members there). The
    /// FLAT preset keeps the previous RMS and IRI. The mesh and curves omit
    /// the height offset, and the curves swap sides and drop the last node.
    /// A generation that would exceed `MAX_LINES` spectral lines or
    /// `MAX_TERMS` cosine terms is rejected and the surface is kept.
    /// The mesh is built from the current surface: the compiled
    /// `GenerateMesh` returns early once a mesh exists, so a MESH
    /// visualization or a collision mesh keeps the first surface's mesh.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.quirks = on;
    }

    /// `Initialize(SurfaceType, vehicleTrackWidth)`. Track width in metres.
    pub fn initialize_preset(
        &mut self,
        preset: RandomSurfacePreset,
        track_width: f64,
    ) -> Option<()> {
        if !track_width.is_finite() || track_width <= 0.0 {
            return None;
        }
        let mut next = self.clone();
        next.q = vec![[0.0; 7]; next.nx];
        if let Some((unevenness, waviness, coherence)) = preset.spectrum() {
            next.unevenness = Some(unevenness);
            next.waviness = Some(waviness);
            next.spectrum(
                unevenness,
                waviness,
                coherence.map(|[w, p, a]| [track_width, w, p, a]),
            );
            if !next.affordable() {
                return None;
            }
            next.apply_amplitudes();
        } else if !self.quirks {
            next.rms = 0.0;
            next.iri = None;
        }
        next.polynomials();
        next.bounded().then(|| *self = next)
    }

    /// `Initialize(unevenness, waviness, vehicleTrackWidth, considerCorrelation)`.
    /// Unevenness is clamped to `[1e-6, 8192e-6]` m³. Correlation applies to
    /// ISO classes A to E only. A waviness whose spectrum, heights or IRI
    /// overflow is rejected and the previous surface is kept.
    pub fn initialize(
        &mut self,
        unevenness: f64,
        waviness: f64,
        track_width: f64,
        correlation: bool,
    ) -> Option<()> {
        if !(unevenness.is_finite() && waviness.is_finite() && track_width.is_finite())
            || track_width <= 0.0
        {
            return None;
        }
        let unevenness = unevenness.clamp(1.0e-6, CLASS_LIMITS[7]);
        let class =
            (0..8).find(|&i| unevenness >= CLASS_LIMITS[i] && unevenness <= CLASS_LIMITS[i + 1])?;
        let mut next = self.clone();
        next.q = vec![[0.0; 7]; next.nx];
        match CLASS_COHERENCE.get(class) {
            Some(&[omega_p, p]) if correlation => {
                let (u, w) = if self.quirks {
                    (self.unevenness?, self.waviness?)
                } else {
                    (unevenness, waviness)
                };
                next.unevenness = Some(u);
                next.waviness = Some(w);
                next.spectrum(u, w, Some([track_width, omega_p, p, 1.0]));
            }
            _ => {
                next.unevenness = Some(unevenness);
                next.waviness = Some(waviness);
                next.spectrum(unevenness, waviness, None);
            }
        }
        if !next.affordable() {
            return None;
        }
        next.apply_amplitudes();
        next.polynomials();
        next.bounded().then(|| *self = next)
    }

    /// `Initialize(iri, vehicleTrackWidth, considerCorrelation)` with the IRI
    /// in mm/m: unevenness `(iri / 2.21)² · 1e-6`, waviness 2.
    pub fn initialize_iri(&mut self, iri: f64, track_width: f64, correlation: bool) -> Option<()> {
        if !iri.is_finite() {
            return None;
        }
        self.initialize((iri / 2.21).powi(2) * 1.0e-6, 2.0, track_width, correlation)
    }

    /// `CalculateSpectralCoefficients[Corr]`. `coherence` holds the track
    /// width, `ω_p`, `p` and the track-width exponent `a`.
    fn spectrum(&mut self, phi: f64, waviness: f64, coherence: Option<[f64; 4]>) {
        if !self.quirks {
            self.ck.clear();
            self.omega.clear();
        }
        for i in 1..self.nfft {
            let f = self.f_min * i as f64;
            if f > F_FFT_MAX {
                break;
            }
            if 1.0 / f > LAMBDA_MAX {
                continue;
            }
            let w = TAU * f;
            self.ck.push((phi * w.powf(-waviness) * self.f_min).sqrt());
            self.omega.push(w);
        }
        let mut rng = Phases(Minstd0::new(1));
        self.left = (0..self.ck.len()).map(|_| rng.next()).collect();
        self.right = (0..self.ck.len()).map(|_| rng.next()).collect();
        if let Some([track, omega_p, p, a]) = coherence {
            for i in 0..self.omega.len() {
                let coh = (1.0 + (self.omega[i] * track.powf(a) / omega_p).powf(waviness)).powf(-p);
                self.right[i] = self.left[i] * coh + self.right[i] * (1.0 - coh);
            }
        }
    }

    /// `CalculateAmplitudeLeft/Right`: twice the cosine sum with the fades.
    fn amplitude(&self, phases: &[f64], x: f64) -> f64 {
        let mut a = 0.0;
        for ((c, w), p) in self.ck.iter().zip(&self.omega).zip(phases) {
            a += c * (w * x + p).cos();
        }
        let fade = sine_step(x, 0.0, 0.0, 10.0, 1.0)[0]
            * sine_step(x, self.xmax - 10.0, 1.0, self.xmax, 0.0)[0];
        2.0 * a * fade
    }

    /// `ApplyAmplitudes`: node heights, RMS of both tracks and the IRI.
    fn apply_amplitudes(&mut self) {
        let mut rms = 0.0;
        for i in 0..self.nx {
            let x = DX * i as f64;
            let left = self.amplitude(&self.left, x);
            let right = self.amplitude(&self.right, x);
            let row = &mut self.q[i];
            row[1] = right;
            row[2] = right;
            row[4] = left;
            row[5] = left;
            rms += right * right + left * left;
        }
        self.rms = (rms / (2.0 * self.nx as f64)).sqrt();
        self.iri = match (self.unevenness, self.waviness) {
            (Some(u), Some(w)) => Some(
                2.21 * (u * 1e6).sqrt() * (-0.356 * (w - 2.0) + 0.13 * (w - 2.0).powi(2)).exp(),
            ),
            _ => None,
        };
    }

    /// `CalculatePolynomialCoefficients`, solved in closed form.
    fn polynomials(&mut self) {
        self.coef = (0..self.nx - 1)
            .map(|i| {
                let (x1, x2) = (DX * i as f64, DX * (i + 1) as f64);
                std::array::from_fn(|j| {
                    let (y1, y2) = (self.y[j], self.y[j + 1]);
                    let (q11, q12) = (self.q[i][j], self.q[i][j + 1]);
                    let (q21, q22) = (self.q[i + 1][j], self.q[i + 1][j + 1]);
                    let a3 = (q11 - q12 - q21 + q22) / ((x2 - x1) * (y2 - y1));
                    let a1 = (q21 - q11) / (x2 - x1) - a3 * y1;
                    let a2 = (q12 - q11) / (y2 - y1) - a3 * x1;
                    let a0 = q11 - a1 * x1 - a2 * y1 - a3 * x1 * y1;
                    [a0, a1, a2, a3]
                })
            })
            .collect();
    }

    /// True when the spectrum is within [MAX_LINES] lines and [MAX_TERMS]
    /// cosine terms over the X nodes.
    fn affordable(&self) -> bool {
        self.ck.len() <= MAX_LINES && self.ck.len() * self.nx <= MAX_TERMS
    }

    /// True when the RMS, the IRI and every height and chord difference of
    /// the lane are finite. A waviness far from 2 overflows `ω^-waviness`
    /// or the IRI exponential; the C++ class then returns infinite or NaN
    /// heights.
    fn bounded(&self) -> bool {
        let x = self.xmax;
        let y = self.y[6];
        self.rms.is_finite()
            && self.iri.is_none_or(f64::is_finite)
            && self.coef.iter().flatten().all(|[a0, a1, a2, a3]| {
                // Twice the largest height in the cell, so that the normal
                // chords stay finite as well.
                let bound = self.height.abs() + a0.abs() + a1.abs() * x + a2.abs() * y;
                (2.0 * (bound + a3.abs() * x * y)).is_finite()
            })
    }

    /// `GetHeight` at a horizontal location.
    pub fn height(&self, x: f64, y: f64) -> Option<f64> {
        if self.coef.is_empty() || !x.is_finite() || !y.is_finite() {
            return None;
        }
        if x < 0.0 || x > self.xmax || y < self.y[0] || y > self.y[6] {
            return Some(self.height);
        }
        let ix = if (x - self.xmax).abs() > 1e-6 {
            ((x / DX) as usize).min(self.nx - 2)
        } else {
            self.nx - 2
        };
        let iy = (0..6).find(|&i| y >= self.y[i] && y <= self.y[i + 1])?;
        let [a0, a1, a2, a3] = self.coef[ix][iy];
        Some(self.height + a0 + a1 * x + a2 * y + a3 * x * y)
    }

    /// `GetNormal`: cross product of 5 cm forward and leftward chords.
    pub fn normal(&self, x: f64, y: f64) -> Option<Vec3> {
        const DELTA: f64 = 0.05;
        let z0 = self.height(x, y)?;
        let front = self.height(x + DELTA, y)?;
        let left = self.height(x, y + DELTA)?;
        let r1 = Vec3::new(x + DELTA, y, front) - Vec3::new(x, y, z0);
        let r2 = Vec3::new(x, y + DELTA, left) - Vec3::new(x, y, z0);
        let n = r1.cross(r2);
        (n.z > 0.0).then(|| n.normalized())
    }

    /// `GetPoint`: the surface point below `(x, y)`.
    pub fn point(&self, x: f64, y: f64) -> Option<Vec3> {
        Some(Vec3::new(x, y, self.height(x, y)?))
    }

    /// `GetCoefficientFriction`, constant over the terrain.
    pub fn friction(&self) -> f32 {
        self.friction
    }

    /// `GetRMS` of both tracks in metres, without the height offset.
    pub fn rms(&self) -> f64 {
        self.rms
    }

    /// `GetIRI` in mm/m; `None` before a spectrum is generated (the FLAT
    /// preset leaves it unset).
    pub fn iri(&self) -> Option<f64> {
        self.iri
    }

    /// Number of cosine terms in the spectrum.
    pub fn spectral_lines(&self) -> usize {
        self.ck.len()
    }

    /// FFT size `m_Nfft` bounding the spectral line search.
    pub fn fft_size(&self) -> usize {
        self.nfft
    }

    /// Node count along X.
    pub fn nodes(&self) -> usize {
        self.nx
    }

    pub(super) fn compiled_quirks(&self) -> bool {
        self.quirks
    }

    pub(super) fn is_generated(&self) -> bool {
        !self.coef.is_empty()
    }

    // The width of the start lane and the height of the plane.
    pub(super) fn lane_size(&self) -> (f64, f64) {
        (self.width, self.height)
    }

    /// `GenerateMesh`: node grid with per-vertex normals from
    /// [RandomSurface::normal]. Vertices include the height offset, so the
    /// mesh coincides with [RandomSurface::height]; with compiled quirks they
    /// do not (RandomSurfaceTerrain.cpp:475).
    pub fn mesh(&self) -> Option<RandomSurfaceMesh> {
        if self.coef.is_empty() {
            return None;
        }
        let mut vertices = Vec::with_capacity(self.nx * 7);
        let mut normals = Vec::with_capacity(self.nx * 7);
        for (i, row) in self.q.iter().enumerate() {
            let x = DX * i as f64;
            for (&y, &z) in self.y.iter().zip(row) {
                let offset = if self.quirks { 0.0 } else { self.height };
                vertices.push(Vec3::new(x, y, z + offset));
                normals.push(self.normal(x, y)?);
            }
        }
        let mut faces = Vec::with_capacity((self.nx - 1) * 12);
        for i in 0..self.nx - 1 {
            for j in 0..6 {
                let a = j + 7 * i;
                faces.push([a, a + 7, a + 1]);
                faces.push([a + 1, a + 7, a + 8]);
            }
        }
        Some(RandomSurfaceMesh {
            vertices,
            normals,
            faces,
        })
    }

    /// `GenerateCurves`: lane boundary knots as `(left, right)` pairs, the
    /// left curve on the positive-Y track edge (knot 5) and the right one on
    /// knot 1, one pair per node including the end, with the height offset.
    /// Compiled quirks give the C++ curves (RandomSurfaceTerrain.cpp:441-443):
    /// knot 1 as the left curve, no end node and no offset.
    pub fn curves(&self) -> Option<Vec<(Vec3, Vec3)>> {
        if self.coef.is_empty() {
            return None;
        }
        let (count, left, right, offset) = if self.quirks {
            ((self.xmax / DX) as usize, 1, 5, 0.0)
        } else {
            (self.nx, 5, 1, self.height)
        };
        let knot = |i: usize, j: usize| Vec3::new(i as f64 * DX, self.y[j], self.q[i][j] + offset);
        Some(
            (0..count)
                .map(|i| (knot(i, left), knot(i, right)))
                .collect(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minstd_phases_start_from_the_libstdcpp_sequence() {
        let mut rng = Phases(Minstd0::new(1));
        // First two words of minstd_rand0 seeded with 1: 16807 and 282475249.
        let sum = (16807.0 - 1.0) + (282_475_249.0 - 1.0) * 2_147_483_646.0;
        let expected = TAU * (sum / (2_147_483_646.0f64 * 2_147_483_646.0));
        assert_eq!(rng.next(), expected);
    }

    #[test]
    fn rejects_bad_input_without_mutation() {
        assert!(RandomSurface::new(0.9, 4.0, 0.0, 0.8).is_none());
        assert!(RandomSurface::new(10.0, 0.0, 0.0, 0.8).is_none());
        assert!(RandomSurface::new(10.0, 4.0, f64::NAN, 0.8).is_none());
        let mut t = RandomSurface::new(30.0, 4.0, 0.5, 0.8).unwrap();
        assert!(t.height(1.0, 0.0).is_none());
        assert!(t.initialize(f64::NAN, 2.0, 2.0, false).is_none());
        assert!(t.initialize(1e-5, 2.0, 0.0, false).is_none());
        assert!(t
            .initialize_preset(RandomSurfacePreset::IsoBCorr, -1.0)
            .is_none());
        assert!(t.height(1.0, 0.0).is_none());
        t.set_compiled_quirks(true);
        // The compiled correlated overload reads members that are not set yet.
        assert!(t.initialize(3e-6, 2.0, 2.0, true).is_none());
        assert!(t.mesh().is_none());
        t.set_compiled_quirks(false);
        t.initialize(3e-6, 2.0, 2.0, true).unwrap();
        assert!(t.height(f64::INFINITY, 0.0).is_none());
        assert_eq!(t.height(-0.1, 0.0), Some(0.5));
    }

    #[test]
    fn rejects_lanes_too_long_to_synthesise() {
        // About 100 L² cosine terms and 2 kB per node: 1000 m is the limit.
        assert!(RandomSurface::new(MAX_LENGTH, 4.0, 0.0, 0.8).is_some());
        assert!(RandomSurface::new(MAX_LENGTH + 1.0, 4.0, 0.0, 0.8).is_none());
        assert!(RandomSurface::new(1e6, 4.0, 0.0, 0.8).is_none());
        assert!(RandomSurface::new(20.0, MAX_LENGTH + 1.0, 0.0, 0.8).is_none());
    }

    #[test]
    fn rejects_waviness_that_overflows_the_lane() {
        let mut t = RandomSurface::new(30.0, 4.0, 0.0, 0.8).unwrap();
        t.initialize(2e-5, 2.0, 2.0, false).unwrap();
        let before = (t.height(12.3, -0.9), t.rms(), t.iri(), t.spectral_lines());
        // ω^-1000 overflows for the long waves, ω^1000 for the short ones,
        // and exp(0.13 (w - 2)²) for the IRI.
        for waviness in [1000.0, -1000.0, 100.0] {
            assert!(t.initialize(2e-5, waviness, 2.0, false).is_none());
            assert!(t.initialize(2e-5, waviness, 2.0, true).is_none());
            assert_eq!(
                (t.height(12.3, -0.9), t.rms(), t.iri(), t.spectral_lines()),
                before
            );
        }
        t.initialize(2e-5, 3.0, 2.0, false).unwrap();
        assert!(t.height(12.3, -0.9).unwrap().is_finite());
    }

    #[test]
    fn compiled_quirks_stop_accumulating_lines() {
        // Appended spectral lines make each compiled generation dearer than
        // the last: stop at MAX_LINES lines or MAX_TERMS cosine terms.
        let mut t = RandomSurface::new(1.0, 2.0, 0.0, 0.8).unwrap();
        t.set_compiled_quirks(true);
        t.initialize(1e-5, 2.0, 2.0, false).unwrap();
        // One generation of a 1 m lane adds 10 lines: fill up to 8 below the
        // limit, as about 3276 earlier generations would.
        let fill = MAX_LINES - 8 - t.spectral_lines();
        t.ck.extend(std::iter::repeat_n(0.0, fill));
        t.omega.extend(std::iter::repeat_n(1.0, fill));
        assert!(t.initialize(1e-5, 2.0, 2.0, false).is_none());
        let before = (t.height(0.33, -0.4), t.spectral_lines());
        assert!(t
            .initialize_preset(RandomSurfacePreset::IsoACorr, 2.0)
            .is_none());
        assert_eq!((t.height(0.33, -0.4), t.spectral_lines()), before);
        // A fresh generation of the longest lane stays under the term limit.
        let lines = (MAX_LENGTH * F_FFT_MAX) as usize - (MAX_LENGTH / LAMBDA_MAX) as usize + 1;
        assert!(lines * (MAX_LENGTH / DX + 1.0) as usize <= MAX_TERMS);
        assert!(2 * lines * (MAX_LENGTH / DX + 1.0) as usize > MAX_TERMS);
    }

    #[test]
    fn regeneration_restarts_the_spectrum_unless_quirks_are_on() {
        let mut fresh = RandomSurface::new(40.0, 4.0, 0.0, 0.8).unwrap();
        fresh
            .initialize_preset(RandomSurfacePreset::IsoBCorr, 1.5)
            .unwrap();
        let mut twice = RandomSurface::new(40.0, 4.0, 0.0, 0.8).unwrap();
        twice
            .initialize_preset(RandomSurfacePreset::IsoCNoCorr, 2.0)
            .unwrap();
        twice
            .initialize_preset(RandomSurfacePreset::IsoBCorr, 1.5)
            .unwrap();
        assert_eq!(twice.spectral_lines(), fresh.spectral_lines());
        assert_eq!(twice.height(17.3, -0.5), fresh.height(17.3, -0.5));
        twice.set_compiled_quirks(true);
        twice
            .initialize_preset(RandomSurfacePreset::IsoBCorr, 1.5)
            .unwrap();
        assert_eq!(twice.spectral_lines(), 2 * fresh.spectral_lines());
    }

    #[test]
    fn correlated_overload_matches_the_correlated_presets() {
        use RandomSurfacePreset::*;
        let cases = [
            (1e-6, IsoACorr),
            (4e-6, IsoBCorr),
            (16e-6, IsoCCorr),
            (64e-6, IsoDCorr),
            (256e-6, IsoECorr),
        ];
        for (unevenness, preset) in cases {
            let mut a = RandomSurface::new(64.0, 4.0, 0.0, 0.8).unwrap();
            a.initialize(unevenness, 2.0, 1.7, true).unwrap();
            let mut b = RandomSurface::new(64.0, 4.0, 0.0, 0.8).unwrap();
            b.initialize_preset(preset, 1.7).unwrap();
            assert_eq!(a.mesh(), b.mesh());
            assert_eq!((a.rms(), a.iri()), (b.rms(), b.iri()));
        }
    }

    #[test]
    fn mesh_and_curves_follow_the_offset_surface() {
        let mut t = RandomSurface::new(30.0, 4.0, 0.25, 0.8).unwrap();
        t.initialize(2e-4, 2.0, 2.0, false).unwrap();
        let mesh = t.mesh().unwrap();
        for (v, n) in mesh.vertices.iter().zip(&mesh.normals).step_by(13) {
            assert!((t.height(v.x, v.y).unwrap() - v.z).abs() < 1e-14);
            assert_eq!(Some(*n), t.normal(v.x, v.y));
        }
        let curves = t.curves().unwrap();
        assert_eq!(curves.len(), t.nodes());
        let (left, right) = curves[t.nodes() - 1];
        assert_eq!((left.x, left.y, right.y), (30.0, 1.8, -1.8));
        assert!((left.z - 0.25).abs() < 1e-15);
        let (l, r) = curves[77];
        assert!((t.height(l.x, l.y).unwrap() - l.z).abs() < 1e-14);
        assert!((t.height(r.x, r.y).unwrap() - r.z).abs() < 1e-14);
        t.set_compiled_quirks(true);
        assert!((t.mesh().unwrap().vertices[200].z - (mesh.vertices[200].z - 0.25)).abs() < 1e-15);
        let compiled = t.curves().unwrap();
        assert_eq!(compiled.len(), t.nodes() - 1);
        assert_eq!(compiled[77].0.y, -1.8);
        assert!((compiled[77].1.z - (l.z - 0.25)).abs() < 1e-15);
    }

    #[test]
    fn flat_preset_is_level_and_nodes_interpolate() {
        let mut t = RandomSurface::new(20.0, 3.0, -0.25, 0.6).unwrap();
        t.initialize_preset(RandomSurfacePreset::Flat, 2.0).unwrap();
        assert_eq!(t.iri(), None);
        assert_eq!(t.height(5.0, 0.3), Some(-0.25));
        assert_eq!(t.normal(5.0, 0.3), Some(Vec3::Z));
        t.initialize(5e-5, 2.0, 2.0, false).unwrap();
        // Bilinear patches reproduce node heights; the lane centre stays flat.
        let mesh = t.mesh().unwrap();
        let node = mesh.vertices[7 * 123 + 1];
        assert!((t.height(node.x, node.y).unwrap() - node.z).abs() < 1e-14);
        assert!((t.height(12.34, 0.0).unwrap() + 0.25).abs() < 1e-14);
        assert_eq!(mesh.faces.len(), 12 * (t.nodes() - 1));
        // IRI 2.21·sqrt(Φ·1e6) for waviness 2.
        assert!((t.iri().unwrap() - 2.21 * 50f64.sqrt()).abs() < 1e-12);
        // FLAT after a rough surface is level with no roughness statistics.
        let rms = t.rms();
        t.initialize_preset(RandomSurfacePreset::Flat, 2.0).unwrap();
        assert_eq!((t.rms(), t.iri()), (0.0, None));
        t.set_compiled_quirks(true);
        t.initialize(5e-5, 2.0, 2.0, false).unwrap();
        t.initialize_preset(RandomSurfacePreset::Flat, 2.0).unwrap();
        assert!(t.rms() > rms && t.iri().is_some());
    }
}
