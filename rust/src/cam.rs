// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Planar cam profiles from Chrono's ChLineCam family.
use crate::{
    functions::{Sample, ScalarFunction},
    geometry::archive::{class, Reader, Writer},
    math::Vec3,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Geometric follower configuration. Distances use consistent length units,
/// and the oscillating follower's initial angle is in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Follower {
    TranslatingInline {
        base_radius: f64,
        roller_radius: f64,
    },
    TranslatingOffset {
        base_radius: f64,
        roller_radius: f64,
        offset: f64,
    },
    TranslatingFlat {
        base_radius: f64,
    },
    OscillatingRoller {
        roller_radius: f64,
        arm_length: f64,
        distance: f64,
        angle0: f64,
    },
    OscillatingFlat {
        offset: f64,
        distance: f64,
        angle0: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CamSample {
    pub point: Vec3,
    /// Pressure angle in radians.
    pub pressure_angle: f64,
    /// Signed radius of curvature.
    pub curvature_radius: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cam {
    follower: Follower,
    origin: [f64; 2],
    phase: f64,
    negative: bool,
    internal: bool,
    base_radius: f64,
    complexity: i32,
}

const CAM: &str = "ChLineCam";

impl Cam {
    /// The default constructor of `ChLineCam` + `kind`, for example
    /// `TranslatingInline`: every dimension zero at the origin. C++ leaves
    /// the follower dimensions uninitialized and the type TRANSLATING_INLINE
    /// for every class; here the follower is `kind`. It has no profile, so
    /// evaluation gives None until `initialize`.
    pub fn empty(kind: &str) -> Option<Self> {
        let follower = match kind {
            "TranslatingInline" => Follower::TranslatingInline {
                base_radius: 0.,
                roller_radius: 0.,
            },
            "TranslatingOffset" => Follower::TranslatingOffset {
                base_radius: 0.,
                roller_radius: 0.,
                offset: 0.,
            },
            "TranslatingFlat" => Follower::TranslatingFlat { base_radius: 0. },
            "OscillatingRoller" => Follower::OscillatingRoller {
                roller_radius: 0.,
                arm_length: 0.,
                distance: 0.,
                angle0: 0.,
            },
            "OscillatingFlat" => Follower::OscillatingFlat {
                offset: 0.,
                distance: 0.,
                angle0: 0.,
            },
            _ => return None,
        };
        Some(Self {
            follower,
            origin: [0.; 2],
            phase: 0.,
            negative: false,
            internal: false,
            base_radius: 0.,
            complexity: 10,
        })
    }

    /// `Initialize`: other dimensions of the same or another follower, with
    /// the origin, phase, flags and complexity kept. False, unchanged, for
    /// dimensions that [Cam::new] rejects.
    pub fn initialize(&mut self, follower: Follower) -> bool {
        Self::new(
            follower,
            self.origin,
            self.phase,
            self.negative,
            self.internal,
        )
        .map(|cam| {
            *self = Self {
                complexity: self.complexity,
                ..cam
            }
        })
        .is_some()
    }

    /// `GetFollowerType` with the dimensions of the follower.
    pub fn follower(&self) -> Follower {
        self.follower
    }

    /// `IsClosed`: always true. C++ `SetClosed` ignores its argument, so
    /// there is no setter.
    pub fn is_closed(&self) -> bool {
        true
    }

    /// `GetComplexity`: 10 unless changed. A cam is not sampled, so any
    /// value is kept, as in C++.
    pub fn complexity(&self) -> i32 {
        self.complexity
    }

    /// `SetComplexity`: any int, as in C++ (ChLine.h:56). Always true.
    pub fn set_complexity(&mut self, complexity: i32) -> bool {
        self.complexity = complexity;
        true
    }

    /// `GetOrigin`: the cam origin in its XY plane.
    pub fn origin(&self) -> [f64; 2] {
        self.origin
    }

    /// `SetOrigin`. False, unchanged, for a non-finite value.
    pub fn set_origin(&mut self, origin: [f64; 2]) -> bool {
        let ok = origin.into_iter().all(f64::is_finite);
        if ok {
            self.origin = origin;
        }
        ok
    }

    /// `GetPhase` in radians.
    pub fn phase(&self) -> f64 {
        self.phase
    }

    /// `SetPhase` in radians. False, unchanged, for a non-finite value.
    pub fn set_phase(&mut self, phase: f64) -> bool {
        let ok = phase.is_finite();
        if ok {
            self.phase = phase;
        }
        ok
    }

    /// `IsNegative`.
    pub fn is_negative(&self) -> bool {
        self.negative
    }

    /// `SetNegative`.
    pub fn set_negative(&mut self, negative: bool) {
        self.negative = negative;
    }

    /// `IsInternal`.
    pub fn is_internal(&self) -> bool {
        self.internal
    }

    /// `SetInternal`.
    pub fn set_internal(&mut self, internal: bool) {
        self.internal = internal;
    }

    /// `GetWeight`: the weight of the motion law at `2 pi u`, also for a
    /// negative oscillating cam. None outside `[0,1]`.
    pub fn weight(&self, u: f64, motion: &(impl ScalarFunction + ?Sized)) -> Option<f64> {
        (0.0..=1.0)
            .contains(&u)
            .then(|| motion.weight(u * TAU))
            .filter(|w| w.is_finite())
    }

    /// The ChArchiveOutJSON document `{"geometry": {...}}` of the cam.
    /// `motion` is the motion law as `FunctionLibrary::to_json` writes it,
    /// `{"function": {...}}`. None if that text is not such a document.
    pub fn to_archive(&self, motion: &str) -> Option<String> {
        let law = Reader::document(motion, |_, n| {
            n.text("_type")?.starts_with("ChFunction").then_some(())?;
            n.whole()
        })?;
        Writer::document("geometry", |w| {
            w.version(CAM, 0);
            w.version(class::LINE, 0);
            w.version(class::GEOMETRY, 0);
            w.text("ChGeometry__Type", "LINE_CAM");
            // C++ stores the base flag, which stays false, not IsClosed().
            w.raw("closed", false);
            w.raw("complexityU", self.complexity);
            let (kind, fields): (_, &[(&str, f64)]) = match self.follower {
                Follower::TranslatingInline { roller_radius, .. } => {
                    ("TRANSLATING_INLINE", &[("Rr", roller_radius)])
                }
                Follower::TranslatingOffset {
                    roller_radius,
                    offset,
                    ..
                } => (
                    "TRANSLATING_OFFSET",
                    &[("Rr", roller_radius), ("e", offset)],
                ),
                Follower::TranslatingFlat { .. } => ("TRANSLATING_FLAT", &[]),
                Follower::OscillatingRoller {
                    roller_radius,
                    arm_length,
                    distance,
                    angle0,
                } => (
                    "OSCILLATING_ROLLER",
                    &[
                        ("Rr", roller_radius),
                        ("b", arm_length),
                        ("d", distance),
                        ("beta0", angle0),
                    ],
                ),
                Follower::OscillatingFlat {
                    offset,
                    distance,
                    angle0,
                } => (
                    "OSCILLATING_FLAT",
                    &[("e", offset), ("d", distance), ("beta0", angle0)],
                ),
            };
            w.text("ChLineCam__Type", kind);
            w.vector2("origin", self.origin)?;
            w.raw("motlaw", &law);
            w.number("phase", self.phase)?;
            w.number("Rb", self.base_radius)?;
            w.raw("negative", self.negative);
            w.raw("internal", self.internal);
            fields.iter().try_for_each(|&(key, x)| w.number(key, x))
        })
    }

    /// Read a cam and its motion law, `{"function": {...}}` for
    /// `FunctionLibrary::load`, from what `to_archive` or C++ wrote. As in
    /// ChLineCam::ArchiveIn, every member is kept as it is: the stored base
    /// radius, which an oscillating cam derives but does not evaluate with,
    /// and any complexity. Dimensions that [Cam::new] refuses, such as the
    /// zero base radius of a default cam, give a cam that evaluates to None,
    /// as from [Cam::empty]. None for non-finite values.
    pub fn from_archive(text: &str) -> Option<(Self, String)> {
        Reader::document(text, |r, n| {
            r.version(n, CAM, 0)?;
            r.version(n, class::LINE, 0)?;
            r.version(n, class::GEOMETRY, 0)?;
            n.expect("ChGeometry__Type", "LINE_CAM")?;
            n.boolean("closed")?;
            let complexity = n.signed("complexityU")?;
            let kind = n.text("ChLineCam__Type")?;
            let origin = r.vector2(n, "origin")?;
            let motion = format!("{{\"function\":{}}}", n.json("motlaw")?);
            let phase = n.number("phase")?;
            let base_radius = n.number("Rb")?;
            let (negative, internal) = (n.boolean("negative")?, n.boolean("internal")?);
            let follower = match kind {
                "TRANSLATING_INLINE" => Follower::TranslatingInline {
                    base_radius,
                    roller_radius: n.number("Rr")?,
                },
                "TRANSLATING_OFFSET" => Follower::TranslatingOffset {
                    base_radius,
                    roller_radius: n.number("Rr")?,
                    offset: n.number("e")?,
                },
                "TRANSLATING_FLAT" => Follower::TranslatingFlat { base_radius },
                "OSCILLATING_ROLLER" => Follower::OscillatingRoller {
                    roller_radius: n.number("Rr")?,
                    arm_length: n.number("b")?,
                    distance: n.number("d")?,
                    angle0: n.number("beta0")?,
                },
                "OSCILLATING_FLAT" => Follower::OscillatingFlat {
                    offset: n.number("e")?,
                    distance: n.number("d")?,
                    angle0: n.number("beta0")?,
                },
                _ => return None,
            };
            let values: &[f64] = match follower {
                Follower::TranslatingInline { roller_radius, .. } => &[roller_radius],
                Follower::TranslatingOffset {
                    roller_radius,
                    offset,
                    ..
                } => &[roller_radius, offset],
                Follower::TranslatingFlat { .. } => &[],
                Follower::OscillatingRoller {
                    roller_radius,
                    arm_length,
                    distance,
                    angle0,
                } => &[roller_radius, arm_length, distance, angle0],
                Follower::OscillatingFlat {
                    offset,
                    distance,
                    angle0,
                } => &[offset, distance, angle0],
            };
            let finite = values.iter().all(|x| x.is_finite())
                && base_radius.is_finite()
                && phase.is_finite()
                && origin.iter().all(|x| x.is_finite());
            finite.then_some(())?;
            let cam = match Self::new(follower, origin, phase, negative, internal) {
                Some(cam) => Self {
                    base_radius,
                    complexity,
                    ..cam
                },
                None => Self {
                    follower,
                    origin,
                    phase,
                    negative,
                    internal,
                    base_radius,
                    complexity,
                },
            };
            Some((cam, motion))
        })
    }

    /// The base radius must be positive. A zero roller radius models a point
    /// follower. Internal cams reverse the roller sign, without changing the base.
    pub fn new(
        follower: Follower,
        origin: [f64; 2],
        phase: f64,
        negative: bool,
        internal: bool,
    ) -> Option<Self> {
        let positive = |v: f64| v.is_finite() && v > 0.;
        let roller = |v: f64| v.is_finite() && v >= 0.;
        let base_radius = match follower {
            Follower::TranslatingInline {
                base_radius,
                roller_radius,
            } if roller(roller_radius) => base_radius,
            Follower::TranslatingOffset {
                base_radius,
                roller_radius,
                offset,
            } if roller(roller_radius) && offset.is_finite() => base_radius,
            Follower::TranslatingFlat { base_radius } => base_radius,
            Follower::OscillatingRoller {
                roller_radius,
                arm_length: b,
                distance: d,
                angle0,
            } if roller(roller_radius) && positive(b) && positive(d) => {
                (b * b + d * d - 2. * b * d * angle0.cos()).sqrt() - roller_radius
            }
            Follower::OscillatingFlat {
                offset,
                distance,
                angle0,
            } if positive(distance) => distance * angle0.sin() - offset,
            _ => return None,
        };
        if !positive(base_radius) || !phase.is_finite() || !origin.into_iter().all(f64::is_finite) {
            return None;
        }
        Some(Self {
            follower,
            origin,
            phase,
            negative,
            internal,
            base_radius,
            complexity: 10,
        })
    }

    pub fn base_radius(&self) -> f64 {
        self.base_radius
    }

    fn oscillating(&self) -> bool {
        matches!(
            self.follower,
            Follower::OscillatingFlat { .. } | Follower::OscillatingRoller { .. }
        )
    }

    /// Motion laws use radians, with reversed input for a negative oscillating cam.
    pub fn motion_angle(&self, u: f64) -> Option<f64> {
        if !(0.0..=1.0).contains(&u) {
            return None;
        }
        let alpha = u * TAU;
        Some(if self.negative && self.oscillating() {
            TAU - alpha
        } else {
            alpha
        })
    }

    /// Evaluate at normalized `u` in `[0,1]`. Supply displacement and its first
    /// two angular derivatives. The third derivative is unused. Singular
    /// evaluations that produce non-finite curvature return `None`.
    pub fn evaluate(&self, u: f64, motion: impl FnOnce(f64) -> Sample) -> Option<CamSample> {
        let [mut y, mut dy, mut ddy, _] = motion(self.motion_angle(u)?);
        // Dimensions that `new` refuses, as those of `empty`, have no profile.
        let valid = Self::new(
            self.follower,
            self.origin,
            self.phase,
            self.negative,
            self.internal,
        )
        .is_some();
        if !valid || ![y, dy, ddy].into_iter().all(f64::is_finite) {
            return None;
        }
        // The oscillating laws mirror displacement but retain both derivatives.
        let sign = if self.negative { -1. } else { 1. };
        y *= sign;
        if !self.oscillating() {
            dy *= sign;
            ddy *= sign;
        }
        let roller = |r: f64| if self.internal { -r } else { r };
        let base = self.base_radius;
        let (radius, shift, theta, rho) = match self.follower {
            Follower::TranslatingInline { roller_radius, .. } => {
                let r = roller(roller_radius);
                let s = base + r + y;
                let theta = dy.atan2(s);
                let radius = (r * r + s * s - 2. * r * s * theta.cos()).sqrt();
                let mut shift = (r * theta.sin() / radius).asin();
                if r > base {
                    shift = PI - shift;
                }
                let rho = (dy * dy + s * s).powf(1.5) / (s * s - s * ddy + 2. * dy * dy) - r;
                (radius, shift, theta, rho)
            }
            Follower::TranslatingOffset {
                roller_radius,
                offset,
                ..
            } => {
                let r = roller(roller_radius);
                let e = sign * offset;
                let s = base + r + y;
                let theta = (dy - e).atan2(s);
                let x = s - r * theta.cos();
                let z = e + r * theta.sin();
                let mut shift = z.atan2(x);
                if r > base {
                    shift = PI - shift;
                }
                let rho = (s * s + (e - dy) * (e - dy)).powf(1.5)
                    / (s * s + (e - dy) * (e - 2. * dy) - s * ddy)
                    - r;
                (crate::math::hypot(x, z), shift, theta, rho)
            }
            Follower::TranslatingFlat { .. } => {
                let s = base + y;
                (crate::math::hypot(s, dy), dy.atan2(s), 0., s + ddy)
            }
            Follower::OscillatingRoller {
                roller_radius,
                arm_length: b,
                distance: d,
                angle0,
            } => {
                let r = roller(roller_radius);
                let beta = angle0 + y;
                let (sin, cos) = beta.sin_cos();
                let gamma = (b * sin * (1. - dy)).atan2(d - b * cos * (1. - dy));
                let x = d - b * cos - r * gamma.cos();
                let z = b * sin - r * gamma.sin();
                let (sg, cg) = (beta + gamma).sin_cos();
                let gamma_der = (b * (1. - dy) * dy * cg - b * ddy * sg)
                    / (d * gamma.cos() - b * (1. - dy) * cg);
                let rho = (b * cos * (1. - dy) + d) / ((1. + gamma_der) * gamma.cos()) - r;
                (
                    crate::math::hypot(x, z),
                    z.atan2(x),
                    FRAC_PI_2 - beta - gamma,
                    rho,
                )
            }
            Follower::OscillatingFlat {
                offset,
                distance: d,
                angle0,
            } => {
                let e = sign * offset;
                let (sin, cos) = (angle0 + y).sin_cos();
                let arm = d * cos / (1. - dy);
                let x = d - e * sin - arm * cos;
                let z = arm * sin - e * cos;
                let rho = (d * sin * (1. - 2. * dy) + arm * ddy) / ((1. - dy) * (1. - dy)) - e;
                (crate::math::hypot(x, z), z.atan2(x), e.atan2(arm), rho)
            }
        };
        let mut phi = u * TAU + shift;
        if self.negative {
            phi = if self.oscillating() { -phi } else { phi + PI };
        }
        let (sin, cos) = (phi + self.phase).sin_cos();
        let point = Vec3::new(
            self.origin[0] + radius * cos,
            self.origin[1] + radius * sin,
            0.,
        );
        (point.is_finite() && theta.is_finite() && rho.is_finite()).then_some(CamSample {
            point,
            pressure_angle: theta,
            curvature_radius: rho,
        })
    }
}
