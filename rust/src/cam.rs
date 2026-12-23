// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Planar cam profiles from Chrono's ChLineCam family.
use crate::{functions::Sample, math::Vec3};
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
}

impl Cam {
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
        if ![y, dy, ddy].into_iter().all(f64::is_finite) {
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
