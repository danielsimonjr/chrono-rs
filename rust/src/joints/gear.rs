//! ChLinkLockGear: a ChLinkLock with the X row only, whose two markers sit on the contact point of the two pitch
//! circles. `ChLinkLockGear::Update` re-places the markers when the update carries the VISUAL_ASSETS flag, which the
//! linearized Euler method passes once, at the end of each step (`ChTimestepperImplicit.cpp:594`); between two such
//! updates the markers are rigid on their bodies. Here [GearState::update] runs at construction and after each accepted
//! step, and the rows of a step use the markers that the previous update placed.
//!
//! The update measures the total rotations `a1`, `a2` of the shafts about the interaxis, sets the radii so that
//! `w2 = -tau w1` (or `+tau w1` with an internal gear), puts both markers at the contact point of the pitch circles with
//! their X axis along the tooth force (turned by the helix angle about Y and by the pressure angle about Z, on the
//! flank that the reaction of the step before loaded), rotates marker 1 about shaft 1 to restore the phase when it is
//! enforced, and moves shaft 1 along its axis onto the plane of the contact point.
//! Bevel gears whose shaft axes point away from the common apex settle after one shift. With both axes pointing toward
//! the apex the radii come out negative and the shift moves shaft 1 back and forth at every step, as in the C++.
//!
//! A [Joint] has rigid teeth; the compliant teeth (`SetTeethCompliant`) are in
//! [LinkLockGear](super::lock::LinkLockGear). C++ body 1 is A and C++ body 2 is B.
use super::{marker::MarkerRule, pair, Joint, MarkerLink};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
};
use std::f64::consts::{FRAC_PI_4, PI, TAU};

/// Options of ChLinkLockGear, in the units of the C++ setters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearSpec {
    /// `SetTransmissionRatio`: `|w2 / w1|`, stored as its absolute value as in the C++.
    pub ratio: f64,
    /// `SetPressureAngle` in radians (C++ default 0).
    pub pressure_angle: f64,
    /// `SetPitchAngle`, the helix angle in radians (C++ default 0).
    pub helix_angle: f64,
    /// `SetEpicyclic`: the bigger wheel has internal teeth.
    pub epicyclic: bool,
    /// `SetEnforcePhase`.
    pub enforce_phase: bool,
    /// `SetPhase` in radians.
    pub phase: f64,
    /// `SetPhaseAutomatically`: take the phase of the first update.
    pub automatic_phase: bool,
}

impl Default for GearSpec {
    fn default() -> Self {
        Self {
            ratio: 1.,
            pressure_angle: 0.,
            helix_angle: 0.,
            epicyclic: false,
            enforce_phase: false,
            phase: 0.,
            automatic_phase: false,
        }
    }
}

/// Shafts, options and the state that `ChLinkLockGear::Update` keeps between updates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearState {
    pub(super) spec: GearSpec,
    /// Shaft frames in the axes of A and B; Z is the shaft.
    pub(super) shaft_a: Frame,
    pub(super) shaft_b: Frame,
    /// Total rotations `a1`, `a2` in radians and the radii `r1`, `r2` in metres of the last update.
    pub(super) rotations: [f64; 2],
    pub(super) radii: [f64; 2],
    /// X axis of marker 2 in the axes of B.
    pub(super) axis_b: Vec3,
    /// Body-local rotation of marker 2. Older system records kept only its X axis.
    pub(super) output_b: Option<Quat>,
    /// `react_force.x` of the last step, in N: the update at the end of a step still sees the one before.
    pub(super) reaction: f64,
    /// The markers hold the phase correction of [crate::physics::CompiledQuirks::gear_phase].
    pub(super) compiled: bool,
}

impl GearState {
    pub(super) fn valid(&self) -> bool {
        let s = self.spec;
        let frame_ok = |f: Frame| f.position.is_finite() && (f.rotation.norm() - 1.).abs() <= 1e-10;
        s.ratio.is_finite()
            && s.ratio > 0.
            && [s.pressure_angle, s.helix_angle, s.phase]
                .iter()
                .all(|v| v.is_finite())
            && frame_ok(self.shaft_a)
            && frame_ok(self.shaft_b)
            && self
                .rotations
                .iter()
                .chain(&self.radii)
                .all(|v| v.is_finite())
            && (self.axis_b.norm() - 1.).abs() <= 1e-10
            && self.reaction.is_finite()
    }

    /// [Self::place] at the poses `bodies`: the new marker positions in the axes of A and B; updates the axis of
    /// marker 2 too.
    fn update(
        &mut self,
        a: usize,
        b: usize,
        bodies: &[Body],
        compiled: bool,
    ) -> Option<(Frame, Vec3)> {
        let (first, second) = pair(a, b, bodies)?;
        let mut next = *self;
        let [m1, m2] = next.place(first.frame(), second.frame(), compiled)?;
        next.compiled = compiled;
        next.output_b = Some(m2.rotation);
        next.axis_b = m2.rotation.rotate(Vec3::X).normalized();
        *self = next;
        Some((m1, m2.position))
    }

    /// `ChLinkLockGear::Update` with VISUAL_ASSETS at the body frames `frame_a` and `frame_b`: marker 1 in the axes of
    /// A and marker 2 in the axes of B. Updates the rotations, radii, phase and shaft 1. `compiled` as in
    /// [phase_correction].
    pub(super) fn place(
        &mut self,
        frame_a: Frame,
        frame_b: Frame,
        compiled: bool,
    ) -> Option<[Frame; 2]> {
        let shaft1 = Frame::new(
            frame_a.transform_point(self.shaft_a.position),
            frame_a.rotation * self.shaft_a.rotation,
        );
        let shaft2 = Frame::new(
            frame_b.transform_point(self.shaft_b.position),
            frame_b.rotation * self.shaft_b.rotation,
        );
        let (pos1, pos2) = (shaft1.position, shaft2.position);
        let (dir1, dir2) = (
            shaft1.rotation.rotate(Vec3::Z),
            shaft2.rotation.rotate(Vec3::Z),
        );
        let vbdist = pos1 - pos2;
        let bdist = vbdist.norm();
        // Coincident shafts, or a shaft along the interaxis, leave the contact frame undefined.
        if bdist < f64::MIN_POSITIVE
            || vbdist.cross(dir1).norm() <= 1e-12 * bdist
            || vbdist.cross(dir2).norm() <= 1e-12 * bdist
        {
            return None;
        }
        // Total rotations about the interaxis.
        let a1 = unwrap(
            self.rotations[0],
            shaft1.rotation.conjugate().rotate(-vbdist),
        );
        let a2 = unwrap(
            self.rotations[1],
            shaft2.rotation.conjugate().rotate(-vbdist),
        );
        let my1 = vbdist.normalized();
        let mx1 = my1.cross(dir1).normalized();
        let mr1 = dir1.cross(mx1).normalized();
        let mz1 = mx1.cross(my1).normalized();
        let mx2 = my1.cross(dir2).normalized();
        let mr2 = dir2.cross(mx2).normalized();
        let s = self.spec;
        // The loaded flank: the reaction of the step before the last one.
        let flip = (self.reaction < 0. && !s.epicyclic) || (self.reaction >= 0. && s.epicyclic);
        let alpha = if flip {
            -s.pressure_angle
        } else {
            s.pressure_angle
        };
        // `SetFromCardanAnglesXYZ` fills the transpose of the rotation by the angles, so both turns are negative.
        let axes = Quat::from_axes(mx1, my1, mz1)
            * Quat::from_axis_angle(Vec3::Y, -s.helix_angle)
            * Quat::from_axis_angle(Vec3::Z, -alpha);
        let cosine = dir1.dot(dir2);
        let bevel = cosine.abs() <= 0.96;
        let tau = s.ratio;
        let r2 = if !bevel {
            let pardist = mr1.dot(vbdist);
            if !s.epicyclic {
                pardist - pardist / (1. / tau + 1.)
            } else {
                pardist - (tau * pardist) / (tau - 1.)
            }
        } else {
            let be = cosine.acos();
            let gamma2 = if !s.epicyclic {
                be / (tau + 1.)
            } else {
                be / (-tau + 1.)
            };
            let al = PI - dir2.dot(my1).acos();
            let te = PI - al - be;
            let fd = te.sin() * (bdist / be.sin());
            fd * gamma2.tan()
        };
        let r1 = r2 * tau;
        let contact = pos2 + mr2 * r2;
        let mut mark1 = contact;
        if s.enforce_phase {
            let real_tau = if s.epicyclic { -tau } else { tau };
            if self.spec.automatic_phase {
                self.spec.phase = -(a2 / real_tau) - a1;
                self.spec.automatic_phase = false;
            }
            let delta = phase_correction(-(a2 / real_tau) - a1 - self.spec.phase, compiled);
            // `SetFromCardanAnglesXYZ(0, 0, -delta)` is the rotation by +delta about the shaft.
            let local = shaft1.rotation.conjugate().rotate(mark1 - pos1);
            mark1 = shaft1
                .rotation
                .rotate(Quat::from_axis_angle(Vec3::Z, delta).rotate(local))
                + pos1;
        }
        let offset = dir1.dot(contact - pos1);
        if offset.abs() > 0.0001 {
            self.shaft_a.position += frame_a.rotation.conjugate().rotate(dir1 * offset);
        }
        let markers = [(frame_a, mark1), (frame_b, contact)].map(|(body, point)| Frame {
            position: body.inverse_transform_point(point),
            rotation: (body.rotation.conjugate() * axes).normalized(),
        });
        let finite = [a1, a2, r1, r2].iter().all(|v| v.is_finite())
            && markers
                .iter()
                .all(|m| m.position.is_finite() && m.rotation.is_finite())
            && self.shaft_a.position.is_finite()
            && self.spec.phase.is_finite();
        if !finite {
            return None;
        }
        self.rotations = [a1, a2];
        self.radii = [r1, r2];
        Some(markers)
    }
}

/// The total rotation of a shaft about the interaxis at the direction `md` of the interaxis in the shaft axes,
/// unwrapped against the last one, `old`, as ChLinkLockGear and ChLinkLockPulley do. Their third candidate, one turn
/// lower, is compared with the chosen one, so it never wins; the result is the same for steps below half a turn.
pub(super) fn unwrap(old: f64, md: Vec3) -> f64 {
    let middle = (old / TAU).floor() * TAU + md.y.atan2(md.x);
    let upper = middle + TAU;
    if (upper - old).abs() < (middle - old).abs() {
        upper
    } else {
        middle
    }
}

/// The rotation of pulley or gear 1 (rad) that corrects the phase error `error`: the way that is shorter, within an eighth of
/// a turn. The compiled ChLinkLockGear::Update and ChLinkLockPulley::Update mean the same range of half a turn to each
/// side, but take a turn off an error above π only, so an error below -π turns the wheel the long way.
pub(super) fn phase_correction(error: f64, compiled: bool) -> f64 {
    let turns = (error / TAU - 0.5).ceil();
    let turns = if compiled { turns.clamp(0., 1.) } else { turns };
    (error - turns * TAU).clamp(-FRAC_PI_4, FRAC_PI_4)
}

/// What a gear reports after an update: `GetRotation1/2`, `GetRadius1/2`, the world positions of the two markers, the
/// world X axis of marker 2 and the position of shaft 1 in the axes of A (`GetFrameShaft1`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearReport {
    pub rotations: [f64; 2],
    pub radii: [f64; 2],
    pub markers: [Vec3; 2],
    pub axis: Vec3,
    pub shaft_a: Vec3,
    pub phase: f64,
}

impl Joint {
    /// ChLinkLockGear between A (C++ body 1) and B (C++ body 2). `shaft_a` and `shaft_b` are the shaft frames in world
    /// axes at the current poses, with Z along the shaft (`SetFrameShaft1/2`). The markers are placed at once. The C++
    /// places them only in an `Update` with the VISUAL_ASSETS flag: a C++ system that steps without a `ChSystem::Update`
    /// call first takes its first step with the markers of `Initialize`, so the reference calls it before the first
    /// step. Rejects a ratio that is not positive and finite, angles or a phase that are not finite, and a geometry
    /// without a contact point (coincident shafts, or a shaft along the line between the shafts).
    pub fn lock_gear(
        a: usize,
        b: usize,
        shaft_a: Frame,
        shaft_b: Frame,
        spec: GearSpec,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let local = |body: &Body, f: Frame| {
            (f.rotation.is_finite() && f.rotation.norm() > 0.).then(|| {
                Frame::new(
                    body.point_to_local(f.position),
                    (body.frame().rotation.conjugate() * f.rotation.normalized()).normalized(),
                )
            })
        };
        // An internal gear of ratio one divides by zero in the radius (`tau - 1`); the update rejects it.
        let mut state = GearState {
            spec: GearSpec {
                ratio: spec.ratio.abs(),
                ..spec
            },
            shaft_a: local(first, shaft_a)?,
            shaft_b: local(second, shaft_b)?,
            rotations: [0.; 2],
            radii: [0.; 2],
            axis_b: Vec3::X,
            output_b: None,
            reaction: 0.,
            compiled: false,
        };
        if !state.valid() {
            return None;
        }
        let (m1, p2) = state.update(a, b, bodies, false)?;
        let link = MarkerLink {
            output_a: m1.rotation,
            a,
            b,
            p1: m1.position,
            p2,
            mask: [true, false, false],
            rule: MarkerRule::Gear(state),
        };
        link.valid().then_some(Self::Marker(link))
    }

    /// The last update of a ChLinkLockGear at the poses `bodies`, or None for another joint.
    pub fn gear_report(&self, bodies: &[Body]) -> Option<GearReport> {
        let Self::Marker(MarkerLink {
            a,
            b,
            p1,
            p2,
            rule: MarkerRule::Gear(state),
            ..
        }) = *self
        else {
            return None;
        };
        let (first, second) = pair(a, b, bodies)?;
        Some(GearReport {
            rotations: state.rotations,
            radii: state.radii,
            markers: [first.point_to_world(p1), second.point_to_world(p2)],
            axis: second.direction_to_world(state.axis_b),
            shaft_a: state.shaft_a.position,
            phase: state.spec.phase,
        })
    }

    /// The update at the end of an accepted step: re-place the markers at the poses `bodies`, with the reaction of the
    /// step before, then keep the multiplier of this step (N, the C++ `react_force.x` is its opposite).
    pub(crate) fn advance_gear(
        &mut self,
        bodies: &[Body],
        multiplier: Option<f64>,
        compiled: bool,
    ) -> Option<()> {
        let reaction = -multiplier.unwrap_or(0.);
        self.update_gear(bodies, compiled, |state| state.reaction = reaction)
    }

    /// Place the markers of a gear again if they hold the other phase correction.
    pub(crate) fn place_gear(&mut self, bodies: &[Body], compiled: bool) -> Option<()> {
        match self {
            Self::Marker(link) if matches!(link.rule, MarkerRule::Gear(s) if s.compiled != compiled) => {
                self.update_gear(bodies, compiled, |_| {})
            }
            _ => Some(()),
        }
    }

    fn update_gear(
        &mut self,
        bodies: &[Body],
        compiled: bool,
        finish: impl FnOnce(&mut GearState),
    ) -> Option<()> {
        let Self::Marker(link) = self else {
            return Some(());
        };
        let MarkerRule::Gear(mut state) = link.rule else {
            return Some(());
        };
        let (m1, p2) = state.update(link.a, link.b, bodies, compiled)?;
        finish(&mut state);
        link.output_a = m1.rotation;
        link.p1 = m1.position;
        link.p2 = p2;
        link.rule = MarkerRule::Gear(state);
        Some(())
    }
}
