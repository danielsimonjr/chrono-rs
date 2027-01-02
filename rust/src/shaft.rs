//! One-dimensional rotational dynamics following ChShaft and its couplings
//! in src/chrono/physics. Uses velocity constraints, projected impulses
//! and semi-implicit Euler integration.

use crate::solver::{Constraint, Psor, SolveError};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaft {
    /// Rotational inertia in kg·m².
    pub inertia: f64,
    /// Radians, unwrapped.
    pub angle: f64,
    /// Radians per second.
    pub speed: f64,
    /// Applied torque in N·m. Persists until changed.
    pub torque: f64,
    /// Lock to ground, overriding the initial speed.
    pub fixed: bool,
}

impl Default for Shaft {
    fn default() -> Self {
        Self {
            inertia: 1.,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: false,
        }
    }
}

impl Shaft {
    /// ChShaft::GetNumCoordsPosLevel, GetLoadableNumCoordsPosLevel, GetLoadableNumCoordsVelLevel and GetNumFieldCoords: the
    /// one scalar coordinate of a shaft (its angle in rad, its speed in rad/s at the velocity level).
    pub const COORDINATES: usize = 1;
    /// ChShaft::GetNumSubBlocks: the loadable has one block.
    pub const SUB_BLOCKS: usize = 1;

    /// ChShaft::GetSubBlockSize: one coordinate, for any block index as compiled (the class does not check the index).
    pub fn sub_block_size(_block: usize) -> usize {
        Self::COORDINATES
    }

    pub(crate) fn valid(&self) -> bool {
        self.inertia.is_finite()
            && self.inertia > 0.
            && self.speed.is_finite()
            && self.angle.is_finite()
            && self.torque.is_finite()
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Link {
    /// Time-dependent speed, position, or load command with a local clock.
    DrivenMotor(DrivenMotor),
    /// Chrono implicit linearized Euler, with live phase and tooth controls.
    PhasedGear(PhasedGear),
    /// Three shafts with configurable phase recovery and disable state.
    PhasedPlanetary(PhasedPlanetary),
    /// Prescribed relative motion or equal and opposite applied torques.
    /// Positive commands drive A relative to B. The optional torque limit
    /// is in N·m and applies to all three modes.
    Motor {
        a: usize,
        b: usize,
        mode: MotorMode,
        target: f64,
        limit: Option<f64>,
    },
    /// Ideal gear. The signed ratio is speed_b / speed_a.
    Gear { a: usize, b: usize, ratio: f64 },
    /// Three-shaft velocity constraint r₁ ωA + r₂ ωB + r₃ ωC = 0.
    /// Use [-2, 1, 1] for a symmetric differential with carrier A.
    Planetary {
        a: usize,
        b: usize,
        c: usize,
        ratios: [f64; 3],
    },
    /// ChShaftsTorsionSpring sampled as an applied torque at step start.
    TorsionLoad {
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
    },
    /// Torsion spring and viscous damper. The unloaded angle of A minus B
    /// is `rest` radians. Twist is unwrapped across multiple revolutions.
    Torsion {
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
        rest: f64,
    },
    /// Elastic gear teeth with output-side torsional stiffness and damping.
    /// Use [Link::compliant_gear] to initialize the unloaded shaft angles.
    CompliantGear {
        a: usize,
        b: usize,
        ratio: f64,
        stiffness: f64,
        damping: f64,
        phase_a: f64,
        phase_b: f64,
        /// Step as the compiled ChShaftsElasticGear in a ChSystem (see [ElasticGear::compiled_quirks]). Only for
        /// [step] and [advance].
        compiled_quirks: bool,
    },
    /// A one-way coupling. Forward allows positive rotation of A relative
    /// to B. A zero pitch jams immediately, otherwise the phase sets the
    /// angular origin of equally spaced ratchet teeth.
    Freewheel {
        a: usize,
        b: usize,
        forward: bool,
        pitch: f64,
        phase: f64,
        /// Highest (lowest when backward) relative angle reached, in radians.
        record: Option<f64>,
        /// Find the last tooth with the rounded floor of the compiled ChShaftsFreewheel::GetLastTooth, which loses a tooth
        /// when a record on a tooth rounds below it (see [Link::freewheel_compiled]).
        compiled_quirks: bool,
    },
    /// Clutch with optional asymmetric limits and linear-solver history.
    /// `capacity` is the unmodulated forward limit. Install with
    /// [checkpoint::Train::add_controlled_clutch] or enable direct-solver
    /// mode on an existing clutch with [checkpoint::Train::set_linear_clutch].
    ControlledClutch {
        a: usize,
        b: usize,
        capacity: f64,
        modulation: f64,
        control: ClutchControl,
    },
    /// Symmetric friction torque limit in N·m, multiplied by modulation between zero and one.
    Clutch {
        a: usize,
        b: usize,
        capacity: f64,
        modulation: f64,
    },
}

pub(crate) fn valid_planetary(
    a: usize,
    b: usize,
    c: usize,
    ratios: [f64; 3],
    count: usize,
) -> bool {
    a < count
        && b < count
        && c < count
        && a != b
        && b != c
        && a != c
        && ratios.iter().all(|x| x.is_finite())
        && ratios.iter().filter(|&&x| x != 0.).count() >= 2
}

// Linear interpolation on a validated nonempty map, with constant tails.
pub(crate) fn lookup(map: &[[f64; 2]], x: f64) -> f64 {
    lookup_map(map, x, false)
}

fn lookup_map(map: &[[f64; 2]], x: f64, ordered: bool) -> f64 {
    let i = map.partition_point(|p| p[0] <= x);
    if i == 0 {
        return map[0][1];
    }
    let [x0, y0] = map[i - 1];
    if i == map.len() || x == x0 {
        return y0;
    }
    let [x1, y1] = map[i];
    // ChFunctionInterp::GetVal multiplies before dividing. Fall through
    // to the scaled interpolation when an intermediate would overflow.
    if ordered && (x1 - x0).is_finite() {
        let val = y0 + (y1 - y0) * (x - x0) / (x1 - x0);
        if val.is_finite() {
            return val;
        }
    }
    // Opposite finite extremes can have an unrepresentable difference.
    let t = if (x1 - x0).is_finite() {
        (x - x0) / (x1 - x0)
    } else {
        (0.5 * x - 0.5 * x0) / (0.5 * x1 - 0.5 * x0)
    };
    if y0.is_sign_negative() != y1.is_sign_negative() {
        (1. - t) * y0 + t * y1
    } else {
        y0 + t * (y1 - y0)
    }
}

/// A nonzero finite ratio and finite non-negative coefficients, not both zero (a pure damper has zero stiffness).
fn valid_gear(ratio: f64, stiffness: f64, damping: f64) -> bool {
    ratio.is_finite()
        && ratio != 0.
        && stiffness.is_finite()
        && stiffness >= 0.
        && damping.is_finite()
        && damping >= 0.
        && stiffness + damping > 0.
}

impl Link {
    /// Initialize the freewheel at the current shaft angles. Pitch and
    /// phase are in radians. Use [advance] to preserve ratchet history.
    pub fn freewheel(
        a: usize,
        b: usize,
        forward: bool,
        pitch: f64,
        phase: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let link = Self::Freewheel {
            a,
            b,
            forward,
            pitch,
            phase,
            record: Some(shafts.get(a)?.angle - shafts.get(b)?.angle),
            compiled_quirks: false,
        };
        link.freewheel_state(shafts)?;
        Some(link)
    }

    /// [Link::freewheel] with the last tooth of the compiled `ChShaftsFreewheel::GetLastTooth`
    /// (ChShaftsFreewheel.cpp:123): `phase + step floor((record - phase) / step)` without a tolerance. A pitch and a phase
    /// of 0.1 rad and a record of 0.3 rad give the tooth at 0.2 rad there, although the third tooth has been reached.
    pub fn freewheel_compiled(
        a: usize,
        b: usize,
        forward: bool,
        pitch: f64,
        phase: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let mut link = Self::freewheel(a, b, forward, pitch, phase, shafts)?;
        if let Self::Freewheel {
            compiled_quirks, ..
        } = &mut link
        {
            *compiled_quirks = true;
        }
        link.freewheel_state(shafts)?;
        Some(link)
    }

    /// Extreme relative angle and signed gap to the last tooth, both in
    /// radians. An immediate-lock clutch always has zero gap.
    pub fn freewheel_state(self, shafts: &[Shaft]) -> Option<(f64, f64)> {
        let Self::Freewheel { a, b, .. } = self else {
            return None;
        };
        if a == b {
            return None;
        }
        freewheel::evaluate(self, shafts.get(a)?.angle - shafts.get(b)?.angle)
    }

    /// Capture the current angles as the unloaded configuration. The signed
    /// ratio is speed_b / speed_a at zero slip. Supply stiffness in N·m/rad
    /// and damping in N·m·s/rad. For tangential tooth stiffness K in N/m,
    /// use K times the squared pitch radius of gear B. The stiffness must be positive here; only
    /// [Link::elastic_gear] makes a pure damper.
    pub fn compliant_gear(
        a: usize,
        b: usize,
        ratio: f64,
        stiffness: f64,
        damping: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let phase_a = shafts.get(a)?.angle;
        let phase_b = shafts.get(b)?.angle;
        if a == b
            || !valid_gear(ratio, stiffness, damping)
            || stiffness <= 0.
            || !phase_a.is_finite()
            || !phase_b.is_finite()
        {
            return None;
        }
        Some(Self::CompliantGear {
            a,
            b,
            ratio,
            stiffness,
            damping,
            phase_a,
            phase_b,
            compiled_quirks: false,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidStep,
    InvalidShaft(usize),
    InvalidLink(usize),
    InvalidConverter(usize),
    InvalidEngine(usize),
    InvalidTransmission(usize),
    World(crate::physics::Error),
    Solve(SolveError),
    NoConvergence,
    Overflow,
}

/// Step shafts and commit freewheel and linear clutch records only on success. Returns the
/// same per-link reaction multipliers as [step].
pub fn advance(shafts: &mut [Shaft], links: &mut [Link], dt: f64) -> Result<Vec<f64>, Error> {
    advance_train(shafts, links, &[], &[], dt, None)
}

enum StepDriver<'a> {
    Coupled(crate::coupled::Driver<'a>),
    Sweep(&'a mut sweep::Sweep),
}

impl checkpoint::Train {
    /// Apply engine and converter torques at the initial velocities, then solve
    /// all mechanical links together. A failed step leaves the train intact.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_with(dt, None)
    }
    pub(crate) fn step_with(
        &mut self,
        dt: f64,
        driver: Option<crate::coupled::Driver<'_>>,
    ) -> Result<(), Error> {
        self.step_dispatch(dt, driver.map(StepDriver::Coupled))
    }
    fn step_dispatch(&mut self, dt: f64, driver: Option<StepDriver<'_>>) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep);
        }
        if self.motion.is_empty() {
            self.step_mechanical(dt, driver)
        } else {
            self.step_tracked(dt, driver)
        }
    }
    fn step_mechanical(&mut self, dt: f64, driver: Option<StepDriver<'_>>) -> Result<(), Error> {
        // Decide all shifts from the same initial state. A failed solve
        // must not advance any gearbox clock or change its selected gear.
        let mut shifts = Vec::with_capacity(self.transmissions.len());
        for (i, gearbox) in self.transmissions.iter().enumerate() {
            let invalid = Error::InvalidTransmission(i);
            if !gearbox.valid(self.shafts.len()) {
                return Err(invalid);
            }
            let input = self.shafts[gearbox.shafts[0]];
            // A fixed input shaft reads its stored speed, as ChShaft::GetPosDt does.
            let (gear, elapsed) = gearbox.next(input.speed, dt).ok_or(invalid)?;
            let ratio = gearbox.ratio(gear).ok_or(invalid)?;
            shifts.push((gear, elapsed, ratio));
        }

        // ChShaftsGearbox transfers reaction to the housing. Express the
        // speed relation in its rotating frame using a planetary row.
        // Neutral contributes no constraint. Temporary rows follow user
        // links, preserving their handles and freewheel history indices.
        let count = self.links.len();
        for (gearbox, &(_, _, ratio)) in self.transmissions.iter().zip(&shifts) {
            if ratio != 0. {
                let [a, b, c] = gearbox.shafts;
                self.links.push(Link::Planetary {
                    a,
                    b,
                    c,
                    ratios: [ratio, -1., 1. - ratio],
                });
            }
        }
        let result = advance_train(
            &mut self.shafts,
            &mut self.links,
            &self.converters,
            &self.engines,
            dt,
            driver,
        );
        self.links.truncate(count);
        let mut reactions = result?;
        let mut row = count;
        for (gearbox, (gear, elapsed, ratio)) in self.transmissions.iter_mut().zip(shifts) {
            gearbox.gear = gear;
            gearbox.elapsed = elapsed;
            gearbox.output_torque = if ratio == 0. {
                0.
            } else {
                row += 1;
                -reactions[row - 1]
            };
        }
        reactions.truncate(count);
        self.reactions = reactions;
        Ok(())
    }
}

#[derive(Default)]
struct Updates {
    ratchets: Vec<(usize, f64)>,
    gears: Vec<(usize, PhasedGear)>,
    drives: Vec<(usize, DrivenMotor)>,
    planetaries: Vec<usize>,
    clutches: Vec<(usize, ClutchControl)>,
}

fn advance_train(
    shafts: &mut [Shaft],
    links: &mut [Link],
    converters: &[converter::Converter],
    engines: &[engine::Engine],
    dt: f64,
    driver: Option<StepDriver<'_>>,
) -> Result<Vec<f64>, Error> {
    let mut updates = Updates::default();
    let reactions = solve(shafts, links, converters, engines, dt, &mut updates, driver)?;
    for (id, m) in updates.drives {
        links[id] = Link::DrivenMotor(m);
    }
    for (id, gear) in updates.gears {
        links[id] = Link::PhasedGear(gear);
    }
    for id in updates.planetaries {
        if let Link::PhasedPlanetary(p) = &mut links[id] {
            p.reaction = reactions[id];
        }
    }
    for (i, mut next) in updates.clutches {
        if let Link::ControlledClutch { control, .. } = &mut links[i] {
            // Disabling removes the applied torque, but the Chrono clutch
            // getters keep their last observed values until re-enabled.
            if !next.settings.is_some_and(|s| s.disabled) {
                next.reaction = reactions[i];
            }
            *control = next;
        }
    }
    for (i, angle) in updates.ratchets {
        if let Link::Freewheel { record, .. } = &mut links[i] {
            *record = Some(angle);
        }
    }
    Ok(reactions)
}

/// Advance coupled shafts by dt seconds without changing link history.
/// Use [advance] for trains containing driven motors, phased links, ratchets or linear clutches. Returns the reaction multiplier
/// per link in N·m. For two-shaft links, the torque on B is minus the
/// multiplier and the torque on A is the multiplier times the gear ratio
/// (one for all non-gear pairs). Use [Link::planetary_torques] for three-shaft links.
/// For phased compliant gears the multiplier excludes the explicit tooth
/// loads. Fully grounded links return zero. Errors leave all shafts unchanged.
pub fn step(shafts: &mut [Shaft], links: &[Link], dt: f64) -> Result<Vec<f64>, Error> {
    solve(shafts, links, &[], &[], dt, &mut Updates::default(), None)
}

// Backward Euler for ChShaftsTorsionSpringDamper and elastic gears:
// lambda/dt = -k (twist + dt J v_new) - c J v_new. Put this law
// in the same impulse solve as the ideal gears, clutches and motors.
fn elastic_row(
    a: usize,
    b: usize,
    ratio: f64,
    twist: f64,
    stiffness: f64,
    damping: f64,
    dt: f64,
) -> Result<Constraint, Error> {
    let effective = dt * stiffness + damping;
    let bias = if stiffness == 0. {
        0.
    } else {
        twist * (stiffness / effective)
    };
    let compliance = 1. / (dt * effective);
    if !bias.is_finite() || !compliance.is_finite() || compliance <= 0. {
        return Err(Error::Overflow);
    }
    let mut row = Constraint::bilateral(vec![(a, ratio), (b, -1.)], bias);
    row.compliance = compliance;
    Ok(row)
}

fn solve(
    shafts: &mut [Shaft],
    links: &[Link],
    converters: &[converter::Converter],
    engines: &[engine::Engine],
    dt: f64,
    updates: &mut Updates,
    driver: Option<StepDriver<'_>>,
) -> Result<Vec<f64>, Error> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(Error::InvalidStep);
    }
    let sweep = matches!(driver, Some(StepDriver::Sweep(_)));
    let raw_rows = sweep || matches!(&driver, Some(StepDriver::Coupled(d)) if d.raw_rows());
    let warm_coupled = matches!(&driver, Some(StepDriver::Coupled(d)) if d.warm_start());
    let driven = matches!(&driver, Some(StepDriver::Coupled(d)) if d.tracked_momentum());
    let mut inverse = Vec::with_capacity(shafts.len());
    let mut free = Vec::with_capacity(shafts.len());
    for (i, shaft) in shafts.iter().enumerate() {
        if !shaft.valid() {
            return Err(Error::InvalidShaft(i));
        }
        if shaft.fixed {
            inverse.push(0.0);
            free.push(0.0);
        } else {
            inverse.push(1.0 / shaft.inertia);
            // ChSystem assembles M v + dt F before a VI sweep. Preserve
            // the existing free-velocity path for the other solvers.
            free.push(if driven {
                dt * shaft.torque
            } else if sweep {
                dt * shaft.torque + shaft.inertia * shaft.speed
            } else {
                shaft.speed + dt * shaft.torque / shaft.inertia
            });
        }
    }
    // Evaluate every load from the same initial speeds. Only trial
    // velocities change, so persistent external torques are preserved.
    let mut apply = |id: usize, torque: f64| {
        if !shafts[id].fixed {
            free[id] += if sweep || driven {
                dt * torque
            } else {
                dt * torque * inverse[id]
            };
            if !free[id].is_finite() {
                return Err(Error::Overflow);
            }
        }
        Ok(())
    };
    if let Some(StepDriver::Coupled(d)) = &driver {
        for &(shaft, t) in d.held {
            apply(shaft, t)?;
        }
    }
    for (i, engine) in engines.iter().enumerate() {
        let state = engine
            .evaluate_ordered(shafts, driven)
            .ok_or(Error::InvalidEngine(i))?;
        let [crank, block] = engine.shafts;
        if driven {
            for torque in [state.drive, state.loss] {
                apply(crank, torque)?;
                apply(block, -torque)?;
            }
        } else {
            apply(crank, state.torque)?;
            apply(block, -state.torque)?;
        }
    }
    for (i, converter) in converters.iter().enumerate() {
        let state = converter
            .evaluate_ordered(shafts, driven)
            .ok_or(Error::InvalidConverter(i))?;
        for (id, torque) in converter.shafts.into_iter().zip(state.torques) {
            apply(id, torque)?;
        }
    }
    let mut reactions = vec![0.0; links.len()];
    let mut rows = Vec::new();
    let mut active = Vec::new();
    for (i, &link) in links.iter().enumerate() {
        let (a, b, row) = match link {
            Link::DrivenMotor(mut m) => {
                if !m.valid(shafts.len()) {
                    return Err(Error::InvalidLink(i));
                }
                let [a, b] = m.shafts;
                let target = m.advance(shafts, dt).ok_or(Error::Overflow)?;
                updates.drives.push((i, m));
                if shafts[a].fixed && shafts[b].fixed {
                    continue;
                }
                if m.mode == MotorMode::Torque {
                    apply(a, target)?;
                    apply(b, -target)?;
                    reactions[i] = target;
                    continue;
                }
                (
                    a,
                    b,
                    motor::row(a, b, target, None, dt).ok_or(Error::Overflow)?,
                )
            }
            Link::Motor {
                a,
                b,
                mode,
                target,
                limit,
            } => {
                if a >= shafts.len() || b >= shafts.len() || a == b || !motor::valid(target, limit)
                {
                    return Err(Error::InvalidLink(i));
                }
                if shafts[a].fixed && shafts[b].fixed {
                    continue;
                }
                let speed = match mode {
                    MotorMode::Torque => {
                        // ChShaftsMotorLoad contributes to free velocities,
                        // so the other constraints can react to the load.
                        let torque = limit.map_or(target, |cap| target.clamp(-cap, cap));
                        apply(a, torque)?;
                        apply(b, -torque)?;
                        reactions[i] = torque;
                        continue;
                    }
                    MotorMode::Speed => target,
                    MotorMode::Position => {
                        // The command is sampled at t + dt. Inverting the
                        // position update keeps the angle unwrapped.
                        let relative = shafts[a].angle - shafts[b].angle;
                        (target - relative) / dt
                    }
                };
                (
                    a,
                    b,
                    motor::row(a, b, speed, limit, dt).ok_or(Error::Overflow)?,
                )
            }
            Link::Freewheel { a, b, forward, .. } => {
                let (record, gap) = link.freewheel_state(shafts).ok_or(Error::InvalidLink(i))?;
                updates.ratchets.push((i, record));
                // Require the predicted angle to stay on the allowed side
                // of the tooth. Keep the row oriented A-B in both cases so
                // its signed reaction is always the torque exerted on A.
                let bias = gap / dt;
                if !bias.is_finite() {
                    return Err(Error::Overflow);
                }
                // A penetrated tooth is recovered at 0.6 rad/s at most (ChShaftsFreewheel::IntLoadConstraint_C with the
                // default recovery speed of ChSystem). The free side of the gap is not limited.
                let bias = if forward {
                    bias.max(-0.6)
                } else {
                    bias.min(0.6)
                };
                let jacobian = vec![(a, 1.), (b, -1.)];
                let row = if forward {
                    Constraint::unilateral(jacobian, bias)
                } else {
                    Constraint::bounded(jacobian, bias, f64::NEG_INFINITY, 0.)
                };
                (a, b, row)
            }
            Link::PhasedGear(mut gear) => {
                if !gear.valid(shafts.len()) {
                    return Err(Error::InvalidLink(i));
                }
                let row = gear.prepare(shafts, dt)?;
                if !gear.valid(shafts.len()) {
                    return Err(Error::Overflow);
                }
                let [a, b] = gear.shafts;
                apply(a, gear.loads[0])?;
                apply(b, gear.loads[1])?;
                updates.gears.push((i, gear));
                (a, b, row)
            }
            Link::PhasedPlanetary(_) | Link::Planetary { .. } => {
                let ([a, b, c], ratios, bias) = match link {
                    Link::PhasedPlanetary(p) => {
                        if !p.valid(shafts.len()) {
                            return Err(Error::InvalidLink(i));
                        }
                        if p.disabled {
                            continue;
                        }
                        updates.planetaries.push(i);
                        (
                            p.shafts,
                            p.ratios,
                            p.bias(shafts, dt).ok_or(Error::Overflow)?,
                        )
                    }
                    Link::Planetary { a, b, c, ratios }
                        if valid_planetary(a, b, c, ratios, shafts.len()) =>
                    {
                        ([a, b, c], ratios, 0.)
                    }
                    _ => return Err(Error::InvalidLink(i)),
                };
                // Fixed shafts have zero velocity. Normalize the remaining
                // row so changing the common ratio scale does not affect
                // the solver tolerance or square extreme coefficients.
                let mut terms: Vec<_> = [a, b, c]
                    .into_iter()
                    .zip(ratios)
                    .filter(|&(id, r)| !shafts[id].fixed && r != 0.)
                    .collect();
                if !terms.is_empty() {
                    // Explicit Chrono sweeps measure raw row violations.
                    let scale = if raw_rows {
                        1.
                    } else {
                        terms.iter().map(|(_, r)| r.abs()).fold(0., f64::max)
                    };
                    for (_, r) in &mut terms {
                        *r /= scale;
                    }
                    rows.push(Constraint::bilateral(terms, bias / scale));
                    active.push((i, scale));
                }
                continue;
            }
            Link::Gear { a, b, ratio } => {
                if !ratio.is_finite() || ratio == 0.0 {
                    return Err(Error::InvalidLink(i));
                }
                (
                    a,
                    b,
                    Constraint::bilateral(vec![(a, ratio), (b, -1.0)], 0.0),
                )
            }
            Link::TorsionLoad { a, b, .. } => {
                let torque = link
                    .torsion_state(shafts)
                    .ok_or(Error::InvalidLink(i))?
                    .torque;
                apply(a, torque)?;
                apply(b, -torque)?;
                if !shafts[a].fixed || !shafts[b].fixed {
                    reactions[i] = torque;
                }
                continue;
            }
            Link::Torsion {
                a,
                b,
                stiffness,
                damping,
                rest,
            } => {
                if a >= shafts.len()
                    || b >= shafts.len()
                    || a == b
                    || !torsion::valid(stiffness, damping, rest)
                {
                    return Err(Error::InvalidLink(i));
                }
                if stiffness == 0. && damping == 0. {
                    continue;
                }
                let twist = shafts[a].angle - shafts[b].angle - rest;
                (a, b, elastic_row(a, b, 1., twist, stiffness, damping, dt)?)
            }
            Link::CompliantGear {
                a,
                b,
                ratio,
                stiffness,
                damping,
                phase_a,
                phase_b,
                compiled_quirks,
            } => {
                if a >= shafts.len()
                    || b >= shafts.len()
                    || !valid_gear(ratio, stiffness, damping)
                    || !phase_a.is_finite()
                    || !phase_b.is_finite()
                {
                    return Err(Error::InvalidLink(i));
                }
                if compiled_quirks {
                    // ChTimestepperEulerImplicitLinearized solves (M + dt R + dt² K) v = M v0 + dt Q with Q from the last
                    // ComputeQ: the damper acts at the start speeds (a fixed shaft's stored speed included, B's plus
                    // 1e-8) as well as at the end speeds through dt R. The row below holds the spring and the end
                    // speeds; this explicit damper torque is the rest.
                    let state = link
                        .compliant_gear_state(shafts)
                        .ok_or(Error::InvalidLink(i))?;
                    let torque = damping * state.rate;
                    apply(a, ratio * torque)?;
                    apply(b, -torque)?;
                }
                let slip = ratio * (shafts[a].angle - phase_a) - (shafts[b].angle - phase_b);
                (
                    a,
                    b,
                    elastic_row(a, b, ratio, slip, stiffness, damping, dt)?,
                )
            }
            Link::ControlledClutch {
                a,
                b,
                capacity,
                modulation,
                mut control,
            } => {
                if a >= shafts.len()
                    || b >= shafts.len()
                    || a == b
                    || !capacity.is_finite()
                    || capacity < 0.
                    || !(0.0..=1.).contains(&modulation)
                    || !control.valid()
                {
                    return Err(Error::InvalidLink(i));
                }
                let (angle, speed) =
                    linear_clutch::relative(shafts[a], shafts[b]).ok_or(Error::Overflow)?;
                let low = control.settings.map_or(-capacity, |s| s.backward) * modulation;
                let high = capacity * modulation;
                let linear = control.settings.is_none_or(|s| s.linear);
                let disabled = control.settings.is_some_and(|s| s.disabled);
                if disabled || !linear {
                    control.reset_decision();
                } else {
                    control.decide([low, high], angle, speed);
                }
                updates.clutches.push((i, control));
                if disabled || (shafts[a].fixed && shafts[b].fixed) {
                    continue;
                }
                if (sweep || warm_coupled) && linear {
                    return Err(Error::InvalidLink(i));
                }
                if !linear {
                    if !(low * dt).is_finite() || !(high * dt).is_finite() {
                        return Err(Error::Overflow);
                    }
                    (
                        a,
                        b,
                        Constraint::bounded(vec![(a, 1.), (b, -1.)], 0., low * dt, high * dt),
                    )
                } else if let Some(held) = control.lock {
                    // ChShaftsClutch::LoadConstraintJacobians regularizes a
                    // stuck direct-solver row in proportion to inverse inertia.
                    let bias = ((angle - held) / dt).clamp(-0.6, 0.6);
                    let mut row = Constraint::bilateral(vec![(a, 1.), (b, -1.)], bias);
                    row.compliance = 1e-8 * (inverse[a] + inverse[b]);
                    (a, b, row)
                } else {
                    let torque = if control.direction > 0 { low } else { high };
                    apply(a, torque)?;
                    apply(b, -torque)?;
                    reactions[i] = torque;
                    continue;
                }
            }
            Link::Clutch {
                a,
                b,
                capacity,
                modulation,
            } => {
                let limit = capacity * modulation * dt;
                if !limit.is_finite() || capacity < 0.0 || !(0.0..=1.0).contains(&modulation) {
                    return Err(Error::InvalidLink(i));
                }
                (
                    a,
                    b,
                    Constraint::bounded(vec![(a, 1.0), (b, -1.0)], 0.0, -limit, limit),
                )
            }
        };
        if a >= shafts.len() || b >= shafts.len() || a == b {
            return Err(Error::InvalidLink(i));
        }
        if !shafts[a].fixed || !shafts[b].fixed {
            active.push((i, 1.));
            rows.push(row);
        }
    }

    let velocity = if let Some(driver) = driver {
        match driver {
            StepDriver::Coupled(driver) => {
                if driven {
                    for ((v, m), s) in free.iter_mut().zip(&inverse).zip(shafts.iter()) {
                        *v = (*v + s.inertia * s.speed) * m;
                    }
                }
                driver.solve(shafts, &inverse, &free, &mut rows, &active, dt)?
            }
            StepDriver::Sweep(driver) => {
                driver.solve(shafts, &inverse, &free, &mut rows, &active, dt)?
            }
        }
    } else {
        let solver = Psor {
            tolerance: 1e-10,
            max_iterations: 500,
            ..Psor::default()
        };
        let result = solver
            .solve(&inverse, &free, &mut rows)
            .map_err(Error::Solve)?;
        if !result.converged {
            return Err(Error::NoConvergence);
        }
        result.velocity
    };
    for ((i, scale), row) in active.into_iter().zip(rows) {
        reactions[i] = if driven {
            (row.lambda * dt.recip()) / scale
        } else {
            (row.lambda / dt) / scale
        };
        if !reactions[i].is_finite()
            || (row.lambda != 0. && reactions[i] == 0. && scale != 1.)
            || matches!(links[i],Link::PhasedGear(g) if !(g.ratio*reactions[i]).is_finite())
            || (matches!(links[i], Link::Planetary { .. } | Link::PhasedPlanetary(_))
                && links[i].planetary_torques(reactions[i]).is_none())
        {
            return Err(Error::Overflow);
        }
    }
    if shafts
        .iter()
        .zip(&velocity)
        .any(|(s, v)| !(s.angle + dt * v).is_finite())
    {
        return Err(Error::Overflow);
    }
    for (i, control) in &mut updates.clutches {
        if let Some(settings) = &mut control.settings {
            let Link::ControlledClutch { a, b, .. } = links[*i] else {
                return Err(Error::InvalidLink(*i));
            };
            let acceleration = |k: usize| {
                if shafts[k].fixed {
                    0.
                } else {
                    (velocity[k] - shafts[k].speed) / dt
                }
            };
            let delta = acceleration(a) - acceleration(b);
            if !delta.is_finite() {
                return Err(Error::Overflow);
            }
            settings.acceleration = Some(delta);
        }
    }
    // Include both endpoints even when a single step crosses many teeth.
    // Check the trial state before committing any shaft or link changes.
    for (index, extreme) in &mut updates.ratchets {
        let mut trial = links[*index];
        if let Link::Freewheel {
            a,
            b,
            ref mut record,
            ..
        } = trial
        {
            *record = Some(*extreme);
            let angle = |id: usize| shafts[id].angle + dt * velocity[id];
            *extreme = freewheel::evaluate(trial, angle(a) - angle(b))
                .ok_or(Error::Overflow)?
                .0;
        }
    }
    // A fixed shaft keeps its angle and its stored speed, as a fixed ChShaft does. The constraint rows see it at rest;
    // the elements that read ChShaft::GetPosDt (torsion loads, engines, converters, the linear clutch law, the explicit
    // damper of the compiled elastic gear and the reported gear state) read the stored speed.
    for (shaft, speed) in shafts.iter_mut().zip(velocity) {
        if !shaft.fixed {
            shaft.speed = speed;
            shaft.angle += dt * speed;
        }
    }
    Ok(reactions)
}

mod sweep;
pub(crate) use sweep::seed_rows;
pub use sweep::{ShaftStep, ShaftSweep, ShaftVariable};
mod motion;
pub use motion::ShaftMotion;
mod linear_clutch;
pub use linear_clutch::{ClutchControl, ClutchState, LinearClutchState};
pub mod automatic;
pub mod checkpoint;
pub mod converter;
pub mod engine;
mod freewheel;
pub use freewheel::{ratcheting_step, FreewheelState};
mod system_freewheel;
pub use system_freewheel::{FreewheelSolver, SystemFreewheel};
mod custom_load;
pub use custom_load::{ShaftCoupling, ShaftShaftTorque, ShaftsLoad};
mod gear_network;
pub use gear_network::{GearNetwork, NetworkReport};
mod gear_chain;
pub use gear_chain::{GearChain, GearMesh};
mod gear_pair;
pub use gear_pair::{ElasticGear, GearPair, GearState};
mod drive;
pub use drive::{DrivenMotor, DrivenMotorState, MotorFunction, SetpointState, SpeedReference};
mod motor;
pub use motor::MotorMode;
mod phase;
pub use phase::{GearMode, PhasedGear, PhasedGearState, PhasedPlanetary, PhasedPlanetaryState};
mod planetary;
mod torsion;
pub use torsion::{TorqueState, TorsionSettings, TorsionState};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_maps_interpolate_across_extreme_values() {
        let map = [[-f64::MAX, f64::MAX], [f64::MAX, -f64::MAX]];
        assert_eq!(lookup(&map, 0.), 0.);
        assert_eq!(lookup(&map, -f64::MAX), f64::MAX);
        assert_eq!(lookup(&map, f64::MAX), -f64::MAX);
    }

    const SHAFT: Shaft = Shaft {
        inertia: 1.0,
        angle: 0.0,
        speed: 0.0,
        torque: 0.0,
        fixed: false,
    };

    #[test]
    fn reversed_gear_reflects_output_inertia() {
        let mut shafts = [
            Shaft {
                torque: 10.0,
                ..SHAFT
            },
            SHAFT,
        ];
        let links = [Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.0,
        }];
        let reaction = step(&mut shafts, &links, 0.5).unwrap();
        // Reflected inertia is 1 + 2² = 5. Acceleration is 2 rad/s².
        assert_eq!(reaction, [4.0]);
        assert_eq!(shafts[0].speed, 1.0);
        assert_eq!(shafts[1].speed, -2.0);
        assert_eq!(shafts[1].angle, -1.0);
    }

    #[test]
    fn clutch_slips_then_sticks_without_reversing() {
        let mut shafts = [
            Shaft {
                speed: 3.0,
                ..SHAFT
            },
            SHAFT,
        ];
        let links = [Link::Clutch {
            a: 0,
            b: 1,
            capacity: 4.0,
            modulation: 0.5,
        }];
        assert_eq!(step(&mut shafts, &links, 0.5).unwrap(), [-2.0]);
        assert_eq!([shafts[0].speed, shafts[1].speed], [2.0, 1.0]);
        assert_eq!(step(&mut shafts, &links, 0.5).unwrap(), [-1.0]);
        assert_eq!([shafts[0].speed, shafts[1].speed], [1.5, 1.5]);
    }

    #[test]
    fn clutch_brakes_a_gear_train_against_ground() {
        let mut shafts = [
            Shaft {
                torque: 12.0,
                ..SHAFT
            },
            SHAFT,
            Shaft {
                fixed: true,
                ..SHAFT
            },
        ];
        let links = [
            Link::Gear {
                a: 0,
                b: 1,
                ratio: 1.0,
            },
            Link::Clutch {
                a: 1,
                b: 2,
                capacity: 4.0,
                modulation: 1.0,
            },
        ];
        let reaction = step(&mut shafts, &links, 0.5).unwrap();
        assert_eq!(reaction, [-8.0, -4.0]);
        assert_eq!(shafts.map(|s| s.speed), [2.0, 2.0, 0.0]);
    }

    #[test]
    fn invalid_link_and_overflow_leave_state_intact() {
        let mut shafts = [Shaft {
            speed: f64::MAX,
            ..SHAFT
        }];
        let initial = shafts;
        let bad = Link::Gear {
            a: 0,
            b: 2,
            ratio: 2.0,
        };
        assert_eq!(step(&mut shafts, &[bad], 1.0), Err(Error::InvalidLink(0)));
        assert_eq!(step(&mut shafts, &[], 2.0), Err(Error::Overflow));
        assert_eq!(shafts, initial);
    }

    #[test]
    fn compliant_gear_matches_chrono_static_deflection_and_reaction() {
        // utest_CH_gears.cpp, test 4. Use the same tooth geometry and both
        // undamped and stiffness-proportional damping configurations.
        let radius_a = 4.;
        let radius_b = 2.;
        let tangent = 1e6 * 20_f64.to_radians().cos().powi(2) * 10_f64.to_radians().cos().powi(2);
        let stiffness = tangent * radius_b * radius_b;
        for damping in [0., 0.01 * stiffness] {
            let mut shafts = [
                Shaft {
                    fixed: true,
                    inertia: 100.,
                    ..SHAFT
                },
                Shaft {
                    torque: 1000.,
                    inertia: 314.,
                    ..SHAFT
                },
            ];
            let link =
                Link::compliant_gear(0, 1, -radius_a / radius_b, stiffness, damping, &shafts)
                    .unwrap();
            let mut reaction = 0.;
            for _ in 0..80 {
                reaction = step(&mut shafts, &[link], 0.05).unwrap()[0];
            }
            assert!((reaction - 1000.).abs() < 1e-8);
            assert!((reaction / radius_b - 500.).abs() < 1e-8);
            assert!((shafts[1].angle - 1000. / stiffness).abs() < 1e-12);
            assert_eq!(shafts[0].angle, 0.);
        }
    }

    #[test]
    fn compliant_gear_uses_initial_phase_and_implicit_damping() {
        let mut shafts = [
            Shaft {
                angle: 1.,
                speed: 2.,
                ..SHAFT
            },
            Shaft {
                angle: 0.25,
                speed: 1.,
                ..SHAFT
            },
        ];
        let link = Link::compliant_gear(0, 1, -2., 50., 5., &shafts).unwrap();
        let reaction = step(&mut shafts, &[link], 0.1).unwrap()[0];
        // J v_free = -5, J M^-1 J^T = 5 and dt (k dt + c) = 1.
        assert!((reaction - 5. / 0.6).abs() < 1e-12);
        let slip = -2. * (shafts[0].angle - 1.) - (shafts[1].angle - 0.25);
        let rate = -2. * shafts[0].speed - shafts[1].speed;
        assert!((reaction + 50. * slip + 5. * rate).abs() < 1e-12);
        assert!((shafts[0].speed - (2. - 0.2 * reaction)).abs() < 1e-12);
        assert!((shafts[1].speed - (1. - 0.1 * reaction)).abs() < 1e-12);
    }

    #[test]
    fn invalid_compliance_is_rejected_before_stepping() {
        let mut shafts = [SHAFT; 2];
        assert!(Link::compliant_gear(0, 1, 1., 0., 1., &shafts).is_none());
        assert!(Link::compliant_gear(0, 1, 1., 1., -1., &shafts).is_none());
        assert!(Link::compliant_gear(0, 2, 1., 1., 0., &shafts).is_none());
        let invalid = Link::CompliantGear {
            a: 0,
            b: 1,
            ratio: 1.,
            stiffness: 1.,
            damping: 1.,
            phase_a: f64::NAN,
            phase_b: 0.,
            compiled_quirks: false,
        };
        assert_eq!(
            step(&mut shafts, &[invalid], 0.1),
            Err(Error::InvalidLink(0))
        );
        assert_eq!(shafts, [SHAFT; 2]);
    }
}
