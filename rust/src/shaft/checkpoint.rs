//! Portable snapshots of a shaft train including gear phases, ratchets and direct clutch history.
use super::{
    automatic::Automatic, converter::Converter, engine::Engine, valid_gear, valid_planetary, Link,
    MotorMode, Shaft,
};
use crate::archive::{Reader, Writer};
use std::collections::BTreeMap;

const MOTION_TAG: [u8; 4] = *b"SHFM";
const TAG: [u8; 4] = *b"SHFT";
const CONVERTER_TAG: [u8; 4] = *b"SHFC";
const ENGINE_TAG: [u8; 4] = *b"SHFE";
const AUTOMATIC_TAG: [u8; 4] = *b"SHFA";

#[derive(Clone, Debug, Default)]
pub struct Train {
    pub shafts: Vec<Shaft>,
    /// Opt-in ChShaft controls and acceleration, keyed by shaft ID.
    pub motion: BTreeMap<usize, super::ShaftMotion>,
    pub links: Vec<Link>,
    pub converters: Vec<Converter>,
    pub engines: Vec<Engine>,
    pub transmissions: Vec<Automatic>,
    /// Last solved torque for each link present at the last successful step.
    pub reactions: Vec<f64>,
}

pub(crate) fn valid(link: Link, count: usize) -> bool {
    let (a, b, ok) = match link {
        Link::DrivenMotor(m) => return m.valid(count),
        Link::PhasedGear(g) => return g.valid(count),
        Link::PhasedPlanetary(p) => return p.valid(count),
        Link::Planetary { a, b, c, ratios } => return valid_planetary(a, b, c, ratios, count),
        Link::Motor {
            a,
            b,
            target,
            limit,
            ..
        } => (a, b, super::motor::valid(target, limit)),
        Link::TorsionLoad {
            a,
            b,
            stiffness,
            damping,
        } => (a, b, super::torsion::valid(stiffness, damping, 0.)),
        Link::Torsion {
            a,
            b,
            stiffness,
            damping,
            rest,
        } => (a, b, super::torsion::valid(stiffness, damping, rest)),
        Link::Freewheel {
            a,
            b,
            pitch,
            phase,
            record,
            ..
        } => (a, b, super::freewheel::valid(pitch, phase, record)),
        Link::Gear { a, b, ratio } => (a, b, ratio.is_finite() && ratio != 0.),
        Link::CompliantGear {
            a,
            b,
            ratio,
            stiffness,
            damping,
            ..
        } => (a, b, valid_gear(ratio, stiffness, damping)),
        Link::ControlledClutch {
            a,
            b,
            capacity,
            modulation,
            control,
        } => (
            a,
            b,
            capacity.is_finite()
                && capacity >= 0.
                && (0.0..=1.).contains(&modulation)
                && control.valid(),
        ),
        Link::Clutch {
            a,
            b,
            capacity,
            modulation,
        } => (a, b, capacity >= 0. && (0.0..=1.0).contains(&modulation)),
    };
    a < count && b < count && a != b && ok
}

/// Save a train. Links appended since the last solve have no reaction yet.
pub fn save(shafts: &[Shaft], links: &[Link], reactions: &[f64]) -> Option<Vec<u8>> {
    Some(write_train(TAG, shafts, links, reactions)?.finish())
}

fn write_curve(w: &mut Writer, curve: &[[f64; 2]]) -> Option<()> {
    w.usize(curve.len())?;
    for &[x, y] in curve {
        w.f64(x)?;
        w.f64(y)?;
    }
    Some(())
}

/// Select the oldest format that represents the whole train. Each extension
/// requires its final section to be nonempty, even if earlier ones are empty.
pub fn save_train(train: &Train) -> Option<Vec<u8>> {
    let tag = if !train.motion.is_empty() {
        MOTION_TAG
    } else if !train.transmissions.is_empty() {
        AUTOMATIC_TAG
    } else if !train.engines.is_empty() {
        ENGINE_TAG
    } else if !train.converters.is_empty() {
        CONVERTER_TAG
    } else {
        return save(&train.shafts, &train.links, &train.reactions);
    };
    let mut w = write_train(tag, &train.shafts, &train.links, &train.reactions)?;
    w.usize(train.converters.len())?;
    for converter in &train.converters {
        if !converter.valid(train.shafts.len()) {
            return None;
        }
        for id in converter.shafts {
            w.usize(id)?;
        }
        write_curve(&mut w, &converter.capacity)?;
        write_curve(&mut w, &converter.torque_ratio)?;
    }
    if matches!(tag, ENGINE_TAG | AUTOMATIC_TAG | MOTION_TAG) {
        w.usize(train.engines.len())?;
        for engine in &train.engines {
            if !engine.valid(train.shafts.len()) {
                return None;
            }
            for id in engine.shafts {
                w.usize(id)?;
            }
            w.f64(engine.throttle)?;
            write_curve(&mut w, &engine.torque)?;
            write_curve(&mut w, &engine.losses)?;
        }
    }
    if matches!(tag, AUTOMATIC_TAG | MOTION_TAG) {
        w.usize(train.transmissions.len())?;
        for transmission in &train.transmissions {
            if !transmission.valid(train.shafts.len()) {
                return None;
            }
            for id in transmission.shafts {
                w.usize(id)?;
            }
            w.usize(transmission.forward.len())?;
            for &ratio in &transmission.forward {
                w.f64(ratio)?;
            }
            w.f64(transmission.reverse)?;
            w.f64(transmission.downshift)?;
            w.f64(transmission.upshift)?;
            w.f64(transmission.latency)?;
            w.i64(i64::from(transmission.gear))?;
            w.bool(transmission.automatic)?;
            w.f64(transmission.elapsed)?;
            w.f64(transmission.output_torque)?;
        }
    }
    if tag == MOTION_TAG {
        w.usize(train.motion.len())?;
        for (&id, m) in &train.motion {
            if id >= train.shafts.len() || !m.valid() {
                return None;
            }
            w.usize(id)?;
            w.f64(m.acceleration)?;
            w.bool(m.limit_speed)?;
            w.bool(m.sleeping_allowed)?;
            w.bool(m.sleeping)?;
            for v in [m.max_speed, m.sleep_time, m.sleep_min_speed, m.sleep_start] {
                w.f64(f64::from(v))?;
            }
        }
    }
    Some(w.finish())
}

fn write_train(
    tag: [u8; 4],
    shafts: &[Shaft],
    links: &[Link],
    reactions: &[f64],
) -> Option<Writer> {
    if reactions.len() > links.len() {
        return None;
    }
    let mut w = Writer::new(tag);
    w.usize(shafts.len())?;
    for s in shafts {
        if s.inertia <= 0. {
            return None;
        }
        w.f64(s.inertia)?;
        w.f64(s.angle)?;
        w.f64(s.speed)?;
        w.f64(s.torque)?;
        w.bool(s.fixed)?;
    }
    w.usize(links.len())?;
    for &link in links {
        if !valid(link, shafts.len()) {
            return None;
        }
        match link {
            Link::DrivenMotor(m) => {
                // The original record carries phase only. Keep that encoding
                // for zero rate and for position and load motors.
                w.u8(if m.phase_rate == 0. { 12 } else { 13 })?;
                for i in m.shafts {
                    w.usize(i)?;
                }
                w.u8(match m.mode {
                    MotorMode::Speed => 0,
                    MotorMode::Position => 1,
                    MotorMode::Torque => 2,
                })?;
                let (kind, values) = m.function.packed();
                w.u8(kind)?;
                for v in values {
                    w.f64(v)?;
                }
                w.f64(m.time)?;
                w.f64(m.offset)?;
                w.f64(m.integrated)?;
                w.bool(m.avoid)?;
                if m.phase_rate != 0. {
                    w.f64(m.phase_rate)?;
                }
            }
            Link::PhasedGear(g) => {
                w.u8(9)?;
                for id in g.shafts {
                    w.usize(id)?;
                }
                for v in g.phases {
                    w.f64(v)?;
                }
                w.f64(g.ratio)?;
                w.bool(g.avoid)?;
                w.bool(g.compliant)?;
                w.f64(g.stiffness)?;
                w.f64(g.damping)?;
                w.bool(g.previous.is_some())?;
                if let Some(previous) = g.previous {
                    w.f64(previous)?;
                }
                w.f64(g.compliance)?;
                for v in g.loads {
                    w.f64(v)?;
                }
            }
            Link::PhasedPlanetary(p) => {
                w.u8(10)?;
                for id in p.shafts {
                    w.usize(id)?;
                }
                for v in p.phases {
                    w.f64(v)?;
                }
                for v in p.ratios {
                    w.f64(v)?;
                }
                w.bool(p.avoid)?;
                w.bool(p.disabled)?;
                w.f64(p.reaction)?;
            }
            Link::Gear { a, b, ratio } => {
                w.u8(0)?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(ratio)?;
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
                // Tag 14 for the compiled quirks (not read by older readers).
                w.u8(if compiled_quirks { 14 } else { 1 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(ratio)?;
                w.f64(stiffness)?;
                w.f64(damping)?;
                w.f64(phase_a)?;
                w.f64(phase_b)?;
            }
            Link::ControlledClutch {
                a,
                b,
                capacity,
                modulation,
                control,
            } => {
                w.u8(if control.settings.is_some() { 8 } else { 7 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(capacity)?;
                w.f64(modulation)?;
                w.u8((control.direction + 1) as u8)?;
                w.u8((control.overload + 1) as u8)?;
                w.bool(control.lock.is_some())?;
                if let Some(angle) = control.lock {
                    w.f64(angle)?;
                }
                w.f64(control.reaction)?;
                if let Some(settings) = control.settings {
                    w.f64(settings.backward)?;
                    w.bool(settings.linear)?;
                    w.bool(settings.disabled)?;
                    w.bool(settings.acceleration.is_some())?;
                    if let Some(acceleration) = settings.acceleration {
                        w.f64(acceleration)?;
                    }
                }
            }
            Link::Clutch {
                a,
                b,
                capacity,
                modulation,
            } => {
                w.u8(2)?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(capacity)?;
                w.f64(modulation)?;
            }
            Link::Planetary { a, b, c, ratios } => {
                w.u8(3)?;
                w.usize(a)?;
                w.usize(b)?;
                w.usize(c)?;
                for ratio in ratios {
                    w.f64(ratio)?;
                }
            }
            Link::Freewheel {
                a,
                b,
                forward,
                pitch,
                phase,
                record,
                compiled_quirks,
            } => {
                // Tag 15 for the compiled quirks (not read by older readers).
                w.u8(if compiled_quirks { 15 } else { 4 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.bool(forward)?;
                w.f64(pitch)?;
                w.f64(phase)?;
                w.bool(record.is_some())?;
                if let Some(angle) = record {
                    w.f64(angle)?;
                }
            }
            Link::Motor {
                a,
                b,
                mode,
                target,
                limit,
            } => {
                w.u8(5)?;
                w.usize(a)?;
                w.usize(b)?;
                w.u8(match mode {
                    MotorMode::Speed => 0,
                    MotorMode::Position => 1,
                    MotorMode::Torque => 2,
                })?;
                w.f64(target)?;
                w.bool(limit.is_some())?;
                if let Some(value) = limit {
                    w.f64(value)?;
                }
            }
            Link::TorsionLoad {
                a,
                b,
                stiffness,
                damping,
            } => {
                w.u8(11)?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(stiffness)?;
                w.f64(damping)?;
            }
            Link::Torsion {
                a,
                b,
                stiffness,
                damping,
                rest,
            } => {
                w.u8(6)?;
                w.usize(a)?;
                w.usize(b)?;
                w.f64(stiffness)?;
                w.f64(damping)?;
                w.f64(rest)?;
            }
        }
    }
    w.usize(reactions.len())?;
    for (&link, &reaction) in links.iter().zip(reactions) {
        w.f64(checked_reaction(link, reaction)?)?;
    }
    Some(w)
}

fn checked_reaction(link: Link, multiplier: f64) -> Option<f64> {
    let ok = match link {
        Link::PhasedGear(g) => (g.ratio * multiplier).is_finite(),
        Link::PhasedPlanetary(p) => p.ratios.iter().all(|r| (r * multiplier).is_finite()),
        _ => true,
    };
    ok.then_some(multiplier)
}

fn read_curve(r: &mut Reader<'_>) -> Option<Vec<[f64; 2]>> {
    let count = r.count(16)?;
    let mut points = Vec::new();
    points.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        points.push([r.f64()?, r.f64()?]);
    }
    Some(points)
}

/// Decode a complete train. The saved phases preserve stored elastic energy.
pub fn load(bytes: &[u8]) -> Option<Train> {
    let (tag, mut r) = [TAG, CONVERTER_TAG, ENGINE_TAG, AUTOMATIC_TAG, MOTION_TAG]
        .into_iter()
        .find_map(|tag| Reader::new(bytes, tag).map(|reader| (tag, reader)))?;
    let mut train = Train::default();
    for _ in 0..r.count(4 * 8 + 1)? {
        let s = Shaft {
            inertia: r.f64()?,
            angle: r.f64()?,
            speed: r.f64()?,
            torque: r.f64()?,
            fixed: r.bool()?,
        };
        if s.inertia <= 0. {
            return None;
        }
        train.shafts.push(s);
    }
    // The shortest link record is an ideal gear.
    for _ in 0..r.count(1 + 2 * 4 + 8)? {
        let kind = r.u8()?;
        let a = r.usize()?;
        let b = r.usize()?;
        let link = match kind {
            12 | 13 => Link::DrivenMotor(super::DrivenMotor {
                shafts: [a, b],
                mode: match r.u8()? {
                    0 => MotorMode::Speed,
                    1 => MotorMode::Position,
                    2 => MotorMode::Torque,
                    _ => return None,
                },
                function: super::MotorFunction::unpack(
                    r.u8()?,
                    [r.f64()?, r.f64()?, r.f64()?, r.f64()?],
                )?,
                time: r.f64()?,
                offset: r.f64()?,
                integrated: r.f64()?,
                avoid: r.bool()?,
                phase_rate: if kind == 13 {
                    r.f64().filter(|v| *v != 0.)?
                } else {
                    0.
                },
            }),
            9 => Link::PhasedGear(super::PhasedGear {
                shafts: [a, b],
                phases: [r.f64()?, r.f64()?],
                ratio: r.f64()?,
                avoid: r.bool()?,
                compliant: r.bool()?,
                stiffness: r.f64()?,
                damping: r.f64()?,
                previous: if r.bool()? { Some(r.f64()?) } else { None },
                compliance: r.f64()?,
                loads: [r.f64()?, r.f64()?],
            }),
            10 => Link::PhasedPlanetary(super::PhasedPlanetary {
                shafts: [a, b, r.usize()?],
                phases: [r.f64()?, r.f64()?, r.f64()?],
                ratios: [r.f64()?, r.f64()?, r.f64()?],
                avoid: r.bool()?,
                disabled: r.bool()?,
                reaction: r.f64()?,
            }),
            0 => Link::Gear {
                a,
                b,
                ratio: r.f64()?,
            },
            tag @ (1 | 14) => Link::CompliantGear {
                a,
                b,
                ratio: r.f64()?,
                stiffness: r.f64()?,
                damping: r.f64()?,
                phase_a: r.f64()?,
                phase_b: r.f64()?,
                compiled_quirks: tag == 14,
            },
            7 | 8 => Link::ControlledClutch {
                a,
                b,
                capacity: r.f64()?,
                modulation: r.f64()?,
                control: super::ClutchControl {
                    direction: i8::try_from(r.u8()?).ok()? - 1,
                    overload: i8::try_from(r.u8()?).ok()? - 1,
                    lock: if r.bool()? { Some(r.f64()?) } else { None },
                    reaction: r.f64()?,
                    settings: if kind == 8 {
                        Some(super::linear_clutch::Settings {
                            backward: r.f64()?,
                            linear: r.bool()?,
                            disabled: r.bool()?,
                            acceleration: if r.bool()? { Some(r.f64()?) } else { None },
                        })
                    } else {
                        None
                    },
                },
            },
            2 => Link::Clutch {
                a,
                b,
                capacity: r.f64()?,
                modulation: r.f64()?,
            },
            3 => Link::Planetary {
                a,
                b,
                c: r.usize()?,
                ratios: [r.f64()?, r.f64()?, r.f64()?],
            },
            tag @ (4 | 15) => Link::Freewheel {
                a,
                b,
                forward: r.bool()?,
                pitch: r.f64()?,
                phase: r.f64()?,
                record: if r.bool()? { Some(r.f64()?) } else { None },
                compiled_quirks: tag == 15,
            },
            5 => Link::Motor {
                a,
                b,
                mode: match r.u8()? {
                    0 => MotorMode::Speed,
                    1 => MotorMode::Position,
                    2 => MotorMode::Torque,
                    _ => return None,
                },
                target: r.f64()?,
                limit: if r.bool()? { Some(r.f64()?) } else { None },
            },
            11 => Link::TorsionLoad {
                a,
                b,
                stiffness: r.f64()?,
                damping: r.f64()?,
            },
            6 => Link::Torsion {
                a,
                b,
                stiffness: r.f64()?,
                damping: r.f64()?,
                rest: r.f64()?,
            },
            _ => return None,
        };
        if !valid(link, train.shafts.len()) {
            return None;
        }
        train.links.push(link);
    }
    let count = r.count(8)?;
    if count > train.links.len() {
        return None;
    }
    for &link in &train.links[..count] {
        train.reactions.push(checked_reaction(link, r.f64()?)?);
    }
    if tag != TAG {
        // Three shaft indices plus two curve lengths, before any samples.
        let count = r.count(5 * 4)?;
        if tag == CONVERTER_TAG && count == 0 {
            return None;
        }
        for _ in 0..count {
            let converter = Converter {
                shafts: [r.usize()?, r.usize()?, r.usize()?],
                capacity: read_curve(&mut r)?,
                torque_ratio: read_curve(&mut r)?,
            };
            if !converter.valid(train.shafts.len()) {
                return None;
            }
            train.converters.push(converter);
        }
    }
    if matches!(tag, ENGINE_TAG | AUTOMATIC_TAG | MOTION_TAG) {
        // Two shaft indices, throttle and two curve lengths.
        let count = r.count(4 * 4 + 8)?;
        if tag == ENGINE_TAG && count == 0 {
            return None;
        }
        for _ in 0..count {
            let engine = Engine {
                shafts: [r.usize()?, r.usize()?],
                throttle: r.f64()?,
                torque: read_curve(&mut r)?,
                losses: read_curve(&mut r)?,
            };
            if !engine.valid(train.shafts.len()) {
                return None;
            }
            train.engines.push(engine);
        }
    }
    if matches!(tag, AUTOMATIC_TAG | MOTION_TAG) {
        // Three indices, ratio count, six floats, signed gear and mode.
        let count = r.count(4 * 4 + 7 * 8 + 1)?;
        if count == 0 && tag == AUTOMATIC_TAG {
            return None;
        }
        for _ in 0..count {
            let shafts = [r.usize()?, r.usize()?, r.usize()?];
            let n = r.count(8)?;
            let mut forward = Vec::new();
            forward.try_reserve_exact(n).ok()?;
            for _ in 0..n {
                forward.push(r.f64()?);
            }
            let transmission = Automatic {
                shafts,
                forward,
                reverse: r.f64()?,
                downshift: r.f64()?,
                upshift: r.f64()?,
                latency: r.f64()?,
                gear: i32::try_from(r.i64()?).ok()?,
                automatic: r.bool()?,
                elapsed: r.f64()?,
                output_torque: r.f64()?,
            };
            if !transmission.valid(train.shafts.len()) {
                return None;
            }
            train.transmissions.push(transmission);
        }
    }
    if tag == MOTION_TAG {
        fn setting(r: &mut Reader<'_>) -> Option<f32> {
            let v = r.f64()?;
            let f = v as f32;
            (f64::from(f) == v).then_some(f)
        }
        let n = r.count(4 + 8 + 3 + 4 * 8)?;
        if n == 0 || n > train.shafts.len() {
            return None;
        }
        for _ in 0..n {
            let id = r.usize()?;
            if id >= train.shafts.len()
                || train
                    .motion
                    .last_key_value()
                    .is_some_and(|(&prev, _)| prev >= id)
            {
                return None;
            }
            let m = super::ShaftMotion {
                acceleration: r.f64()?,
                limit_speed: r.bool()?,
                sleeping_allowed: r.bool()?,
                sleeping: r.bool()?,
                max_speed: setting(&mut r)?,
                sleep_time: setting(&mut r)?,
                sleep_min_speed: setting(&mut r)?,
                sleep_start: setting(&mut r)?,
            };
            if !m.valid() {
                return None;
            }
            train.motion.insert(id, m);
        }
    }
    r.done().then_some(train)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shaft::{advance, step};

    const SHAFT: Shaft = Shaft {
        inertia: 1.,
        speed: 0.,
        angle: 0.,
        torque: 0.,
        fixed: false,
    };

    #[test]
    fn motion_records_require_ordered_unique_ids_and_exact_nonnegative_settings() {
        let snapshot = |ids: &[usize], limit: f64| {
            let mut w = write_train(MOTION_TAG, &[SHAFT; 2], &[], &[]).unwrap();
            for _ in 0..3 {
                w.usize(0).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.f64(0.).unwrap();
                for v in [true, true, false] {
                    w.bool(v).unwrap();
                }
                for v in [limit, 0.5, 0.25, 0.] {
                    w.f64(v).unwrap();
                }
            }
            w.finish()
        };
        for ids in [&[][..], &[0, 0], &[2], &[1, 0]] {
            assert!(load(&snapshot(ids, 1.)).is_none());
        }
        for limit in [-1., 0.1, f64::MAX] {
            assert!(load(&snapshot(&[0], limit)).is_none());
        }
        let bytes = snapshot(&[0, 1], 1.);
        assert_eq!(save_train(&load(&bytes).unwrap()).unwrap(), bytes);
    }

    #[test]
    fn transmission_state_round_trips_all_gears_and_replays() {
        let mut train = Train {
            shafts: vec![
                Shaft {
                    speed: 120.,
                    ..SHAFT
                },
                SHAFT,
                Shaft {
                    fixed: true,
                    ..SHAFT
                },
            ],
            transmissions: vec![Automatic {
                shafts: [0, 1, 2],
                forward: vec![0.25, 0.6],
                reverse: -0.2,
                downshift: 25.,
                upshift: 100.,
                latency: 0.5,
                gear: 1,
                automatic: true,
                elapsed: 0.49,
                output_torque: -30.,
            }],
            ..Train::default()
        };
        for gear in [-1, 0, 2, 1] {
            train.transmissions[0].gear = gear;
            train.transmissions[0].automatic = gear == 1;
            let bytes = save_train(&train).unwrap();
            assert!(Reader::new(&bytes, *b"SHFA").is_some());
            let restored = load(&bytes).unwrap();
            assert_eq!(restored.transmissions, train.transmissions);
            assert_eq!(save_train(&restored).unwrap(), bytes);
        }
        train.converters.push(Converter {
            shafts: [0, 1, 2],
            capacity: vec![[0., 12.], [1., 20.]],
            torque_ratio: vec![[0., 2.], [1., 1.]],
        });
        train.engines.push(Engine {
            shafts: [0, 2],
            torque: vec![[0., 5.], [200., 10.]],
            losses: vec![],
            throttle: 0.75,
        });
        let bytes = save_train(&train).unwrap();
        let mut restored = load(&bytes).unwrap();
        for _ in 0..3 {
            train.step(0.01).unwrap();
            restored.step(0.01).unwrap();
            assert_eq!(save_train(&restored).unwrap(), save_train(&train).unwrap());
        }
        assert_eq!(train.transmissions[0].gear, 2);
        train.transmissions[0].gear = 3;
        assert!(save_train(&train).is_none());
        train.transmissions.clear();
        assert!(Reader::new(&save_train(&train).unwrap(), *b"SHFE").is_some());
    }

    #[test]
    fn transmission_tag_requires_complete_records_and_valid_signed_gear() {
        let header = || {
            let mut w = write_train(AUTOMATIC_TAG, &[SHAFT; 3], &[], &[]).unwrap();
            w.usize(0).unwrap();
            w.usize(0).unwrap();
            w
        };
        assert!(load(&header().finish()).is_none());
        let mut empty = header();
        empty.usize(0).unwrap();
        assert!(load(&empty.finish()).is_none());
        for gear in [-2, 0, 1, 2, i64::MAX] {
            let mut w = header();
            w.usize(1).unwrap();
            for id in [0, 1, 2] {
                w.usize(id).unwrap();
            }
            w.usize(1).unwrap();
            for value in [0.25, -0.2, 25., 100., 0.5] {
                w.f64(value).unwrap();
            }
            w.i64(gear).unwrap();
            w.bool(true).unwrap();
            w.f64(0.25).unwrap();
            // The neutral record is deliberately truncated before output torque.
            if gear != 0 {
                w.f64(30.).unwrap();
            }
            assert_eq!(load(&w.finish()).is_some(), gear == 1);
        }
    }

    #[test]
    fn engines_replay_with_or_without_converters() {
        let mut train = Train {
            shafts: vec![
                Shaft {
                    speed: 12.,
                    ..SHAFT
                },
                SHAFT,
                Shaft {
                    fixed: true,
                    ..SHAFT
                },
            ],
            engines: vec![
                Engine {
                    shafts: [0, 2],
                    torque: vec![[0., 30.], [100., 60.]],
                    losses: vec![],
                    throttle: 0.75,
                },
                Engine {
                    shafts: [1, 2],
                    torque: vec![[0., 10.], [50., 20.]],
                    losses: vec![[0., 0.], [50., -5.]],
                    throttle: 0.25,
                },
            ],
            ..Train::default()
        };
        for with_converter in [false, true] {
            if with_converter {
                train.converters.push(Converter {
                    shafts: [0, 1, 2],
                    capacity: vec![[0., 12.], [1., 20.]],
                    torque_ratio: vec![[0., 2.2], [1., 1.]],
                });
            }
            let bytes = save_train(&train).unwrap();
            assert!(Reader::new(&bytes, *b"SHFE").is_some());
            let mut restored = load(&bytes).unwrap();
            assert_eq!(restored.engines, train.engines);
            assert_eq!(restored.converters, train.converters);
            let speed = train.shafts[0].speed;
            train.step(0.01).unwrap();
            restored.step(0.01).unwrap();
            assert_ne!(train.shafts[0].speed, speed);
            assert_eq!(save_train(&restored).unwrap(), save_train(&train).unwrap());
        }
        train.engines[0].throttle = 2.;
        assert!(save_train(&train).is_none());
        train.engines.clear();
        assert!(Reader::new(&save_train(&train).unwrap(), *b"SHFC").is_some());
    }

    #[test]
    fn engine_tag_rejects_missing_or_invalid_engine_sections() {
        let header = || {
            let mut w = write_train(ENGINE_TAG, &[SHAFT; 2], &[], &[]).unwrap();
            w.usize(0).unwrap();
            w
        };
        assert!(load(&header().finish()).is_none());
        let mut empty = header();
        empty.usize(0).unwrap();
        assert!(load(&empty.finish()).is_none());
        for (shaft, throttle, losses) in [(0, 0.5, 0), (1, -0.1, 0), (1, 0.5, 1)] {
            let mut w = header();
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            w.usize(shaft).unwrap();
            w.f64(throttle).unwrap();
            write_curve(&mut w, &[[0., 5.], [100., 10.]]).unwrap();
            w.usize(losses).unwrap();
            assert!(load(&w.finish()).is_none());
        }
    }

    #[test]
    fn converter_curves_round_trip_and_empty_trains_keep_legacy_bytes() {
        let mut train = Train {
            shafts: vec![SHAFT; 4],
            links: vec![Link::Gear {
                a: 1,
                b: 3,
                ratio: -2.,
            }],
            reactions: vec![1.25],
            converters: vec![],
            engines: vec![],
            transmissions: vec![],
            motion: BTreeMap::new(),
        };
        let legacy = save(&train.shafts, &train.links, &train.reactions).unwrap();
        assert_eq!(save_train(&train).unwrap(), legacy);
        assert!(load(&legacy).unwrap().converters.is_empty());
        let converter = Converter {
            shafts: [0, 1, 2],
            capacity: vec![[0., 12.], [0.5, 16.], [1., 20.]],
            torque_ratio: vec![[0., 2.2], [1., 1.]],
        };
        train.converters.push(converter.clone());
        train.converters.push(Converter {
            shafts: [3, 0, 2],
            ..converter
        });
        train.shafts[0].speed = 12.;
        let bytes = save_train(&train).unwrap();
        assert!(Reader::new(&bytes, TAG).is_none());
        let mut restored = load(&bytes).unwrap();
        assert_eq!(restored.converters, train.converters);
        assert_eq!(save_train(&restored).unwrap(), bytes);
        for end in 0..bytes.len() {
            assert!(load(&bytes[..end]).is_none());
        }
        train.step(0.01).unwrap();
        restored.step(0.01).unwrap();
        assert_ne!(train.shafts[0].speed, 12.);
        assert_eq!(save_train(&restored).unwrap(), save_train(&train).unwrap());
        train.converters[1].shafts[2] = 4;
        assert!(save_train(&train).is_none());
        train.converters[1].shafts[2] = 2;
        train.converters[0].capacity[1][0] = 0.;
        assert!(save_train(&train).is_none());
    }

    #[test]
    fn converter_tag_requires_complete_valid_curves_even_with_a_correct_checksum() {
        let header = || write_train(CONVERTER_TAG, &[SHAFT; 3], &[], &[]).unwrap();
        assert!(load(&header().finish()).is_none());
        let mut empty = header();
        empty.usize(0).unwrap();
        assert!(load(&empty.finish()).is_none());
        for (count, capacity, ratio) in [(2, 2, 2), (1, u32::MAX as usize, 2), (1, 2, 3), (1, 2, 2)]
        {
            let mut w = header();
            w.usize(count).unwrap();
            for id in [0, 1, 2] {
                w.usize(id).unwrap();
            }
            for n in [capacity, ratio] {
                w.usize(n).unwrap();
                // Duplicate abscissas also invalidate a structurally complete record.
                let end = if (count, capacity, ratio) == (1, 2, 2) {
                    0.
                } else {
                    1.
                };
                for value in [0., 2., end, 1.] {
                    w.f64(value).unwrap();
                }
            }
            assert!(load(&w.finish()).is_none());
        }
    }

    #[test]
    fn restored_train_continues_with_the_same_tooth_deflection() {
        let mut shafts = [
            Shaft {
                fixed: true,
                angle: 1.,
                ..SHAFT
            },
            Shaft {
                angle: -0.25,
                torque: 20.,
                ..SHAFT
            },
            SHAFT,
            Shaft { speed: 3., ..SHAFT },
        ];
        let links = [
            Link::compliant_gear(0, 1, -2., 500., 3., &shafts).unwrap(),
            Link::Gear {
                a: 1,
                b: 2,
                ratio: -0.5,
            },
            Link::Clutch {
                a: 2,
                b: 3,
                capacity: 2.,
                modulation: 0.5,
            },
        ];
        let empty = save(&shafts, &links, &[]).unwrap();
        assert!(load(&empty).unwrap().reactions.is_empty());
        let reactions = step(&mut shafts, &links, 0.01).unwrap();
        assert_ne!(shafts[1].angle, -0.25);
        let bytes = save(&shafts, &links, &reactions).unwrap();
        let mut train = load(&bytes).unwrap();
        assert_eq!(train.shafts, shafts);
        assert_eq!(train.reactions, reactions);
        assert_eq!(
            save(&train.shafts, &train.links, &train.reactions).unwrap(),
            bytes
        );
        for _ in 0..10 {
            let expected = step(&mut shafts, &links, 0.01).unwrap();
            assert_eq!(
                step(&mut train.shafts, &train.links, 0.01).unwrap(),
                expected
            );
            assert_eq!(train.shafts, shafts);
        }
    }

    // Hand-write a link record to exercise decoder validation independently.
    fn single_link_header(shaft_count: usize) -> Writer {
        let mut w = Writer::new(TAG);
        w.usize(shaft_count).unwrap();
        for _ in 0..shaft_count {
            for v in [1., 0., 0., 0.] {
                w.f64(v).unwrap();
            }
            w.bool(false).unwrap();
        }
        w.usize(1).unwrap();
        w
    }

    #[test]
    fn extended_clutch_requires_valid_directional_limits_and_mode() {
        let decode = |backward: f64, linear: bool, direction: u8, complete: bool| {
            let mut w = single_link_header(2);
            w.u8(8).unwrap();
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.f64(3.).unwrap();
            w.f64(0.5).unwrap();
            w.u8(direction).unwrap();
            w.u8(1).unwrap();
            w.bool(false).unwrap();
            w.f64(-0.5).unwrap();
            w.f64(backward).unwrap();
            w.bool(linear).unwrap();
            w.bool(false).unwrap();
            w.bool(true).unwrap();
            if complete {
                w.f64(6.).unwrap();
                w.usize(1).unwrap();
                w.f64(-0.5).unwrap();
            }
            load(&w.finish())
        };
        let state = decode(-1., true, 2, true).unwrap().clutch_state(0).unwrap();
        assert_eq!(state.limits, [-1., 3.]);
        assert!(state.slipping);
        assert_eq!(state.acceleration, Some(6.));
        assert!(decode(1., true, 2, true).is_none());
        assert!(decode(-1., false, 2, true).is_none());
        assert!(decode(-1., true, 2, false).is_none());
        assert!(decode(-1., false, 1, true).is_some());
    }

    #[test]
    fn linear_clutch_rejects_inconsistent_decisions() {
        let decode = |direction: u8, overload: u8, locked: bool, reaction: f64| {
            let mut w = single_link_header(2);
            w.u8(7).unwrap();
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            for v in [1., 1.] {
                w.f64(v).unwrap();
            }
            // Both signed flags use 0/1/2 for negative/zero/positive.
            w.u8(direction).unwrap();
            w.u8(overload).unwrap();
            w.bool(locked).unwrap();
            if locked {
                w.f64(0.25).unwrap();
            }
            w.f64(reaction).unwrap();
            w.usize(1).unwrap();
            w.f64(reaction).unwrap();
            load(&w.finish())
        };
        assert!(decode(2, 1, false, -1.).is_some());
        assert!(decode(0, 2, true, 2.).is_some());
        assert!(decode(1, 1, true, 0.).is_none()); // no initial decision
        assert!(decode(2, 2, false, -1.).is_none()); // overloaded while sliding
        assert!(decode(2, 1, false, 1.).is_none()); // accelerates in latched slip direction
        for bad in [3, 128, 255] {
            assert!(decode(bad, 1, false, 0.).is_none());
            assert!(decode(2, bad, true, 0.).is_none());
        }
    }

    #[test]
    fn direct_clutch_overload_survives_failure_restart_and_mode_selection() {
        let mut train = Train {
            shafts: vec![
                Shaft {
                    torque: 3.,
                    ..SHAFT
                },
                Shaft {
                    fixed: true,
                    ..SHAFT
                },
            ],
            links: vec![Link::Clutch {
                a: 0,
                b: 1,
                capacity: 1.,
                modulation: 1.,
            }],
            ..Train::default()
        };
        let legacy = save_train(&train).unwrap();
        assert!(train.set_linear_clutch(0, true));
        assert!(train.set_linear_clutch(0, false));
        assert_eq!(save_train(&train).unwrap(), legacy);
        assert!(train.set_linear_clutch(0, true));
        assert!(train.linear_clutch_state(0).is_none());
        assert!(!train.set_modulation(0, f64::NAN));
        assert!(!train.set_linear_clutch(1, true));
        for _ in 0..2 {
            train.step(0.01).unwrap();
            let held = train.linear_clutch_state(0).unwrap();
            assert!(!held.slipping && held.reaction < -2.99);
        }
        let checkpoint = save_train(&train).unwrap();
        train.links.push(Link::Gear {
            a: 0,
            b: 17,
            ratio: 1.,
        });
        assert!(train.step(0.01).is_err());
        train.links.pop();
        assert!(train.set_linear_clutch(0, true));
        assert_eq!(save_train(&train).unwrap(), checkpoint);
        let mut copy = load(&checkpoint).unwrap();
        copy.step(0.01).unwrap();
        train.step(0.01).unwrap();
        assert_eq!(save_train(&train), save_train(&copy));
        let slip = train.linear_clutch_state(0).unwrap();
        assert!(slip.slipping);
        assert_eq!(slip.reaction, -1.);
        assert!(train.set_linear_clutch(0, false));
        assert!(train.linear_clutch_state(0).is_none());
    }

    #[test]
    fn torsion_preserves_rest_angle_and_replays() {
        for (stiffness, damping) in [(12., 0.5), (0., 0.5), (12., 0.), (0., 0.)] {
            let mut shafts = [
                Shaft {
                    angle: 0.25,
                    speed: 2.,
                    ..SHAFT
                },
                SHAFT,
            ];
            let links = [Link::Torsion {
                a: 0,
                b: 1,
                stiffness,
                damping,
                rest: -0.125,
            }];
            let reactions = step(&mut shafts, &links, 0.01).unwrap();
            let bytes = save(&shafts, &links, &reactions).unwrap();
            let mut restored = load(&bytes).unwrap();
            assert_eq!(save_train(&restored).unwrap(), bytes);
            for _ in 0..3 {
                let expected = step(&mut shafts, &links, 0.01).unwrap();
                restored.step(0.01).unwrap();
                assert_eq!(restored.shafts, shafts);
                assert_eq!(restored.reactions, expected);
            }
        }
    }

    #[test]
    fn rejects_invalid_torsion_records() {
        for (b, stiffness, damping, rest) in [
            (0, 1., 1., 0.),
            (2, 1., 1., 0.),
            (1, -1., 0., 0.),
            (1, 0., -1., 0.),
            (1, 1., 0., f64::NAN),
        ] {
            let link = Link::Torsion {
                a: 0,
                b,
                stiffness,
                damping,
                rest,
            };
            assert!(save(&[SHAFT; 2], &[link], &[]).is_none());
            if rest.is_finite() {
                let mut w = single_link_header(2);
                w.u8(6).unwrap();
                w.usize(0).unwrap();
                w.usize(b).unwrap();
                w.f64(stiffness).unwrap();
                w.f64(damping).unwrap();
                w.f64(rest).unwrap();
                w.usize(0).unwrap();
                assert!(load(&w.finish()).is_none());
            }
        }
    }

    #[test]
    fn motor_modes_and_limits_replay_after_restore() {
        for mode in [MotorMode::Speed, MotorMode::Position, MotorMode::Torque] {
            for limit in [None, Some(0.5)] {
                let mut train = Train {
                    shafts: vec![
                        SHAFT,
                        Shaft {
                            fixed: true,
                            ..SHAFT
                        },
                    ],
                    links: vec![Link::Motor {
                        a: 0,
                        b: 1,
                        mode,
                        target: -2.,
                        limit,
                    }],
                    ..Train::default()
                };
                train.step(0.01).unwrap();
                assert_ne!(train.shafts[0].angle, 0.);
                let bytes = save_train(&train).unwrap();
                let mut restored = load(&bytes).unwrap();
                assert_eq!(save_train(&restored).unwrap(), bytes);
                for _ in 0..3 {
                    train.step(0.01).unwrap();
                    restored.step(0.01).unwrap();
                    assert_eq!(restored.shafts, train.shafts);
                    assert_eq!(restored.reactions, train.reactions);
                }
            }
        }
    }

    #[test]
    fn rejects_malformed_motor_records() {
        for (b, target, limit) in [
            (0, 1., None),
            (2, 1., None),
            (1, f64::NAN, None),
            (1, 1., Some(-1.)),
            (1, 1., Some(f64::INFINITY)),
        ] {
            let motor = Link::Motor {
                a: 0,
                b,
                mode: MotorMode::Speed,
                target,
                limit,
            };
            assert!(save(&[SHAFT; 2], &[motor], &[]).is_none());
        }
        for (mode, present, limit) in [(3, 1, 2.), (1, 2, 2.), (0, 1, -1.)] {
            let mut w = single_link_header(2);
            w.u8(5).unwrap();
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.u8(mode).unwrap();
            w.f64(-2.).unwrap();
            w.u8(present).unwrap();
            w.f64(limit).unwrap();
            w.usize(0).unwrap();
            assert!(load(&w.finish()).is_none());
        }
    }

    #[test]
    fn freewheel_history_survives_checkpoint_and_reversal() {
        for (forward, compiled_quirks) in
            [(true, false), (false, false), (true, true), (false, true)]
        {
            let speed = if forward { 3. } else { -3. };
            let mut shafts = [
                Shaft { speed, ..SHAFT },
                Shaft {
                    fixed: true,
                    ..SHAFT
                },
            ];
            let mut links = [Link::Freewheel {
                a: 0,
                b: 1,
                forward,
                pitch: 0.1,
                phase: 0.025,
                record: None,
                compiled_quirks,
            }];
            let fresh = load(&save(&shafts, &links, &[]).unwrap()).unwrap();
            assert!(matches!(
                fresh.links[0],
                Link::Freewheel { record: None, .. }
            ));
            advance(&mut shafts, &mut links, 0.05).unwrap();
            // Back up within the tooth clearance before saving. The recorded
            // extreme now differs from the current relative angle.
            shafts[0].speed = -speed;
            let reactions = advance(&mut shafts, &mut links, 0.005).unwrap();
            let bytes = save(&shafts, &links, &reactions).unwrap();
            let mut train = load(&bytes).unwrap();
            assert!(
                matches!(train.links[0], Link::Freewheel { record: Some(angle), .. } if angle * speed > 0. && angle != shafts[0].angle)
            );
            assert_eq!(
                save(&train.shafts, &train.links, &train.reactions).unwrap(),
                bytes
            );
            for _ in 0..5 {
                let expected = advance(&mut shafts, &mut links, 0.01).unwrap();
                let actual = advance(&mut train.shafts, &mut train.links, 0.01).unwrap();
                assert_eq!(actual, expected);
                assert_eq!(train.shafts, shafts);
                assert_eq!(
                    save(&train.shafts, &train.links, &actual),
                    save(&shafts, &links, &expected)
                );
            }
        }
    }

    #[test]
    fn invalid_freewheel_snapshots_are_rejected() {
        for (b, pitch, phase, record) in [
            (0, 0.1, 0., None),
            (2, 0.1, 0., None),
            (1, -0.1, 0., None),
            (1, f64::from_bits(1), 0., None),
            (1, 0.1, f64::NAN, None),
            (1, 0.1, 0., Some(f64::INFINITY)),
        ] {
            let link = Link::Freewheel {
                a: 0,
                b,
                forward: true,
                pitch,
                phase,
                record,
                compiled_quirks: false,
            };
            assert!(save(&[SHAFT; 2], &[link], &[]).is_none());
        }
    }

    #[test]
    fn planetary_preserves_shaft_order_ratios_and_reactions() {
        for ratios in [[1., 2., -3.], [0., -1., 2.]] {
            let mut shafts = [Shaft { speed: 4., ..SHAFT }, SHAFT, SHAFT];
            let links = [Link::Planetary {
                a: 2,
                b: 0,
                c: 1,
                ratios,
            }];
            let reactions = step(&mut shafts, &links, 0.01).unwrap();
            let bytes = save(&shafts, &links, &reactions).unwrap();
            let mut train = load(&bytes).unwrap();
            let [Link::Planetary {
                a,
                b,
                c,
                ratios: restored,
            }] = train.links.as_slice()
            else {
                panic!("expected a single planetary link");
            };
            assert_eq!((*a, *b, *c), (2, 0, 1));
            assert_eq!(*restored, ratios);
            assert_eq!(train.reactions, reactions);
            assert_eq!(
                step(&mut train.shafts, &train.links, 0.01).unwrap(),
                step(&mut shafts, &links, 0.01).unwrap()
            );
            assert_eq!(train.shafts, shafts);
        }
    }

    #[test]
    fn invalid_planetary_links_fail_on_save_and_load() {
        for (c, ratios) in [
            (0, [1., 2., -3.]),
            (1, [1., 2., -3.]),
            (3, [1., 2., -3.]),
            (2, [0., 0., 1.]),
            (2, [0.; 3]),
            (2, [1., 2., f64::NAN]),
        ] {
            let link = Link::Planetary {
                a: 0,
                b: 1,
                c,
                ratios,
            };
            assert!(save(&[SHAFT; 3], &[link], &[]).is_none());
            if !ratios[2].is_finite() {
                continue;
            }
            let mut w = single_link_header(3);
            w.u8(3).unwrap();
            for id in [0, 1, c] {
                w.usize(id).unwrap();
            }
            for ratio in ratios {
                w.f64(ratio).unwrap();
            }
            w.usize(0).unwrap();
            assert!(load(&w.finish()).is_none());
        }
    }

    #[test]
    fn invalid_snapshots_are_rejected_even_with_valid_checksums() {
        let shafts = [SHAFT; 2];
        let gear = Link::Gear {
            a: 0,
            b: 1,
            ratio: 1.,
        };
        let partial = save(&shafts, &[gear, gear], &[3.]).unwrap();
        assert_eq!(load(&partial).unwrap().reactions, [3.]);
        assert!(save(&shafts, &[gear], &[0., 0.]).is_none());
        assert!(save(
            &shafts,
            &[Link::Gear {
                a: 0,
                b: 2,
                ratio: 1.
            }],
            &[]
        )
        .is_none());
        let bytes = save(&shafts, &[gear], &[]).unwrap();
        for end in 0..bytes.len() {
            assert!(load(&bytes[..end]).is_none());
        }
        for (kind, b, ratio) in [(99, 1, 1.), (0, 0, 1.), (0, 2, 1.), (0, 1, 0.)] {
            let mut w = single_link_header(2);
            w.u8(kind).unwrap();
            w.usize(0).unwrap();
            w.usize(b).unwrap();
            w.f64(ratio).unwrap();
            w.usize(0).unwrap();
            assert!(load(&w.finish()).is_none());
        }
        let mut w = Writer::new(TAG);
        w.usize(u32::MAX as usize).unwrap();
        assert!(load(&w.finish()).is_none());
    }
}
