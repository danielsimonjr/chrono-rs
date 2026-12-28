use super::WORLD;
use crate::shaft::{
    self, automatic::Automatic, converter::Converter, engine::Engine, ElasticGear, Link, MotorMode,
    Shaft,
};
use crate::{coupled::Couplings, physics::System, shaft::checkpoint::Train};

/// Borrow one world, including when a builder needs all three parts at once.
/// Never borrow WORLD from the callback.
pub(super) fn with_parts<R>(f: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> R) -> R {
    WORLD.with_borrow_mut(|world| world.with_shaft_parts(f))
}

pub(super) fn with_train<R>(f: impl FnOnce(&Train) -> R) -> R {
    WORLD.with_borrow(|w| match w.shaft_train() {
        Some(train) => f(train),
        None => f(&Train::default()),
    })
}

pub(super) fn with_train_mut<R>(f: impl FnOnce(&mut Train) -> R) -> R {
    with_parts(|_, train, _| f(train))
}

pub(super) fn live(ids: &[usize]) -> bool {
    WORLD.with_borrow(|world| ids.iter().all(|&id| world.shaft(id).is_some()))
}

/// Legacy train adders accept up to 65,536 items. Reserved indices
/// remain visible in the slot count but cannot be endpoints of new links.
fn can_add(ids: &[usize]) -> bool {
    WORLD.with_borrow(|world| {
        world.train_has_room() && ids.iter().all(|&id| world.shaft(id).is_some())
    })
}

#[no_mangle]
pub extern "C" fn shaft_add(
    inertia: f64,
    angle: f64,
    speed: f64,
    torque: f64,
    fixed: bool,
) -> bool {
    if !can_add(&[]) {
        return false;
    }
    let shaft = Shaft {
        inertia,
        angle,
        speed,
        torque,
        fixed,
    };
    shaft.valid()
        && with_train_mut(|t| {
            t.shafts.try_reserve(1).is_ok() && {
                t.shafts.push(shaft);
                true
            }
        })
}
#[no_mangle]
pub extern "C" fn shaft_link(
    a: usize,
    b: usize,
    clutch: bool,
    value: f64,
    modulation: f64,
) -> bool {
    if !can_add(&[a, b]) {
        return false;
    }
    with_train_mut(|t| {
        if a == b || a >= t.shafts.len() || b >= t.shafts.len() || t.links.try_reserve(1).is_err() {
            return false;
        }
        t.links.push(if clutch {
            Link::Clutch {
                a,
                b,
                capacity: value,
                modulation,
            }
        } else {
            Link::Gear { a, b, ratio: value }
        });
        true
    })
}
/// Return the new component index, or -1 without changing the train.
fn append_id<T>(items: &mut Vec<T>, item: T) -> i32 {
    let Ok(id) = i32::try_from(items.len()) else {
        return -1;
    };
    if items.try_reserve(1).is_err() {
        return -1;
    }
    items.push(item);
    id
}

/// Modes 0, 1 and 2 command speed, position and torque respectively.
/// Positive infinity denotes a motor with no torque limit.
#[no_mangle]
pub extern "C" fn shaft_motor_add(a: usize, b: usize, mode: u32, target: f64, limit: f64) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    let mode = match mode {
        0 => MotorMode::Speed,
        1 => MotorMode::Position,
        2 => MotorMode::Torque,
        _ => return -1,
    };
    let limit = (limit != f64::INFINITY).then_some(limit);
    with_train_mut(|train| {
        let Some(link) = Link::motor(a, b, mode, target, limit, &train.shafts) else {
            return -1;
        };
        append_id(&mut train.links, link)
    })
}

#[no_mangle]
pub extern "C" fn shaft_motor_target(id: usize, value: f64) -> bool {
    with_train_mut(|train| {
        train
            .links
            .get_mut(id)
            .is_some_and(|link| link.set_motor_target(value))
    })
}

#[no_mangle]
pub extern "C" fn shaft_motor_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(Link::Motor {
            mode,
            target,
            limit,
            ..
        }) = train.links.get(id)
        else {
            return f64::NAN;
        };
        match field {
            0 => match mode {
                MotorMode::Speed => 0.,
                MotorMode::Position => 1.,
                MotorMode::Torque => 2.,
            },
            1 => *target,
            2 => limit.unwrap_or(f64::INFINITY),
            _ => f64::NAN,
        }
    })
}

/// Add a torsional spring and damper with the specified rest angle in radians.
#[no_mangle]
pub extern "C" fn shaft_torsion_add(
    a: usize,
    b: usize,
    stiffness: f64,
    damping: f64,
    rest: f64,
) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    with_train_mut(|train| {
        let Some(link) = Link::torsion(a, b, stiffness, damping, rest, &train.shafts) else {
            return -1;
        };
        append_id(&mut train.links, link)
    })
}

/// Current twist, relative speed, torque, stored energy and dissipated power.
#[no_mangle]
pub extern "C" fn shaft_torsion_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(state) = train
            .links
            .get(id)
            .and_then(|link| link.torsion_state(&train.shafts))
        else {
            return f64::NAN;
        };
        match field {
            0 => state.twist,
            1 => state.rate,
            2 => state.torque,
            3 => state.energy,
            4 => state.loss_power,
            _ => f64::NAN,
        }
    })
}

/// ChShaft counts: 0 GetNumCoordsPosLevel, 1 GetLoadableNumCoordsPosLevel, 2 GetLoadableNumCoordsVelLevel,
/// 3 GetNumFieldCoords, 4 GetNumSubBlocks, 5 GetSubBlockSize(block); -1 for another query.
#[no_mangle]
pub extern "C" fn shaft_coordinates(query: u32, block: u32) -> i32 {
    let n = match query {
        0..=3 => Shaft::COORDINATES,
        4 => Shaft::SUB_BLOCKS,
        5 => Shaft::sub_block_size(block as usize),
        _ => return -1,
    };
    i32::try_from(n).unwrap_or(-1)
}

/// Field of ChShaftsTorsionSpringDamper settings: shaft A, shaft B, GetTorsionalStiffness, GetTorsionalDamping,
/// GetRestPhase. NaN for another link or field.
#[no_mangle]
pub extern "C" fn shaft_torsion_settings(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(s) = train.links.get(id).and_then(|link| link.torsion_settings()) else {
            return f64::NAN;
        };
        [
            s.shafts[0] as f64,
            s.shafts[1] as f64,
            s.stiffness,
            s.damping,
            s.rest,
        ]
        .get(field)
        .copied()
        .unwrap_or(f64::NAN)
    })
}

/// Field of the ChShaftsElasticGear behind a compliant gear, given GetGearRadius1 `radius_a`: GetTeethStiffness,
/// GetTeethDamping, GetRestPhase, GetTransmissionRatio, GetGearRadius1, GetGearRadius2. NaN when undefined.
#[no_mangle]
pub extern "C" fn shaft_elastic_gear_settings(id: usize, radius_a: f64, field: usize) -> f64 {
    with_train(|train| {
        let Some(g) = train
            .links
            .get(id)
            .and_then(|&link| ElasticGear::of_link(link, radius_a))
        else {
            return f64::NAN;
        };
        [
            g.stiffness,
            g.damping,
            g.rest,
            g.ratio,
            g.radius_a,
            g.radius_b(),
        ]
        .get(field)
        .copied()
        .unwrap_or(f64::NAN)
    })
}

/// ChShaftsElasticGear::SetTransmissionRatioFromRadii: the ratio for radii `ra` and `rb`, negative for an internal gear,
/// or NaN for a radius that is zero or not finite.
#[no_mangle]
pub extern "C" fn shaft_elastic_gear_ratio(ra: f64, rb: f64, internal: bool) -> f64 {
    ElasticGear::ratio_from_radii(ra, rb, internal).unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn shaft_freewheel(
    a: usize,
    b: usize,
    forward: bool,
    pitch: f64,
    phase: f64,
    compiled_quirks: bool,
) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    let add = if compiled_quirks {
        Link::freewheel_compiled
    } else {
        Link::freewheel
    };
    with_train_mut(|train| {
        let Some(link) = add(a, b, forward, pitch, phase, &train.shafts) else {
            return -1;
        };
        append_id(&mut train.links, link)
    })
}

/// Field 0 is the extreme relative angle, field 1 the signed gap in radians.
#[no_mangle]
pub extern "C" fn shaft_freewheel_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some((record, gap)) = train
            .links
            .get(id)
            .and_then(|link| link.freewheel_state(&train.shafts))
        else {
            return f64::NAN;
        };
        match field {
            0 => record,
            1 => gap,
            _ => f64::NAN,
        }
    })
}

/// Field of the ChShaftsFreewheel queries: GetRatchetingStep, IsModeJamming, IsModeRatcheting, IsFreeForward, GetPhase,
/// GetMaxReachedRelativeRotation, GetConstraintViolation, GetCurrentTeethVane, IsEngaged, IsFree, GetReaction1,
/// GetReaction2 (from the last solved reaction, 0 before the first step) and GetNumConstraintsBilateral. NaN for
/// another link or field.
#[no_mangle]
pub extern "C" fn shaft_freewheel_query(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(q) = train
            .links
            .get(id)
            .and_then(|link| link.freewheel_query(&train.shafts))
        else {
            return f64::NAN;
        };
        let reaction = train.reactions.get(id).copied().unwrap_or(0.);
        let [r1, r2] = shaft::FreewheelState::reactions(reaction);
        let flag = |b: bool| f64::from(u8::from(b));
        [
            q.ratcheting_step,
            flag(q.jamming),
            flag(q.ratcheting),
            flag(q.free_forward),
            q.phase,
            q.max_reached,
            q.violation,
            q.teeth_vane,
            flag(q.engaged),
            flag(q.free),
            r1,
            r2,
            shaft::FreewheelState::BILATERAL_CONSTRAINTS as f64,
        ]
        .get(field)
        .copied()
        .unwrap_or(f64::NAN)
    })
}

/// ChShaftsFreewheel::SetRatchetingModeTeeth: the step 2 pi / teeth, or NaN for zero teeth.
#[no_mangle]
pub extern "C" fn shaft_freewheel_teeth_step(teeth: u32) -> f64 {
    shaft::ratcheting_step(teeth).unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn shaft_planetary(a: usize, b: usize, c: usize, r1: f64, r2: f64, r3: f64) -> i32 {
    if !can_add(&[a, b, c]) {
        return -1;
    }
    with_train_mut(|train| {
        let ratios = [r1, r2, r3];
        if !shaft::valid_planetary(a, b, c, ratios, train.shafts.len()) {
            return -1;
        }
        append_id(&mut train.links, Link::Planetary { a, b, c, ratios })
    })
}

/// Signed reaction on the selected shaft, in N·m, at the last solve.
#[no_mangle]
pub extern "C" fn shaft_planetary_torque(id: usize, port: usize) -> f64 {
    with_train(|train| {
        let (Some(link), Some(&reaction)) = (train.links.get(id), train.reactions.get(id)) else {
            return f64::NAN;
        };
        link.planetary_torques(reaction)
            .and_then(|torques| torques.get(port).copied())
            .unwrap_or(f64::NAN)
    })
}

type Table = Vec<[f64; 2]>;

fn decode_table(bytes: &[u8]) -> Option<Table> {
    let mut rows = Vec::new();
    rows.try_reserve_exact(bytes.len() / 16).ok()?;
    for row in bytes.as_chunks::<16>().0 {
        rows.push([
            f64::from_le_bytes(row[..8].try_into().ok()?),
            f64::from_le_bytes(row[8..].try_into().ok()?),
        ]);
    }
    Some(rows)
}

fn read_tables(first: usize, second: usize) -> Option<(Table, Table)> {
    super::geometry::INPUT.with_borrow(|bytes| {
        if first.checked_add(second)?.checked_mul(16)? != bytes.len() {
            return None;
        }
        let (a, b) = bytes.split_at(first * 16);
        Some((decode_table(a)?, decode_table(b)?))
    })
}

/// Replace one map. The first two slots address engine drive and brake,
/// the last two converter capacity and torque ratio.
#[no_mangle]
pub extern "C" fn shaft_curve_set(id: usize, kind: u32, rows: usize) -> bool {
    let Some((curve, _)) = read_tables(rows, 0) else {
        return false;
    };
    with_train_mut(|t| match kind {
        0 => t
            .engines
            .get_mut(id)
            .is_some_and(|e| e.set_torque_curve(curve)),
        1 => t
            .engines
            .get_mut(id)
            .is_some_and(|e| e.set_loss_curve(curve)),
        2 => t
            .converters
            .get_mut(id)
            .is_some_and(|c| c.set_capacity_curve(curve)),
        3 => t
            .converters
            .get_mut(id)
            .is_some_and(|c| c.set_torque_ratio_curve(curve)),
        _ => false,
    })
}

/// Copy shaft IDs, first map length, then both maps as (x,y) pairs.
#[no_mangle]
pub extern "C" fn shaft_curves(id: usize, converter: u32) -> usize {
    with_train(|t| {
        let (ids, a, b) = match converter {
            0 => {
                let Some(e) = t.engines.get(id) else {
                    return 0;
                };
                (e.shafts.as_slice(), &e.torque, &e.losses)
            }
            1 => {
                let Some(c) = t.converters.get(id) else {
                    return 0;
                };
                (c.shafts.as_slice(), &c.capacity, &c.torque_ratio)
            }
            _ => return 0,
        };
        super::geometry::DATA.with_borrow_mut(|out| {
            out.clear();
            if out
                .try_reserve_exact(ids.len() + 1 + 2 * (a.len() + b.len()))
                .is_err()
            {
                return 0;
            }
            out.extend(ids.iter().map(|&i| i as f64));
            out.push(a.len() as f64);
            out.extend_from_slice(a.as_flattened());
            out.extend_from_slice(b.as_flattened());
            out.len()
        })
    })
}

/// Read consecutive capacity and torque-ratio tables of little-endian
/// (speed ratio, value) pairs. Converter IDs are independent of link IDs.
#[no_mangle]
pub extern "C" fn shaft_converter_add(
    a: usize,
    b: usize,
    c: usize,
    n_capacity: usize,
    n_ratio: usize,
) -> i32 {
    if !can_add(&[a, b, c]) {
        return -1;
    }
    let Some((capacity, torque_ratio)) = read_tables(n_capacity, n_ratio) else {
        return -1;
    };
    let converter = Converter {
        shafts: [a, b, c],
        capacity,
        torque_ratio,
    };
    with_train_mut(|train| {
        if !converter.valid(train.shafts.len()) {
            return -1;
        }
        append_id(&mut train.converters, converter)
    })
}

/// Evaluate the current speed ratio, three torques and flow warnings.
#[no_mangle]
pub extern "C" fn shaft_converter_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(state) = train
            .converters
            .get(id)
            .and_then(|c| c.evaluate(&train.shafts))
        else {
            return f64::NAN;
        };
        match field {
            0 => state.speed_ratio,
            1..=3 => state.torques[field - 1],
            4 => u8::from(state.reverse_flow) as f64,
            5 => u8::from(state.wrong_direction) as f64,
            6 => state.slippage(),
            _ => f64::NAN,
        }
    })
}

/// Read torque and loss curves as consecutive (angular speed, torque) tables.
#[no_mangle]
pub extern "C" fn shaft_engine_add(
    a: usize,
    b: usize,
    n_torque: usize,
    n_losses: usize,
    throttle: f64,
) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    let Some((torque, losses)) = read_tables(n_torque, n_losses) else {
        return -1;
    };
    let engine = Engine {
        shafts: [a, b],
        torque,
        losses,
        throttle,
    };
    with_train_mut(|train| {
        if !engine.valid(train.shafts.len()) {
            return -1;
        }
        append_id(&mut train.engines, engine)
    })
}

#[no_mangle]
pub extern "C" fn shaft_engine_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(engine) = train.engines.get(id) else {
            return f64::NAN;
        };
        let Some(state) = engine.evaluate(&train.shafts) else {
            return f64::NAN;
        };
        match field {
            0 => state.speed,
            1 => state.drive,
            2 => state.loss,
            3 => state.torque,
            4 => u8::from(state.backward) as f64,
            5 => engine.throttle,
            6 | 7 => state.reactions()[field - 6],
            _ => f64::NAN,
        }
    })
}

#[no_mangle]
pub extern "C" fn shaft_throttle(id: usize, value: f64) -> bool {
    with_train_mut(|train| {
        let Some(engine) = train.engines.get_mut(id) else {
            return false;
        };
        engine.set_throttle(value)
    })
}

/// The input buffer contains one little-endian f64 per forward gear,
/// starting in first gear. Reverse has a separate signed ratio.
#[no_mangle]
pub extern "C" fn shaft_automatic_add(
    a: usize,
    b: usize,
    c: usize,
    n: usize,
    reverse: f64,
    downshift: f64,
    upshift: f64,
    latency: f64,
) -> i32 {
    if !can_add(&[a, b, c]) {
        return -1;
    }
    let forward = super::geometry::INPUT.with_borrow(|bytes| {
        if n.checked_mul(8)? != bytes.len() {
            return None;
        }
        let mut ratios = Vec::new();
        ratios.try_reserve_exact(n).ok()?;
        for value in bytes.as_chunks::<8>().0 {
            ratios.push(f64::from_le_bytes(*value));
        }
        Some(ratios)
    });
    let Some(forward) = forward else {
        return -1;
    };
    let transmission = Automatic {
        shafts: [a, b, c],
        forward,
        reverse,
        downshift,
        upshift,
        latency,
        gear: 1,
        automatic: true,
        elapsed: 0.,
        output_torque: 0.,
    };
    with_train_mut(|train| {
        if !transmission.valid(train.shafts.len()) {
            return -1;
        }
        append_id(&mut train.transmissions, transmission)
    })
}

#[no_mangle]
pub extern "C" fn shaft_select(id: usize, gear: i32, automatic: bool) -> bool {
    with_train_mut(|train| {
        train
            .transmissions
            .get_mut(id)
            .is_some_and(|t| t.select(gear, automatic))
    })
}

#[no_mangle]
pub extern "C" fn shaft_automatic_read(id: usize, field: usize) -> f64 {
    with_train(|train| {
        let Some(t) = train.transmissions.get(id) else {
            return f64::NAN;
        };
        match field {
            0 => f64::from(t.gear),
            1 => t.ratio(t.gear).unwrap_or(f64::NAN),
            2 => u8::from(t.automatic) as f64,
            3 => t.elapsed,
            4 => t.output_torque,
            _ => f64::NAN,
        }
    })
}

#[no_mangle]
pub extern "C" fn shaft_torque(id: usize, torque: f64) -> bool {
    if !live(&[id]) {
        return false;
    }
    with_train_mut(|t| {
        let Some(s) = t.shafts.get_mut(id) else {
            return false;
        };
        s.torque = torque;
        true
    })
}
#[no_mangle]
pub extern "C" fn shaft_modulation(id: usize, value: f64) -> bool {
    with_train_mut(|t| t.set_modulation(id, value))
}

#[no_mangle]
pub extern "C" fn shaft_clutch_add(a: usize, b: usize) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    with_train_mut(|train| {
        let Ok(id) = i32::try_from(train.links.len()) else {
            return -1;
        };
        train.add_controlled_clutch(a, b).map_or(-1, |_| id)
    })
}

#[no_mangle]
pub extern "C" fn shaft_clutch_limits(id: usize, low: f64, high: f64) -> bool {
    with_train_mut(|train| train.set_clutch_torque_limits(id, low, high))
}

#[no_mangle]
pub extern "C" fn shaft_clutch_limit(id: usize, limit: f64) -> bool {
    with_train_mut(|train| train.set_clutch_torque_limit(id, limit))
}

#[no_mangle]
pub extern "C" fn shaft_clutch_disabled(id: usize, disabled: u32) -> bool {
    disabled <= 1 && with_train_mut(|train| train.set_clutch_disabled(id, disabled == 1))
}

#[no_mangle]
pub extern "C" fn shaft_clutch_modulation(id: usize, value: f64) -> bool {
    with_train_mut(|train| train.set_clutch_modulation(id, value))
}

#[no_mangle]
pub extern "C" fn shaft_clutch_state(id: usize) -> usize {
    let Some(c) = with_train(|train| train.clutch_state(id)) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(c.limits);
        data.extend([
            c.modulation,
            f64::from(c.linear),
            f64::from(c.disabled),
            f64::from(c.slipping),
            c.angle,
            c.speed,
            f64::from(c.acceleration.is_some()),
            c.acceleration.unwrap_or_default(),
        ]);
        data.extend(c.reactions);
        data.push(shaft::ClutchState::BILATERAL_CONSTRAINTS as f64);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_linear_clutch(id: usize, enabled: u32) -> bool {
    enabled <= 1 && with_train_mut(|t| t.set_linear_clutch(id, enabled == 1))
}

#[no_mangle]
pub extern "C" fn shaft_linear_clutch_state(id: usize) -> usize {
    let Some(c) = with_train(|t| t.linear_clutch_state(id)) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([c.angle, c.speed, c.reaction, f64::from(c.slipping)]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_step(dt: f64) -> bool {
    super::coupled::shaft_coupled_step(dt)
}
#[no_mangle]
pub extern "C" fn shaft_read(id: usize, i: usize) -> f64 {
    if i < 2 && !live(&[id]) {
        return f64::NAN;
    }
    with_train(|t| {
        match i {
            0 => t.shafts.get(id).map(|s| s.angle),
            1 => t.shafts.get(id).map(|s| s.speed),
            _ => t.reactions.get(id).copied(),
        }
        .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn shaft_compliant(
    a: usize,
    b: usize,
    ratio: f64,
    stiffness: f64,
    damping: f64,
) -> bool {
    if !can_add(&[a, b]) {
        return false;
    }
    with_train_mut(|train| {
        let Some(link) = Link::compliant_gear(a, b, ratio, stiffness, damping, &train.shafts)
        else {
            return false;
        };
        train.links.push(link);
        true
    })
}

#[no_mangle]
pub extern "C" fn gear_load(
    a: f64,
    b: f64,
    torque: f64,
    pressure: f64,
    helix: f64,
    k: f64,
) -> usize {
    let Some(g) = crate::gear::analyze(a, b, torque, pressure, helix, k) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            g.ratio,
            g.tangential,
            g.radial,
            g.axial,
            g.normal,
            g.tangential_stiffness,
            g.torsional_stiffness,
            g.deformation,
            g.slip,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_link_count() -> usize {
    with_train(|t| t.links.len())
}

mod drive;
mod gear_pair;
mod phase;

#[no_mangle]
pub extern "C" fn shaft_motion(id: usize) -> usize {
    if !live(&[id]) {
        return 0;
    }
    with_train(|train| {
        let Some(s) = train.shafts.get(id) else {
            return 0;
        };
        let tracked = train.motion.get(&id);
        let m = tracked.copied().unwrap_or_default();
        super::geometry::DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                s.inertia,
                s.angle,
                s.speed,
                s.torque,
                f64::from(s.fixed),
                m.acceleration,
                f64::from(m.limit_speed),
                f64::from(m.max_speed),
                f64::from(m.sleeping_allowed),
                f64::from(m.sleeping),
                f64::from(m.sleep_time),
                f64::from(m.sleep_min_speed),
                f64::from(m.sleep_start),
                f64::from(tracked.is_some()),
            ]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn shaft_motion_set(
    id: usize,
    inertia: f64,
    angle: f64,
    speed: f64,
    fixed: u32,
    acceleration: f64,
    limit_speed: u32,
    max_speed: f64,
    sleeping_allowed: u32,
    sleeping: u32,
    sleep_time: f64,
    sleep_min_speed: f64,
) -> bool {
    if !live(&[id]) {
        return false;
    }
    if [fixed, limit_speed, sleeping_allowed, sleeping]
        .iter()
        .any(|&v| v > 1)
        || ![max_speed, sleep_time, sleep_min_speed]
            .iter()
            .all(|&v| v >= 0. && v <= f64::from(f32::MAX))
    {
        return false;
    }
    with_train_mut(|train| {
        let Some(s) = train.shafts.get_mut(id) else {
            return false;
        };
        let next = Shaft {
            inertia,
            angle,
            speed,
            fixed: fixed == 1,
            torque: s.torque,
        };
        let m = shaft::ShaftMotion {
            acceleration,
            limit_speed: limit_speed == 1,
            max_speed: max_speed as f32,
            sleeping_allowed: sleeping_allowed == 1,
            sleeping: sleeping == 1,
            sleep_time: sleep_time as f32,
            sleep_min_speed: sleep_min_speed as f32,
            sleep_start: train.motion.get(&id).map_or(0., |prev| prev.sleep_start),
        };
        if !next.valid() || !m.valid() {
            return false;
        }
        *s = next;
        train.motion.insert(id, m);
        true
    })
}

#[no_mangle]
pub extern "C" fn shaft_to_rest(id: usize) -> bool {
    if !live(&[id]) {
        return false;
    }
    with_train_mut(|train| train.force_to_rest(id))
}

#[no_mangle]
pub extern "C" fn shaft_clamp_speed(id: usize) -> bool {
    if !live(&[id]) {
        return false;
    }
    with_train_mut(|train| train.clamp_speed(id))
}

#[no_mangle]
pub extern "C" fn shaft_try_sleeping(id: usize, time: f64) -> i32 {
    if !live(&[id]) {
        return -1;
    }
    with_train_mut(|train| train.try_sleeping(id, time).map_or(-1, i32::from))
}

#[no_mangle]
pub extern "C" fn shaft_torsion_load_add(a: usize, b: usize, stiffness: f64, damping: f64) -> i32 {
    if !can_add(&[a, b]) {
        return -1;
    }
    with_train_mut(|t| {
        let Some(link) = Link::torsion_load(a, b, stiffness, damping, &t.shafts) else {
            return -1;
        };
        append_id(&mut t.links, link)
    })
}

#[no_mangle]
pub extern "C" fn shaft_torsion_coefficients(id: usize, stiffness: f64, damping: f64) -> bool {
    with_train_mut(|t| {
        t.links
            .get_mut(id)
            .is_some_and(|link| link.set_torsion_coefficients(stiffness, damping))
    })
}

#[no_mangle]
pub extern "C" fn shaft_torque_state(id: usize) -> usize {
    let Some(s) = with_train(|t| t.torque_state(id)) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(s.shafts.map(|v| v as f64));
        d.extend([
            s.angle,
            s.speed,
            f64::from(s.acceleration.is_some()),
            s.acceleration.unwrap_or_default(),
        ]);
        d.extend(s.reactions);
        d.push(shaft::TorqueState::BILATERAL_CONSTRAINTS as f64);
        if let Some(spring) = s.spring {
            d.extend(spring);
        }
        d.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_step_sweep(
    dt: f64,
    sequential: bool,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: bool,
) -> usize {
    use crate::{
        shaft::ShaftSweep,
        solver::{ChronoPsor, PJacobi},
    };
    if WORLD.with_borrow(|w| w.shaft_couplings().is_some_and(|c| !c.links.is_empty()))
        || !(1..=100_000).contains(&max_iterations)
    {
        return 0;
    }
    let method = if sequential {
        ShaftSweep::Psor(ChronoPsor {
            max_iterations,
            tolerance,
            omega,
            sharpness,
            warm_start,
        })
    } else {
        ShaftSweep::PJacobi(PJacobi {
            max_iterations,
            tolerance,
            omega,
            sharpness,
            warm_start,
        })
    };
    with_train_mut(|train| {
        super::geometry::DATA.with_borrow_mut(|data| {
            data.clear();
            if data.try_reserve_exact(4 + 6 * train.shafts.len()).is_err() {
                return 0;
            }
            let Ok(step) = train.step_sweep(dt, method) else {
                return 0;
            };
            data.extend([
                step.iterations as f64,
                step.max_violation,
                step.max_delta,
                f64::from(step.converged),
            ]);
            for v in step.variables {
                data.extend([
                    v.shaft as f64,
                    v.inertia,
                    v.angle,
                    v.speed,
                    v.rhs,
                    v.solved_speed,
                ]);
            }
            data.len()
        })
    })
}
