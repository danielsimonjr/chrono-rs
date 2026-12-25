//! Shaft driveline assembly for the coupled world and shaft train.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    world_source, WORLD,
};
use crate::driveline::{self, track, ShaftDriveline, ShaftSpec, SimpleDriveline, SimpleLine};
use crate::line_path::Piece;
use crate::shaft::checkpoint::Train;
use std::cell::RefCell;

/// Largest number of shaft drivelines of one world that the run-time exports address.
pub const MAX_DRIVELINES: usize = 16;

thread_local! {
    // Temporary copyout for JS. The mechanical state lives in TRAIN and COUPLINGS.
    static LAST: RefCell<Option<ShaftDriveline>> = const { RefCell::new(None) };
    // The installed drivelines of the current world, for the run-time exports, and the handle of the last one.
    static LINES: RefCell<(Vec<(u64, ShaftDriveline)>, i32)> = const { RefCell::new((Vec::new(), -1)) };
    // The simple drivelines of the current world.
    static SIMPLE: RefCell<Vec<(u64, SimpleLine)>> = const { RefCell::new(Vec::new()) };
}

fn install(model: u32, chassis: usize, axles: &[usize]) -> Option<ShaftDriveline> {
    let build = match (model, axles.len()) {
        (0, 2 | 4) => ShaftDriveline::hmmwv,
        (1, 2 | 4 | 6 | 8) => ShaftDriveline::mrole,
        _ => return None,
    };
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| build(world, train, couplings, chassis, axles))
        })
    })
}

/// Model 0 is HMMWV and model 1 is MROLE. Read only the first count
/// wheel shafts, in left/right pairs from front to rear.
#[no_mangle]
pub extern "C" fn driveline_add(
    model: u32,
    chassis: usize,
    count: usize,
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    e: usize,
    f: usize,
    g: usize,
    h: usize,
) -> bool {
    let wheels = [a, b, c, d, e, f, g, h];
    let drive = wheels
        .get(..count)
        .and_then(|axles| install(model, chassis, axles));
    save_ids(drive)
}

pub(super) fn save_ids(drive: Option<ShaftDriveline>) -> bool {
    let success = drive.is_some();
    // Past MAX_DRIVELINES the install still succeeds, without a handle.
    register(drive.as_ref());
    LAST.set(drive);
    success
}

/// Add `line` to the drivelines of the current world and make it the last one; returns its handle, or -1 for None or
/// once [MAX_DRIVELINES] are registered.
fn register(line: Option<&ShaftDriveline>) -> i32 {
    LINES.with_borrow_mut(|(table, last)| {
        let source = world_source();
        table.retain(|(s, _)| *s == source);
        *last = -1;
        if let Some(line) = line.filter(|_| table.len() < MAX_DRIVELINES) {
            table.push((source, line.clone()));
            *last = table.len() as i32 - 1;
        }
        *last
    })
}

/// The handle of the shaft driveline installed last for [driveline_info] and the other run-time exports, or -1 after
/// a failed install or once [MAX_DRIVELINES] are installed in the world.
#[no_mangle]
pub extern "C" fn driveline_handle() -> i32 {
    LINES.with_borrow(|(_, last)| *last)
}

/// Register again a shaft driveline of the current train from its IDs, as after a restore of a checkpoint or in
/// another instance that restored it: INPUT holds the driveshaft, then the branches, carriers, groups, differentials,
/// locks and gears, each list as its length and its IDs, then the hang-on clutch or -1. Returns the handle for
/// [driveline_info] and the other run-time exports, or -1 for IDs that do not form a driveline of the train
/// (ShaftDriveline::matches) or once [MAX_DRIVELINES] are registered.
#[no_mangle]
pub extern "C" fn driveline_attach() -> i32 {
    let input = super::geometry::Input::take();
    let line = attached(&input).filter(|line| TRAIN.with_borrow(|train| line.matches(train)));
    let Some(line) = line else {
        return -1;
    };
    // The same IDs take the same handle, so that repeated calls do not fill the table.
    let source = world_source();
    let known =
        LINES.with_borrow(|(table, _)| table.iter().position(|(s, l)| *s == source && *l == line));
    match known {
        Some(handle) => {
            LINES.with_borrow_mut(|(_, last)| *last = handle as i32);
            handle as i32
        }
        None => register(Some(&line)),
    }
}

/// The driveline IDs in the layout of [driveline_attach], or None for another layout.
fn attached(input: &[f64]) -> Option<ShaftDriveline> {
    let id = super::geometry::index;
    let mut values = input.iter().copied();
    let list = |values: &mut dyn Iterator<Item = f64>| -> Option<Vec<usize>> {
        let n = id(values.next()?)?;
        if n > 8 {
            return None;
        }
        (0..n).map(|_| id(values.next()?)).collect()
    };
    let drive = list(&mut values).filter(|d| d.len() == 1)?[0];
    let mut lists = Vec::with_capacity(6);
    for _ in 0..6 {
        lists.push(list(&mut values)?);
    }
    let hang_on = match values.next()? {
        -1. => None,
        v => Some(id(v)?),
    };
    values.next().is_none().then_some(())?;
    let [branches, carriers, groups, differentials, locks, gears]: [Vec<usize>; 6] =
        lists.try_into().ok()?;
    Some(ShaftDriveline {
        drive,
        branches,
        carriers,
        groups,
        differentials,
        locks,
        gears,
        hang_on,
    })
}

fn with_line<T>(
    handle: usize,
    f: impl FnOnce(&ShaftDriveline, &mut Train) -> Option<T>,
) -> Option<T> {
    let line = LINES.with_borrow(|(table, _)| {
        let (source, line) = table.get(handle)?;
        (*source == world_source()).then(|| line.clone())
    })?;
    TRAIN.with_borrow_mut(|train| f(&line, train))
}

fn write_values(values: Option<Vec<f64>>) -> usize {
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(values.len()).is_err() {
            return 0;
        }
        data.extend_from_slice(&values);
        data.len()
    })
}

/// GetTemplateName (0 ShaftsDriveline2WD to 3 ShaftsDriveline8WD), GetNumDrivenAxles and GetOutputDriveshaftSpeed
/// (rad/s) of a shaft driveline: 3 doubles, or zero for an unknown handle.
#[no_mangle]
pub extern "C" fn driveline_info(handle: usize) -> usize {
    write_values(with_line(handle, |line, train| {
        let code = line.num_driven_axles().checked_sub(1)?;
        line.template_name()?;
        Some(vec![
            code as f64,
            line.num_driven_axles() as f64,
            line.output_driveshaft_speed(train)?,
        ])
    }))
}

/// Synchronize: the driveshaft torque (N·m) of the next steps. False for an unknown handle or a non-finite torque.
#[no_mangle]
pub extern "C" fn driveline_synchronize(handle: usize, torque: f64) -> bool {
    with_line(handle, |line, train| line.synchronize(train, torque)).is_some()
}

/// LockAxleDifferential (central false) or LockCentralDifferential (central true) of a shaft driveline, `which`
/// -1 for all. False, with the train unchanged, where ShaftDriveline refuses the call.
#[no_mangle]
pub extern "C" fn driveline_lock(handle: usize, central: bool, which: i32, lock: bool) -> bool {
    let which = match which {
        -1 => None,
        w => match usize::try_from(w) {
            Ok(w) => Some(w),
            Err(_) => return false,
        },
    };
    with_line(handle, |line, train| {
        if central {
            line.lock_central_differential(train, which, lock)
        } else {
            line.lock_axle_differential(train, which, lock)
        }
    })
    .is_some()
}

/// Disconnect a shaft driveline. Writes the spindle torques that the compiled GetSpindleTorque keeps reporting
/// (ShaftDriveline::disconnect) and returns their count, or zero with the train unchanged.
#[no_mangle]
pub extern "C" fn driveline_disconnect(handle: usize) -> usize {
    write_values(with_line(handle, |line, train| line.disconnect(train)))
}

/// GetSpindleTorque of every driven axle, left then right (N·m): documented (ShaftDriveline::spindle_torques) or
/// compiled (ShaftDriveline::compiled_spindle_torques). Returns the count, or zero.
#[no_mangle]
pub extern "C" fn driveline_spindle_torques(handle: usize, compiled: bool) -> usize {
    write_values(with_line(handle, |line, train| {
        if compiled {
            line.compiled_spindle_torques(train)
        } else {
            line.spindle_torques(train)
        }
    }))
}

/// Reset the initial speeds of the shaft driveline installed last to those
/// of the compiled Chrono Initialize ([ShaftDriveline::compiled_quirks]).
/// Call it right after the install. False leaves the train unchanged.
#[no_mangle]
pub extern "C" fn driveline_compiled_quirks() -> bool {
    LAST.with_borrow(|line| {
        let line = line.as_ref()?;
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow(|couplings| line.compiled_quirks(train, couplings))
        })
    })
    .is_some()
}

fn read_json<T>(parse: fn(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| parse(std::str::from_utf8(bytes).ok()?))
}

/// Install a shaft driveline of two to eight wheels from the JSON input buffer.
#[no_mangle]
pub extern "C" fn driveline_json(
    chassis: usize,
    count: usize,
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    e: usize,
    f: usize,
    g: usize,
    h: usize,
) -> bool {
    let wheels = [a, b, c, d, e, f, g, h];
    save_ids(read_json(ShaftSpec::from_json).and_then(|spec| {
        let axles = wheels.get(..count)?;
        WORLD.with_borrow(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, axles)
                })
            })
        })
    }))
}

/// GetCentralDifferentialBoxInertia of the description in the JSON input buffer: kg·m², or 0 for a description that is
/// invalid or has no such box.
#[no_mangle]
pub extern "C" fn driveline_central_box_inertia() -> f64 {
    read_json(ShaftSpec::from_json)
        .and_then(|spec| spec.central_box_inertia())
        .unwrap_or(0.)
}

/// Replace the shaft speeds in DATA with the drive speed followed by
/// wheel torques when available. Return zero on invalid input.
#[no_mangle]
pub extern "C" fn simple_driveline(count: usize, torque: f64) -> i32 {
    let Some(spec) = read_json(SimpleDriveline::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        if data.len() != count {
            return None;
        }
        let (speed, torques) = spec.evaluate(data, torque)?;
        let torques = torques.unwrap_or_default();
        let size = torques.len().checked_add(1)?;
        let result = i32::try_from(size).ok()?;
        data.try_reserve_exact(size.saturating_sub(count)).ok()?;
        data.clear();
        data.push(speed);
        data.extend(torques);
        Some(result)
    })
    .unwrap_or(0)
}

/// Attach the SimpleDriveline or SimpleDrivelineXWD of the JSON input to the shaft IDs in DATA (SimpleLine::new) and
/// return its handle, or -1. A world takes [MAX_DRIVELINES] of them.
#[no_mangle]
pub extern "C" fn simple_line_add() -> i32 {
    let line = read_json(SimpleDriveline::from_json).and_then(|model| {
        DATA.with_borrow(|data| {
            let short = data.len() <= 2 * SimpleLine::MAX_AXLES;
            (short && data.iter().all(|&id| id as usize as f64 == id)).then_some(())?;
            let ids: Vec<usize> = data.iter().map(|&id| id as usize).collect();
            TRAIN.with_borrow(|train| SimpleLine::new(model, train, &ids))
        })
    });
    SIMPLE.with_borrow_mut(|table| {
        let source = world_source();
        table.retain(|(s, _)| *s == source);
        match line.filter(|_| table.len() < MAX_DRIVELINES) {
            Some(line) => {
                table.push((source, line));
                table.len() as i32 - 1
            }
            None => -1,
        }
    })
}

fn with_simple<T>(
    handle: usize,
    f: impl FnOnce(&mut SimpleLine, &mut Train) -> Option<T>,
) -> Option<T> {
    SIMPLE.with_borrow_mut(|table| {
        let (source, line) = table.get_mut(handle)?;
        (*source == world_source()).then_some(())?;
        TRAIN.with_borrow_mut(|train| f(line, train))
    })
}

/// Template (0 SimpleDriveline, 1 SimpleDrivelineXWD), number of driven axles, driveshaft speed (rad/s), then
/// GetSpindleTorque (N·m) left and right per driven axle, then the differential biases. Returns the count, or zero.
#[no_mangle]
pub extern "C" fn simple_line_info(handle: usize) -> usize {
    write_values(with_simple(handle, |line, train| {
        let template = f64::from(u8::from(line.template_name() == "SimpleDrivelineXWD"));
        let mut values = vec![
            template,
            line.num_driven_axles() as f64,
            line.output_driveshaft_speed(),
        ];
        values.extend(line.spindle_torques(train)?);
        values.extend(line.max_bias());
        Some(values)
    }))
}

/// SimpleLine::synchronize with the driveshaft torque in N·m. False leaves the loads unchanged.
#[no_mangle]
pub extern "C" fn simple_line_synchronize(handle: usize, torque: f64) -> bool {
    with_simple(handle, |line, train| line.synchronize(train, torque)).is_some()
}

/// SimpleLine::set_zero_torque_band in N·m.
#[no_mangle]
pub extern "C" fn simple_line_band(handle: usize, band: f64) -> bool {
    with_simple(handle, |line, _| line.set_zero_torque_band(band)).is_some()
}

/// SimpleLine::disconnect; `compiled` keeps the last loads on the axle shafts.
#[no_mangle]
pub extern "C" fn simple_line_disconnect(handle: usize, compiled: bool) -> bool {
    with_simple(handle, |line, train| line.disconnect(train, compiled)).is_some()
}

/// Attach a tracked driveline using defaults (0) or a UTF-8 JSON
/// specification from the input buffer (1).
#[no_mangle]
pub extern "C" fn track_add(chassis: usize, left: usize, right: usize, json: u32) -> bool {
    let spec = match json {
        0 => Some(track::TrackSpec::default()),
        1 => read_json(track::TrackSpec::from_json),
        _ => None,
    };
    save_ids(spec.and_then(|spec| {
        WORLD.with_borrow(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, [left, right])
                })
            })
        })
    }))
}

fn field_at<const N: usize>(values: Option<[f64; N]>, field: usize) -> f64 {
    values
        .and_then(|v| v.get(field).copied())
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn track_torque(differential: usize, side: usize) -> f64 {
    TRAIN.with_borrow(|train| field_at(track::sprocket_torques(train, differential), side))
}

#[no_mangle]
pub extern "C" fn track_braking(steering: f64, braking: f64, side: usize) -> f64 {
    field_at(track::brake_inputs(steering, braking), side)
}

#[no_mangle]
pub extern "C" fn track_simple(
    left_speed: f64,
    right_speed: f64,
    torque: f64,
    steering: f64,
    bias: f64,
    gyration: u32,
    field: usize,
) -> f64 {
    let gyration = match gyration {
        0 => false,
        1 => true,
        _ => return f64::NAN,
    };
    field_at(
        track::simple_split([left_speed, right_speed], torque, steering, bias, gyration),
        field,
    )
}

/// Copy one ID from the latest assembly. Missing fields and indices return -1.
#[no_mangle]
pub extern "C" fn driveline_id(field: u32, index: usize) -> i32 {
    LAST.with_borrow(|last| {
        let drive = last.as_ref()?;
        let id = match field {
            0 if index == 0 => drive.drive,
            1 => *drive.branches.get(index)?,
            2 => *drive.carriers.get(index)?,
            3 => *drive.groups.get(index)?,
            4 => *drive.differentials.get(index)?,
            5 => *drive.locks.get(index)?,
            6 => *drive.gears.get(index)?,
            7 if index == 0 => drive.hang_on?,
            _ => return None,
        };
        i32::try_from(id).ok()
    })
    .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn differential_power(differential: usize, clutch: usize) -> usize {
    TRAIN.with_borrow(|train| {
        let Some(p) = driveline::differential_power(train, differential, clutch) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([p.input, p.outputs[0], p.outputs[1], p.lock_loss]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn track_bias() -> f64 {
    INPUT
        .with_borrow(|bytes| track::simple_bias(std::str::from_utf8(bytes).ok()?))
        .unwrap_or(f64::NAN)
}

// Custom dimensions followed by sprocket, idler, and road wheel centers.
fn read_track(data: &[f64]) -> Option<track::SinglePinSpec> {
    let [count, sprocket_radius, idler_radius, wheel_radius, pitch, height, coords @ ..] = data
    else {
        return None;
    };
    let (points, extra) = coords.as_chunks::<3>();
    if !extra.is_empty() || !(3..=4098).contains(&points.len()) {
        return None;
    }
    let xyz = |&[x, y, z]: &[f64; 3]| crate::math::Vec3::new(x, y, z);
    Some(track::SinglePinSpec {
        count: super::geometry::index(*count)?,
        sprocket_radius: *sprocket_radius,
        idler_radius: *idler_radius,
        wheel_radius: *wheel_radius,
        pitch: *pitch,
        height: *height,
        sprocket: xyz(&points[0]),
        idler: xyz(&points[1]),
        road_wheels: points[2..].iter().map(xyz).collect(),
    })
}

#[no_mangle]
pub extern "C" fn track_single_pin(model: u32) -> usize {
    let layout = match model {
        0 => DATA.with_borrow(|data| read_track(data)),
        1 | 2 => track::SinglePinSpec::m113(model == 1),
        _ => None,
    }
    .and_then(|spec| spec.assemble());
    let Some(layout) = layout else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(layout.ccw),
            layout.missing_distance,
            layout.closure_error(),
        ]);
        for pose in layout.shoes {
            let p = pose.position;
            let q = pose.rotation;
            data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        for p in layout.pins {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn track_m113_profile() -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        for tooth in track::m113_sprocket_profile() {
            data.extend(tooth.points.into_iter().flatten());
            data.extend(tooth.center);
            data.push(tooth.radius);
            data.extend(tooth.angles);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn track_m113_contacts(lateral: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let ([gear, shoe], []) = data.as_chunks::<7>() else {
            return 0;
        };
        if lateral > 1 {
            return 0;
        }
        let Some(hits) = track::m113_sprocket_contacts(
            super::geometry::pose(*gear),
            super::geometry::pose(*shoe),
            lateral != 0,
        ) else {
            return 0;
        };
        data.clear();
        data.push(hits.len() as f64);
        for hit in hits {
            let c = hit.contact;
            data.extend([f64::from(hit.guide), c.depth, c.effective_radius]);
            for p in [c.normal, c.point_a, c.point_b] {
                data.extend([p.x, p.y, p.z]);
            }
        }
        data.len()
    })
}

// Sprocket values: teeth, addendum radius, arc radius, arc centre height,
// arc centre offset, assembly radius and lateral backlash.
fn read_double_pin_sprocket(data: &[f64]) -> Option<track::DoublePinSprocket> {
    let &[teeth, outer_radius, arc_radius, arc_center_height, arc_center_offset, assembly_radius, backlash] =
        data
    else {
        return None;
    };
    let sprocket = track::DoublePinSprocket {
        teeth: super::geometry::index(teeth)?,
        outer_radius,
        arc_radius,
        arc_center_height,
        arc_center_offset,
        assembly_radius,
        backlash,
    };
    sprocket.valid().then_some(sprocket)
}

/// Gear outline of a double-pin sprocket from seven sprocket values. Return
/// eight numbers per piece: 0 and the end points of a segment, or 1, the arc
/// origin, radius, two angles and the counterclockwise flag.
#[no_mangle]
pub extern "C" fn track_double_pin_profile() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(pieces) = read_double_pin_sprocket(data).and_then(|s| s.profile()) else {
            return 0;
        };
        data.clear();
        for piece in pieces {
            match piece {
                Piece::Segment { start, end } => {
                    data.extend([0., start.x, start.y, start.z, end.x, end.y, end.z, 0.]);
                }
                Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                } => {
                    let p = origin.position;
                    data.extend([1., p.x, p.y, p.z, radius, angle1, angle2]);
                    data.push(f64::from(counterclockwise));
                }
            }
        }
        data.len()
    })
}

/// Candidate contacts of one double-pin shoe with the gear. The input is
/// seven sprocket values, the topology (0 one connector, 1 two connectors),
/// shoe width, connector length, connector radius, the guide pin centre, and
/// the gear, shoe and left and right connector poses. Return the hit count and
/// 12 numbers per hit: feature, depth, effective radius, normal, points A and B.
#[no_mangle]
pub extern "C" fn track_double_pin_contacts(lateral: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((sprocket, rest)) = data.split_at_checked(7) else {
            return 0;
        };
        let Some(sprocket) = read_double_pin_sprocket(sprocket) else {
            return 0;
        };
        let Some((&[topology, width, connector_length, connector_radius, px, py, pz], rest)) =
            rest.split_first_chunk::<7>()
        else {
            return 0;
        };
        let ([gear, shoe, left, right], []) = rest.as_chunks::<7>() else {
            return 0;
        };
        let topology = match topology {
            0. => track::DoublePinTopology::OneConnector,
            1. => track::DoublePinTopology::TwoConnectors,
            _ => return 0,
        };
        let spec = track::DoublePinShoe {
            topology,
            width,
            connector_length,
            connector_radius,
            guide_pin: crate::math::Vec3::new(px, py, pz),
        };
        let bodies = track::DoublePinBodies {
            shoe: super::geometry::pose(*shoe),
            connector_left: super::geometry::pose(*left),
            connector_right: super::geometry::pose(*right),
        };
        if lateral > 1 {
            return 0;
        }
        let Some(hits) =
            sprocket.contacts(&spec, super::geometry::pose(*gear), &bodies, lateral != 0)
        else {
            return 0;
        };
        data.clear();
        data.push(hits.len() as f64);
        for hit in hits {
            let c = hit.contact;
            data.extend([hit.feature as u8 as f64, c.depth, c.effective_radius]);
            for p in [c.normal, c.point_a, c.point_b] {
                data.extend([p.x, p.y, p.z]);
            }
        }
        data.len()
    })
}

/// Place the trailing arm of a damper suspension. The text input is a Chrono
/// Rotational- or TranslationalDamperSuspension file. The numbers are the
/// chassis pose (xyz, wxyz) and the suspension location. Return 34 numbers: the
/// translational flag, the arm pose, the chassis and wheel pins, the joint pose,
/// the two shock points (zero when rotational), the shock length, the arm mass,
/// the arm inertia, the rest angle and the preload.
#[no_mangle]
pub extern "C" fn track_damper_arm() -> usize {
    let Some(s) = read_json(track::DamperSuspension::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[x, y, z, w, i, j, k, lx, ly, lz] = data.as_slice() else {
            return 0;
        };
        let Some(pose) = s.arm_pose(
            super::geometry::pose([x, y, z, w, i, j, k]),
            crate::math::Vec3::new(lx, ly, lz),
        ) else {
            return 0;
        };
        let translational = matches!(s.shock, track::Shock::Translational { .. });
        data.clear();
        data.push(f64::from(translational));
        data.extend(super::geometry::fields(pose.arm));
        for p in [pose.chassis_pin, pose.wheel_pin] {
            data.extend([p.x, p.y, p.z]);
        }
        data.extend(super::geometry::fields(pose.joint));
        for p in pose.shock.unwrap_or([crate::math::Vec3::ZERO; 2]) {
            data.extend([p.x, p.y, p.z]);
        }
        let inertia = s.arm_inertia;
        data.extend([
            pose.shock_length(),
            s.arm_mass,
            inertia.x,
            inertia.y,
            inertia.z,
            s.rest_angle,
            s.preload,
        ]);
        data.len()
    })
}

/// Spring torque and shock load of a damper suspension from the carrier angle,
/// the angle rate and the shock length rate. Return the spring torque in N·m
/// and the shock torque in N·m, or the shock force in N when translational.
#[no_mangle]
pub extern "C" fn track_damper_loads() -> usize {
    let Some(s) = read_json(track::DamperSuspension::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[angle, angle_rate, shock_rate] = data.as_slice() else {
            return 0;
        };
        let loads = s.loads(angle, angle_rate, shock_rate);
        data.clear();
        data.extend([loads.spring_torque, loads.shock]);
        data.len()
    })
}

/// Place the carrier of an idler. The text input is a Chrono DistanceIdler or
/// TranslationalIdler file. The numbers are the chassis pose (xyz, wxyz) and the
/// idler location in the chassis frame. Return 32 numbers: the distance flag,
/// the carrier pose, the wheel centre, the joint pose, the two tensioner end
/// points, their separation, the carrier mass and inertia, the pitch angle, then
/// the ramp time and final distance (distance idler) or the free length and
/// preload (translational idler).
#[no_mangle]
pub extern "C" fn track_idler_pose() -> usize {
    let Some(idler) = read_json(track::Idler::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[x, y, z, w, i, j, k, lx, ly, lz] = data.as_slice() else {
            return 0;
        };
        let Some(pose) = idler.carrier_pose(
            super::geometry::pose([x, y, z, w, i, j, k]),
            crate::math::Vec3::new(lx, ly, lz),
        ) else {
            return 0;
        };
        let (distance, a, b) = match idler.tensioner {
            track::Tensioner::Distance { time, distance, .. } => (1., time, distance),
            track::Tensioner::Spring {
                free_length,
                preload,
                ..
            } => (0., free_length, preload),
        };
        data.clear();
        data.push(distance);
        data.extend(super::geometry::fields(pose.carrier));
        data.extend([pose.wheel.x, pose.wheel.y, pose.wheel.z]);
        data.extend(super::geometry::fields(pose.joint));
        for p in pose.tensioner {
            data.extend([p.x, p.y, p.z]);
        }
        let inertia = idler.carrier_inertia;
        data.extend([
            pose.tensioner_length(),
            idler.carrier_mass,
            inertia.x,
            inertia.y,
            inertia.z,
            idler.pitch_angle,
            a,
            b,
        ]);
        data.len()
    })
}

/// Force of the spring tensioner of a translational idler. The numbers are the
/// tensioner length in m and its rate in m/s. Return the force in N, or 0
/// numbers for a distance idler.
#[no_mangle]
pub extern "C" fn track_idler_tension() -> usize {
    let Some(idler) = read_json(track::Idler::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[length, rate] = data.as_slice() else {
            return 0;
        };
        let Some(force) = idler.tension(length, rate) else {
            return 0;
        };
        data.clear();
        data.push(force);
        1
    })
}

/// Target distance of the linear actuator of a distance idler. The numbers are
/// the assembled distance in m and the time in s. Return the distance in m, or 0
/// numbers for a translational idler.
#[no_mangle]
pub extern "C" fn track_idler_extension() -> usize {
    let Some(idler) = read_json(track::Idler::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[initial, time] = data.as_slice() else {
            return 0;
        };
        let Some(distance) = idler.actuator_distance(initial, time) else {
            return 0;
        };
        data.clear();
        data.push(distance);
        1
    })
}

/// Place a track wheel. The text input is a Chrono DoubleTrackWheel or
/// SingleTrackWheel file. The numbers are the chassis pose (xyz, wxyz) and the
/// wheel location in the chassis frame. Return the double flag, radius, width,
/// gap, mass, inertia (3), friction and restitution, the wheel pose (7), the
/// joint pose (7), the cylinder count, then nine numbers per cylinder: the
/// pose (7), radius and height, in the world frame.
#[no_mangle]
pub extern "C" fn track_wheel() -> usize {
    let Some(wheel) = read_json(track::TrackWheel::from_json) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        let &[x, y, z, w, i, j, k, lx, ly, lz] = data.as_slice() else {
            return 0;
        };
        let Some(pose) = wheel.pose(
            super::geometry::pose([x, y, z, w, i, j, k]),
            crate::math::Vec3::new(lx, ly, lz),
        ) else {
            return 0;
        };
        data.clear();
        let inertia = wheel.inertia;
        data.extend([
            f64::from(wheel.double),
            wheel.radius,
            wheel.width,
            wheel.gap,
            wheel.mass,
            inertia.x,
            inertia.y,
            inertia.z,
            wheel.material.friction.unwrap_or(0.),
            wheel.material.restitution.unwrap_or(0.),
        ]);
        data.extend(super::geometry::fields(pose.wheel));
        data.extend(super::geometry::fields(pose.joint));
        data.push(pose.cylinders.len() as f64);
        for c in &pose.cylinders {
            data.extend(super::geometry::fields(c.frame));
            data.extend([c.radius, c.height]);
        }
        data.len()
    })
}

// Custom double-pin assembly: shoe count, topology (0 one connector, 1 two),
// teeth, sprocket assembly radius, idler radius, road wheel radius, shoe length,
// connector length, shoe width and shoe height, then the sprocket, idler and
// road wheel centres.
fn read_double_pin(data: &[f64]) -> Option<track::DoublePinSpec> {
    let [count, topology, teeth, assembly_radius, idler_radius, wheel_radius, shoe_length, connector_length, width, shoe_height, coords @ ..] =
        data
    else {
        return None;
    };
    let (points, extra) = coords.as_chunks::<3>();
    if !extra.is_empty() || !(3..=4098).contains(&points.len()) {
        return None;
    }
    let xyz = |&[x, y, z]: &[f64; 3]| crate::math::Vec3::new(x, y, z);
    let base = track::DoublePinSpec::m113(true)?;
    Some(track::DoublePinSpec {
        sprocket: xyz(&points[0]),
        idler: xyz(&points[1]),
        road_wheels: points[2..].iter().map(xyz).collect(),
        gear: track::DoublePinSprocket {
            teeth: super::geometry::index(*teeth)?,
            assembly_radius: *assembly_radius,
            ..base.gear
        },
        shoe: track::DoublePinShoe {
            topology: match *topology {
                0. => track::DoublePinTopology::OneConnector,
                1. => track::DoublePinTopology::TwoConnectors,
                _ => return None,
            },
            width: *width,
            connector_length: *connector_length,
            ..base.shoe
        },
        shoe_length: *shoe_length,
        shoe_height: *shoe_height,
        idler_radius: *idler_radius,
        wheel_radius: *wheel_radius,
        count: super::geometry::index(*count)?,
    })
}

/// Assemble a double-pin track. Model 0 reads the custom values, 1 and 2 are the
/// M113 left and right tracks. Return the layout as the counterclockwise flag,
/// the missing distance, the closure error and then 33 numbers per shoe: the
/// shoe, left connector and right connector poses (xyz and wxyz) and the four
/// pin locations.
#[no_mangle]
pub extern "C" fn track_double_pin(model: u32) -> usize {
    let spec = match model {
        0 => DATA.with_borrow(|data| read_double_pin(data)),
        1 | 2 => track::DoublePinSpec::m113(model == 1),
        _ => None,
    };
    let Some((spec, layout)) = spec.and_then(|s| Some((s.clone(), s.assemble()?))) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(layout.ccw),
            layout.missing_distance,
            layout.closure_error(),
        ]);
        for frames in &layout.shoes {
            for frame in [frames.shoe, frames.connector_left, frames.connector_right] {
                let (p, q) = (frame.position, frame.rotation);
                data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            }
            let pins = spec.shoe.pins(spec.shoe_length, frames, layout.ccw);
            for p in [
                pins.shoe_left,
                pins.shoe_right,
                pins.next_left,
                pins.next_right,
            ] {
                data.extend([p.x, p.y, p.z]);
            }
        }
        data.len()
    })
}

/// Kinds of the shoe-to-connector and connector-to-next-shoe joints of a
/// double-pin shoe, for a topology (0 one connector, 1 two), bushing data
/// and shoe index. Return 0 for an invalid combination, otherwise
/// `1 + 3 * first + second` with 0 revolute, 1 spherical and 2 universal.
#[no_mangle]
pub extern "C" fn track_double_pin_joints(topology: u32, bushings: u32, index: u32) -> u32 {
    let shoe = track::DoublePinShoe {
        topology: match topology {
            0 => track::DoublePinTopology::OneConnector,
            1 => track::DoublePinTopology::TwoConnectors,
            _ => return 0,
        },
        ..match track::DoublePinShoe::m113() {
            Some(shoe) => shoe,
            None => return 0,
        }
    };
    if bushings > 1 {
        return 0;
    }
    let kind = |k: track::DoublePinJoint| match k {
        track::DoublePinJoint::Revolute => 0,
        track::DoublePinJoint::Spherical => 1,
        track::DoublePinJoint::Universal => 2,
    };
    shoe.joints(bushings != 0, index as usize)
        .map_or(0, |[a, b]| 1 + 3 * kind(a) + kind(b))
}

thread_local! {
    static PAIR: RefCell<Option<track::M113TrackPair>> = const { RefCell::new(None) };
    static DRIVE: RefCell<Option<track::M113Track>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn track_drive_init(left: u32, angle: f64, speed: f64) -> bool {
    if left > 1 {
        return false;
    }
    let Some(drive) = track::M113Track::new(left != 0, angle, speed) else {
        return false;
    };
    DRIVE.set(Some(drive));
    true
}

#[no_mangle]
pub extern "C" fn track_drive_step(dt: f64, shaft_load: f64) -> bool {
    DRIVE.with_borrow_mut(|drive| {
        drive
            .as_mut()
            .and_then(|d| d.step(dt, shaft_load))
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn track_belt_loads(
    dt: f64,
    start: f64,
    end: f64,
    height: f64,
    vx: f64,
    vz: f64,
    friction: f64,
) -> usize {
    let belt = track::TrackBelt {
        span: [start, end],
        height,
        velocity: crate::math::Vec3::new(vx, 0., vz),
        friction,
    };
    DRIVE.with_borrow(|drive| {
        let Some(loads) = drive.as_ref().and_then(|d| d.belt_loads(dt, belt)) else {
            return 0;
        };
        export_loads(loads)
    })
}

#[no_mangle]
pub extern "C" fn track_drive_step_loaded(dt: f64, shaft_load: f64, gx: f64, gz: f64) -> bool {
    use crate::math::Vec3;
    DRIVE.with_borrow_mut(|drive| {
        let Some(drive) = drive else {
            return false;
        };
        DATA.with_borrow(|data| {
            if data.len() != 9 * drive.state().shoes.len() {
                return false;
            }
            let loads = read_loads(data);
            drive
                .step_loaded(dt, shaft_load, Vec3::new(gx, 0., gz), &loads)
                .is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn track_drive_state() -> usize {
    DRIVE.with_borrow(|drive| {
        let Some(drive) = drive else {
            return 0;
        };
        let s = drive.state();
        DATA.with_borrow_mut(|data| {
            data.clear();
            write_track(data, s);
            data.len()
        })
    })
}

fn export_loads(loads: Vec<track::ShoeLoad>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        for load in loads {
            for v in [load.point, load.force, load.moment] {
                data.extend([v.x, v.y, v.z]);
            }
        }
        data.len()
    })
}

fn read_loads(data: &[f64]) -> Vec<track::ShoeLoad> {
    use crate::math::Vec3;
    data.as_chunks::<9>()
        .0
        .iter()
        .map(|&[x, y, z, fx, fy, fz, mx, my, mz]| track::ShoeLoad {
            point: Vec3::new(x, y, z),
            force: Vec3::new(fx, fy, fz),
            moment: Vec3::new(mx, my, mz),
        })
        .collect()
}

fn write_track(data: &mut Vec<f64>, s: &track::TrackState) {
    data.extend([
        s.time,
        s.angle,
        s.speed,
        s.shaft_speed,
        s.contacts as f64,
        s.gear_torque,
    ]);
    for v in [s.gear_force, s.chassis_force] {
        data.extend([v.x, v.y, v.z]);
    }
    for shoe in &s.shoes {
        let q = shoe.frame.rotation;
        for v in [shoe.frame.position, shoe.velocity, shoe.contact_force] {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend([q.w, q.x, q.y, q.z, shoe.speed, shoe.tension]);
    }
}

#[no_mangle]
pub extern "C" fn track_pair_init(
    left_angle: f64,
    right_angle: f64,
    left_speed: f64,
    right_speed: f64,
) -> bool {
    let Some(pair) =
        track::M113TrackPair::new([left_angle, right_angle], [left_speed, right_speed])
    else {
        return false;
    };
    PAIR.set(Some(pair));
    true
}

#[no_mangle]
pub extern "C" fn track_pair_suspended_init(
    left_angle: f64,
    right_angle: f64,
    left_speed: f64,
    right_speed: f64,
) -> bool {
    let Some(pair) =
        track::M113TrackPair::suspended([left_angle, right_angle], [left_speed, right_speed])
    else {
        return false;
    };
    PAIR.set(Some(pair));
    true
}

/// Input is five arm angles and the idler position for each side.
#[no_mangle]
pub extern "C" fn track_pair_wheels_init(
    left_angle: f64,
    right_angle: f64,
    left_speed: f64,
    right_speed: f64,
) -> bool {
    let Some(pair) = DATA.with_borrow(|data| {
        let values: &[f64; 12] = data.as_slice().try_into().ok()?;
        let mounts = [0, 6].map(|k| track::M113WheelMounts {
            arm_angles: std::array::from_fn(|j| values[k + j]),
            idler_position: values[k + 5],
        });
        track::M113TrackPair::with_wheels(
            [left_angle, right_angle],
            [left_speed, right_speed],
            mounts,
        )
    }) else {
        return false;
    };
    PAIR.set(Some(pair));
    true
}

#[no_mangle]
pub extern "C" fn track_pair_belt_loads(
    side: usize,
    dt: f64,
    start: f64,
    end: f64,
    height: f64,
    vx: f64,
    vz: f64,
    friction: f64,
) -> usize {
    let belt = track::TrackBelt {
        span: [start, end],
        height,
        velocity: crate::math::Vec3::new(vx, 0., vz),
        friction,
    };
    PAIR.with_borrow(|pair| {
        let Some(loads) = pair.as_ref().and_then(|p| p.belt_loads(side, dt, belt)) else {
            return 0;
        };
        export_loads(loads)
    })
}

#[no_mangle]
pub extern "C" fn track_pair_step(
    dt: f64,
    left: f64,
    right: f64,
    gx: f64,
    gz: f64,
    loaded: u32,
) -> bool {
    let g = crate::math::Vec3::new(gx, 0., gz);
    PAIR.with_borrow_mut(|pair| {
        let Some(pair) = pair else {
            return false;
        };
        let result = match pair_loads(pair, loaded) {
            Some((loads, n)) => pair.step_loaded(dt, [left, right], g, [&loads[..n], &loads[n..]]),
            None if loaded == 0 => pair.step(dt, [left, right], g),
            None => return false,
        };
        result.is_some()
    })
}

fn pair_loads(pair: &track::M113TrackPair, loaded: u32) -> Option<(Vec<track::ShoeLoad>, usize)> {
    let [n, m] = pair.tracks().map(|t| t.shoes.len());
    DATA.with_borrow(|data| {
        (loaded == 1 && data.len() == 9 * (n + m)).then(|| (read_loads(data), n))
    })
}

#[no_mangle]
pub extern "C" fn track_pair_driven(
    dt: f64,
    torque: f64,
    steering: f64,
    braking: f64,
    gyration: u32,
    gx: f64,
    gz: f64,
    loaded: u32,
) -> usize {
    if gyration > 1 {
        return 0;
    }
    let controls = track::M113Controls {
        torque,
        steering,
        braking,
        gyration: gyration != 0,
    };
    let g = crate::math::Vec3::new(gx, 0., gz);
    PAIR.with_borrow_mut(|pair| {
        let Some(pair) = pair else {
            return 0;
        };
        let data = pair_loads(pair, loaded);
        let loads = match &data {
            Some((values, n)) => Some([&values[..*n], &values[*n..]]),
            None if loaded == 0 => None,
            None => return 0,
        };
        let Some(result) = pair.step_driven(dt, controls, g, loads) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(result.speed);
            out.extend(result.sprocket_torques);
            out.extend(result.brake_torques);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn track_pair_add_bds() -> bool {
    attach_driveline(track::M113TrackPair::with_bds)
}

#[no_mangle]
pub extern "C" fn track_pair_add_powertrain() -> bool {
    attach_driveline(track::M113TrackPair::with_powertrain)
}

fn attach_driveline(attach: fn(track::M113TrackPair) -> Option<track::M113TrackPair>) -> bool {
    PAIR.with_borrow_mut(|pair| {
        let Some(updated) = pair.clone().and_then(attach) else {
            return false;
        };
        *pair = Some(updated);
        true
    })
}

#[no_mangle]
pub extern "C" fn track_pair_disconnect_bds() -> bool {
    PAIR.with_borrow_mut(|pair| {
        pair.as_mut()
            .is_some_and(track::M113TrackPair::disconnect_bds)
    })
}

#[no_mangle]
pub extern "C" fn track_pair_step_powered(
    dt: f64,
    throttle: f64,
    steering: f64,
    braking: f64,
    lock: u32,
    mode: i32,
    gx: f64,
    gz: f64,
    loaded: u32,
) -> bool {
    use crate::powertrain::DriveMode;
    if lock > 1 {
        return false;
    }
    let driver = track::M113Driver {
        throttle,
        steering,
        braking,
        lock: lock != 0,
        mode: match mode {
            -1 => DriveMode::Reverse,
            0 => DriveMode::Neutral,
            1 => DriveMode::Forward,
            _ => return false,
        },
    };
    let g = crate::math::Vec3::new(gx, 0., gz);
    advance_shafts(loaded, |pair, loads| {
        pair.step_powered(dt, driver, g, loads).is_some()
    })
}

#[no_mangle]
pub extern "C" fn track_pair_step_bds(
    dt: f64,
    torque: f64,
    steering: f64,
    braking: f64,
    lock: u32,
    gx: f64,
    gz: f64,
    loaded: u32,
) -> bool {
    if lock > 1 {
        return false;
    }
    let controls = track::M113BdsControls {
        torque,
        steering,
        braking,
        lock: lock != 0,
    };
    let g = crate::math::Vec3::new(gx, 0., gz);
    advance_shafts(loaded, |pair, loads| {
        pair.step_bds(dt, controls, g, loads).is_some()
    })
}

fn advance_shafts(
    loaded: u32,
    run: impl FnOnce(&mut track::M113TrackPair, Option<[&[track::ShoeLoad]; 2]>) -> bool,
) -> bool {
    PAIR.with_borrow_mut(|pair| {
        let Some(pair) = pair else {
            return false;
        };
        let data = pair_loads(pair, loaded);
        let loads = match &data {
            Some((values, n)) => Some([&values[..*n], &values[*n..]]),
            None if loaded == 0 => None,
            None => return false,
        };
        run(pair, loads)
    })
}

#[no_mangle]
pub extern "C" fn track_pair_state() -> usize {
    PAIR.with_borrow(|pair| {
        let Some(pair) = pair else {
            return 0;
        };
        let c = pair.chassis();
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([c.pitch, c.speed]);
            for v in [c.position, c.velocity] {
                data.extend([v.x, v.y, v.z]);
            }
            for (k, s) in pair.tracks().into_iter().enumerate() {
                for v in [c.gear_positions[k], c.gear_velocities[k]] {
                    data.extend([v.x, v.y, v.z]);
                }
                write_track(data, s);
            }
            if let Some(wheels) = pair.wheels() {
                for w in wheels.as_flattened() {
                    data.extend([
                        w.mass,
                        w.inertia,
                        w.radius,
                        w.angle,
                        w.speed,
                        w.contacts as f64,
                        w.contact_torque,
                    ]);
                    for v in [
                        w.mount,
                        w.position,
                        w.velocity,
                        w.contact_force,
                        w.chassis_force,
                    ] {
                        data.extend([v.x, v.y, v.z]);
                    }
                }
            }
            if let Some(carriers) = pair.carriers() {
                for c in carriers.as_flattened() {
                    data.extend([c.mass, c.inertia, c.angle, c.speed, c.spring_torque]);
                    if let Some(axial) = c.axial {
                        data.extend([axial.length, axial.velocity, axial.force]);
                    } else {
                        data.extend([0.; 3]);
                    }
                    for v in [c.position, c.velocity, c.chassis_force, c.wheel_force] {
                        data.extend([v.x, v.y, v.z]);
                    }
                }
            }
            if let Some(s) = pair.bds() {
                data.extend([
                    s.drive_angle,
                    s.drive_speed,
                    s.box_angle,
                    s.box_speed,
                    s.gearbox_torque,
                ]);
                data.extend(s.sprocket_torques);
                for c in [s.lock, s.brakes[0], s.brakes[1]] {
                    data.extend([c.modulation, f64::from(c.slipping), c.reaction]);
                }
                data.push(f64::from(pair.bds_disconnected()));
            }
            if let Some(p) = pair.powertrain() {
                data.extend([
                    f64::from(p.gear),
                    p.ratio,
                    p.engine_speed,
                    p.engine_torque,
                    p.motor_speed,
                    p.shaft_torque,
                    p.applied_torque,
                ]);
            }
            data.len()
        })
    })
}

/// M113 component geometry and loads for prescribed left and right travel.
/// Input: chassis pose followed by five angles, five rates, idler position
/// and speed for each side. Return the number of output doubles.
#[no_mangle]
pub extern "C" fn track_m113_components() -> usize {
    use crate::composite::{Component, MassProperties};
    fn travel(x: &[f64]) -> track::M113Travel {
        track::M113Travel {
            angles: std::array::from_fn(|i| x[i]),
            speeds: std::array::from_fn(|i| x[5 + i]),
            idler_position: x[10],
            idler_speed: x[11],
        }
    }
    fn body(data: &mut Vec<f64>, c: &Component) {
        data.extend(super::geometry::fields(c.frame));
        data.extend([c.mass, c.inertia[0][0], c.inertia[1][1], c.inertia[2][2]]);
    }
    fn properties(data: &mut Vec<f64>, p: MassProperties) {
        let a = p.inertia;
        data.extend([
            p.mass, p.com.x, p.com.y, p.com.z, a[0][0], a[1][1], a[2][2], a[0][1], a[0][2], a[1][2],
        ]);
    }
    fn axial(data: &mut Vec<f64>, load: Option<track::AxialLoad>) {
        data.extend(load.map_or([0.; 3], |a| [a.length, a.velocity, a.force]));
    }
    DATA.with_borrow_mut(|data| {
        let [x, y, z, w, i, j, k, input @ ..] = data.as_slice() else {
            return 0;
        };
        if input.len() != 24 {
            return 0;
        }
        let reference = super::geometry::pose([*x, *y, *z, *w, *i, *j, *k]);
        let Some(model) = track::m113_components(reference, travel(input), travel(&input[12..]))
        else {
            return 0;
        };
        data.clear();
        body(data, &model.chassis);
        data.extend(super::geometry::fields(model.driver));
        for side in [model.left, model.right] {
            body(data, &side.sprocket);
            let idler = side.idler;
            body(data, &idler.carrier);
            body(data, &idler.wheel);
            for p in [
                idler.carrier_chassis,
                idler.tsda_chassis,
                idler.tsda_carrier,
            ] {
                data.extend([p.x, p.y, p.z]);
            }
            axial(data, Some(idler.tensioner));
            for s in side.suspensions {
                body(data, &s.arm);
                body(data, &s.wheel);
                for p in [s.arm_chassis, s.arm_wheel, s.shock_c, s.shock_a] {
                    data.extend([p.x, p.y, p.z]);
                }
                data.extend([s.angle, s.speed, s.spring_torque]);
                axial(data, s.shock);
            }
            data.push(side.shoes.len() as f64);
            for shoe in &side.shoes {
                body(data, shoe);
            }
            properties(data, side.properties);
        }
        properties(data, model.properties);
        data.len()
    })
}
