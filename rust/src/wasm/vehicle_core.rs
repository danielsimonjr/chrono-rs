// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Stateless operations of [crate::vehicle_core] on the shared value buffer.
use super::geometry::{DATA, INPUT};
use crate::{
    driveline::track::flag,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    powertrain::DriveMode,
    vehicle_core::{
        collision_family, extract_part_tag, extract_vehicle_tag, generate_tag, output_information,
        part_tag, transform_inertia_matrix, BaseTerrain, ChassisKinematics, DriverCommands,
        GearBox, InertiaSum, PartInertia, ShiftEvent, ShiftMode, TransmissionKind, WorldFrame,
        LOG_HEADER, MAX_FORWARD_GEARS,
    },
};
use std::cell::RefCell;

thread_local! {
    static GEARBOX: RefCell<Option<GearBox>> = const { RefCell::new(None) };
    static DRIVER: RefCell<DriverCommands> = RefCell::new(DriverCommands::default());
}

/// Largest number of parts of one inertia composition (24 doubles each).
pub const MAX_INERTIA_PARTS: usize = 1024;
const PART_WIDTH: usize = 24;

fn tag_input(x: f64) -> Option<u16> {
    (x.fract() == 0. && (0. ..=65535.).contains(&x)).then_some(x as u16)
}

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn q(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}

fn m(d: &[f64]) -> Matrix33 {
    Matrix([[d[0], d[1], d[2]], [d[3], d[4], d[5]], [d[6], d[7], d[8]]])
}

fn frame(d: &[f64]) -> Option<Frame> {
    let rotation = q(&d[3..]);
    (rotation.is_finite() && rotation.norm() >= f64::MIN_POSITIVE)
        .then(|| Frame::new(v(d), rotation))
}

fn world(kind: f64, d: &[f64]) -> Option<(WorldFrame, &[f64])> {
    match kind {
        0. => Some((WorldFrame::iso(), d)),
        1. => Some((WorldFrame::y_up(), d)),
        2. if d.len() >= 9 => Some((WorldFrame::from_rotation(m(d))?, &d[9..])),
        _ => None,
    }
}

fn operation(op: u32, d: &[f64]) -> Option<Vec<f64>> {
    if !d.iter().all(|x| x.is_finite()) {
        return None;
    }
    match (op, d) {
        // VehicleObjTag::Generate: tag and both extracted parts.
        (0, [vehicle, part]) => {
            let tag = generate_tag(tag_input(*vehicle)?, tag_input(*part)?);
            Some(vec![
                f64::from(tag),
                f64::from(extract_vehicle_tag(tag)),
                f64::from(extract_part_tag(tag)),
            ])
        }
        (1, [tag]) => {
            if tag.fract() != 0. || *tag < f64::from(i32::MIN) || *tag > f64::from(i32::MAX) {
                return None;
            }
            let tag = *tag as i32;
            Some(vec![
                f64::from(extract_vehicle_tag(tag)),
                f64::from(extract_part_tag(tag)),
            ])
        }
        // ChPart::TransformInertiaMatrix with two rotation quaternions.
        (2, [_, _, _, _, _, _, _, _, _, _, _, _, _, _]) => {
            let rotation = |s| Matrix33::from_quaternion(q(s));
            let j = transform_inertia_matrix(
                v(d),
                v(&d[3..]),
                rotation(&d[6..])?,
                rotation(&d[10..])?,
            )?;
            Some(j.0.as_flattened().to_vec())
        }
        // AddMass and AddInertiaProperties over a list of parts: the totals
        // (mass, weighted COM, inertia) after each part.
        (3, _) => {
            if d.is_empty()
                || !d.len().is_multiple_of(PART_WIDTH)
                || d.len() / PART_WIDTH > MAX_INERTIA_PARTS
            {
                return None;
            }
            let mut sum = InertiaSum::default();
            let mut out = Vec::with_capacity(d.len() / PART_WIDTH * 13);
            for p in d.as_chunks::<PART_WIDTH>().0 {
                sum.add(&PartInertia {
                    mass: p[0],
                    com: frame(&p[1..])?,
                    inertia: m(&p[8..]),
                    transform: frame(&p[17..])?,
                })?;
                out.push(sum.mass);
                out.extend([sum.weighted_com.x, sum.weighted_com.y, sum.weighted_com.z]);
                out.extend(sum.inertia.0.as_flattened());
            }
            Some(out)
        }
        // The constants of ChSubsysDefs.h: VehiclePartTag, TrackedCollisionFlag and
        // VehicleCollisionFamily, in the order of the header.
        (5, []) => {
            let tags = [
                part_tag::CHASSIS,
                part_tag::CHASSIS_REAR,
                part_tag::SUBCHASSIS,
                part_tag::SUSPENSION,
                part_tag::STEERING,
                part_tag::ANTIROLLBAR,
                part_tag::WHEEL,
                part_tag::TIRE,
                part_tag::SPROCKET,
                part_tag::IDLER,
                part_tag::TRACK_WHEEL,
                part_tag::SHOE,
                part_tag::TRACK_SUSPENSION,
            ];
            let flags = [
                flag::NONE,
                flag::CHASSIS,
                flag::SPROCKET_LEFT,
                flag::SPROCKET_RIGHT,
                flag::IDLER_LEFT,
                flag::IDLER_RIGHT,
                flag::WHEELS_LEFT,
                flag::WHEELS_RIGHT,
                flag::SHOES_LEFT,
                flag::SHOES_RIGHT,
                flag::ROLLERS_LEFT,
                flag::ROLLERS_RIGHT,
                flag::ALL,
            ];
            let families = [
                collision_family::CHASSIS,
                collision_family::TIRE,
                collision_family::WHEEL,
                collision_family::IDLER,
                collision_family::TRACK_WHEEL,
                collision_family::ROLLER,
                collision_family::SHOE,
            ];
            let mut out: Vec<f64> = tags.map(f64::from).to_vec();
            out.extend(flags.map(f64::from));
            out.extend(families.map(f64::from));
            out.extend(
                [
                    output_information::SPRINGS,
                    output_information::SHOCKS,
                    output_information::CONSTRAINTS,
                    output_information::TESTRIG,
                ]
                .map(f64::from),
            );
            Some(out)
        }
        // ChWorldFrame and the base ChTerrain: kind (0 ISO, 1 Y up, 2 a
        // row-major rotation matrix follows), compiled quirks flag, location.
        (4, [kind, quirks, rest @ ..]) => {
            let (world, rest) = world(*kind, rest)?;
            let [x, y, z]: [f64; 3] = rest.try_into().ok()?;
            if *quirks != 0. && *quirks != 1. {
                return None;
            }
            let compiled_quirks = *quirks == 1.;
            let loc = Vec3::new(x, y, z);
            let r = world.rotation();
            let terrain = BaseTerrain {
                world,
                compiled_quirks,
            };
            let sample = terrain.properties(loc)?;
            let mut out = vec![f64::from(u8::from(world.is_iso()))];
            let w = world.quaternion();
            out.extend([w.w, w.x, w.y, w.z]);
            out.extend(r.0.as_flattened());
            for u in [
                world.vertical(),
                world.forward(),
                world.to_iso(loc),
                world.from_iso(loc),
            ] {
                out.extend([u.x, u.y, u.z]);
            }
            out.push(world.height(loc));
            let p = world.project(loc);
            out.extend([p.x, p.y, p.z]);
            out.extend([
                sample.point.x,
                sample.point.y,
                sample.point.z,
                sample.height,
            ]);
            out.extend([
                sample.normal.x,
                sample.normal.y,
                sample.normal.z,
                sample.friction,
            ]);
            Some(out)
        }
        // ChChassis::Initialize: world (0 ISO, 1 Y up), COM frame in REF (7),
        // position, rotation, forward speed. Returns the COM frame (7), the COM
        // velocity and the REF frame in the COM frame (7).
        (5, [w, rest @ ..]) if rest.len() == 15 => {
            let (world, _) = world(*w, &[])?;
            let k = ChassisKinematics::initialize(
                &world,
                v(&rest[7..]),
                q(&rest[10..]),
                rest[14],
                frame(rest)?,
            )?;
            Some(chassis_state(&k))
        }
        // The ChChassis and ChVehicle queries: world, COM frame (7), REF in COM
        // (7), COM velocity, angular velocity, acceleration and angular
        // acceleration in world axes, terrain normal, a REF point, drag
        // coefficient, area, air density and the compiled quirks flag (0 or
        // 1) of the attitude angles. The yaw follows the terrain pitch.
        (6, [w, rest @ ..]) if rest.len() == 36 => {
            let (world, _) = world(*w, &[])?;
            let quirks = match rest[35] {
                0. => false,
                1. => true,
                _ => return None,
            };
            let k = ChassisKinematics {
                com: MovingFrame {
                    frame: frame(rest)?,
                    velocity: v(&rest[14..]),
                    angular_velocity: v(&rest[17..]),
                    acceleration: v(&rest[20..]),
                    angular_acceleration: v(&rest[23..]),
                },
                reference_in_com: frame(&rest[7..])?,
            };
            let point = v(&rest[29..]);
            let mut out = Vec::with_capacity(36);
            let r = k.rates();
            for u in [k.position(), k.linear_velocity(), r] {
                out.extend([u.x, u.y, u.z]);
            }
            let rot = k.rotation(&world);
            out.extend([
                rot.w,
                rot.x,
                rot.y,
                rot.z,
                k.speed(),
                k.com_speed(),
                k.turn_rate(&world),
            ]);
            for u in [
                k.point_location(point),
                k.point_velocity(point),
                k.point_acceleration(point),
                k.drag_force(rest[32], rest[33], rest[34])?,
            ] {
                out.extend([u.x, u.y, u.z]);
            }
            let (roll, pitch, yaw) = k.roll_pitch_yaw(&world, quirks)?;
            let (terrain_roll, terrain_pitch) = k.roll_pitch_on(v(&rest[26..]))?;
            out.extend([
                roll,
                pitch,
                k.slip_angle(),
                terrain_roll,
                terrain_pitch,
                yaw,
            ]);
            Some(out)
        }
        // ChChassisRear::Initialize behind a front chassis at rest or moving:
        // front COM frame (7), front REF in COM (7), front rear connector, rear
        // front connector, rear COM frame in REF (7).
        (7, _) if d.len() == 27 => {
            let front = ChassisKinematics {
                com: MovingFrame::from(frame(d)?),
                reference_in_com: frame(&d[7..])?,
            };
            let k = ChassisKinematics::initialize_rear(
                &front,
                v(&d[14..]),
                v(&d[17..]),
                frame(&d[20..])?,
            )?;
            Some(chassis_state(&k))
        }
        _ => None,
    }
}

fn chassis_state(k: &ChassisKinematics) -> Vec<f64> {
    let (c, r) = (k.com.frame, k.reference_in_com);
    let u = k.com.velocity;
    vec![
        c.position.x,
        c.position.y,
        c.position.z,
        c.rotation.w,
        c.rotation.x,
        c.rotation.y,
        c.rotation.z,
        u.x,
        u.y,
        u.z,
        r.position.x,
        r.position.y,
        r.position.z,
        r.rotation.w,
        r.rotation.x,
        r.rotation.y,
        r.rotation.z,
    ]
}

/// Run one operation on the values in the shared buffer. Returns the
/// count of result values, or 0 for a rejected input.
#[no_mangle]
pub extern "C" fn vehicle_core(op: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(out) = operation(op, data) else {
            return 0;
        };
        *data = out;
        data.len()
    })
}

/// `ChTransmission::Initialize` with the forward ratios in the shared buffer
/// (1 to 255 values) and the given reverse ratio. Replaces the previous gear
/// box only on success.
#[no_mangle]
pub extern "C" fn transmission_gears_init(manual: bool, reverse: f64) -> bool {
    let kind = if manual {
        TransmissionKind::Manual
    } else {
        TransmissionKind::Automatic
    };
    let Some(gearbox) = DATA.with_borrow(|forward| {
        if forward.len() > MAX_FORWARD_GEARS {
            return None;
        }
        GearBox::new(kind, forward, reverse)
    }) else {
        return false;
    };
    GEARBOX.with(|g| g.replace(Some(gearbox)));
    true
}

fn event(e: Option<ShiftEvent>) -> i32 {
    match e {
        None => -1,
        Some(ShiftEvent::Unchanged) => 0,
        Some(ShiftEvent::Gear) => 1,
        Some(ShiftEvent::Neutral) => 2,
    }
}

fn with_gearbox(f: impl FnOnce(&mut GearBox) -> Option<ShiftEvent>) -> i32 {
    event(GEARBOX.with_borrow_mut(|g| f(g.as_mut()?)))
}

/// `SetGear`: 0 unchanged, 1 `OnGearShift`, 2 `OnNeutralShift`, -1 rejected.
#[no_mangle]
pub extern "C" fn transmission_set_gear(gear: i32) -> i32 {
    with_gearbox(|g| g.set_gear(gear))
}

/// `ShiftUp` (`up`) or `ShiftDown`, with the codes of [transmission_set_gear].
#[no_mangle]
pub extern "C" fn transmission_shift(up: bool) -> i32 {
    with_gearbox(|g| Some(if up { g.shift_up() } else { g.shift_down() }))
}

/// `SetDriveMode`: 0 forward, 1 neutral, 2 reverse. -1 for a manual gear box.
#[no_mangle]
pub extern "C" fn transmission_set_drive_mode(mode: u32) -> i32 {
    let mode = match mode {
        0 => DriveMode::Forward,
        1 => DriveMode::Neutral,
        2 => DriveMode::Reverse,
        _ => return -1,
    };
    with_gearbox(|g| g.set_drive_mode(mode))
}

/// `SetShiftMode`: 0 automatic, 1 manual. False for a manual gear box.
#[no_mangle]
pub extern "C" fn transmission_set_shift_mode(mode: u32) -> bool {
    let mode = match mode {
        0 => ShiftMode::Automatic,
        1 => ShiftMode::Manual,
        _ => return false,
    };
    GEARBOX.with_borrow_mut(|g| g.as_mut().is_some_and(|g| g.set_shift_mode(mode)))
}

/// Gear, ratio, maximum gear, drive mode and shift mode (-1 for a manual
/// gear box) in the shared buffer. Returns 5, or 0 without a gear box.
#[no_mangle]
pub extern "C" fn transmission_gear_state() -> usize {
    let Some(state) = GEARBOX.with_borrow(|g| {
        let g = g.as_ref()?;
        let drive = match g.drive_mode() {
            None => -1.,
            Some(DriveMode::Forward) => 0.,
            Some(DriveMode::Neutral) => 1.,
            Some(DriveMode::Reverse) => 2.,
        };
        let shift = match g.shift_mode() {
            None => -1.,
            Some(ShiftMode::Automatic) => 0.,
            Some(ShiftMode::Manual) => 1.,
        };
        Some([
            f64::from(g.gear()),
            g.ratio(),
            f64::from(g.max_gear()),
            drive,
            shift,
        ])
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(state);
        data.len()
    })
}

/// `ChDriver::SetSteering`, `SetThrottle`, `SetBraking` and `SetClutch`, all
/// or none: false and no change if any value is NaN.
#[no_mangle]
pub extern "C" fn driver_commands_set(
    steering: f64,
    throttle: f64,
    braking: f64,
    clutch: f64,
) -> bool {
    if [steering, throttle, braking, clutch]
        .iter()
        .any(|x| x.is_nan())
    {
        return false;
    }
    DRIVER.with_borrow_mut(|d| {
        d.set_steering(steering)
            && d.set_throttle(throttle)
            && d.set_braking(braking)
            && d.set_clutch(clutch)
    })
}

/// `GetInputs`: steering, throttle, braking and clutch in the shared buffer.
#[no_mangle]
pub extern "C" fn driver_commands_inputs() -> usize {
    let i = DRIVER.with_borrow(DriverCommands::inputs);
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([i.steering, i.throttle, i.brake, i.clutch]);
        data.len()
    })
}

/// Text in the byte buffer: 0 the log header, 1 the log line at `time`, 2
/// the ASCII checkpoint. Returns the byte count, 0 for another kind or a
/// non-finite time.
#[no_mangle]
pub extern "C" fn driver_commands_text(kind: u32, time: f64) -> usize {
    let text = DRIVER.with_borrow(|d| match kind {
        0 => Some(LOG_HEADER.to_owned()),
        1 if time.is_finite() => Some(d.log_line(time)),
        2 => Some(d.checkpoint_text()),
        _ => None,
    });
    let Some(text) = text else { return 0 };
    INPUT.with_borrow_mut(|bytes| {
        bytes.clear();
        bytes.extend_from_slice(text.as_bytes());
        bytes.len()
    })
}

/// `ReadCheckpoint` from the text in the byte buffer.
#[no_mangle]
pub extern "C" fn driver_commands_read() -> bool {
    let Some(ok) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        Some(DRIVER.with_borrow_mut(|d| d.read_checkpoint(text)))
    }) else {
        return false;
    };
    ok
}
