//! Assemble a wheeled vehicle from a manifest and an in-memory part catalog.
use super::shafts::{with_parts, with_train_mut};
use super::{
    antiroll::write_bar,
    axle::{
        write_generic, write_guided, write_leaf, write_reduced, write_rigid, write_sae,
        write_solid, write_truck, SAE_SIZE,
    },
    chassis::{read_parts, write_chassis},
    double::write_double,
    driveline::save_ids,
    geometry::{DATA, INPUT},
    independent::{write_multi, write_single, write_strut},
    semi::write_semi,
    steering::{pitman_ids, rack_ids, rotary_values},
    three::write_three,
};
use crate::{
    antiroll::AntirollBar,
    chassis::Chassis,
    coupled::Couplings,
    driveline::ShaftDriveline,
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::Driveline,
    shaft::checkpoint::Train,
    wheel::FialaTire,
    wheeled::{
        Axle, AxleSpec, Balancer, BalancerSpec, BrakePart, MultiAxleAssembly, MultiAxleSpec,
        ShaftVehicleSpec, SimpleDrive, SimpleVehicleSpec, Steering, TrailerSpec, VehicleAssembly,
        VehicleSpec, WalkingBeamSpec, WheelBrake, XwdDrive, XwdVehicleSpec,
    },
};
use std::collections::BTreeMap;

// NUL-separated UTF-8 fields: manifest, optional tire, then filename/asset pairs.
fn parse<S>(
    use_alternate: u32,
    from_json: impl FnOnce(&str, &BTreeMap<&str, &str>) -> Option<S>,
    alternate: impl FnOnce(&str, &BTreeMap<&str, &str>) -> Option<S>,
) -> Option<(S, Option<FialaTire>)> {
    if use_alternate > 1 {
        return None;
    }
    INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let manifest = fields.next()?;
        let tire = fields.next()?;
        let parts = read_parts(fields)?;
        let spec = if use_alternate == 1 {
            alternate(manifest, &parts)?
        } else {
            from_json(manifest, &parts)?
        };
        let tire = if tire.is_empty() {
            None
        } else {
            Some(FialaTire::from_json(tire)?)
        };
        Some((spec, tire))
    })
}

// Prefix the existing handle records with their lengths for variant decoding.
fn write_axle(data: &mut Vec<f64>, axle: Axle) {
    let start = data.len();
    data.push(0.);
    match axle {
        Axle::Double(axle) => write_double(data, *axle),
        Axle::Reduced(axle) => write_reduced(data, *axle),
        Axle::Generic(axle) => write_generic(data, *axle),
        Axle::Guided(axle) => write_guided(data, *axle),
        Axle::Leaf(axle) => write_leaf(data, *axle),
        Axle::Rigid(axle) => write_rigid(data, axle),
        Axle::Semi(axle) => write_semi(data, *axle),
        Axle::Sae(axle) => write_sae(data, *axle),
        Axle::Solid(axle) => write_solid(data, *axle),
        Axle::Truck(axle) => write_truck(data, *axle),
        Axle::Single(axle) => write_single(data, *axle),
        Axle::Three(axle) => write_three(data, *axle),
        Axle::Strut(axle) => write_strut(data, *axle),
        Axle::Multi(axle) => write_multi(data, *axle),
    }
    data[start] = (data.len() - start - 1) as f64;
}

fn write_ids(data: &mut Vec<f64>, ids: &[usize]) {
    data.push(ids.len() as f64);
    data.extend(ids.iter().map(|&id| id as f64));
}

fn write_steering_system(data: &mut Vec<f64>, steering: Steering, rear: Option<Chassis>) {
    match steering {
        Steering::Rack(rack) => write_ids(data, &rack_ids(rack)),
        Steering::Column(p) => {
            data.push(14.);
            super::steering::write_column(data, p);
        }
        Steering::Pitman(pitman) => write_ids(data, &pitman_ids(pitman)),
        Steering::Rotary(arm) => {
            // A reserved slot distinguishes the rotary record from six Pitman IDs.
            data.push(7.);
            data.extend(rotary_values(arm));
            data.push(0.);
        }
        Steering::Articulated {
            joint, actuator, ..
        } => {
            data.push(25.);
            write_chassis(data, rear.expect("articulated rear chassis"));
            data.extend([joint as f64, actuator as f64]);
        }
    }
}

fn write_bars(data: &mut Vec<f64>, bars: impl IntoIterator<Item = Option<AntirollBar>>) {
    for bar in bars {
        if let Some(bar) = bar {
            write_bar(data, bar);
        } else {
            data.extend([-1.; 6]);
        }
    }
}

fn write_outer(data: &mut Vec<f64>, wheels: impl IntoIterator<Item = Option<[usize; 2]>>) {
    for pair in wheels {
        data.extend(pair.map_or([-1.; 2], |ids| ids.map(|id| id as f64)));
    }
}

// Reserve the largest record before the world can be changed. Both vehicle
// APIs publish the final body count and use the same coupled installation.
pub(super) fn assemble<V>(
    capacity: usize,
    build: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> Option<V>,
    write: impl FnOnce(&mut Vec<f64>, V),
) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(capacity).is_err() {
            return 0;
        }
        let result = with_parts(|world, train, couplings| {
            let vehicle = build(world, train, couplings)?;
            Some((vehicle, world.bodies().len()))
        });
        let Some((vehicle, count)) = result else {
            return 0;
        };
        data.push(count as f64);
        write(data, vehicle);
        debug_assert!(data.len() <= capacity);
        data.len()
    })
}

// The SAE axle has the longest record, including both leaf assemblies.
const MAX_AXLE: usize = 1 + SAE_SIZE;
const HEADER: usize = 2 + 23; // body count, wheelbase and chassis
const COMMON: usize = HEADER + (1 + 25) + 2 * MAX_AXLE + 4 + 2 * 6 + 2 + 4;

fn install<L, B>(
    extra: usize,
    build: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> Option<VehicleAssembly<L, B>>,
    write_brake: impl Fn(&mut Vec<f64>, B),
    write_line: impl FnOnce(&mut Vec<f64>, L),
) -> usize {
    assemble(COMMON + extra, build, |data, vehicle| {
        data.push(vehicle.wheelbase);
        write_chassis(data, vehicle.chassis);
        write_steering_system(data, vehicle.steering, vehicle.rear_chassis);
        write_axle(data, vehicle.front);
        write_axle(data, vehicle.rear);
        data.extend(vehicle.wheels.map(|id| id as f64));
        for brake in vehicle.brakes {
            write_brake(data, brake);
        }
        write_bars(data, vehicle.bars);
        write_line(data, vehicle.line);
        data.extend(vehicle.driven.into_iter().map(|id| id as f64));
        // Keep the original one- or two-index tail on single-wheel vehicles.
        if vehicle.outer_wheels.iter().any(Option::is_some) {
            write_outer(data, vehicle.outer_wheels);
        }
    })
}

fn save_driveline(_: &mut Vec<f64>, line: ShaftDriveline) {
    save_ids(Some(line));
}

fn write_brake(data: &mut Vec<f64>, brake: WheelBrake) {
    match brake {
        WheelBrake::Hub(id) => data.extend([id as f64, -1., -1.]),
        WheelBrake::Shaft(b) => data.extend([b.shaft, b.clutch, b.coupling].map(|id| id as f64)),
    }
}

/// DATA contains total body count, wheelbase, chassis, length-prefixed
/// steering (rack, Pitman, rotary or rear chassis plus joint and actuator) and axle
/// records, four wheels, four brakes, two anti-roll bars
/// (six IDs per axle, -1 if absent), then driven axle indices.
/// Dual wheels append front and rear outer ID pairs (-1 for single wheels).
/// Use driveline_id for the matching driveline before the next installation.
#[no_mangle]
pub extern "C" fn wheeled_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some((mut spec, tire)) = parse(
        omit_contact,
        VehicleSpec::from_json,
        VehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    spec.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        |data, id| data.push(id as f64),
        save_driveline,
    )
}

/// Shaft drive with brake triples (hub, -1, -1) or (shaft, clutch, coupling).
/// As for wheeled_add, retrieve the shaft IDs using driveline_id.
#[no_mangle]
pub extern "C" fn wheeled_with_brakes_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some((mut spec, tire)) = parse(
        omit_contact,
        ShaftVehicleSpec::from_json,
        ShaftVehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    spec.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4 * 3,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        write_brake,
        save_driveline,
    )
}

/// INPUT holds NUL-separated UTF-8 fields: the WheeledTrailer file, an empty tire field, then filename/asset pairs.
/// The parent reference frame and the rear connector are local to the parent body. The record starts with the body
/// count and the axle count, then the rear chassis (23 values), the connector joint and actuator (-1 if passive),
/// then per axle a length-prefixed suspension record, two inner wheels, one brake triple (hub, -1, -1; or -1 for
/// all three without a brake) per side and six anti-roll bar IDs (-1 if absent).
#[no_mangle]
pub extern "C" fn trailer_add(
    body: usize,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    spin_left: f64,
    spin_right: f64,
) -> usize {
    let front = Chassis {
        body,
        reference: Frame {
            position: Vec3::new(px, py, pz),
            rotation: Quat::new(qw, qx, qy, qz),
        },
        rear: Vec3::new(rx, ry, rz),
        driver: None,
        front: None,
    };
    let Some((spec, tire)) = parse(0, TrailerSpec::from_json, TrailerSpec::from_json) else {
        return 0;
    };
    let mut spec = spec;
    spec.tire = tire;
    assemble(
        2 + 25 + spec.axles.len() * (MAX_AXLE + 2 + 6 + 6),
        |world, train, couplings| {
            spec.install(world, train, couplings, &front, [spin_left, spin_right])
        },
        |data, trailer| {
            data.push(trailer.axles.len() as f64);
            write_chassis(data, trailer.chassis);
            data.extend([
                trailer.joint as f64,
                trailer.actuator.map_or(-1., |id| id as f64),
            ]);
            let axles = trailer.axles.into_iter();
            for (((axle, wheels), brakes), bar) in axles
                .zip(trailer.wheels)
                .zip(trailer.brakes)
                .zip(trailer.bars)
            {
                write_axle(data, axle);
                data.extend(wheels.map(|id| id as f64));
                for brake in brakes {
                    data.extend(brake.map_or([-1.; 3], |id| [id as f64, -1., -1.]));
                }
                write_bars(data, [bar]);
            }
        },
    )
}

fn install_multi<V>(
    n: usize,
    extra: usize,
    build: impl FnOnce(&mut System, &mut Train, &mut Couplings, &[f64]) -> Option<V>,
    write: impl FnOnce(&mut Vec<f64>, V),
) -> usize {
    if !(2..=4).contains(&n) {
        return 0;
    }
    let mut rates = [0.; 8];
    let spin = &mut rates[..2 * n];
    let valid = DATA.with_borrow(|input| {
        if input.is_empty() {
            return true;
        }
        if input.len() != spin.len() || !input.iter().all(|v| v.is_finite()) {
            return false;
        }
        spin.copy_from_slice(input);
        true
    });
    if !valid {
        return 0;
    }
    // At most one steering record (up to seven values plus length)
    // per axle. Each axle also reserves two brake triples and a bar. The two
    // steering limits follow the driveline record.
    const PER_AXLE: usize = (1 + 7) + 1 + MAX_AXLE + 2 + 2 * 3 + 6 + 2 + 1;
    assemble(
        HEADER + 2 + n * PER_AXLE + extra + 2,
        |world, train, couplings| build(world, train, couplings, spin),
        write,
    )
}

fn write_multi_vehicle<L>(
    data: &mut Vec<f64>,
    specs: &[AxleSpec<BrakePart>],
    vehicle: MultiAxleAssembly<L>,
    write_line: impl FnOnce(&mut Vec<f64>, L),
) {
    super::suspension::keep(
        &vehicle.axles,
        specs.iter().map(|part| part.suspension.clone()),
    );
    data.push(vehicle.wheelbase);
    write_chassis(data, vehicle.chassis);
    data.extend([vehicle.axles.len() as f64, vehicle.steering.len() as f64]);
    for steering in vehicle.steering {
        write_steering_system(data, steering, None);
    }
    data.extend(
        vehicle
            .steering_indices
            .into_iter()
            .map(|index| index.map_or(-1., |id| id as f64)),
    );
    for axle in vehicle.axles {
        write_axle(data, axle);
    }
    data.extend(vehicle.wheels.into_iter().map(|id| id as f64));
    for brake in vehicle.brakes {
        write_brake(data, brake);
    }
    write_bars(data, vehicle.bars);
    write_outer(data, vehicle.outer_wheels);
    write_line(data, vehicle.line);
    // GetMinTurningRadius and GetMaxSteeringAngle, NaN where the estimate has no arcsine.
    data.extend([
        vehicle.turning_radius,
        vehicle.steering_angle.unwrap_or(f64::NAN),
    ]);
    data.extend(vehicle.driven.into_iter().map(|id| id as f64));
}

/// Two to four axles. INPUT holds the manifest and parts as in wheeled_add.
/// DATA initially holds 2*N wheel speeds in axle order, or an empty array
/// for zero initial spin. On success the common header is followed by axle
/// and steering counts, steering records, steering indices (-1 for none),
/// axle records, wheel pairs, brake triples, bar records, outer wheel pairs,
/// the driveline record, the minimum turning radius (m), the maximum steering
/// angle (rad, NaN without an arcsine) and the remaining driven indices. Read the shaft handles via driveline_id.
#[no_mangle]
pub extern "C" fn multi_axle_vehicle_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    omit_contact: u32,
) -> usize {
    let Some((mut spec, tire)) = parse(
        omit_contact,
        MultiAxleSpec::from_json,
        MultiAxleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    spec.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install_multi(
        spec.axles.len(),
        0,
        |world, train, couplings, spin| spec.install(world, train, couplings, frame, speed, spin),
        |data, vehicle| write_multi_vehicle(data, &spec.axles, vehicle, save_driveline),
    )
}

/// Chassis and ChBalancer of [balancer_place] from INPUT, or None. The
/// rotation must be a unit quaternion: it is checked before [Frame::new]
/// normalizes it.
fn place_balancer(
    bytes: &[u8],
    position: Vec3,
    rotation: Quat,
    speed: f64,
    location: Vec3,
    compiled_quirks: bool,
) -> Option<(System, crate::chassis::Chassis, BalancerSpec, Balancer)> {
    if (rotation.norm() - 1.).abs() > 1e-9 || !rotation.is_finite() {
        return None;
    }
    let frame = Frame::new(position, rotation);
    let text = std::str::from_utf8(bytes).ok()?;
    let (chassis, balancer) = text.split_once('\0')?;
    let spec = BalancerSpec::from_json(balancer)?;
    let mut world = System::default();
    let chassis = crate::chassis::ChassisSpec::from_json(chassis)?
        .install(&mut world, frame, speed, false)?;
    let placed = spec.install_with(&mut world, chassis, location, compiled_quirks)?;
    Some((world, chassis, spec, placed))
}

/// Place a ChBalancer on its own: INPUT holds the chassis JSON, a NUL and the
/// Balancer JSON. The chassis reference pose, forward speed and the balancer
/// location in chassis axes are arguments. DATA receives, for the left and
/// then the right beam, position, rotation (w, x, y, z), velocity, angular
/// velocity, mass, inertia, hinge point, hinge axis and the pitch limits:
/// 25 numbers each. Returns 50, or 0 for invalid input or compliant pins.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn balancer_place(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    compiled_quirks: bool,
) -> usize {
    let placed = INPUT.with_borrow(|bytes| {
        let (world, _, spec, placed) = place_balancer(
            bytes,
            Vec3::new(x, y, z),
            Quat::new(qw, qx, qy, qz),
            speed,
            Vec3::new(lx, ly, lz),
            compiled_quirks,
        )?;
        let mut out = Vec::with_capacity(50);
        for side in 0..2 {
            let beam = world.body(placed.beams[side])?;
            let crate::joints::Joint::Anchored {
                local_a,
                rotation: crate::joints::Rotation::LockRevolute { marker_a, .. },
                ..
            } = world.joints[placed.hinges?[side]]
            else {
                return None;
            };
            let (q, pivot, axis) = (
                beam.orientation,
                beam.point_to_world(local_a),
                // The hinge axis is the Z axis of the joint frame.
                beam.direction_to_world(marker_a.rotate(Vec3::Z)),
            );
            let p = beam.position;
            out.extend([p.x, p.y, p.z]);
            out.extend([q.w, q.x, q.y, q.z]);
            for v in [beam.velocity, beam.angular_velocity] {
                out.extend([v.x, v.y, v.z]);
            }
            out.extend([beam.mass(), beam.inertia.x, beam.inertia.y, beam.inertia.z]);
            for v in [pivot, axis] {
                out.extend([v.x, v.y, v.z]);
            }
            out.extend([-spec.maximum_pitch, spec.maximum_pitch]);
        }
        Some(out)
    });
    let Some(out) = placed else { return 0 };
    DATA.with_borrow_mut(|v| {
        *v = out;
        v.len()
    })
}

/// Composite mass properties of a ChBalancer placed as by [balancer_place]
/// (same INPUT and arguments): DATA receives the subsystem mass (kg), the
/// center of mass (m) and the row-major inertia about it (kg m^2), both in
/// the subchassis frame, as UpdateInertiaProperties reports them. Returns 13,
/// or 0 for invalid input.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn balancer_inertia(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    compiled_quirks: bool,
) -> usize {
    let location = Vec3::new(lx, ly, lz);
    let total = INPUT.with_borrow(|bytes| {
        let (world, chassis, _, placed) = place_balancer(
            bytes,
            Vec3::new(x, y, z),
            Quat::new(qw, qx, qy, qz),
            speed,
            location,
            compiled_quirks,
        )?;
        placed.inertia_properties(&world, chassis, location)
    });
    let Some(total) = total else { return 0 };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend([total.mass, total.com.x, total.com.y, total.com.z]);
        v.extend(total.inertia.iter().flatten());
        v.len()
    })
}

/// Largest step count of [balancer_swing].
const MAX_SWING_STEPS: u32 = 4096;

/// Swing the left beam of a ChBalancer into its pitch stop: INPUT holds the
/// chassis JSON, a NUL and the Balancer JSON, as for [balancer_place]. The
/// chassis is fixed at the given reference pose, the left beam starts with
/// pitch rate `rate` (rad/s) about the chassis Y axis, and the system takes
/// `steps` NSC steps of `dt` seconds under gravity -9.81 m/s² along Z, with
/// 100 PSOR iterations and a recovery speed of 0.6 m/s, as ChSystemNSC with
/// these settings. DATA receives per step the beam rotation (w, x, y, z),
/// angular velocity and position: 10 numbers. Returns their count, or 0 for
/// invalid input or more than 4096 steps.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn balancer_swing(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    compiled_quirks: bool,
    rate: f64,
    steps: u32,
    dt: f64,
) -> usize {
    use crate::{joints::Solver, physics::Nsc, solver::ChronoPsor};
    if steps == 0 || steps > MAX_SWING_STEPS || !rate.is_finite() || !(dt > 0. && dt.is_finite()) {
        return 0;
    }
    let rows = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let (chassis, balancer) = text.split_once('\0')?;
        let spec = BalancerSpec::from_json(balancer)?;
        let rotation = Quat::new(qw, qx, qy, qz);
        if (rotation.norm() - 1.).abs() > 1e-9 || !rotation.is_finite() {
            return None;
        }
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_nsc(Some(Nsc::default())).then_some(())?;
        world.joint_solver = Solver::ChronoPsor;
        world
            .set_chrono_psor_settings(ChronoPsor {
                max_iterations: 100,
                ..Default::default()
            })
            .then_some(())?;
        world
            .set_max_penetration_recovery_speed(Some(0.6))
            .then_some(())?;
        let chassis = crate::chassis::ChassisSpec::from_json(chassis)?.install(
            &mut world,
            Frame::new(Vec3::new(x, y, z), rotation),
            0.,
            true,
        )?;
        let placed =
            spec.install_with(&mut world, chassis, Vec3::new(lx, ly, lz), compiled_quirks)?;
        let beam = placed.beams[0];
        world.body_mut(beam)?.angular_velocity = rotation.rotate(Vec3::Y) * rate;
        let mut out = Vec::with_capacity(10 * steps as usize);
        for _ in 0..steps {
            world.step(dt).ok()?;
            let b = world.body(beam)?;
            let (q, w, p) = (b.orientation, b.angular_velocity, b.position);
            out.extend([q.w, q.x, q.y, q.z, w.x, w.y, w.z, p.x, p.y, p.z]);
        }
        Some(out)
    });
    let Some(rows) = rows else { return 0 };
    DATA.with_borrow_mut(|v| {
        *v = rows;
        v.len()
    })
}

/// Same as multi_axle_vehicle_add, with 31 values before the driven indices:
/// rear chassis, connector joint and torsion spring, then three left/right
/// pairs for balancer beams, hinges and limits. Compliant pins give their
/// bushing IDs in place of the hinges and -1 for the limits. Set replace_inertia to 1 to
/// supply explicit principal inertias for placeholder rear spindles.
#[no_mangle]
pub extern "C" fn walking_beam_vehicle_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    replace_inertia: u32,
    ix: f64,
    iy: f64,
    iz: f64,
) -> usize {
    let Some((mut spec, tire)) = parse(
        replace_inertia,
        WalkingBeamSpec::from_json,
        |text, parts| {
            WalkingBeamSpec::from_json_with_spindle_inertia(text, parts, Vec3::new(ix, iy, iz))
        },
    ) else {
        return 0;
    };
    spec.vehicle.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install_multi(
        spec.vehicle.axles.len(),
        23 + 2 + 3 * 2,
        |world, train, couplings, spin| spec.install(world, train, couplings, frame, speed, spin),
        |data, assembly| {
            write_multi_vehicle(data, &spec.vehicle.axles, assembly.vehicle, |data, line| {
                save_driveline(data, line);
                write_chassis(data, assembly.rear.chassis);
                data.extend([assembly.rear.joint as f64, assembly.torsion as f64]);
                let bar = assembly.balancer;
                let pins = bar.hinges.or(bar.bushings);
                for pair in [Some(bar.beams), pins, bar.limits] {
                    data.extend(pair.map_or([-1.; 2], |p| p.map(|id| id as f64)));
                }
            });
        },
    )
}

/// Same records as multi_axle_vehicle_add, with bias and a length-prefixed
/// list of driven spindle shafts immediately before the driven axle indices.
#[no_mangle]
pub extern "C" fn xwd_vehicle_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    omit_contact: u32,
) -> usize {
    let Some((mut spec, tire)) = parse(
        omit_contact,
        XwdVehicleSpec::from_json,
        XwdVehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    spec.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    let n = spec.axles.len();
    install_multi(
        n,
        2 + 2 * n,
        |world, train, couplings, spin| spec.install(world, train, couplings, frame, speed, spin),
        |data, vehicle| {
            write_multi_vehicle(data, &spec.axles, vehicle, |data, line| {
                data.push(line.bias);
                write_ids(data, &line.axles);
            });
        },
    )
}

// The command uses the returned IDs so it works with restored shaft trains.
fn xwd_drive(bias: f64) -> Option<XwdDrive> {
    DATA.with_borrow(|data| {
        if data.len() > 8 || data.iter().any(|&id| id as usize as f64 != id) {
            return None;
        }
        let ids: Vec<usize> = data.iter().map(|&id| id as usize).collect();
        super::shafts::live(&ids).then_some(())?;
        XwdDrive::new(bias, ids)
    })
}

/// Replace the driven shaft IDs in DATA with speed and spindle torques.
#[no_mangle]
pub extern "C" fn xwd_drive_apply(bias: f64, torque: f64) -> usize {
    let Some(line) = xwd_drive(bias) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        if data.try_reserve_exact(1).is_err() {
            return 0;
        }
        let Some((speed, torques)) = with_train_mut(|train| line.apply(train, torque)) else {
            return 0;
        };
        data.clear();
        data.push(speed);
        data.extend(torques);
        data.len()
    })
}

/// Clear the loads on the driven shaft IDs in DATA.
#[no_mangle]
pub extern "C" fn xwd_drive_release(bias: f64) -> bool {
    let Some(line) = xwd_drive(bias) else {
        return false;
    };
    with_train_mut(|train| line.release(train))
}

/// Same records as wheeled_add, with brake triples (hub, -1, -1) or
/// (shaft, clutch, coupling). The nine drive values precede the driven indices.
#[no_mangle]
pub extern "C" fn simple_vehicle_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some((mut spec, tire)) = parse(
        omit_contact,
        SimpleVehicleSpec::from_json,
        SimpleVehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    spec.tire = tire;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4 * 3 + 9,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        write_brake,
        |data, line| {
            let (fraction, ratios, biases) = line.model.parameters();
            data.extend(line.axles.map(|id| id as f64));
            data.push(fraction);
            data.extend(ratios);
            data.extend(biases);
        },
    )
}

// Keep all drive parameters in the caller's handle so checkpoint restore
// needs no independent per-instance table of simple drivelines.
fn simple_drive(
    axles: [usize; 4],
    fraction: f64,
    ratios: [f64; 2],
    biases: [f64; 2],
) -> Option<SimpleDrive> {
    super::shafts::live(&axles).then_some(())?;
    Some(SimpleDrive {
        axles,
        model: Driveline::new(fraction, ratios, biases)?,
    })
}

/// Return speed and (when loads changed) four spindle torques in DATA.
#[no_mangle]
pub extern "C" fn simple_drive_apply(
    fl: usize,
    fr: usize,
    rl: usize,
    rr: usize,
    fraction: f64,
    front_ratio: f64,
    rear_ratio: f64,
    front_bias: f64,
    rear_bias: f64,
    torque: f64,
) -> usize {
    let Some(line) = simple_drive(
        [fl, fr, rl, rr],
        fraction,
        [front_ratio, rear_ratio],
        [front_bias, rear_bias],
    ) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(5).is_err() {
            return 0;
        }
        let Some((speed, torques)) = with_train_mut(|train| line.apply(train, torque)) else {
            return 0;
        };
        data.push(speed);
        if let Some(values) = torques {
            data.extend(values);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn simple_drive_release(
    fl: usize,
    fr: usize,
    rl: usize,
    rr: usize,
    fraction: f64,
    front_ratio: f64,
    rear_ratio: f64,
    front_bias: f64,
    rear_bias: f64,
) -> bool {
    let Some(line) = simple_drive(
        [fl, fr, rl, rr],
        fraction,
        [front_ratio, rear_ratio],
        [front_bias, rear_bias],
    ) else {
        return false;
    };
    with_train_mut(|train| line.release(train))
}
