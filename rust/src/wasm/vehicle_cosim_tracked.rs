//! Wasm export of the tracked vehicle node of the vehicle co-simulation
//! (`ChVehicleCosimTrackedVehicleNode`, [TrackedVehicleNode]): the node over
//! the port's tracked vehicle at its initialized configuration
//! ([InitialTrackedVehicle]) beside a replay of the terrain rank of a
//! recorded run ([TrackedReplay]), both ranks in this instance. The node does
//! not step the vehicle, so the run covers the initialization and the
//! exchange of step 0. [cosim_tracked_open] makes either rank the node of
//! this instance instead, for a Web Worker that drives it through the
//! exports of [super::vehicle_cosim] (`cosim_poll`, `cosim_deliver`, ...).
//! [cosim_tracked_vehicle_open] opens the node over the stepped M113, which
//! detects wheel contacts unless the caller overrides them for a step.
//!
//! [TrackedVehicleNode]: crate::vehicle_cosim::tracked_vehicle::TrackedVehicleNode
use super::chassis::read_parts;
use super::geometry::{DATA, INPUT};
use super::vehicle_cosim_wheeled::{drawbar_rig, table_driver};
use crate::geometry::Contact;
use crate::math::Vec3;
use crate::physics::{ContactReport, Hit};
use crate::vehicle_cosim::replay::{Recorder, RigReplayNode, Trace};
use crate::vehicle_cosim::stepped_tracked::{
    SteppedTrackedVehicle, TrackedState, MAX_WHEEL_CONTACTS,
};
use crate::vehicle_cosim::tracked_vehicle::{
    InitialTrackedVehicle, TrackedReplay, TrackedVehicleModel, TrackedVehicleNode,
};
use crate::vehicle_cosim::{BodyState, TerrainForce, TrackedMbs, TrackedMbsNode};
use crate::vehicle_models::tracked_model::TrackedModel;
use std::cell::RefCell;

/// Largest INPUT of [cosim_tracked_replay], bytes: a trace of a few hundred
/// steps with the files of a vehicle.
pub const MAX_TRACKED_INPUT: usize = 8 << 20;

/// Run the tracked vehicle node of the trace in INPUT: the trace text, the
/// TrackedVehicle JSON, then name/text pairs of the files it names (relative
/// to the vehicle data directory), separated by NUL bytes. The vehicle
/// starts at (x, y, z) m with yaw `yaw` (rad); `steps` exchanges of
/// `step_size` (s) are asked. Returns the number of values written to the
/// DATA buffer (`output_buffer`): the calls of the vehicle and terrain
/// ranks, 1 when the vehicle refused a step, the largest differences with
/// the trace (pose, velocity, force, other doubles; -(1 + k) in all four when
/// call k differs otherwise), the shoes of each side, the shoe mass (kg) and
/// the sprocket addendum radius (m). 0, with DATA unchanged, for an INPUT
/// over [MAX_TRACKED_INPUT] (checked before parsing), a malformed trace, an
/// unreadable vehicle or an invalid value.
#[no_mangle]
pub extern "C" fn cosim_tracked_replay(
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    step_size: f64,
    steps: i32,
) -> usize {
    let Some(values) = INPUT.with_borrow(|b| {
        if b.len() > MAX_TRACKED_INPUT {
            return None;
        }
        let text = std::str::from_utf8(b).ok()?;
        let mut fields = text.split('\0');
        let trace = Trace::parse(fields.next()?)?;
        let json = fields.next()?;
        let parts = read_parts(fields)?;
        let read = |name: &str| parts.get(name).map(|t| t.to_string());
        let vehicle = InitialTrackedVehicle::from_files(json, read).ok()?;
        let run =
            TrackedReplay::run(&trace, vehicle, Vec3::new(x, y, z), yaw, step_size, steps).ok()?;
        let error = run.error(&trace).unwrap_or_else(|k| [-1. - k as f64; 4]);
        let v = &run.vehicle;
        let mut values = vec![
            run.traffic[0].len() as f64,
            run.traffic[1].len() as f64,
            f64::from(u8::from(run.stopped.is_some())),
        ];
        values.extend(error);
        values.extend([
            v.num_shoes(0) as f64,
            v.num_shoes(1) as f64,
            v.shoe_mass(),
            v.sprocket_addendum_radius(),
        ]);
        Some(values)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend_from_slice(&values);
        d.len()
    })
}

/// Open rank `rank` of the tracked vehicle trace in INPUT (laid out as for
/// [cosim_tracked_replay]) as the node of this instance, replacing the
/// previous one: rank 0 the tracked vehicle node with the vehicle at
/// (x, y, z) m and yaw `yaw` (rad), rank 1 the replay of the recorded
/// terrain rank, both with the step `step_size` (s). False, with the
/// previous node kept, for another rank or an input that
/// [cosim_tracked_replay] refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_open(
    rank: u32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    step_size: f64,
) -> bool {
    let Some((node, want)) = INPUT.with_borrow(|b| {
        if b.len() > MAX_TRACKED_INPUT || rank > 1 {
            return None;
        }
        let text = std::str::from_utf8(b).ok()?;
        let mut fields = text.split('\0');
        let trace = Trace::parse(fields.next()?)?;
        let json = fields.next()?;
        let parts = read_parts(fields)?;
        let read = |name: &str| parts.get(name).map(|t| t.to_string());
        let vehicle = InitialTrackedVehicle::from_files(json, read).ok()?;
        let (mbs, terrain) =
            TrackedReplay::nodes(&trace, vehicle, Vec3::new(x, y, z), yaw, step_size).ok()?;
        let node = if rank == 0 {
            RigReplayNode::TrackedVehicle(Box::new(Recorder::new(mbs)))
        } else {
            RigReplayNode::Terrain(Recorder::new(terrain))
        };
        Some((node, trace.ranks.get(rank as usize)?.clone()))
    }) else {
        return false;
    };
    super::vehicle_cosim::open_node(node, want);
    true
}

type Rank0 = TrackedMbsNode<TrackedVehicleNode<InitialTrackedVehicle>>;

// Run `f` on the tracked vehicle node of this instance, if it is rank 0.
fn with_vehicle<T>(f: impl FnOnce(&mut Rank0) -> Option<T>) -> Option<T> {
    super::vehicle_cosim::with_node_mut(|node| match node {
        RigReplayNode::TrackedVehicle(r) => f(&mut r.node),
        _ => None,
    })
}

/// `SetChassisFixed` and `AttachDrawbarPullRig` of the node opened by
/// [cosim_tracked_open] as rank 0, before its initialization. The rig takes the
/// numbers of `cosim_wheeled_replay_open` (`rig` 0 for none); `compiled_quirks` is that of
/// the rig and of the node ([TrackedVehicleNode::compiled_quirks]). False, with
/// the node unchanged, on another rank, after the initialization or for a
/// setting that the rig refuses.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_tracked_configure(
    chassis_fixed: bool,
    rig: u32,
    actuation: u32,
    a: f64,
    b: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    ramp: f64,
    compiled_quirks: bool,
) -> bool {
    let numbers = [a, b, dbp_window, slip_window, delay, ramp];
    let Some(rig) = drawbar_rig(rig, actuation, numbers, compiled_quirks) else {
        return false;
    };
    with_vehicle(|node| {
        if node.physics.vehicle.position().is_some() {
            return None;
        }
        node.physics.chassis_fixed = chassis_fixed;
        node.physics.compiled_quirks = compiled_quirks;
        node.dbp = rig;
        Some(())
    })
    .is_some()
}

/// `SetDriver` of the node opened by [cosim_tracked_open] as rank 0, with a
/// `ChDataDriver` of `count` entries from DATA (time in s, steering, throttle,
/// braking, clutch per entry). False, with the node unchanged, on another rank
/// or for a table that `cosim_wheeled_driver` refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_driver(count: u32) -> bool {
    let Some(driver) = table_driver(count) else {
        return false;
    };
    with_vehicle(|node| {
        node.physics.set_driver(Box::new(driver));
        Some(())
    })
    .is_some()
}

fn publish(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(values);
        d.len()
    })
}

/// DATA receives what the node of rank 0 passed to its vehicle: 1 for a fixed
/// chassis, 1 for a connected driveline, 1 and the speed (rad/s) of driven
/// sprocket axles (0 and 0 without), the steering, throttle and braking of the
/// last step and the chassis center of mass (m). Returns 10, or 0 on another
/// rank and before the initialization, with DATA unchanged.
#[no_mangle]
pub extern "C" fn cosim_tracked_state() -> usize {
    with_vehicle(|node| {
        let v = &node.physics.vehicle;
        v.position()?;
        let (connected, speed) = v.sprocket_drive();
        let (i, c) = (v.inputs(), v.chassis_position());
        let flag = |on: bool| f64::from(u8::from(on));
        Some([
            flag(v.chassis_fixed()),
            flag(connected),
            flag(speed.is_some()),
            speed.unwrap_or(0.),
            i.steering,
            i.throttle,
            i.brake,
            c.x,
            c.y,
            c.z,
        ])
    })
    .map_or(0, |v| publish(&v))
}

/// `GetTrackShoeBody` of rank 0: DATA receives the mass (kg), the position (m)
/// and the rotation (w, x, y, z) of shoe `shoe` on `side` (0 left, 1 right).
/// Returns 8, or 0 with DATA unchanged for no such body.
#[no_mangle]
pub extern "C" fn cosim_tracked_shoe(side: u32, shoe: u32) -> usize {
    with_vehicle(|node| {
        let b = node
            .physics
            .vehicle
            .shoe_body(side as usize, shoe as usize)?;
        let (p, q) = (b.frame.position, b.frame.rotation);
        Some([b.mass, p.x, p.y, p.z, q.w, q.x, q.y, q.z])
    })
    .map_or(0, |v| publish(&v))
}

/// `OnOutputData` of the tracked vehicle node opened by [cosim_tracked_open]
/// as rank 0, placed in INPUT: `kind` 0 the line of `results.dat` with the
/// solver timers `timers` (s), 1 the frame file. Returns the length plus one,
/// or 0 on another rank, for a non-finite timer or another kind.
#[no_mangle]
pub extern "C" fn cosim_tracked_output(kind: u32, t0: f64, t1: f64, t2: f64, t3: f64) -> usize {
    let output = super::vehicle_cosim::with_node(|node| match node {
        RigReplayNode::TrackedVehicle(r) => r.node.physics.output([t0, t1, t2, t3]),
        _ => None,
    });
    publish_tracked_output(kind, output)
}

/// As [cosim_tracked_output], for the live stepped vehicle at its current time.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_output(
    kind: u32,
    t0: f64,
    t1: f64,
    t2: f64,
    t3: f64,
) -> usize {
    publish_tracked_output(kind, with_stepped(|node| node.output([t0, t1, t2, t3])))
}

fn publish_tracked_output(kind: u32, output: Option<(String, String)>) -> usize {
    let Some((results, frame)) = output else {
        return 0;
    };
    let text = match kind {
        0 => results,
        1 => frame,
        _ => return 0,
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n + 1
}

thread_local! {
    // The stepped vehicle of cosim_tracked_vehicle_open.
    static STEPPED: RefCell<Option<TrackedVehicleNode<SteppedTrackedVehicle>>> = const { RefCell::new(None) };
}

fn with_stepped<T>(
    f: impl FnOnce(&mut TrackedVehicleNode<SteppedTrackedVehicle>) -> Option<T>,
) -> Option<T> {
    STEPPED.with_borrow_mut(|node| f(node.as_mut()?))
}

/// The node over the stepped M113 with single-pin tracks ([SteppedTrackedVehicle]), initialized at
/// (x, y, z) m over a terrain of height `terrain_height` (m) with yaw `yaw` (rad). `compiled_quirks` is
/// that of the vehicle models. False, with the previous vehicle kept, for a pose that the vehicle refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_open(
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    terrain_height: f64,
    compiled_quirks: bool,
) -> bool {
    let Some(mut model) = TrackedModel::new("M113") else {
        return false;
    };
    model.set_compiled_quirks(compiled_quirks);
    SteppedTrackedVehicle::new(model)
        .is_ok_and(|v| open_stepped(v, Vec3::new(x, y, z), yaw, terrain_height))
}

/// INPUT contains the vehicle, engine and transmission JSON texts followed by
/// part name/text pairs, separated by NUL. Failed opens keep the previous node.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_open_json(
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    terrain_height: f64,
    compiled_quirks: bool,
) -> bool {
    INPUT
        .with_borrow(|bytes| {
            if bytes.len() > MAX_TRACKED_INPUT {
                return None;
            }
            let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
            let (vehicle, engine, transmission) = (fields.next()?, fields.next()?, fields.next()?);
            let parts = read_parts(fields)?;
            let read = |name: &str| parts.get(name).map(|t| t.to_string());
            SteppedTrackedVehicle::from_files(vehicle, engine, transmission, read, compiled_quirks)
                .ok()
        })
        .is_some_and(|v| open_stepped(v, Vec3::new(x, y, z), yaw, terrain_height))
}

fn open_stepped(vehicle: SteppedTrackedVehicle, location: Vec3, yaw: f64, height: f64) -> bool {
    let mut node = TrackedVehicleNode::new(vehicle);
    node.init_loc = location;
    node.init_yaw = yaw;
    if node.initialize_mbs([0., 0.], height, &[]).is_err() {
        return false;
    }
    STEPPED.set(Some(node));
    true
}

/// JSON drivelines and powertrains can change the number of trailing shafts.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_body_count() -> usize {
    with_stepped(|node| Some(node.vehicle.state()?.bodies.len())).unwrap_or_default()
}

/// Select the optional box-cylinder interior-face query before stepping.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_set_box_cylinder_faces(enabled: bool) -> bool {
    with_stepped(|node| node.vehicle.set_box_cylinder_faces(enabled).then_some(())).is_some()
}

/// Apply `SetChassisFixed` to the stepped node and its installed chassis before stepping.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_set_chassis_fixed(fixed: bool) -> bool {
    with_stepped(|node| {
        node.chassis_fixed = fixed;
        node.vehicle.set_chassis_fixed(fixed);
        Some(())
    })
    .is_some()
}

/// DATA receives the motion of the vehicle ([TrackedState]): 13 values for each body (position m, rotation
/// w x y z, velocity m/s, angular velocity rad/s in world axes), then all shaft speeds (rad/s). Returns the number of values, or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_state() -> usize {
    with_stepped(|node| {
        let state = node.vehicle.state()?;
        let bodies = state.bodies.iter().flat_map(BodyState::to_array);
        Some(bodies.chain(state.shaft_speeds).collect::<Vec<_>>())
    })
    .map_or(0, |v| publish(&v))
}

/// Publish mass (kg), COM position (m) and orientation (wxyz) in the chassis
/// reference frame and the row-major inertia tensor (kg·m²). Zero on failure.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_inertia() -> usize {
    with_stepped(|node| {
        let mut row = Vec::with_capacity(17);
        super::tracked_sync::append_inertia(&mut row, &node.vehicle.inertia()?);
        Some(publish(&row))
    })
    .unwrap_or(0)
}

/// Publish time, both sprocket torques, driveshaft speed and the standard powertrain queries.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_drive_state() -> usize {
    with_stepped(|node| {
        let state = node.vehicle.drive_state()?;
        let [left, right] = state.sprocket_torques;
        let mut out = vec![state.time, left, right, state.driveshaft_speed];
        out.extend((0..12).map(|i| super::powertrain::query_field(&state.powertrain, i)));
        Some(out)
    })
    .map_or(0, |v| publish(&v))
}

/// Set the motion of the vehicle from DATA, laid out as by [cosim_tracked_vehicle_state]. False, with no change,
/// for another number of values and for those that [SteppedTrackedVehicle::set_state] refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_set_state() -> bool {
    with_stepped(|node| {
        let bodies = node.vehicle.state()?.bodies.len();
        let state = DATA.with_borrow(|d| {
            let (body, shafts) = d.split_at_checked(13 * bodies)?;
            let bodies = body.as_chunks::<13>().0;
            let bodies = bodies.iter().map(|b| BodyState::from_slice(b));
            Some(TrackedState {
                bodies: bodies.collect::<Option<_>>()?,
                shaft_speeds: shafts.to_vec(),
            })
        })?;
        node.vehicle.set_state(&state).then_some(())
    })
    .is_some()
}

/// `ApplyTrackShoeForce`: the terrain force (N) and moment (N·m) on shoe `shoe` of `side` (0 left, 1 right) at the shoe
/// center of this moment, kept until it is replaced. False, with no change, for no such shoe or a value that is not finite.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_tracked_vehicle_shoe_force(
    side: u32,
    shoe: u32,
    fx: f64,
    fy: f64,
    fz: f64,
    mx: f64,
    my: f64,
    mz: f64,
) -> bool {
    let (side, shoe) = (side as usize, shoe as usize);
    with_stepped(|node| {
        let force = TerrainForce {
            point: node.shoe_position(side, shoe),
            force: Vec3::new(fx, fy, fz),
            moment: Vec3::new(mx, my, mz),
        };
        let known = side < 2 && shoe < node.vehicle.num_shoes(side);
        let valid = known && force.force.is_finite() && force.moment.is_finite();
        valid.then(|| node.apply_shoe_force(side, shoe, &force))
    })
    .is_some()
}

/// Publish the last accepted wheel inputs in the format of [cosim_tracked_vehicle_wheel_contacts].
/// Returns the number of values plus one, or zero without a vehicle.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_wheel_contact_inputs() -> usize {
    with_stepped(|node| {
        let hits = node.vehicle.wheel_contact_inputs();
        Some(DATA.with_borrow_mut(|data| {
            data.clear();
            for h in hits {
                let c = h.contact;
                data.extend([h.a as f64, h.b as f64]);
                for v in [c.point_a, c.point_b, c.normal] {
                    data.extend([v.x, v.y, v.z]);
                }
                data.extend([c.depth, c.effective_radius]);
            }
            data.len() + 1
        }))
    })
    .unwrap_or(0)
}

/// [SteppedTrackedVehicle::set_wheel_contacts] from DATA, 13 values for each contact: the bodies A and B, the
/// points on A and on B (m), the unit normal from A to B, the distance (m, negative in contact) and the effective
/// radius (m). The points of a persistent Bullet contact are not exactly the distance along the normal apart. False, with no change, for a list that the vehicle refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_wheel_contacts() -> bool {
    let hits = DATA.with_borrow(|d| {
        let (rows, rest) = d.as_chunks::<13>();
        if !rest.is_empty() || rows.len() > MAX_WHEEL_CONTACTS {
            return None;
        }
        let index = |x: f64| (x.fract() == 0. && (0. ..65536.).contains(&x)).then_some(x as usize);
        let hit = |r: &[f64; 13]| {
            let vector = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
            Some(Hit {
                a: index(r[0])?,
                b: index(r[1])?,
                contact: Contact {
                    point_a: vector(2),
                    point_b: vector(5),
                    normal: vector(8),
                    depth: r[11],
                    effective_radius: r[12],
                },
            })
        };
        rows.iter().map(hit).collect::<Option<Vec<_>>>()
    });
    let Some(hits) = hits else {
        return false;
    };
    with_stepped(|node| node.vehicle.set_wheel_contacts(&hits).then_some(())).is_some()
}

/// `Advance`: the synchronization with the shoe forces and the inputs without a driver (throttle 0.5), then one
/// step of `step_size` s. False, with the vehicle as it was before the step when the step fails.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_advance(step_size: f64) -> bool {
    with_stepped(|node| node.advance(step_size).ok()).is_some()
}

/// DATA receives the contacts of the last step, 12 values for each: the bodies A and B, the point on A (m), the
/// normal from A to B, the distance (m) and the force (N) of the report. Returns the number of values plus one,
/// or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn cosim_tracked_vehicle_contacts() -> usize {
    with_stepped(|node| {
        let row = |c: &ContactReport| {
            let (h, k, f) = (&c.hit, &c.hit.contact, c.force);
            let (p, n) = (k.point_a, k.normal);
            [
                h.a as f64, h.b as f64, p.x, p.y, p.z, n.x, n.y, n.z, k.depth, f.x, f.y, f.z,
            ]
        };
        Some(
            node.vehicle
                .contacts()
                .iter()
                .flat_map(row)
                .collect::<Vec<_>>(),
        )
    })
    .map_or(0, |v| publish(&v) + 1)
}
