//! `ChVehicleCosimWheeledVehicleNode` ([WheeledVehicleNode]) driven through
//! its MBS interface: one node at a time, in its own system.
use super::{geometry::DATA, wheeled_sync::read_vehicle};
use crate::{
    math::Vec3,
    vehicle_cosim::{TerrainForce, WheeledMbs, WheeledVehicleNode},
};
use std::cell::RefCell;

thread_local! {
    static NODE: RefCell<Option<WheeledVehicleNode>> = const { RefCell::new(None) };
}

/// Values of [cosim_wheeled_state].
const STATE: usize = 72;

/// Make a node from the input of `wheeled_sync_add` (manifest, engine and
/// transmission files, part pairs) with the initial location (m) and yaw
/// (rad). It replaces the previous node. False, with the previous node
/// kept, for unreadable files or a non-finite pose.
#[no_mangle]
pub extern "C" fn cosim_wheeled_new(x: f64, y: f64, z: f64, yaw: f64) -> bool {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !yaw.is_finite() {
        return false;
    }
    let Some((spec, power)) = read_vehicle() else {
        return false;
    };
    let mut node = WheeledVehicleNode::new(spec, power);
    node.init_loc = location;
    node.init_yaw = yaw;
    NODE.set(Some(node));
    true
}

/// `InitializeMBS` above the terrain height (m): returns the spindle count,
/// or 0 with the node unchanged.
#[no_mangle]
pub extern "C" fn cosim_wheeled_initialize(height: f64) -> u32 {
    NODE.with_borrow_mut(|node| {
        let node = node.as_mut()?;
        let n = node.initialize_mbs([0., 0.], height, &[]).ok()?;
        u32::try_from(n).ok()
    })
    .unwrap_or(0)
}

/// `ApplyTireInfo` from DATA: mass (kg), radius and width (m) of the four
/// tires. False, with the node unchanged, for another count, a mass that is
/// not positive or a node that is not initialized.
#[no_mangle]
pub extern "C" fn cosim_wheeled_tires() -> bool {
    let info = DATA.with_borrow(|data| {
        if data.len() != 12 || !data.iter().all(|v| v.is_finite()) {
            return None;
        }
        let info: Vec<[f64; 3]> = data.as_chunks::<3>().0.to_vec();
        info.iter().all(|t| t[0] > 0.).then_some(info)
    });
    let Some(info) = info else {
        return false;
    };
    NODE.with_borrow_mut(|node| {
        let Some(node) = node.as_mut().filter(|n| n.vehicle().is_some()) else {
            return false;
        };
        node.apply_tire_info(&info);
        true
    })
}

/// `ApplySpindleForce` for the four spindles from DATA (point, force and
/// moment per spindle, world frame, 36 values), then one step of `step`
/// seconds. False, with the node unchanged, for bad input or a failed step.
#[no_mangle]
pub extern "C" fn cosim_wheeled_step(step: f64) -> bool {
    let forces = DATA.with_borrow(|data| {
        if data.len() != 36 || !data.iter().all(|v| v.is_finite()) {
            return None;
        }
        let v = |c: &[f64], i: usize| Vec3::new(c[i], c[i + 1], c[i + 2]);
        Some(
            data.as_chunks::<9>()
                .0
                .iter()
                .map(|c| TerrainForce {
                    point: v(c, 0),
                    force: v(c, 3),
                    moment: v(c, 6),
                })
                .collect::<Vec<_>>(),
        )
    });
    let Some(forces) = forces else {
        return false;
    };
    NODE.with_borrow_mut(|slot| {
        let Some(node) = slot.as_ref() else {
            return false;
        };
        let mut trial = node.clone();
        for (i, f) in forces.iter().enumerate() {
            trial.apply_spindle_force(i, f);
        }
        if trial.advance(step).is_err() {
            return false;
        }
        *slot = Some(trial);
        true
    })
}

/// DATA receives per spindle (front left to rear right) the position,
/// rotation (w, x, y, z), velocity and angular velocity in the world frame;
/// then the chassis reference position and rotation, the speed (m/s), the
/// four spindle omegas (rad/s), the gear, the engine speed (rad/s), the
/// powertrain output torque (N·m, 0 without a powertrain), the vehicle mass
/// (kg), the spindle load (kg) and the chassis center of mass. Returns the
/// count, or 0 before `InitializeMBS`.
#[no_mangle]
pub extern "C" fn cosim_wheeled_state() -> usize {
    NODE.with_borrow(|node| {
        let node = node.as_ref()?;
        let (world, train, car) = node.vehicle()?;
        let mut out = Vec::with_capacity(STATE);
        for i in 0..4 {
            let s = node.spindle_state(i);
            out.extend([
                s.pos.x, s.pos.y, s.pos.z, s.rot.w, s.rot.x, s.rot.y, s.rot.z,
            ]);
            out.extend([s.lin_vel.x, s.lin_vel.y, s.lin_vel.z]);
            out.extend([s.ang_vel.x, s.ang_vel.y, s.ang_vel.z]);
        }
        let frame = car.ref_frame(world)?.frame;
        let (p, q) = (frame.position, frame.rotation);
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z, car.speed(world)?]);
        out.extend(car.spindle_omegas(train)?);
        out.push(f64::from(car.gear(train).unwrap_or(0)));
        let power = car.power.as_ref();
        out.push(power.and_then(|p| p.engine_speed(train)).unwrap_or(0.));
        out.push(power.and_then(|p| p.output_torque(train)).unwrap_or(0.));
        out.extend([car.mass(world)?, node.spindle_load(0)]);
        let c = node.chassis_position();
        out.extend([c.x, c.y, c.z]);
        debug_assert_eq!(out.len(), STATE);
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(out);
            Some(data.len())
        })
    })
    .unwrap_or(0)
}
