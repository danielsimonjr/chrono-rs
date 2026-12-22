//! Wheel and optional Fiala or TMeasy tire assembly for a rigid spindle.
use super::{
    driving::{add_grid, sample_terrain},
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    terrain::{DiscMethod, Terrain},
    wheel::{FialaTire, HandlingModel, RigidTire, Side, TMeasyModel, WheelSpec},
};
use std::cell::RefCell;

thread_local! {
    static WHEEL: RefCell<Option<WheelSpec>> = const { RefCell::new(None) };
    static TIR: RefCell<Option<String>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<String>> = const { RefCell::new(None) };
}

fn parse_input<T>(parse: impl FnOnce(&str) -> Option<T>) -> Option<T> {
    let bytes = INPUT.take();
    parse(std::str::from_utf8(&bytes).ok()?)
}

/// ChTire::EstimateInertia (see [crate::tire::estimate_inertia]): DATA
/// receives Ixx, Iyy and Izz in kg m^2. Returns 3, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn tire_estimate_inertia(
    width: f64,
    aspect_ratio: f64,
    rim_diameter: f64,
    mass: f64,
    thickness_factor: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(j) = crate::tire::estimate_inertia(
        width,
        aspect_ratio,
        rim_diameter,
        mass,
        thickness_factor,
        compiled_quirks,
    ) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        *out = vec![j.x, j.y, j.z];
        out.len()
    })
}

/// Replace any earlier pending wheel, including on invalid input.
#[no_mangle]
pub extern "C" fn wheel_stage() -> bool {
    let wheel = parse_input(WheelSpec::from_json);
    let valid = wheel.is_some();
    WHEEL.set(wheel);
    valid
}

/// Consume the pending wheel once. A tire requires a second JSON buffer.
#[no_mangle]
pub extern "C" fn wheel_add(spindle: usize, offset: f64, has_tire: u32) -> i32 {
    let Some(spec) = WHEEL.take() else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        let id = match has_tire {
            0 => world.add_wheel(spindle, spec, offset, None),
            1 => parse_input(|text| {
                if let Some(tire) = FialaTire::from_json(text) {
                    world.add_wheel(spindle, spec, offset, Some(tire))
                } else {
                    world.add_tmeasy_wheel(spindle, spec, offset, TMeasyModel::from_json(text)?)
                }
            }),
            _ => None,
        };
        id.and_then(|id| i32::try_from(id).ok()).unwrap_or(-1)
    })
}

#[no_mangle]
pub extern "C" fn wheel_fit_tmeasy(id: usize) -> bool {
    let Some(tire) = parse_input(TMeasyModel::from_json) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| world.fit_tmeasy(id, tire).is_some())
}

#[no_mangle]
pub extern "C" fn wheel_tmeasy_vertical(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(model) = world.tmeasy_model(id) else {
            return 0;
        };
        let v = model.vertical();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                f64::from(model.is_full()),
                v.nominal_load,
                v.maximum_load,
                v.stiffness[0],
                v.stiffness[1],
                v.damping,
                v.bottom_radius,
                v.bottom_stiffness,
            ]);
            out.len()
        })
    })
}

/// Stage the text of a TIR file for the next handling tire. The name inside a
/// Pac02 description is ignored. The text is consumed by one add or fit call.
#[no_mangle]
pub extern "C" fn wheel_stage_tir() -> bool {
    let text = parse_input(|text| Some(text.to_owned()));
    let valid = text.is_some();
    TIR.set(text);
    valid
}

// Bit 0 of the flags mounts on the right side, bit 1 selects the Pac02 library
// as compiled instead of the documented behaviour.
fn handling_tire(flags: u32) -> Option<(HandlingModel, Side)> {
    let tir = TIR.take();
    let side = if flags & 1 == 0 {
        Side::Left
    } else {
        Side::Right
    };
    let model = parse_input(|text| HandlingModel::from_json_with(text, flags & 2 != 0, |_| tir))?;
    Some((model, side))
}

/// Stage the Wavefront text of the contact mesh of the next rigid tire. The file
/// name inside the tire description is ignored. One add call consumes the text.
#[no_mangle]
pub extern "C" fn wheel_stage_mesh() -> bool {
    let text = parse_input(|text| Some(text.to_owned()));
    let valid = text.is_some();
    MESH.set(text);
    valid
}

/// Consume the pending wheel and mount a RigidTire. Bit 0 of the flags places
/// the cylinder as the compiled C++ does.
#[no_mangle]
pub extern "C" fn wheel_add_rigid(spindle: usize, offset: f64, flags: u32) -> i32 {
    let Some(spec) = WHEEL.take() else {
        return -1;
    };
    let mesh = MESH.take();
    let Some((mut tire, collision)) = parse_input(|text| RigidTire::from_json(text, |_| mesh))
    else {
        return -1;
    };
    tire.compiled_quirks = flags & 1 != 0;
    WORLD.with_borrow_mut(|world| {
        world
            .add_rigid_wheel(spindle, spec, offset, tire, collision)
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

/// Consume the pending wheel and mount a Pac89, Pac02 or TMsimple tire.
#[no_mangle]
pub extern "C" fn wheel_add_handling(spindle: usize, offset: f64, flags: u32) -> i32 {
    let Some(spec) = WHEEL.take() else {
        return -1;
    };
    let Some((model, side)) = handling_tire(flags) else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        world
            .add_handling_wheel(spindle, spec, offset, model, side)
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

#[no_mangle]
pub extern "C" fn wheel_fit_handling(id: usize, flags: u32) -> bool {
    let Some((model, side)) = handling_tire(flags) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| world.fit_handling(id, model, side).is_some())
}

#[no_mangle]
pub extern "C" fn wheel_handling_bristles(id: usize) -> usize {
    let Some(b) = WORLD.with_borrow(|world| world.handling_bristles(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(b);
    });
    b.len()
}

#[no_mangle]
pub extern "C" fn wheel_handling_kinematics(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(s) = world.handling_kinematics(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                f64::from(s.in_contact),
                f64::from(s.loaded),
                s.depth,
                s.effective_radius,
                s.omega,
                s.internal_slip,
                s.internal_angle,
                s.slip_angle,
                s.camber,
                s.longitudinal_slip,
            ]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn wheel_tmeasy_bristles(id: usize) -> usize {
    let Some(b) = WORLD.with_borrow(|world| world.tmeasy_bristles(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(b);
    });
    b.len()
}

#[no_mangle]
pub extern "C" fn wheel_road(
    id: usize,
    px: f64,
    py: f64,
    pz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    friction: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world.set_wheel_road(id, Vec3::new(px, py, pz), Vec3::new(nx, ny, nz), friction)
    })
}

#[no_mangle]
pub extern "C" fn wheel_use_terrain(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.use_wheel_terrain(id))
}

/// Replace the entire shared terrain, including any existing patches.
#[no_mangle]
pub extern "C" fn wheel_terrain_flat(height: f64, mu: f64) -> bool {
    let Some(terrain) = Terrain::flat(height, mu) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| *world.wheel_terrain_mut() = terrain);
    true
}

#[no_mangle]
pub extern "C" fn wheel_terrain_plane(
    px: f64,
    py: f64,
    pz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    mu: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .wheel_terrain_mut()
            .add_plane(Vec3::new(px, py, pz), Vec3::new(nx, ny, nz), mu)
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_patch(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    length: f64,
    width: f64,
    mu: f64,
) -> bool {
    // Terrain validates the quaternion before normalizing it.
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    WORLD.with_borrow_mut(|world| {
        world
            .wheel_terrain_mut()
            .add_patch(frame, length, width, mu)
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_grid(
    x: f64,
    y: f64,
    z: f64,
    length: f64,
    width: f64,
    cols: usize,
    mu: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        add_grid(
            world.wheel_terrain_mut(),
            Vec3::new(x, y, z),
            length,
            width,
            cols,
            mu,
        )
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_obstacle(
    x: f64,
    y: f64,
    z: f64,
    approach: f64,
    length: f64,
    relief: f64,
    mu: f64,
) -> usize {
    WORLD.with_borrow_mut(|world| {
        let Some(obstacle) = world.wheel_terrain_mut().add_obstacle(
            Vec3::new(x, y, z),
            approach,
            length,
            relief,
            mu,
        ) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([obstacle.end_x, obstacle.effective_length]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_sample(x: f64, y: f64) -> usize {
    WORLD.with_borrow(|world| sample_terrain(world.wheel_terrain(), x, y))
}

#[no_mangle]
pub extern "C" fn wheel_alignment(id: usize, mount: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(state) = world.wheel_alignment(id, mount) else {
            return 0;
        };
        let p = state.position;
        let v = state.velocity;
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([p.x, p.y, p.z, v.x, v.y, v.z, state.yaw, state.camber]);
            data.len()
        })
    })
}

/// Pack position, WXYZ rotation, linear and angular velocity, spin, depth,
/// force and moment. Return the number of doubles, or zero on failure.
#[no_mangle]
pub extern "C" fn wheel_state(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(state) = world.wheel_state(id) else {
            return 0;
        };
        let p = state.position;
        let q = state.orientation;
        let v = state.velocity;
        let w = state.angular_velocity;
        let f = state.force;
        let m = state.moment;
        let values = [
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            state.omega,
            state.depth,
            f.x,
            f.y,
            f.z,
            m.x,
            m.y,
            m.z,
        ];
        DATA.with_borrow_mut(|data| {
            data.clear();
            if data.try_reserve_exact(values.len()).is_err() {
                return 0;
            }
            data.extend(values);
            data.len()
        })
    })
}

fn disc_method(value: u32) -> Option<DiscMethod> {
    match value {
        0 => Some(DiscMethod::Single),
        1 => Some(DiscMethod::FourPoints),
        2 => Some(DiscMethod::Envelope),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn wheel_set_disc_method(id: usize, value: u32) -> bool {
    let Some(method) = disc_method(value) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| world.set_wheel_disc_method(id, method))
}

#[no_mangle]
pub extern "C" fn wheel_disc_method(id: usize) -> i32 {
    WORLD.with_borrow(|world| match world.wheel_disc_method(id) {
        Some(DiscMethod::Single) => 0,
        Some(DiscMethod::FourPoints) => 1,
        Some(DiscMethod::Envelope) => 2,
        None => -1,
    })
}

/// Return 11 patch values, zero on a miss, or -1 on invalid input.
#[no_mangle]
pub extern "C" fn disc_terrain_contact(
    x: f64,
    y: f64,
    z: f64,
    ax: f64,
    ay: f64,
    az: f64,
    radius: f64,
    width: f64,
    method: u32,
) -> i32 {
    let Some(method) = disc_method(method) else {
        return -1;
    };
    WORLD.with_borrow(|world| {
        let patch = match world.wheel_terrain().disc_contact(
            Vec3::new(x, y, z),
            Vec3::new(ax, ay, az),
            radius,
            width,
            method,
        ) {
            Ok(Some(hit)) => hit,
            Ok(None) => return 0,
            Err(_) => return -1,
        };
        let (p, n, f) = (patch.point, patch.normal, patch.forward);
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                patch.depth,
                patch.friction,
                p.x,
                p.y,
                p.z,
                n.x,
                n.y,
                n.z,
                f.x,
                f.y,
                f.z,
            ]);
            out.len() as i32
        })
    })
}

// A createSlipRig call owns an isolated Wasm instance and its wheel terrain.
thread_local! {
    static RIG: RefCell<Option<crate::wheel::SlipRig>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn slip_rig_init(
    x: f64,
    y: f64,
    z: f64,
    mode: u32,
    base: f64,
    slip: f64,
    delay: f64,
    ramp: f64,
) -> bool {
    use crate::wheel::{SlipActuation, SlipRig};
    let Some(tire) = parse_input(FialaTire::from_json) else {
        return false;
    };
    let actuation = match mode {
        0 => SlipActuation::Linear(base),
        1 => SlipActuation::Angular(base),
        _ => return false,
    };
    let Some(rig) = SlipRig::new(tire, Vec3::new(x, y, z), actuation, slip, delay, ramp) else {
        return false;
    };
    RIG.set(Some(rig));
    true
}

fn rig_output(state: crate::wheel::RigState, exchange: Option<crate::wheel::RigExchange>) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        let p = state.center;
        out.extend([state.time, p.x, p.y, p.z, state.angle, state.work]);
        if let Some(s) = exchange {
            out.extend([s.speed, s.omega, s.slip]);
            if let Some(hit) = s.contact {
                out.extend([hit.depth, hit.friction]);
                for v in [hit.point, hit.normal, hit.forward] {
                    out.extend([v.x, v.y, v.z]);
                }
            } else {
                out.extend([0.; 11]);
            }
            for v in [s.force, s.moment, s.terrain_force, s.terrain_moment] {
                out.extend([v.x, v.y, v.z]);
            }
            out.extend([s.power, s.patch_power]);
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn slip_rig_state() -> usize {
    RIG.with_borrow(|rig| rig.as_ref().map_or(0, |r| rig_output(r.state(), None)))
}

#[no_mangle]
pub extern "C" fn slip_rig_sync() -> usize {
    WORLD.with_borrow(|world| {
        RIG.with_borrow_mut(|rig| {
            rig.as_mut()
                .and_then(|r| r.synchronize(world.wheel_terrain()))
                .map_or(0, |s| rig_output(s.state, Some(s)))
        })
    })
}

#[no_mangle]
pub extern "C" fn slip_rig_advance(dt: f64) -> usize {
    RIG.with_borrow_mut(|rig| {
        rig.as_mut()
            .and_then(|r| r.advance(dt))
            .map_or(0, |state| rig_output(state, None))
    })
}

#[no_mangle]
pub extern "C" fn wheel_tmeasy_reported_slip(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.tmeasy_reported_slip(id).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn wheel_tmeasy_kinematics(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(s) = world.tmeasy_kinematics(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                f64::from(s.in_contact),
                s.depth,
                s.effective_radius,
                s.omega,
                s.internal_slip,
                s.internal_angle,
                s.slip_angle,
                s.camber,
                s.longitudinal_slip,
            ]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn wheel_fiala_kinematics(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(state) = world.fiala_kinematics(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                f64::from(state.in_contact),
                state.longitudinal_slip,
                state.slip_angle,
                state.camber,
                state.internal_slip,
                state.internal_angle,
            ]);
            data.len()
        })
    })
}

// Convert a fresh rig on the same Wasm instance, sharing the tire JSON parser.
thread_local! {
    static CARRIER: RefCell<Option<crate::wheel::CarrierRig>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn carrier_init(mass: f64, inertia: f64, gravity: f64) -> bool {
    let Some(rig) =
        RIG.with_borrow(|rig| crate::wheel::CarrierRig::new(rig.clone()?, mass, inertia, gravity))
    else {
        return false;
    };
    CARRIER.set(Some(rig));
    RIG.set(None);
    true
}

fn carrier_output(s: crate::wheel::CarrierState) -> usize {
    rig_output(s.spindle, None);
    DATA.with_borrow_mut(|out| {
        let j = s.terrain_impulse;
        out.extend([
            s.speed,
            s.vertical_speed,
            s.omega,
            s.drawbar_pull,
            s.motor_torque,
            s.tire_time,
            s.terrain_time,
            s.tire_work,
            j.x,
            j.y,
            j.z,
            s.deadline.unwrap_or(0.),
        ]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn carrier_state() -> usize {
    CARRIER.with_borrow(|rig| rig.as_ref().map_or(0, |r| carrier_output(r.state())))
}

#[no_mangle]
pub extern "C" fn carrier_sync(interval: f64) -> usize {
    WORLD.with_borrow(|world| {
        CARRIER.with_borrow_mut(|rig| {
            rig.as_mut()
                .and_then(|r| r.synchronize(world.wheel_terrain(), interval))
                .map_or(0, |s| rig_output(s.state, Some(s)))
        })
    })
}

#[no_mangle]
pub extern "C" fn carrier_advance(participant: u32, dt: f64) -> usize {
    use crate::wheel::RigParticipant;
    let node = match participant {
        0 => RigParticipant::Chassis,
        1 => RigParticipant::Tire,
        2 => RigParticipant::Terrain,
        _ => return 0,
    };
    CARRIER.with_borrow_mut(|rig| {
        rig.as_mut()
            .and_then(|r| r.advance(node, dt))
            .map_or(0, carrier_output)
    })
}
