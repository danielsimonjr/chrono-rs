//! Wheel and optional Fiala or TMeasy tire assembly for a rigid spindle.
use super::{
    driving::{add_grid, sample_terrain},
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    terrain::{DiscMethod, Terrain},
    vehicle_cosim::TerrainForce,
    wheel::{
        FialaTire, HandlingModel, RigidTire, Side, SpindlePart, SpindleShape, SpindleVisual,
        TMeasyModel, TMsimpleTire, TireVisual, WheelSpec, WheelVisual,
    },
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

fn visualization_type(code: u32) -> Option<VisualizationType> {
    Some(match code {
        0 => VisualizationType::None,
        1 => VisualizationType::Primitives,
        2 => VisualizationType::Mesh,
        3 => VisualizationType::Collision,
        _ => return None,
    })
}

// Largest description in bytes that wheel_rim_collision reads.
const MAX_WHEEL_BYTES: usize = 1 << 20;

/// [WheelVisual::add_rim_collision] of the JSON wheel in INPUT on an empty model: radius, height, position and quaternion
/// (e0..e3) of the cylinder in DATA. `side` 0 left or 1 right, `offset` in metres. Returns 9, or 0 for invalid input or
/// more than 1 MiB of it.
#[no_mangle]
pub extern "C" fn wheel_rim_collision(side: u32, offset: f64, compiled_quirks: bool) -> usize {
    use crate::collision::{model::CollisionModel, shape::ShapeGeometry};
    let side = match side {
        0 => Side::Left,
        1 => Side::Right,
        _ => return 0,
    };
    let wheel = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_WHEEL_BYTES {
            return None;
        }
        WheelVisual::from_json(std::str::from_utf8(bytes).ok()?)
    });
    let mut model = CollisionModel::default();
    if !wheel.is_some_and(|w| w.add_rim_collision(&mut model, None, side, offset, compiled_quirks))
    {
        return 0;
    }
    let [rim] = model.shape_instances() else {
        return 0;
    };
    let ShapeGeometry::Cylinder(Some(cylinder)) = rim.shape.geometry() else {
        return 0;
    };
    let (p, q) = (rim.frame.position, rim.frame.rotation);
    let row = [
        cylinder.radius(),
        cylinder.height(),
        p.x,
        p.y,
        p.z,
        q.w,
        q.x,
        q.y,
        q.z,
    ];
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(row);
        data.len()
    })
}

/// Spindle visualization assets of a JSON wheel and a JSON force-element or rigid tire
/// ([SpindleVisual], ChWheel and ChForceElementTire::AddVisualizationAssets). INPUT holds the
/// wheel JSON, NUL, the tire JSON and, for a Pac02Tire that names a TIR file, NUL and the TIR
/// text. `side` 0 left or 1 right, `offset` in metres; `wheel_vis` and `tire_vis` 0 NONE,
/// 1 PRIMITIVES, 2 MESH, 3 COLLISION; `remove` bit 0 removes the wheel shapes and bit 1 the tire
/// shapes after the adds. DATA receives the tire visualization width and radius, the wheel
/// radius and width, the signed offset, the side, the tire GetMeshFilename index (-1 none,
/// 0 left, 1 right), the shape count, then per shape the owner (0 wheel, 1 tire), the kind
/// (0 cylinder, 1 mesh), position, quaternion (e0..e3), radius and height, and last the byte
/// count of the names that replace INPUT: wheel mesh, NUL, left tire mesh, NUL, right tire mesh,
/// NUL, contact mesh of a rigid tire, NUL, name of the wheel mesh shape (empty when absent). Returns the DATA length, or 0 for invalid input (DATA and INPUT kept).
#[no_mangle]
pub extern "C" fn tire_visual(
    side: u32,
    offset: f64,
    wheel_vis: u32,
    tire_vis: u32,
    remove: u32,
) -> usize {
    let (Some(wheel_vis), Some(tire_vis)) =
        (visualization_type(wheel_vis), visualization_type(tire_vis))
    else {
        return 0;
    };
    let side = match side {
        0 => Side::Left,
        1 => Side::Right,
        _ => return 0,
    };
    if remove > 3 {
        return 0;
    }
    let parsed = INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let wheel = WheelVisual::from_json(fields.next()?)?;
        let tire_text = fields.next()?;
        let tir = fields.next();
        if fields.next().is_some() {
            return None;
        }
        let tire = TireVisual::from_json_with(tire_text, |_| tir.map(str::to_owned))?;
        Some((wheel, tire))
    });
    let Some((wheel, tire)) = parsed else {
        return 0;
    };
    let Some(mut spindle) = SpindleVisual::new(side, offset) else {
        return 0;
    };
    if spindle.add_wheel(&wheel, wheel_vis).is_none() || spindle.add_tire(&tire, tire_vis).is_none()
    {
        return 0;
    }
    if remove & 1 == 1 {
        spindle.remove_wheel();
    }
    if remove & 2 == 2 {
        spindle.remove_tire();
    }
    let [left, right] = tire.meshes.clone().unwrap_or_default();
    let tire_mesh = match spindle.tire_mesh_file() {
        None => -1.,
        Some(f) if f == left => 0.,
        Some(_) => 1.,
    };
    let contact = tire.contact_mesh.as_deref().unwrap_or("");
    let names = format!(
        "{}\0{left}\0{right}\0{contact}\0{}",
        wheel.mesh.as_deref().unwrap_or(""),
        wheel.mesh_name.as_deref().unwrap_or("")
    );
    let mut out = vec![
        tire.width,
        tire.radius,
        wheel.radius,
        wheel.width,
        spindle.offset(),
        f64::from(u8::from(side == Side::Right)),
        tire_mesh,
    ];
    let shapes: Vec<_> = spindle.shapes().collect();
    out.push(shapes.len() as f64);
    for (part, shape) in shapes {
        let owner = f64::from(u8::from(part == SpindlePart::Tire));
        let (kind, radius, height) = match shape {
            SpindleShape::Cylinder { radius, height, .. } => (0., *radius, *height),
            SpindleShape::Mesh { .. } => (1., 0., 0.),
        };
        let f = shape.frame();
        out.extend([
            owner,
            kind,
            f.position.x,
            f.position.y,
            f.position.z,
            f.rotation.w,
            f.rotation.x,
            f.rotation.y,
            f.rotation.z,
            radius,
            height,
        ]);
    }
    out.push(names.len() as f64);
    INPUT.set(names.into_bytes());
    DATA.with_borrow_mut(|data| {
        *data = out;
        data.len()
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

/// `System::set_tire_force_lag`: 1 applies the tire loads one step late, as
/// ChWheel::Synchronize does, 0 in the step itself. False for a wheel without
/// a Fiala, TMeasy or handling tire, or another value, with the wheel unchanged.
#[no_mangle]
pub extern "C" fn wheel_set_tire_force_lag(id: usize, lag: u32) -> bool {
    lag <= 1 && WORLD.with_borrow_mut(|world| world.set_tire_force_lag(id, lag == 1))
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

/// The ground body of `ObsModTerrain::Initialize` for the obstacle of the
/// wheel terrain, in the layout of [super::terrain::road_ground_output].
#[no_mangle]
pub extern "C" fn wheel_terrain_obstacle_ground(
    visual_mesh: bool,
    collision: bool,
    start_length: f64,
    sweep_radius: f64,
    compiled_quirks: bool,
) -> usize {
    let collision = super::terrain::road_collision(collision, start_length, sweep_radius);
    WORLD
        .with_borrow_mut(|world| {
            world
                .wheel_terrain_mut()
                .obstacle_ground(visual_mesh, collision, compiled_quirks)
        })
        .and_then(|ground| super::terrain::road_ground_output(&ground))
        .unwrap_or(0)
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

// ChWheelTestRig logic (crate::wheel::WheelTestRig): one rig per instance.
thread_local! {
    static TEST_RIG: RefCell<Option<crate::wheel::WheelTestRig>> = const { RefCell::new(None) };
}

fn with_test_rig<T>(f: impl FnOnce(&mut crate::wheel::WheelTestRig) -> Option<T>) -> Option<T> {
    TEST_RIG.with_borrow_mut(|r| r.as_mut().and_then(f))
}

/// A copy of the rig before `Initialize`, for [super::wheel_rig].
pub(super) fn take_test_rig() -> Option<crate::wheel::WheelTestRig> {
    TEST_RIG.with_borrow(Clone::clone)
}

/// A new ChWheelTestRig with gravity (m/s^2; NaN keeps the default of
/// `compiled_quirks`), normal load (N), camber (rad), step (s), time delay
/// (s), settling time (s, negative for the default) and the terrain
/// (`terrain` 0 SCM, 1 RIGID, 2 CRG, 3 GRANULAR, 4 CRM, 5 NONE) with its
/// patch size (m). Returns false, keeping the previous rig, for invalid input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn wheel_test_rig_new(
    compiled_quirks: bool,
    gravity: f64,
    normal_load: f64,
    camber: f64,
    step: f64,
    time_delay: f64,
    settling: f64,
    terrain: u32,
    length: f64,
    width: f64,
    depth: f64,
) -> bool {
    use crate::wheel::{TerrainPatchSize, WheelRigTerrain as T, WheelTestRig};
    let kinds = [T::Scm, T::Rigid, T::Crg, T::Granular, T::Crm, T::None];
    let Some(&kind) = kinds.get(terrain as usize) else {
        return false;
    };
    let mut rig = WheelTestRig::new(compiled_quirks);
    if !gravity.is_nan() {
        rig.gravity = gravity;
    }
    let finite = [rig.gravity, normal_load, camber]
        .iter()
        .all(|v| v.is_finite());
    if !finite || !(step.is_finite() && step > 0.) {
        return false;
    }
    (rig.normal_load, rig.camber, rig.step_size) = (normal_load, camber, step);
    let size = TerrainPatchSize {
        length,
        width,
        depth,
    };
    if !rig.set_time_delay(time_delay)
        || !rig.set_settling_time(settling)
        || !rig.set_terrain(kind, size)
    {
        return false;
    }
    TEST_RIG.set(Some(rig));
    true
}

/// A motion function of the rig: `which` 0 carrier speed, 1 wheel speed, 2
/// slip angle, 3 steering angle, 4 steering actuator coordinate; `kind` 0
/// constant `a`, 3 ramp `a + b t`, 1 ChFunctionSine (amplitude `a`,
/// frequency `b` in Hz, phase `c` in rad), 2 constant longitudinal slip `a`
/// at base speed `b` (`which` ignored). Returns false, unchanged, for an
/// invalid selector or value.
#[no_mangle]
pub extern "C" fn wheel_test_rig_function(which: u32, kind: u32, a: f64, b: f64, c: f64) -> bool {
    use crate::wheel::RigFunction;
    use std::rc::Rc;
    if ![a, b, c].iter().all(|v| v.is_finite()) || which > 4 {
        return false;
    }
    let f: RigFunction = match kind {
        0 => Rc::new(move |_: f64| a),
        1 => Rc::new(move |t: f64| crate::functions::sine(t, a, b, c, 0.)[0]),
        3 => Rc::new(move |t: f64| a + b * t),
        2 => {
            return with_test_rig(|r| r.set_constant_longitudinal_slip(a, b).then_some(()))
                .is_some()
        }
        _ => return false,
    };
    with_test_rig(|r| {
        match which {
            0 => r.set_long_speed_function(f),
            1 => r.set_ang_speed_function(f),
            2 => r.set_slip_angle_function(f),
            3 => r.set_steering_angle_function(f),
            _ => r.set_steering_actuator_function(f),
        }
        Some(())
    })
    .is_some()
}

/// `EnableSteeringFeedback` with the time constant in s. False, unchanged, for a time that is not finite and positive
/// or without a rig.
#[no_mangle]
pub extern "C" fn wheel_test_rig_feedback(enable: bool, time_constant: f64) -> bool {
    with_test_rig(|r| {
        r.enable_steering_feedback(enable, time_constant)
            .then_some(())
    })
    .is_some()
}

/// The type to forward on Initialize (NONE, PRIMITIVES, MESH or COLLISION).
#[no_mangle]
pub extern "C" fn wheel_test_rig_set_visualization(kind: u32) -> bool {
    with_test_rig(|r| {
        r.set_visualization_type(visualization_type(kind)?);
        Some(())
    })
    .is_some()
}

/// A standalone wheel (0), a suspension (1), or a steerable suspension (2).
#[no_mangle]
pub extern "C" fn wheel_test_rig_visuals(layout: u32) -> usize {
    use crate::wheel::WheelRigLayout;
    let layout = match layout {
        0 => WheelRigLayout::Wheel,
        1 => WheelRigLayout::Suspension,
        2 => WheelRigLayout::Steerable,
        _ => return 0,
    };
    with_test_rig(|r| r.visualization(layout)).map_or(0, write_rig_visuals)
}

/// Four type codes (-1 for absent), then 16 numbers per shape: body, kind,
/// position, quaternion, diffuse color, roughness and three size fields.
pub(super) fn write_rig_visuals(v: crate::wheel::RigVisualization) -> usize {
    use crate::{render::model::Shape, utils::VisualGeometry};
    let code = |t: VisualizationType| t as u32 as f64;
    let mut data = vec![
        v.chassis.map_or(-1., code),
        v.suspension.map_or(-1., code),
        code(v.wheel),
        code(v.tire),
    ];
    for visual in v.shapes {
        let body = match visual.body {
            "rig_ground" => 0.,
            "rig_carrier" => 1.,
            "rig_chassis" => 2.,
            "rig_slip" => 3.,
            "rig_rack" => 4.,
            _ => return 0,
        };
        let (kind, size) = match visual.shape.geometry {
            VisualGeometry::Primitive(Shape::Box(d)) => (0., d),
            VisualGeometry::Primitive(Shape::Cylinder { radius, height }) => {
                (1., Vec3::new(radius, height, 0.))
            }
            _ => return 0,
        };
        let Some(m) = visual.shape.material else {
            return 0;
        };
        let c = m.diffuse;
        let Frame {
            position: p,
            rotation: q,
        } = visual.shape.frame;
        data.extend([
            body,
            kind,
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            c.r as f64,
            c.g as f64,
            c.b as f64,
            visual.roughness as f64,
            size.x,
            size.y,
            size.z,
        ]);
    }
    set_data(&data)
}

/// `CreateMechanism` sizes for a wheel of `wheel_mass` (kg) and radius (m)
/// in an assembly of `assembly_mass` (kg): DATA receives the carrier, chassis
/// and total mass (kg), the inertia (kg m^2), 1 if the load applies, the slip
/// body and wheel positions (m) and the wheel rotation (w, x, y, z). Returns
/// 15, or 0 without a rig.
#[no_mangle]
pub extern "C" fn wheel_test_rig_mechanism(
    wheel_mass: f64,
    assembly_mass: f64,
    radius: f64,
) -> usize {
    let Some(m) = with_test_rig(|r| Some(r.mechanism(wheel_mass, assembly_mass, radius))) else {
        return 0;
    };
    let (s, w, q) = (m.slip_pos, m.wheel_pos, m.wheel_rot);
    set_data(&[
        m.carrier_mass,
        m.chassis_mass,
        m.total_mass,
        m.inertia,
        f64::from(u8::from(m.load_applied)),
        s.x,
        s.y,
        s.z,
        w.x,
        w.y,
        w.z,
        q.w,
        q.x,
        q.y,
        q.z,
    ])
}

pub(super) fn set_data(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend_from_slice(values);
        out.len()
    })
}

/// `Initialize(mode, drop_speed)` with the hub at (x, y, z) m and the wheel
/// radius (m); `mode` 0 SUSPEND, 1 DROP, 2 TEST. False, unchanged, for an
/// invalid input or a second call.
#[no_mangle]
pub extern "C" fn wheel_test_rig_initialize(
    mode: u32,
    drop_speed: f64,
    x: f64,
    y: f64,
    z: f64,
    radius: f64,
) -> bool {
    use crate::wheel::WheelRigMode as M;
    let Some(&mode) = [M::Suspend, M::Drop, M::Test].get(mode as usize) else {
        return false;
    };
    with_test_rig(|r| {
        r.initialize(mode, drop_speed, Vec3::new(x, y, z), radius)
            .then_some(())
    })
    .is_some()
}

/// The phase logic of `Advance` at `time` (s) with the hub height `hub_z`
/// (m): bit 0 the drop ended, bit 1 measurements started; -1 for an invalid
/// input or an uninitialized rig, unchanged.
#[no_mangle]
pub extern "C" fn wheel_test_rig_advance(time: f64, hub_z: f64) -> i32 {
    with_test_rig(|r| r.advance(time, hub_z)).map_or(-1, |e| {
        i32::from(e.drop_done) | (i32::from(e.output_enabled) << 1)
    })
}

/// State at `time` (s) in DATA: output enabled, time delay, drop active,
/// settling time, terrain height and offset, total mass, patch center X, then
/// the carrier, wheel, slip angle and drop motor functions (NaN without the
/// motor). Returns 12, or 0 without a rig.
#[no_mangle]
pub extern "C" fn wheel_test_rig_state(time: f64) -> usize {
    let Some(v) = with_test_rig(|r| {
        let (h, off) = r.terrain_location();
        let b = |x: bool| f64::from(u8::from(x));
        Some([
            b(r.output_enabled()),
            r.time_delay(),
            b(r.drop_active()),
            r.settling_time(),
            h,
            off,
            r.mass(),
            r.patch_center_x(),
            r.carrier_speed(time).unwrap_or(f64::NAN),
            r.wheel_speed(time).unwrap_or(f64::NAN),
            r.slip_angle_motion(time),
            r.drop_motor_speed(time).unwrap_or(f64::NAN),
        ])
    }) else {
        return 0;
    };
    set_data(&v)
}

/// `GetOutputChannels` and `PatchEndReached` from 25 doubles in INPUT: hub
/// position, quaternion (w, x, y, z), velocity and local angular velocity,
/// wheel force and moment, carrier motor force and wheel motor load (NaN
/// without the motor), carrier position and speed, and the steering actuator
/// coordinate and the hub yaw (NaN without one). DATA receives the 21 channel values and the
/// patch end flag. Returns 22, or 0 for another input length or no rig.
#[no_mangle]
pub extern "C" fn wheel_test_rig_channels() -> usize {
    use crate::wheel::{HubState, RigOutputs};
    let Some(v) = INPUT.with_borrow(|b| {
        let (chunks, rest) = b.as_chunks::<8>();
        let chunks: &[[u8; 8]; 25] = chunks.try_into().ok().filter(|_| rest.is_empty())?;
        Some(chunks.map(f64::from_le_bytes))
    }) else {
        return 0;
    };
    let some = |x: f64| (!x.is_nan()).then_some(x);
    let hub = HubState {
        pos: Vec3::new(v[0], v[1], v[2]),
        rot: crate::math::Quat::new(v[3], v[4], v[5], v[6]),
        lin_vel: Vec3::new(v[7], v[8], v[9]),
        ang_vel_local: Vec3::new(v[10], v[11], v[12]),
    };
    let out = RigOutputs {
        wheel_force: Vec3::new(v[13], v[14], v[15]),
        wheel_moment: Vec3::new(v[16], v[17], v[18]),
        lin_motor_force: some(v[19]),
        rot_motor_load: some(v[20]),
        carrier_x: v[21],
        carrier_speed: v[22],
        steering_actuator: some(v[23]),
        hub_yaw: some(v[24]),
        suspension_travel: None,
    };
    let Some(values) = with_test_rig(|r| {
        let mut values: Vec<f64> = r.output_channels(&hub, &out).iter().map(|c| c.2).collect();
        values.push(f64::from(u8::from(r.patch_end_reached(hub.pos.x))));
        Some(values)
    }) else {
        return 0;
    };
    set_data(&values)
}

fn put_text(text: &str) -> usize {
    INPUT.set(text.as_bytes().to_vec());
    text.len()
}

/// `System::wheel_spindle`: the body of a wheel, or -1.
#[no_mangle]
pub extern "C" fn wheel_spindle(id: usize) -> i32 {
    WORLD.with_borrow(|world| {
        world
            .wheel_spindle(id)
            .and_then(|b| i32::try_from(b).ok())
            .unwrap_or(-1)
    })
}

/// `System::tire_template`: INPUT receives the template name, or `-` for a
/// bare rim. Returns the byte count, or 0 for an invalid handle.
#[no_mangle]
pub extern "C" fn wheel_tire_template(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        world
            .tire_template(id)
            .map_or(0, |t| put_text(t.unwrap_or("-")))
    })
}

/// `System::set_tire_step` with a step in s, or 0 for the step of the system.
#[no_mangle]
pub extern "C" fn wheel_set_tire_step(id: usize, step: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_tire_step(id, (step != 0.).then_some(step)))
}

/// `System::tire_step`: the step in s, 0 for the step of the system, or -1
/// for a bare rim or an invalid handle.
#[no_mangle]
pub extern "C" fn wheel_tire_step(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.tire_step(id).map_or(-1., |s| s.unwrap_or(0.)))
}

/// `System::apply_tire_force`: point (m), force (N) and moment (N·m) in world
/// axes from the first nine entries of DATA.
#[no_mangle]
pub extern "C" fn wheel_apply_tire_force(id: usize) -> bool {
    let force = DATA.with_borrow(|d| {
        let v = |i: usize| Some(Vec3::new(*d.get(i)?, *d.get(i + 1)?, *d.get(i + 2)?));
        Some(TerrainForce {
            point: v(0)?,
            force: v(3)?,
            moment: v(6)?,
        })
    });
    let Some(force) = force else {
        return false;
    };
    WORLD.with_borrow_mut(|world| world.apply_tire_force(id, force).is_some())
}

/// `System::tire_report` and `System::tire_states`: DATA receives the contact
/// flag, the frame position and rotation (w, x, y, z), force, moment, normal
/// force, deflection, omega, the two grip saturations and the two states.
/// Returns 21, or 0 without such a tire.
#[no_mangle]
pub extern "C" fn wheel_tire_report(id: usize) -> usize {
    let row = WORLD.with_borrow(|world| {
        let r = world.tire_report(id)?;
        let states = world.tire_states(id)?;
        let mut row = match r.frame {
            Some(f) => {
                let (p, q) = (f.position, f.rotation);
                vec![1., p.x, p.y, p.z, q.w, q.x, q.y, q.z]
            }
            None => vec![0.; 8],
        };
        let (f, m) = (r.force, r.moment);
        row.extend([f.x, f.y, f.z, m.x, m.y, m.z]);
        row.extend([r.normal_force, r.deflection, r.omega]);
        row.extend(r.grip_saturation.into_iter().chain(states));
        Some(row)
    });
    row.map_or(0, |row| {
        let size = row.len();
        DATA.set(row);
        size
    })
}

/// `System::set_tire_states` in m.
#[no_mangle]
pub extern "C" fn wheel_set_tire_states(id: usize, x: f64, y: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_tire_states(id, [x, y]).is_some())
}

/// `System::tire_checkpoint`: INPUT receives the text. Returns its byte
/// count, or 0 without internal states.
#[no_mangle]
pub extern "C" fn wheel_tire_checkpoint(id: usize, compiled_quirks: bool) -> usize {
    WORLD.with_borrow(|world| {
        world
            .tire_checkpoint(id, compiled_quirks)
            .map_or(0, |t| put_text(&t))
    })
}

/// `System::read_tire_checkpoint` with the text of INPUT.
#[no_mangle]
pub extern "C" fn wheel_read_tire_checkpoint(id: usize) -> bool {
    parse_input(|text| WORLD.with_borrow_mut(|world| world.read_tire_checkpoint(id, text)))
        .is_some()
}

/// `System::rigid_tire_vertices`: DATA receives position (m) and velocity
/// (m/s) of each vertex. Returns the count of values, or 0.
#[no_mangle]
pub extern "C" fn wheel_rigid_vertices(id: usize) -> usize {
    let Some(states) = WORLD.with_borrow(|world| world.rigid_tire_vertices(id)) else {
        return 0;
    };
    let values = states
        .into_iter()
        .flatten()
        .flat_map(|v| [v.x, v.y, v.z])
        .collect::<Vec<_>>();
    let size = values.len();
    DATA.set(values);
    size
}

/// `System::rigid_tire_slip`: DATA receives longitudinal slip, slip angle and
/// camber angle. Returns 3, or 0 for another tire.
#[no_mangle]
pub extern "C" fn wheel_rigid_slip(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        world.rigid_tire_slip(id).map_or(0, |slip| {
            DATA.set(slip.to_vec());
            3
        })
    })
}

/// The Gnuplot script of `WritePlots` for a FialaTire, TMeasyTire or
/// TMsimpleTire description: INPUT holds the JSON, NUL, the title, NUL and the
/// part name, and receives the script. Returns its byte count plus one, or 0
/// for invalid input.
#[no_mangle]
pub extern "C" fn tire_plot_script(compiled_quirks: bool) -> usize {
    let script = parse_input(|input| {
        let mut fields = input.split('\0');
        let (json, title, name) = (fields.next()?, fields.next()?, fields.next()?);
        if fields.next().is_some() {
            return None;
        }
        if let Some(t) = FialaTire::from_json(json) {
            return t.plot_script(name, title);
        }
        match TMsimpleTire::from_json(json) {
            Some(t) => t.plot_script(title, compiled_quirks),
            None => TMeasyModel::from_json(json)?.plot_script(title, compiled_quirks),
        }
    });
    script.map_or(0, |s| put_text(&s) + 1)
}
