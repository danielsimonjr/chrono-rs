//! `Copter<nop>` exports. Model 0 is `Little_Hexy`. Model 1 reads the
//! description from the number array: chassis mass and inertia xyz, propeller
//! mass, inertia xyz, diameter, thrust and power coefficients, maximum rpm, a
//! z-up flag, then x, y, z and a clockwise flag for each propeller. Its text
//! input holds the chassis and propeller mesh files, separated by a NUL byte.
use super::{
    geometry::{Input, DATA, INPUT},
    robot_shapes::publish_text,
};
use crate::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    physics::Material,
    robot::{
        copter::{Copter, CopterSpec, Propeller},
        shapes::json_shapes,
    },
};
use std::cell::RefCell;

thread_local! {
    static COPTER: RefCell<Option<Copter>> = const { RefCell::new(None) };
}

// Bytes of the two mesh file names together.
const MAX_NAMES: usize = 4096;

fn with<T>(run: impl FnOnce(&mut Copter) -> T) -> Option<T> {
    COPTER.with_borrow_mut(|state| state.as_mut().map(run))
}

fn spec(values: &[f64], names: &[u8]) -> Option<CopterSpec> {
    let names = std::str::from_utf8(names).ok()?;
    let (chassis_mesh, propeller_mesh) = names.split_once('\0')?;
    if names.len() > MAX_NAMES || propeller_mesh.contains('\0') {
        return None;
    }
    let (head, rest) = values.split_first_chunk::<13>()?;
    let [mass, ix, iy, iz, pm, pix, piy, piz, diameter, ct, cp, rpm, z_up] = *head;
    let (props, []) = rest.as_chunks::<4>() else {
        return None;
    };
    Some(CopterSpec {
        chassis_mass: mass,
        chassis_inertia: Vec3::new(ix, iy, iz),
        propeller: Propeller {
            mass: pm,
            inertia: Vec3::new(pix, piy, piz),
            diameter,
            thrust_coeff: ct,
            power_coeff: cp,
            max_rpm: rpm,
        },
        positions: props.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
        clockwise: props.iter().map(|p| p[3] != 0.).collect(),
        z_up: z_up != 0.,
        chassis_mesh: chassis_mesh.to_string(),
        propeller_mesh: propeller_mesh.to_string(),
        collision: Vec::new(),
    })
}

#[no_mangle]
pub extern "C" fn copter_init(model: usize, x: f64, y: f64, z: f64, gravity_z: f64) -> bool {
    let description = match model {
        0 => Some(CopterSpec::little_hexy()),
        1 => INPUT.with_borrow(|names| DATA.with_borrow(|v| spec(v, names))),
        _ => None,
    };
    let Some(copter) = description
        .and_then(|d| Copter::new(d, Vec3::new(x, y, z), Vec3::new(0., 0., gravity_z)).ok())
    else {
        return false;
    };
    COPTER.with(|state| state.replace(Some(copter)));
    true
}

// With a nonzero flag the drag never acts, as compiled (`Copter.h:258-261` never attaches it). False without a copter.
#[no_mangle]
pub extern "C" fn copter_compiled_quirks(flag: u32) -> bool {
    COPTER.with_borrow_mut(|state| {
        state
            .as_mut()
            .map(|c| c.set_compiled_quirks(flag != 0))
            .is_some()
    })
}

// Drag coefficient, drag surface, initial altitude, ground temperature,
// temperature and ground pressure.
#[no_mangle]
pub extern "C" fn copter_air(
    cd: f64,
    surface: f64,
    altitude: f64,
    ground: f64,
    temp: f64,
    pressure: f64,
) -> bool {
    COPTER.with_borrow_mut(|state| {
        let Some(c) = state.as_mut() else {
            return false;
        };
        if ![altitude, ground, temp, pressure]
            .iter()
            .all(|v| v.is_finite())
            || !c.set_linear_drag(cd, surface)
        {
            return false;
        }
        c.set_init_altitude(altitude);
        c.set_ground_temperature(ground);
        c.set_temperature(temp);
        c.set_ground_pressure(pressure);
        true
    })
}

// The input array holds one value per propeller.
#[no_mangle]
pub extern "C" fn copter_control(absolute: bool) -> bool {
    COPTER.with_borrow_mut(|state| {
        DATA.with_borrow(|v| {
            let Some(c) = state.as_mut() else {
                return false;
            };
            let done = if absolute {
                c.control_absolute(v)
            } else {
                c.control_incremental(v)
            };
            done.is_ok()
        })
    })
}

// Rows of body mass, position, rotation, inertia (11 values), then rows of
// the motor frame, 7 values.
#[no_mangle]
pub extern "C" fn copter_model() -> usize {
    COPTER.with_borrow(|state| {
        let Some(c) = state else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            for body in c.bodies() {
                let (p, q, i) = (body.position, body.orientation, body.inertia);
                out.extend([
                    body.mass(),
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    i.x,
                    i.y,
                    i.z,
                ]);
            }
            for k in 0..c.propellers() {
                if let Some(f) = c.motor_frame(k) {
                    let (p, q) = (f.position, f.rotation);
                    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                }
            }
            out.len()
        })
    })
}

// Updates the loads and advances one step. Returns time, fractions, thrusts, back
// torques, motor speeds, altitude, temperature, pressure, density, drag, then the
// chassis position, rotation, velocity and angular velocity.
#[no_mangle]
pub extern "C" fn copter_step(dt: f64) -> usize {
    COPTER.with_borrow_mut(|state| {
        let Some(c) = state.as_mut() else {
            return 0;
        };
        c.update();
        if c.step(dt).is_err() {
            return 0;
        }
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(c.time());
            out.extend_from_slice(c.fractions());
            let (thrust, torque, drag) = c.loads();
            out.extend_from_slice(thrust);
            out.extend_from_slice(torque);
            out.extend((0..c.propellers()).map(|i| c.motor_speed(i).unwrap_or(f64::NAN)));
            out.extend(c.air());
            out.push(drag);
            let chassis = &c.bodies()[0];
            let (p, q, v, w) = (
                chassis.position,
                chassis.orientation,
                chassis.velocity,
                chassis.angular_velocity,
            );
            out.extend([
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]);
            out.len()
        })
    })
}

// The laws of `Copter::update` for the motor speeds in the input array, and the
// chassis velocity and position. Returns fractions, thrusts, back torques,
// altitude, temperature, pressure, density and drag.
#[no_mangle]
pub extern "C" fn copter_laws(vx: f64, vy: f64, vz: f64, x: f64, y: f64, z: f64) -> usize {
    COPTER.with_borrow_mut(|state| {
        let Some(c) = state.as_mut() else {
            return 0;
        };
        let n = c.propellers();
        DATA.with_borrow_mut(|data| {
            if data.len() != n {
                return 0;
            }
            c.update_with(data, Vec3::new(vx, vy, vz), Vec3::new(x, y, z));
            let (thrust, torque, drag) = c.loads();
            let mut out = c.fractions().to_vec();
            out.extend_from_slice(thrust);
            out.extend_from_slice(torque);
            out.extend(c.air());
            out.push(drag);
            *data = out;
            data.len()
        })
    })
}

// Drag coefficient, drag surface, ground pressure, ground density, initial
// altitude and ground temperature.
#[no_mangle]
pub extern "C" fn copter_parameters() -> usize {
    let values = with(|c| {
        vec![
            c.linear_drag_coeff(),
            c.linear_drag_surface(),
            c.ground_air_pressure(),
            c.ground_air_density(),
            c.init_altitude(),
            c.ground_temperature(),
        ]
    });
    values.map_or(0, |v| Input::take().publish_within(v, 6))
}

// `SetGroundAirDensity`. False without a copter or for a density that is not finite.
#[no_mangle]
pub extern "C" fn copter_ground_density(density: f64) -> bool {
    density.is_finite() && with(|c| c.set_ground_air_density(density)).is_some()
}

// Rotates the copter by the row-major matrix in the input array.
#[no_mangle]
pub extern "C" fn copter_rotate() -> bool {
    let input = Input::take();
    let ([a, b, c], []) = input.as_chunks::<3>() else {
        return false;
    };
    let m: Matrix33 = Matrix([*a, *b, *c]);
    with(|copter| copter.rotate(m)).unwrap_or(false)
}

// The input array holds position and rotation of the chassis mesh and of the propeller mesh.
#[no_mangle]
pub extern "C" fn copter_add_visual() -> bool {
    let input = Input::take();
    let ([a, b], []) = input.as_chunks::<7>() else {
        return false;
    };
    let frame = |f: &[f64; 7]| {
        let q = Quat::new(f[3], f[4], f[5], f[6]);
        q.norm()
            .is_normal()
            .then(|| Frame::new(Vec3::new(f[0], f[1], f[2]), q))
    };
    let (Some(chassis), Some(propeller)) = (frame(a), frame(b)) else {
        return false;
    };
    with(|c| c.add_visualization_assets(chassis, propeller)).unwrap_or(false)
}

fn material(friction: f64, restitution: f64) -> Material {
    Material {
        friction: Some(friction),
        restitution: Some(restitution),
        ..Default::default()
    }
}

#[no_mangle]
pub extern "C" fn copter_add_collision(friction: f64, restitution: f64) -> bool {
    with(|c| c.add_collision_shapes(material(friction, restitution))).unwrap_or(false)
}

#[no_mangle]
pub extern "C" fn copter_floor(height: f64, friction: f64, restitution: f64) -> bool {
    with(|c| c.add_floor(height, material(friction, restitution))).unwrap_or(false)
}

// JSON text in the byte buffer: 0 visual shapes, 1 collision shapes, 2 the two mesh files. Returns its size.
#[no_mangle]
pub extern "C" fn copter_text(what: u32) -> usize {
    use crate::robot::shapes::json_text;
    let text = with(|c| match what {
        0 => Some(json_shapes(c.visual_shapes())),
        1 => Some(json_shapes(c.collision_shapes())),
        2 => Some(format!(
            "[{},{}]",
            json_text(c.chassis_mesh_filename()),
            json_text(c.propeller_mesh_filename())
        )),
        _ => None,
    });
    publish_text(text.flatten())
}
