//! `Copter<nop>` exports. Model 0 is `Little_Hexy`. Model 1 reads the
//! description from the number array: chassis mass and inertia xyz, propeller
//! mass, inertia xyz, diameter, thrust and power coefficients, maximum rpm, a
//! z-up flag, then x, y, z and a clockwise flag for each propeller.
use super::geometry::DATA;
use crate::{
    math::Vec3,
    robot::copter::{Copter, CopterSpec, Propeller},
};
use std::cell::RefCell;

thread_local! {
    static COPTER: RefCell<Option<Copter>> = const { RefCell::new(None) };
}

fn spec(values: &[f64]) -> Option<CopterSpec> {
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
    })
}

#[no_mangle]
pub extern "C" fn copter_init(model: usize, x: f64, y: f64, z: f64, gravity_z: f64) -> bool {
    let description = match model {
        0 => Some(CopterSpec::little_hexy()),
        1 => DATA.with_borrow(|v| spec(v)),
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
