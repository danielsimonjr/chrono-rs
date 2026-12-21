//! One self-contained MBS wrapper per Wasm instance.
use super::chassis::read_parts;
use super::geometry::{fields, DATA, INPUT};
use crate::math::Vec3;
use crate::mbs_yaml::{cable::Motion, Model};
use std::cell::RefCell;

thread_local! {
    static MOTION: RefCell<Option<Motion>> = const { RefCell::new(None) };
    static MODEL: RefCell<Option<Model>> = const { RefCell::new(None) };
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn load() -> Option<usize> {
    let model = INPUT.with_borrow(|input| {
        if input.len() > 4 * 1024 * 1024 {
            return None;
        }
        let mut fields = std::str::from_utf8(input).ok()?.split('\0');
        let scene = fields.next()?;
        let parts = read_parts(fields.take(5))?;
        if parts.len() != 2 {
            return None;
        }
        Model::parse(scene, &parts)
    })?;
    let n = model.body_names.len();
    let m = model.joints.len();
    let mut names = model.name.clone();
    let mut out = vec![
        n as f64,
        m as f64,
        0.,
        model.timestep(),
        model.end_time(),
        model.max_iterations() as f64,
    ];
    out.extend(xyz(model.system().gravity));
    for (name, b) in model.body_names.iter().zip(model.system().bodies()) {
        names.push('\n');
        names.push_str(name);
        out.extend([b.fixed as u8 as f64, b.mass()]);
        out.extend(xyz(b.inertia));
        out.extend(xyz(b.position));
        out.push(b.radius);
        out.extend(xyz(b.cuboid.map_or(Vec3::ZERO, |c| c.lengths())));
        out.extend([
            b.material.friction.unwrap_or(-1.),
            b.material.restitution.unwrap_or(-1.),
        ]);
    }
    for link in model.joints.iter().chain(std::iter::once(model.motor())) {
        names.push('\n');
        names.push_str(&link.name);
        out.extend([
            link.kind as u8 as f64,
            link.first as f64,
            link.second as f64,
        ]);
        out.extend(xyz(link.location));
        out.extend(xyz(link.axis));
        out.extend(xyz(link.axis2));
    }
    let s = &model.spring;
    names.push('\n');
    names.push_str(&model.spring_name);
    out.extend([
        s.a as f64,
        s.b as f64,
        s.rest_length,
        s.stiffness,
        s.damping,
    ]);
    out.extend(xyz(s.local_a));
    out.extend(xyz(s.local_b));
    out[2] = names.len() as f64;
    let size = out.len();
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    MODEL.with(|slot| slot.replace(Some(model)));
    Some(size)
}

/// On success INPUT contains newline-separated names and DATA the model report.
#[no_mangle]
pub extern "C" fn parse_mbs_yaml() -> usize {
    load().unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn mbs_yaml_speed(t: f64) -> f64 {
    MODEL
        .with_borrow(|slot| slot.as_ref()?.speed(t))
        .unwrap_or(f64::NAN)
}

fn snapshot(step: bool) -> Option<usize> {
    MODEL.with_borrow_mut(|slot| {
        let model = slot.as_mut()?;
        let size = 4 + 13 * model.system().bodies().len();
        let mut out = Vec::new();
        out.try_reserve_exact(size).ok()?;
        if step {
            model.step()?;
        }
        let system = model.system();
        out.extend([
            system.time(),
            model.motor_speed(),
            model.motor_torque(),
            system.spring_state(0)?.length,
        ]);
        for b in system.bodies() {
            out.extend(fields(b.frame()));
            out.extend(xyz(b.velocity));
            out.extend(xyz(b.angular_velocity));
        }
        DATA.with(|slot| slot.replace(out));
        Some(size)
    })
}

#[no_mangle]
pub extern "C" fn mbs_yaml_state() -> usize {
    snapshot(false).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn mbs_yaml_step() -> usize {
    snapshot(true).unwrap_or_default()
}

fn cable(install: bool) -> Option<usize> {
    let model = INPUT.with_borrow(|input| {
        if input.len() > 4 * 1024 * 1024 {
            return None;
        }
        let mut fields = std::str::from_utf8(input).ok()?.split('\0');
        let scene = fields.next()?;
        let parts = read_parts(fields.take(5))?;
        if parts.len() != 2 {
            return None;
        }
        crate::mbs_yaml::cable::Model::parse(scene, &parts)
    })?;
    if install {
        let motion = Motion::from_model(model.clone())?;
        MOTION.with_borrow_mut(|slot| *slot = Some(motion));
    }
    let mut names = model.name;
    let mut data = vec![
        model.bodies.len() as f64,
        model.cables.len() as f64,
        model.nodes.len() as f64,
        0.,
        model.timestep,
        model.gravity_z,
    ];
    for b in model.bodies {
        names.push('\n');
        names.push_str(&b.name);
        data.extend(xyz(b.position));
        data.extend([
            b.fixed as u8 as f64,
            b.mass,
            b.inertia_y,
            b.velocity_z,
            b.omega_y,
        ]);
    }
    for c in model.cables {
        names.push('\n');
        names.push_str(&c.name);
        data.extend([
            c.first_node as f64,
            c.elements as f64,
            c.diameter,
            c.young,
            c.density,
        ]);
    }
    for n in model.nodes {
        data.extend(xyz(n.position));
        data.extend([
            n.position_body.map_or(-1., |i| i as f64),
            n.slope_body.map_or(-1., |i| i as f64),
            n.velocity_z,
            n.slope_rate_z,
        ]);
    }
    data[3] = names.len() as f64;
    let len = data.len();
    DATA.with(|slot| slot.replace(data));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    Some(len)
}

/// Read a wrapper plus model and solver document pairs. Returns the cable
/// connectivity and gravity response from the first linearized implicit step.
#[no_mangle]
pub extern "C" fn parse_cable_yaml() -> usize {
    cable(false).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn cable_yaml_init() -> usize {
    cable(true).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn cable_yaml_step() -> bool {
    MOTION.with_borrow_mut(|slot| {
        let Some(motion) = slot else { return false };
        DATA.with_borrow(|data| {
            let (rows, []) = data.as_chunks::<3>() else {
                return false;
            };
            if !rows.is_empty() && rows.len() != motion.nodes().len() {
                return false;
            }
            let forces = rows
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect::<Vec<_>>();
            motion.step(&forces).is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn cable_yaml_state() -> usize {
    MOTION.with_borrow(|slot| {
        let Some(motion) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(motion.time());
            for body in motion.bodies() {
                data.extend(xyz(body.position));
                let q = body.rotation;
                data.extend([q.w, q.x, q.y, q.z]);
                data.extend(xyz(body.velocity));
                data.push(body.omega_y);
            }
            for (node, r) in motion.nodes().iter().zip(motion.reactions()) {
                for v in [
                    node.position,
                    node.slope,
                    node.velocity,
                    node.slope_rate,
                    node.reaction,
                    node.slope_reaction,
                    r.local_force,
                ] {
                    data.extend(xyz(v));
                }
                data.push(r.torque_y);
            }
            data.len()
        })
    })
}
