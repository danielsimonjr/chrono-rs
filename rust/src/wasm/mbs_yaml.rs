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

fn load(compiled_quirks: bool) -> Result<usize, String> {
    let model = INPUT.with_borrow(|input| {
        if input.len() > 4 * 1024 * 1024 {
            return Err("input too large".to_owned());
        }
        let mut fields = std::str::from_utf8(input)
            .map_err(|e| e.to_string())?
            .split('\0');
        let scene = fields.next().ok_or("missing wrapper")?;
        let parts = read_parts(fields).ok_or("bad catalog")?;
        if parts.len() < 2 {
            return Err("the catalog must hold the model and the solver file".to_owned());
        }
        Model::parse_with(scene, &parts, compiled_quirks).map_err(|e| e.to_string())
    })?;
    let d = &model.description;
    let mut names = model.name.clone();
    let mut push_name = |name: &str| {
        names.push('\n');
        names.push_str(name);
    };
    let mut out = vec![
        model.body_names.len() as f64,
        d.joints.len() as f64,
        model.motors.len() as f64,
        model.tsdas.len() as f64,
        model.controllers.len() as f64,
        0.,
        model.timestep(),
        model.end_time(),
        model.max_iterations().unwrap_or(0) as f64,
    ];
    out.extend(xyz(model.system().gravity));
    for (name, b) in model.body_names.iter().zip(model.system().bodies()) {
        push_name(name);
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
    let index = |name: &str| {
        model
            .body_names
            .iter()
            .position(|n| n == name)
            .map_or(-1., |i| i as f64)
    };
    for (name, j) in &d.joints {
        push_name(name);
        out.extend([
            j.kind as u8 as f64,
            j.bushing.is_some() as u8 as f64,
            index(&j.body1),
            index(&j.body2),
        ]);
        out.extend(xyz(j.frame.position));
        out.extend(xyz(j.frame.rotation.rotate(Vec3::X)));
        out.extend(xyz(j.frame.rotation.rotate(Vec3::Z)));
    }
    for m in &model.motors {
        push_name(&m.name);
        out.extend([m.linear as u8 as f64, m.body1 as f64, m.body2 as f64]);
        out.extend(xyz(m.axis));
    }
    for ((name, _), (_, t)) in model.tsdas.iter().zip(&d.tsdas) {
        push_name(name);
        out.push(t.free_length);
    }
    for c in &model.controllers {
        push_name(&c.name);
    }
    out[5] = names.len() as f64;
    let size = out.len();
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    MODEL.with(|slot| slot.replace(Some(model)));
    Ok(size)
}

/// Build the world of an MBS wrapper (`ChParserMbsYAML::CreateSystem` and `Populate`),
/// as documented or, with `compiled_quirks`, as the compiled C++ does. On success INPUT holds newline-separated names and DATA the model report. On
/// failure the result is minus the byte length of the message of the refusal, which
/// INPUT then holds.
#[no_mangle]
pub extern "C" fn parse_mbs_yaml(compiled_quirks: bool) -> isize {
    match load(compiled_quirks) {
        Ok(size) => size as isize,
        Err(message) => {
            let size = message.len().max(1) as isize;
            INPUT.with(|slot| slot.replace(message.into_bytes()));
            -size
        }
    }
}

/// Command of a motor at time `t`: its function value, or its last controller actuation.
#[no_mangle]
pub extern "C" fn mbs_yaml_command(motor: usize, t: f64) -> f64 {
    MODEL
        .with_borrow(|slot| {
            let model = slot.as_ref()?;
            model.command(model.motors.get(motor)?, t)
        })
        .unwrap_or(f64::NAN)
}

/// Set the actuation of a motor driven by a controller.
#[no_mangle]
pub extern "C" fn mbs_yaml_set_actuation(motor: usize, value: f64) -> bool {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot.as_mut() else {
            return false;
        };
        let Some(name) = model.motors.get(motor).map(|m| m.name.clone()) else {
            return false;
        };
        model.set_actuation(&name, value).is_some()
    })
}

/// Reproduce the load lag of the compiled C++ at each step (see
/// `mbs_yaml::Model::compiled_quirks`); the build-time choices are made by `parse_mbs_yaml`.
#[no_mangle]
pub extern "C" fn mbs_yaml_set_compiled_quirks(on: bool) -> bool {
    MODEL.with_borrow_mut(|slot| match slot.as_mut() {
        Some(model) => {
            model.compiled_quirks = on;
            true
        }
        None => false,
    })
}

/// Set the vector of a load controller.
#[no_mangle]
pub extern "C" fn mbs_yaml_set_load(controller: usize, x: f64, y: f64, z: f64) -> bool {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot.as_mut() else {
            return false;
        };
        let Some(name) = model.controllers.get(controller).map(|c| c.name.clone()) else {
            return false;
        };
        model.set_load(&name, Vec3::new(x, y, z)).is_some()
    })
}

fn snapshot(step: bool) -> Option<usize> {
    MODEL.with_borrow_mut(|slot| {
        let model = slot.as_mut()?;
        let size =
            1 + 3 * model.motors.len() + model.tsdas.len() + 13 * model.system().bodies().len();
        let mut out = Vec::new();
        out.try_reserve_exact(size).ok()?;
        if step {
            model.step()?;
        }
        let system = model.system();
        out.push(system.time());
        for m in &model.motors {
            out.extend([
                model.motor_speed(m),
                model.motor_reaction(m),
                model.command(m, system.time()).unwrap_or(f64::NAN),
            ]);
        }
        for (_, id) in &model.tsdas {
            out.push(system.spring_state(*id)?.length);
        }
        for b in system.bodies() {
            out.extend(fields(b.frame()));
            out.extend(xyz(b.velocity));
            out.extend(xyz(b.angular_velocity));
        }
        DATA.with(|slot| slot.replace(out));
        Some(size)
    })
}

/// Replay implicit Euler PSOR with the archived force seed.
#[no_mangle]
pub extern "C" fn mbs_yaml_set_legacy_euler_force_seed(on: bool) -> bool {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot.as_mut() else {
            return false;
        };
        model.set_legacy_euler_force_seed(on);
        true
    })
}

/// Replay the unscaled PSOR HHT corrections of the archived C++ solver.
#[no_mangle]
pub extern "C" fn mbs_yaml_set_legacy_psor_mass_factor(on: bool) -> bool {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot.as_mut() else {
            return false;
        };
        model.set_legacy_psor_mass_factor(on);
        true
    })
}

/// Selected timestepper and its actual Newton controls and last-step counters.
#[no_mangle]
pub extern "C" fn mbs_yaml_integrator() -> usize {
    use crate::{constrained_hht::JacobianUpdate, timestepper::TimestepperKind};
    MODEL.with_borrow(|slot| {
        let Some(model) = slot.as_ref() else {
            return 0;
        };
        let system = model.system();
        let mut info = vec![system.timestepper_type().id() as f64];
        if let Some(stepper) = system.implicit_stepper() {
            let c = stepper.controls;
            info.extend([
                match stepper.kind {
                    TimestepperKind::Hht { alpha } => alpha,
                    _ => 0.,
                },
                c.max_iterations as f64,
                c.relative_tolerance,
                c.state_tolerance,
                c.multiplier_tolerance,
                f64::from(c.jacobian_update == JacobianUpdate::EveryStep),
                f64::from(c.step_control),
            ]);
            info.extend(stepper.step_counts().map(|count| count as f64));
        }
        let size = info.len();
        DATA.with(|slot| slot.replace(info));
        size
    })
}

/// The current scalar constraint residuals and multipliers in descriptor order.
#[no_mangle]
pub extern "C" fn mbs_yaml_constraint_state() -> usize {
    MODEL
        .with_borrow(|slot| {
            let (gaps, reactions) = slot.as_ref()?.constraint_state().ok()?;
            let mut out = vec![gaps.len() as f64];
            out.extend(gaps);
            out.extend(reactions);
            let size = out.len();
            DATA.with(|slot| slot.replace(out));
            Some(size)
        })
        .unwrap_or_default()
}

/// Contacts in the latest accepted step of the YAML system.
#[no_mangle]
pub extern "C" fn mbs_yaml_contact_count() -> usize {
    MODEL.with_borrow(|slot| {
        slot.as_ref()
            .map_or(0, |model| model.system().contact_reports().len())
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

fn cable(install: bool, spatial: bool) -> Option<usize> {
    let (model, geometry) = INPUT.with_borrow(|input| {
        if input.len() > 4 * 1024 * 1024 {
            return None;
        }
        let mut fields = std::str::from_utf8(input).ok()?.split('\0');
        let scene = fields.next()?;
        let parts = read_parts(fields.take(5))?;
        if parts.len() != 2 {
            return None;
        }
        crate::mbs_yaml::cable::Model::read(scene, &parts, spatial)
    })?;
    let mut names = model.name.clone();
    let mut data = vec![
        model.bodies.len() as f64,
        model.cables.len() as f64,
        model.nodes.len() as f64,
        0.,
        model.timestep,
    ];
    if spatial {
        data.extend(xyz(geometry.gravity));
    } else {
        data.push(model.gravity_z);
    }
    for (i, b) in model.bodies.iter().enumerate() {
        names.push('\n');
        names.push_str(&b.name);
        data.extend(xyz(b.position));
        data.extend([b.fixed as u8 as f64, b.mass]);
        if spatial {
            data.extend(xyz(geometry.inertia[i]));
        } else {
            data.extend([b.inertia_y, b.velocity_z, b.omega_y]);
        }
    }
    for c in &model.cables {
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
    for (i, n) in model.nodes.iter().enumerate() {
        data.extend(xyz(n.position));
        data.extend([
            n.position_body.map_or(-1., |i| i as f64),
            n.slope_body.map_or(-1., |i| i as f64),
        ]);
        if spatial {
            data.extend(xyz(geometry.slopes[i]));
        } else {
            data.extend([n.velocity_z, n.slope_rate_z]);
        }
    }
    if install {
        let motion = Motion::from_model(model, geometry)?;
        MOTION.with_borrow_mut(|slot| *slot = Some(motion));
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
    cable(false, false).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn cable_yaml_init() -> usize {
    cable(true, false).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn spatial_cable_yaml_init() -> usize {
    cable(true, true).unwrap_or_default()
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
    motion_state(false)
}

#[no_mangle]
pub extern "C" fn spatial_cable_yaml_state() -> usize {
    motion_state(true)
}

fn motion_state(spatial: bool) -> usize {
    MOTION.with_borrow(|slot| {
        let Some(motion) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(motion.time());
            for (body, &spin) in motion.bodies().iter().zip(motion.local_spin()) {
                data.extend(xyz(body.position));
                let q = body.rotation;
                data.extend([q.w, q.x, q.y, q.z]);
                data.extend(xyz(body.velocity));
                if spatial {
                    data.extend(xyz(body.rotation.rotate(spin)));
                } else {
                    data.push(body.omega_y);
                }
            }
            for ((node, r), &torque) in motion
                .nodes()
                .iter()
                .zip(motion.reactions())
                .zip(motion.local_torques())
            {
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
                if spatial {
                    data.extend(xyz(torque));
                } else {
                    data.push(r.torque_y);
                }
            }
            data.len()
        })
    })
}

/// Read one multibody YAML document into the typed description and list it as rows.
///
/// INPUT holds `kind NUL reference NUL label NUL text`, followed by `NUL name NUL text`
/// for every file that the document names. `kind` is `wrapper`, `model`, `solver`,
/// `vehicle`, `wheelrig`, `fsi`, `sph`, `tdpf` or `heave` (the heave settings that a TDPF
/// wrapper builds); `fsi+quirks`, `sph+quirks` and `tdpf+quirks` read the fluid files with
/// `compiled_quirks`.
/// A name in the catalog is a file that exists. On return INPUT holds `ok` or `error`
/// on its first line, then one `path,value` row per line, then `!note,text` and
/// `!ignored,path` lines. The result is the byte length of INPUT, or 0 for bad input.
fn describe() -> Option<String> {
    use crate::math::Vec3;
    use crate::mbs_yaml::description::MbsDescription;
    use crate::mbs_yaml::fsi::FsiDescription;
    use crate::mbs_yaml::sph::{ReadOptions, SphDescription};
    use crate::mbs_yaml::tdpf::TdpfDescription;
    use crate::mbs_yaml::utils::Rows;
    use crate::mbs_yaml::vehicle::{RigOptions, VehicleDescription, WheelRigDescription};
    INPUT.with_borrow(|input| {
        if input.len() > 4 * 1024 * 1024 {
            return None;
        }
        let mut fields = std::str::from_utf8(input).ok()?.split('\0');
        let (kind, reference, label, text) = (
            fields.next()?,
            fields.next()?,
            fields.next()?,
            fields.next()?,
        );
        let parts = read_parts(fields)?;
        let read = |name: &str| parts.get(name).map(|text| (*text).to_owned());
        let exists = |name: &str| parts.contains_key(name);
        // Rows, then the notes and the unread keys of the description.
        let result = match kind {
            "wrapper" => MbsDescription::load(text, &read, reference, &exists)
                .map(|d| (d.rows(), d.notes, d.ignored)),
            "model" => {
                let mut d = MbsDescription::default();
                d.read_model(label, text, reference, &exists)
                    .map(|()| (d.rows(), d.notes, d.ignored))
            }
            "solver" => {
                let mut d = MbsDescription::default();
                d.read_solver(label, text)
                    .map(|()| (d.rows(), d.notes, d.ignored))
            }
            "vehicle" => VehicleDescription::load(text, &read, reference, &exists)
                .map(|d| (d.rows(), d.mbs.notes, d.mbs.ignored)),
            // `wheelrig-crm` reads as a parser that is built without CRM terrain.
            "wheelrig" | "wheelrig+quirks" | "wheelrig-crm" => {
                let options = RigOptions {
                    crm: kind != "wheelrig-crm",
                    compiled_quirks: kind == "wheelrig+quirks",
                };
                WheelRigDescription::load_with(text, &read, reference, &exists, options)
                    .map(|d| (d.rows(), d.mbs.notes, d.mbs.ignored))
            }
            // The settings of the heave model that a TDPF wrapper builds, and its step (s).
            "heave" => FsiDescription::load(text, &read, reference, &exists)
                .map_err(|e| e.to_string())
                .and_then(|d| {
                    let c = d.heave_config().map_err(|e| e.to_string())?;
                    let m = d.heave_model().map_err(|e| e.to_string())?;
                    let mut rows = Rows::default();
                    for (key, v) in [
                        ("mass", c.mass),
                        ("gravity", c.gravity),
                        ("position", c.position),
                        ("velocity", c.velocity),
                        ("damping", c.damping),
                        ("amplitude", c.amplitude),
                        ("period", c.period),
                        ("phase", c.phase),
                        ("rampDuration", c.ramp_duration),
                        ("step", d.step),
                    ] {
                        rows.num(&format!("heave.{key}"), v);
                    }
                    // The hydrodynamic data under the gravity of the wrapper.
                    for (key, v) in [
                        ("referenceZ", m.reference_z),
                        ("buoyancy", m.buoyancy),
                        ("stiffness", m.stiffness),
                        ("addedMass", m.added_mass),
                    ] {
                        rows.num(&format!("heave.model.{key}"), v);
                    }
                    rows.num("heave.model.excitation.n", m.excitation.len() as f64);
                    for (i, &[w, magnitude, phase]) in m.excitation.iter().enumerate() {
                        rows.vec3(
                            &format!("heave.model.excitation.{i}"),
                            Vec3::new(w, magnitude, phase),
                        );
                    }
                    rows.pairs("heave.model.radiation", &m.radiation);
                    Ok((rows, d.notes, d.ignored))
                })
                .map_err(|reason| crate::mbs_yaml::YamlError {
                    path: label.into(),
                    message: reason,
                }),
            "fsi" | "fsi+quirks" => {
                let options = ReadOptions {
                    compiled_quirks: kind == "fsi+quirks",
                };
                FsiDescription::load_with(text, &read, reference, &exists, options)
                    .map(|d| (d.rows(), d.notes, d.ignored))
            }
            "sph" | "sph+quirks" | "tdpf" | "tdpf+quirks" => {
                let options = ReadOptions {
                    compiled_quirks: kind.ends_with("+quirks"),
                };
                let mut rows = Rows::default();
                if kind.starts_with("sph") {
                    SphDescription::load(label, text, &read, options).map(|d| {
                        d.rows(&mut rows, "sph");
                        (rows, d.notes, d.ignored)
                    })
                } else {
                    TdpfDescription::load(label, text, &read, options).map(|d| {
                        d.rows(&mut rows, "tdpf");
                        (rows, d.notes, d.ignored)
                    })
                }
            }
            _ => return None,
        };
        Some(match result {
            Ok((rows, notes, ignored)) => {
                let mut out = String::from("ok\n");
                for (path, value) in rows.0 {
                    out.push_str(&format!("{path},{value}\n"));
                }
                for note in &notes {
                    out.push_str(&format!("!note,{note}\n"));
                }
                for path in &ignored {
                    out.push_str(&format!("!ignored,{path}\n"));
                }
                out
            }
            Err(e) => format!("error\n{e}\n"),
        })
    })
}

#[no_mangle]
pub extern "C" fn parse_mbs_description() -> usize {
    let Some(text) = describe() else { return 0 };
    let size = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    size
}
