//! Import the OpenSim tree into the current standalone rigid world.
use super::geometry::{fields, DATA, INPUT};
use super::WORLD;
use crate::math::Vec3;
use crate::opensim::Model;
use crate::physics::System;
use std::cell::RefCell;

/// The world that an import installed: its number and the mass, inertia and fixed flag of each body, which a
/// checkpoint of that world restores and a checkpoint of another world does not.
struct Bound {
    source: u64,
    bodies: Vec<(f64, Vec3, bool)>,
}

impl Bound {
    fn bodies(world: &System) -> Vec<(f64, Vec3, bool)> {
        world
            .bodies()
            .iter()
            .map(|b| (b.mass(), b.inertia, b.fixed))
            .collect()
    }

    fn holds(&self, world: &System) -> bool {
        self.source == super::world_source() && self.bodies == Self::bodies(world)
    }
}

thread_local! {
    // The last parsed model and the world that its import installed. The XML reader refuses more than 8 MiB.
    static MODEL: RefCell<Option<(Model, Bound)>> = const { RefCell::new(None) };
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn load(compiled_quirks: bool) -> Option<usize> {
    let model = INPUT.with_borrow(|input| {
        Model::parse_with(std::str::from_utf8(input).ok()?, compiled_quirks)
    })?;
    let world = model.system()?;
    let n = model.bodies.len();
    let m = model.joints.len();
    let size = 6 + 14 * n + 10 * m;
    let mut names = model.name.clone();
    let mut out = Vec::new();
    out.try_reserve_exact(size).ok()?;
    out.extend([n as f64, m as f64, 0.]);
    out.extend(xyz(model.gravity));
    for body in &model.bodies {
        names.push('\n');
        names.push_str(&body.name);
        out.push(body.mass);
        out.extend(xyz(body.mass_center));
        out.extend(xyz(body.inertia));
        out.extend(fields(body.reference));
    }
    for joint in &model.joints {
        names.push('\n');
        names.push_str(&joint.name);
        out.extend([
            joint.kind as u8 as f64,
            joint.parent as f64,
            joint.child as f64,
        ]);
        out.extend(fields(joint.frame));
    }
    for ignored in &model.ignored_coordinate_actuators {
        names.push('\n');
        names.push_str(ignored);
    }
    for actuator in &model.actuators {
        names.push('\n');
        names.push_str(&actuator.name);
    }
    out[2] = names.len() as f64;
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    let bodies = Bound::bodies(&world);
    let source = super::install_world(world);
    MODEL.with(|slot| slot.replace(Some((model, Bound { source, bodies }))));
    Some(size)
}

/// On success INPUT holds the model, body, joint, ignored actuator and actuator
/// names in order, one per line. Return the length of the numeric report.
#[no_mangle]
pub extern "C" fn parse_opensim() -> usize {
    load(false).unwrap_or(0)
}

/// [parse_opensim] with the compiled C++ frames ([Model::parse_with]): a
/// CustomJoint rotation about an axis that is not a unit vector keeps the
/// non-unit quaternion of the C++.
#[no_mangle]
pub extern "C" fn parse_opensim_compiled() -> usize {
    load(true).unwrap_or(0)
}

/// Number of point and torque actuators of the last parsed model; their
/// names follow the ignored coordinate actuator names.
#[no_mangle]
pub extern "C" fn opensim_actuator_count() -> usize {
    MODEL.with_borrow(|model| model.as_ref().map_or(0, |(m, _)| m.actuators.len()))
}

/// The records of the last parsed model as tab-separated text in INPUT: a
/// `joint` line per joint with its JointInfo type and stand-in flag (0 or 1),
/// then a `controller` line per ControllerSet record with its type, name,
/// actuator names (space-separated) and Constant values (space-separated,
/// `-` for another function), then a `skipped` line per record that the C++
/// does not read, with its type and name. Returns the byte count, 0 without
/// a model.
#[no_mangle]
pub extern "C" fn opensim_records() -> usize {
    let text = MODEL.with_borrow(|model| {
        let (model, _) = model.as_ref()?;
        let mut text = String::new();
        for j in &model.joints {
            text.push_str(&format!(
                "joint\t{}\t{}\n",
                j.type_name,
                u8::from(j.standin)
            ));
        }
        for c in &model.controllers {
            let constants: Vec<String> = c
                .constants
                .iter()
                .map(|v| v.map_or("-".to_owned(), |x| format!("{x:?}")))
                .collect();
            text.push_str(&format!(
                "controller\t{}\t{}\t{}\t{}\n",
                c.type_name,
                c.name,
                c.actuators.join(" "),
                constants.join(" ")
            ));
        }
        for (type_name, name) in &model.skipped {
            text.push_str(&format!("skipped\t{type_name}\t{name}\n"));
        }
        Some(text)
    });
    let Some(text) = text else { return 0 };
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// Place the actuator loads on the current world for its next step, with the
/// modulations in the value array written by `mesh_values`. Only the world that
/// the import installed takes them (or a checkpoint of that world restored into
/// it): after `reset`, another import or the restore of a checkpoint of another
/// world, the call fails.
#[no_mangle]
pub extern "C" fn opensim_apply(compiled_quirks: bool) -> bool {
    MODEL.with_borrow_mut(|model| {
        let Some((model, bound)) = model.as_mut() else {
            return false;
        };
        model.compiled_quirks = compiled_quirks;
        DATA.with_borrow(|values| {
            WORLD
                .with_borrow_mut(|world| bound.holds(world) && model.apply_actuators(world, values))
        })
    })
}

/// Input: an OpenSim settings program, a line `deck` and the document (see
/// `opensim::shapes::run_program`). Output: the printed rows (collision and
/// visual shapes, families, materials, PrintReport and console text), at
/// most 8 MiB. Returns the byte count, 0 for a program that prints nothing,
/// and -1 for a refused program.
#[no_mangle]
pub extern "C" fn opensim_shapes() -> isize {
    let out = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        crate::opensim::shapes::run_program(text).ok()
    });
    match out {
        Some(text) => {
            let len = text.len();
            INPUT.with(|slot| slot.replace(text.into_bytes()));
            len as isize
        }
        None => -1,
    }
}
