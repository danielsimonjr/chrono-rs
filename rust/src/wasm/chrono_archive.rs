//! Each Wasm instance owns a ChArchiveJSON model or checkpoint and an
//! independent, lazily constructed simulation starting at its saved time.
use super::geometry::{index, DATA, INPUT};
use super::projected::admm_policy;
use crate::chrono_archive::{
    AdmmArchive, ApgdArchive, BbArchive, ExplicitArchive, HhtArchive, ImplicitArchive, MotorKind,
    NewmarkArchive, ProjectedExplicitArchive, Simulation, SystemArchive,
};
use crate::chrono_archive::{LumpedArchive, LumpedPsorArchive, ProjectedSweepArchive};
use crate::constrained_hht::{AdaptiveHht, ImplicitMethod, ImplicitSettings, NewmarkSettings};
use crate::solver::{AdmmSteps, Apgd, Bb, ProjectedSweep};
use crate::timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper};
use std::cell::RefCell;

mod library;

struct Loaded {
    archive: SystemArchive,
    simulation: Option<Simulation>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

fn load(parse: fn(&str) -> Option<SystemArchive>) -> Option<usize> {
    let archive = INPUT.with_borrow(|bytes| {
        if bytes.len() > 4 * 1024 * 1024 {
            return None;
        }
        parse(std::str::from_utf8(bytes).ok()?)
    })?;
    let n = archive.body_ids().len();
    let m = archive.motor_count();
    let size = 2usize.checked_add(n)?.checked_add(m.checked_mul(4)?)?;
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.try_reserve_exact(size).ok()?;
        data.extend([n as f64, m as f64]);
        data.extend(archive.body_ids().iter().copied().map(f64::from));
        for i in 0..m {
            data.extend(archive.motor_ids(i)?.map(f64::from));
        }
        Some(())
    })?;
    LOADED.with(|slot| {
        slot.replace(Some(Loaded {
            archive,
            simulation: None,
        }))
    });
    Some(size)
}

/// Read UTF-8 from INPUT. Return body and motor counts, body IDs, then
/// (motor ID, body 1 ID, body 2 ID, function ID) per motor.
#[no_mangle]
pub extern "C" fn chrono_archive_read() -> usize {
    load(SystemArchive::parse).unwrap_or(0)
}

/// Load a running system with motor history. Output matches chrono_archive_read.
#[no_mangle]
pub extern "C" fn chrono_archive_read_checkpoint() -> usize {
    load(SystemArchive::from_checkpoint).unwrap_or(0)
}

/// Command kind by link index. Preserve the four-ID archive record layout.
#[no_mangle]
pub extern "C" fn chrono_archive_motor_kind(index: usize) -> i32 {
    match LOADED.with_borrow(|slot| slot.as_ref()?.archive.motor_kind(index)) {
        Some(MotorKind::Speed) => 0,
        Some(MotorKind::Angle) => 1,
        Some(MotorKind::Torque) => 2,
        None => -1,
    }
}

pub(super) fn write_json(json: Option<String>) -> usize {
    let Some(json) = json else { return 0 };
    let len = json.len();
    INPUT.with(|slot| slot.replace(json.into_bytes()));
    len
}

/// Write the class of a body, as `ChBody` or `ChBodyEasySphere`, and return its length, or 0 for an unknown body.
#[no_mangle]
pub extern "C" fn chrono_archive_body_class(index: usize) -> usize {
    write_json(LOADED.with_borrow(|slot| {
        let mut classes = slot.as_ref()?.archive.body_classes();
        classes.nth(index).map(String::from)
    }))
}

/// Serialize the loaded document, independently of the simulation clock.
#[no_mangle]
pub extern "C" fn chrono_archive_json() -> usize {
    write_json(LOADED.with_borrow(|slot| slot.as_ref()?.archive.to_json()))
}

/// Save the last accepted simulation state, requiring a successful step
/// since the most recent load, reset or edit.
#[no_mangle]
pub extern "C" fn chrono_archive_checkpoint_json() -> usize {
    write_json(LOADED.with_borrow(|slot| slot.as_ref()?.simulation.as_ref()?.checkpoint_json()))
}

#[no_mangle]
pub extern "C" fn chrono_archive_sample(id: u32, time: f64) -> usize {
    if !time.is_finite() {
        return 0;
    }
    let Some(sample) = LOADED.with_borrow(|slot| slot.as_ref()?.archive.sample(id, time)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(sample);
    });
    sample.len()
}

fn edit(change: impl FnOnce(&mut SystemArchive) -> bool) -> bool {
    LOADED.with_borrow_mut(|slot| {
        let Some(loaded) = slot else { return false };
        if !change(&mut loaded.archive) {
            return false;
        }
        loaded.simulation = None;
        true
    })
}

/// Return signed tag, ASCII class length and total bytes in DATA. INPUT
/// contains the ASCII class tag immediately followed by the UTF-8 item name.
#[no_mangle]
pub extern "C" fn chrono_archive_item(id: u32) -> usize {
    LOADED
        .with_borrow(|slot| {
            let item = slot.as_ref()?.archive.item(id)?;
            let class = item.class.name;
            let len = write_json(Some(format!("{class}{}", item.name)));
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend([f64::from(item.tag), class.len() as f64, len as f64]);
            });
            Some(3)
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_set_tag(id: u32, tag: i32) -> bool {
    edit(|archive| archive.set_tag(id, tag))
}

#[no_mangle]
pub extern "C" fn chrono_archive_set_constant(id: u32, value: f64) -> bool {
    edit(|archive| archive.set_constant(id, value))
}

/// DATA contains the complete replacement, constant term first.
#[no_mangle]
pub extern "C" fn chrono_archive_set_polynomial(id: u32) -> bool {
    DATA.with_borrow(|values| edit(|archive| archive.set_polynomial(id, values)))
}

#[no_mangle]
pub extern "C" fn chrono_archive_set_height(id: u32, height: f64) -> bool {
    edit(|archive| archive.set_height(id, height))
}

#[no_mangle]
pub extern "C" fn chrono_archive_reference_frame(index: usize, local: bool) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            let sim = slot.as_mut()?.simulation()?;
            let frame = if local {
                sim.bodies().get(index)?.reference_to_com.into()
            } else {
                sim.reference_frame(index)?
            };
            Some(super::assembly::write_frame(frame, !local))
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_smc() -> usize {
    LOADED.with_borrow(|slot| {
        super::assembly::write_smc(slot.as_ref().and_then(|loaded| loaded.archive.smc()))
    })
}

#[no_mangle]
pub extern "C" fn chrono_archive_reset() -> bool {
    LOADED.with_borrow_mut(|slot| {
        let Some(loaded) = slot else { return false };
        loaded.simulation = None;
        true
    })
}

// Keep the existing motor-only wire format. Passive mates have no command
// function or motor torque and are reported separately in archive order.
#[no_mangle]
pub extern "C" fn chrono_archive_hinges() -> usize {
    attachments(SystemArchive::hinge_count, SystemArchive::hinge_ids)
}

#[no_mangle]
pub extern "C" fn chrono_archive_sliders() -> usize {
    attachments(SystemArchive::slider_count, SystemArchive::slider_ids)
}

#[no_mangle]
pub extern "C" fn chrono_archive_slider_reaction(i: usize) -> usize {
    wrench(|sim| sim.slider_reaction(i))
}

#[no_mangle]
pub extern "C" fn chrono_archive_slider_markers(i: usize) -> usize {
    marker_pair(|archive| archive.slider_marker_ids(i))
}

#[no_mangle]
pub extern "C" fn chrono_archive_spherical_joints() -> usize {
    attachments(SystemArchive::spherical_count, SystemArchive::spherical_ids)
}

#[no_mangle]
pub extern "C" fn chrono_archive_spherical_reaction(i: usize) -> usize {
    wrench(|sim| sim.spherical_reaction(i))
}

#[no_mangle]
pub extern "C" fn chrono_archive_spherical_markers(i: usize) -> usize {
    marker_pair(|archive| archive.spherical_marker_ids(i))
}

#[no_mangle]
pub extern "C" fn chrono_archive_hinge_markers(i: usize) -> usize {
    marker_pair(|archive| {
        (i < archive.hinge_count()).then(|| archive.hinge_marker_ids(i).unwrap_or([0, 0]))
    })
}

fn marker_pair(read: impl FnOnce(&SystemArchive) -> Option<[u32; 2]>) -> usize {
    LOADED
        .with_borrow(|slot| {
            let ids = read(&slot.as_ref()?.archive)?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend(ids.map(f64::from));
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_springs() -> usize {
    attachments(SystemArchive::spring_count, SystemArchive::spring_ids)
}

#[no_mangle]
pub extern "C" fn chrono_archive_markers() -> usize {
    attachments(SystemArchive::marker_count, SystemArchive::marker_ids)
}

#[no_mangle]
pub extern "C" fn chrono_archive_marker_frame(index: usize, local: bool) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            let (relative, world) = slot.as_mut()?.simulation()?.marker_frame(index)?;
            Some(super::assembly::write_frame(
                if local { relative } else { world },
                true,
            ))
        })
        .unwrap_or(0)
}

fn attachments<const N: usize>(
    count: fn(&SystemArchive) -> usize,
    ids: fn(&SystemArchive, usize) -> Option<[u32; N]>,
) -> usize {
    LOADED
        .with_borrow(|slot| {
            DATA.with_borrow_mut(|data| {
                let archive = &slot.as_ref()?.archive;
                let n = count(archive);
                data.clear();
                data.try_reserve_exact(1 + N * n).ok()?;
                data.push(n as f64);
                for i in 0..n {
                    data.extend(ids(archive, i)?.map(f64::from));
                }
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_torque_motor_state(i: usize) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            let state = slot.as_mut()?.simulation()?.torque_motor_state(i)?;
            let f = state.reaction.force;
            let t = state.reaction.torque;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend([
                    state.angle,
                    state.speed,
                    state.torque,
                    f.x,
                    f.y,
                    f.z,
                    t.x,
                    t.y,
                    t.z,
                ]);
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_linear_springs() -> usize {
    attachments(
        SystemArchive::linear_spring_count,
        SystemArchive::linear_spring_ids,
    )
}

#[no_mangle]
pub extern "C" fn chrono_archive_linear_spring_state(i: usize) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            let state = slot.as_mut()?.simulation()?.linear_spring_state(i)?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend([state.length, state.deformation, state.speed, state.force]);
                for p in state.points {
                    data.extend([p.x, p.y, p.z]);
                }
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_spring_state(i: usize) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            let state = slot.as_mut()?.simulation()?.spring_state(i)?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend([state.angle, state.deformation, state.speed, state.torque]);
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_hinge_reaction(i: usize) -> usize {
    wrench(|sim| sim.hinge_reaction(i))
}

#[no_mangle]
pub extern "C" fn chrono_archive_applied_load(i: usize) -> usize {
    wrench(|sim| sim.applied_load(i))
}

fn wrench(
    read: impl FnOnce(&crate::chrono_archive::Simulation) -> Option<crate::math::Wrench>,
) -> usize {
    LOADED
        .with_borrow_mut(|slot| {
            DATA.with_borrow_mut(|data| {
                let loaded = slot.as_mut()?;
                let sim = loaded.simulation()?;
                let wrench = read(sim)?;
                let f = wrench.force;
                let t = wrench.torque;
                data.clear();
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

impl Loaded {
    fn simulation(&mut self) -> Option<&mut Simulation> {
        if self.simulation.is_none() {
            self.simulation = Some(self.archive.simulation()?);
        }
        self.simulation.as_mut()
    }
}

// Reserve the entire state before advancing time. Body rows are XYZ, WXYZ,
// world linear velocity, world angular velocity. Motor torques follow.
fn state(loaded: &mut Loaded, dt: Option<(f64, bool)>, data: &mut Vec<f64>) -> Option<usize> {
    let n = loaded.archive.body_ids().len();
    let m = loaded.archive.motor_count();
    let size = 1usize.checked_add(n.checked_mul(13)?)?.checked_add(m)?;
    data.clear();
    data.try_reserve_exact(size).ok()?;
    let sim = loaded.simulation()?;
    if sim.bodies().len() != n {
        return None;
    }
    if let Some((dt, legacy_pjacobi)) = dt {
        if legacy_pjacobi {
            sim.step_legacy_pjacobi(dt)?;
        } else {
            sim.step(dt)?;
        }
    }
    data.push(sim.time());
    for body in sim.bodies() {
        let p = body.position;
        let q = body.orientation;
        let v = body.velocity;
        let w = body.angular_velocity;
        data.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    for i in 0..m {
        data.push(sim.torque(i)?);
    }
    Some(size)
}

fn run(dt: Option<(f64, bool)>) -> usize {
    LOADED
        .with_borrow_mut(|slot| DATA.with_borrow_mut(|data| state(slot.as_mut()?, dt, data)))
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn chrono_archive_state() -> usize {
    run(None)
}

#[no_mangle]
pub extern "C" fn chrono_archive_step(dt: f64) -> usize {
    if dt.is_finite() && dt > 0. {
        run(Some((dt, false)))
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn chrono_archive_step_legacy_pjacobi(dt: f64) -> usize {
    if dt.is_finite() && dt > 0. {
        run(Some((dt, true)))
    } else {
        0
    }
}

thread_local! {
    static SEQUENCE:RefCell<Option<crate::chrono_archive::SequenceArchive>> = const { RefCell::new(None) };
}

/// Read a standalone sequence, returning start, end and segment function IDs.
#[no_mangle]
pub extern "C" fn sequence_archive_read() -> usize {
    let seq = INPUT.with_borrow(|bytes| {
        if bytes.len() > 4 * 1024 * 1024 {
            return None;
        }
        crate::chrono_archive::SequenceArchive::from_json(std::str::from_utf8(bytes).ok()?)
    });
    let Some(seq) = seq else { return 0 };
    let count = DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([seq.start(), seq.end()]);
        data.extend(seq.function_ids().iter().copied().map(f64::from));
        data.len()
    });
    SEQUENCE.with(|s| s.replace(Some(seq)));
    count
}

/// Return editable ramp IDs, including nested operands. Zero is valid.
#[no_mangle]
pub extern "C" fn sequence_archive_ramps() -> usize {
    SEQUENCE.with_borrow(|slot| {
        let Some(seq) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(seq.ramp_ids().map(f64::from));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sequence_archive_write() -> usize {
    write_json(SEQUENCE.with_borrow(|s| s.as_ref()?.to_json()))
}

#[no_mangle]
pub extern "C" fn sequence_archive_slope(id: u32, slope: f64) -> bool {
    SEQUENCE.with_borrow_mut(|s| s.as_mut().is_some_and(|s| s.set_ramp_slope(id, slope)))
}

#[no_mangle]
pub extern "C" fn sequence_archive_setup() -> bool {
    SEQUENCE.with_borrow_mut(|s| s.as_mut().is_some_and(|s| s.setup()))
}

#[no_mangle]
pub extern "C" fn sequence_archive_sample(x: f64) -> usize {
    let Some(sample) = SEQUENCE.with_borrow(|s| s.as_ref()?.sample(x)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(sample);
    });
    sample.len()
}

#[no_mangle]
pub extern "C" fn sequence_archive_weight(x: f64) -> f64 {
    SEQUENCE
        .with_borrow(|s| s.as_ref()?.weight(x))
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn sequence_archive_duration(index: usize, duration: f64) -> bool {
    SEQUENCE.with_borrow_mut(|s| s.as_mut().is_some_and(|s| s.set_duration(index, duration)))
}

#[no_mangle]
pub extern "C" fn sequence_archive_times() -> usize {
    SEQUENCE.with_borrow(|s| {
        let Some(seq) = s else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(seq.event_times());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sequence_archive_axes() -> usize {
    SEQUENCE.with_borrow(|s| {
        let Some(seq) = s else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(seq.axes().iter().flat_map(|a| [a.x, a.y, a.z]));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sequence_archive_rotations(t: f64) -> usize {
    let Some(samples) = SEQUENCE.with_borrow(|s| s.as_ref()?.rotations(t)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for sample in samples {
            let q = sample.rotation;
            let v = sample.angular_velocity;
            let a = sample.angular_acceleration;
            data.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
        }
        data.len()
    })
}

/// Insert a reference to an existing function. Flags select C0, C1, C2.
#[no_mangle]
pub extern "C" fn sequence_archive_insert(
    index: usize,
    id: u32,
    duration: f64,
    weight: f64,
    flags: u32,
) -> bool {
    flags < 8
        && SEQUENCE.with_borrow_mut(|s| {
            s.as_mut().is_some_and(|s| {
                s.insert_shared(
                    index,
                    id,
                    duration,
                    weight,
                    [1, 2, 4].map(|bit| flags & bit != 0),
                )
            })
        })
}

#[no_mangle]
pub extern "C" fn sequence_archive_remove(index: usize) -> bool {
    SEQUENCE.with_borrow_mut(|s| s.as_mut().is_some_and(|s| s.remove(index)))
}

#[no_mangle]
pub extern "C" fn sequence_archive_ids() -> usize {
    SEQUENCE.with_borrow(|slot| {
        let Some(seq) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(seq.function_ids().iter().copied().map(f64::from));
            data.len()
        })
    })
}

/// Function IDs for the X, Y and Z scalar channels of each XYZ command.
#[no_mangle]
pub extern "C" fn sequence_archive_position_ids() -> usize {
    SEQUENCE.with_borrow(|slot| {
        let Some(seq) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(
                seq.position_ids()
                    .as_flattened()
                    .iter()
                    .copied()
                    .map(f64::from),
            );
            data.len()
        })
    })
}

/// Each output record contains three XYZ vectors, position then both rates.
#[no_mangle]
pub extern "C" fn sequence_archive_positions(t: f64) -> usize {
    let Some(samples) = SEQUENCE.with_borrow(|slot| slot.as_ref()?.positions(t)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for sample in samples {
            for v in [sample.position, sample.velocity, sample.acceleration] {
                data.extend([v.x, v.y, v.z]);
            }
        }
        data.len()
    })
}

// For a standalone math value the record width identifies its type. Keep
// quaternion derivatives distinct from the derived angular rates.
fn emit_math_archive(archive: crate::chrono_archive::MathArchive) -> i32 {
    use crate::{
        chrono_archive::MathValue,
        math::{Quat, Vec3},
    };
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let wxyz = |q: Quat| [q.w, q.x, q.y, q.z];
    let len = write_json(Some(archive.name().to_owned()));
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(len as f64);
        match archive.value() {
            MathValue::Vector2(v) => out.extend([v.x, v.y]),
            MathValue::Vector(v) => out.extend(xyz(v)),
            MathValue::Quaternion(q) => out.extend(wxyz(q)),
            MathValue::Coordsys(c) => {
                // Include the class version to distinguish a raw pose from Frame.
                out.push(0.);
                out.extend(xyz(c.position));
                out.extend(wxyz(c.rotation));
            }
            MathValue::Frame(f) => {
                out.extend(xyz(f.position));
                out.extend(wxyz(f.rotation));
            }
            MathValue::MovingFrame {
                position,
                velocity,
                acceleration,
                rotation,
            } => {
                out.extend(xyz(position));
                out.extend(wxyz(rotation.rotation()));
                out.extend(xyz(velocity));
                out.extend(wxyz(rotation.dt()));
                out.extend(xyz(acceleration));
                out.extend(wxyz(rotation.dt2()));
                for (omega, alpha) in [rotation.parent(), rotation.local()] {
                    out.extend(xyz(omega));
                    out.extend(xyz(alpha));
                }
            }
        }
        out.len() as i32
    })
}

/// Read a UTF-8 document from INPUT. Return the UTF-8 name in INPUT and
/// its byte length followed by 2, 3, 4, 7, 8 or 33 doubles in DATA.
/// ChCoordsys uses a version zero followed by its seven unnormalized components.
#[no_mangle]
pub extern "C" fn math_archive_read() -> i32 {
    INPUT
        .with_borrow(|bytes| {
            crate::chrono_archive::MathArchive::parse(std::str::from_utf8(bytes).ok()?)
        })
        .map_or(-1, emit_math_archive)
}

fn math_value(data: &[f64]) -> Option<crate::chrono_archive::MathValue> {
    use crate::{
        chrono_archive::MathValue,
        kinematics::MovingFrame,
        math::{Frame, Quat, Vec3},
        quaternion_rate::QuaternionRate,
    };
    let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
    let q = |i: usize| Quat::new(data[i], data[i + 1], data[i + 2], data[i + 3]);
    let frame = || Frame {
        position: v(0),
        rotation: q(3),
    };
    Some(match data.len() {
        2 => MathValue::Vector2(crate::math::Vec2::new(data[0], data[1])),
        3 => MathValue::Vector(v(0)),
        4 => MathValue::Quaternion(q(0)),
        7 => MathValue::Frame(frame()),
        8 if data[0] == 0. => MathValue::Coordsys(crate::math::Coordsys::new(v(1), q(4))),
        19 => MathValue::from_motion(MovingFrame {
            frame: frame(),
            velocity: v(7),
            angular_velocity: v(10),
            acceleration: v(13),
            angular_acceleration: v(16),
        })?,
        21 => MathValue::MovingFrame {
            position: v(0),
            velocity: v(7),
            acceleration: v(14),
            rotation: QuaternionRate::from_derivatives(q(3), q(10), q(17))?,
        },
        _ => return None,
    })
}

/// Read the name in INPUT and one vector, quaternion, pose, or motion in
/// DATA. A motion uses 21 components with both quaternion derivatives, or
/// 19 with parent angular velocity and acceleration. Return JSON in INPUT.
#[no_mangle]
pub extern "C" fn math_archive_write() -> usize {
    let json = INPUT.with_borrow(|bytes| {
        let name = std::str::from_utf8(bytes).ok()?;
        let value = DATA.with_borrow(|data| math_value(data))?;
        crate::chrono_archive::MathArchive::new(name, value)?.to_json()
    });
    write_json(json)
}

/// Standalone UTF-8 ChSolverADMM record to 17 settings. Zero ID means by value.
/// Reading solver settings leaves any loaded system and simulation unchanged.
#[no_mangle]
pub extern "C" fn admm_archive_read() -> usize {
    let Some(a) =
        INPUT.with_borrow(|bytes| AdmmArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            f64::from(a.verbose),
            f64::from(a.warm_start),
            a.tolerance,
            a.omega,
            a.sharpness_lambda,
            a.max_iterations as f64,
            f64::from(a.precondition),
            a.rho,
            a.rho_bilaterals,
            a.sigma,
            a.primal_tolerance,
            a.dual_tolerance,
            f64::from(a.steps.policy as u8),
            a.steps.each as f64,
            a.steps.threshold,
            a.steps.max_factor,
        ]);
        data.len()
    })
}

pub(super) fn settings_words<const N: usize>(bytes: &[u8]) -> Option<[f64; N]> {
    let (words, tail) = bytes.as_chunks::<8>();
    let words: &[[u8; 8]; N] = words.try_into().ok()?;
    tail.is_empty().then(|| words.map(f64::from_le_bytes))
}

pub(super) fn flag(x: f64) -> Option<bool> {
    match x {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn admm_settings(bytes: &[u8]) -> Option<AdmmArchive> {
    let v = settings_words::<17>(bytes)?;
    let id = index(v[0])? as u32;
    Some(AdmmArchive {
        object_id: (id != 0).then_some(id),
        verbose: flag(v[1])?,
        warm_start: flag(v[2])?,
        tolerance: v[3],
        omega: v[4],
        sharpness_lambda: v[5],
        max_iterations: index(v[6])?,
        precondition: flag(v[7])?,
        rho: v[8],
        rho_bilaterals: v[9],
        sigma: v[10],
        primal_tolerance: v[11],
        dual_tolerance: v[12],
        steps: AdmmSteps {
            policy: admm_policy(index(v[13])? as u32)?,
            each: index(v[14])?,
            threshold: v[15],
            max_factor: v[16],
        },
    })
}

/// Write the settings from admm_archive_read as little-endian doubles in INPUT.
/// On success INPUT becomes the exported UTF-8 archive.
#[no_mangle]
pub extern "C" fn admm_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| admm_settings(bytes)?.to_json()))
}

/// Standalone UTF-8 ChSolverBB record to 10 settings. The first eight fields
/// have the same layout as admm_archive_read, followed by the Armijo controls.
#[no_mangle]
pub extern "C" fn bb_archive_read() -> usize {
    let Some(a) = INPUT.with_borrow(|bytes| BbArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            f64::from(a.verbose),
            f64::from(a.solver.warm_start),
            a.solver.tolerance,
            a.omega,
            a.sharpness_lambda,
            a.solver.max_iterations as f64,
            f64::from(a.solver.precondition),
            a.armijo_window as f64,
            a.armijo_backtrace as f64,
        ]);
        data.len()
    })
}

fn bb_settings(bytes: &[u8]) -> Option<BbArchive> {
    let v = settings_words::<10>(bytes)?;
    let id = index(v[0])? as u32;
    Some(BbArchive {
        object_id: (id != 0).then_some(id),
        verbose: flag(v[1])?,
        omega: v[4],
        sharpness_lambda: v[5],
        solver: Bb {
            warm_start: flag(v[2])?,
            tolerance: v[3],
            max_iterations: index(v[6])?,
            precondition: flag(v[7])?,
        },
        armijo_window: index(v[8])?,
        armijo_backtrace: index(v[9])?,
    })
}

/// Convert bb_archive_read's ten little-endian doubles into UTF-8 JSON in INPUT.
#[no_mangle]
pub extern "C" fn bb_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| bb_settings(bytes)?.to_json()))
}

/// Format the same component layouts as math_archive_write, except moving
/// frames. The returned UTF-8 in INPUT has no trailing newline.
#[no_mangle]
pub extern "C" fn math_format(precision: usize) -> usize {
    use crate::chrono_archive::MathValue;
    if precision > 1075 {
        return 0;
    }
    let text = DATA.with_borrow(|data| {
        if data.iter().any(|v| !v.is_finite()) {
            return None;
        }
        Some(match math_value(data)? {
            MathValue::Vector2(v) => format!("{v:.precision$}"),
            MathValue::Vector(v) => format!("{v:.precision$}"),
            MathValue::Quaternion(q) => format!("{q:.precision$}"),
            MathValue::Coordsys(c) => format!("{c:.precision$}"),
            MathValue::Frame(f) => format!("{f:.precision$}"),
            MathValue::MovingFrame { .. } => return None,
        })
    });
    write_json(text)
}

/// ChSolverAPGD inherits the first seven settings of admm_archive_read.
#[no_mangle]
pub extern "C" fn apgd_archive_read() -> usize {
    let Some(a) =
        INPUT.with_borrow(|bytes| ApgdArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            f64::from(a.verbose),
            f64::from(a.solver.warm_start),
            a.solver.tolerance,
            a.omega,
            a.sharpness_lambda,
            a.solver.max_iterations as f64,
        ]);
        data.len()
    })
}

/// Convert apgd_archive_read's seven little-endian doubles into UTF-8 JSON.
#[no_mangle]
pub extern "C" fn apgd_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let v = settings_words::<7>(bytes)?;
        let id = index(v[0])? as u32;
        ApgdArchive {
            object_id: (id != 0).then_some(id),
            verbose: flag(v[1])?,
            omega: v[4],
            sharpness_lambda: v[5],
            solver: Apgd {
                warm_start: flag(v[2])?,
                tolerance: v[3],
                max_iterations: index(v[6])?,
            },
        }
        .to_json()
    }))
}

/// UTF-8 JSON catalog in INPUT. All tag names are fixed ASCII identifiers.
#[no_mangle]
pub extern "C" fn archive_classes() -> usize {
    use std::fmt::Write;
    let mut text = String::from("[");
    for c in crate::chrono_archive::ARCHIVE_CLASSES {
        if text.len() > 1 {
            text.push(',');
        }
        write!(text, concat!(
            r#"{{"name":"{}","version":{},"polymorphic":{},"defaultConstructible":{},"isAbstract":{},"#,
            r#""archiveInConstructor":{},"archiveIn":{},"archiveOutConstructor":{},"archiveOut":{},"#,
            r#""getTag":{},"setTag":{},"archiveContainerName":{}}}"#
        ), c.name, c.version, c.polymorphic, c.default_constructible, c.is_abstract,
            c.archive_in_constructor, c.archive_in, c.archive_out_constructor, c.archive_out,
            c.get_tag, c.set_tag, c.archive_container_name).unwrap();
    }
    text.push(']');
    write_json(Some(text))
}

/// One-based index for a tag in INPUT, zero if unknown. Version -1 matches any.
#[no_mangle]
pub extern "C" fn archive_class_index(version: i32) -> usize {
    use crate::chrono_archive::{archive_class, ARCHIVE_CLASSES};
    if version < -1 {
        return 0;
    }
    INPUT
        .with_borrow(|bytes| {
            let name = std::str::from_utf8(bytes).ok()?;
            let class = archive_class(name, u32::try_from(version).ok())?;
            Some(ARCHIVE_CLASSES.iter().position(|c| c == class)? + 1)
        })
        .unwrap_or(0)
}

/// Class index (zero-based), definition count and reference count in DATA.
#[no_mangle]
pub extern "C" fn archive_inspect() -> usize {
    use crate::chrono_archive::{inspect_archive, ARCHIVE_CLASSES};
    INPUT
        .with_borrow(|bytes| {
            let usage = inspect_archive(std::str::from_utf8(bytes).ok()?)?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                for entry in usage {
                    let i = ARCHIVE_CLASSES.iter().position(|c| c == entry.class)?;
                    data.extend([i as f64, entry.definitions as f64, entry.references as f64]);
                }
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

// Projected sweeps inherit the same seven JSON settings as APGD.
fn read_sweep<const SEQUENTIAL: bool>(
    decode: impl FnOnce(&str) -> Option<ProjectedSweepArchive<SEQUENTIAL>>,
) -> usize {
    let Some(a) = INPUT.with_borrow(|bytes| decode(std::str::from_utf8(bytes).ok()?)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            f64::from(a.verbose),
            f64::from(a.solver.warm_start),
            a.solver.tolerance,
            a.solver.omega,
            a.solver.sharpness,
            a.solver.max_iterations as f64,
        ]);
        data.len()
    })
}

fn write_sweep<const SEQUENTIAL: bool>(
    encode: impl FnOnce(&ProjectedSweepArchive<SEQUENTIAL>) -> Option<String>,
) -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let v = settings_words::<7>(bytes)?;
        let id = index(v[0])? as u32;
        encode(&ProjectedSweepArchive::<SEQUENTIAL> {
            object_id: (id != 0).then_some(id),
            verbose: flag(v[1])?,
            solver: ProjectedSweep {
                warm_start: flag(v[2])?,
                tolerance: v[3],
                omega: v[4],
                sharpness: v[5],
                max_iterations: index(v[6])?,
            },
        })
    }))
}

#[no_mangle]
pub extern "C" fn pjacobi_archive_read() -> usize {
    read_sweep(ProjectedSweepArchive::<false>::from_json)
}

#[no_mangle]
pub extern "C" fn pjacobi_archive_write() -> usize {
    write_sweep(ProjectedSweepArchive::<false>::to_json)
}

#[no_mangle]
pub extern "C" fn psor_archive_read() -> usize {
    read_sweep(ProjectedSweepArchive::<true>::from_json)
}

#[no_mangle]
pub extern "C" fn psor_archive_write() -> usize {
    write_sweep(ProjectedSweepArchive::<true>::to_json)
}

/// ChSolverLumped only stores object identity and verbosity.
#[no_mangle]
pub extern "C" fn lumped_archive_read() -> usize {
    let Some(a) =
        INPUT.with_borrow(|bytes| LumpedArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([f64::from(a.object_id.unwrap_or(0)), f64::from(a.verbose)]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn lumped_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let v = settings_words::<2>(bytes)?;
        let id = index(v[0])? as u32;
        LumpedArchive {
            object_id: (id != 0).then_some(id),
            verbose: flag(v[1])?,
        }
        .to_json()
    }))
}

#[no_mangle]
pub extern "C" fn lumped_psor_archive_read() -> usize {
    read_sweep(|text| {
        let a = LumpedPsorArchive::from_json(text)?;
        Some(ProjectedSweepArchive {
            object_id: a.object_id,
            verbose: a.verbose,
            solver: a.options,
        })
    })
}

#[no_mangle]
pub extern "C" fn lumped_psor_archive_write() -> usize {
    write_sweep(|a| {
        LumpedPsorArchive {
            object_id: a.object_id,
            verbose: a.verbose,
            options: a.solver,
        }
        .to_json()
    })
}

/// ChTimestepperHHT::SetAlpha clamps finite inputs and derives beta and gamma.
#[no_mangle]
pub extern "C" fn hht_parameters(alpha: f64) -> usize {
    let mut settings = AdaptiveHht::default();
    if settings.set_alpha(alpha).is_err() {
        return 0;
    }
    let (beta, gamma) = settings.coefficients();
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([settings.alpha, beta, gamma]);
        data.len()
    })
}

/// Standalone ChTimestepperHHT. Object id, alpha, beta, gamma, iteration
/// limit, relative tolerance and the two absolute tolerances.
#[no_mangle]
pub extern "C" fn hht_archive_read() -> usize {
    let Some(a) =
        INPUT.with_borrow(|bytes| HhtArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    let (beta, gamma) = a.settings.coefficients();
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            a.settings.alpha,
            beta,
            gamma,
            a.settings.max_iterations as f64,
            a.relative_tolerance,
            a.settings.state_tolerance,
            a.settings.multiplier_tolerance,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn hht_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let v = settings_words::<8>(bytes)?;
        let id = index(v[0])? as u32;
        let settings = AdaptiveHht {
            alpha: v[1],
            max_iterations: index(v[4])?,
            state_tolerance: v[6],
            multiplier_tolerance: v[7],
        };
        if settings.coefficients() != (v[2], v[3]) {
            return None;
        }
        HhtArchive {
            object_id: (id != 0).then_some(id),
            settings,
            relative_tolerance: v[5],
        }
        .to_json()
    }))
}
// The caller supplies the root names in ChArchiveInJSON extraction order.
// DATA contains a table of motions followed by one slot list per name.
// Zero means null. All other slot values index the table starting at one.
#[no_mangle]
pub extern "C" fn frame_archive_read() -> usize {
    use crate::chrono_archive::{FrameArchive, MathValue};
    let Some(archive) = INPUT.with_borrow(|bytes| {
        let (names, json) = std::str::from_utf8(bytes).ok()?.rsplit_once('\0')?;
        let names: Vec<_> = names.split('\0').take(257).collect();
        FrameArchive::parse(json, &names)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(archive.frames.len() as f64);
        for frame in archive.frames {
            let MathValue::MovingFrame {
                position,
                velocity,
                acceleration,
                rotation,
            } = frame
            else {
                return 0;
            };
            for (v, q) in [
                (position, rotation.rotation()),
                (velocity, rotation.dt()),
                (acceleration, rotation.dt2()),
            ] {
                out.extend([v.x, v.y, v.z, q.w, q.x, q.y, q.z]);
            }
        }
        for group in archive.groups {
            out.push(group.slots.len() as f64);
            out.extend(
                group
                    .slots
                    .into_iter()
                    .map(|slot| slot.map_or(0., |i| (i + 1) as f64)),
            );
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn frame_archive_write() -> usize {
    use crate::chrono_archive::{FrameArchive, FrameGroup};
    let json = INPUT.with_borrow(|bytes| {
        DATA.with_borrow(|data| {
            let mut data = data.as_slice();
            fn take<'a>(data: &mut &'a [f64]) -> Option<&'a [f64]> {
                let (&n, rest) = data.split_first()?;
                let (head, tail) = rest.split_at_checked(index(n)?)?;
                *data = tail;
                Some(head)
            }
            let (&n, rest) = data.split_first()?;
            data = rest;
            let n = index(n)?;
            (n <= 65536).then_some(())?;
            let mut frames = Vec::with_capacity(n);
            for _ in 0..n {
                let fields = take(&mut data)?;
                matches!(fields.len(), 19 | 21).then_some(())?;
                frames.push(math_value(fields)?);
            }
            let mut groups = vec![];
            let mut total = 0;
            for name in std::str::from_utf8(bytes).ok()?.split('\0') {
                let slots = take(&mut data)?;
                total += slots.len();
                (total <= 65536 && groups.len() < 256 && name.len() <= 1024).then_some(())?;
                let slots = slots
                    .iter()
                    .map(|&v| Some(index(v)?.checked_sub(1)))
                    .collect::<Option<Vec<_>>>()?;
                groups.push(FrameGroup {
                    name: name.into(),
                    slots,
                });
            }
            data.is_empty().then_some(())?;
            FrameArchive { frames, groups }.to_json()
        })
    });
    write_json(json)
}

#[no_mangle]
pub extern "C" fn newmark_parameters(gamma: f64, beta: f64) -> usize {
    let mut settings = NewmarkSettings::default();
    if settings.set_gamma_beta(gamma, beta).is_err() {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([settings.gamma, settings.beta]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn newmark_archive_read() -> usize {
    let Some(archive) =
        INPUT.with_borrow(|bytes| NewmarkArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    let s = archive.settings;
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(archive.object_id.unwrap_or(0)),
            s.gamma,
            s.beta,
            s.max_iterations as f64,
            s.relative_tolerance,
            s.state_tolerance,
            s.multiplier_tolerance,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn newmark_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let [id, gamma, beta, max, relative_tolerance, state_tolerance, multiplier_tolerance] =
            settings_words::<7>(bytes)?;
        let id = index(id)? as u32;
        NewmarkArchive {
            object_id: (id != 0).then_some(id),
            settings: NewmarkSettings {
                gamma,
                beta,
                max_iterations: index(max)?,
                relative_tolerance,
                state_tolerance,
                multiplier_tolerance,
                ..Default::default()
            },
        }
        .to_json()
    }))
}

// Keep configuration documents separate from the motor simulation state.
use crate::chrono_archive::{SystemSettingsArchive, SystemSolver};

thread_local! {
    static SETTINGS: RefCell<Option<SystemSettingsArchive>> = const { RefCell::new(None) };
}

fn settings_input<T>(parse: fn(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| parse(std::str::from_utf8(bytes).ok()?))
}

#[no_mangle]
pub extern "C" fn system_settings_read() -> bool {
    let Some(archive) = settings_input(SystemSettingsArchive::from_json) else {
        return false;
    };
    SETTINGS.with_borrow_mut(|slot| *slot = Some(archive));
    true
}

#[no_mangle]
pub extern "C" fn system_settings_write() -> usize {
    write_json(SETTINGS.with_borrow(|slot| slot.as_ref()?.to_json()))
}

#[no_mangle]
pub extern "C" fn system_settings_solver() -> usize {
    write_json(SETTINGS.with_borrow(|slot| slot.as_ref()?.solver().to_json()))
}

#[no_mangle]
pub extern "C" fn system_settings_timestepper() -> usize {
    write_json(SETTINGS.with_borrow(|slot| slot.as_ref()?.timestepper()?.to_json()))
}

#[no_mangle]
pub extern "C" fn system_settings_smc() -> usize {
    SETTINGS.with_borrow(|slot| {
        super::assembly::write_smc(slot.as_ref().and_then(SystemSettingsArchive::smc))
    })
}

#[no_mangle]
pub extern "C" fn system_settings_set_smc(
    model: u32,
    properties: u32,
    one_step: u32,
    adhesion: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    radius: f64,
) -> bool {
    let Ok(Some(s)) = super::assembly::decode_smc(
        model,
        properties,
        one_step,
        adhesion,
        slip_threshold,
        impact_velocity,
        radius,
    ) else {
        return false;
    };
    SETTINGS.with_borrow_mut(|slot| slot.as_mut().is_some_and(|doc| doc.set_smc(s)))
}

#[no_mangle]
pub extern "C" fn system_settings_set_solver() -> bool {
    let Some(solver) = settings_input(SystemSolver::from_json) else {
        return false;
    };
    SETTINGS.with_borrow_mut(|slot| slot.as_mut().is_some_and(|doc| doc.set_solver(solver)))
}

#[no_mangle]
pub extern "C" fn system_settings_set_timestepper() -> bool {
    let Some(hht) = settings_input(HhtArchive::from_json) else {
        return false;
    };
    SETTINGS.with_borrow_mut(|slot| slot.as_mut().is_some_and(|doc| doc.set_timestepper(hht)))
}

#[no_mangle]
pub extern "C" fn implicit_archive_read() -> usize {
    let Some(archive) =
        INPUT.with_borrow(|bytes| ImplicitArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    let s = archive.settings;
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(archive.object_id.unwrap_or(0)),
            archive.method as usize as f64,
            s.max_iterations as f64,
            s.relative_tolerance,
            s.state_tolerance,
            s.multiplier_tolerance,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn implicit_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let [id, method, max, relative_tolerance, state_tolerance, multiplier_tolerance] =
            settings_words::<6>(bytes)?;
        let id = index(id)? as u32;
        ImplicitArchive {
            object_id: (id != 0).then_some(id),
            method: *ImplicitMethod::ALL.get(index(method)?)?,
            settings: ImplicitSettings {
                max_iterations: index(max)?,
                relative_tolerance,
                state_tolerance,
                multiplier_tolerance,
                ..Default::default()
            },
        }
        .to_json()
    }))
}

#[no_mangle]
pub extern "C" fn explicit_archive_read() -> usize {
    let Some(a) =
        INPUT.with_borrow(|bytes| ExplicitArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    let p = a.settings.penalty;
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            f64::from(a.object_id.unwrap_or(0)),
            a.settings.method as usize as f64,
            f64::from(a.penalty_id.unwrap_or(0)),
            p.map_or(0., |v| v.stiffness),
            p.map_or(0., |v| v.damping),
        ]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn explicit_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let [id, method, penalty_id, stiffness, damping] = settings_words::<5>(bytes)?;
        let id = index(id)? as u32;
        let pid = index(penalty_id)? as u32;
        if pid == 0 && (stiffness != 0. || damping != 0.) {
            return None;
        }
        ExplicitArchive {
            object_id: (id != 0).then_some(id),
            penalty_id: (pid != 0).then_some(pid),
            settings: ExplicitStepper {
                method: *ExplicitMethod::ALL.get(index(method)?)?,
                penalty: (pid != 0).then_some(ConstraintPenalty {
                    stiffness,
                    damping,
                    error: 0.,
                }),
            },
        }
        .to_json()
    }))
}

#[no_mangle]
pub extern "C" fn projected_explicit_archive_read() -> usize {
    let Some(a) = INPUT
        .with_borrow(|bytes| ProjectedExplicitArchive::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            f64::from(a.penalty_id.unwrap_or(0)),
            a.penalty.map_or(0., |v| v.stiffness),
            a.penalty.map_or(0., |v| v.damping),
        ]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn projected_explicit_archive_write() -> usize {
    write_json(INPUT.with_borrow(|bytes| {
        let [penalty_id, stiffness, damping] = settings_words::<3>(bytes)?;
        let pid = index(penalty_id)? as u32;
        if pid == 0 && (stiffness != 0. || damping != 0.) {
            return None;
        }
        ProjectedExplicitArchive {
            penalty_id: (pid != 0).then_some(pid),
            penalty: (pid != 0).then_some(ConstraintPenalty {
                stiffness,
                damping,
                error: 0.,
            }),
        }
        .to_json()
    }))
}

thread_local! {
    static CASTS: RefCell<crate::chrono_archive::CastingMap> = RefCell::new(Default::default());
}

fn cast(
    convert: impl FnOnce(&crate::chrono_archive::CastingMap) -> Result<(), ()>,
) -> Option<String> {
    CASTS.with_borrow(convert).ok().map(|()| String::from("1"))
}

/// Registry-level upcasts use tag names, never addresses from the guest.
#[no_mangle]
pub extern "C" fn archive_cast(op: u32) -> usize {
    if op == 0 {
        let text = CASTS.with_borrow(|map| {
            let mut s = String::new();
            for (a, b) in map.entries() {
                s.push_str(a);
                s.push_str(" -> ");
                s.push_str(b);
                s.push('\n');
            }
            s
        });
        return write_json(Some(text));
    }
    let result = INPUT.with_borrow(|bytes| {
        let (from, to) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
        match op {
            1 => CASTS
                .with_borrow_mut(|map| map.register(from, to))
                .map(|()| String::from("1")),
            2 => CASTS
                .with_borrow(|map| map.path(from, to))
                .map(|path| path.join("\n")),
            // Convert by the pointer type of `from` (3), of `to` (4) or of both (5).
            3 => cast(|map| map.convert_from_type(from, to, ())),
            4 => cast(|map| map.convert_to_type(from, to, ())),
            5 => cast(|map| map.convert_types(from, to, ())),
            // Register: from, its pointer type, to, its pointer type.
            6 => {
                let [from_type, to, to_type]: [&str; 3] =
                    to.split('\0').collect::<Vec<_>>().try_into().ok()?;
                CASTS
                    .with_borrow_mut(|map| map.register_types(from, from_type, to, to_type))
                    .map(|()| String::from("1"))
            }
            // The tag of the pointer type `from`.
            7 if to.is_empty() => CASTS.with_borrow(|map| map.class_name(from).map(str::to_owned)),
            _ => None,
        }
    });
    write_json(result)
}
