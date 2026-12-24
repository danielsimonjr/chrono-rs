//! Isolated ADAMS/View world import. No partial assembly on failure.
use super::geometry::{DATA, INPUT};
use crate::adams::Model;
use crate::math::{Frame, Vec3};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn pose(out: &mut Vec<f64>, frame: Frame) {
    out.extend(xyz(frame.position));
    let q = frame.rotation;
    out.extend([q.w, q.x, q.y, q.z]);
}

fn load() -> Option<usize> {
    let model = INPUT.with_borrow(|input| Model::parse(std::str::from_utf8(input).ok()?))?;
    let world = model.system()?;
    let n = model.parts.len();
    let m = model.joints.len();
    let size = 6 + 12 * n + 23 * m;
    let mut names = model.name;
    let mut out = Vec::new();
    out.try_reserve_exact(size).ok()?;
    out.extend([n as f64, m as f64, 0.]);
    out.extend(xyz(model.gravity));
    for part in model.parts {
        names.push('\n');
        names.push_str(&part.id);
        out.extend([f64::from(part.fixed), part.mass]);
        out.extend(xyz(part.inertia));
        pose(&mut out, part.com);
    }
    for joint in model.joints {
        names.push('\n');
        names.push_str(&joint.id);
        out.push(joint.kind as u8 as f64);
        out.extend(joint.parts.map(|i| i as f64));
        for frame in joint.frames {
            pose(&mut out, frame);
        }
        for axis in joint.axes() {
            out.extend(xyz(axis));
        }
    }
    out[2] = names.len() as f64;
    DATA.with(|slot| slot.replace(out));
    INPUT.with(|slot| slot.replace(names.into_bytes()));
    super::install_world(world);
    Some(size)
}

/// On success replace the world and return DATA length. INPUT becomes a
/// newline-delimited list of the model name, part IDs and joint IDs.
#[no_mangle]
pub extern "C" fn parse_adams() -> usize {
    load().unwrap_or(0)
}

/// Input: an ADAMS settings program, a line `deck` and the deck (see
/// `adams::report::run_program`). Output: the printed rows (visual shapes,
/// list lengths, lookups, PrintReport and console text), at most 8 MiB.
/// Returns the byte count, 0 for a program that prints nothing, and -1 for a
/// refused program.
#[no_mangle]
pub extern "C" fn adams_shapes() -> isize {
    let out = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        crate::adams::report::run_program(text).ok()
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
