//! One ChOutputASCII or ChOutputHDF5 database per Wasm instance. Each write reads a
//! JSON document from the input buffer; `output_finish` replaces the input buffer
//! with the file text or bytes. JSON `null` reads as NaN. A write document holds at
//! most [MAX_WRITE_BYTES] bytes and [MAX_WRITE_VALUES] JSON values, checked before it
//! is parsed, and [MAX_ITEMS] component sets, checked before they are built; the
//! other limits are those of `chrono_io::output`. The limits admit [MAX_ITEMS]
//! bodies with 17-digit numbers and [MAX_VIOLATIONS] violations in one document.
use super::geometry::INPUT;
use crate::chrono_io::output::*;
use crate::chrono_io::output_ascii::OutputAscii;
use crate::chrono_io::output_hdf5::OutputHdf5;
use crate::json::Value;
use crate::math::{Quat, Vec3};
use std::cell::RefCell;

/// Most bytes of one write document.
pub const MAX_WRITE_BYTES: usize = 8 << 20;
/// Most JSON values of one write document, counted as one more than its `,`, `:` and
/// `[` bytes. A parsed value takes 32 bytes, so the parse stays near 16 MiB.
pub const MAX_WRITE_VALUES: usize = 1 << 19;

/// One more than the number of `,`, `:` and `[` bytes: a bound of the values in a JSON
/// document, since every value but the first follows one of them.
fn value_bound(bytes: &[u8]) -> usize {
    1 + bytes
        .iter()
        .filter(|&&b| matches!(b, b',' | b':' | b'['))
        .count()
}

enum Database {
    Ascii(OutputAscii),
    Hdf5(OutputHdf5),
}

thread_local! {
    static DB: RefCell<Option<Database>> = const { RefCell::new(None) };
}

/// `format` 0 ASCII, 1 HDF5; `mode` 0 FRAMES, 1 SERIES.
#[no_mangle]
pub extern "C" fn output_init(format: u32, mode: u32, compiled_quirks: bool) -> bool {
    let mode = match mode {
        0 => OutputMode::Frames,
        1 => OutputMode::Series,
        _ => return false,
    };
    let db = match format {
        0 => Database::Ascii(OutputAscii::new(mode)),
        1 => Database::Hdf5(OutputHdf5::new(mode).compiled_quirks(compiled_quirks)),
        _ => return false,
    };
    DB.with(|slot| slot.replace(Some(db)));
    true
}

fn num(x: &Value) -> Option<f64> {
    match x {
        Value::Null => Some(f64::NAN),
        x => x.as_f64(),
    }
}

fn nums(v: Option<&Value>, n: usize) -> Option<Vec<f64>> {
    let a = v?.as_array()?;
    if a.len() != n {
        return None;
    }
    a.iter().map(num).collect()
}

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn q4(a: &[f64]) -> Quat {
    Quat::new(a[0], a[1], a[2], a[3])
}

fn kin(a: &[f64]) -> FrameState {
    FrameState {
        pos: v3(a),
        rot: q4(&a[3..]),
        lin_vel: v3(&a[7..]),
        ang_vel: v3(&a[10..]),
        lin_acc: v3(&a[13..]),
        ang_acc: v3(&a[16..]),
    }
}

fn head(v: &Value) -> Option<(i32, String)> {
    let id = i32::try_from(v.get("id")?.as_i64()?).ok()?;
    Some((id, v.get("name")?.as_str()?.to_owned()))
}

fn list<T>(set: &Value, key: &str, f: impl Fn(&Value) -> Option<T>) -> Option<Vec<T>> {
    match set.get(key) {
        None => Some(Vec::new()),
        Some(v) => v.as_array()?.iter().map(f).collect(),
    }
}

fn motor(v: &Value) -> Option<MotorState> {
    let (id, name) = head(v)?;
    let a = nums(v.get("values"), 3)?;
    Some(MotorState {
        id,
        name,
        pos: a[0],
        vel: a[1],
        load: a[2],
    })
}

fn components(set: &Value) -> Option<Components> {
    Some(Components {
        bodies: list(set, "bodies", |v| {
            let (id, name) = head(v)?;
            Some(BodyState {
                id,
                name,
                com: kin(&nums(v.get("com"), 19)?),
                reference: kin(&nums(v.get("ref"), 19)?),
            })
        })?,
        shafts: list(set, "shafts", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 4)?;
            Some(ShaftState {
                id,
                name,
                pos: a[0],
                vel: a[1],
                acc: a[2],
                load: a[3],
            })
        })?,
        joints: list(set, "joints", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 12)?;
            let violations = match v.get("violations") {
                None => Vec::new(),
                Some(x) => nums(Some(x), x.as_array()?.len())?,
            };
            Some(JointState {
                id,
                name,
                force1: v3(&a),
                torque1: v3(&a[3..]),
                force2: v3(&a[6..]),
                torque2: v3(&a[9..]),
                violations,
            })
        })?,
        couples: list(set, "couples", |v| {
            let (id, name) = head(v)?;
            let s = v.get("shafts")?.as_array()?;
            let [s1, s2] = s else { return None };
            let a = nums(v.get("values"), 5)?;
            Some(CoupleState {
                id,
                name,
                shaft1: s1.as_str()?.to_owned(),
                shaft2: s2.as_str()?.to_owned(),
                pos: a[0],
                vel: a[1],
                acc: a[2],
                reaction1: a[3],
                reaction2: a[4],
            })
        })?,
        bushings: list(set, "bushings", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 6)?;
            Some(BushingState {
                id,
                name,
                force: v3(&a),
                torque: v3(&a[3..]),
            })
        })?,
        tsdas: list(set, "tsdas", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 9)?;
            Some(TsdaState {
                id,
                name,
                point1: v3(&a),
                point2: v3(&a[3..]),
                length: a[6],
                velocity: a[7],
                force: a[8],
            })
        })?,
        rsdas: list(set, "rsdas", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 3)?;
            Some(RsdaState {
                id,
                name,
                angle: a[0],
                velocity: a[1],
                torque: a[2],
            })
        })?,
        lin_motors: list(set, "linMotors", motor)?,
        rot_motors: list(set, "rotMotors", motor)?,
        mesh_nodes: list(set, "meshNodes", |m| {
            Some(MeshNodes {
                mesh: m.get("mesh")?.as_str()?.to_owned(),
                nodes: list(m, "nodes", |n| {
                    let a = nums(n.get("values"), 6)?;
                    let rot = match n.get("rot") {
                        None => None,
                        r => {
                            let r = nums(r, 7)?;
                            Some((q4(&r), v3(&r[4..])))
                        }
                    };
                    Some(NodeState {
                        id: u32::try_from(n.get("id")?.as_i64()?).ok()?,
                        pos: v3(&a),
                        lin_vel: v3(&a[3..]),
                        rot,
                        slope: match n.get("slope") {
                            None => None,
                            s => Some(v3(&nums(s, 3)?)),
                        },
                    })
                })?,
            })
        })?,
    })
}

/// Input: `{ frame, time, sets: [components...], channels: [{ name, units, value }] }`.
/// Returns 1 when written, 0 when refused (the database is unchanged).
#[no_mangle]
pub extern "C" fn output_write() -> i32 {
    let parsed = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_WRITE_BYTES || value_bound(bytes) > MAX_WRITE_VALUES {
            return None;
        }
        let doc = Value::parse(std::str::from_utf8(bytes).ok()?)?;
        let frame = i32::try_from(doc.get("frame")?.as_i64()?).ok()?;
        let time = doc.get("time")?.as_f64()?;
        let sets = doc.get("sets")?.as_array()?;
        if sets.len() > MAX_ITEMS {
            return None;
        }
        let sets = sets.iter().map(components).collect::<Option<Vec<_>>>()?;
        let channels = list(&doc, "channels", |c| {
            Some(Channel {
                name: c.get("name")?.as_str()?.to_owned(),
                units: c.get("units")?.as_str()?.to_owned(),
                value: num(c.get("value")?)?,
            })
        })?;
        Some((frame, time, sets, channels))
    });
    let Some((frame, time, sets, channels)) = parsed else {
        return 0;
    };
    let refs: Vec<&Components> = sets.iter().collect();
    DB.with_borrow_mut(|db| {
        let ok = match db.as_mut() {
            Some(Database::Ascii(a)) => a.write(frame, time, &refs, &channels).is_ok(),
            Some(Database::Hdf5(h)) => h.write(frame, time, &refs, &channels).is_ok(),
            None => false,
        };
        i32::from(ok)
    })
}

/// Output: the file text (ASCII) or bytes (HDF5) in the input buffer. Returns the
/// length, or 0.
#[no_mangle]
pub extern "C" fn output_finish() -> usize {
    let out = DB.with_borrow(|db| match db.as_ref()? {
        Database::Ascii(a) => Some(a.finish().into_bytes()),
        Database::Hdf5(h) => h.finish().ok(),
    });
    let Some(out) = out else { return 0 };
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}
