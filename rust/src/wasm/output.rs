//! One ChOutputASCII or ChOutputHDF5 database per Wasm instance. Each write reads a
//! JSON document from the input buffer; `output_finish` replaces the input buffer
//! with the file text or bytes. JSON `null` reads as NaN. A write document holds at
//! most [MAX_WRITE_BYTES] bytes and [MAX_WRITE_VALUES] JSON values, checked before it
//! is parsed, and [MAX_ITEMS] component sets, checked before they are built; the
//! other limits are those of `chrono_io::output`. One document holds 4096 bodies or
//! 16000 FEA nodes with 17-digit numbers, or [MAX_VIOLATIONS] violations.
use super::geometry::{index, DATA, INPUT};
use crate::chrono_io::output::*;
use crate::chrono_io::output_database::OutputDatabase;
use crate::fea::elements::node::{FeaNode, NodeKind};
use crate::fea::elements::node_rot::FeaFrameNode;
use crate::json::Value;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::utils::OutputSettings;
use std::cell::RefCell;

/// Most bytes of one write document.
pub const MAX_WRITE_BYTES: usize = 8 << 20;
/// Most JSON values of one write document, counted as one more than its `,`, `:` and
/// `[` bytes. A parsed value takes 32 bytes, so the parse stays near 16 MiB.
pub const MAX_WRITE_VALUES: usize = 1 << 19;

/// One more than the number of `,`, `:` and `[` bytes: a bound of the values in a JSON
/// document, since every value but the first follows one of them.
pub(super) fn value_bound(bytes: &[u8]) -> usize {
    1 + bytes
        .iter()
        .filter(|&&b| matches!(b, b',' | b':' | b'['))
        .count()
}

thread_local! {
    static DB: RefCell<Option<OutputDatabase>> = const { RefCell::new(None) };
}

/// `format` 0 ASCII, 1 HDF5; `mode` 0 FRAMES, 1 SERIES.
#[no_mangle]
pub extern "C" fn output_init(format: u32, mode: u32, compiled_quirks: bool) -> bool {
    let mode = match mode {
        0 => OutputMode::Frames,
        1 => OutputMode::Series,
        _ => return false,
    };
    let format = match format {
        0 => OutputFormat::Ascii,
        1 => OutputFormat::Hdf5,
        _ => return false,
    };
    DB.set(OutputDatabase::new(format, mode, compiled_quirks));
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
        markers: list(set, "markers", |v| {
            let (id, name) = head(v)?;
            let a = nums(v.get("values"), 9)?;
            Some(MarkerState {
                id,
                name,
                pos: v3(&a),
                vel: v3(&a[3..]),
                acc: v3(&a[6..]),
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
                source: None,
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
                mesh_id: match m.get("meshId") {
                    None => None,
                    Some(value) => Some(u32::try_from(value.as_i64()?).ok()?),
                },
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

/// Write one snapshot from this instance's live system to its output database.
#[no_mangle]
pub extern "C" fn system_write_output(frame: i32) -> bool {
    DB.with_borrow_mut(|slot| {
        slot.as_mut().is_some_and(|db| {
            super::WORLD.with_borrow(|world| world.write_output(frame, db).is_ok())
        })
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
        let written = db.as_mut().map(|d| d.write(frame, time, &refs, &channels));
        i32::from(matches!(written, Some(Ok(()))))
    })
}

/// Output: the file text (ASCII) or bytes (HDF5) in the input buffer. Returns the
/// length, or 0.
#[no_mangle]
pub extern "C" fn output_finish() -> usize {
    let out = DB.with_borrow(|db| db.as_ref()?.finish().ok());
    let Some(out) = out else { return 0 };
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}

const FORMATS: [OutputFormat; 3] = [OutputFormat::Ascii, OutputFormat::Hdf5, OutputFormat::None];
const MODES: [OutputMode; 2] = [OutputMode::Frames, OutputMode::Series];

fn give_text(text: Option<String>) -> usize {
    let Some(text) = text else { return 0 };
    let len = text.len();
    INPUT.set(text.into_bytes());
    len
}

/// `ChOutput::GetFormatAsString` (`kind` 0) or `GetModeAsString` (1) of an enumerator, into the
/// input buffer. Returns the length, or 0 for another value.
#[no_mangle]
pub extern "C" fn output_name(kind: u32, value: u32) -> usize {
    let at = value as usize;
    give_text(match kind {
        0 => FORMATS.get(at).map(|f| f.as_str().into()),
        1 => MODES.get(at).map(|m| m.as_str().into()),
        _ => None,
    })
}

/// The default `ChOutput::Settings` in the number buffer: format, mode and frames per second.
#[no_mangle]
pub extern "C" fn output_settings_default() -> usize {
    let s = OutputSettings::default();
    let format = FORMATS.iter().position(|f| f.as_str() == s.format);
    let mode = MODES.iter().position(|m| m.as_str() == s.mode);
    let (Some(format), Some(mode)) = (format, mode) else {
        return 0;
    };
    DATA.set(vec![format as f64, mode as f64, s.fps]);
    3
}

/// `ChOutput::Settings::PrintInfo`, into the input buffer. Returns the length, or 0 for another
/// format or mode or a rate that is not finite.
#[no_mangle]
pub extern "C" fn output_settings_info(format: u32, mode: u32, fps: f64) -> usize {
    let settings = || {
        Some(OutputSettings {
            format: FORMATS.get(format as usize)?.as_str(),
            mode: MODES.get(mode as usize)?.as_str(),
            fps: fps.is_finite().then_some(fps)?,
        })
    };
    give_text(settings().map(|s| print_info(&s)))
}

/// `ChOutput::GetMeshNodeState`. The number buffer holds the type (0 xyz, 1 xyzD, 2 xyzDD,
/// 3 xyzDDD, 4 xyzP, 5 curv, 6 xyzrot), then the value and the rate of each block, or for
/// xyzrot the position, rotation, velocity and angular velocity in the frame of the node. It
/// is replaced by has rotation, has slope, position, velocity, and rotation with angular velocity
/// in the absolute frame or slope. Returns the count, 0 for a type that C++ does not support, or
/// -1 for an invalid input. The buffer stays without a count.
#[no_mangle]
pub extern "C" fn output_node_state() -> i32 {
    let state = DATA.with_borrow(|v| {
        let (kind, v) = v.split_first()?;
        if index(*kind)? == 6 {
            let v: &[f64; 13] = v.try_into().ok()?;
            let mut node = FeaFrameNode::new(Frame::IDENTITY)?;
            node.set_pos(v3(v))?;
            node.set_rot(q4(&v[3..]))?;
            node.set_pos_dt(v3(&v[7..]))?;
            node.set_ang_vel_local(v3(&v[10..]))?;
            return Some(Some(NodeState::from_frame_node(0, &node)));
        }
        let kinds = [
            NodeKind::Xyz,
            NodeKind::XyzD,
            NodeKind::XyzDD,
            NodeKind::XyzDDD,
            NodeKind::XyzP,
            NodeKind::Curv,
        ];
        let mut node = FeaNode::new(*kinds.get(index(*kind)?)?);
        if matches!(node.kind(), NodeKind::XyzP | NodeKind::Curv) {
            return Some(NodeState::from_node(0, &node));
        }
        (v.len() == 6 * node.num_blocks()).then_some(())?;
        for (k, block) in v.as_chunks::<6>().0.iter().enumerate() {
            node.set_value(k, v3(block))?;
            node.set_rate(k, v3(&block[3..]))?;
        }
        Some(NodeState::from_node(0, &node))
    });
    let Some(state) = state else { return -1 };
    let Some(s) = state else { return 0 };
    let mut out = vec![
        f64::from(u8::from(s.rot.is_some())),
        f64::from(u8::from(s.slope.is_some())),
    ];
    let mut put = |v: Vec3| out.extend([v.x, v.y, v.z]);
    put(s.pos);
    put(s.lin_vel);
    if let Some(slope) = s.slope {
        put(slope);
    }
    if let Some((q, w)) = s.rot {
        out.extend([q.w, q.x, q.y, q.z, w.x, w.y, w.z]);
    }
    let count = out.len() as i32;
    DATA.set(out);
    count
}
