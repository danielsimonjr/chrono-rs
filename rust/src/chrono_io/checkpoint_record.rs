// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.
//! The values of [super::checkpoint] as JSON records. An entry of a block is a number, or bytes as the text `x` with
//! hexadecimal digits. The records keep every bit of a number: a page writes the negative zero as the text "-0", which its
//! JSON writer would lose.
use super::{
    checkpoint::*,
    checkpoint_block::{CheckpointEntry, CheckpointReader, CheckpointWriter},
};
use crate::{
    chrono_checkpoint::BodyState,
    json::Value,
    math::{Quat, Vec3},
};

/// Most bytes of the file text of one [call].
pub const MAX_TEXT: usize = 4 << 20;
/// Most bytes of the options of one [call].
pub const MAX_OPTIONS: usize = 2 << 20;
/// Most bytes of the record of one [call].
pub const MAX_RECORD: usize = 16 << 20;

/// A number, or the text "-0".
fn real(v: &Value) -> Option<f64> {
    match v.as_str() {
        Some("-0") => Some(-0.),
        Some(_) => None,
        None => v.as_f64(),
    }
}

fn num(v: f64) -> Value {
    Value::Float(v)
}

fn list(v: &[f64]) -> Value {
    Value::Array(v.iter().map(|&x| num(x)).collect())
}

fn array<T>(items: &[T], f: impl Fn(&T) -> Value) -> Value {
    Value::Array(items.iter().map(f).collect())
}

fn values(v: &Value) -> Option<Vec<f64>> {
    v.as_array()?.iter().map(real).collect()
}

fn fixed<const N: usize>(v: &Value) -> Option<[f64; N]> {
    values(v)?.try_into().ok()
}

fn whole(v: &Value) -> Option<i64> {
    let x = v.as_f64()?;
    (x.fract() == 0. && x.abs() <= 9e15).then_some(x as i64)
}

/// The entries of the member `key`, none for a record without it.
fn items<T>(v: &Value, key: &str, f: impl Fn(&Value) -> Option<T>) -> Option<Vec<T>> {
    match v.get(key) {
        None => Some(Vec::new()),
        Some(list) => list.as_array()?.iter().map(f).collect(),
    }
}

/// A block as the list of its entries.
pub fn block(b: &CheckpointWriter) -> Value {
    array(b.entries(), |e| match e {
        CheckpointEntry::Number(v) => num(*v),
        CheckpointEntry::Bytes(bytes) => {
            let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
            Value::Str(format!("x{hex}"))
        }
    })
}

/// The block of [block].
pub fn read_block(v: &Value) -> Option<CheckpointWriter> {
    let entry = |e: &Value| match e.as_str() {
        None | Some("-0") => real(e).map(CheckpointEntry::Number),
        // One token, read as in a file.
        Some(token) if token.starts_with('x') && !token.contains(char::is_whitespace) => {
            let one = CheckpointReader::parse(&format!("1 {token}"), false).ok()?;
            one.entries().first().cloned()
        }
        Some(_) => None,
    };
    CheckpointWriter::from_entries(v.as_array()?.iter().map(entry).collect::<Option<_>>()?)
}

/// `{ x, v, acceleration, items, multipliers, timestepper, stepper }`, without the last three or five members for a file of an
/// older version. `timestepper` is the value of ChTimestepper::Type.
pub fn system(s: &SystemState) -> Value {
    let mut fields = vec![("x", list(&s.x)), ("v", list(&s.v))];
    if let Some(i) = &s.internal {
        fields.extend([
            ("acceleration", list(&i.acceleration)),
            ("items", block(&i.items)),
        ]);
        if let Some(h) = &i.history {
            fields.extend([
                ("multipliers", list(&h.multipliers)),
                ("timestepper", num(h.timestepper as f64)),
                ("stepper", block(&h.stepper)),
            ]);
        }
    }
    Value::object(fields)
}

/// The state of [system].
pub fn read_system(v: &Value) -> Option<SystemState> {
    let internal = match (v.get("acceleration"), v.get("items")) {
        (None, None) => None,
        (a, b) => Some(InternalState {
            acceleration: values(a?)?,
            items: read_block(b?)?,
            history: match [v.get("multipliers"), v.get("timestepper"), v.get("stepper")] {
                [None, None, None] => None,
                [l, kind, block] => Some(History {
                    multipliers: values(l?)?,
                    timestepper: whole(kind?)?,
                    stepper: read_block(block?)?,
                }),
            },
        }),
    };
    Some(SystemState {
        x: values(v.get("x")?)?,
        v: values(v.get("v")?)?,
        internal,
    })
}

fn body(b: &BodyState) -> Value {
    let f = b.fields();
    Value::object(vec![
        ("position", list(&f[..3])),
        ("orientation", list(&f[3..7])),
        ("velocity", list(&f[7..10])),
        ("orientationRate", list(&f[10..])),
    ])
}

fn read_body(v: &Value) -> Option<BodyState> {
    let mut f = fixed::<3>(v.get("position")?)?.to_vec();
    f.extend(fixed::<4>(v.get("orientation")?)?);
    f.extend(fixed::<3>(v.get("velocity")?)?);
    f.extend(fixed::<4>(v.get("orientationRate")?)?);
    BodyState::from_fields(&f)
}

fn motor<const N: usize>(m: &Motor<N>) -> Vec<(&'static str, Value)> {
    match m {
        Motor::Other => vec![],
        Motor::Speed(state) => vec![("state", num(*state))],
        Motor::Driveline { pos, speed } => vec![("pos", list(pos)), ("speed", list(speed))],
    }
}

fn read_motor<const N: usize>(v: &Value) -> Option<Motor<N>> {
    Some(match [v.get("state"), v.get("pos"), v.get("speed")] {
        [None, None, None] => {
            matches!(v, Value::Object(_)).then_some(())?;
            Motor::Other
        }
        [Some(state), None, None] => Motor::Speed(real(state)?),
        [None, Some(pos), Some(speed)] => Motor::Driveline {
            pos: fixed(pos)?,
            speed: fixed(speed)?,
        },
        _ => return None,
    })
}

/// The lists of [Components] by the names of `ChAssembly::Components`. A motor is `{}`, `{ state }` or `{ pos, speed }`, a
/// rotation motor has its `angle` too, a couple is its state or null, and an item is
/// `{ x, v, acceleration, multipliers, internal }`.
pub fn components(c: &Components) -> Value {
    Value::object(vec![
        ("bodies", array(&c.bodies, body)),
        ("shafts", array(&c.shafts, |s| list(s))),
        ("joints", array(&c.joints, block)),
        ("couples", array(&c.couples, |s| s.map_or(Value::Null, num))),
        ("tsdas", array(&c.lin_springs, |s| list(s))),
        (
            "rsdas",
            array(&c.rot_springs, |s| {
                Value::object(vec![
                    ("turns", num(s.turns as f64)),
                    ("lastAngle", num(s.last_angle)),
                ])
            }),
        ),
        ("bushings", num(c.body_body_loads as f64)),
        (
            "lin_motors",
            array(&c.lin_motors, |m| Value::object(motor(m))),
        ),
        (
            "rot_motors",
            array(&c.rot_motors, |m| {
                let mut fields = motor(&m.state);
                fields.push(("angle", num(m.angle)));
                Value::object(fields)
            }),
        ),
        (
            "items",
            array(&c.items, |i| {
                Value::object(vec![
                    ("x", list(&i.x)),
                    ("v", list(&i.v)),
                    ("acceleration", list(&i.acceleration)),
                    ("multipliers", list(&i.multipliers)),
                    ("internal", block(&i.internal)),
                ])
            }),
        ),
    ])
}

/// The states of [components]. A missing list is empty.
pub fn read_components(v: &Value) -> Option<Components> {
    Some(Components {
        bodies: items(v, "bodies", read_body)?,
        shafts: items(v, "shafts", fixed)?,
        joints: items(v, "joints", read_block)?,
        couples: items(v, "couples", |c| match c {
            Value::Null => Some(None),
            _ => real(c).map(Some),
        })?,
        lin_springs: items(v, "tsdas", values)?,
        rot_springs: items(v, "rsdas", |s| {
            Some(RotSpring {
                turns: whole(s.get("turns")?)?,
                last_angle: real(s.get("lastAngle")?)?,
            })
        })?,
        body_body_loads: match v.get("bushings") {
            None => 0,
            Some(n) => usize::try_from(whole(n)?).ok()?,
        },
        lin_motors: items(v, "lin_motors", read_motor)?,
        rot_motors: items(v, "rot_motors", |m| {
            Some(RotMotor {
                state: read_motor(m)?,
                angle: real(m.get("angle")?)?,
            })
        })?,
        items: items(v, "items", |i| {
            Some(Item {
                x: values(i.get("x")?)?,
                v: values(i.get("v")?)?,
                acceleration: values(i.get("acceleration")?)?,
                multipliers: values(i.get("multipliers")?)?,
                internal: read_block(i.get("internal")?)?,
            })
        })?,
    })
}

/// An upper bound of the length of `v.to_text()`: a number is written without an exponent.
fn text_bound(v: &Value) -> usize {
    match v {
        Value::Float(x) if *x != 0. && x.is_finite() => 26 + x.abs().log10().abs() as usize,
        Value::Array(list) => 2 + list.iter().map(|x| 1 + text_bound(x)).sum::<usize>(),
        Value::Object(fields) => {
            let field = |(k, x): &(String, Value)| k.len() + 4 + text_bound(x);
            2 + fields.iter().map(field).sum::<usize>()
        }
        Value::Str(s) => 2 + 2 * s.len(),
        _ => 26,
    }
}

/// One method of ChCheckpointASCII. `options` has the members `type` ("SYSTEM" or "COMPONENT"), `method` with the C++ name,
/// `value` and `compiled_quirks`.
///
/// A save takes its states in `value` and returns `{ text, counts }`, what it adds to the output and to the numbers of
/// coordinates. A load takes in `value` the components as they are, which give the kinds and sizes, and in `text` the lines that
/// follow; it returns `{ value, used }`, the loaded states and the length of the lines that it took. The methods are
/// `SaveState` and `LoadState` (`value` is [np, nv]), `Save` and `Load` with all lists of [components], the methods for one
/// list, `Bodies`, `Shafts`, `Joints`, `Couples`, `LinSprings`, `RotSprings`, `BodyBodyLoads`, `LinMotors`, `RotMotors` and
/// `Items` behind `Save` or `Load`, with `value` the record of [components] that holds the list, and `Double`, `Integer`,
/// `Vector` (a load takes the size), `ChVector3` and `ChQuaternion`. `ReadFile` returns `{ time, counts, used }` of a file, `SaveTime` the line of the time.
/// None for options that are not such a record.
pub fn call(options: &Value, text: &str) -> Option<Result<Value, Error>> {
    let kind = [Type::System, Type::Component]
        .into_iter()
        .find(|t| options.get("type").and_then(Value::as_str) == Some(t.name()))?;
    let quirks = match options.get("compiled_quirks") {
        None => false,
        Some(q) => q.as_bool()?,
    };
    if text.len() > MAX_TEXT {
        return Some(Err(Error::Value));
    }
    let method = options.get("method")?.as_str()?;
    let value = options.get("value").unwrap_or(&Value::Null);
    let mut file = Checkpoint::new(kind, quirks);
    let counts = |c: [usize; 2]| list(&c.map(|n| n as f64));
    let result = if method == "ReadFile" {
        file.read_file(text).map(|()| {
            let used = text.len() - file.rest().map_or(0, str::len);
            Value::object(vec![
                ("time", num(file.time())),
                ("counts", counts(file.counts())),
                ("used", num(used as f64)),
            ])
        })
    } else if method == "SaveTime" {
        let text = file.set_time(real(value)?).map(|()| file.write_file());
        text.map(|t| {
            let line = t.split_inclusive('\n').nth(1).unwrap_or_default();
            Value::object(vec![("text", Value::Str(line.to_owned()))])
        })
    } else if let Some(name) = method.strip_prefix("Save") {
        save(&mut file, name, value)?.map(|()| {
            Value::object(vec![
                ("text", Value::Str(file.saved().to_owned())),
                ("counts", counts(file.counts())),
            ])
        })
    } else {
        let name = method.strip_prefix("Load")?;
        // LoadState compares its counts with the third line.
        let [np, nv] = match name {
            "State" => {
                let [np, nv] = value.as_array()? else {
                    return None;
                };
                [np, nv].map(|n| whole(n).and_then(|n| usize::try_from(n).ok()))
            }
            _ => [Some(0); 2],
        };
        let (np, nv) = (np?, nv?);
        let head = format!("{}\n0\n{np} {nv}\n", kind.name());
        // These are individual records. An empty list can consume zero bytes even though
        // a complete COMPONENT file must include its joint block.
        let input = if text.is_empty() {
            file.read_lines(&head)
        } else {
            file.read_file(&(head + text))
        };
        let loaded = input.and_then(|()| load(&mut file, name, value));
        loaded.transpose()?.map(|value| {
            let used = text.len() - file.rest().map_or(0, str::len);
            Value::object(vec![("value", value), ("used", num(used as f64))])
        })
    };
    Some(result.and_then(|record| {
        let fits = text_bound(&record) <= MAX_RECORD;
        fits.then_some(record).ok_or(Error::Value)
    }))
}

fn save(file: &mut Checkpoint, name: &str, value: &Value) -> Option<Result<(), Error>> {
    let lists = || read_components(value);
    Some(match name {
        "State" => file.save_state(&read_system(value)?),
        "" => file.save_components(&lists()?),
        "Bodies" => file.save_bodies(&lists()?.bodies),
        "Shafts" => file.save_shafts(&lists()?.shafts),
        "Joints" => file.save_joints(&lists()?.joints),
        "Couples" => file.save_couples(&lists()?.couples),
        "LinSprings" => file.save_lin_springs(&lists()?.lin_springs),
        "RotSprings" => file.save_rot_springs(&lists()?.rot_springs),
        "BodyBodyLoads" => file.save_body_body_loads(lists()?.body_body_loads),
        "LinMotors" => file.save_lin_motors(&lists()?.lin_motors),
        "RotMotors" => file.save_rot_motors(&lists()?.rot_motors),
        "Items" => file.save_items(&lists()?.items),
        "Double" => file.save_double(real(value)?),
        "Integer" => file.save_integer(whole(value)?.try_into().ok()?),
        "Vector" => file.save_vector(&values(value)?),
        "ChVector3" => {
            let [x, y, z] = fixed(value)?;
            file.save_vec3(Vec3::new(x, y, z))
        }
        "ChQuaternion" => {
            let [w, x, y, z] = fixed(value)?;
            file.save_quat(Quat::new(w, x, y, z))
        }
        _ => return None,
    })
}

/// The outer result is the load, the inner option None for options that are not of the method.
fn load(file: &mut Checkpoint, name: &str, value: &Value) -> Result<Option<Value>, Error> {
    let scalar = match name {
        "State" => {
            let [np, nv] = file.counts();
            system(&file.load_state(np, nv)?)
        }
        "Double" => num(file.load_double()?),
        "Integer" => num(file.load_integer()?.into()),
        "Vector" => match whole(value).and_then(|n| usize::try_from(n).ok()) {
            Some(n) => list(&file.load_vector(n)?),
            None => return Ok(None),
        },
        "ChVector3" => {
            let v = file.load_vec3()?;
            list(&[v.x, v.y, v.z])
        }
        "ChQuaternion" => {
            let q = file.load_quat()?;
            list(&[q.w, q.x, q.y, q.z])
        }
        _ => {
            let Some(mut c) = read_components(value) else {
                return Ok(None);
            };
            match name {
                "" => file.load_components(&mut c)?,
                "Bodies" => file.load_bodies(&mut c.bodies)?,
                "Shafts" => file.load_shafts(&mut c.shafts)?,
                "Joints" => file.load_joints(&mut c.joints)?,
                "Couples" => file.load_couples(&mut c.couples)?,
                "LinSprings" => file.load_lin_springs(&mut c.lin_springs)?,
                "RotSprings" => file.load_rot_springs(&mut c.rot_springs)?,
                "BodyBodyLoads" => file.load_body_body_loads(c.body_body_loads)?,
                "LinMotors" => file.load_lin_motors(&mut c.lin_motors)?,
                "RotMotors" => file.load_rot_motors(&mut c.rot_motors)?,
                "Items" => file.load_items(&mut c.items)?,
                _ => return Ok(None),
            }
            components(&c)
        }
    };
    Ok(Some(scalar))
}
