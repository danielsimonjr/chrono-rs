//! JSON form of [Envelope] for the Wasm bridge and for tools. A buffer is a
//! JSON array of envelopes. An envelope is an object with `source` and
//! `destination` (`[node, agent]`), a `type` and the fields of the payload,
//! named as in the Rust structs. A pose is an object of the arrays `pos`,
//! `rot` (e0..e3), `pos_dt`, `rot_dt`, `pos_dt2` and `rot_dt2`. SCM nodes are
//! `[x, y, level]`, SPAT lanes are `[intersection, approach, lane, color]` and
//! control points are `[x, y, z]`.

use super::messages::*;
use crate::json::Value;

fn numbers(values: &[f64]) -> Value {
    Value::Array(values.iter().map(|&v| Value::Float(v)).collect())
}

fn int(v: i32) -> Value {
    Value::Int(i64::from(v))
}

fn key(k: AgentKey) -> Value {
    Value::Array(vec![int(k.node), int(k.agent)])
}

fn pose(p: &Pose) -> Value {
    Value::object(vec![
        ("pos", numbers(&p.pos)),
        ("rot", numbers(&p.rot)),
        ("pos_dt", numbers(&p.pos_dt)),
        ("rot_dt", numbers(&p.rot_dt)),
        ("pos_dt2", numbers(&p.pos_dt2)),
        ("rot_dt2", numbers(&p.rot_dt2)),
    ])
}

fn poses(list: &[Pose]) -> Value {
    Value::Array(list.iter().map(pose).collect())
}

fn spat(s: &SpatState) -> Vec<(&'static str, Value)> {
    let lanes = s.lanes.iter().map(|l| {
        let n = [l.intersection, l.approach, l.lane, i32::from(l.color)];
        Value::Array(n.into_iter().map(int).collect())
    });
    vec![
        ("time", Value::Float(s.time)),
        ("lanes", Value::Array(lanes.collect())),
    ]
}

fn approach(a: &ApproachState) -> Value {
    Value::object(approach_fields(a))
}

fn approach_fields(a: &ApproachState) -> Vec<(&'static str, Value)> {
    let lanes = a.lanes.iter().map(|l| {
        let points = l.control_points.iter().map(|p| numbers(p)).collect();
        Value::object(vec![
            ("width", Value::Float(l.width)),
            ("control_points", Value::Array(points)),
        ])
    });
    vec![
        ("time", Value::Float(a.time)),
        ("lanes", Value::Array(lanes.collect())),
    ]
}

fn map(m: &MapState) -> Vec<(&'static str, Value)> {
    let intersections = m
        .intersections
        .iter()
        .map(|i| Value::Array(i.iter().map(approach).collect()));
    vec![
        ("time", Value::Float(m.time)),
        ("intersections", Value::Array(intersections.collect())),
    ]
}

fn strings(fields: &[(&'static str, &String)]) -> Vec<(&'static str, Value)> {
    fields
        .iter()
        .map(|(k, v)| (*k, Value::Str((*v).clone())))
        .collect()
}

impl Envelope {
    pub fn to_json(&self) -> Value {
        let mut fields = vec![
            ("source", key(self.source)),
            ("destination", key(self.destination)),
        ];
        let (name, body): (&str, Vec<(&str, Value)>) = match &self.payload {
            Payload::WheeledState(s) => (
                "wheeled_state",
                vec![
                    ("time", Value::Float(s.time)),
                    ("chassis", pose(&s.chassis)),
                    ("wheels", poses(&s.wheels)),
                ],
            ),
            Payload::TrackedState(s) => (
                "tracked_state",
                vec![
                    ("time", Value::Float(s.time)),
                    ("chassis", pose(&s.chassis)),
                    ("track_shoes", poses(&s.track_shoes)),
                    ("sprockets", poses(&s.sprockets)),
                    ("idlers", poses(&s.idlers)),
                    ("road_wheels", poses(&s.road_wheels)),
                ],
            ),
            Payload::CopterState(s) => (
                "copter_state",
                vec![
                    ("time", Value::Float(s.time)),
                    ("chassis", pose(&s.chassis)),
                    ("propellers", poses(&s.propellers)),
                ],
            ),
            Payload::WheeledDescription(d) => {
                let mut f = strings(&[
                    ("json", &d.json),
                    ("chassis_vis_file", &d.chassis_vis_file),
                    ("wheel_vis_file", &d.wheel_vis_file),
                    ("tire_vis_file", &d.tire_vis_file),
                ]);
                f.push(("num_wheels", int(d.num_wheels)));
                ("wheeled_description", f)
            }
            Payload::TrackedDescription(d) => {
                let mut f = strings(&[
                    ("json", &d.json),
                    ("chassis_vis_file", &d.chassis_vis_file),
                    ("track_shoe_vis_file", &d.track_shoe_vis_file),
                    ("left_sprocket_vis_file", &d.left_sprocket_vis_file),
                    ("right_sprocket_vis_file", &d.right_sprocket_vis_file),
                    ("left_idler_vis_file", &d.left_idler_vis_file),
                    ("right_idler_vis_file", &d.right_idler_vis_file),
                    ("left_road_wheel_vis_file", &d.left_road_wheel_vis_file),
                    ("right_road_wheel_vis_file", &d.right_road_wheel_vis_file),
                ]);
                f.extend([
                    ("num_track_shoes", int(d.num_track_shoes)),
                    ("num_sprockets", int(d.num_sprockets)),
                    ("num_idlers", int(d.num_idlers)),
                    ("num_road_wheels", int(d.num_road_wheels)),
                ]);
                ("tracked_description", f)
            }
            Payload::CopterDescription(d) => {
                let mut f = strings(&[
                    ("chassis_vis_file", &d.chassis_vis_file),
                    ("propeller_vis_file", &d.propeller_vis_file),
                ]);
                f.push(("num_props", int(d.num_props)));
                ("copter_description", f)
            }
            Payload::EnvironmentDescription => ("environment_description", Vec::new()),
            Payload::Environment(e) => {
                let nested = |source, destination, state: Vec<(&str, Value)>| {
                    Value::object(vec![
                        ("source", key(source)),
                        ("destination", key(destination)),
                        ("state", Value::object(state)),
                    ])
                };
                (
                    "environment",
                    vec![
                        (
                            "map",
                            nested(e.map.source, e.map.destination, map(&e.map.state)),
                        ),
                        (
                            "spat",
                            nested(e.spat.source, e.spat.destination, spat(&e.spat.state)),
                        ),
                    ],
                )
            }
            Payload::Scm(s) => {
                let nodes = s
                    .nodes
                    .iter()
                    .map(|n| Value::Array(vec![int(n.x), int(n.y), Value::Float(n.level)]));
                (
                    "scm",
                    vec![
                        ("time", Value::Float(s.time)),
                        ("nodes", Value::Array(nodes.collect())),
                    ],
                )
            }
            Payload::Spat(s) => ("spat", spat(s)),
            Payload::Map(m) => ("map", map(m)),
            Payload::Approach(a) => ("approach", approach_fields(a)),
            Payload::Simulation { quit } => ("simulation", vec![("quit", Value::Bool(*quit))]),
        };
        fields.push(("type", Value::Str(name.to_owned())));
        fields.extend(body);
        Value::object(fields)
    }

    pub fn from_json(v: &Value) -> Option<Self> {
        let payload = match v.get("type")?.as_str()? {
            "wheeled_state" => Payload::WheeledState(WheeledState {
                time: v.get("time")?.as_f64()?,
                chassis: read_pose(v.get("chassis")?)?,
                wheels: read_poses(v.get("wheels")?)?,
            }),
            "tracked_state" => Payload::TrackedState(TrackedState {
                time: v.get("time")?.as_f64()?,
                chassis: read_pose(v.get("chassis")?)?,
                track_shoes: read_poses(v.get("track_shoes")?)?,
                sprockets: read_poses(v.get("sprockets")?)?,
                idlers: read_poses(v.get("idlers")?)?,
                road_wheels: read_poses(v.get("road_wheels")?)?,
            }),
            "copter_state" => Payload::CopterState(CopterState {
                time: v.get("time")?.as_f64()?,
                chassis: read_pose(v.get("chassis")?)?,
                propellers: read_poses(v.get("propellers")?)?,
            }),
            "wheeled_description" => Payload::WheeledDescription(WheeledDescription {
                json: text(v, "json")?,
                chassis_vis_file: text(v, "chassis_vis_file")?,
                wheel_vis_file: text(v, "wheel_vis_file")?,
                tire_vis_file: text(v, "tire_vis_file")?,
                num_wheels: count(v, "num_wheels")?,
            }),
            "tracked_description" => Payload::TrackedDescription(TrackedDescription {
                json: text(v, "json")?,
                chassis_vis_file: text(v, "chassis_vis_file")?,
                track_shoe_vis_file: text(v, "track_shoe_vis_file")?,
                left_sprocket_vis_file: text(v, "left_sprocket_vis_file")?,
                right_sprocket_vis_file: text(v, "right_sprocket_vis_file")?,
                left_idler_vis_file: text(v, "left_idler_vis_file")?,
                right_idler_vis_file: text(v, "right_idler_vis_file")?,
                left_road_wheel_vis_file: text(v, "left_road_wheel_vis_file")?,
                right_road_wheel_vis_file: text(v, "right_road_wheel_vis_file")?,
                num_track_shoes: count(v, "num_track_shoes")?,
                num_sprockets: count(v, "num_sprockets")?,
                num_idlers: count(v, "num_idlers")?,
                num_road_wheels: count(v, "num_road_wheels")?,
            }),
            "copter_description" => Payload::CopterDescription(CopterDescription {
                chassis_vis_file: text(v, "chassis_vis_file")?,
                propeller_vis_file: text(v, "propeller_vis_file")?,
                num_props: count(v, "num_props")?,
            }),
            "environment_description" => Payload::EnvironmentDescription,
            "environment" => {
                let (map_value, spat_value) = (v.get("map")?, v.get("spat")?);
                Payload::Environment(EnvironmentState {
                    map: Nested {
                        source: read_key(map_value.get("source")?)?,
                        destination: read_key(map_value.get("destination")?)?,
                        state: read_map(map_value.get("state")?)?,
                    },
                    spat: Nested {
                        source: read_key(spat_value.get("source")?)?,
                        destination: read_key(spat_value.get("destination")?)?,
                        state: read_spat(spat_value.get("state")?)?,
                    },
                })
            }
            "scm" => Payload::Scm(ScmState {
                time: v.get("time")?.as_f64()?,
                nodes: v
                    .get("nodes")?
                    .as_array()?
                    .iter()
                    .map(|n| {
                        let n = n.as_array()?;
                        (n.len() == 3).then_some(())?;
                        Some(NodeLevel {
                            x: i32::try_from(n[0].as_i64()?).ok()?,
                            y: i32::try_from(n[1].as_i64()?).ok()?,
                            level: n[2].as_f64()?,
                        })
                    })
                    .collect::<Option<_>>()?,
            }),
            "spat" => Payload::Spat(read_spat(v)?),
            "map" => Payload::Map(read_map(v)?),
            "approach" => Payload::Approach(read_approach(v)?),
            "simulation" => Payload::Simulation {
                quit: v.get("quit")?.as_bool()?,
            },
            _ => return None,
        };
        Some(Self {
            source: read_key(v.get("source")?)?,
            destination: read_key(v.get("destination")?)?,
            payload,
        })
    }
}

fn text(v: &Value, name: &str) -> Option<String> {
    Some(v.get(name)?.as_str()?.to_owned())
}

fn count(v: &Value, name: &str) -> Option<i32> {
    i32::try_from(v.get(name)?.as_i64()?).ok()
}

fn read_key(v: &Value) -> Option<AgentKey> {
    let a = v.as_array()?;
    (a.len() == 2).then_some(())?;
    Some(AgentKey::new(
        i32::try_from(a[0].as_i64()?).ok()?,
        i32::try_from(a[1].as_i64()?).ok()?,
    ))
}

fn read_array<const N: usize>(v: &Value) -> Option<[f64; N]> {
    let a = v.as_array()?;
    (a.len() == N).then_some(())?;
    let mut out = [0.; N];
    for (slot, item) in out.iter_mut().zip(a) {
        *slot = item.as_f64()?;
    }
    Some(out)
}

/// A pose; the derivatives may be left out together, which gives
/// SynPose(position, quaternion) with zero derivatives ([Pose::new]).
fn read_pose(v: &Value) -> Option<Pose> {
    let pose = Pose::new(read_array(v.get("pos")?)?, read_array(v.get("rot")?)?);
    let rates = ["pos_dt", "rot_dt", "pos_dt2", "rot_dt2"];
    if rates.iter().all(|k| v.get(k).is_none()) {
        return Some(pose);
    }
    Some(Pose {
        pos_dt: read_array(v.get("pos_dt")?)?,
        rot_dt: read_array(v.get("rot_dt")?)?,
        pos_dt2: read_array(v.get("pos_dt2")?)?,
        rot_dt2: read_array(v.get("rot_dt2")?)?,
        ..pose
    })
}

fn read_poses(v: &Value) -> Option<Vec<Pose>> {
    v.as_array()?.iter().map(read_pose).collect()
}

fn read_spat(v: &Value) -> Option<SpatState> {
    let lanes = v.get("lanes")?.as_array()?.iter().map(|l| {
        let l = read_array::<4>(l)?;
        Some(SpatLane {
            intersection: l[0] as i32,
            approach: l[1] as i32,
            lane: l[2] as i32,
            color: l[3] as i8,
        })
    });
    Some(SpatState {
        time: v.get("time")?.as_f64()?,
        lanes: lanes.collect::<Option<_>>()?,
    })
}

fn read_approach(a: &Value) -> Option<ApproachState> {
    let lanes = a.get("lanes")?.as_array()?.iter().map(|l| {
        Some(ApproachLane {
            width: l.get("width")?.as_f64()?,
            control_points: l
                .get("control_points")?
                .as_array()?
                .iter()
                .map(read_array::<3>)
                .collect::<Option<_>>()?,
        })
    });
    Some(ApproachState {
        time: a.get("time")?.as_f64()?,
        lanes: lanes.collect::<Option<_>>()?,
    })
}

fn read_map(v: &Value) -> Option<MapState> {
    let approach = read_approach;
    let intersections = v
        .get("intersections")?
        .as_array()?
        .iter()
        .map(|i| i.as_array()?.iter().map(approach).collect::<Option<_>>());
    Some(MapState {
        time: v.get("time")?.as_f64()?,
        intersections: intersections.collect::<Option<_>>()?,
    })
}

/// Parse the JSON text of a buffer: an array of envelopes.
pub fn envelopes_from_json(text: &str) -> Option<Vec<Envelope>> {
    Value::parse(text)?
        .as_array()?
        .iter()
        .map(Envelope::from_json)
        .collect()
}

/// The JSON text of a buffer: an array of envelopes.
pub fn envelopes_to_json(list: &[Envelope]) -> String {
    Value::Array(list.iter().map(Envelope::to_json).collect()).to_text()
}
