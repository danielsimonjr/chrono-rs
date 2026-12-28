//! Wasm exports of the chrono_ros handlers ([crate::ros]). A handler is opened
//! from a JSON description. Each call passes JSON and an optional binary
//! payload (image or point data) in the shared INPUT buffer:
//! `[json length u32][json][payload]`. The answer in the same buffer is
//! `[json length u32][json][payloads]`. The JSON of an answer lists the
//! publications (topic, type, QoS, byte length), the driver inputs or the
//! Viper actions. The JavaScript side is `createRosHandler` in web/chrono.mjs.
use super::geometry::INPUT;
use crate::json::Value;
use crate::math::Vec3;
use crate::net::Qos;
use crate::ros::*;
use std::cell::RefCell;

enum Handler {
    Clock(ClockHandler),
    Body(BodyHandler),
    Tf(TfHandler),
    Sensor(SensorHandler),
    Gps(GpsHandler),
    Camera(CameraHandler),
    Lidar(LidarHandler),
    Model(RobotModelHandler),
    Driver(DriverInputsHandler),
    Viper(ViperHandler),
}

const MAX_HANDLERS: usize = 256;

thread_local! {
    static HANDLERS: RefCell<Vec<Option<Handler>>> = const { RefCell::new(Vec::new()) };
}

fn split(bytes: &[u8]) -> Option<(Value, &[u8])> {
    let length = u32::from_le_bytes(bytes.get(..4)?.try_into().ok()?) as usize;
    let json = std::str::from_utf8(bytes.get(4..4 + length)?).ok()?;
    Some((Value::parse(json)?, &bytes[4 + length..]))
}

fn num(v: &Value, key: &str) -> Option<f64> {
    v.get(key)?.as_f64()
}

fn text<'a>(v: &'a Value, key: &str) -> Option<&'a str> {
    v.get(key)?.as_str()
}

fn triple(v: &Value, key: &str) -> Option<[f64; 3]> {
    let a = v.get(key)?.as_array()?;
    (a.len() == 3).then_some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
}

fn quad(v: &Value, key: &str) -> Option<[f64; 4]> {
    let a = v.get(key)?.as_array()?;
    (a.len() == 4).then_some([
        a[0].as_f64()?,
        a[1].as_f64()?,
        a[2].as_f64()?,
        a[3].as_f64()?,
    ])
}

fn optional_number(call: &Value, key: &str, default: f64) -> Result<f64, HandlerError> {
    match call.get(key) {
        None => Ok(default),
        Some(v) => v.as_f64().ok_or(HandlerError::InvalidSample),
    }
}

fn floats(bytes: &[u8]) -> Vec<f32> {
    bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| f32::from_le_bytes(*c))
        .collect()
}

fn vec3(a: [f64; 3]) -> Vec3 {
    Vec3 {
        x: a[0],
        y: a[1],
        z: a[2],
    }
}

/// The filters without arguments that a sensor filter list may name, for
/// the access-filter check of the sensor handlers.
const NAMED_FILTERS: [crate::sensor::json::FilterSpec; 14] = {
    use crate::sensor::json::FilterSpec as F;
    [
        F::Grayscale,
        F::R8Access,
        F::Rgba8Access,
        F::XyziAccess,
        F::DiAccess,
        F::AccelAccess,
        F::GyroAccess,
        F::MagnetAccess,
        F::GpsAccess,
        F::PcFromDepth,
        F::RadarXyzReturn,
        F::RadarProcess,
        F::RadarAccess,
        F::RadarXyzAccess,
    ]
};

/// `filters` of a sensor handler description: the C++ class names of the
/// filters of its sensor. `Some(None)` without the key, `None` for an
/// unknown name or a list above MAX_SENSOR_FILTERS.
fn filters(config: &Value) -> Option<Option<Vec<crate::sensor::json::FilterSpec>>> {
    let Some(list) = config.get("filters") else {
        return Some(None);
    };
    let list = list.as_array()?;
    if list.len() > MAX_SENSOR_FILTERS {
        return None;
    }
    let kinds = list.iter().map(|f| {
        let name = f.as_str()?;
        NAMED_FILTERS.iter().find(|k| k.name() == name).cloned()
    });
    Some(Some(kinds.collect::<Option<Vec<_>>>()?))
}

/// A frame `{position, rotation}` with the rotation as (e0, e1, e2, e3).
fn frame_of(v: &Value) -> Option<crate::math::Frame> {
    let p = triple(v, "position")?;
    let q = quad(v, "rotation")?;
    Some(crate::math::Frame {
        position: vec3(p),
        rotation: crate::math::Quat {
            w: q[0],
            x: q[1],
            y: q[2],
            z: q[3],
        },
    })
}

/// The transforms that a TF handler description registers: `bodyTransforms`
/// [{parent, parentName, parentFrame, child, childName, childFrame}],
/// `frameTransforms` [{parent, parentName, parentFrame, frame, childFrame}]
/// and `urdf` with `urdfBodies` (the body of each link).
fn tf_handler(rate: f64, config: &Value) -> Option<TfHandler> {
    let mut h = TfHandler::new(rate).ok()?;
    let index = |v: &Value, key: &str| {
        let n = num(v, key)?;
        (n >= 0. && n.fract() == 0. && n < u32::MAX as f64).then_some(n as usize)
    };
    let names = |v: &Value, key: &str| text(v, key).unwrap_or("").to_owned();
    let empty: &[Value] = &[];
    for t in config
        .get("bodyTransforms")
        .map_or(Some(empty), Value::as_array)?
    {
        let (parent, child) = (index(t, "parent")?, index(t, "child")?);
        h.add_body_transform(
            (parent, &names(t, "parentName")),
            &names(t, "parentFrame"),
            (child, &names(t, "childName")),
            &names(t, "childFrame"),
        )
        .ok()?;
    }
    for t in config
        .get("frameTransforms")
        .map_or(Some(empty), Value::as_array)?
    {
        let parent = index(t, "parent")?;
        h.add_frame_transform(
            (parent, &names(t, "parentName")),
            &names(t, "parentFrame"),
            frame_of(t.get("frame")?)?,
            &names(t, "childFrame"),
        )
        .ok()?;
    }
    if let Some(urdf) = text(config, "urdf") {
        let robot = crate::urdf::Robot::parse(urdf).ok()?;
        let bodies = config.get("urdfBodies")?.as_array()?;
        let bodies: Vec<usize> = bodies
            .iter()
            .map(|b| {
                let n = b.as_f64()?;
                (n >= 0. && n.fract() == 0. && n < u32::MAX as f64).then_some(n as usize)
            })
            .collect::<Option<_>>()?;
        h.add_urdf(&robot, &bodies).ok()?;
    }
    Some(h)
}

fn open(config: &Value) -> Option<Handler> {
    let rate = num(config, "rate").unwrap_or(0.);
    let topic = text(config, "topic").unwrap_or("");
    let frame = text(config, "frame").unwrap_or("");
    let size = |key: &str| num(config, key).map(|v| v as u32);
    let sensor_filters = filters(config)?;
    let mut handler = open_kind(config, rate, topic, frame, size)?;
    if let Some(list) = sensor_filters {
        match &mut handler {
            Handler::Sensor(h) => h.set_sensor_filters(list).ok()?,
            Handler::Gps(h) => h.set_sensor_filters(list).ok()?,
            Handler::Camera(h) => h.set_sensor_filters(list).ok()?,
            Handler::Lidar(h) => h.set_sensor_filters(list).ok()?,
            _ => return None,
        }
    }
    Some(handler)
}

fn open_kind(
    config: &Value,
    rate: f64,
    topic: &str,
    frame: &str,
    size: impl Fn(&str) -> Option<u32>,
) -> Option<Handler> {
    Some(match text(config, "kind")? {
        "clock" => Handler::Clock(ClockHandler::new(rate, topic).ok()?),
        "body" => {
            let world = match config.get("worldFrame") {
                Some(v) => v.as_str()?,
                None => "world",
            };
            Handler::Body(
                BodyHandler::with_world_frame(rate, text(config, "name")?, topic, world).ok()?,
            )
        }
        "tf" => Handler::Tf(tf_handler(rate, config)?),
        "sensor" => {
            let axis = match text(config, "axis")? {
                "acceleration" => Axis3::Acceleration,
                "angularVelocity" => Axis3::AngularVelocity,
                "magneticField" => Axis3::MagneticField,
                _ => return None,
            };
            Handler::Sensor(SensorHandler::new(axis, rate, frame, topic).ok()?)
        }
        "gps" => Handler::Gps(
            GpsHandler::new(rate, frame, topic, vec3(triple(config, "reference")?)).ok()?,
        ),
        "camera" => Handler::Camera(
            CameraHandler::new(rate, frame, topic, size("width")?, size("height")?).ok()?,
        ),
        "lidar" => {
            let kind = match text(config, "message")? {
                "pointCloud2" => LidarMessage::PointCloud2,
                "laserScan" => LidarMessage::LaserScan,
                _ => return None,
            };
            Handler::Lidar(
                LidarHandler::new(
                    kind,
                    rate,
                    num(config, "sensorRate")?,
                    frame,
                    topic,
                    size("width")?,
                    size("height")?,
                    num(config, "hfov")? as f32,
                    num(config, "maxDistance")?,
                )
                .ok()?,
            )
        }
        "robotModel" => Handler::Model(match text(config, "urdf") {
            Some(urdf) => RobotModelHandler::from_urdf(
                urdf,
                text(config, "directory").unwrap_or(""),
                topic,
                config
                    .get("compiledQuirks")
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
            )
            .ok()?,
            None => RobotModelHandler::new(text(config, "model")?, topic),
        }),
        "driverInputs" => Handler::Driver(DriverInputsHandler::new(rate, topic).ok()?),
        "viper" => Handler::Viper(ViperHandler::new(rate, topic).ok()?),
        _ => return None,
    })
}

/// Open a handler described by the JSON in INPUT (`[json length][json]`). Returns its id, or 0.
#[no_mangle]
pub extern "C" fn ros_handler_open() -> u32 {
    let Some(handler) = INPUT.with_borrow(|b| split(b).and_then(|(config, _)| open(&config)))
    else {
        return 0;
    };
    HANDLERS.with_borrow_mut(|handlers| {
        let slot = match handlers.iter().position(Option::is_none) {
            Some(i) => i,
            None if handlers.len() < MAX_HANDLERS => {
                handlers.push(None);
                handlers.len() - 1
            }
            None => return 0,
        };
        handlers[slot] = Some(handler);
        slot as u32 + 1
    })
}

/// ChROSHandler::Initialize of the handler ID: INPUT holds the JSON
/// `{endpoints: [{topic, type, reliable, latched, depth, subscribe}]}`, or
/// `{error}` with the missing filter or "config". Returns its length, or 0
/// for an unknown handler.
#[no_mangle]
pub extern "C" fn ros_handler_initialize(id: u32) -> usize {
    let result = HANDLERS.with_borrow(|handlers| {
        let h = handlers.get(id.checked_sub(1)? as usize)?.as_ref()?;
        Some(h.initialize())
    });
    let json = match result {
        None => return 0,
        Some(Ok(endpoints)) => {
            let list = endpoints.into_iter().map(|e| {
                let mut fields = vec![
                    ("topic", Value::Str(e.topic)),
                    ("type", Value::Str(e.type_name.to_owned())),
                    ("subscribe", Value::Bool(e.subscribe)),
                ];
                fields.extend(qos_json(e.qos));
                Value::object(fields)
            });
            Value::object(vec![("endpoints", Value::Array(list.collect()))])
        }
        Some(Err(e)) => Value::object(vec![(
            "error",
            Value::Str(match e {
                HandlerError::MissingFilter(name) => name.to_owned(),
                _ => "config".to_owned(),
            }),
        )]),
    };
    let out = json.to_text().into_bytes();
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}

#[no_mangle]
pub extern "C" fn ros_handler_close(id: u32) {
    HANDLERS.with_borrow_mut(|handlers| {
        if let Some(slot) = id.checked_sub(1).and_then(|i| handlers.get_mut(i as usize)) {
            *slot = None;
        }
    });
}

fn qos_json(qos: Qos) -> Vec<(&'static str, Value)> {
    vec![
        ("reliable", Value::Bool(qos.reliable)),
        ("latched", Value::Bool(qos.latched)),
        ("depth", Value::Int(qos.depth.into())),
    ]
}

fn answer(extra: Vec<(&'static str, Value)>, publications: Vec<Publication>) -> usize {
    let mut meta = Vec::new();
    let mut payload = Vec::new();
    for p in publications {
        let mut fields = vec![
            ("topic", Value::Str(p.topic)),
            ("type", Value::Str(p.type_name.to_owned())),
            ("length", Value::Int(p.bytes.len() as i64)),
        ];
        fields.extend(qos_json(p.qos));
        meta.push(Value::object(fields));
        payload.extend(p.bytes);
    }
    let mut fields = vec![("publications", Value::Array(meta))];
    fields.extend(extra);
    let json = Value::object(fields).to_text().into_bytes();
    let mut out = (json.len() as u32).to_le_bytes().to_vec();
    out.extend(json);
    out.extend(payload);
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}

/// Extra JSON fields of the answer, and the publications.
type Outcome = (Vec<(&'static str, Value)>, Vec<Publication>);

fn run(
    handler: &mut Handler,
    time: f64,
    dt: f64,
    call: &Value,
    payload: &[u8],
    matched: usize,
) -> Result<Outcome, HandlerError> {
    let bad = HandlerError::InvalidSample;
    let subscribers = num(call, "subscribers").map_or(matched, |n| n as usize);
    let none = Vec::new();
    Ok(match handler {
        Handler::Clock(h) => (none, h.advance(time, dt)?.into_iter().collect()),
        Handler::Body(h) => {
            let b = call.get("body").ok_or(bad.clone())?;
            let state = BodyState {
                position: triple(b, "position").ok_or(bad.clone())?,
                rotation: quad(b, "rotation").ok_or(bad.clone())?,
                linear_velocity: triple(b, "linearVelocity").ok_or(bad.clone())?,
                angular_velocity: triple(b, "angularVelocity").ok_or(bad.clone())?,
                linear_acceleration: triple(b, "linearAcceleration").ok_or(bad.clone())?,
                angular_acceleration: triple(b, "angularAcceleration").ok_or(bad.clone())?,
            };
            (none, h.advance(time, dt, &state)?)
        }
        Handler::Tf(h) if call.get("bodies").is_some() => {
            let bodies = call
                .get("bodies")
                .and_then(Value::as_array)
                .ok_or(bad.clone())?
                .iter()
                .map(frame_of)
                .collect::<Option<Vec<_>>>()
                .ok_or(bad.clone())?;
            (
                none,
                h.advance_bodies(time, dt, &bodies)?.into_iter().collect(),
            )
        }
        Handler::Tf(h) => {
            let mut transforms = Vec::new();
            for t in call
                .get("transforms")
                .and_then(Value::as_array)
                .ok_or(bad.clone())?
            {
                transforms.push(Transform {
                    parent_frame: text(t, "parent").ok_or(bad.clone())?.to_owned(),
                    child_frame: text(t, "child").ok_or(bad.clone())?.to_owned(),
                    translation: triple(t, "translation").ok_or(bad.clone())?,
                    rotation: quad(t, "rotation").ok_or(bad.clone())?,
                });
            }
            (
                none,
                h.advance(time, dt, &transforms)?.into_iter().collect(),
            )
        }
        Handler::Sensor(h) => {
            let sample = triple(call, "sample").map(vec3);
            (none, h.advance(time, dt, sample)?.into_iter().collect())
        }
        Handler::Gps(h) => {
            let fix = call.get("fix").and_then(|f| {
                Some(GpsFix {
                    latitude: num(f, "latitude")?,
                    longitude: num(f, "longitude")?,
                    altitude: num(f, "altitude")?,
                    time: num(f, "time")?,
                })
            });
            (none, h.advance(time, dt, fix)?.into_iter().collect())
        }
        Handler::Camera(h) => {
            let data = (!payload.is_empty()).then_some(payload);
            let dimensions = if call.get("width").is_some() || call.get("height").is_some() {
                let dimension = |key| {
                    let n = num(call, key)?;
                    (n == f64::from(n as u32)).then_some(n as u32)
                };
                Some((
                    dimension("width").ok_or(bad.clone())?,
                    dimension("height").ok_or(bad.clone())?,
                ))
            } else {
                None
            };
            let acquired = optional_number(call, "acquisitionTime", time)?;
            (
                none,
                h.advance_frame(time, dt, data, subscribers, acquired, dimensions)?
                    .into_iter()
                    .collect(),
            )
        }
        Handler::Lidar(h) => {
            if !payload.len().is_multiple_of(4) {
                return Err(bad);
            }
            let acquired = optional_number(call, "acquisitionTime", time)?;
            let values = floats(payload);
            let publication = if call.get("row").is_some() {
                let row = (!values.is_empty()).then(|| values.split_at(values.len() / 2));
                let window = optional_number(call, "collectionWindow", 0.)?;
                h.advance_scan_frame(time, dt, row, subscribers, acquired, window)?
            } else {
                let compacted = match call.get("compacted") {
                    None => false,
                    Some(v) => v.as_bool().ok_or(bad)?,
                };
                let cloud = (compacted || !values.is_empty()).then_some(values.as_slice());
                h.advance_cloud_frame(time, dt, cloud, subscribers, acquired, compacted)?
            };
            (none, publication.into_iter().collect())
        }
        Handler::Model(h) => (none, h.advance()?.into_iter().collect()),
        Handler::Driver(h) => {
            let inputs = h.advance(time, dt)?;
            let value = inputs.map_or(Value::Null, |i| {
                Value::Array(i.into_iter().map(Value::Float).collect())
            });
            (vec![("inputs", value)], Vec::new())
        }
        Handler::Viper(h) => {
            let pair =
                |(a, w): (f64, u8)| Value::Array(vec![Value::Float(a), Value::Int(w.into())]);
            let value = h.advance(time, dt)?.map_or(Value::Null, |a| {
                Value::object(vec![
                    (
                        "steering",
                        Value::Array(
                            a.steering
                                .into_iter()
                                .map(|(angle, wheel)| {
                                    Value::Array(vec![
                                        Value::Float(angle),
                                        wheel.map_or(Value::Null, |w| Value::Int(w.into())),
                                    ])
                                })
                                .collect(),
                        ),
                    ),
                    ("lifting", Value::Float(a.lifting)),
                    (
                        "stallTorque",
                        Value::Array(
                            a.stall_torque
                                .into_iter()
                                .map(|(t, w)| pair((t, w)))
                                .collect(),
                        ),
                    ),
                    (
                        "noLoadSpeed",
                        Value::Array(
                            a.no_load_speed
                                .into_iter()
                                .map(|(t, w)| pair((t, w)))
                                .collect(),
                        ),
                    ),
                ])
            });
            (vec![("actions", value)], Vec::new())
        }
    })
}

/// Advance a handler with the call in INPUT (`[json length][json][payload]`).
/// Returns the length of the answer in INPUT, or 0 when the input is refused.
#[no_mangle]
pub extern "C" fn ros_handler_advance(id: u32) -> usize {
    let input = INPUT.with_borrow(|b| b.clone());
    let Some((call, payload)) = split(&input) else {
        return 0;
    };
    let Some(time) = num(&call, "time") else {
        return 0;
    };
    let dt = num(&call, "dt").unwrap_or(0.);
    let result = HANDLERS.with_borrow_mut(|handlers| {
        let handler = handlers.get_mut(id.checked_sub(1)? as usize)?.as_mut()?;
        Some(run(handler, time, dt, &call, payload, 1))
    });
    match result {
        Some(Ok((extra, publications))) => answer(extra, publications),
        _ => 0,
    }
}

/// Give a subscribing handler the CDR bytes of a sample in INPUT.
#[no_mangle]
pub extern "C" fn ros_handler_receive(id: u32) -> bool {
    let bytes = INPUT.with_borrow(|b| b.clone());
    HANDLERS
        .with_borrow_mut(|handlers| {
            match handlers.get_mut(id.checked_sub(1)? as usize)?.as_mut()? {
                Handler::Driver(h) => h.receive(&bytes).ok(),
                Handler::Viper(h) => h.receive(&bytes).ok(),
                _ => None,
            }
        })
        .is_some()
}

impl RosHandler for Handler {
    fn update_rate(&self) -> f64 {
        self.inner().update_rate()
    }
    fn tick_count(&self) -> u64 {
        self.inner().tick_count()
    }
    fn initialize(&self) -> Result<Vec<Endpoint>, HandlerError> {
        self.inner().initialize()
    }
    fn subscription(&self) -> Option<&str> {
        self.inner().subscription()
    }
    fn receive(&mut self, bytes: &[u8]) -> Result<(), HandlerError> {
        match self {
            Handler::Driver(h) => h.receive(bytes),
            Handler::Viper(h) => h.receive(bytes),
            _ => Err(HandlerError::Config),
        }
    }
}

impl Handler {
    fn inner(&self) -> &dyn RosHandler {
        match self {
            Handler::Clock(h) => h,
            Handler::Body(h) => h,
            Handler::Tf(h) => h,
            Handler::Sensor(h) => h,
            Handler::Gps(h) => h,
            Handler::Camera(h) => h,
            Handler::Lidar(h) => h,
            Handler::Model(h) => h,
            Handler::Driver(h) => h,
            Handler::Viper(h) => h,
        }
    }
}

/// A ChROSManager of the handlers moved into it, on a node of wasm/net.rs.
struct Manager {
    node: u32,
    manager: RosManager<Handler>,
}

const MAX_MANAGERS: usize = 64;

thread_local! {
    static MANAGERS: RefCell<Vec<Option<Manager>>> = const { RefCell::new(Vec::new()) };
}

fn with_manager<T>(id: u32, f: impl FnOnce(&mut Manager) -> Option<T>) -> Option<T> {
    MANAGERS.with_borrow_mut(|m| f(m.get_mut(id.checked_sub(1)? as usize)?.as_mut()?))
}

/// Open a manager for the node NODE (an id of net_open). INPUT holds the
/// node name, empty for "chrono_ros_node". Returns the manager id, or 0.
#[no_mangle]
pub extern "C" fn ros_manager_open(node: u32) -> u32 {
    let name = INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        Some(if text.is_empty() {
            RosManager::<Handler>::DEFAULT_NAME.to_owned()
        } else {
            text.to_owned()
        })
    });
    let Some(manager) = name.and_then(|n| RosManager::new(&n).ok()) else {
        return 0;
    };
    if super::net::with(node, |_| ()).is_none() {
        return 0;
    }
    MANAGERS.with_borrow_mut(|managers| {
        let slot = match managers.iter().position(Option::is_none) {
            Some(i) => i,
            None if managers.len() < MAX_MANAGERS => {
                managers.push(None);
                managers.len() - 1
            }
            None => return 0,
        };
        managers[slot] = Some(Manager { node, manager });
        slot as u32 + 1
    })
}

#[no_mangle]
pub extern "C" fn ros_manager_close(id: u32) {
    MANAGERS.with_borrow_mut(|managers| {
        if let Some(slot) = id.checked_sub(1).and_then(|i| managers.get_mut(i as usize)) {
            *slot = None;
        }
    });
}

/// ChROSManager::RegisterHandler: move the handler HANDLER (an id of
/// ros_handler_open) into the manager. Returns its index, or -1 with the
/// handler left open.
#[no_mangle]
pub extern "C" fn ros_manager_register(id: u32, handler: u32) -> i32 {
    let Some(slot) = handler.checked_sub(1) else {
        return -1;
    };
    let Some(taken) = HANDLERS.with_borrow_mut(|h| h.get_mut(slot as usize)?.take()) else {
        return -1;
    };
    let mut back = Some(taken);
    let index = with_manager(id, |m| {
        let node = m.node;
        let manager = &mut m.manager;
        super::net::with(node, |n| manager.register(n, back.take()?).ok())?
    });
    if let Some(h) = back {
        HANDLERS.with_borrow_mut(|handlers| handlers[slot as usize] = Some(h));
    }
    index.map_or(-1, |i| i as i32)
}

/// ChROSManager::Initialize. Returns 1, or 0 when the node refuses a subscription.
#[no_mangle]
pub extern "C" fn ros_manager_initialize(id: u32) -> u32 {
    with_manager(id, |m| {
        let manager = &mut m.manager;
        super::net::with(m.node, |n| manager.initialize(n).ok())?
    })
    .map_or(0, |()| 1)
}

/// ChROSManager::IsInitialized.
#[no_mangle]
pub extern "C" fn ros_manager_initialized(id: u32) -> u32 {
    with_manager(id, |m| Some(u32::from(m.manager.is_initialized()))).unwrap_or(0)
}

/// ChROSManager::SetChannelCapacity in bytes, each at most
/// `WASM_CAPACITY` of wasm/net.rs. Returns 1, or 0 with nothing changed
/// after initialize or for a limit that the node refuses.
#[no_mangle]
pub extern "C" fn ros_manager_capacity(id: u32, sim_to_node: f64, node_to_sim: f64) -> u32 {
    let most = super::net::WASM_CAPACITY as f64;
    let limit = |v: f64| (v >= 0. && v <= most).then_some(v as usize);
    let (Some(out), Some(inbound)) = (limit(sim_to_node), limit(node_to_sim)) else {
        return 0;
    };
    with_manager(id, |m| {
        let manager = &m.manager;
        super::net::with(m.node, |n| {
            manager.set_channel_capacity(n, out, inbound).ok()
        })?
    })
    .map_or(0, |()| 1)
}

/// A ChROSSubscription on a node of wasm/net.rs.
struct Subscription {
    node: u32,
    subscription: RosSubscription,
}

const MAX_SUBSCRIPTIONS: usize = 256;

thread_local! {
    static SUBSCRIPTIONS: RefCell<Vec<Option<Subscription>>> = const { RefCell::new(Vec::new()) };
}

/// ChROSBridge::CreateSubscription on the node NODE with a queue depth.
/// INPUT holds `[topic length u16][topic][type name]` in UTF-8. Returns the
/// subscription id, or 0 with the node unchanged.
#[no_mangle]
pub extern "C" fn ros_subscription_open(node: u32, depth: u32) -> u32 {
    let names = INPUT.with_borrow(|b| {
        let n = usize::from(u16::from_le_bytes(b.get(..2)?.try_into().ok()?));
        let topic = std::str::from_utf8(b.get(2..2 + n)?).ok()?.to_owned();
        let type_name = std::str::from_utf8(b.get(2 + n..)?).ok()?.to_owned();
        Some((topic, type_name))
    });
    let Some((topic, type_name)) = names else {
        return 0;
    };
    let depth = depth.min(u32::from(u16::MAX)) as u16;
    SUBSCRIPTIONS.with_borrow_mut(|subs| {
        let slot = match subs.iter().position(Option::is_none) {
            Some(i) => i,
            None if subs.len() < MAX_SUBSCRIPTIONS => {
                subs.push(None);
                subs.len() - 1
            }
            None => return 0,
        };
        let qos = Qos::new(true, false, depth);
        let Some(Ok(subscription)) =
            super::net::with(node, |n| RosSubscription::new(n, &topic, &type_name, qos))
        else {
            return 0;
        };
        subs[slot] = Some(Subscription { node, subscription });
        slot as u32 + 1
    })
}

fn with_subscription<T>(id: u32, f: impl FnOnce(&mut Subscription) -> Option<T>) -> Option<T> {
    SUBSCRIPTIONS.with_borrow_mut(|s| f(s.get_mut(id.checked_sub(1)? as usize)?.as_mut()?))
}

/// The ProcessIncoming of one subscription: the received samples of its
/// topic go to INPUT as `[count u32]` then `[from u32][length u32][bytes]`
/// each. Returns the length of INPUT, or 0 for an unknown subscription or
/// node.
#[no_mangle]
pub extern "C" fn ros_subscription_poll(id: u32) -> usize {
    let out = with_subscription(id, |s| {
        let sub = &mut s.subscription;
        super::net::with(s.node, |n| {
            let mut out = vec![0; 4];
            let count = sub.process_incoming(n, |sample| {
                out.extend(sample.from.to_le_bytes());
                out.extend((sample.bytes.len() as u32).to_le_bytes());
                out.extend(&sample.bytes);
            });
            out[..4].copy_from_slice(&(count as u32).to_le_bytes());
            out
        })
    });
    let Some(out) = out else {
        return 0;
    };
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}

/// ChROSSubscription::GetReceivedCount, or -1.
#[no_mangle]
pub extern "C" fn ros_subscription_received(id: u32) -> f64 {
    with_subscription(id, |s| Some(s.subscription.received_count() as f64)).unwrap_or(-1.)
}

/// Close the subscription and withdraw its topic from the node.
#[no_mangle]
pub extern "C" fn ros_subscription_close(id: u32) {
    let taken = SUBSCRIPTIONS.with_borrow_mut(|subs| {
        id.checked_sub(1)
            .and_then(|i| subs.get_mut(i as usize))
            .and_then(Option::take)
    });
    if let Some(s) = taken {
        super::net::with(s.node, |n| s.subscription.unsubscribe(n));
    }
}

/// ChROSManager::Update with INPUT `[json length][json][payloads]`; the JSON
/// is `{time, dt, inputs}` with one advance input of createRosHandler for
/// each handler (an omitted tail is `{}`), and `payload` the byte length of
/// its part of the payloads. Camera and lidar handlers take the subscriber
/// count of their topic from the node unless the input gives `subscribers`. The answer in INPUT is the JSON `{alive, ticks,
/// rates, outputs}` with the tick counts, update rates and the driver inputs
/// or Viper actions of each handler. Returns its length, or 0 when the
/// update is refused (before initialize, a bad input or a handler error).
#[no_mangle]
pub extern "C" fn ros_manager_update(id: u32) -> usize {
    let input = INPUT.with_borrow(|b| b.clone());
    let Some((call, mut payload)) = split(&input) else {
        return 0;
    };
    let (Some(time), Some(inputs)) = (
        num(&call, "time"),
        call.get("inputs").and_then(Value::as_array),
    ) else {
        return 0;
    };
    let dt = num(&call, "dt").unwrap_or(0.);
    let empty = Value::object(vec![]);
    let answer = with_manager(id, |m| {
        let manager = &mut m.manager;
        if inputs.len() > manager.handlers().len() {
            return None;
        }
        let mut parts = Vec::with_capacity(inputs.len());
        for input in inputs {
            let n = num(input, "payload").unwrap_or(0.);
            if !(0. ..=payload.len() as f64).contains(&n) || n.fract() != 0. {
                return None;
            }
            let (part, rest) = payload.split_at(n as usize);
            parts.push(part);
            payload = rest;
        }
        let mut outputs = vec![Value::Null; manager.handlers().len()];
        let alive = super::net::with(m.node, |node| {
            manager.update(node, |i, h, node| {
                let input = inputs.get(i).unwrap_or(&empty);
                let part = parts.get(i).copied().unwrap_or_default();
                // ChROSPublisher::GetSubscriptionCount of the node.
                let matched = match h {
                    Handler::Camera(c) => node.subscriber_count(c.topic()),
                    Handler::Lidar(l) => node.subscriber_count(l.topic()),
                    _ => 1,
                };
                let (extra, publications) = run(h, time, dt, input, part, matched)?;
                if let Some((_, value)) = extra.into_iter().next() {
                    outputs[i] = value;
                }
                Ok(publications)
            })
        })?
        .ok()?;
        let handlers = manager.handlers();
        Some(Value::object(vec![
            ("alive", Value::Bool(alive)),
            (
                "ticks",
                Value::Array(
                    handlers
                        .iter()
                        .map(|h| Value::Int(h.tick_count() as i64))
                        .collect(),
                ),
            ),
            (
                "rates",
                Value::Array(
                    handlers
                        .iter()
                        .map(|h| Value::Float(h.update_rate()))
                        .collect(),
                ),
            ),
            ("outputs", Value::Array(outputs)),
        ]))
    });
    match answer {
        Some(json) => answer_json(json),
        None => 0,
    }
}

fn answer_json(json: Value) -> usize {
    let text = json.to_text().into_bytes();
    let mut out = (text.len() as u32).to_le_bytes().to_vec();
    out.extend(text);
    let len = out.len();
    INPUT.with(|slot| slot.replace(out));
    len
}
