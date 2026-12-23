//! ChSensorManager, the filter list of ChSensor, the random stream keys and
//! the SPH sprites for JavaScript. Sensors are made in a pending pool, given
//! filters and then moved into a manager by [manager_add], as a C++ program
//! builds a sensor and hands its pointer to AddSensor.

use super::{
    geometry::{DATA, INPUT},
    sensors::{dynamic_sensor, sensor_bodies},
    WORLD,
};
use crate::{
    assets::VisualChannels,
    math::{Frame, Vec3},
    rays::{Mesh, Ray},
    sensor::{
        base::{BufferKind, Filter, FilterKind, Sensor},
        fsi_render::{
            estimate_render_count_with, sprite_instances, MAX_SPRITES, MAX_SPRITE_SHAPES,
        },
        graph::{initialize_filter, GraphError, SensorClass},
        manager::{make_rng_stream_id, AddError, RngError},
        DynamicSensor, FsiSphRenderOptions, ManagedSensor, RenderedSensor, RngUsage, SensorManager,
        SpriteShape,
    },
    surface::TriangleMesh,
};
use std::{cell::RefCell, sync::Arc};

/// The most managers that exist at once.
pub const MAX_MANAGERS: usize = 64;
/// The most sensors of the pending pool and of each manager here.
pub const MAX_WASM_SENSORS: usize = 4096;
/// The bytes that the filters of all sensors may take: 64 bytes for each
/// filter plus its name. Keeps the filter lists below 32 MiB.
pub const FILTER_BUDGET: usize = 32 << 20;
/// The SPH sources that all managers may hold, in units: one for each
/// marker and four for each vertex or face of a sprite template (a mesh
/// keeps normals and a bounding volume tree beside them). Keeps the sources
/// below about 32 MiB, so that repeated attachments stay bounded.
pub const FSI_BUDGET: usize = 1 << 20;

fn fsi_units(markers: usize, shapes: &[SpriteShape]) -> usize {
    shapes.iter().fold(markers, |n, s| {
        n.saturating_add(4usize.saturating_mul(s.mesh.vertices().len() + s.mesh.faces().len()))
    })
}

// The units that the SPH sources of all managers hold, without those of
// the source `skip` of the manager `h`.
fn fsi_held(skip: Option<(i32, i32)>) -> usize {
    MANAGERS.with_borrow(|list| {
        let mut n = 0usize;
        for (h, m) in list.iter().enumerate() {
            for s in m.iter().flat_map(|m| m.fsi_sph_sources()) {
                if skip != Some((h as i32, s.id)) {
                    n = n.saturating_add(fsi_units(s.positions().len(), &s.options.sprite_shapes));
                }
            }
        }
        n
    })
}

enum Pending {
    Dynamic(Box<DynamicSensor>),
    Rendered(RenderedSensor),
    /// Moved into a manager.
    Added,
}

impl Pending {
    fn base(&self) -> Option<&Sensor> {
        match self {
            Pending::Dynamic(s) => Some(s.base()),
            Pending::Rendered(s) => Some(s.base()),
            Pending::Added => None,
        }
    }
    fn base_mut(&mut self) -> Option<&mut Sensor> {
        match self {
            Pending::Dynamic(s) => Some(s.base_mut()),
            Pending::Rendered(s) => Some(s.base_mut()),
            Pending::Added => None,
        }
    }
}

thread_local! {
    static MANAGERS: RefCell<Vec<Option<SensorManager>>> = const { RefCell::new(Vec::new()) };
    static PENDING: RefCell<Vec<Pending>> = const { RefCell::new(Vec::new()) };
    static BUDGET: RefCell<usize> = const { RefCell::new(0) };
}

fn cost(s: &Sensor) -> usize {
    s.filter_list().map(|f| 64 + f.name().len()).sum()
}

fn with_manager<T>(h: i32, f: impl FnOnce(&mut SensorManager) -> T) -> Option<T> {
    MANAGERS.with_borrow_mut(|m| m.get_mut(usize::try_from(h).ok()?)?.as_mut().map(f))
}

/// A manager with the C++ defaults. Returns its handle or -1 past
/// [MAX_MANAGERS].
#[no_mangle]
pub extern "C" fn manager_new() -> i32 {
    MANAGERS.with_borrow_mut(|list| {
        let slot = list.iter().position(Option::is_none);
        if slot.is_none() && list.len() >= MAX_MANAGERS {
            return -1;
        }
        let Some(m) = SensorManager::new() else {
            return -1;
        };
        match slot {
            Some(i) => {
                list[i] = Some(m);
                i as i32
            }
            None => {
                list.push(Some(m));
                list.len() as i32 - 1
            }
        }
    })
}

/// `~ChSensorManager`: frees the manager id. Returns whether the handle was live.
#[no_mangle]
pub extern "C" fn manager_free(h: i32) -> bool {
    let freed = MANAGERS.with_borrow_mut(|m| m.get_mut(usize::try_from(h).ok()?)?.take());
    freed.is_some_and(|m| {
        let used: usize = (0..m.num_sensors())
            .filter_map(|i| m.sensor(i))
            .map(cost)
            .sum();
        BUDGET.with_borrow_mut(|b| *b = b.saturating_sub(used));
        true
    })
}

/// The manager id of the random streams, or -1.
#[no_mangle]
pub extern "C" fn manager_rng_id(h: i32) -> i32 {
    with_manager(h, |m| m.rng_manager_id() as i32).unwrap_or(-1)
}

/// Set 0 `SetMaxEngines`, 1 `SetRayRecursions`, 2 `SetVerbose`, 3
/// `SetDebug`, 4 compiled quirks. Returns 1 when taken, 0 when ignored as
/// in C++, -1 for a bad handle or setting.
#[no_mangle]
pub extern "C" fn manager_set(h: i32, what: u32, value: i32) -> i32 {
    with_manager(h, |m| match what {
        0 => i32::from(m.set_max_engines(value)),
        1 => i32::from(m.set_ray_recursions(value)),
        2 => {
            m.set_verbose(value != 0);
            1
        }
        3 => {
            m.set_debug(value != 0);
            1
        }
        4 => {
            m.set_compiled_quirks(value != 0);
            1
        }
        _ => -1,
    })
    .unwrap_or(-1)
}

/// Get 0 `GetMaxEngines`, 1 `GetRayRecursions`, 2 `GetVerbose`, 3 debug,
/// 4 the number of sensors, 5 `GetNumEngines`, 6 the device count, 7 the
/// reconstructions. -1 for a bad handle or setting.
#[no_mangle]
pub extern "C" fn manager_get(h: i32, what: u32) -> i32 {
    with_manager(h, |m| match what {
        0 => m.max_engines() as i32,
        1 => m.ray_recursions() as i32,
        2 => i32::from(m.verbose()),
        3 => i32::from(m.debug()),
        4 => m.num_sensors() as i32,
        5 => m.num_engines() as i32,
        6 => m.device_list().len() as i32,
        7 => m.num_reconstructions() as i32,
        _ => -1,
    })
    .unwrap_or(-1)
}

/// `SetDeviceList` from the integers in DATA; `GetDeviceList` into DATA.
/// Returns the device count, or -1 with the list unchanged.
#[no_mangle]
pub extern "C" fn manager_devices(h: i32, set: bool) -> i32 {
    let ids = DATA.with_borrow(|d| {
        d.iter()
            .map(|&v| (v >= 0. && v <= f64::from(u32::MAX) && v.fract() == 0.).then_some(v as u32))
            .collect::<Option<Vec<_>>>()
    });
    with_manager(h, |m| {
        if set && !ids.is_some_and(|ids| m.set_device_list(&ids)) {
            return -1;
        }
        let list: Vec<f64> = m.device_list().iter().map(|&d| f64::from(d)).collect();
        let n = list.len() as i32;
        DATA.with_borrow_mut(|d| *d = list);
        n
    })
    .unwrap_or(-1)
}

/// `GetEngine`: DATA holds its device and the indices of its sensors.
/// Returns the count of values, or -1.
#[no_mangle]
pub extern "C" fn manager_engine(h: i32, engine: usize) -> i32 {
    with_manager(h, |m| {
        let e = m.engine(engine)?;
        let mut v = vec![f64::from(e.device)];
        v.extend(e.sensors.iter().map(|&s| s as f64));
        let n = v.len() as i32;
        DATA.with_borrow_mut(|d| *d = v);
        Some(n)
    })
    .flatten()
    .unwrap_or(-1)
}

fn pend(sensor: Pending) -> i32 {
    let used = sensor.base().map_or(0, cost);
    PENDING.with_borrow_mut(|p| {
        if p.len() >= MAX_WASM_SENSORS || BUDGET.with_borrow(|b| b + used > FILTER_BUDGET) {
            return -1;
        }
        BUDGET.with_borrow_mut(|b| *b += used);
        p.push(sensor);
        p.len() as i32 - 1
    })
}

/// A pending dynamic sensor with the codes and DATA of `dynamics_add`;
/// without `access` it holds only its update filter. Returns its id or -1.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sensor_new_dynamic(
    kind: u32,
    axis: u32,
    parent: usize,
    rate: f32,
    time: f64,
    window: f32,
    lag: f32,
    quirks: bool,
    noise: u32,
    seed: u32,
    access: bool,
) -> i32 {
    dynamic_sensor(
        kind,
        axis,
        parent,
        [rate, window, lag],
        time,
        quirks,
        noise,
        seed,
        access,
    )
    .map_or(-1, |s| pend(Pending::Dynamic(Box::new(s))))
}

const CLASSES: [SensorClass; 12] = [
    SensorClass::Gps,
    SensorClass::Accelerometer,
    SensorClass::Gyroscope,
    SensorClass::Magnetometer,
    SensorClass::Tachometer,
    SensorClass::Camera,
    SensorClass::PhysCamera,
    SensorClass::Depth,
    SensorClass::Normal,
    SensorClass::Segmentation,
    SensorClass::Lidar,
    SensorClass::Radar,
];

/// A pending rendered sensor of class 5 camera, 6 physical camera, 7 depth,
/// 8 normal, 9 segmentation, 10 lidar or 11 radar, at the identity offset.
/// Returns its id or -1.
#[no_mangle]
pub extern "C" fn sensor_new_rendered(
    class: u32,
    parent: usize,
    rate: f32,
    time: f64,
    window: f32,
    lag: f32,
) -> i32 {
    let Some(&class) = CLASSES.get(class as usize) else {
        return -1;
    };
    let sensor = Sensor::new(parent, rate, Frame::IDENTITY, time).and_then(|mut b| {
        (b.set_collection_window(window) && b.set_lag(lag)).then_some(())?;
        RenderedSensor::new(class, b)
    });
    sensor.map_or(-1, |s| pend(Pending::Rendered(s)))
}

/// The filter of a code: 0 to 34 in the order of [FilterKind::NAMED], or 100 plus the
/// buffer kind (in the order of [BufferKind::ALL]) for an access filter.
fn filter_kind(code: u32) -> Option<FilterKind> {
    match code {
        100.. => BufferKind::ALL
            .get(code as usize - 100)
            .map(|&b| FilterKind::Access(b)),
        _ => FilterKind::NAMED.get(code as usize).copied(),
    }
}

fn filter_code(kind: FilterKind) -> f64 {
    match kind {
        FilterKind::Access(b) => {
            100. + BufferKind::ALL.iter().position(|&x| x == b).unwrap_or(0) as f64
        }
        k => FilterKind::NAMED.iter().position(|&x| x == k).unwrap_or(0) as f64,
    }
}

/// `PushFilter` (or `PushFilterFront`) of a filter code (see [filter_kind])
/// on a pending sensor; `named` takes the name from INPUT. Returns 1 when
/// pushed, 0 when the list refuses it (locked or [crate::sensor::base::MAX_FILTERS] full) and -1
/// for a bad id, code or name or past [FILTER_BUDGET].
#[no_mangle]
pub extern "C" fn sensor_push(id: usize, code: u32, front: bool, named: bool) -> i32 {
    let Some(kind) = filter_kind(code) else {
        return -1;
    };
    let filter = if named {
        INPUT.with_borrow(|b| {
            std::str::from_utf8(b)
                .ok()
                .and_then(|name| Filter::named(kind, name))
        })
    } else {
        Some(Filter::new(kind))
    };
    let Some(filter) = filter else { return -1 };
    let used = 64 + filter.name().len();
    if BUDGET.with_borrow(|b| b + used > FILTER_BUDGET) {
        return -1;
    }
    PENDING.with_borrow_mut(|p| {
        let Some(base) = p.get_mut(id).and_then(Pending::base_mut) else {
            return -1;
        };
        let pushed = if front {
            base.push_filter_front(filter)
        } else {
            base.push_filter(filter)
        };
        if pushed {
            BUDGET.with_borrow_mut(|b| *b += used);
        }
        i32::from(pushed)
    })
}

/// `SetName` of a pending sensor from INPUT, or `LockFilterList` with
/// `lock`. Returns whether it was taken.
#[no_mangle]
pub extern "C" fn sensor_name(id: usize, lock: bool) -> bool {
    let name = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().map(str::to_owned));
    PENDING.with_borrow_mut(|p| {
        let Some(base) = p.get_mut(id).and_then(Pending::base_mut) else {
            return false;
        };
        if lock {
            base.lock_filter_list();
            return true;
        }
        name.is_some_and(|n| base.set_name(&n))
    })
}

/// Set on a pending sensor: 0 `SetUpdateRate` (a), 1 `SetLag` (a), 2
/// `SetCollectionWindow` (a), 3 `SetOffsetPose` (position a b c, rotation
/// d e f g), 4 `IncrementNumLaunches`. Returns whether it was taken; a
/// refused value leaves the sensor unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sensor_set(
    id: usize,
    what: u32,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
    g: f64,
) -> bool {
    PENDING.with_borrow_mut(|p| {
        let Some(base) = p.get_mut(id).and_then(Pending::base_mut) else {
            return false;
        };
        match what {
            0 => base.set_update_rate(a as f32),
            1 => base.set_lag(a as f32),
            2 => base.set_collection_window(a as f32),
            3 => base.set_offset_pose(Frame {
                position: Vec3::new(a, b, c),
                rotation: crate::math::Quat::new(d, e, f, g),
            }),
            4 => {
                base.increment_num_launches();
                true
            }
            _ => false,
        }
    })
}

fn describe(s: &Sensor) -> i32 {
    let pose = s.offset_pose();
    let mut v = vec![
        f64::from(s.rng_manager_id()),
        f64::from(s.rng_sensor_ordinal()),
        f64::from(u8::from(s.filter_list_locked())),
        f64::from(s.num_launches()),
        f64::from(s.update_rate()),
        f64::from(s.lag()),
        f64::from(s.collection_window()),
        s.parent() as f64,
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.rotation.w,
        pose.rotation.x,
        pose.rotation.y,
        pose.rotation.z,
        s.num_filters() as f64,
    ];
    for f in s.filter_list() {
        v.extend([filter_code(f.kind()), f64::from(f.rng_stream_index())]);
    }
    let n = v.len() as i32;
    DATA.with_borrow_mut(|d| *d = v);
    n
}

/// The state of a sensor: of pending sensor `index` when `h` is -1, else of
/// sensor `index` of manager `h`. DATA holds the manager id, the ordinal,
/// the lock, the launch count, rate, lag, window, the parent, the offset
/// position and wxyz rotation, the filter count and a code and a stream
/// index for each filter. INPUT receives the name.
/// Returns the count, or -1.
#[no_mangle]
pub extern "C" fn sensor_describe(h: i32, index: usize) -> i32 {
    let named = |s: &Sensor| {
        INPUT.with_borrow_mut(|b| *b = s.name().as_bytes().to_vec());
        describe(s)
    };
    if h == -1 {
        return PENDING.with_borrow(|p| p.get(index).and_then(Pending::base).map_or(-1, named));
    }
    with_manager(h, |m| m.sensor(index).map_or(-1, named)).unwrap_or(-1)
}

fn add_code(e: &AddError) -> i32 {
    match e {
        AddError::Full => -2,
        AddError::LagQueue => -3,
        AddError::Graph(GraphError::NullBuffer { .. }) => -4,
        AddError::Graph(GraphError::BufferTypeMismatch { .. }) => -5,
        AddError::Graph(GraphError::SensorTypeMismatch { .. }) => -6,
        AddError::Graph(GraphError::UpdateNotFirst(_)) => -7,
        AddError::Graph(GraphError::UpdateWrongSensor(_)) => -8,
    }
}

/// `AddSensor` of pending sensor `id`. Returns its index in the manager;
/// -1 for a bad handle or a sensor that was already added (C++ ignores the
/// second addition); -2 full, -3 lag queue; -4 null buffer, -5 buffer type,
/// -6 sensor type, -7 update filter not first, -8 update filter of another
/// class. INPUT receives the message of an error. A refused sensor stays
/// pending unless the compiled quirks keep it in the manager.
#[no_mangle]
pub extern "C" fn manager_add(h: i32, id: usize) -> i32 {
    let taken = PENDING.with_borrow_mut(|p| {
        let slot = p.get_mut(id)?;
        slot.base()?;
        Some(std::mem::replace(slot, Pending::Added))
    });
    let Some(sensor) = taken else { return -1 };
    let managed = match &sensor {
        Pending::Dynamic(s) => ManagedSensor::Dynamic(s.clone()),
        Pending::Rendered(s) => ManagedSensor::Rendered(s.clone()),
        Pending::Added => return -1,
    };
    let result = with_manager(h, |m| {
        let before = m.num_sensors();
        let r = m.add_sensor(managed);
        (r, m.num_sensors() > before)
    });
    match result {
        Some((Ok(i), _)) => i as i32,
        Some((Err(e), kept)) => {
            INPUT.with_borrow_mut(|b| *b = e.to_string().into_bytes());
            if !kept {
                PENDING.with_borrow_mut(|p| p[id] = sensor);
            }
            add_code(&e)
        }
        None => {
            PENDING.with_borrow_mut(|p| p[id] = sensor);
            -1
        }
    }
}

fn split(v: u64) -> i32 {
    DATA.with_borrow_mut(|d| *d = vec![(v >> 32) as f64, (v & 0xffff_ffff) as f64]);
    1
}

fn rng_code(e: &RngError) -> i32 {
    match e {
        RngError::UsageOutOfRange => -1,
        RngError::TooManyFilters => -2,
        RngError::TooManySensors => -3,
        RngError::TooManyManagers => -4,
        RngError::NoIdentity(_) => -5,
        RngError::NoStreamIndex(_) => -6,
        RngError::UndeclaredUsage => -7,
    }
}

/// The `...AsString` functions of ChSensorUtils: `kind` 0 to 4 in the order
/// of [crate::sensor::utils::NAME_FUNCTIONS], then the ordinal of the C++
/// enum value. Returns the byte length of the text in INPUT, or -1 for a bad
/// kind.
#[no_mangle]
pub extern "C" fn sensor_enum_name(kind: u32, ordinal: u32) -> i32 {
    let Some(name) = crate::sensor::utils::NAME_FUNCTIONS.get(kind as usize) else {
        return -1;
    };
    let text = name(ordinal);
    INPUT.with_borrow_mut(|b| *b = text.as_bytes().to_vec());
    text.len() as i32
}

/// `ChFilter::Initialize` of one filter, named "F", on a sensor of class
/// `class` (0 to 11 in the order of [SensorClass::ALL]) named "S", with the
/// input buffer `input` (0 to 17 in the order of [BufferKind::ALL], 18 for
/// none). `code` is a filter code of `sensor_push`. Returns the output
/// buffer kind, -1 for a bad argument, or -2 with the error text in INPUT.
#[no_mangle]
pub extern "C" fn filter_initialize(class: u32, code: u32, input: u32) -> i32 {
    let (Some(&class), Some(kind)) = (SensorClass::ALL.get(class as usize), filter_kind(code))
    else {
        return -1;
    };
    let input = match input {
        18 => None,
        i => match BufferKind::ALL.get(i as usize) {
            Some(&b) => Some(b),
            None => return -1,
        },
    };
    match initialize_filter(kind, "F", "S", class, input) {
        Ok(b) => BufferKind::ALL
            .iter()
            .position(|&x| x == b)
            .map_or(-1, |i| i as i32),
        Err(e) => {
            INPUT.with_borrow_mut(|b| *b = e.to_string().into_bytes());
            -2
        }
    }
}

/// `MakeRngStreamId`: 1 with the high and low 32 bits in DATA, or -1 to -4
/// for the field that is out of range.
#[no_mangle]
pub extern "C" fn rng_stream_id(manager: u32, ordinal: u32, filter: u32, usage: u32) -> i32 {
    make_rng_stream_id(manager, ordinal, filter, usage).map_or_else(|e| rng_code(&e), split)
}

/// `SetRandomSeed` (`mode` 1), `ClearRandomSeed` (-1) or neither (0).
/// Returns `HasRandomSeed`.
#[no_mangle]
pub extern "C" fn rng_seed(mode: i32, seed: u32) -> bool {
    match mode {
        1 => SensorManager::set_random_seed(seed),
        -1 => SensorManager::clear_random_seed(),
        _ => {}
    }
    SensorManager::has_random_seed()
}

/// `GetDeterministicSeed` of a sensor (pending when `h` is -1) for a usage
/// (0 to 14) and a filter stream index: 1 with the high and low 32 bits in
/// DATA, 0 without a fixed seed (the C++ reads a clock), -1 to -7 for the
/// errors, -8 for a bad sensor or usage.
#[no_mangle]
pub extern "C" fn sensor_seed(h: i32, index: usize, usage: u32, filter: u32) -> i32 {
    let Some(usage) = RngUsage::from_u32(usage) else {
        return -8;
    };
    let seed = |s: &Sensor| match SensorManager::deterministic_seed(s, usage, filter) {
        Ok(Some(v)) => split(v),
        Ok(None) => 0,
        Err(e) => rng_code(&e),
    };
    if h == -1 {
        return PENDING.with_borrow(|p| p.get(index).and_then(Pending::base).map_or(-8, seed));
    }
    with_manager(h, |m| m.sensor(index).map_or(-8, seed)).unwrap_or(-8)
}

/// `Update` at `time` with the gravity and the bodies of `dynamics_update`
/// in DATA. DATA receives six values for each launch of a rendered sensor:
/// sensor index, engine, launch count, start and end of the exposure and
/// the time stamp. Returns the number of launches, or -1 with the sensors
/// unchanged.
#[no_mangle]
pub extern "C" fn manager_update(h: i32, time: f64, gx: f64, gy: f64, gz: f64) -> i32 {
    let Some(bodies) = sensor_bodies() else {
        return -1;
    };
    let launches = with_manager(h, |m| m.update(time, Vec3::new(gx, gy, gz), &bodies)).flatten();
    let Some(launches) = launches else { return -1 };
    let mut v = Vec::with_capacity(6 * launches.len());
    for l in &launches {
        v.extend([
            l.sensor as f64,
            l.engine as f64,
            f64::from(l.launched),
            l.start,
            l.end,
            f64::from(l.time_stamp),
        ]);
    }
    DATA.with_borrow_mut(|d| *d = v);
    launches.len() as i32
}

/// A rendered sensor of a manager: DATA holds its class code, engine,
/// launch count and the start of its exposure (NaN before). Returns 4 or -1.
#[no_mangle]
pub extern "C" fn manager_rendered(h: i32, index: usize) -> i32 {
    with_manager(h, |m| {
        let s = m.rendered_sensor(index)?;
        let class = CLASSES.iter().position(|&c| c == s.class())? as f64;
        let v = vec![
            class,
            s.engine() as f64,
            f64::from(s.base().num_launches()),
            s.exposure_start().unwrap_or(f64::NAN),
        ];
        DATA.with_borrow_mut(|d| *d = v);
        Some(4)
    })
    .flatten()
    .unwrap_or(-1)
}

/// `GetMostRecentBuffer` of a dynamic sensor of a manager at `time`, as
/// `dynamics_buffer`. Returns 7, or -1 for a bad sensor or one without an
/// access filter.
#[no_mangle]
pub extern "C" fn manager_buffer(h: i32, index: usize, time: f64) -> i32 {
    if !time.is_finite() {
        return -1;
    }
    let reading = with_manager(h, |m| m.most_recent_buffer(index, time)).flatten();
    let Some(r) = reading else { return -1 };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend([
            f64::from(r.launched),
            f64::from(r.time_stamp),
            f64::from(u8::from(r.values.is_some())),
        ]);
        d.extend(r.values.unwrap_or([0.; 4]));
    });
    7
}

// Sprite templates and markers from DATA, as documented at [manager_attach_fsi].
fn fsi_data(d: &[f64], budget: usize) -> Option<(f64, FsiSphRenderOptions, Vec<Vec3>)> {
    let mut rest = d;
    let mut take = |n: usize| -> Option<&[f64]> {
        let (head, tail) = rest.split_at_checked(n)?;
        rest = tail;
        Some(head)
    };
    let head = take(6)?;
    let (spacing, render, jitter, templates) = (
        head[0],
        head[1] as f32,
        [head[2], head[3], head[4]].map(|v| v as f32),
        head[5],
    );
    if !(0. ..=MAX_SPRITE_SHAPES as f64).contains(&templates) || templates.fract() != 0. {
        return None;
    }
    let count = |v: f64| (v >= 0. && v.fract() == 0. && v <= 1e7).then_some(v as usize);
    let mut shapes = Vec::new();
    let mut units = 0usize;
    for _ in 0..templates as usize {
        let h = take(6)?;
        let (scale, material, nv, nf) = (
            Vec3::new(h[0], h[1], h[2]),
            count(h[3])?,
            count(h[4])?,
            count(h[5])?,
        );
        // Refuse a template above the budget before its mesh exists.
        units = units.checked_add(4 * (nv + nf))?;
        if units > budget {
            return None;
        }
        let vertices: Vec<Vec3> = take(nv.checked_mul(3)?)?
            .chunks(3)
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        let faces = take(nf.checked_mul(3)?)?
            .chunks(3)
            .map(|f| Some([count(f[0])?, count(f[1])?, count(f[2])?]))
            .collect::<Option<Vec<_>>>()?;
        let surface = TriangleMesh::new(vertices, faces).ok()?;
        let mesh = Arc::new(Mesh::with_channels(
            &surface,
            VisualChannels::default(),
            Vec::new(),
        )?);
        shapes.push(SpriteShape {
            mesh,
            scale,
            material,
        });
    }
    drop(take);
    if !rest.len().is_multiple_of(3)
        || rest.len() / 3 > MAX_SPRITES
        || units + rest.len() / 3 > budget
    {
        return None;
    }
    let markers = rest
        .chunks(3)
        .map(|p| Vec3::new(p[0], p[1], p[2]))
        .collect();
    let options = FsiSphRenderOptions {
        sprite_shapes: shapes,
        sprite_position_jitter: jitter,
        render_particle_spacing: render,
    };
    Some((spacing, options, markers))
}

/// `AttachFsiSphSystem`. DATA holds the initial spacing of the SPH system,
/// `render_particle_spacing`, `sprite_position_jitter` (3), the number of
/// templates and for each: scale (3), first material, vertex count, face
/// count, vertices and faces; then the marker positions. Returns the handle
/// or -1 with nothing attached, also when the sources of all managers would
/// exceed [FSI_BUDGET].
#[no_mangle]
pub extern "C" fn manager_attach_fsi(h: i32) -> i32 {
    let budget = FSI_BUDGET.saturating_sub(fsi_held(None));
    let Some((spacing, options, markers)) = DATA.with_borrow(|d| fsi_data(d, budget)) else {
        return -1;
    };
    with_manager(h, |m| m.attach_fsi_sph_system(markers, spacing, options))
        .flatten()
        .unwrap_or(-1)
}

/// `DetachFsiSphSystem` (handle ≥ 0) or `ClearFsiSphSystems` (-1); with
/// `move_markers`, replace the markers of the handle by the positions in
/// DATA instead, within [MAX_SPRITES] markers and [FSI_BUDGET]. Returns
/// whether anything changed.
#[no_mangle]
pub extern "C" fn manager_fsi(h: i32, handle: i32, move_markers: bool) -> bool {
    if move_markers {
        // The new markers must fit the budget with the templates of the source.
        let budget = FSI_BUDGET.saturating_sub(fsi_held(Some((h, handle))));
        let shapes = with_manager(h, |m| {
            let s = m.fsi_sph_sources().iter().find(|s| s.id == handle)?;
            Some(fsi_units(0, &s.options.sprite_shapes))
        })
        .flatten();
        let markers: Option<Vec<Vec3>> = DATA.with_borrow(|d| {
            let n = d.len() / 3;
            let fits = shapes.is_some_and(|u| u + n <= budget);
            (d.len() % 3 == 0 && n <= MAX_SPRITES && fits)
                .then(|| d.chunks(3).map(|p| Vec3::new(p[0], p[1], p[2])).collect())
        });
        return markers
            .and_then(|p| with_manager(h, |m| m.update_fsi_sph_markers(handle, p)).flatten())
            .is_some();
    }
    with_manager(h, |m| {
        if handle == -1 {
            m.clear_fsi_sph_systems();
            return true;
        }
        m.detach_fsi_sph_system(handle)
    })
    .unwrap_or(false)
}

/// `ReconstructScenes` from the bodies of the world with the default
/// material. Returns the number of scene objects, or -1 with the scene kept.
#[no_mangle]
pub extern "C" fn manager_reconstruct(h: i32) -> i32 {
    WORLD.with_borrow(|world| {
        with_manager(h, |m| {
            m.reconstruct_scenes(world, Vec::new())
                .map(|_| m.scene().map_or(0, |s| s.objects().len()) as i32)
        })
        .flatten()
        .unwrap_or(-1)
    })
}

/// The distance along a ray in the scene of the last reconstruction, from
/// the origin along the direction (normalized here); -1 for a miss within
/// 1e6 m or without a scene.
#[no_mangle]
pub extern "C" fn manager_ray(h: i32, ox: f64, oy: f64, oz: f64, dx: f64, dy: f64, dz: f64) -> f64 {
    let d = Vec3::new(dx, dy, dz);
    let o = Vec3::new(ox, oy, oz);
    if !o.is_finite() || !d.is_finite() || d.norm_squared() == 0. {
        return -1.;
    }
    let ray = Ray {
        origin: o,
        direction: d.normalized(),
        time: 0.,
        near: 0.,
        far: 1e6,
        ignore: None,
    };
    with_manager(h, |m| {
        m.scene()
            .and_then(|s| s.nearest(&ray))
            .map_or(-1., |hit| hit.range)
    })
    .unwrap_or(-1.)
}

/// `update_fsi_sph_sprite_instances` of the markers in DATA for
/// `render_count` sprites: DATA receives the template and the f32 position
/// of each. Returns the count, or -1 above [MAX_SPRITES] or for a marker
/// that is not finite.
#[no_mangle]
pub extern "C" fn fsi_sprites(
    count: usize,
    templates: u32,
    spacing: f32,
    jx: f32,
    jy: f32,
    jz: f32,
    ox: f32,
    oy: f32,
    oz: f32,
) -> i32 {
    let markers: Option<Vec<Vec3>> = DATA.with_borrow(|d| {
        (d.len() % 3 == 0 && d.len() / 3 <= MAX_SPRITES && d.iter().all(|v| v.is_finite()))
            .then(|| d.chunks(3).map(|p| Vec3::new(p[0], p[1], p[2])).collect())
    });
    let Some(sprites) = markers
        .and_then(|m| sprite_instances(&m, count, templates, spacing, [jx, jy, jz], [ox, oy, oz]))
    else {
        return -1;
    };
    let mut v = Vec::with_capacity(4 * sprites.len());
    for s in &sprites {
        v.push(f64::from(s.template));
        v.extend(s.position.map(f64::from));
    }
    DATA.with_borrow_mut(|d| *d = v);
    sprites.len() as i32
}

/// EstimateFsiSphRenderCount, as a number; with `compiled_quirks` the
/// compiled C++ result for an estimate that overflows to infinity.
#[no_mangle]
pub extern "C" fn fsi_render_count(
    markers: f64,
    source: f64,
    render: f32,
    compiled_quirks: bool,
) -> f64 {
    if !(markers >= 0. && markers.fract() == 0. && markers < 2f64.powi(53)) {
        return -1.;
    }
    estimate_render_count_with(markers as u64, source, render, compiled_quirks) as f64
}

/// The length in bytes of the text that [sensor_describe] or [manager_add]
/// left in INPUT.
#[no_mangle]
pub extern "C" fn sensor_text() -> i32 {
    INPUT.with_borrow(|b| i32::try_from(b.len()).unwrap_or(-1))
}
