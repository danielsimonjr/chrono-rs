//! Parameters of the vehicle model classes of chrono_models/vehicle (for
//! example `hmmwv::HMMWV_TMeasyTire`, `sedan::Sedan_EngineSimpleMap`), read from
//! the compiled C++ classes by the `src/tests/rust/models-*.sh` generators into
//! tables, and rendered as descriptions in the JSON schema of the matching
//! template: the tires `FialaTire`, `TMeasyTire`, `TMsimpleTire`, `Pac89Tire`,
//! `Pac02Tire` and `RigidTire` (`models-tires.sh`), `EngineSimpleMap`,
//! `EngineSimple`, `AutomaticTransmissionSimpleMap`, the one-gear
//! `AutomaticTransmissionSimple` and the `AutomaticTransmissionSimpleCVT` of
//! the HMMWV (`models-powertrain.sh`),
//! `RigidChassis`, `RigidChassisRear`, `ChassisConnectorTorsion`,
//! `ChassisConnectorFifthWheel`, `Wheel`, `BrakeSimple` and `BrakeShafts`
//! (`models-parts.sh`), `EngineShafts` and `AutomaticTransmissionShafts`
//! (`models-powertrain.sh`), the drivelines
//! `ShaftsDriveline2WD`, `ShaftsDriveline4WD`, `SimpleDriveline` and
//! `SimpleDrivelineXWD`
//! (`models-drivelines.sh`), the steering mechanisms `PitmanArm`, `RackPinion`
//! and `RotaryArm` (`models-steering.sh`), the `DoubleWishbone` suspensions
//! (`models-wishbones.sh`; the ARTcar classes, whose arms and uprights have
//! products of inertia, in `artcar.tsv`) and the `DoubleWishboneReduced` of the HMMWV,
//! mrole and Generic (`models-reduced.sh`; the Generic rows in `generic-reduced.tsv`), the `DoubleWishbone`
//! suspensions of the mrole (`models-wishbones.sh trucks`, table `trucks.tsv`), the `MultiLink` suspension
//! (`models-multilink.sh`), the tube axles `LeafspringAxle`,
//! `ToeBarLeafspringAxle`, `SAELeafspringAxle`, `DeDionAxle`,
//! `ToeBarDeDionAxle`, `PushPipeAxle`, `ToeBarPushPipeAxle` and
//! `SolidThreeLinkAxle` (`models-leafsprings.sh`), the MAN
//! `SolidThreeLinkAxle` and `SolidBellcrankThreeLinkAxle` (`models-man.sh`,
//! table `man.tsv`),
//! the anti-roll bar `AntirollBarRSD` and the `Balancer` subchassis
//! (`models-subsystems.sh`), the family tables of `models-cars2.sh` (`bmw.tsv`:
//! the BMW E90 anti-roll bars and `MacPhersonStrut`; `gator.tsv`: the Gator
//! `SingleWishbone`, `RigidSuspension` and its driveline as a one-axle
//! `SimpleDrivelineXWD` with the port key `Template Name`; `jeep.tsv`: the Jeep
//! Cherokee `EngineShafts`, `AutomaticTransmissionShafts`, `SolidAxle` front and
//! `LeafspringAxle` rear and `Cherokee_Vehicle`; `gclass.tsv`: the G500
//! `ToeBarRigidPanhardAxle` front and `RigidPanhardAxle` rear; `citybus.tsv`:
//! `CityBus_SolidAxleFront` and `Rear` as `SolidAxle` without trackbar), the Generic rigid, pinned, MacPherson, solid
//! axle and PRIMAXX suspensions (`models-generic-suspension.sh`), the FEDA double wishbones
//! (`models-feda-suspension.sh`, see [feda::suspension_json]), the meshes and plot names of the Generic and FEDA tires
//! (`models-tire-visual.sh`, see [plots]), the vehicles `Duro_Vehicle`, `U401_Vehicle`,
//! `Kraz_tractor`, `Kraz_trailer` and `MTV_Vehicle` as `WheeledVehicle` and
//! `WheeledTrailer` descriptions whose `Input File` keys name the part classes
//! of the tables (`models-vehicles.sh`; see [compiled_json]),
//! for the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep
//! Cherokee and Sedan models, then for the Duro, Kraz, MTV (FMTV, LMTV, MTV)
//! and Unimog U401 models, then for the MAN (5t, 7t, 10t), mrole and UAZBUS
//! models, and the tracked
//! parts, track assemblies and vehicles of the M113 and Marder models
//! (`models-tracked.sh`), whose `Input File` keys name other descriptions of
//! the table (with the mesh files, sides, guide pins and arm bushings of
//! [tracked], from `models-tracked-visual.sh`), and their engines and transmissions, with the `EngineShafts` and
//! `AutomaticTransmissionShafts` of the HMMWV and mrole
//! (`models-tracked-powertrain.sh`), and the wheeled vehicles of the CityBus,
//! HMMWV, mrole and UAZBUS (`models-vehicles.sh`), whose `Input File` keys
//! name the part classes; [input_files] gives their part catalog. Two of
//! these names are not C++ classes but other constructor arguments of one:
//! `HMMWV_VehicleFull_RWD_Shafts_RackPinion` and `UAZBUS_Vehicle_Shafts`. The descriptions
//! feed the existing readers, for example [crate::wheel::TMeasyModel::from_json]
//! or [crate::powertrain::ConfiguredPowertrain::from_json], so each template
//! keeps one implementation. Units are those named by the keys; map engine
//! speeds and shift speeds are in RPM, as the templates read them, and the
//! `EngineSimple` speed in rad/s. A one-gear box (ARTcar, Gator, M113, Marder,
//! the `AutomaticTransmissionSimple` of MAN 5t and 7t)
//! has no shift points, because ChAutomaticTransmissionSimpleMap::Initialize
//! asks for bands only with more than one forward gear; its description holds
//! an empty shift map. A quadratic tire spring fitted from a curve
//! (FEDA) is written as ten points of the fitted parabola.
//!
//! The descriptions differ from the hand-written files of `data/vehicle`, which
//! do not always hold the numbers of the classes: `HMMWV_FialaTire` has a
//! vertical damping of 75 N.s/m and a six-point curve to 0.25 m, while
//! `hmmwv/tire/HMMWV_FialaTire.json` has 7500 N.s/m and a curve to 0.08 m.
//!
//! The Pac02 classes load a TIR file of `data/vehicle`; [tir] returns its text.
//! `FEDA_Pac02Tire` picks one of four files by the inflation pressure
//! ([feda::pac02_json], `models-feda-tire.sh`).
//!
//! Where a class contradicts its documentation (the driven axles and the
//! wheelbase of `Duro_Vehicle` and `U401_Vehicle`, the converter capacity
//! factor map of `FMTV_AutomaticTransmissionShafts`), the description holds
//! the documented value and [compiled_json] gives the compiled one.
//!
//! The descriptions leave out what the C++ classes also hold: the chassis
//! contact shapes and their material, the `use_mesh` option of the rigid tires,
//! the collision cylinder that the HMMWV, Cherokee and Generic wheels add to the
//! spindle ([crate::wheel::WheelVisual::add_rim_collision]), and the visualization meshes, except those of the tires of the HMMWV, Sedan,
//! BMW E90, ARTcar, G500, Gator, Cherokee and CityBus models and of the ARTcar
//! wheels (`models-cars3-visual.sh`, table `cars3-visual.tsv`, which also names the
//! plot files of [plots::characteristic_plots]) and of the tires of the Duro, Kraz, MTV,
//! Unimog, UAZBUS and mrole ([tire_output]). The roll stabilizer that
//! `Duro_Vehicle::Initialize` adds outside its subsystems (two rockers and four
//! rods, 90 kg) has no key. `UAZBUS_SAEVehicle`, `LMTV_Vehicle`, `MTV_Vehicle`
//! with shaft brakes and `mrole_VehicleFull` come from `models-truck-logs.sh`.
//! `MTV_Vehicle` has the walking beam suspension in the table; [wrapper]
//! gives it the leaf spring axles, whose descriptions the table also holds.
//! `HMMWV_PitmanArmShafts` has no JSON template: its description is the
//! `PitmanArm` of its arm and link, with the arm limit (the steering wheel limit
//! over the column gear ratio); the column is [crate::hmmwv::pitman_arm_shafts],
//! which reads its arm and column from this table.
//! The column of each `PitmanArmShafts` class (HMMWV, mrole) is also in the
//! table under the port keys `Steering Column|Gear Ratio`, `Inertia` and
//! `Compliance`; [pitman_column] reads it.
//! Three suspension force laws have no key of the C++ JSON template and take
//! port keys of [crate::tsda]: the linear stops of `Sedan_DoubleWishbone`
//! (twice the spring rate) and the stop curve of `CityBus_LeafspringAxle` and
//! of the other tube axles, which ends at 12500 N for 0.05 m, as "Bump Stop
//! Curve Data" and "Rebound Stop Curve Data"; `HMMWV_ShockForce` (other damping rates outside 12.76 to
//! 16.48 in) as its six constructor arguments. The C++ template ignores the
//! stop tables and applies its default curve.

pub mod car_vehicles;
pub mod car_wrappers;
pub mod contact;
pub mod man;
pub mod tracked;
pub mod tracked_model;
pub mod tracked_sync;
pub mod truck_vehicle;
pub mod trucks;

/// The tables, one row per key: vehicle, class, key path with `|` between
/// object levels, kind (`s` string, `n` number, `v` numeric array, `t`
/// two-column table flattened row by row, `b` boolean) and value. A key that
/// ends in `[]` holds an array with one object; keys `name[0]`, `name[1]`, ...
/// in order hold the objects of one array. A row whose kind is an upper case
/// letter (`N`, `V`, `T`, `S`) holds the value that the compiled C++ class gives
/// where the class contradicts its documentation: [json] leaves it out and
/// [compiled_json] puts it in place of the row of the same key.
const TABLES: [&str; 37] = [
    include_str!("vehicle_models/tires.tsv"),
    include_str!("vehicle_models/powertrain.tsv"),
    include_str!("vehicle_models/parts.tsv"),
    include_str!("vehicle_models/drivelines.tsv"),
    include_str!("vehicle_models/steering.tsv"),
    include_str!("vehicle_models/wishbones.tsv"),
    include_str!("vehicle_models/multilink.tsv"),
    include_str!("vehicle_models/leafsprings.tsv"),
    include_str!("vehicle_models/tracked.tsv"),
    include_str!("vehicle_models/tracked-powertrain.tsv"),
    include_str!("vehicle_models/tracked-visual.tsv"),
    include_str!("vehicle_models/subsystems.tsv"),
    include_str!("vehicle_models/reduced.tsv"),
    include_str!("vehicle_models/vehicles.tsv"),
    include_str!("vehicle_models/artcar.tsv"),
    include_str!("vehicle_models/feda.tsv"),
    include_str!("vehicle_models/trucks.tsv"),
    include_str!("vehicle_models/generic-reduced.tsv"),
    include_str!("vehicle_models/generic-powertrain.tsv"),
    include_str!("vehicle_models/generic-subsystems.tsv"),
    include_str!("vehicle_models/feda-subsystems.tsv"),
    include_str!("vehicle_models/bmw.tsv"),
    include_str!("vehicle_models/gator.tsv"),
    include_str!("vehicle_models/jeep.tsv"),
    include_str!("vehicle_models/gclass.tsv"),
    include_str!("vehicle_models/citybus.tsv"),
    include_str!("vehicle_models/man.tsv"),
    include_str!("vehicle_models/man-vehicles.tsv"),
    include_str!("vehicle_models/wrapper-visual.tsv"),
    include_str!("vehicle_models/cars3-visual.tsv"),
    include_str!("vehicle_models/cars3-vehicles.tsv"),
    include_str!("vehicle_models/trucks-visual.tsv"),
    include_str!("vehicle_models/trucks-vehicles.tsv"),
    include_str!("vehicle_models/generic-suspension.tsv"),
    include_str!("vehicle_models/tire-visual.tsv"),
    include_str!("vehicle_models/feda-suspension.tsv"),
    include_str!("vehicle_models/two-axle.tsv"),
];

/// TIR files named by the Pac02 descriptions, by their `data/vehicle` path.
const TIR: [(&str, &str); 9] = [
    (
        "hmmwv/tire/HMMWV_Pac02Tire.tir",
        include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.tir"),
    ),
    (
        "sedan/tire/Sedan_Pac02Tire.tir",
        include_str!("../../data/vehicle/sedan/tire/Sedan_Pac02Tire.tir"),
    ),
    (
        "citybus/tire/CityBus_Pac02Tire.tir",
        include_str!("../../data/vehicle/citybus/tire/CityBus_Pac02Tire.tir"),
    ),
    (
        "generic/tire/Generic_Pac02Tire.tir",
        include_str!("../../data/vehicle/generic/tire/Generic_Pac02Tire.tir"),
    ),
    (
        "uaz/tire/UAZBUS_Pac02Tire.tir",
        include_str!("../../data/vehicle/uaz/tire/UAZBUS_Pac02Tire.tir"),
    ),
    (
        feda::PAC02_TIR[0],
        include_str!("../../data/vehicle/feda/tires/335_65R22_5_G275MSA_40psi.tir"),
    ),
    (
        feda::PAC02_TIR[1],
        include_str!("../../data/vehicle/feda/tires/335_65R22_5_G275MSA_60psi.tir"),
    ),
    (
        feda::PAC02_TIR[2],
        include_str!("../../data/vehicle/feda/tires/335_65R22_5_G275MSA_70psi.tir"),
    ),
    (
        feda::PAC02_TIR[3],
        include_str!("../../data/vehicle/feda/tires/335_65R22_5_G275MSA_95psi.tir"),
    ),
];

pub mod cars;
pub mod feda;
pub mod generic;
pub mod plots;
pub mod tire_output;
pub mod wrapper;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Row<'a> {
    vehicle: &'a str,
    class: &'a str,
    path: &'a str,
    kind: u8,
    value: &'a str,
}

fn rows() -> impl Iterator<Item = Row<'static>> {
    TABLES.iter().flat_map(|t| t.lines()).filter_map(|line| {
        let mut f = line.split('\t');
        let row = Row {
            vehicle: f.next()?,
            class: f.next()?,
            path: f.next()?,
            kind: *f.next()?.as_bytes().first()?,
            value: f.next()?,
        };
        f.next().is_none().then_some(row)
    })
}

/// Vehicle and class names of the table, in table order, e.g.
/// `("hmmwv", "HMMWV_FialaTire")`.
pub fn classes() -> Vec<(&'static str, &'static str)> {
    let mut list: Vec<(&str, &str)> = Vec::new();
    for r in rows() {
        if !list.contains(&(r.vehicle, r.class)) {
            list.push((r.vehicle, r.class));
        }
    }
    list
}

/// Text of a TIR file named in a Pac02 description, or `None` for other names.
pub fn tir(file: &str) -> Option<&'static str> {
    TIR.iter()
        .find(|(name, _)| *name == file)
        .map(|(_, text)| *text)
}

fn numbers(text: &str) -> Option<Vec<f64>> {
    text.split(',')
        .map(|v| v.parse::<f64>().ok().filter(|x| x.is_finite()))
        .collect()
}

fn list(values: impl Iterator<Item = String>) -> String {
    format!("[{}]", values.collect::<Vec<_>>().join(","))
}

fn value(row: &Row) -> Option<String> {
    Some(match row.kind {
        b's' if !row.value.contains(['"', '\\']) => format!("\"{}\"", row.value),
        b'b' if row.value == "true" || row.value == "false" => row.value.to_owned(),
        b'n' => match numbers(row.value)?[..] {
            [x] => format!("{x:?}"),
            _ => return None,
        },
        b'v' => list(numbers(row.value)?.iter().map(|x| format!("{x:?}"))),
        b't' if row.value.is_empty() => "[]".to_owned(),
        b't' => {
            let v = numbers(row.value)?;
            if v.len() % 2 != 0 {
                return None;
            }
            list(v.chunks(2).map(|p| format!("[{:?},{:?}]", p[0], p[1])))
        }
        _ => return None,
    })
}

// How a key holds its value: plain, an array with one object (`name[]`) or
// element `i` of an array of objects (`name[i]`, elements in order from 0). Any
// other text in brackets is part of a plain key, as the units of `Mass [kg]`.
fn split_key(key: &str) -> (&str, Option<Option<usize>>) {
    let Some((name, index)) = key.strip_suffix(']').and_then(|h| h.rsplit_once('[')) else {
        return (key, None);
    };
    if name.is_empty() {
        return (key, None);
    }
    if index.is_empty() {
        return (name, Some(None));
    }
    let digits =
        index.bytes().all(|b| b.is_ascii_digit()) && (index == "0" || !index.starts_with('0'));
    match index.parse() {
        Ok(i) if digits => (name, Some(Some(i))),
        _ => (key, None),
    }
}

// Nested object of rows[first..last] at a key depth; rows of one object are contiguous.
fn object(rows: &[(Vec<&str>, String)], depth: usize) -> Option<String> {
    // Name, text and whether the text is an array of objects left open.
    let mut parts: Vec<(&str, String, bool)> = Vec::new();
    let mut i = 0;
    // The open array of objects: its name and the next index.
    let mut open: Option<(&str, usize)> = None;
    while i < rows.len() {
        let key = *rows[i].0.get(depth)?;
        if key.contains(['"', '\\']) {
            return None;
        }
        let end = i + rows[i..]
            .iter()
            .take_while(|(path, _)| path.get(depth) == Some(&key))
            .count();
        let (name, array) = split_key(key);
        let text = if rows[i].0.len() == depth + 1 {
            if array.is_some() || end != i + 1 {
                return None;
            }
            rows[i].1.clone()
        } else {
            if rows[i..end].iter().any(|(path, _)| path.len() == depth + 1) {
                return None;
            }
            object(&rows[i..end], depth + 1)?
        };
        match array {
            Some(Some(index)) => match open {
                Some((open_name, next)) if open_name == name && next == index => {
                    let (_, list, _) = parts.last_mut()?;
                    list.push(',');
                    list.push_str(&text);
                    open = Some((name, index + 1));
                    i = end;
                    continue;
                }
                _ if index == 0 => {
                    open = Some((name, 1));
                    if parts.iter().any(|(k, _, _)| *k == name) {
                        return None;
                    }
                    parts.push((name, format!("[{text}"), true));
                    i = end;
                    continue;
                }
                _ => return None,
            },
            _ => {
                if parts.iter().any(|(k, _, _)| *k == name) {
                    return None;
                }
                let text = if array.is_some() {
                    format!("[{text}]")
                } else {
                    text
                };
                parts.push((name, text, false));
            }
        }
        open = None;
        i = end;
    }
    let body: Vec<String> = parts
        .iter()
        .map(|(k, v, open)| format!("\"{k}\":{v}{}", if *open { "]" } else { "" }))
        .collect();
    Some(format!("{{{}}}", body.join(",")))
}

/// The description of one class (e.g. `"HMMWV_TMeasyTire"`) as JSON text in
/// the schema of its template, or `None` for a name not in the table.
pub fn json(class: &str) -> Option<String> {
    render(class, false, |_| None)
}

// The description of `class`, with the value of a row replaced where `edit`
// returns one, else by the compiled row of the same key when `compiled` is
// set. Compiled rows (upper case kind) are not keys of their own; one without
// a plain row of the same key makes the table invalid.
fn render(class: &str, compiled: bool, edit: impl Fn(&Row) -> Option<String>) -> Option<String> {
    render_adding(class, compiled, edit, "", &[])
}

// [render] with the keys `added` (path and JSON text) after the row of the key `after`. None when keys are given and
// the class has no such row.
fn render_adding(
    class: &str,
    compiled: bool,
    edit: impl Fn(&Row) -> Option<String>,
    after: &str,
    added: &[(&str, String)],
) -> Option<String> {
    let all: Vec<Row> = rows().filter(|r| r.class == class).collect();
    let (quirks, plain): (Vec<Row>, Vec<Row>) =
        all.into_iter().partition(|r| r.kind.is_ascii_uppercase());
    if quirks
        .iter()
        .any(|q| !plain.iter().any(|r| r.path == q.path))
    {
        return None;
    }
    let mut rows: Vec<(Vec<&str>, String)> = plain
        .iter()
        .map(|r| {
            let quirk = quirks.iter().find(|q| compiled && q.path == r.path);
            let text = match (edit(r), quirk) {
                (Some(text), _) => text,
                (None, Some(q)) => value(&Row {
                    kind: q.kind.to_ascii_lowercase(),
                    ..*q
                })?,
                (None, None) => value(r)?,
            };
            Some((r.path.split('|').collect(), text))
        })
        .collect::<Option<_>>()?;
    if rows.is_empty() {
        return None;
    }
    if !added.is_empty() {
        let at = plain.iter().position(|r| r.path == after)? + 1;
        let keys = added
            .iter()
            .map(|(path, text)| (path.split('|').collect(), text.clone()));
        rows.splice(at..at, keys);
    }
    object(&rows, 0)
}

/// The chassis classes of a vehicle class, the front one first, with the keys that name them.
fn chassis_classes(vehicle: &str) -> impl Iterator<Item = (&'static str, &'static str)> + '_ {
    let chassis = |path: &str| {
        path == "Chassis|Input File"
            || (path.starts_with("Rear Chassis[") && path.ends_with("]|Input File"))
    };
    let rows = rows().filter(move |r| r.class == vehicle && r.kind == b's' && chassis(r.path));
    rows.map(|r| (r.path, r.value))
}

/// The part catalog of a description: the description of each class that
/// its `Input File` keys name, by class name, as the readers of
/// [crate::wheeled] take it (for example
/// [crate::wheeled::ShaftVehicleSpec::from_json] with the description of
/// `UAZBUS_Vehicle`). `None` for an unknown class or a named class without a
/// description.
pub fn input_files(class: &str) -> Option<std::collections::BTreeMap<&'static str, String>> {
    compiled_input_files(class, false, &[])
}

/// A value of a description in place of the one in the table: the path, the kind and the text of a row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Edit(pub &'static str, pub u8, pub &'static str);

impl Edit {
    /// The part `class` at the key `path`.
    pub(crate) const fn part(path: &'static str, class: &'static str) -> Self {
        Self(path, b's', class)
    }
}

fn edited<'a>(row: &Row<'a>, edits: &[Edit]) -> Option<Row<'a>> {
    let &Edit(_, kind, value) = edits.iter().find(|e| e.0 == row.path)?;
    Some(Row {
        kind,
        value,
        ..*row
    })
}

/// [input_files] of the description with `edits` and with the part descriptions of [compiled_json].
pub(crate) fn compiled_input_files(
    class: &str,
    compiled_quirks: bool,
    edits: &[Edit],
) -> Option<std::collections::BTreeMap<&'static str, String>> {
    let mut files = std::collections::BTreeMap::new();
    let mut found = false;
    for r in rows().filter(|r| r.class == class) {
        found = true;
        let r = edited(&r, edits).unwrap_or(r);
        let named = r.kind == b's' || (compiled_quirks && r.kind == b'S');
        if named && r.path.ends_with("Input File") && !files.contains_key(r.value) {
            files.insert(r.value, compiled_json(r.value, compiled_quirks)?);
        }
    }
    found.then_some(files)
}

/// The path of the driven axles in the description of a vehicle.
pub(crate) const DRIVEN_AXLES: &str = "Driveline|Suspension Indexes";

/// The description of the vehicle class `class` with `edits` and, with `compiled_quirks`, the values of the compiled
/// class ([compiled_json]) except its driven axles, and the axles that the compiled class drives where they differ:
/// `[1, 1]`, which the readers of [crate::wheeled] refuse in a file. None for an unknown class.
pub(crate) fn compiled_vehicle(
    class: &str,
    compiled_quirks: bool,
    edits: &[Edit],
) -> Option<(String, Option<Vec<usize>>)> {
    let text = render(class, compiled_quirks, |r| match edited(r, edits) {
        Some(row) => value(&row),
        None => (r.path == DRIVEN_AXLES).then(|| value(r)).flatten(),
    })?;
    let chosen = edits.iter().any(|e| e.0 == DRIVEN_AXLES);
    let driven = rows()
        .filter(|_| compiled_quirks && !chosen)
        .find(|r| r.class == class && r.path == DRIVEN_AXLES && r.kind == b'V');
    let driven = match driven {
        Some(r) => Some(numbers(r.value)?.iter().map(|&x| x as usize).collect()),
        None => None,
    };
    Some((text, driven))
}

// [input_files] with owned names, for a description whose parts are chosen.
fn owned_files(class: &str) -> Option<std::collections::BTreeMap<String, String>> {
    let files = input_files(class)?;
    Some(files.into_iter().map(|(k, v)| (k.to_owned(), v)).collect())
}

/// The steering column of a Pitman arm with shafts (`hmmwv::HMMWV_PitmanArmShafts`,
/// `mrole::mrole_PitmanArmShafts`, from ChPitmanArmShafts), from the port keys
/// "Steering Column|Gear Ratio", "Inertia" [kg.m2] and "Compliance" of its
/// description; the arm itself is the `PitmanArm` description that [json]
/// gives. The compliance is the stiffness in N.m/rad of the torsional spring
/// of the column, as Chrono names it; a `rigid` column has none, as with
/// `rigid_connection` in the C++ constructor. `None` for a class without
/// these keys or with a ratio or inertia that is not positive and finite.
pub fn pitman_column(class: &str, rigid: bool) -> Option<crate::steering::ColumnSpec> {
    let get = |key: &str| {
        let row = rows().find(|r| r.class == class && r.path == key && r.kind == b'n')?;
        row.value
            .parse::<f64>()
            .ok()
            .filter(|x| x.is_finite() && *x > 0.)
    };
    let stiffness = get("Steering Column|Compliance")?;
    Some(crate::steering::ColumnSpec {
        ratio: get("Steering Column|Gear Ratio")?,
        inertia: get("Steering Column|Inertia")?,
        stiffness: (!rigid).then_some(stiffness),
    })
}

/// The brake template of a track assembly (`BrakeType` of ChSubsysDefs.h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrakeType {
    /// `BrakeType::SHAFTS`: a clutch between two shafts (ChTrackBrakeShafts).
    Shafts,
    /// `BrakeType::SIMPLE`: a speed-dependent torque (ChTrackBrakeSimple).
    Simple,
}

/// The description of `class` as [json] gives it, with the brake of a track
/// assembly of the M113 or Marder models chosen by `brake`.
///
/// The constructors of `M113_TrackAssemblySinglePin`, `_DoublePin`,
/// `_BandBushing` and `Marder_TrackAssemblySinglePin` take a `BrakeType` and
/// ignore it: the M113 assemblies always build `M113_BrakeSimple` and the
/// Marder assembly always builds `Marder_BrakeShafts`. The table, and so
/// [json], names the brake of `BrakeType::SIMPLE`, the default of `M113` and
/// `Marder`. By default the brake follows `brake`, as `M113::SetBrakeType` and
/// `Marder::SetBrakeType` document; with `compiled_quirks` the description
/// names the brake that the compiled classes build, whatever `brake` is.
/// Other descriptions are returned unchanged; `None` for a name not in the table.
pub fn tracked_json(class: &str, brake: BrakeType, compiled_quirks: bool) -> Option<String> {
    render(class, false, |r| {
        let prefix = match r.vehicle {
            "m113" => "M113",
            "marder" => "Marder",
            _ => return None,
        };
        let template = match (compiled_quirks, r.vehicle, brake) {
            (true, "m113", _) | (false, _, BrakeType::Simple) => "BrakeSimple",
            (true, _, _) | (false, _, BrakeType::Shafts) => "BrakeShafts",
        };
        (r.path == "Brake|Input File").then(|| format!("\"{prefix}_{template}\""))
    })
}

/// The description of `class` as [json] gives it or, with `compiled_quirks`,
/// with the values of the compiled C++ class where the class contradicts its
/// documentation (the upper case rows of the tables):
///
/// - `Duro_Vehicle` and `U401_Vehicle` declare a 4WD shaft driveline
///   (`Duro_Driveline4WD`, `U401_Driveline4WD`), whose
///   ChShaftsDriveline4WD::Initialize connects the front differential to the
///   first driven suspension and the rear differential to the second.
///   `Duro_Vehicle::Initialize` and `U401_Vehicle::Initialize` pass the
///   indexes [1, 1], which connect both differentials to the rear axle and
///   leave the front axle undriven. The default holds the front and rear axles
///   [0, 1]; the compiled [1, 1] is refused by
///   [crate::wheeled::ShaftVehicleSpec::from_json], because a driveline drives
///   each axle once.
/// - Their `GetWheelbase` returns 2.3 m, the ChWheeledVehicle "vehicle
///   wheelbase", while the axles are 3.88 m (Duro) and 1.72 m (U401) apart.
///   The default holds the axle distance; the compiled value is 2.3 m.
///   `mrole_VehicleReduced` returns 4.225 m (mrole_Vehicle.h) with the axles
///   3.378 m apart.
/// - `UAZBUS_Vehicle` and `UAZBUS_Vehicle_Shafts` declare a 4WD shaft
///   driveline and pass the driven indexes [1, 1] as above
///   (UAZBUS_Vehicle.cpp:125-127). They also build the front brake classes on
///   the rear axle (UAZBUS_Vehicle.cpp:89-90 and 95-96), where the
///   description has the rear classes (UAZBUS_BrakeSimple.h and
///   UAZBUS_BrakeShafts.h declare front and rear models), as
///   `UAZBUS_SAEVehicle` does; the compiled rows (`S`) name the front classes.
/// - `FMTV_AutomaticTransmissionShafts` fills its torque converter capacity
///   factor map, documented as a function of the speed ratio, with the engine
///   torque map of `FMTV_EngineShafts` (speeds of -100 to 2700 RPM in rad/s,
///   factors 200 to -400). The default holds the capacity factor map of
///   `data/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.json`, read
///   by the C++ JSON template; the compiled map gives a capacity factor of
///   200 to 202 over the speed ratios 0 to 1.
/// - `UAZBUS_SAEToeBarLeafspringAxle` damps its rotational springs at 0.05
///   times their stiffness, but its rear lateral spring with the stiffness
///   of the front one (UAZBUS_SAEToeBarLeafspringAxle.cpp:219).
///
/// Other descriptions are returned unchanged; `None` for a name not in the
/// table.
pub fn compiled_json(class: &str, compiled_quirks: bool) -> Option<String> {
    render(class, compiled_quirks, |_| None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_class_renders() {
        let names = classes();
        assert_eq!(names.len(), 441);
        // [rows] skips a line that it cannot split, so count the lines.
        let lines: usize = TABLES.iter().map(|t| t.lines().count()).sum();
        assert_eq!(rows().count(), lines);
        for (_, class) in names {
            let text = json(class).unwrap();
            assert!(text.starts_with(&format!("{{\"Name\":\"{class}\",\"Type\":\"")));
            assert_eq!(compiled_json(class, false).unwrap(), text);
            assert!(compiled_json(class, true).is_some());
        }
    }

    #[test]
    fn pitman_columns_need_their_keys() {
        let column = pitman_column("mrole_PitmanArmShafts", false).unwrap();
        assert!(column.ratio > 0. && column.inertia > 0. && column.stiffness.unwrap() > 0.);
        assert_eq!(
            pitman_column("mrole_PitmanArmShafts", true)
                .unwrap()
                .stiffness,
            None
        );
        // A Pitman arm without shafts, a missing class and a tire have no column.
        assert_eq!(pitman_column("mrole_PitmanArm", false), None);
        assert_eq!(pitman_column("mrole_Unknown", false), None);
        assert_eq!(pitman_column("HMMWV_TMeasyTire", true), None);
    }

    #[test]
    fn unknown_names_are_rejected() {
        assert_eq!(json("HMMWV_Unknown"), None);
        assert_eq!(json(""), None);
        assert_eq!(json("MMWV_Wheel"), None);
        assert_eq!(json("HMMWV_Whee"), None);
        assert_eq!(tir("hmmwv/tire/missing.tir"), None);
        assert!(tir("sedan/tire/Sedan_Pac02Tire.tir").is_some());
    }

    #[test]
    fn malformed_rows_are_rejected() {
        let row = |kind, value| Row {
            vehicle: "v",
            class: "c",
            path: "k",
            kind,
            value,
        };
        assert_eq!(value(&row(b'n', "1,2")), None);
        // A gearbox with one forward gear has an empty shift map.
        assert_eq!(value(&row(b't', "")).as_deref(), Some("[]"));
        assert_eq!(value(&row(b't', "1,")), None);
        assert_eq!(value(&row(b'n', "nan")), None);
        assert_eq!(value(&row(b't', "1,2,3")), None);
        assert_eq!(value(&row(b's', "a\"b")), None);
        assert_eq!(value(&row(b'x', "1")), None);
        assert_eq!(
            value(&row(b't', "0,1,2.5,3")).unwrap(),
            "[[0.0,1.0],[2.5,3.0]]"
        );
        // A key that is both a value and an object, and a repeated key.
        let leaf = |p: &'static str| (p.split('|').collect::<Vec<_>>(), "1".to_owned());
        assert_eq!(object(&[leaf("a"), leaf("a|b")], 0), None);
        assert_eq!(object(&[leaf("a"), leaf("b"), leaf("a")], 0), None);
        assert_eq!(object(&[leaf("a"), leaf("a")], 0), None);
        assert_eq!(object(&[leaf("a\"b")], 0), None);
        assert_eq!(
            object(&[leaf("a|b"), leaf("c")], 0).unwrap(),
            "{\"a\":{\"b\":1},\"c\":1}"
        );
        assert_eq!(object(&[leaf("a[]|b")], 0).unwrap(), "{\"a\":[{\"b\":1}]}");
        assert_eq!(object(&[leaf("a[]")], 0), None);
        assert_eq!(object(&[leaf("a[]|b"), leaf("a|c")], 0), None);
        // Arrays of several objects: consecutive indices from 0.
        assert_eq!(
            object(
                &[leaf("a[0]|b"), leaf("a[0]|c"), leaf("a[1]|b"), leaf("d")],
                0
            )
            .unwrap(),
            "{\"a\":[{\"b\":1,\"c\":1},{\"b\":1}],\"d\":1}"
        );
        assert_eq!(object(&[leaf("a[1]|b")], 0), None);
        assert_eq!(object(&[leaf("a[0]|b"), leaf("a[2]|b")], 0), None);
        assert_eq!(
            object(&[leaf("a[0]|b"), leaf("c"), leaf("a[1]|b")], 0),
            None
        );
        assert_eq!(object(&[leaf("a[0]|b"), leaf("a|b")], 0), None);
        assert_eq!(object(&[leaf("a[0]")], 0), None);
        assert_eq!(
            object(&[leaf("a[01]|b")], 0).unwrap(),
            "{\"a[01]\":{\"b\":1}}"
        );
        assert_eq!(object(&[leaf("a [kg]")], 0).unwrap(), "{\"a [kg]\":1}");
        assert_eq!(object(&[leaf("[0]|b")], 0).unwrap(), "{\"[0]\":{\"b\":1}}");
        assert_eq!(value(&row(b'b', "false")).unwrap(), "false");
        assert_eq!(value(&row(b'b', "no")), None);
    }
}
