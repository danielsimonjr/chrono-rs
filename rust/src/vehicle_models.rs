//! Parameters of the vehicle model classes of chrono_models/vehicle (for
//! example `hmmwv::HMMWV_TMeasyTire`, `sedan::Sedan_EngineSimpleMap`), read from
//! the compiled C++ classes by the `src/tests/rust/models-*.sh` generators into
//! tables, and rendered as descriptions in the JSON schema of the matching
//! template: the tires `FialaTire`, `TMeasyTire`, `TMsimpleTire`, `Pac89Tire`,
//! `Pac02Tire` and `RigidTire` (`models-tires.sh`), `EngineSimpleMap`,
//! `EngineSimple` and `AutomaticTransmissionSimpleMap` (`models-powertrain.sh`),
//! `RigidChassis`, `Wheel`, `BrakeSimple` and `BrakeShafts` (`models-parts.sh`),
//! the drivelines
//! `ShaftsDriveline2WD`, `ShaftsDriveline4WD` and `SimpleDriveline`
//! (`models-drivelines.sh`), the steering mechanisms `PitmanArm`, `RackPinion`
//! and `RotaryArm` (`models-steering.sh`), the `DoubleWishbone` suspensions
//! (`models-wishbones.sh`), the `MultiLink` suspension
//! (`models-multilink.sh`) and the `LeafspringAxle` of the CityBus rear
//! (`models-leafsprings.sh`), for the ARTcar, BMW E90, CityBus, FEDA, Gator,
//! G500, Generic, HMMWV, Jeep Cherokee and Sedan models. The descriptions
//! feed the existing readers, for example [crate::wheel::TMeasyModel::from_json]
//! or [crate::powertrain::ConfiguredPowertrain::from_json], so each template
//! keeps one implementation. Units are those named by the keys; map engine
//! speeds and shift speeds are in RPM, as the templates read them, and the
//! `EngineSimple` speed in rad/s. A one-gear box (ARTcar, Gator) has no shift
//! points; its description holds the pair (0, top engine speed), which no
//! template reads, because [crate::powertrain::ConfiguredPowertrain] asks
//! for one pair per forward gear. A quadratic tire spring fitted from a curve
//! (FEDA) is written as ten points of the fitted parabola.
//!
//! The descriptions differ from the hand-written files of `data/vehicle`, which
//! do not always hold the numbers of the classes: `HMMWV_FialaTire` has a
//! vertical damping of 75 N.s/m and a six-point curve to 0.25 m, while
//! `hmmwv/tire/HMMWV_FialaTire.json` has 7500 N.s/m and a curve to 0.08 m.
//!
//! The Pac02 classes load a TIR file of `data/vehicle`; [tir] returns its text.
//!
//! The descriptions leave out what the C++ classes also hold: the chassis
//! contact shapes and their material, the `use_mesh` option of the rigid tires,
//! the collision cylinder that `HMMWV_Wheel` adds to the spindle for the rim,
//! and the visualization meshes. `HMMWV_PitmanArmShafts` has no JSON template:
//! its description is the `PitmanArm` of its arm and link, with the arm limit
//! (the steering wheel limit over the column gear ratio); the column is
//! [crate::hmmwv::pitman_arm_shafts], which reads its arm from this table.
//! Three suspension force laws have no key of the C++ JSON template and take
//! port keys of [crate::tsda]: the linear stops of `Sedan_DoubleWishbone`
//! (twice the spring rate) and the stop curve of `CityBus_LeafspringAxle`,
//! which ends at 12500 N for 0.05 m, as "Bump Stop Curve Data" and "Rebound
//! Stop Curve Data"; `HMMWV_ShockForce` (other damping rates outside 12.76 to
//! 16.48 in) as its six constructor arguments. The C++ template ignores the
//! stop tables and applies its default curve.

/// The tables, one row per key: vehicle, class, key path with `|` between
/// object levels, kind (`s` string, `n` number, `v` numeric array, `t`
/// two-column table flattened row by row, `b` boolean) and value. A key that
/// ends in `[]` holds an array with one object.
const TABLES: [&str; 8] = [
    include_str!("vehicle_models/tires.tsv"),
    include_str!("vehicle_models/powertrain.tsv"),
    include_str!("vehicle_models/parts.tsv"),
    include_str!("vehicle_models/drivelines.tsv"),
    include_str!("vehicle_models/steering.tsv"),
    include_str!("vehicle_models/wishbones.tsv"),
    include_str!("vehicle_models/multilink.tsv"),
    include_str!("vehicle_models/leafsprings.tsv"),
];

/// TIR files named by the Pac02 descriptions, by their `data/vehicle` path.
const TIR: [(&str, &str); 4] = [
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
];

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

// Nested object of rows[first..last] at a key depth; rows of one object are contiguous.
fn object(rows: &[(Vec<&str>, String)], depth: usize) -> Option<String> {
    let mut parts = Vec::new();
    let mut i = 0;
    while i < rows.len() {
        let key = *rows[i].0.get(depth)?;
        if key.contains(['"', '\\']) {
            return None;
        }
        let end = i + rows[i..]
            .iter()
            .take_while(|(path, _)| path.get(depth) == Some(&key))
            .count();
        let (name, array) = match key.strip_suffix("[]") {
            Some(name) if !name.is_empty() => (name, true),
            _ => (key, false),
        };
        let text = if rows[i].0.len() == depth + 1 {
            if array {
                return None;
            }
            if end != i + 1 {
                return None;
            }
            rows[i].1.clone()
        } else {
            if rows[i..end].iter().any(|(path, _)| path.len() == depth + 1) {
                return None;
            }
            let inner = object(&rows[i..end], depth + 1)?;
            if array {
                format!("[{inner}]")
            } else {
                inner
            }
        };
        if parts.iter().any(|(k, _)| *k == name) {
            return None;
        }
        parts.push((name, text));
        i = end;
    }
    let body: Vec<String> = parts.iter().map(|(k, v)| format!("\"{k}\":{v}")).collect();
    Some(format!("{{{}}}", body.join(",")))
}

/// The description of one class (e.g. `"HMMWV_TMeasyTire"`) as JSON text in
/// the schema of its template, or `None` for a name not in the table.
pub fn json(class: &str) -> Option<String> {
    let rows: Vec<(Vec<&str>, String)> = rows()
        .filter(|r| r.class == class)
        .map(|r| Some((r.path.split('|').collect(), value(&r)?)))
        .collect::<Option<_>>()?;
    if rows.is_empty() {
        return None;
    }
    object(&rows, 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_class_renders() {
        let names = classes();
        assert_eq!(names.len(), 135);
        // [rows] skips a line that it cannot split, so count the lines.
        let lines: usize = TABLES.iter().map(|t| t.lines().count()).sum();
        assert_eq!(rows().count(), lines);
        for (_, class) in names {
            let text = json(class).unwrap();
            assert!(text.starts_with(&format!("{{\"Name\":\"{class}\",\"Type\":\"")));
        }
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
        assert_eq!(value(&row(b't', "")), None);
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
        assert_eq!(value(&row(b'b', "false")).unwrap(), "false");
        assert_eq!(value(&row(b'b', "no")), None);
    }
}
