//! BrakeShafts.cpp and TrackBrakeShafts.cpp vehicle descriptions.
use super::BrakeSpec;
use crate::vehicle_json::Object;

impl BrakeSpec {
    /// Parse a Chrono shaft-brake definition. Extra scalar strings and numbers
    /// are permitted. Keys are case-sensitive and must be unique after decoding.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse(text)?;
        let tracked = match fields.part()? {
            ("Brake", "BrakeShafts") => false,
            ("TrackBrake", "TrackBrakeShafts") => true,
            _ => return None,
        };
        let spec = Self {
            inertia: fields.number("Shaft Inertia")?,
            max_torque: fields.number("Maximum Torque")?,
            tracked,
        };
        spec.valid().then_some(spec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_wheel_and_track_brakes() {
        for (text, max_torque, tracked) in [
            (
                include_str!("../../../data/vehicle/M113/brake/M113_TrackBrakeShafts.json"),
                10000.,
                true,
            ),
            (
                include_str!("../../../data/vehicle/M113_RS/brake/M113_TrackBrakeShafts.json"),
                10000.,
                true,
            ),
            (
                include_str!("../../../data/vehicle/MAN/brake/MAN_5t_BrakeShafts.json"),
                10000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/Polaris/Polaris_BrakeShafts.json"),
                2000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/audi/json/audi_BrakeShafts.json"),
                800.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/citybus/brake/CityBus_BrakeShafts.json"),
                10000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/gator/json/Gator_BrakeShafts.json"),
                800.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/generic/brake/BrakeShafts.json"),
                4000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/mtv/brake/FMTV_BrakeShafts.json"),
                7500.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/sedan/brake/Sedan_BrakeShafts.json"),
                2000.,
                false,
            ),
        ] {
            assert_eq!(
                BrakeSpec::from_json(text),
                Some(BrakeSpec {
                    inertia: 0.4,
                    max_torque,
                    tracked
                })
            );
        }
    }

    const BASE: &str =
        r#"{"Type":"Brake","Template":"BrakeShafts","Shaft Inertia":0.4,"Maximum Torque":4000}"#;

    #[test]
    fn escaped_keys_exponents_and_scalar_metadata() {
        let text = r#" {
            "Name":"A \"brake\" \uD83D\uDE9C", "Version":-1.2e-3,
            "Type":"Br\u0061ke","Templ\u0061te":"BrakeShafts",
            "Shaft Inertia":4E-1, "Maximum Torque":4.0e+3
        } "#;
        assert_eq!(BrakeSpec::from_json(text), BrakeSpec::from_json(BASE));
        assert!(BrakeSpec::from_json(BASE).is_some());
    }

    #[test]
    fn rejects_bad_fields_numbers_and_syntax() {
        for bad in [
            "0",
            "-1",
            "1e400",
            "01",
            "+1",
            ".1",
            "1.",
            "1.e2",
            "1e",
            "1e-",
            "Infinity",
            "NaN",
            "null",
            "true",
            "[]",
            "{}",
            r#""4000""#,
        ] {
            let text = BASE.replace("4000", bad);
            assert!(BrakeSpec::from_json(&text).is_none(), "{text}");
        }
        for bad in [
            BASE.replace("0.4", "0"),
            BASE.replace("BrakeShafts", "TrackBrakeShafts"),
            BASE.replace("Type", "type"),
            BASE.replace("Shaft Inertia", "Inertia"),
            BASE.replace("Maximum Torque", "Torque"),
            BASE.replace(',', " "),
            BASE.replace(':', " "),
            BASE.replace('}', ",}"),
            BASE.replace('}', r#","\u0054ype":"Brake"}"#),
            BASE.replace('}', r#","x":1,"x":1}"#),
            BASE.replace('}', r#","Name":"\uD800"}"#),
            BASE.replace('}', r#","Name":"\uDC00"}"#),
            BASE.replace('}', r#","Name":"\x41"}"#),
            BASE.replace('}', ",\"Name\":\"unescaped\nline\"}"),
            format!("{BASE} trailing"),
            format!("\u{00A0}{BASE}"),
        ] {
            assert!(BrakeSpec::from_json(&bad).is_none(), "{bad}");
        }
        for end in 0..BASE.len() {
            assert!(BrakeSpec::from_json(&BASE[..end]).is_none());
        }
    }
}
