//! Flat tracked driveline descriptions following TrackDrivelineBDS::Create.
use super::TrackSpec;
use crate::vehicle_json::Object;

impl TrackSpec {
    /// Parse a Chrono BDS driveline. The default differential locking limit
    /// is 100 N·m when omitted.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse(text)?;
        if fields.part()? != ("TrackDriveline", "TrackDrivelineBDS") {
            return None;
        }
        let spec = Self {
            drive_inertia: fields.number("Driveshaft Inertia")?,
            box_inertia: fields.number("Differential Box Inertia")?,
            ratio: fields.number("Conical Gear Ratio")?,
            lock_limit: fields.number_or("Differential Locking Limit", 100.)?,
        };
        spec.valid().then_some(spec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const M113: &str =
        include_str!("../../../../data/vehicle/M113/driveline/M113_TrackDrivelineBDS.json");

    #[test]
    fn m113_variants_use_default_lock_limit() {
        for text in [
            M113,
            include_str!("../../../../data/vehicle/M113_RS/driveline/M113_TrackDrivelineBDS.json"),
        ] {
            assert_eq!(
                TrackSpec::from_json(text),
                Some(TrackSpec {
                    drive_inertia: 0.5,
                    box_inertia: 0.6,
                    ratio: 0.5,
                    lock_limit: 100.,
                })
            );
        }
    }

    #[test]
    fn supplied_limit_must_be_a_valid_number() {
        let with = |value: &str| {
            M113.replace(
                '}',
                &format!(r#", "Differential Locking Limit": {value}}}"#),
            )
        };
        assert_eq!(
            TrackSpec::from_json(&with("2.5e2")).unwrap().lock_limit,
            250.
        );
        for invalid in [
            "-1",
            r#""250""#,
            "null",
            "1e400",
            r#"2,"Differential Locking Limit":3"#,
        ] {
            assert!(TrackSpec::from_json(&with(invalid)).is_none());
        }
    }

    #[test]
    fn rejects_wrong_template_and_invalid_parameters() {
        assert!(TrackSpec::from_json(include_str!(
            "../../../../data/vehicle/M113/driveline/M113_SimpleTrackDriveline.json"
        ))
        .is_none());
        for text in [
            M113.replace("TrackDrivelineBDS", "SimpleTrackDriveline"),
            M113.replace(r#""TrackDriveline""#, r#""Driveline""#),
            M113.replace("Driveshaft Inertia", "Inertia"),
            M113.replace("Differential Box Inertia", "Box Inertia"),
            M113.replace("Conical Gear Ratio", "Ratio"),
            M113.replace("0.6", "0"),
            M113.replace(
                r#""Conical Gear Ratio": 0.5"#,
                r#""Conical Gear Ratio": -0.5"#,
            ),
            M113.replace('}', r#","Conical Gear Rat\u0069o":0.5}"#),
        ] {
            assert!(TrackSpec::from_json(&text).is_none(), "{text}");
        }
    }
}
