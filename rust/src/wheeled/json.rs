//! Two-axle WheeledVehicle manifests with front steering and shaft drive.
use super::{AxleSpec, SteeringSpec, SuspensionSpec, VehicleSpec};
use crate::{
    antiroll::AntirollBarSpec,
    axle::{DoubleSpec, ReducedSpec, RigidAxleSpec, SemiSpec, ThreeLinkSpec},
    brake::SimpleBrakeSpec,
    chassis::ChassisSpec,
    driveline::ShaftSpec,
    math::{Frame, Quat},
    steering::{PitmanSpec, RackSpec},
    vehicle_json::Object,
    wheel::WheelSpec,
};
use std::collections::BTreeMap;

fn resolve<'a>(part: &Object, key: &str, parts: &BTreeMap<&str, &'a str>) -> Option<&'a str> {
    let name = part.string(key)?;
    if name.is_empty() || name.contains('\0') {
        return None;
    }
    parts.get(name).copied()
}

fn steering(part: &Object, parts: &BTreeMap<&str, &str>) -> Option<(SteeringSpec, Frame)> {
    if !part.only_keys(&["Input File", "Location", "Orientation"]) {
        return None;
    }
    let &[w, x, y, z] = part.numbers("Orientation")? else {
        return None;
    };
    let rotation = Quat::new(w, x, y, z);
    if rotation.norm() < f64::MIN_POSITIVE {
        return None;
    }
    let mount = Frame::new(part.vector("Location")?, rotation);
    let text = resolve(part, "Input File", parts)?;
    let spec = if let Some(rack) = RackSpec::from_json(text) {
        SteeringSpec::Rack(rack)
    } else {
        SteeringSpec::Pitman(Box::new(PitmanSpec::from_json(text)?))
    };
    Some((spec, mount))
}

fn axle(part: &Object, parts: &BTreeMap<&str, &str>, front: bool) -> Option<AxleSpec> {
    if !part.only_keys(&[
        "Suspension Input File",
        "Suspension Location",
        "Antirollbar Input File",
        "Antirollbar Location",
        "Steering Index",
        "Left Wheel Input File",
        "Right Wheel Input File",
        "Left Brake Input File",
        "Right Brake Input File",
    ]) || part.contains("Steering Index") != front
        || (front && part.number("Steering Index")? != 0.)
    {
        return None;
    }
    let input = |key| resolve(part, key, parts);
    let text = input("Suspension Input File")?;
    let suspension = if let Some(double) = DoubleSpec::from_json(text) {
        SuspensionSpec::Double(Box::new(double))
    } else if let Some(reduced) = ReducedSpec::from_json(text) {
        SuspensionSpec::Reduced(Box::new(reduced))
    } else if front {
        // All remaining templates lack a steering connection.
        return None;
    } else if let Some(three) = ThreeLinkSpec::from_json(text) {
        SuspensionSpec::Three(Box::new(three))
    } else if let Some(semi) = SemiSpec::from_json(text) {
        SuspensionSpec::Semi(Box::new(semi))
    } else {
        SuspensionSpec::Rigid(RigidAxleSpec::from_json(text)?)
    };
    let bar = if part.contains("Antirollbar Input File") || part.contains("Antirollbar Location") {
        if matches!(suspension, SuspensionSpec::Rigid(_)) {
            return None;
        }
        Some((
            AntirollBarSpec::from_json(input("Antirollbar Input File")?)?,
            part.vector("Antirollbar Location")?,
        ))
    } else {
        None
    };
    let brake = |key| {
        let spec = SimpleBrakeSpec::from_json(input(key)?)?;
        (!spec.tracked).then_some(spec)
    };
    Some(AxleSpec {
        suspension,
        bar,
        location: part.vector("Suspension Location")?,
        wheels: [
            WheelSpec::from_json(input("Left Wheel Input File")?)?,
            WheelSpec::from_json(input("Right Wheel Input File")?)?,
        ],
        brakes: [
            brake("Left Brake Input File")?,
            brake("Right Brake Input File")?,
        ],
    })
}

impl VehicleSpec {
    /// Resolve every input file by its exact key in the supplied map. No
    /// filesystem access or path normalization is performed. Tires are separate.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, false)
    }

    /// Explicitly omit chassis collision geometry when loading the vehicle.
    /// Tire contact with the road is independent of this setting.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, true)
    }

    fn parse(text: &str, parts: &BTreeMap<&str, &str>, omit_contact: bool) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        if root.part()? != ("Vehicle", "WheeledVehicle")
            || !root.only_keys(&[
                "Type",
                "Template",
                "Name",
                "Chassis",
                "Axles",
                "Steering Subsystems",
                "Driveline",
                "Wheelbase",
                "Minimum Turning Radius",
                "Maximum Steering Angle (deg)",
            ])
        {
            return None;
        }
        // Declared wheelbase can differ from the suspension origin spacing.
        let wheelbase = root.number("Wheelbase")?;
        if wheelbase <= 0.
            || root.number_or("Minimum Turning Radius", 1.)? <= 0.
            || root.number_or("Maximum Steering Angle (deg)", 1.)? <= 0.
        {
            return None;
        }
        let base = root.object("Chassis")?;
        let drive = root.object("Driveline")?;
        if !base.only_keys(&["Input File"])
            || !drive.only_keys(&["Input File", "Suspension Indexes"])
        {
            return None;
        }
        let mut chassis = ChassisSpec::from_json(resolve(base, "Input File", parts)?)?;
        if omit_contact {
            chassis.has_contact = false;
        }
        if chassis.driver.is_none() || chassis.has_contact {
            return None;
        }
        let [mounting] = root.objects("Steering Subsystems")? else {
            return None;
        };
        let (steering, mount) = steering(mounting, parts)?;
        let [front, rear] = root.objects("Axles")? else {
            return None;
        };
        let axles = [axle(front, parts, true)?, axle(rear, parts, false)?];
        if axles[0].location.x <= axles[1].location.x {
            return None;
        }
        let line = ShaftSpec::from_json(resolve(drive, "Input File", parts)?)?;
        let driven = match (line.wheel_count(), drive.numbers("Suspension Indexes")?) {
            (2, [0.]) => vec![0],
            (2, [1.]) => vec![1],
            (4, [0., 1.]) => vec![0, 1],
            _ => return None,
        };
        Some(Self {
            chassis,
            steering,
            mount,
            axles,
            line,
            driven,
            tire: None,
            wheelbase,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    macro_rules! fmi {
        ($name:literal) => {
            include_str!(concat!("../../../data/vehicle/fmi/wheeled_vehicle/", $name))
        };
    }
    const VEHICLE: &str = fmi!("Vehicle.json");
    fn parts() -> BTreeMap<&'static str, &'static str> {
        macro_rules! inputs {
            ($($path:literal),*) => { BTreeMap::from([$(($path, fmi!($path))),*]) };
        }
        inputs!(
            "Chassis.json",
            "DoubleWishboneFront.json",
            "DoubleWishboneRear.json",
            "PitmanArm.json",
            "Wheel.json",
            "BrakeSimple_Front.json",
            "BrakeSimple_Rear.json",
            "Driveline2WD.json"
        )
    }

    #[test]
    fn references_are_exact_and_part_roles_are_checked() {
        let mut files = parts();
        let spec = VehicleSpec::from_json(VEHICLE, &files).unwrap();
        assert_eq!(spec.driven, [1]);
        assert!(spec.tire.is_none());
        assert_eq!(spec.wheelbase, 3.378);
        assert!(
            VehicleSpec::from_json(&VEHICLE.replace("Wheel.json", "./Wheel.json"), &files)
                .is_none()
        );
        for (name, replacement) in [
            (
                "Chassis.json",
                include_str!("../../../data/vehicle/mtv/chassis/MTV_RearChassis.json"),
            ),
            (
                "Chassis.json",
                include_str!("../../../data/vehicle/M113/chassis/M113_Chassis_box.json"),
            ),
            (
                "DoubleWishboneFront.json",
                include_str!("../../../data/vehicle/generic/suspension/RigidSuspension.json"),
            ),
            (
                "BrakeSimple_Rear.json",
                include_str!("../../../data/vehicle/M113/brake/M113_TrackBrakeSimple.json"),
            ),
            ("Wheel.json", fmi!("PitmanArm.json")),
        ] {
            let original = files.insert(name, replacement).unwrap();
            assert!(VehicleSpec::from_json(VEHICLE, &files).is_none(), "{name}");
            files.insert(name, original);
        }
        files.remove("Wheel.json");
        assert!(VehicleSpec::from_json(VEHICLE, &files).is_none());
    }

    #[test]
    fn rejects_bad_metadata_extra_mechanisms_and_miswired_steering() {
        let files = parts();
        for text in [
            VEHICLE.replace("WheeledVehicle", "TrackedVehicle"),
            VEHICLE.replace("3.378", "0"),
            VEHICLE.replace("7.62", r#""7.62""#),
            VEHICLE.replace("30.23", "-1"),
            VEHICLE.replace("0.98699637, 0, 0.16074256, 0", "0, 0, 0, 0"),
            VEHICLE.replace("0.98699637, 0, 0.16074256, 0", "1, 0, 0"),
            VEHICLE.replace("-1.688965", "2"),
            VEHICLE.replace(r#""Steering Index": 0"#, r#""Steering Index": 0.5"#),
            VEHICLE.replace(r#""Steering Index": 0,"#, ""),
            VEHICLE.replace(
                r#""Steering Index": 0,"#,
                r#""Steering Index": 0, "Wheel Separation": 0.1,"#,
            ),
            VEHICLE.replace(
                r#""Suspension Input File":"#,
                r#""Antirollbar Input File":"bar.json","Suspension Input File":"#,
            ),
            VEHICLE.replace(
                r#""DoubleWishboneRear.json","#,
                r#""DoubleWishboneRear.json","Steering Index":0,"#,
            ),
            VEHICLE.replacen('{', r#"{"Rear Chassis":[{}],"#, 1),
            VEHICLE.replacen('{', r#"{"Subchassis":[{}],"#, 1),
            VEHICLE.replace(r#""Axles": ["#, r#""Axles": [{},"#),
        ] {
            assert!(VehicleSpec::from_json(&text, &files).is_none(), "{text}");
        }
    }

    #[test]
    fn driven_axle_indices_must_match_shaft_count_and_order() {
        let mut files = parts();
        let manifest = |indexes| VEHICLE.replace("[ 1 ]", indexes);
        assert_eq!(
            VehicleSpec::from_json(&manifest("[0]"), &files)
                .unwrap()
                .driven,
            [0]
        );
        for invalid in ["[0,1]", "[1,1]", "[1.5]", "[-1]", "[2]"] {
            assert!(
                VehicleSpec::from_json(&manifest(invalid), &files).is_none(),
                "{invalid}"
            );
        }
        files.insert(
            "Driveline2WD.json",
            include_str!("../../../data/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.json"),
        );
        assert_eq!(
            VehicleSpec::from_json(&manifest("[0,1]"), &files)
                .unwrap()
                .driven,
            [0, 1]
        );
        for invalid in ["[0]", "[1]", "[1,0]", "[0,0]", "[0,2]"] {
            assert!(
                VehicleSpec::from_json(&manifest(invalid), &files).is_none(),
                "{invalid}"
            );
        }
    }
}
