//! Mass properties and chassis reference points from RigidChassis.cpp.
use super::ChassisSpec;
use crate::{
    composite::{with_voids, MassProperties},
    math::{Frame, Quat, Vec3},
    physics::Body,
    vehicle_json::Object,
};

fn frame(object: &Object) -> Option<Frame> {
    let position = object.vector("Location")?;
    let &[w, x, y, z] = object.numbers("Orientation")? else {
        return None;
    };
    let rotation = Quat::new(w, x, y, z);
    (rotation.norm() >= f64::MIN_POSITIVE).then(|| Frame::new(position, rotation))
}

fn component(object: &Object) -> Option<Body> {
    let centroid = frame(object.object("Centroidal Frame")?)?;
    let d = object.vector("Moments of Inertia")?;
    let p = object.vector("Products of Inertia")?;
    // ChMatrix33 takes the signed off-diagonal entries in XY, XZ, YZ order.
    let mut body = MassProperties {
        mass: object.number("Mass")?,
        com: centroid.position,
        inertia: [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]],
    }
    .principal_body()?;
    // The principal axes above are expressed in the component frame.
    body.orientation = (centroid.rotation * body.orientation).normalized();
    Some(body)
}

impl ChassisSpec {
    /// Read a Chrono RigidChassis or RigidChassisRear description.
    /// Component locations, driver pose and connector points use chassis
    /// reference coordinates. The aggregate inertia is about the combined COM,
    /// expressed along the chassis axes. Voids subtract positive mass and inertia.
    /// A Contact object sets the presence flag only. Visualization is ignored.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        let (driver, front) = match root.part()? {
            ("Chassis", "RigidChassis") => (Some(frame(root.object("Driver Position")?)?), None),
            ("ChassisRear", "RigidChassisRear") => {
                (None, Some(root.vector("Front Connector Location")?))
            }
            _ => return None,
        };
        let rear = if root.contains("Rear Connector Location") {
            root.vector("Rear Connector Location")?
        } else {
            Vec3::ZERO
        };
        let has_contact = root.contains("Contact");
        if has_contact {
            root.object("Contact")?;
        }
        let mut solids = Vec::new();
        let mut voids = Vec::new();
        for entry in root.objects("Components")? {
            let body = component(entry)?;
            if entry.boolean("Void")? {
                voids.push(body);
            } else {
                solids.push(body);
            }
        }
        let properties = with_voids(&solids, &voids)?;
        // Subtracting voids may leave a nonpositive principal moment even
        // when every component is valid and the total mass is positive.
        properties.principal_body()?;
        Some(Self {
            properties,
            driver,
            front,
            rear,
            has_contact,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HMMWV: &str = include_str!("../../../data/vehicle/hmmwv/chassis/HMMWV_Chassis.json");
    const REAR: &str = include_str!("../../../data/vehicle/mtv/chassis/MTV_RearChassis.json");
    const MIXED: &str = r#"{
        "Type":"Chassis","Template":"RigidChassis",
        "Driver Position":{"Location":[2,1,3],"Orientation":[1,0,1,0]},
        "Components":[
          {"Centroidal Frame":{"Location":[1,0,0],"Orientation":[1,0,0,1]},
           "Mass":4,"Moments of Inertia":[8,9,10],"Products of Inertia":[0.5,0.25,0.75],"Void":false},
          {"Centroidal Frame":{"Location":[-1,0,0],"Orientation":[1,0,0,0]},
           "Mass":2,"Moments of Inertia":[4,4,4],"Products of Inertia":[0,0,0],"Void":false},
          {"Centroidal Frame":{"Location":[2,0,0],"Orientation":[1,0,0,0]},
           "Mass":1,"Moments of Inertia":[1,1,1],"Products of Inertia":[0,0,0],"Void":true}
        ]
    }"#;

    #[test]
    fn driver_and_connectors_are_relative_to_the_reference_frame() {
        let primary = ChassisSpec::from_json(HMMWV).unwrap();
        assert_eq!(primary.properties.com, Vec3::new(0.056, 0., 0.213));
        assert_eq!(primary.properties.mass, 2086.52);
        assert_eq!(primary.driver.unwrap().position, Vec3::new(0.87, 0.7, 1.05));
        assert_eq!(primary.front, None);
        assert_eq!(primary.rear, Vec3::new(-2.5, 0., -0.25));
        assert!(!primary.has_contact);
        let rear = ChassisSpec::from_json(REAR).unwrap();
        assert_eq!(rear.driver, None);
        assert_eq!(rear.front, Some(Vec3::new(-1.85, 0., 0.45)));
        assert_eq!(rear.rear, Vec3::new(-3.85, 0., 0.45));
        assert!((rear.properties.inertia[0][2] + 106.).abs() < 1e-9);
    }

    #[test]
    fn rotated_tensor_and_parallel_axis_shifts_include_subtracted_void() {
        let part = ChassisSpec::from_json(MIXED).unwrap();
        assert_eq!(part.properties.mass, 5.);
        assert_eq!(part.properties.com, Vec3::ZERO);
        assert_eq!(part.rear, Vec3::ZERO);
        assert!((part.driver.unwrap().rotation.rotate(Vec3::Z) - Vec3::X).norm() < 1e-12);
        // The first component rotates 90 degrees about Z. The other
        // components contribute 3 I. The signed shifts add 4+2-4 to YY and ZZ.
        let expected = [[12., -0.5, -0.75], [-0.5, 13., 0.25], [-0.75, 0.25, 15.]];
        for (row, values) in part.properties.inertia.into_iter().zip(expected) {
            for (actual, target) in row.into_iter().zip(values) {
                assert!((actual - target).abs() < 1e-11, "{actual} vs {target}");
            }
        }
    }

    #[test]
    fn recognizes_contact_without_loading_visual_or_collision_assets() {
        for text in [
            include_str!("../../../data/vehicle/M113/chassis/M113_Chassis_box.json"),
            include_str!("../../../data/vehicle/M113/chassis/M113_Chassis_mesh.json"),
        ] {
            assert!(ChassisSpec::from_json(text).unwrap().has_contact);
        }
    }

    #[test]
    fn rejects_wrong_chassis_schema_invalid_frames_and_invalid_mass_properties() {
        for bad in [
            HMMWV.replace("Driver Position", "Missing"),
            REAR.replace("Front Connector Location", "Missing"),
            REAR.replace("ChassisRear\",", "Chassis\","),
            MIXED.replace("[1,0,1,0]", "[0,0,0,0]"),
            MIXED.replace("[1,0,0,1]", "[1,0,0]"),
            MIXED.replace("\"Void\":false", "\"Void\":true"),
            MIXED.replace("\"Mass\":1", "\"Mass\":7"),
            MIXED.replace("[1,1,1]", "[40,40,40]"),
            MIXED.replace("[0.5,0.25,0.75]", "[10,0,0]"),
            MIXED.replace("\"Components\":", "\"Contact\":false,\"Components\":"),
        ] {
            assert!(ChassisSpec::from_json(&bad).is_none(), "{bad}");
        }
    }
}
