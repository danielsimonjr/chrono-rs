//! Mass properties and chassis reference points from RigidChassis.cpp.
use super::{ChassisContact, ChassisSpec};
use crate::{
    composite::{with_voids, MassProperties},
    geometry::CollisionMesh,
    math::{Frame, Quat, Vec3},
    physics::{Body, Material},
    surface::TriangleMesh,
    vehicle_json::Object,
};
use std::collections::BTreeMap;

// ReadMaterialInfoJSON in ChUtilsJSON.cpp. The current rigid solvers
// use Coulomb friction, restitution and normal penalty coefficients.
fn material(input: &Object) -> Option<Material> {
    if !input.only_keys(&[
        "Coefficient of Friction",
        "Coefficient of Restitution",
        "Properties",
        "Coefficients",
    ]) {
        return None;
    }
    if input.contains("Properties") {
        let p = input.object("Properties")?;
        let poisson = p.number("Poisson Ratio")?;
        if !p.only_keys(&["Young Modulus", "Poisson Ratio"])
            || p.number("Young Modulus")? <= 0.
            || poisson <= -1.
            || poisson >= 0.5
        {
            return None;
        }
    }
    let (stiffness, damping) = if input.contains("Coefficients") {
        let c = input.object("Coefficients")?;
        if !c.only_keys(&[
            "Normal Stiffness",
            "Normal Damping",
            "Tangential Stiffness",
            "Tangential Damping",
        ]) || c.number("Tangential Stiffness")? < 0.
            || c.number("Tangential Damping")? < 0.
        {
            return None;
        }
        (c.number("Normal Stiffness")?, c.number("Normal Damping")?)
    } else {
        // ChContactMaterialData defaults.
        (2e5, 40.)
    };
    let result = Material {
        friction: Some(input.number("Coefficient of Friction")?),
        restitution: Some(input.number("Coefficient of Restitution")?),
        stiffness: Some(stiffness),
        damping: Some(damping),
    };
    result.valid().then_some(result)
}

fn contact(input: &Object, parts: &BTreeMap<&str, &str>) -> Option<ChassisContact> {
    let [mat] = input.objects("Materials")? else {
        return None;
    };
    let [shape] = input.objects("Shapes")? else {
        return None;
    };
    if !input.only_keys(&["Materials", "Shapes"])
        || !shape.only_keys(&[
            "Type",
            "Filename",
            "Location",
            "Contact Radius",
            "Material Index",
        ])
        || shape.string("Type")? != "MESH"
        || shape.number("Contact Radius")? != 0.
        || shape.number("Material Index")? != 0.
    {
        return None;
    }
    let name = shape.string("Filename")?;
    if name.is_empty() || name.contains('\0') {
        return None;
    }
    Some(ChassisContact {
        material: material(mat)?,
        location: shape.vector("Location")?,
        mesh: CollisionMesh::new(TriangleMesh::from_obj(parts.get(name)?).ok()?)?,
    })
}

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
        Self::from_object(&root)
    }

    /// Resolve a single MESH and material using the exact collision Filename
    /// as an OBJ text key, including its data-relative directory prefix.
    /// Unsupported layouts, nonzero contact radii or missing assets fail.
    /// Elastic properties and tangential coefficients are validated but
    /// the rigid solvers use only the fields represented by [Material].
    pub fn from_json_with_parts(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        let mut spec = Self::from_object(&root)?;
        if spec.has_contact {
            spec.contact = Some(contact(root.object("Contact")?, parts)?);
        }
        Some(spec)
    }

    fn from_object(root: &Object) -> Option<Self> {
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
            contact: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::System;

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
    fn authored_collision_meshes_preserve_recesses_and_materials() {
        let pose = Frame::new(
            Vec3::new(1., 2., 3.),
            Quat::from_axis_angle(Vec3::new(3., 4., 5.), 1.2),
        );
        for (text, name, obj, nv, nf, recess) in [
            (
                include_str!("../../../data/vehicle/VW_microbus/json/van_Chassis.json"),
                "vehicle/VW_microbus/van_chassis_col.obj",
                include_str!("../../../data/vehicle/VW_microbus/van_chassis_col.obj"),
                62,
                120,
                Vec3::new(-1.1, 0.975, 1.4),
            ),
            (
                include_str!("../../../data/vehicle/truck/json/truck_Chassis.json"),
                "vehicle/truck/truck_chassis_col.obj",
                include_str!("../../../data/vehicle/truck/truck_chassis_col.obj"),
                100,
                196,
                Vec3::new(-0.4, 0., 3.7),
            ),
        ] {
            let parts = BTreeMap::from([(name, obj)]);
            let mut world = System::default();
            let unresolved = ChassisSpec::from_json(text).unwrap();
            assert!(unresolved.install(&mut world, pose, 0., false).is_none());
            assert!(world.bodies().is_empty());
            let spec = ChassisSpec::from_json_with_parts(text, &parts).unwrap();
            let installed = spec.install(&mut world, pose, 0., false).unwrap();
            let body = world.body(installed.body).unwrap();
            assert_eq!(
                body.material,
                Material {
                    friction: Some(0.7),
                    restitution: Some(0.1),
                    stiffness: Some(2e5),
                    damping: Some(40.),
                }
            );
            let mesh = body.mesh.as_ref().unwrap();
            assert_eq!((mesh.vertices().len(), mesh.faces().len()), (nv, nf));
            let original = TriangleMesh::from_obj(obj).unwrap();
            assert_eq!(mesh.faces(), original.faces());
            for (&actual, &source) in mesh.vertices().iter().zip(original.vertices()) {
                assert!(
                    (body.point_to_world(actual) - pose.transform_point(source)).norm() < 1e-11
                );
            }
            // Each probe lies inside the convex hull, outside the actual shell.
            assert!(mesh
                .sphere_contacts(body.frame(), pose.transform_point(recess), 0.01)
                .unwrap()
                .is_empty());
            let bare = spec
                .install_without_contact(&mut world, pose, 0., false)
                .unwrap();
            assert!(world.body(bare.body).unwrap().mesh.is_none());
        }
    }

    #[test]
    fn rotated_principal_axes_and_offset_are_applied_before_insertion() {
        let shape = r#""Contact":{"Materials":[{"Coefficient of Friction":0.3,"Coefficient of Restitution":0}],
            "Shapes":[{"Type":"MESH","Filename":"vehicle/example.obj","Location":[1,2,3],
            "Material Index":0,"Contact Radius":0}]},"#;
        let text = MIXED.replacen('{', &format!("{{{shape}"), 1);
        let obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3";
        let files = BTreeMap::from([("vehicle/example.obj", obj)]);
        let mut spec = ChassisSpec::from_json_with_parts(&text, &files).unwrap();
        let mut world = System::default();
        let chassis = spec
            .install(&mut world, Frame::IDENTITY, 0., false)
            .unwrap();
        assert_ne!(chassis.reference.rotation, Quat::IDENTITY);
        let body = world.body(chassis.body).unwrap();
        let surface = body.mesh.as_ref().unwrap();
        let hits = surface
            .sphere_contacts(body.frame(), Vec3::new(1.25, 2.25, 3.1), 0.2)
            .unwrap();
        assert_eq!(hits.len(), 1);
        assert!((hits[0].point_a - Vec3::new(1.25, 2.25, 3.)).norm() < 1e-12);
        assert!((hits[0].normal - Vec3::Z).norm() < 1e-12);
        assert_eq!(body.material.stiffness, Some(2e5));
        let saved = world.checkpoint().unwrap();
        spec.contact.as_mut().unwrap().location.x = f64::NAN;
        assert!(spec
            .install(&mut world, Frame::IDENTITY, 0., false)
            .is_none());
        assert_eq!(world.checkpoint().unwrap(), saved);
        for bad in [
            text.replace("vehicle/example.obj", "example.obj"),
            text.replace("MESH", "HULL"),
            text.replace("\"Material Index\":0", "\"Material Index\":1"),
            text.replace("\"Contact Radius\":0", "\"Contact Radius\":0.01"),
            text.replace("\"Location\":[1,2,3]", "\"Location\":[0,0,0],\"Scale\":2"),
            text.replace("\"Shapes\":[", "\"Shapes\":[{},"),
            text.replace("\"Materials\":[", "\"Materials\":[{},"),
            text.replace(
                "\"Coefficient of Restitution\":0",
                "\"Coefficient of Restitution\":2",
            ),
        ] {
            assert!(
                ChassisSpec::from_json_with_parts(&bad, &files).is_none(),
                "{bad}"
            );
        }
        let bad = BTreeMap::from([("vehicle/example.obj", "v 0 0 0\nf 1 2 3")]);
        assert!(ChassisSpec::from_json_with_parts(&text, &bad).is_none());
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
