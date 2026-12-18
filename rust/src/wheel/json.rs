//! Wheel::Create and FialaTire::Create parameters. Mesh assets are never loaded.
use super::{FialaTire, WheelSpec};
use crate::{math::Vec3, tire::Fiala, vehicle_json::Object};

fn inertia(part: &Object) -> Option<Vec3> {
    let &[x, y, z] = part.numbers("Inertia")? else {
        return None;
    };
    Some(Vec3::new(x, y, z))
}

impl WheelSpec {
    /// Parse a Chrono Wheel description. Omitted visualization gives zero dimensions.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_tabulated(text)?;
        if part.part()? != ("Wheel", "Wheel") {
            return None;
        }
        let (radius, width) = if part.contains("Visualization") {
            let vis = part.object("Visualization")?;
            (vis.number("Radius")?, vis.number("Width")?)
        } else {
            (0., 0.)
        };
        let wheel = Self {
            mass: part.number("Mass")?,
            inertia: inertia(&part)?,
            radius,
            width,
        };
        wheel.valid().then_some(wheel)
    }
}

impl FialaTire {
    /// Parse a Chrono FialaTire description, retaining optional vertical force data.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_tabulated(text)?;
        if part.part()? != ("Tire", "FialaTire") {
            return None;
        }
        if part.contains("Visualization") {
            let vis = part.object("Visualization")?;
            if vis.contains("Width") {
                vis.number("Width")?;
            }
        }
        let params = part.object("Fiala Parameters")?;
        let curve = if params.contains("Vertical Curve Data") {
            let rows = params.pairs("Vertical Curve Data")?;
            if rows.len() < 2 {
                return None;
            }
            rows.to_vec()
        } else {
            Vec::new()
        };
        let tire = Self {
            mass: part.number("Mass")?,
            inertia: inertia(&part)?,
            radius: params.number("Unloaded Radius")?,
            stiffness: params.number("Vertical Stiffness")?,
            damping: params.number("Vertical Damping")?,
            rolling_resistance: params.number("Rolling Resistance")?,
            curve,
            patch: Fiala {
                width: params.number("Width")?,
                c_slip: params.number("CSLIP")?,
                c_alpha: params.number("CALPHA")?,
                u_min: params.number("UMIN")?,
                u_max: params.number("UMAX")?,
                mu_0: part.number_or("Coefficient of Friction", 0.8)?,
            },
        };
        tire.valid().then_some(tire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    macro_rules! vehicle {
        ($name:literal) => {
            include_str!(concat!("../../../data/vehicle/", $name, ".json"))
        };
    }

    #[test]
    fn bundled_wheels() {
        let wheels = [
            vehicle!("MAN/wheel/MAN_5t_Wheel"),
            vehicle!("Nissan_Patrol/json/suv_Wheel"),
            vehicle!("Polaris/Polaris_Wheel"),
            vehicle!("VW_microbus/json/van_Wheel"),
            vehicle!("articulated_chassis/ACV_Wheel"),
            vehicle!("audi/json/audi_Wheel"),
            vehicle!("citybus/wheel/CityBus_Wheel"),
            vehicle!("duro/wheels/duro_wheel"),
            vehicle!("fmi/wheeled_vehicle/Wheel"),
            vehicle!("fmi/wheeled_vehicle_ptrain/Wheel"),
            vehicle!("gator/json/Gator_Wheel"),
            vehicle!("gclass/wheel/G500_Wheel"),
            vehicle!("generic/wheel/WheelSimple"),
            vehicle!("hmmwv/wheel/HMMWV_Wheel"),
            vehicle!("mtv/wheel/FMTV_Wheel"),
            vehicle!("sedan/wheel/Sedan_Wheel"),
            vehicle!("truck/json/truck_Wheel"),
            vehicle!("uaz/wheel/UAZBUS_Wheel"),
            vehicle!("ultra_tow/UT_Wheel"),
        ];
        assert_eq!(wheels.len(), 19);
        for text in wheels {
            assert!(WheelSpec::from_json(text).is_some(), "{text}");
        }
        let wheel = WheelSpec::from_json(vehicle!("generic/wheel/WheelSimple")).unwrap();
        assert_eq!(wheel.mass, 18.);
        assert_eq!(wheel.inertia, Vec3::new(0.24, 0.42, 0.24));
        assert_eq!((wheel.radius, wheel.width), (0.41, 0.254));
    }

    const GENERIC: &str = vehicle!("generic/tire/FialaTire");

    #[test]
    fn bundled_tires() {
        let generic = FialaTire::from_json(GENERIC).unwrap();
        assert_eq!(generic.patch.mu_0, 0.8);
        assert_eq!(generic.stiffness, 310000.);
        assert!(generic.curve.is_empty());
        let tire = FialaTire::from_json(vehicle!("hmmwv/tire/HMMWV_FialaTire")).unwrap();
        assert_eq!(tire.curve.len(), 17);
        assert_eq!(tire.curve[16], [0.08, 21699.]);
        assert_eq!(tire.patch.c_slip, Fiala::HMMWV.c_slip);
        let converted = FialaTire::from_json(vehicle!("hmmwv/tire/HMMWV_Fiala_converted")).unwrap();
        assert_eq!(converted.radius, 0.464);
        assert!(converted.curve.is_empty());
    }

    #[test]
    fn optional_dimensions_and_invalid_fields() {
        let bare = r#"{"Type":"Wheel","Template":"Wheel","Mass":12,"Inertia":[1,2,1]}"#;
        let wheel = WheelSpec::from_json(bare).unwrap();
        assert_eq!((wheel.radius, wheel.width), (0., 0.));
        for invalid in [
            bare.replace("[1,2,1]", "[1,2]"),
            bare.replace("12", "-12"),
            bare.replace("12", r#"12,"Visualization":0"#),
            bare.replace("12", r#"12,"Visualization":{"Width":0.2}"#),
            bare.replace("Wheel", "Brake"),
        ] {
            assert!(WheelSpec::from_json(&invalid).is_none());
        }
        for invalid in [
            GENERIC.replace("FialaTire", "Wheel"),
            GENERIC.replace("CSLIP", "SLIP"),
            GENERIC.replace("310000", "-1"),
            GENERIC.replace("310000", r#"310000,"Vertical Curve Data":[[0,0]]"#),
            GENERIC.replace("310000", r#"310000,"Vertical Curve Data":[1,2]"#),
            GENERIC.replace("35.0", r#"35.0,"Coefficient of Friction":"bad""#),
            GENERIC.replace(r#""Visualization":"#, r#""Visualization":1,"Other":"#),
        ] {
            assert!(FialaTire::from_json(&invalid).is_none(), "{invalid}");
        }
    }
}
