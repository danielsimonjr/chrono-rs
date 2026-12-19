//! LeafspringAxle::Create and ToeBarLeafspringAxle::Create.
//! The draglink point keeps its signed Y coordinate. A negative value
//! selects the right knuckle while the chassis endpoint stays unchanged.
use super::{LeafElement, LeafSpec, ToeBarSpec};
use crate::{
    axle::{positive, Spindle, TierodSpec, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

impl ToeBarSpec {
    fn from_object(part: &Object) -> Option<Self> {
        let knuckle = part.object("Knuckle")?;
        let tierod = part.object("Tierod")?;
        let draglink = part.object("Draglink")?;
        if !tierod.only_keys(&["Mass", "Inertia", "Radius", "Location Knuckle"])
            || !draglink.only_keys(&["Mass", "Inertia", "Radius", "Location Chassis"])
        {
            return None;
        }
        Some(Self {
            knuckle: Upright::from_object(knuckle)?,
            lower: knuckle.vector("Location Lower")?,
            upper: knuckle.vector("Location Upper")?,
            drag_knuckle: knuckle.vector("Location Draglink")?,
            drag_chassis: draglink.vector("Location Chassis")?,
            tierod_knuckle: tierod.vector("Location Knuckle")?,
            tierod: TierodSpec::from_object(tierod)?,
            draglink: TierodSpec::from_object(draglink)?,
        })
    }

    fn valid(&self, spindle: Vec3) -> bool {
        let normal = (self.upper - spindle).cross(self.lower - spindle);
        self.knuckle.valid()
            && self.tierod_knuckle.is_finite()
            && positive(&[2. * self.tierod_knuckle.y])
            && (self.upper - self.lower).norm().is_normal()
            && normal.norm().is_normal()
            && (self.drag_knuckle - self.drag_chassis).norm().is_normal()
            && self.tierod.valid()
            && self.draglink.valid()
    }
}

impl LeafElement {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            chassis: part.vector("Location Chassis")?,
            axle: part.vector("Location Axle")?,
            law: ForceLaw::from_object_allowing_overlap(part)?,
        })
    }

    fn valid(&self) -> bool {
        (self.chassis - self.axle).norm().is_normal() && self.law.valid_with_overlap()
    }
}

impl LeafSpec {
    /// Read a LeafspringAxle or ToeBarLeafspringAxle. The Spring and Shock
    /// thresholds retain their file order, including overlapping stops on
    /// UAZ, CityBus and Ultra-Tow models. See [ForceLaw::stops].
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        if ["Panhard Rod", "Watt Mechanism", "Anti Roll Bar"]
            .iter()
            .any(|k| part.contains(k))
        {
            return None;
        }
        match part.part()? {
            ("Suspension", "ToeBarLeafspringAxle") => Self::read_tube(part, true),
            ("Suspension", "LeafspringAxle") => Self::read_tube(part, false),
            _ => None,
        }
    }

    pub(in crate::axle) fn read_tube(part: &Object, steered: bool) -> Option<Self> {
        if part.contains("Leafspring") || part.contains("Auxiliary Spring") {
            return None;
        }
        Self::read_tube_with_spring(part, steered, "Spring")
    }

    pub(in crate::axle) fn read_tube_with_spring(
        part: &Object,
        steered: bool,
        spring: &str,
    ) -> Option<Self> {
        let steering = if steered {
            Some(ToeBarSpec::from_object(part)?)
        } else if ["Knuckle", "Tierod", "Draglink"]
            .iter()
            .any(|key| part.contains(key))
        {
            return None;
        } else {
            None
        };
        let spindle = part.object("Spindle")?;
        if spindle.contains("Bushing Data")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            tube: Upright::from_object(part.object("Axle Tube")?)?,
            spring: LeafElement::from_object(part.object(spring)?)?,
            shock: LeafElement::from_object(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            steering,
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        self.spindle.valid()
            && self.tube.valid()
            && self.spring.valid()
            && self.shock.valid()
            && positive(&[self.axle_inertia])
            && self.camber.is_finite()
            && self.toe.is_finite()
            && self
                .steering
                .as_ref()
                .is_none_or(|s| s.valid(self.spindle.com))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::{Body, System};

    macro_rules! fixture {
        ($path:literal) => {
            include_str!(concat!("../../../../data/vehicle/", $path, ".json"))
        };
    }
    const UAZ: &str = fixture!("uaz/suspension/UAZ469_FrontLeafspringAxle");
    const REAR: &str = fixture!("uaz/suspension/UAZBUS_RearLeafspringAxle");

    #[test]
    fn all_eight_leaf_suspensions_keep_stop_order_and_draglink_side() {
        let overlap = Some([0.28, 0.12]);
        for (file, side, stops) in [
            (UAZ, -1., overlap),
            (
                fixture!("uaz/suspension/UAZBUS_FrontLeafspringAxle"),
                1.,
                overlap,
            ),
            (REAR, 0., overlap),
            (
                fixture!("citybus/suspension/CityBus_ToeLeafspringAxle"),
                1.,
                Some([0.3, 0.5]),
            ),
            (
                fixture!("citybus/suspension/CityBus_LeafspringAxle"),
                0.,
                Some([0.5, 0.3]),
            ),
            (
                fixture!("mtv/suspension/FMTV_ToeBarLeafSpringAxle"),
                1.,
                Some([0.12, 0.28]),
            ),
            (
                fixture!("ultra_tow/UT_LeafspringAxle"),
                0.,
                Some([0.3, 0.1]),
            ),
            (fixture!("utv_trailer/UTV_LeafspringAxle"), 0., None),
        ] {
            let spec = LeafSpec::from_json(file).unwrap();
            assert_eq!(
                spec.steering.map_or(0., |s| s.drag_knuckle.y.signum()),
                side
            );
            assert_eq!(spec.spring.law.stops, stops);
            assert_eq!(spec.shock.law.stops, None);
        }
        let spec = LeafSpec::from_json(UAZ).unwrap();
        let steering = spec.steering.unwrap();
        assert_eq!(steering.drag_knuckle, Vec3::new(0.2, -0.5325, 0.2));
        assert_eq!(steering.drag_chassis, Vec3::new(0.2, 0.5325, 0.2));
        assert_eq!(spec.tube.mass, 124.);
        assert_eq!(spec.spindle.com.y, 0.7325);
        let c = 16336.2817986669;
        assert_eq!(spec.shock.law.force(0.4, -1.), c / 4.);
        assert_eq!(spec.shock.law.force(0.4, 1.), -c / 2.);
    }

    #[test]
    fn overlapping_leaf_stops_follow_chrono_and_survive_checkpoints() {
        let law = LeafSpec::from_json(REAR).unwrap().spring.law;
        // Independent bump and rebound lookup, each clamped at 60 mm.
        // At 200 mm both are saturated, so they cancel. At 145 mm
        // rebound is 25 mm into the curve while bump stays saturated.
        let expected = |length, stops| 102643.885771329 * (0.2621225507207084 - length) + stops;
        for (length, stops) in [
            (0.1, 125000.),
            (0.145, 125000. - 3500.),
            (0.2, 0.),
            (0.25, 4500. - 125000.),
            (0.3, -125000.),
        ] {
            assert!((law.force(length, 0.) - expected(length, stops)).abs() < 1e-8);
        }
        let mut world = System::new(Vec3::ZERO);
        let a = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let b = world.add_body(Body::new(1., 0.145 * Vec3::Z).unwrap());
        assert!(!law.valid());
        assert!(world
            .add_tsda(a, b, Vec3::ZERO, Vec3::ZERO, law.clone())
            .is_err());
        let id = world
            .add_tsda_allowing_overlap(a, b, Vec3::ZERO, Vec3::ZERO, law)
            .unwrap();
        let saved = world.checkpoint().unwrap();
        let copy = System::from_checkpoint(&saved).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), saved);
        assert!((copy.spring_state(id).unwrap().force - expected(0.145, 121500.)).abs() < 1e-8);
    }

    #[test]
    fn malformed_leaf_data_is_rejected_before_install() {
        for bad in [
            UAZ.replace("ToeBarLeafspringAxle", "LeafspringAxle"),
            REAR.replace("LeafspringAxle", "ToeBarLeafspringAxle"),
            UAZ.replace("0.28,", "0.12,"),
            UAZ.replace("0.28,", "-0.01,"),
            UAZ.replace("0.12\n", "-0.12\n"),
            UAZ.replace("Minimum Length", "Min"),
            UAZ.replace("0.601807971522173", "0"),
            UAZ.replace("-0.5325", "0.5325"),
            UAZ.replace("0.652694193243091, 0.1", "0.672305806756909, -0.1"),
            UAZ.replace(
                r#""Location Knuckle":"#,
                r#""Bushing Data":{},"Location Knuckle":"#,
            ),
            UAZ.replace("14.705", "0"),
        ] {
            assert_ne!(bad, UAZ);
            assert!(LeafSpec::from_json(&bad).is_none(), "{bad}");
        }
    }
}
