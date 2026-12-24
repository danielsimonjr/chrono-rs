use super::{SaeBody, SaeSpec};
use crate::{axle::LeafSpec, vehicle_json::Object};

/// Port keys of the rotational damping factors in s; the C++ templates fix 0.01.
const DAMPING: &str = "Rotational Damping Factor";
const REAR_LATERAL: &str = "Rear Lateral Damping Factor";

impl SaeBody {
    fn read(part: &Object) -> Option<Self> {
        if !part.only_keys(&["Mass", "Inertia"]) {
            return None;
        }
        Some(Self {
            mass: part.number("Mass")?,
            inertia: part.vector("Inertia")?,
        })
    }
}

impl SaeSpec {
    /// Read a SAELeafspringAxle or SAEToeBarLeafspringAxle with rigid joints.
    /// Auxiliary spring travel stops retain the input order, including overlap.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        let steered = match part.part()? {
            ("Suspension", "SAELeafspringAxle") => false,
            ("Suspension", "SAEToeBarLeafspringAxle") => true,
            _ => return None,
        };
        let leaf = part.object("Leafspring")?;
        if ["Spring", "Panhard Rod", "Watt Mechanism", "Anti Roll Bar"]
            .iter()
            .any(|key| part.contains(key))
            || !leaf.only_keys(&[
                "Location Front Hanger",
                "Location Rear Hanger",
                "Location Clamp A",
                "Location Clamp B",
                "Location Shackle",
                "Vertical Stiffness",
                "Vertical Preload Force",
                "Lateral Stiffness",
                "Stiffness Bias",
                DAMPING,
                REAR_LATERAL,
                "Frontleaf",
                "Rearleaf",
                "Half Clamp",
                "Shackle",
            ])
        {
            return None;
        }
        let spec = Self {
            base: LeafSpec::read_tube_with_spring(part, steered, "Auxiliary Spring")?,
            front_hanger: leaf.vector("Location Front Hanger")?,
            rear_hanger: leaf.vector("Location Rear Hanger")?,
            clamps: [
                leaf.vector("Location Clamp A")?,
                leaf.vector("Location Clamp B")?,
            ],
            shackle: leaf.vector("Location Shackle")?,
            vertical_stiffness: leaf.number("Vertical Stiffness")?,
            vertical_preload: leaf.number("Vertical Preload Force")?,
            lateral_stiffness: leaf.number("Lateral Stiffness")?,
            bias: leaf.number("Stiffness Bias")?,
            damping_factor: leaf.number_or(DAMPING, Self::DAMPING_FACTOR)?,
            rear_lateral_damping_factor: if leaf.contains(REAR_LATERAL) {
                Some(leaf.number(REAR_LATERAL)?)
            } else {
                None
            },
            leaves: [
                SaeBody::read(leaf.object("Frontleaf")?)?,
                SaeBody::read(leaf.object("Rearleaf")?)?,
            ],
            half_clamp: SaeBody::read(leaf.object("Half Clamp")?)?,
            shackle_body: SaeBody::read(leaf.object("Shackle")?)?,
        };
        spec.valid().then_some(spec)
    }
}
