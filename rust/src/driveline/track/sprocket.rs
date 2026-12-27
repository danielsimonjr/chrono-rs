//! JSON readers of ChSprocketSinglePin (SprocketSinglePin) and
//! ChSprocketDoublePin (SprocketDoublePin). Lengths are in metres, mass in kg and
//! inertia in kg·m². The gear body carries the contact profile; the axle is a
//! separate shaft with its own inertia. The visualisation mesh is not read.
use super::{
    shoe::{index, material_numbers, positive},
    DoublePinSprocket,
};
use crate::{chassis::contact_material, math::Vec3, physics::Material, vehicle_json::Object};

/// The tooth profile of a sprocket gear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SprocketProfile {
    /// Circular tooth arcs of radius `arc_radius`, centred on a circle of radius
    /// `arc_centers_radius`.
    SinglePin {
        addendum_radius: f64,
        arc_radius: f64,
        arc_centers_radius: f64,
        assembly_radius: f64,
    },
    /// Concave arcs of radius `arc_radius` at a height and offset from the tooth
    /// space, with a flat seat.
    DoublePin {
        addendum_radius: f64,
        arc_radius: f64,
        assembly_radius: f64,
        arc_center_height: f64,
        arc_center_offset: f64,
    },
    /// Teeth of a belt drive: concave flank arcs of radius `arc_radius` that join
    /// a base of width `base_width` on the circle `outer_radius` to a tip of width
    /// `tip_width` at `tooth_depth` below it.
    Band {
        outer_radius: f64,
        base_width: f64,
        tip_width: f64,
        tooth_depth: f64,
        arc_radius: f64,
        assembly_radius: f64,
        addendum_radius: f64,
    },
}

/// Parameters of a single-pin, double-pin or band sprocket.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackSprocket {
    pub teeth: usize,
    pub gear_mass: f64,
    pub gear_inertia: Vec3,
    pub axle_inertia: f64,
    /// Distance between the two gear profiles in m.
    pub separation: f64,
    /// Play before the lateral contact with the shoes starts, in m.
    pub backlash: f64,
    pub profile: SprocketProfile,
    pub material: Material,
}

impl TrackSprocket {
    /// `GetTemplateName` of ChSprocketSinglePin, ChSprocketDoublePin and ChSprocketBand.
    pub fn template_name(&self) -> &'static str {
        match self.profile {
            SprocketProfile::SinglePin { .. } => "SprocketSinglePin",
            SprocketProfile::DoublePin { .. } => "SprocketDoublePin",
            SprocketProfile::Band { .. } => "SprocketBand",
        }
    }

    /// `GetAddendumRadius`: the radius of the addendum circle in m.
    pub fn addendum_radius(&self) -> f64 {
        match self.profile {
            SprocketProfile::SinglePin {
                addendum_radius, ..
            }
            | SprocketProfile::DoublePin {
                addendum_radius, ..
            }
            | SprocketProfile::Band {
                addendum_radius, ..
            } => addendum_radius,
        }
    }

    pub fn valid(&self) -> bool {
        let radii = match self.profile {
            SprocketProfile::SinglePin {
                addendum_radius,
                arc_radius,
                arc_centers_radius,
                assembly_radius,
            } => [
                addendum_radius,
                arc_radius,
                arc_centers_radius,
                assembly_radius,
            ]
            .to_vec(),
            SprocketProfile::DoublePin {
                addendum_radius,
                arc_radius,
                assembly_radius,
                arc_center_height,
                arc_center_offset,
            } => {
                if !arc_center_offset.is_finite() {
                    return false;
                }
                vec![
                    addendum_radius,
                    arc_radius,
                    assembly_radius,
                    arc_center_height,
                ]
            }
            SprocketProfile::Band {
                outer_radius,
                base_width,
                tip_width,
                tooth_depth,
                arc_radius,
                assembly_radius,
                addendum_radius,
            } => vec![
                outer_radius,
                base_width,
                tip_width,
                tooth_depth,
                arc_radius,
                assembly_radius,
                addendum_radius,
            ],
        };
        radii.into_iter().all(positive)
            && self.teeth >= 1
            && [
                self.gear_mass,
                self.axle_inertia,
                self.separation,
                self.gear_inertia.x,
                self.gear_inertia.y,
                self.gear_inertia.z,
            ]
            .into_iter()
            .all(positive)
            && self.backlash.is_finite()
            && self.backlash >= 0.
            && self.material.valid()
    }

    /// The radius of the circle through the shoe pins (GetAssemblyRadius) in m.
    pub fn assembly_radius(&self) -> f64 {
        match self.profile {
            SprocketProfile::SinglePin {
                assembly_radius, ..
            }
            | SprocketProfile::DoublePin {
                assembly_radius, ..
            }
            | SprocketProfile::Band {
                assembly_radius, ..
            } => assembly_radius,
        }
    }

    /// The gear of a double-pin sprocket for the contact callback, or `None`
    /// for a single-pin sprocket.
    pub fn double_pin(&self) -> Option<DoublePinSprocket> {
        let SprocketProfile::DoublePin {
            addendum_radius,
            arc_radius,
            assembly_radius,
            arc_center_height,
            arc_center_offset,
        } = self.profile
        else {
            return None;
        };
        Some(DoublePinSprocket {
            teeth: self.teeth,
            outer_radius: addendum_radius,
            arc_radius,
            arc_center_height,
            arc_center_offset,
            assembly_radius,
            backlash: self.backlash,
        })
    }

    /// The parameters as numbers: the kind (0 single pin, 1 double pin, 2 band),
    /// teeth, gear mass, gear inertia (3), axle inertia, separation, backlash, the
    /// contact material (friction, restitution, normal stiffness and damping as
    /// `f32`), the addendum radius, arc radius, assembly radius, the arc centers
    /// radius (single pin) or arc center height (double pin), and the arc center
    /// offset (double pin, zero for a single pin). A band sprocket has the
    /// addendum radius, arc radius and assembly radius, then the outer radius,
    /// base width, tip width and tooth depth.
    pub fn to_numbers(&self) -> Vec<f64> {
        let kind = match self.profile {
            SprocketProfile::SinglePin { .. } => 0.,
            SprocketProfile::DoublePin { .. } => 1.,
            SprocketProfile::Band { .. } => 2.,
        };
        let mut out = vec![
            kind,
            self.teeth as f64,
            self.gear_mass,
            self.gear_inertia.x,
            self.gear_inertia.y,
            self.gear_inertia.z,
            self.axle_inertia,
            self.separation,
            self.backlash,
        ];
        out.extend(material_numbers(&self.material));
        out.extend(match self.profile {
            SprocketProfile::SinglePin {
                addendum_radius,
                arc_radius,
                arc_centers_radius,
                assembly_radius,
            } => vec![
                addendum_radius,
                arc_radius,
                assembly_radius,
                arc_centers_radius,
                0.,
            ],
            SprocketProfile::DoublePin {
                addendum_radius,
                arc_radius,
                assembly_radius,
                arc_center_height,
                arc_center_offset,
            } => vec![
                addendum_radius,
                arc_radius,
                assembly_radius,
                arc_center_height,
                arc_center_offset,
            ],
            SprocketProfile::Band {
                outer_radius,
                base_width,
                tip_width,
                tooth_depth,
                arc_radius,
                assembly_radius,
                addendum_radius,
            } => vec![
                addendum_radius,
                arc_radius,
                assembly_radius,
                outer_radius,
                base_width,
                tip_width,
                tooth_depth,
            ],
        });
        out
    }

    /// Read a Chrono SprocketSinglePin, SprocketDoublePin or SprocketBand
    /// description.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        let template = match fields.part()? {
            (
                "Sprocket",
                template @ ("SprocketSinglePin" | "SprocketDoublePin" | "SprocketBand"),
            ) => template,
            _ => return None,
        };
        let profile = fields.object("Profile")?;
        let profile = match template {
            "SprocketDoublePin" => SprocketProfile::DoublePin {
                addendum_radius: profile.number("Addendum Radius")?,
                arc_radius: profile.number("Arc Radius")?,
                assembly_radius: profile.number("Assembly Radius")?,
                arc_center_height: profile.number("Arc Center Height")?,
                arc_center_offset: profile.number("Arc Center Offset")?,
            },
            "SprocketBand" => SprocketProfile::Band {
                outer_radius: profile.number("Outer Radius")?,
                base_width: profile.number("Base Width")?,
                tip_width: profile.number("Tip Width")?,
                tooth_depth: profile.number("Tooth Depth")?,
                arc_radius: profile.number("Arc Radius")?,
                assembly_radius: profile.number("Assembly Radius")?,
                addendum_radius: profile.number("Addendum Radius")?,
            },
            _ => SprocketProfile::SinglePin {
                addendum_radius: profile.number("Addendum Radius")?,
                arc_radius: profile.number("Arc Radius")?,
                arc_centers_radius: profile.number("Arc Centers Radius")?,
                assembly_radius: profile.number("Assembly Radius")?,
            },
        };
        let sprocket = Self {
            teeth: index(fields.number("Number Teeth")?)?,
            gear_mass: fields.number("Gear Mass")?,
            gear_inertia: fields.vector("Gear Inertia")?,
            axle_inertia: fields.number("Axle Inertia")?,
            separation: fields.number("Gear Separation")?,
            backlash: fields.number("Lateral Backlash")?,
            profile,
            material: contact_material(fields.object("Contact Material")?)?,
        };
        sprocket.valid().then_some(sprocket)
    }
}
